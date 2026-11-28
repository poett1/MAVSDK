#include "timesync_estimator.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <iterator>
#include <limits>
#include <random>
#include <vector>

using namespace mavsdk;

namespace {

constexpr int64_t ms = 1'000'000;
constexpr int64_t s = 1'000'000'000;

// A remote clock running drift_ppm fast with offset offset_ns at local time 0, and a link
// modelled on ArduPilot over USB: the request waits up to one 20 ms loop before tc1 is
// stamped, and the reply goes out right away. Each leg takes at least 0.2 ms; no estimate
// can be tighter than the sum of the two minimum delays.
struct Link {
    int64_t offset_ns;
    double drift_ppm;
    std::mt19937 rng{42};
    static constexpr int64_t min_leg = 200'000;

    int64_t remote_at(int64_t local_ns) const
    {
        return local_ns + offset_ns +
               static_cast<int64_t>(std::llround(static_cast<double>(local_ns) * drift_ppm * 1e-6));
    }

    TimesyncEstimator::Exchange exchange(int64_t local_send_ns)
    {
        std::uniform_int_distribution<int64_t> loop_wait(0, 20 * ms);
        std::exponential_distribution<double> jitter(1.0 / (0.5 * ms));
        const int64_t handled = local_send_ns + min_leg + loop_wait(rng);
        const int64_t recv = handled + min_leg + static_cast<int64_t>(jitter(rng));
        return {local_send_ns, remote_at(handled), recv};
    }
};

int64_t true_offset_at(const Link& link, int64_t local_ns)
{
    return link.remote_at(local_ns) - local_ns;
}

} // namespace

TEST(TimesyncEstimator, NotValidUntilEnoughExchanges)
{
    TimesyncEstimator estimator;
    Link link{-290 * s, 0.0};
    estimator.add(link.exchange(1 * s));
    EXPECT_FALSE(estimator.estimate().valid);
    EXPECT_EQ(estimator.estimate().drift_ppm, 0.0);
    estimator.add(link.exchange(2 * s));
    estimator.add(link.exchange(3 * s));
    EXPECT_TRUE(estimator.estimate().valid);
    EXPECT_EQ(estimator.estimate().exchanges, 3u);
}

TEST(TimesyncEstimator, TrueOffsetWithinUncertaintyDespiteAsymmetricLink)
{
    TimesyncEstimator estimator;
    Link link{-290 * s, 860.0};
    int64_t worst_error = 0;
    int64_t worst_midpoint_error = 0;
    for (int64_t t = 1 * s; t < 120 * s; t += 1 * s) {
        const auto e = link.exchange(t);
        estimator.add(e);
        const auto& est = estimator.estimate();
        if (!est.valid) {
            continue;
        }
        const int64_t error = est.offset_ns - true_offset_at(link, est.local_ns);
        EXPECT_LE(std::abs(error), est.uncertainty_ns) << "at t=" << t / s << " s";
        if (est.exchanges >= 10) {
            worst_error = std::max(worst_error, std::abs(error));
        }

        const int64_t midpoint = e.remote_ns - (e.local_send_ns + e.local_recv_ns) / 2;
        worst_midpoint_error = std::max(
            worst_midpoint_error,
            std::abs(midpoint - true_offset_at(link, (e.local_send_ns + e.local_recv_ns) / 2)));
    }
    // The round-trip midpoint carries half the loop wait; the bound fit does not.
    EXPECT_GT(worst_midpoint_error, 5 * ms);
    EXPECT_LT(worst_error, 1 * ms);
    EXPECT_NEAR(estimator.estimate().drift_ppm, 860.0, 20.0);
}

TEST(TimesyncEstimator, IgnoresExchangesWithAnUnrepresentableOffset)
{
    TimesyncEstimator estimator;
    const int64_t near_min = std::numeric_limits<int64_t>::min() + 2 * s;
    const int64_t near_max = std::numeric_limits<int64_t>::max() - 2 * s;
    estimator.add({near_min, 5 * s, near_min});
    estimator.add({near_max, -5 * s, near_max});
    EXPECT_EQ(estimator.estimate().exchanges, 0u);
    EXPECT_FALSE(estimator.estimate().valid);

    // The same local epoch still works when the offset fits in int64_t.
    for (int64_t i = 0; i < 3; ++i) {
        estimator.add({near_min + i, -s + i, near_min + i});
    }
    ASSERT_TRUE(estimator.estimate().valid);
    EXPECT_EQ(estimator.estimate().offset_ns, -s - near_min);

    // An exchange with only one unrepresentable bound is also ignored.
    estimator.add({near_min + 3, 5 * s, 5 * s});
    EXPECT_EQ(estimator.estimate().exchanges, 3u);
    EXPECT_EQ(estimator.estimate().offset_ns, -s - near_min);
}

TEST(TimesyncEstimator, DropsOldExchangesAfterAJumpAcrossTheSignedRange)
{
    TimesyncEstimator estimator;
    constexpr int64_t start = -5'000'000'000'000'000'000;
    constexpr int64_t finish = 5'000'000'000'000'000'000;
    estimator.add({start, start, start});
    estimator.add({finish, finish, finish});
    EXPECT_EQ(estimator.estimate().exchanges, 1u);
    EXPECT_EQ(estimator.estimate().local_ns, finish);
}

TEST(TimesyncEstimator, ConvergesWithMoreExchanges)
{
    TimesyncEstimator estimator;
    Link link{12345 * ms, -40.0};
    for (int64_t t = 0; t < 60 * s; t += 100 * ms) {
        estimator.add(link.exchange(t));
    }
    const auto& est = estimator.estimate();
    EXPECT_LT(est.uncertainty_ns, 500'000);
    EXPECT_LE(std::abs(est.offset_ns - true_offset_at(link, est.local_ns)), est.uncertainty_ns);
    EXPECT_NEAR(est.drift_ppm, -40.0, 5.0);
}

TEST(TimesyncEstimator, RecoversFromRemoteClockStep)
{
    TimesyncEstimator estimator;
    Link before{-290 * s, 860.0};
    for (int64_t t = 1 * s; t <= 30 * s; t += 1 * s) {
        estimator.add(before.exchange(t));
    }
    // Autopilot reboot: its clock starts again from zero.
    Link after{-31 * s, 860.0};
    for (int64_t t = 31 * s; t <= 40 * s; t += 1 * s) {
        estimator.add(after.exchange(t));
    }
    const auto& est = estimator.estimate();
    EXPECT_TRUE(est.valid);
    EXPECT_LE(est.exchanges, 10u);
    EXPECT_LE(std::abs(est.offset_ns - true_offset_at(after, est.local_ns)), est.uncertainty_ns);
}

// A clock step in a full 10 Hz window: everything before the step goes, in one bisection
// rather than one drift search per dropped exchange (which stalled the MAVLink thread for
// 35 ms on a Raspberry Pi 5), and the exchanges after it are all kept.
TEST(TimesyncEstimator, ClockStepInFullWindowDropsOnlyTheOldClock)
{
    TimesyncEstimator estimator;
    Link before{-290 * s, 935.0};
    int64_t t = 100 * s;
    for (; t < 160 * s; t += 100 * ms) {
        estimator.add(before.exchange(t));
    }
    ASSERT_EQ(estimator.estimate().exchanges, 600u);

    Link after{-300 * s, 935.0};
    for (int i = 0; i < 5; ++i, t += 100 * ms) {
        estimator.add(after.exchange(t));
    }
    const auto& est = estimator.estimate();
    EXPECT_EQ(est.exchanges, 5u);
    EXPECT_TRUE(est.valid);
    EXPECT_LE(std::abs(est.offset_ns - true_offset_at(after, est.local_ns)), est.uncertainty_ns);
}

TEST(TimesyncEstimator, WindowDropsOldExchanges)
{
    TimesyncEstimator estimator{10 * s};
    Link link{0, 0.0};
    for (int64_t t = 0; t <= 30 * s; t += 1 * s) {
        estimator.add(link.exchange(t));
    }
    EXPECT_EQ(estimator.estimate().exchanges, 11u);
}

TEST(TimesyncEstimator, ConversionsRoundTrip)
{
    TimesyncEstimator::Estimate est;
    est.valid = true;
    est.local_ns = 1000 * s;
    est.offset_ns = -290 * s;
    est.drift_ppm = 860.0;
    for (int64_t local : {int64_t{0}, 999 * s, 1000 * s, 1001 * s, 5000 * s}) {
        const int64_t remote = TimesyncEstimator::to_remote(est, local);
        EXPECT_NEAR(
            static_cast<double>(TimesyncEstimator::to_local(est, remote)),
            static_cast<double>(local),
            2.0);
    }
    // At the reference time there is no drift term.
    EXPECT_EQ(TimesyncEstimator::to_remote(est, est.local_ns), est.local_ns + est.offset_ns);
    // One second later the remote clock has gained 860 us.
    EXPECT_EQ(
        TimesyncEstimator::to_remote(est, est.local_ns + 1 * s),
        est.local_ns + 1 * s + est.offset_ns + 860'000);
}

TEST(TimesyncEstimator, IgnoresImpossibleExchange)
{
    TimesyncEstimator estimator;
    estimator.add({10 * s, 5 * s, 9 * s});
    EXPECT_EQ(estimator.estimate().exchanges, 0u);
}

// A few exchanges 100 ms apart cannot bound the drift, and the widest band then sat at the
// end of the search range (-10000 ppm, seen right after start on ArduPlane). The estimate
// should keep a plausible drift until the exchanges tell it, and stay within its uncertainty.
TEST(TimesyncEstimator, UnboundedDriftStaysAtZero)
{
    TimesyncEstimator estimator;
    Link link{-290 * s, 860.0};
    for (int64_t t = 100 * s; t < 100 * s + 500 * ms; t += 100 * ms) {
        estimator.add(link.exchange(t));
    }
    const auto& est = estimator.estimate();
    ASSERT_TRUE(est.valid);
    EXPECT_EQ(est.drift_ppm, 0.0);
    const int64_t error = est.offset_ns - true_offset_at(link, est.local_ns);
    EXPECT_LE(std::abs(error), est.uncertainty_ns);

    // Once the exchanges span long enough, the drift comes from them again.
    for (int64_t t = 101 * s; t < 160 * s; t += 1 * s) {
        estimator.add(link.exchange(t));
    }
    EXPECT_NEAR(estimator.estimate().drift_ppm, 860.0, 20.0);
}

// Request and reply within one tick of a clock that both sides share, e.g. a simulation
// clock: every exchange has zero round trip, so each pins the offset exactly, and only a
// line with exactly zero drift passes through all of them.
TEST(TimesyncEstimator, ExactFitWithZeroRoundTrip)
{
    TimesyncEstimator estimator;
    const int64_t offset = -290 * s + 123;
    for (int i = 0; i < 10; ++i) {
        // Distinct, unevenly spaced local times.
        const int64_t local = 100 * s + i * 100 * ms + i * i * 7 * ms;
        estimator.add({local, local + offset, local});
    }
    const auto& est = estimator.estimate();
    ASSERT_TRUE(est.valid);
    EXPECT_EQ(est.exchanges, 10u);
    EXPECT_EQ(est.drift_ppm, 0.0);
    EXPECT_EQ(est.offset_ns, offset);
    // Whole-nanosecond stamps only pin the offset to within their rounding.
    EXPECT_LE(est.uncertainty_ns, 1);

    // The conversions System::local_to_autopilot_time_ns() and autopilot_to_local_time_ns()
    // use.
    for (int64_t local : {int64_t{0}, 100 * s, 150 * s, 1000 * s}) {
        EXPECT_EQ(TimesyncEstimator::to_remote(est, local), local + offset);
        EXPECT_EQ(TimesyncEstimator::to_local(est, local + offset), local);
    }
}

// The same with two clocks that run at different rates, e.g. a stepped simulation in which
// both sides stamp within one step but the remote clock runs 100 ppm fast: the offset grows
// by exactly 100,000 ns per second, and only a line with exactly that drift fits.
TEST(TimesyncEstimator, ExactFitWithZeroRoundTripAndNonzeroDrift)
{
    TimesyncEstimator estimator;
    const int64_t offset = -290 * s + 123;
    const int64_t start = 100 * s;
    for (int i = 0; i < 10; ++i) {
        const int64_t local = start + i * s;
        estimator.add({local, local + offset + i * 100'000, local});
    }
    const auto& est = estimator.estimate();
    ASSERT_TRUE(est.valid);
    EXPECT_EQ(est.exchanges, 10u);
    EXPECT_NEAR(est.drift_ppm, 100.0, 1e-6);
    // The rounding of the stamps, rounded up to whole nanoseconds.
    EXPECT_LE(est.uncertainty_ns, 2);

    // Remote time follows local + offset + 100 ppm of the time since the first exchange.
    for (int64_t i : {int64_t{0}, int64_t{5}, int64_t{9}, int64_t{20}, int64_t{100}}) {
        const int64_t local = start + i * s;
        const int64_t remote = local + offset + i * 100'000;
        EXPECT_NEAR(
            static_cast<double>(TimesyncEstimator::to_remote(est, local)),
            static_cast<double>(remote),
            1.0);
        EXPECT_NEAR(
            static_cast<double>(TimesyncEstimator::to_local(est, remote)),
            static_cast<double>(local),
            1.0);
    }
}

// Zero-round-trip exchanges whose line falls between whole nanoseconds: each is rounded to
// the nearest nanosecond, so no line passes through all of them exactly, but they are
// still consistent and the fit is valid.
TEST(TimesyncEstimator, ZeroRoundTripWithinRoundingOfALine)
{
    TimesyncEstimator estimator;
    const int64_t offset = 5 * s;
    const double drift_ppm = 37.3;
    for (int i = 0; i < 20; ++i) {
        const int64_t local = 100 * s + i * 123'456'789;
        const int64_t remote = local + offset +
                               static_cast<int64_t>(std::llround(
                                   static_cast<double>(local - 100 * s) * drift_ppm * 1e-6));
        estimator.add({local, remote, local});
    }
    const auto& est = estimator.estimate();
    ASSERT_TRUE(est.valid);
    EXPECT_EQ(est.exchanges, 20u);
    EXPECT_NEAR(est.drift_ppm, drift_ppm, 0.01);
}

// Zero-round-trip exchanges that do not fit one line are still found inconsistent: after a
// clock step only the exchanges of the new clock are kept.
TEST(TimesyncEstimator, ZeroRoundTripClockStepDropsTheOldClock)
{
    TimesyncEstimator estimator;
    const int64_t before = -290 * s;
    const int64_t after = before + 20 * ms;
    int64_t local = 100 * s;
    for (int i = 0; i < 10; ++i, local += 100 * ms) {
        estimator.add({local, local + before, local});
    }
    for (int i = 0; i < 5; ++i, local += 100 * ms) {
        estimator.add({local, local + after, local});
    }
    const auto& est = estimator.estimate();
    ASSERT_TRUE(est.valid);
    EXPECT_EQ(est.exchanges, 5u);
    EXPECT_EQ(est.drift_ppm, 0.0);
    EXPECT_EQ(est.offset_ns, after);
}

// Three zero-round-trip exchanges a fraction of a second apart and one with a 2 ms round
// trip 55 s later, all stamped in whole nanoseconds from a clock with a 0.4965 ns phase and
// -405.2077... ppm of drift. The rounding of the first three leaves a small range of drifts,
// which the 55 s extrapolation turns into hundreds of nanoseconds of offset: the reported
// uncertainty has to cover that range rather than collapse onto the chosen drift.
TEST(TimesyncEstimator, UncertaintyCoversTheRoundingOfZeroRoundTripStamps)
{
    const double phase_ns = 0.4965241954;
    const double drift_ppm = -405.20775066688657;
    const int64_t start = 100 * s;
    const auto true_offset = [&](int64_t relative_ns) {
        return phase_ns + static_cast<double>(relative_ns) * drift_ppm * 1e-6;
    };

    struct Bounds {
        int64_t relative_send_ns;
        int64_t lower_ns; // remote - local_recv
        int64_t upper_ns; // remote - local_send
    };
    constexpr Bounds bounds[] = {
        {0, 0, 0},
        {101'552'039, -41'149, -41'149},
        {207'074'010, -83'907, -83'907},
        {55'207'074'010, -23'390'731, -21'390'731},
    };

    TimesyncEstimator estimator;
    for (const auto& b : bounds) {
        // The stamps are the true offsets rounded to whole nanoseconds.
        ASSERT_LE(static_cast<double>(b.lower_ns), std::round(true_offset(b.relative_send_ns)));
        ASSERT_GE(static_cast<double>(b.upper_ns), std::round(true_offset(b.relative_send_ns)));
        const int64_t send = start + b.relative_send_ns;
        const int64_t recv = send + (b.upper_ns - b.lower_ns);
        estimator.add({send, send + b.upper_ns, recv});
    }

    const auto& est = estimator.estimate();
    ASSERT_TRUE(est.valid);
    EXPECT_EQ(est.exchanges, 4u);
    // The true offset is -22,370,334 ns at the last send time; the estimate refers to the
    // last receive time, 2 ms later.
    EXPECT_NEAR(true_offset(bounds[3].relative_send_ns), -22'370'334.0, 1.0);
    const int64_t last_recv =
        start + bounds[3].relative_send_ns + (bounds[3].upper_ns - bounds[3].lower_ns);
    EXPECT_EQ(est.local_ns, last_recv);
    const double truth = true_offset(est.local_ns - start);
    EXPECT_LE(std::abs(static_cast<double>(est.offset_ns) - truth), est.uncertainty_ns)
        << "offset " << est.offset_ns << ", uncertainty " << est.uncertainty_ns;
    EXPECT_GT(est.uncertainty_ns, 0);
}

namespace {

// A remote clock whose offset is phase_ns + drift_ppm * local time (from local time 0), so
// that the true offset is known at any local time.
struct DriftingClock {
    double phase_ns;
    double drift_ppm;

    double offset_at(int64_t local_ns) const
    {
        return phase_ns + static_cast<double>(local_ns) * drift_ppm * 1e-6;
    }

    // An exchange sent at send_ns with the given round trip, which the remote stamps
    // stamp_delay_ns after it was sent, rounded to whole nanoseconds.
    TimesyncEstimator::Exchange
    exchange(int64_t send_ns, int64_t round_trip_ns, int64_t stamp_delay_ns) const
    {
        const int64_t stamped = send_ns + stamp_delay_ns;
        return {send_ns, stamped + std::llround(offset_at(stamped)), send_ns + round_trip_ns};
    }
};

void expect_true_offset_within_uncertainty(
    const DriftingClock& clock, const std::vector<TimesyncEstimator::Exchange>& exchanges)
{
    TimesyncEstimator estimator;
    int64_t newest_recv = 0;
    for (const auto& e : exchanges) {
        estimator.add(e);
        newest_recv = std::max(newest_recv, e.local_recv_ns);
    }
    const auto& est = estimator.estimate();
    ASSERT_TRUE(est.valid);
    // The exchanges all lie on one clock line, so none is dropped as inconsistent.
    EXPECT_EQ(est.exchanges, exchanges.size());
    // The estimate refers to the newest reply's receive time.
    EXPECT_EQ(est.local_ns, newest_recv);
    const double error = static_cast<double>(est.offset_ns) - clock.offset_at(est.local_ns);
    EXPECT_LE(std::abs(error), static_cast<double>(est.uncertainty_ns))
        << "offset " << est.offset_ns << ", uncertainty " << est.uncertainty_ns;
    // The conversions agree with the clock wherever the exchanges are.
    for (const auto& e : exchanges) {
        for (const int64_t local : {e.local_send_ns, e.local_recv_ns}) {
            const double remote = static_cast<double>(local) + clock.offset_at(local);
            EXPECT_LE(
                std::abs(static_cast<double>(TimesyncEstimator::to_remote(est, local)) - remote),
                static_cast<double>(est.uncertainty_ns) + 1.0)
                << "at " << local;
        }
    }
}

} // namespace

// The remote stamps a request somewhere within its round trip, and the offset moves by the
// drift times the round trip meanwhile: a request sent at 100 s with a 3 ms round trip
// that the remote stamps at the very end gives remote - local_recv = offset(local_recv),
// which is drift * 3 ms above offset(local_send). The upper bound holds at the send time
// and the lower bound at the receive time. Zero-round-trip exchanges pin the line to the
// nanosecond, so taking both bounds at the send time finds such exchanges inconsistent
// (or the true offset outside the uncertainty) once drift * round trip exceeds the
// rounding of the stamps: 6 us at 2000 ppm, 300 ns at 100 ppm.
TEST(TimesyncEstimator, BoundsHoldAtTheirOwnTimesWithinARoundTrip)
{
    for (const double drift_ppm : {2000.0, -2000.0, 100.0, -100.0}) {
        for (const bool stamped_late : {true, false}) {
            SCOPED_TRACE(
                testing::Message()
                << drift_ppm << " ppm, stamped " << (stamped_late ? "at the end" : "at the start"));
            const DriftingClock clock{1'230 * ms + 0.25, drift_ppm};
            std::vector<TimesyncEstimator::Exchange> exchanges;
            // Zero round trips, as when both sides stamp within one tick of a shared
            // clock.
            for (const int64_t send : {100 * s, 100 * s + 100 * ms, 100 * s + 200 * ms}) {
                exchanges.push_back(clock.exchange(send, 0, 0));
            }
            // Millisecond round trips over the following ten seconds.
            for (int i = 1; i <= 10; ++i) {
                const int64_t round_trip = 3 * ms;
                exchanges.push_back(
                    clock.exchange(100 * s + i * s, round_trip, stamped_late ? round_trip : 0));
            }
            expect_true_offset_within_uncertainty(clock, exchanges);
        }
    }
}

// Three random cases (remote stamps at a random moment within round trips of up to 4 ms)
// where taking both bounds at the send time put the true offset outside the uncertainty,
// by up to 1.4 ms.
TEST(TimesyncEstimator, TrueOffsetWithinUncertaintyForRandomStampsWithinTheRoundTrip)
{
    struct Case {
        DriftingClock clock;
        std::vector<TimesyncEstimator::Exchange> exchanges;
    };
    const Case cases[] = {
        {{0.7780052309, 1940.762308510650},
         {
             {14178379861, 14205896727, 14178379861},
             {14460236721, 14488300604, 14460236721},
             {14654794676, 14684563100, 14657835242},
             {14749603053, 14778259565, 14751438707},
             {14970050822, 14999104133, 14970050822},
             {15019324352, 15048473291, 15019324352},
             {15152300239, 15181707253, 15152300239},
             {26777064243, 26831197211, 26779229286},
             {26822663740, 26874720156, 26822663740},
             {35846360513, 35917591462, 35849395972},
         }},
        {{0.5584777022, 1829.780236204430},
         {
             {110703571, 112080416, 113834435},
             {126574641, 126806245, 126574641},
             {309437847, 310061806, 309584685},
             {438355316, 439319950, 438807079},
             {477489676, 482019588, 481142592},
             {3247601448, 3253613569, 3247924808},
             {3451444142, 3457759527, 3451444142},
             {12677904443, 12701214380, 12678127219},
         }},
        {{0.8461010553, 925.132669828219},
         {
             {11730711310, 11741563775, 11730711310},
             {11801405273, 11812323139, 11801405273},
             {19426558535, 19445368459, 19427395611},
             {19655644544, 19673828624, 19655644544},
             {19761190336, 19779533357, 19761446448},
             {19944482460, 19964072813, 19947487310},
             {20228350858, 20247426587, 20228966163},
         }},
    };
    for (size_t i = 0; i < std::size(cases); ++i) {
        SCOPED_TRACE(i);
        expect_true_offset_within_uncertainty(cases[i].clock, cases[i].exchanges);
    }
}

namespace {

// Four exchanges on a line with the given drift and a 1.23 s offset at the first: the first
// with zero round trip pins the line, the others have a 100 ns round trip, and the third is
// stamped 100 ns late by the remote. Together they bound the drift from both sides, so only
// the exact drift fits.
struct PinnedLine {
    double drift_ppm;
    static constexpr int64_t first = 100 * s;
    static constexpr int64_t sends[] = {100 * s, 101 * s, 159 * s, 160 * s};

    // Whole seconds at 10,000 ppm, so the line is a whole number of nanoseconds there.
    int64_t offset_at(int64_t local) const
    {
        return 1'230 * ms + static_cast<int64_t>(std::llround(
                                static_cast<double>(local - first) * drift_ppm * 1e-6));
    }

    void add_to(TimesyncEstimator& estimator) const
    {
        constexpr int64_t round_trips[] = {0, 100, 100, 100};
        constexpr int64_t remote_late[] = {0, 0, 100, 0};
        for (int i = 0; i < 4; ++i) {
            const int64_t send = sends[i];
            estimator.add({send, send + offset_at(send) + remote_late[i], send + round_trips[i]});
        }
    }
};

} // namespace

// A line at exactly either end of the drift range the search covers fits there.
TEST(TimesyncEstimator, FitsALineAtEitherEndOfTheDriftRange)
{
    for (const double drift_ppm :
         {TimesyncEstimator::MAX_DRIFT_PPM, -TimesyncEstimator::MAX_DRIFT_PPM}) {
        SCOPED_TRACE(drift_ppm);
        const PinnedLine line{drift_ppm};
        TimesyncEstimator estimator;
        line.add_to(estimator);

        const auto& est = estimator.estimate();
        ASSERT_TRUE(est.valid);
        EXPECT_EQ(est.exchanges, 4u);
        EXPECT_NEAR(est.drift_ppm, drift_ppm, 1e-6);
        // The rounding of the stamps, extrapolated over the window and rounded up to whole
        // nanoseconds.
        EXPECT_LE(est.uncertainty_ns, 3);
        for (const int64_t local : PinnedLine::sends) {
            EXPECT_NEAR(
                static_cast<double>(TimesyncEstimator::to_remote(est, local)),
                static_cast<double>(local + line.offset_at(local)),
                1.0);
        }
    }
}

// The same exchanges on a line just beyond the drift range fit no line the search covers,
// so they are found inconsistent rather than fitted at the end of the range.
TEST(TimesyncEstimator, RejectsALineBeyondTheDriftRange)
{
    for (const double drift_ppm :
         {TimesyncEstimator::MAX_DRIFT_PPM + 100.0, -TimesyncEstimator::MAX_DRIFT_PPM - 100.0}) {
        SCOPED_TRACE(drift_ppm);
        TimesyncEstimator estimator;
        PinnedLine{drift_ppm}.add_to(estimator);

        const auto& est = estimator.estimate();
        EXPECT_LT(est.exchanges, 4u);
        EXPECT_LE(std::abs(est.drift_ppm), TimesyncEstimator::MAX_DRIFT_PPM);
    }
}

// A local clock that advances in 1 ms steps, e.g. a simulated clock: requests and replies
// within one step read the same, so most exchanges have a zero round trip in local time
// although the true round trip is up to 0.8 ms. Taken as exact, two such exchanges one
// step apart and 110 ms apart claim 1 ms / 110 ms = 9091 ppm of drift, and with a real
// drift they soon contradict each other, so exchanges get dropped and the estimate is
// lost until enough new ones arrive. With the resolution declared, each local stamp
// counts as uncertain by one step.
TEST(TimesyncEstimator, SteppedLocalClockWithDeclaredResolution)
{
    constexpr int64_t step = 1 * ms;
    for (const double drift_ppm : {200.0, -200.0}) {
        SCOPED_TRACE(drift_ppm);
        const DriftingClock clock{-290 * s + 0.4, drift_ppm};
        const auto stamp = [](int64_t true_local_ns) { return true_local_ns / step * step; };

        TimesyncEstimator estimator;
        estimator.set_local_resolution_ns(step);
        std::mt19937 rng{7};
        std::uniform_int_distribution<int64_t> interval(90 * ms, 130 * ms);
        std::uniform_int_distribution<int64_t> round_trip(0, 800'000);
        int zero_round_trips = 0;
        int lost = 0;
        bool was_valid = false;
        int64_t true_send = 100 * s + 370'000;
        for (int i = 0; i < 600; ++i, true_send += interval(rng)) {
            const int64_t true_recv = true_send + round_trip(rng);
            std::uniform_int_distribution<int64_t> stamped_at(true_send, true_recv);
            const int64_t true_stamped = stamped_at(rng);
            const TimesyncEstimator::Exchange e{
                stamp(true_send),
                true_stamped + std::llround(clock.offset_at(true_stamped)),
                stamp(true_recv)};
            if (e.local_send_ns == e.local_recv_ns) {
                ++zero_round_trips;
            }
            estimator.add(e);

            const auto& est = estimator.estimate();
            if (was_valid && !est.valid) {
                ++lost;
            }
            was_valid = est.valid;
            if (!est.valid) {
                continue;
            }
            const double error = static_cast<double>(est.offset_ns) - clock.offset_at(est.local_ns);
            ASSERT_LE(std::abs(error), static_cast<double>(est.uncertainty_ns))
                << "exchange " << i << ", offset " << est.offset_ns << ", uncertainty "
                << est.uncertainty_ns;
            // Never the spurious drift of one step over one interval.
            ASSERT_LT(std::abs(est.drift_ppm), 2000.0) << "exchange " << i;
            // A zero local round trip is still one step of uncertainty.
            ASSERT_GE(est.uncertainty_ns, step / 2) << "exchange " << i;
            if (true_send - 100 * s > 20 * s) {
                EXPECT_NEAR(est.drift_ppm, drift_ppm, 100.0) << "exchange " << i;
                EXPECT_LE(est.uncertainty_ns, 2 * step) << "exchange " << i;
            }
        }
        EXPECT_GT(zero_round_trips, 300);
        EXPECT_EQ(lost, 0);
        EXPECT_TRUE(was_valid);
    }
}
