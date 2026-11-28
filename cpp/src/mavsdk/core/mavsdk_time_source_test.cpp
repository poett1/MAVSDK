#include "call_every_handler.hpp"
#include "mavlink_include.hpp"
#include "mavsdk.hpp"
#include "mavsdk_time.hpp"
#include "timeout_handler.hpp"

#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <deque>
#include <limits>
#include <mutex>
#include <optional>
#include <thread>
#include <gtest/gtest.h>

using namespace mavsdk;
using namespace std::chrono_literals;

TEST(TimeSource, SteadyTimeFollowsSource)
{
    std::atomic<int64_t> now_ns{5'000'000'000};
    Time time;
    time.set_steady_time_source([&now_ns]() { return std::chrono::nanoseconds(now_ns.load()); });

    EXPECT_TRUE(time.has_steady_time_source());
    EXPECT_EQ(time.steady_time().time_since_epoch(), 5'000'000'000ns);

    now_ns += 250'000'000;
    EXPECT_EQ(time.steady_time().time_since_epoch(), 5'250'000'000ns);
    EXPECT_NEAR(time.elapsed_since_s(SteadyTimePoint(5'000'000'000ns)), 0.25, 1e-9);
}

TEST(TimeSource, FrozenSourceStandsStillWhileWallTimePasses)
{
    Time time;
    time.set_steady_time_source([]() { return 42s; });

    const auto before = time.steady_time();
    std::this_thread::sleep_for(20ms);
    EXPECT_EQ(time.steady_time(), before);
}

TEST(TimeSource, EmptySourceRestoresSteadyClock)
{
    Time time;
    time.set_steady_time_source([]() { return 1s; });
    time.set_steady_time_source({});

    EXPECT_FALSE(time.has_steady_time_source());
    const auto a = std::chrono::steady_clock::now();
    const auto t = time.steady_time();
    const auto b = std::chrono::steady_clock::now();
    EXPECT_LE(a, t);
    EXPECT_LE(t, b);
}

TEST(TimeSource, TimeoutsFollowTheSource)
{
    std::atomic<int64_t> now_ns{0};
    Time time;
    time.set_steady_time_source([&now_ns]() { return std::chrono::nanoseconds(now_ns.load()); });
    TimeoutHandler handler(time);

    bool fired = false;
    // add() is [[nodiscard]]; the cookie is not needed here.
    [[maybe_unused]] const auto cookie = handler.add([&fired]() { fired = true; }, 0.5);

    // Wall time passes, the source does not: no timeout.
    std::this_thread::sleep_for(50ms);
    handler.run_once();
    EXPECT_FALSE(fired);

    // The source passes the deadline without any wall time passing: timeout.
    now_ns += 600'000'000;
    handler.run_once();
    EXPECT_TRUE(fired);
}

TEST(TimeSource, CallEveryRunsOnceTheSourcePassesItsNextDeadline)
{
    std::atomic<int64_t> now_ns{10'000'000'000};
    Time time;
    time.set_steady_time_source([&now_ns]() { return std::chrono::nanoseconds(now_ns.load()); });
    CallEveryHandler handler(time);

    int calls = 0;
    // An interval that is not a whole number of milliseconds, like the jittered ones of the
    // timesync tick. The cookie is not needed here.
    [[maybe_unused]] const auto cookie = handler.add([&calls]() { ++calls; }, 0.1004);
    handler.run_once();
    EXPECT_EQ(calls, 1);

    const auto deadline = handler.next_deadline();
    ASSERT_TRUE(deadline);
    const auto deadline_ns =
        std::chrono::duration_cast<std::chrono::nanoseconds>(deadline->time_since_epoch()).count();

    // At the deadline nothing is due yet.
    now_ns = deadline_ns;
    handler.run_once();
    EXPECT_EQ(calls, 1);

    // Past it the entry is due, as next_deadline() promises. A timer poll armed for the
    // deadline would otherwise wake up to nothing and re-arm at zero for as long as a paused
    // source stays between the deadline and the end of the interval.
    now_ns = deadline_ns + 1;
    handler.run_once();
    EXPECT_EQ(calls, 2);
}

// A time source may read anywhere in the range of a signed 64-bit nanosecond count. With a
// reading half a second below the top of it, a 1 s deadline does not fit: it saturates at
// the end of the range instead of wrapping around into the past, where the owner's timer
// poll would find it already due but run_once() would find nothing to do, over and over.
TEST(TimeSource, DeadlinesNearTheTopOfTheRangeSaturate)
{
    static constexpr int64_t frozen_ns = std::numeric_limits<int64_t>::max() - 500'000'000;
    Time time;
    time.set_steady_time_source([]() { return std::chrono::nanoseconds(frozen_ns); });
    const auto now = time.steady_time();
    ASSERT_EQ(now.time_since_epoch(), std::chrono::nanoseconds(frozen_ns));

    EXPECT_EQ(time.steady_time_in_future(1.0), SteadyTimePoint::max());
    EXPECT_EQ(time.steady_time_in_future(0.25), now + 250ms);
    auto shifted = now;
    Time::shift_steady_time_by(shifted, 1.0);
    EXPECT_EQ(shifted, SteadyTimePoint::max());
    EXPECT_EQ(Time::saturating_add(SteadyTimePoint::min() + 1s, -2s), SteadyTimePoint::min());
    EXPECT_EQ(Time::saturating_add(now, -1s), now - 1s);

    // A periodic call, such as the heartbeat: it runs once straightaway, and its next
    // deadline is not in the past, so nothing is due until the source moves on.
    CallEveryHandler call_every(time);
    int calls = 0;
    [[maybe_unused]] const auto call_every_cookie = call_every.add([&calls]() { ++calls; }, 1.0);
    call_every.run_once();
    EXPECT_EQ(calls, 1);
    const auto next_call = call_every.next_deadline();
    ASSERT_TRUE(next_call);
    EXPECT_EQ(*next_call, SteadyTimePoint::max());
    EXPECT_GT(*next_call, now);
    for (int i = 0; i < 10; ++i) {
        call_every.run_once();
    }
    EXPECT_EQ(calls, 1);

    // A one-shot timeout: due at the end of the range, not straightaway.
    TimeoutHandler timeouts(time);
    bool fired = false;
    [[maybe_unused]] const auto timeout_cookie = timeouts.add([&fired]() { fired = true; }, 1.0);
    const auto next_timeout = timeouts.next_deadline();
    ASSERT_TRUE(next_timeout);
    EXPECT_EQ(*next_timeout, SteadyTimePoint::max());
    timeouts.run_once();
    EXPECT_FALSE(fired);
}

namespace {

// A clock the test sets by hand, without a time source: the Time that CallEveryHandler
// and TimeoutHandler normally get, with std::chrono::steady_clock replaced for the test.
class ManualSteadyClock : public Time {
public:
    SteadyTimePoint steady_time() override { return now; }
    SteadyTimePoint now{std::chrono::seconds(1000)};
};

} // namespace

TEST(CallEveryHandler, FractionalIntervalIsNotDueBeforeItsExactDeadline)
{
    ManualSteadyClock time;
    ASSERT_FALSE(time.has_steady_time_source());
    CallEveryHandler handler(time);

    int calls = 0;
    // The cookie is not needed here.
    [[maybe_unused]] const auto cookie = handler.add([&calls]() { ++calls; }, 0.1004);
    handler.run_once();
    EXPECT_EQ(calls, 1);

    // add() makes the entry due straight away by dating it 101 ms back (the interval plus
    // 1 ms, in whole milliseconds), and running it moves it on by the interval rounded to
    // whole milliseconds, 100 ms. So it last ran 1 ms ago and is next due 100.4 ms after
    // that, 99.4 ms from now.
    const auto start = time.now;
    const auto exact_deadline = start - 1ms + 100'400us;
    const auto deadline = handler.next_deadline();
    ASSERT_TRUE(deadline);
    EXPECT_EQ(*deadline, exact_deadline);

    // Not due after 100 ms, nor at exactly 100.4 ms.
    time.now = start + 99ms;
    handler.run_once();
    EXPECT_EQ(calls, 1);
    time.now = start + 99'200us;
    handler.run_once();
    EXPECT_EQ(calls, 1);
    time.now = exact_deadline;
    handler.run_once();
    EXPECT_EQ(calls, 1);

    // Due once that is strictly past.
    time.now = exact_deadline + 1ns;
    handler.run_once();
    EXPECT_EQ(calls, 2);
}

TEST(CallEveryHandler, MissedIntervalsAreReplayedWithoutASource)
{
    ManualSteadyClock time;
    CallEveryHandler handler(time);

    int calls = 0;
    // The cookie is not needed here.
    [[maybe_unused]] const auto cookie = handler.add([&calls]() { ++calls; }, 0.1);
    handler.run_once();
    EXPECT_EQ(calls, 1);

    // Without a time source a late poll catches up one interval per run, as it always has.
    time.now += 1s;
    for (int i = 0; i < 20; ++i) {
        handler.run_once();
    }
    EXPECT_EQ(calls, 11);
}

TEST(TimeSource, CallEveryCoalescesMissedIntervals)
{
    std::atomic<int64_t> now_ns{10'000'000'000};
    Time time;
    time.set_steady_time_source([&now_ns]() { return std::chrono::nanoseconds(now_ns.load()); });
    CallEveryHandler handler(time);

    int calls = 0;
    // The cookie is not needed here.
    [[maybe_unused]] const auto cookie = handler.add([&calls]() { ++calls; }, 0.1);
    handler.run_once();
    EXPECT_EQ(calls, 1);

    // One interval late: runs once and keeps its phase.
    now_ns += 150'000'000;
    handler.run_once();
    handler.run_once();
    EXPECT_EQ(calls, 2);

    // A forward step over many intervals runs it once, not once per missed interval, and
    // the next run is one interval after the step.
    now_ns += 300'000'000'000;
    for (int i = 0; i < 20; ++i) {
        handler.run_once();
    }
    EXPECT_EQ(calls, 3);
    now_ns += 99'000'000;
    handler.run_once();
    EXPECT_EQ(calls, 3);
    now_ns += 2'000'000;
    handler.run_once();
    EXPECT_EQ(calls, 4);
}

// With a time source, each run moves an entry on by exactly the interval that its deadline
// is computed from, at the steady clock's precision. A 100.4 ms interval reset at t0 is due
// at t0 + 100.4, 200.8, 301.2 ms and so on, rather than losing 0.4 ms to rounding on every
// run, and a run that is less than one interval late keeps that phase.
TEST(TimeSource, CallEveryKeepsThePhaseOfAFractionalInterval)
{
    const int64_t t0 = 10'000'000'000;
    std::atomic<int64_t> now_ns{t0};
    Time time;
    time.set_steady_time_source([&now_ns]() { return std::chrono::nanoseconds(now_ns.load()); });
    CallEveryHandler handler(time);

    int calls = 0;
    const auto cookie = handler.add([&calls]() { ++calls; }, 0.1004);
    handler.run_once();
    EXPECT_EQ(calls, 1);
    handler.reset(cookie);

    const auto deadline_ns = [&handler]() -> int64_t {
        const auto deadline = handler.next_deadline();
        EXPECT_TRUE(deadline);
        return deadline ? std::chrono::duration_cast<std::chrono::nanoseconds>(
                              deadline->time_since_epoch())
                              .count() :
                          0;
    };

    constexpr int64_t interval_ns = 100'400'000;
    // Each run just past its exact deadline.
    for (int k = 1; k <= 10; ++k) {
        EXPECT_EQ(deadline_ns(), t0 + k * interval_ns) << "before run " << k;
        now_ns = t0 + k * interval_ns + 1;
        handler.run_once();
        EXPECT_EQ(calls, 1 + k) << "run " << k;
    }

    // 100.2 ms late, less than one interval: runs once, and the next deadline is still on
    // the phase set by the reset, not one interval after now.
    now_ns = t0 + 11 * interval_ns + 100'200'000;
    handler.run_once();
    EXPECT_EQ(calls, 12);
    EXPECT_EQ(deadline_ns(), t0 + 12 * interval_ns);
    now_ns = t0 + 12 * interval_ns;
    handler.run_once();
    EXPECT_EQ(calls, 12);
    now_ns = t0 + 12 * interval_ns + 1;
    handler.run_once();
    EXPECT_EQ(calls, 13);
    EXPECT_EQ(deadline_ns(), t0 + 13 * interval_ns);
}

TEST(TimeSource, ElapsedCountsAcrossTheWholeRange)
{
    auto now = std::chrono::nanoseconds::min();
    Time time;
    time.set_steady_time_source([&now]() { return now; });
    const auto start = time.steady_time();

    now = std::chrono::nanoseconds::max();
    constexpr auto elapsed_ns = std::numeric_limits<uint64_t>::max();
    EXPECT_EQ(time.elapsed_ms(), elapsed_ns / 1'000'000);
    EXPECT_EQ(time.elapsed_us(), elapsed_ns / 1'000);
    EXPECT_DOUBLE_EQ(time.elapsed_s(), static_cast<double>(elapsed_ns) / 1e9);
    EXPECT_DOUBLE_EQ(time.elapsed_since_s(start), time.elapsed_s());
}

TEST(TimeSource, CallEveryCoalescesAJumpAcrossTheSignedRange)
{
    auto now = -5'000'000'000'000'000'000ns;
    Time time;
    time.set_steady_time_source([&now]() { return now; });
    CallEveryHandler handler(time);
    int calls = 0;
    handler.add([&calls]() { ++calls; }, 1.0);
    handler.run_once();
    ASSERT_EQ(calls, 1);

    now = 5'000'000'000'000'000'000ns;
    handler.run_once();
    EXPECT_EQ(calls, 2);
    EXPECT_EQ(handler.next_deadline(), time.steady_time() + 1s);
    handler.run_once();
    EXPECT_EQ(calls, 2);
}

TEST(TimeSource, CallEveryRunsImmediateCallsAtTheBottomOfTheRange)
{
    for (const auto origin :
         {std::chrono::nanoseconds::min(), std::chrono::nanoseconds::min() + 500ms}) {
        Time time;
        time.set_steady_time_source([origin]() { return origin; });
        CallEveryHandler handler(time);
        int calls = 0;
        const auto cookie = handler.add([&calls]() { ++calls; }, 1.0);
        handler.run_once();
        EXPECT_EQ(calls, 1);
        handler.run_once();
        EXPECT_EQ(calls, 1);

        handler.call_soon(cookie);
        handler.run_once();
        EXPECT_EQ(calls, 2);
        handler.call_soon(cookie);
        handler.reset(cookie);
        handler.run_once();
        EXPECT_EQ(calls, 2);
    }
}

TEST(TimeSource, ElapsedCountsFromInstallation)
{
    for (const int64_t start_ns : {int64_t{-1'000'000'000}, int64_t{1'700'000'000'000'000'000}}) {
        std::atomic<int64_t> now_ns{start_ns};
        Time time;
        time.set_steady_time_source(
            [&now_ns]() { return std::chrono::nanoseconds(now_ns.load()); });

        EXPECT_EQ(time.elapsed_s(), 0.0);
        EXPECT_EQ(time.elapsed_ms(), 0u);
        EXPECT_EQ(time.elapsed_us(), 0u);

        now_ns += 1'250'500'000;
        EXPECT_DOUBLE_EQ(time.elapsed_s(), 1.2505);
        EXPECT_EQ(time.elapsed_ms(), 1250u);
        EXPECT_EQ(time.elapsed_us(), 1'250'500u);

        // steady_time() keeps the source's own epoch.
        EXPECT_EQ(time.steady_time().time_since_epoch(), std::chrono::nanoseconds(now_ns.load()));
    }
}

TEST(TimeSource, ElapsedWithoutASourceIsSinceTheSteadyClockEpoch)
{
    Time time;
    const auto before = std::chrono::steady_clock::now().time_since_epoch();
    const double elapsed_s = time.elapsed_s();
    const uint64_t elapsed_us = time.elapsed_us();
    const auto after = std::chrono::steady_clock::now().time_since_epoch();
    EXPECT_GE(elapsed_s, std::chrono::duration<double>(before).count());
    EXPECT_LE(elapsed_s, std::chrono::duration<double>(after).count());
    EXPECT_GE(elapsed_us, static_cast<uint64_t>(before / 1us));
    EXPECT_LE(elapsed_us, static_cast<uint64_t>(after / 1us));
}

// time_boot_ms fields (e.g. the camera server's) are filled with
// static_cast<uint32_t>(elapsed_ms()): exact on whole-millisecond steps of the source, and
// the unsigned narrowing wraps around after 2^32 ms like a uint32_t millisecond counter.
TEST(TimeSource, TimeBootMsFollowsTheSourceExactly)
{
    std::atomic<int64_t> now_ns{1'700'000'000'000'000'000};
    Time time;
    time.set_steady_time_source([&now_ns]() { return std::chrono::nanoseconds(now_ns.load()); });
    const int64_t start_ns = now_ns.load();

    now_ns = start_ns + 1'001'000'000;
    EXPECT_EQ(static_cast<uint32_t>(time.elapsed_ms()), 1001u);

    now_ns = start_ns + 1'001'999'999;
    EXPECT_EQ(static_cast<uint32_t>(time.elapsed_ms()), 1001u);

    // 2^32 ms + 704 ms, about 49.7 days in.
    now_ns = start_ns + (int64_t{1} << 32) * 1'000'000 + 704'000'000;
    EXPECT_EQ(static_cast<uint32_t>(time.elapsed_ms()), 704u);
}

namespace {

// Counts the HEARTBEATs a Mavsdk instance sends, without needing a connection.
class HeartbeatCounter {
public:
    explicit HeartbeatCounter(Mavsdk& mavsdk) : _mavsdk(mavsdk)
    {
        _handle = _mavsdk.subscribe_outgoing_messages_json([this](Mavsdk::MavlinkMessage message) {
            if (message.message_name == "HEARTBEAT") {
                ++_count;
            }
            return false;
        });
    }
    ~HeartbeatCounter() { _mavsdk.unsubscribe_outgoing_messages_json(_handle); }

    int count() const { return _count.load(); }

    // Waits up to `timeout` (wall time) for the count to exceed `previous`.
    bool wait_for_more_than(int previous, std::chrono::milliseconds timeout) const
    {
        const auto deadline = std::chrono::steady_clock::now() + timeout;
        while (std::chrono::steady_clock::now() < deadline) {
            if (count() > previous) {
                return true;
            }
            std::this_thread::sleep_for(1ms);
        }
        return count() > previous;
    }

private:
    Mavsdk& _mavsdk;
    Mavsdk::InterceptJsonHandle _handle{};
    std::atomic<int> _count{0};
};

Mavsdk::Configuration heartbeat_configuration()
{
    Mavsdk::Configuration configuration{ComponentType::CompanionComputer};
    configuration.set_always_send_heartbeats(true);
    return configuration;
}

} // namespace

TEST(TimeSource, MavsdkHeartbeatsFollowTheSourceAcrossSetConfiguration)
{
    std::atomic<int64_t> now_ns{1'000'000'000};
    Mavsdk mavsdk{
        heartbeat_configuration(), [&now_ns]() { return std::chrono::nanoseconds(now_ns.load()); }};
    HeartbeatCounter heartbeats{mavsdk};

    // Frozen source: the 1 Hz heartbeat fires at most once (straight away) while wall
    // time passes.
    std::this_thread::sleep_for(200ms);
    const int frozen = heartbeats.count();
    EXPECT_LE(frozen, 1);

    // Advancing the source by one interval makes the next heartbeat due right away.
    now_ns += 1'000'000'000;
    EXPECT_TRUE(heartbeats.wait_for_more_than(frozen, 50ms));

    // A later configuration keeps the source passed at construction: no catch-up flood of
    // heartbeats, and nothing new while the source stands still.
    std::this_thread::sleep_for(20ms);
    const int before_reconfiguration = heartbeats.count();
    mavsdk.set_configuration(heartbeat_configuration());
    std::this_thread::sleep_for(200ms);
    EXPECT_EQ(heartbeats.count(), before_reconfiguration);

    // The source still drives the heartbeat.
    now_ns += 1'000'000'000;
    EXPECT_TRUE(heartbeats.wait_for_more_than(before_reconfiguration, 50ms));
    std::this_thread::sleep_for(20ms);
    EXPECT_LE(heartbeats.count(), before_reconfiguration + 1);
}

TEST(TimeSource, TimerPollWaitsWhileTheSourceStandsAtADeadline)
{
    constexpr int64_t start_ns = 1'000'000'000;
    std::atomic<int64_t> now_ns{start_ns};
    std::atomic<int> reads{0};
    Mavsdk mavsdk{heartbeat_configuration(), [&now_ns, &reads]() {
                      ++reads;
                      return std::chrono::nanoseconds(now_ns.load());
                  }};
    HeartbeatCounter heartbeats{mavsdk};

    // The 1 Hz heartbeat tick is added at construction 1.001 s in the past, so it runs
    // straight away and is next due exactly 0.999 s after the construction time.
    std::this_thread::sleep_for(50ms);
    now_ns = start_ns + 999'000'000;
    std::this_thread::sleep_for(20ms);

    // Held exactly at the deadline, the tick is not due yet (it runs once the deadline is
    // strictly past), so the timer poll has to wait rather than re-arm at zero and spin.
    const int before = heartbeats.count();
    reads = 0;
    std::this_thread::sleep_for(100ms);
    EXPECT_LT(reads.load(), 1000);
    EXPECT_EQ(heartbeats.count(), before);

    // Once the source passes the deadline, the tick runs.
    now_ns += 1;
    EXPECT_TRUE(heartbeats.wait_for_more_than(before, 50ms));
}

TEST(TimeSource, ForwardStepDoesNotReplayMissedHeartbeats)
{
    std::atomic<int64_t> now_ns{1'000'000'000};
    Mavsdk mavsdk{
        heartbeat_configuration(), [&now_ns]() { return std::chrono::nanoseconds(now_ns.load()); }};
    HeartbeatCounter heartbeats{mavsdk};

    std::this_thread::sleep_for(50ms);
    const int before = heartbeats.count();

    // One step of 300 heartbeat intervals, then the source stands still: the stale ticks
    // are not sent back to back.
    now_ns += 300'000'000'000;
    std::this_thread::sleep_for(100ms);
    EXPECT_LE(heartbeats.count() - before, 2);
    EXPECT_GE(heartbeats.count() - before, 1);
}

namespace {

// Plays an autopilot on a raw:// connection that shares the Mavsdk instance's time source,
// and answers its TIMESYNC requests within the same tick of that clock.
class SharedClockAutopilot {
public:
    SharedClockAutopilot(Mavsdk& mavsdk, int64_t offset_ns) : _mavsdk(mavsdk), _offset_ns(offset_ns)
    {
        _raw_handle = _mavsdk.subscribe_raw_bytes_to_be_sent(
            [this](const char* bytes, size_t length) { on_sent(bytes, length); });
        _json_handle =
            _mavsdk.subscribe_incoming_messages_json([this](Mavsdk::MavlinkMessage message) {
                if (message.message_name == "HEARTBEAT") {
                    ++_heartbeats_received;
                }
                return true;
            });
    }

    ~SharedClockAutopilot()
    {
        _mavsdk.unsubscribe_incoming_messages_json(_json_handle);
        _mavsdk.unsubscribe_raw_bytes_to_be_sent(_raw_handle);
    }

    // Sends a HEARTBEAT and waits until the instance has handled it. Messages are handled
    // in order, so everything passed in before has been handled as well.
    bool heartbeat()
    {
        const int before = _heartbeats_received.load();
        mavlink_message_t message;
        mavlink_msg_heartbeat_pack_chan(
            SYSTEM_ID,
            COMPONENT_ID,
            CHANNEL,
            &message,
            MAV_TYPE_QUADROTOR,
            MAV_AUTOPILOT_GENERIC,
            0,
            0,
            MAV_STATE_ACTIVE);
        send(message);
        const auto deadline = std::chrono::steady_clock::now() + 1s;
        while (std::chrono::steady_clock::now() < deadline) {
            if (_heartbeats_received.load() > before) {
                return true;
            }
            std::this_thread::sleep_for(1ms);
        }
        return false;
    }

    // Waits (wall time) for a TIMESYNC request stamped at local time ts1_ns and answers it
    // as an autopilot whose clock is offset_ns ahead of the shared clock, without letting
    // that clock advance in between. Returns whether a request came.
    bool answer_request_at(int64_t ts1_ns)
    {
        return answer_request_at(ts1_ns, ts1_ns + _offset_ns);
    }

    // The same with the autopilot time tc1_ns given.
    bool answer_request_at(int64_t ts1_ns, int64_t tc1_ns)
    {
        std::unique_lock<std::mutex> lock(_mutex);
        const bool found = _cv.wait_for(lock, 1s, [&]() {
            while (!_requests.empty() && _requests.front() != ts1_ns) {
                _requests.pop_front();
            }
            return !_requests.empty();
        });
        if (!found) {
            return false;
        }
        _requests.pop_front();
        lock.unlock();

        mavlink_message_t message;
        mavlink_msg_timesync_pack_chan(
            SYSTEM_ID, COMPONENT_ID, CHANNEL, &message, tc1_ns, ts1_ns, 0, 0);
        send(message);
        return true;
    }

private:
    static constexpr uint8_t SYSTEM_ID = 1;
    static constexpr uint8_t COMPONENT_ID = MAV_COMP_ID_AUTOPILOT1;
    static constexpr uint8_t CHANNEL = MAVLINK_COMM_NUM_BUFFERS - 1;

    void send(const mavlink_message_t& message)
    {
        std::array<uint8_t, MAVLINK_MAX_PACKET_LEN> buffer{};
        const auto length = mavlink_msg_to_send_buffer(buffer.data(), &message);
        _mavsdk.pass_received_raw_bytes(reinterpret_cast<const char*>(buffer.data()), length);
    }

    void on_sent(const char* bytes, size_t length)
    {
        // Own parser state: each callback carries whole messages.
        mavlink_message_t buffer{};
        mavlink_status_t buffer_status{};
        mavlink_message_t message{};
        mavlink_status_t status{};
        for (size_t i = 0; i < length; ++i) {
            if (mavlink_frame_char_buffer(
                    &buffer, &buffer_status, static_cast<uint8_t>(bytes[i]), &message, &status) !=
                    MAVLINK_FRAMING_OK ||
                message.msgid != MAVLINK_MSG_ID_TIMESYNC) {
                continue;
            }
            mavlink_timesync_t timesync{};
            mavlink_msg_timesync_decode(&message, &timesync);
            if (timesync.tc1 == 0) {
                std::lock_guard<std::mutex> lock(_mutex);
                _requests.push_back(timesync.ts1);
                _cv.notify_all();
            }
        }
    }

    Mavsdk& _mavsdk;
    const int64_t _offset_ns;
    Mavsdk::RawBytesHandle _raw_handle{};
    Mavsdk::InterceptJsonHandle _json_handle{};
    std::atomic<int> _heartbeats_received{0};
    std::mutex _mutex{};
    std::condition_variable _cv{};
    std::deque<int64_t> _requests{};
};

} // namespace

TEST(TimeSource, TimesyncFitsRepliesWithinOneTickOfASharedClock)
{
    std::atomic<int64_t> now_ns{100'000'000'000};
    Mavsdk mavsdk{Mavsdk::Configuration{ComponentType::GroundStation}, [&now_ns]() {
                      return std::chrono::nanoseconds(now_ns.load());
                  }};
    ASSERT_EQ(mavsdk.add_any_connection("raw://"), ConnectionResult::Success);

    constexpr int64_t offset_ns = 1'234'567'891;
    SharedClockAutopilot autopilot{mavsdk, offset_ns};
    ASSERT_TRUE(autopilot.heartbeat());
    ASSERT_EQ(mavsdk.systems().size(), 1u);
    const auto system = mavsdk.systems().front();
    system->enable_timesync();

    // Advance the shared clock by more than the timesync interval, then answer the request
    // that comes for the new time before the clock moves on: zero round trip each time.
    int answered = 0;
    for (int step = 0; step < 50 && answered < 10; ++step) {
        now_ns += 120'000'000;
        ASSERT_TRUE(autopilot.heartbeat());
        if (autopilot.answer_request_at(now_ns.load())) {
            ++answered;
            // Handled in order: once this HEARTBEAT is, the reply has been as well.
            ASSERT_TRUE(autopilot.heartbeat());
        }
    }
    ASSERT_EQ(answered, 10);

    const auto status = system->timesync_status();
    ASSERT_TRUE(status.valid);
    EXPECT_EQ(status.exchanges, 10u);
    EXPECT_EQ(status.drift_ppm, 0.0);
    EXPECT_EQ(status.offset_ns, offset_ns);

    // The conversions are in the instance's local time base, the shared clock.
    const int64_t local_ns = now_ns.load();
    EXPECT_EQ(system->local_to_autopilot_time_ns(local_ns), local_ns + offset_ns);
    EXPECT_EQ(system->autopilot_to_local_time_ns(local_ns + offset_ns), local_ns);
}

// A local clock that advances in 1 ms steps, declared to the constructor: the autopilot
// answers each request at a true time within the step the request was read in, from a
// clock that runs 200 ppm fast. Request and reply read the same step, so each exchange has
// a zero round trip in local time, which only pins the offset to within the step.
TEST(TimeSource, TimesyncWithASteppedClockCountsTheResolution)
{
    constexpr int64_t step_ns = 1'000'000;
    constexpr int64_t start_ns = 100'000'000'000;
    std::atomic<int64_t> now_ns{start_ns};
    Mavsdk mavsdk{
        Mavsdk::Configuration{ComponentType::GroundStation},
        [&now_ns]() { return std::chrono::nanoseconds(now_ns.load()); },
        std::chrono::nanoseconds(step_ns)};
    ASSERT_EQ(mavsdk.add_any_connection("raw://"), ConnectionResult::Success);

    constexpr int64_t offset_ns = 1'234'567'891;
    constexpr double drift_ppm = 200.0;
    // The autopilot clock at a true local time.
    const auto autopilot_at = [](double true_local_ns) {
        return true_local_ns + static_cast<double>(offset_ns) +
               (true_local_ns - static_cast<double>(start_ns)) * drift_ppm * 1e-6;
    };

    SharedClockAutopilot autopilot{mavsdk, offset_ns};
    ASSERT_TRUE(autopilot.heartbeat());
    ASSERT_EQ(mavsdk.systems().size(), 1u);
    const auto system = mavsdk.systems().front();
    system->enable_timesync();

    // 130 to 150 ms between requests, more than the timesync interval, so that one is due
    // each time; the autopilot stamps a true time a varying fraction of the way into the
    // step.
    int answered = 0;
    bool lost = false;
    for (int step = 0; step < 200 && answered < 40; ++step) {
        now_ns += 130 * step_ns + (step % 3) * 10 * step_ns;
        ASSERT_TRUE(autopilot.heartbeat());
        const int64_t ts1 = now_ns.load();
        const double true_stamped = static_cast<double>(ts1) + (step % 7) * step_ns / 7.0;
        if (autopilot.answer_request_at(ts1, std::llround(autopilot_at(true_stamped)))) {
            ++answered;
            ASSERT_TRUE(autopilot.heartbeat());
            const auto status = system->timesync_status();
            if (answered > 3 && !status.valid) {
                lost = true;
            }
        }
    }
    ASSERT_EQ(answered, 40);
    EXPECT_FALSE(lost);

    const auto status = system->timesync_status();
    ASSERT_TRUE(status.valid);
    EXPECT_EQ(status.exchanges, 40u);
    EXPECT_LT(std::abs(status.drift_ppm), 2000.0);
    EXPECT_GE(status.uncertainty_ns, step_ns / 2);
    const double true_offset = autopilot_at(static_cast<double>(status.local_time_ns)) -
                               static_cast<double>(status.local_time_ns);
    EXPECT_LE(
        std::abs(static_cast<double>(status.offset_ns) - true_offset),
        static_cast<double>(status.uncertainty_ns));
}
