#include "mavsdk.hpp"
#include "mavsdk_time.hpp"
#include "timeout_handler.hpp"

#include <atomic>
#include <chrono>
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
