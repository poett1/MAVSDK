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

TEST(TimeSource, ConfigurationCarriesTheSource)
{
    Mavsdk::Configuration configuration{ComponentType::CompanionComputer};
    EXPECT_FALSE(configuration.get_steady_time_source());

    configuration.set_steady_time_source([]() { return 7s; });
    const auto source = configuration.get_steady_time_source();
    ASSERT_TRUE(source);
    EXPECT_EQ(source(), 7s);
}

TEST(TimeSource, MavsdkAcceptsAConfigurationWithASource)
{
    std::atomic<int64_t> now_ns{1'000'000'000};
    Mavsdk::Configuration configuration{ComponentType::CompanionComputer};
    configuration.set_steady_time_source(
        [&now_ns]() { return std::chrono::nanoseconds(now_ns.load()); });

    // Mavsdk has no public configuration getter: this proves an instance runs with a
    // source, survives the source jumping ahead, and accepts switching back to steady_clock.
    Mavsdk mavsdk{configuration};
    now_ns += 10'000'000'000;
    std::this_thread::sleep_for(20ms);
    mavsdk.set_configuration(Mavsdk::Configuration{ComponentType::CompanionComputer});
    std::this_thread::sleep_for(20ms);
}
