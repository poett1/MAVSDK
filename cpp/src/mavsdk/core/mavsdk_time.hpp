#pragma once

#include <chrono>
#include <functional>
#include <memory>
#include <mutex>
#include "mavsdk_export.h"

namespace mavsdk {

using SteadyTimePoint = std::chrono::time_point<std::chrono::steady_clock>;
using SystemTimePoint = std::chrono::time_point<std::chrono::system_clock>;
using AutopilotTimePoint = std::chrono::time_point<std::chrono::system_clock>;

// A monotonic clock reading, e.g. of a simulation. Must be thread-safe.
using SteadyTimeSource = std::function<std::chrono::nanoseconds()>;

class MAVSDK_TEST_EXPORT Time {
public:
    Time() = default;
    virtual ~Time() = default;

    virtual SteadyTimePoint steady_time();
    virtual SystemTimePoint system_time();
    // Replaces std::chrono::steady_clock as the source of steady_time(), and so of
    // everything built on it. An empty function restores steady_clock.
    // Time::elapsed_ms()/elapsed_us() still read std::chrono::steady_clock.
    void set_steady_time_source(SteadyTimeSource source);
    bool has_steady_time_source() const;
    double elapsed_s();
    double elapsed_since_s(const SteadyTimePoint& since);
    uint64_t elapsed_ms() const;
    uint64_t elapsed_us() const;
    SteadyTimePoint steady_time_in_future(double duration_s);
    static void shift_steady_time_by(SteadyTimePoint& time, double offset_s);

    virtual void sleep_for(std::chrono::hours h);
    virtual void sleep_for(std::chrono::minutes m);
    virtual void sleep_for(std::chrono::seconds s);
    virtual void sleep_for(std::chrono::milliseconds ms);
    virtual void sleep_for(std::chrono::microseconds us);
    virtual void sleep_for(std::chrono::nanoseconds ns);

private:
    // Read on every steady_time() call from several threads. The pointer is copied under
    // the mutex and the function is called outside it.
    mutable std::mutex _steady_time_source_mutex{};
    std::shared_ptr<const SteadyTimeSource> _steady_time_source{};
};

class MAVSDK_TEST_EXPORT FakeTime : public Time {
public:
    FakeTime();
    ~FakeTime() override = default;
    SteadyTimePoint steady_time() override;
    void sleep_for(std::chrono::hours h) override;
    void sleep_for(std::chrono::minutes m) override;
    void sleep_for(std::chrono::seconds s) override;
    void sleep_for(std::chrono::milliseconds ms) override;
    void sleep_for(std::chrono::microseconds us) override;
    void sleep_for(std::chrono::nanoseconds ns) override;

private:
    std::chrono::time_point<std::chrono::steady_clock, std::chrono::nanoseconds> _current{};
    void add_overhead();
};

class MAVSDK_TEST_EXPORT AutopilotTime {
public:
    AutopilotTime() = default;
    virtual ~AutopilotTime() = default;

    AutopilotTimePoint now();

    void shift_time_by(std::chrono::nanoseconds offset);

    AutopilotTimePoint time_in(SystemTimePoint local_system_time_point);

private:
    mutable std::mutex _autopilot_system_time_offset_mutex{};
    std::chrono::nanoseconds _autopilot_time_offset{};

    virtual SystemTimePoint system_time();
};

} // namespace mavsdk
