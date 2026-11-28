#pragma once

#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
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
    //
    // steady_time() then returns the source's readings as they are, in the source's own
    // epoch. elapsed_s(), elapsed_ms() and elapsed_us(), which fill time-since-boot fields
    // such as MAVLink's time_boot_ms, count from the source's first reading here instead,
    // so they start at 0 and do not go negative whatever that epoch is.
    //
    // resolution is the step of a coarse or stepped source: its readings may be off from
    // the true time by up to that much. Values below 1 ns count as 1 ns.
    void set_steady_time_source(
        SteadyTimeSource source, std::chrono::nanoseconds resolution = std::chrono::nanoseconds(1));
    bool has_steady_time_source() const;
    // The resolution installed with the time source, or 1 ns without one.
    std::chrono::nanoseconds steady_time_resolution() const;
    // Time since boot: since std::chrono::steady_clock's epoch, or since the time source
    // was installed.
    double elapsed_s();
    double elapsed_since_s(const SteadyTimePoint& since);
    uint64_t elapsed_ms() const;
    uint64_t elapsed_us() const;
    // Now plus duration_s, rounded to whole milliseconds. Saturates like saturating_add().
    SteadyTimePoint steady_time_in_future(double duration_s);
    // Shifts time by offset_s, rounded to whole milliseconds. Saturates like
    // saturating_add().
    static void shift_steady_time_by(SteadyTimePoint& time, double offset_s);

    // time + offset, but clamped to SteadyTimePoint::min() or max() where the sum would
    // overflow. A time source may read anywhere in the range, so a deadline computed from
    // a reading near the top of it saturates at max() (and so does not come before the
    // source reaches max()) rather than wrapping around into the past.
    static SteadyTimePoint saturating_add(SteadyTimePoint time, SteadyTimePoint::duration offset);
    // seconds rounded to the nearest whole multiple of resolution, clamped to the range of
    // SteadyTimePoint::duration. NaN gives zero.
    static SteadyTimePoint::duration
    rounded_duration(double seconds, SteadyTimePoint::duration resolution);

    virtual void sleep_for(std::chrono::hours h);
    virtual void sleep_for(std::chrono::minutes m);
    virtual void sleep_for(std::chrono::seconds s);
    virtual void sleep_for(std::chrono::milliseconds ms);
    virtual void sleep_for(std::chrono::microseconds us);
    virtual void sleep_for(std::chrono::nanoseconds ns);

private:
    struct InstalledSource {
        SteadyTimeSource read;
        // The first reading, when the source was installed: where elapsed_*() count from.
        std::chrono::nanoseconds origin;
        std::chrono::nanoseconds resolution;
    };

    std::shared_ptr<const InstalledSource> installed_source() const;
    // Nonnegative span in nanoseconds, or nothing without a source. The difference
    // between two signed nanosecond readings can require the full unsigned range.
    std::optional<uint64_t> elapsed_since_installation_ns() const;

    // Read on every steady_time() call from several threads. The pointer is copied under
    // the mutex and the function is called outside it.
    mutable std::mutex _steady_time_source_mutex{};
    std::shared_ptr<const InstalledSource> _steady_time_source{};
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
