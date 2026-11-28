#include "mavsdk_time.hpp"
#include <algorithm>
#include <cstdint>
#include <limits>
#include <cmath>
#include <chrono>
#include <memory>
#include <thread>

namespace mavsdk {

using std::chrono::steady_clock;
using std::chrono::system_clock;

std::shared_ptr<const Time::InstalledSource> Time::installed_source() const
{
    std::lock_guard<std::mutex> lock(_steady_time_source_mutex);
    return _steady_time_source;
}

SteadyTimePoint Time::steady_time()
{
    if (const auto source = installed_source()) {
        return SteadyTimePoint(std::chrono::duration_cast<steady_clock::duration>(source->read()));
    }
    return steady_clock::now();
}

void Time::set_steady_time_source(SteadyTimeSource source, std::chrono::nanoseconds resolution)
{
    std::shared_ptr<const InstalledSource> next;
    if (source) {
        const auto origin = source();
        next = std::make_shared<const InstalledSource>(InstalledSource{
            std::move(source), origin, std::max(resolution, std::chrono::nanoseconds(1))});
    }
    std::lock_guard<std::mutex> lock(_steady_time_source_mutex);
    _steady_time_source = std::move(next);
}

bool Time::has_steady_time_source() const
{
    return static_cast<bool>(installed_source());
}

std::chrono::nanoseconds Time::steady_time_resolution() const
{
    if (const auto source = installed_source()) {
        return source->resolution;
    }
    return std::chrono::nanoseconds(1);
}

std::optional<uint64_t> Time::elapsed_since_installation_ns() const
{
    const auto source = installed_source();
    if (!source) {
        return std::nullopt;
    }
    const auto now = source->read().count();
    const auto origin = source->origin.count();
    // Clamp backwards readings before taking the difference in unsigned arithmetic.
    return now < origin ? 0 : static_cast<uint64_t>(now) - static_cast<uint64_t>(origin);
}

SystemTimePoint Time::system_time()
{
    return system_clock::now();
}

double Time::elapsed_s()
{
    if (const auto elapsed = elapsed_since_installation_ns()) {
        return static_cast<double>(*elapsed) / 1e9;
    }

    auto now = steady_time().time_since_epoch();

    return static_cast<double>((now.count()) * steady_clock::period::num) /
           static_cast<double>(steady_clock::period::den);
}

uint64_t Time::elapsed_ms() const
{
    if (const auto elapsed = elapsed_since_installation_ns()) {
        return *elapsed / 1'000'000;
    }
    return static_cast<uint64_t>(
        steady_clock::now().time_since_epoch() / std::chrono::milliseconds(1));
}

uint64_t Time::elapsed_us() const
{
    if (const auto elapsed = elapsed_since_installation_ns()) {
        return *elapsed / 1'000;
    }
    return static_cast<uint64_t>(
        steady_clock::now().time_since_epoch() / std::chrono::microseconds(1));
}

double Time::elapsed_since_s(const SteadyTimePoint& since)
{
    const auto now = steady_time();
    const auto earlier = std::min(now, since).time_since_epoch().count();
    const auto later = std::max(now, since).time_since_epoch().count();
    using UnsignedDuration = std::chrono::duration<uint64_t, steady_clock::period>;
    const UnsignedDuration elapsed(static_cast<uint64_t>(later) - static_cast<uint64_t>(earlier));
    const double seconds = std::chrono::duration<double>(elapsed).count();
    return now < since ? -seconds : seconds;
}

SteadyTimePoint Time::steady_time_in_future(double duration_s)
{
    return saturating_add(
        steady_time(), rounded_duration(duration_s, std::chrono::milliseconds(1)));
}

void Time::shift_steady_time_by(SteadyTimePoint& time, double offset_s)
{
    time = saturating_add(time, rounded_duration(offset_s, std::chrono::milliseconds(1)));
}

SteadyTimePoint Time::saturating_add(SteadyTimePoint time, SteadyTimePoint::duration offset)
{
    using Rep = SteadyTimePoint::duration::rep;
    const Rep t = time.time_since_epoch().count();
    const Rep d = offset.count();
    if (d > 0 && t > std::numeric_limits<Rep>::max() - d) {
        return SteadyTimePoint::max();
    }
    if (d < 0 && t < std::numeric_limits<Rep>::min() - d) {
        return SteadyTimePoint::min();
    }
    return time + offset;
}

SteadyTimePoint::duration
Time::rounded_duration(double seconds, SteadyTimePoint::duration resolution)
{
    using Duration = SteadyTimePoint::duration;
    // Whole units per second, so that e.g. milliseconds multiply by exactly 1e3: rounding
    // instead of truncating then gives 1001 for 1.001 s, which is 1000.999... ms in double.
    const auto units_per_s = static_cast<double>(
        std::chrono::duration_cast<Duration>(std::chrono::seconds(1)) / resolution);
    const double units = std::round(seconds * units_per_s);
    if (std::isnan(units)) {
        return Duration::zero();
    }
    // As a double this is exact or rounds up (to 2^63), so anything below it converts.
    const Duration::rep max_units = Duration::max().count() / resolution.count();
    if (units >= static_cast<double>(max_units)) {
        return resolution * max_units;
    }
    if (units <= -static_cast<double>(max_units)) {
        return resolution * -max_units;
    }
    return resolution * static_cast<Duration::rep>(units);
}

void Time::sleep_for(std::chrono::hours h)
{
    std::this_thread::sleep_for(h);
}

void Time::sleep_for(std::chrono::minutes m)
{
    std::this_thread::sleep_for(m);
}

void Time::sleep_for(std::chrono::seconds s)
{
    std::this_thread::sleep_for(s);
}

void Time::sleep_for(std::chrono::milliseconds ms)
{
    std::this_thread::sleep_for(ms);
}

void Time::sleep_for(std::chrono::microseconds us)
{
    std::this_thread::sleep_for(us);
}

void Time::sleep_for(std::chrono::nanoseconds ns)
{
    std::this_thread::sleep_for(ns);
}

FakeTime::FakeTime() : Time()
{
    // Start with current time so we don't start from 0.
    _current = steady_clock::now();
}

SteadyTimePoint FakeTime::steady_time()
{
    return _current;
}

void FakeTime::sleep_for(std::chrono::hours h)
{
    _current += h;
    add_overhead();
}

void FakeTime::sleep_for(std::chrono::minutes m)
{
    _current += m;
    add_overhead();
}

void FakeTime::sleep_for(std::chrono::seconds s)
{
    _current += s;
    add_overhead();
}

void FakeTime::sleep_for(std::chrono::milliseconds ms)
{
    _current += ms;
    add_overhead();
}

void FakeTime::sleep_for(std::chrono::microseconds us)
{
    _current += us;
    add_overhead();
}

void FakeTime::sleep_for(std::chrono::nanoseconds ns)
{
    _current += ns;
    add_overhead();
}

void FakeTime::add_overhead()
{
    _current += std::chrono::microseconds(50);
}

SystemTimePoint AutopilotTime::system_time()
{
    return system_clock::now();
}

AutopilotTimePoint AutopilotTime::now()
{
    std::lock_guard<std::mutex> lock(_autopilot_system_time_offset_mutex);
    return AutopilotTimePoint(
        std::chrono::duration_cast<std::chrono::microseconds>(
            system_time().time_since_epoch() + _autopilot_time_offset));
}

void AutopilotTime::shift_time_by(std::chrono::nanoseconds offset)
{
    std::lock_guard<std::mutex> lock(_autopilot_system_time_offset_mutex);
    _autopilot_time_offset += offset;
};

AutopilotTimePoint AutopilotTime::time_in(SystemTimePoint local_system_time_point)
{
    std::lock_guard<std::mutex> lock(_autopilot_system_time_offset_mutex);
    return AutopilotTimePoint(
        std::chrono::duration_cast<std::chrono::microseconds>(
            local_system_time_point.time_since_epoch() + _autopilot_time_offset));
};

} // namespace mavsdk
