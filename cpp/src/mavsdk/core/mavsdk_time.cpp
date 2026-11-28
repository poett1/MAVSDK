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

void Time::set_steady_time_source(SteadyTimeSource source)
{
    std::shared_ptr<const InstalledSource> next;
    if (source) {
        const auto origin = source();
        next = std::make_shared<const InstalledSource>(InstalledSource{std::move(source), origin});
    }
    std::lock_guard<std::mutex> lock(_steady_time_source_mutex);
    _steady_time_source = std::move(next);
}

bool Time::has_steady_time_source() const
{
    return static_cast<bool>(installed_source());
}

std::optional<std::chrono::nanoseconds> Time::elapsed_since_installation() const
{
    const auto source = installed_source();
    if (!source) {
        return std::nullopt;
    }
    // A monotonic source never reads less than its first reading; clamp in case one does.
    return std::max(source->read() - source->origin, std::chrono::nanoseconds(0));
}

SystemTimePoint Time::system_time()
{
    return system_clock::now();
}

double Time::elapsed_s()
{
    if (const auto elapsed = elapsed_since_installation()) {
        return std::chrono::duration<double>(*elapsed).count();
    }

    auto now = steady_time().time_since_epoch();

    return static_cast<double>((now.count()) * steady_clock::period::num) /
           static_cast<double>(steady_clock::period::den);
}

uint64_t Time::elapsed_ms() const
{
    if (const auto elapsed = elapsed_since_installation()) {
        return static_cast<uint64_t>(*elapsed / std::chrono::milliseconds(1));
    }
    return static_cast<uint64_t>(
        steady_clock::now().time_since_epoch() / std::chrono::milliseconds(1));
}

uint64_t Time::elapsed_us() const
{
    if (const auto elapsed = elapsed_since_installation()) {
        return static_cast<uint64_t>(*elapsed / std::chrono::microseconds(1));
    }
    return static_cast<uint64_t>(
        steady_clock::now().time_since_epoch() / std::chrono::microseconds(1));
}

double Time::elapsed_since_s(const SteadyTimePoint& since)
{
    auto now = steady_time();

    return static_cast<double>(((now - since).count()) * steady_clock::period::num) /
           static_cast<double>(steady_clock::period::den);
}

SteadyTimePoint Time::steady_time_in_future(double duration_s)
{
    auto now = steady_time();
    // llround instead of a truncating cast: e.g. 1.001 * 1e3 is
    // 1000.999... in double and would truncate to 1000.
    return now + std::chrono::milliseconds(std::llround(duration_s * 1e3));
}

void Time::shift_steady_time_by(SteadyTimePoint& time, double offset_s)
{
    time += std::chrono::milliseconds(std::llround(offset_s * 1e3));
}

uint32_t Time::to_time_boot_ms(double elapsed_s)
{
    const double ms = elapsed_s * 1e3;
    if (!std::isfinite(ms) || ms <= 0.0) {
        return 0;
    }
    // In [0, 2^32), so the conversion is defined.
    return static_cast<uint32_t>(std::fmod(ms, 4294967296.0));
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
