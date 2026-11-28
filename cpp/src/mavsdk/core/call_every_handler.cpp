#include "call_every_handler.hpp"

#include <utility>
#include <algorithm>
#include <chrono>
#include <cmath>

namespace mavsdk {

CallEveryHandler::CallEveryHandler(Time& time) : _time(time) {}

CallEveryHandler::Cookie CallEveryHandler::add(std::function<void()> callback, double interval_s)
{
    auto new_entry = Entry{};
    new_entry.callback = std::move(callback);
    new_entry.interval_s = interval_s;
    make_due_now(new_entry);

    Cookie cookie;
    {
        std::lock_guard<std::mutex> lock(_mutex);
        new_entry.cookie = _next_cookie++;
        _entries.push_back(new_entry);
        cookie = new_entry.cookie;
    }

    // The owner's timer needs to wake for the new entry's immediate call.
    if (_wakeup_callback) {
        _wakeup_callback();
    }

    return cookie;
}

void CallEveryHandler::change(double interval_s, Cookie cookie)
{
    bool moved_earlier = false;

    {
        std::lock_guard<std::mutex> lock(_mutex);
        auto it = std::find_if(_entries.begin(), _entries.end(), [&](const Entry& entry) {
            return entry.cookie == cookie;
        });
        if (it == _entries.end()) {
            return;
        }

        const auto previous_earliest = earliest_with_lock();
        it->interval_s = interval_s;
        const auto new_earliest = earliest_with_lock();
        moved_earlier = new_earliest && (!previous_earliest || *new_earliest < *previous_earliest);
    }

    // Shortening an interval brings the deadline forward, so the owner's timer has to be
    // re-armed -- otherwise it stays parked on the old deadline (or the safety cap) and the
    // catch-up in run_once() then delivers the intervals it slept through back to back.
    if (moved_earlier && _wakeup_callback) {
        _wakeup_callback();
    }
}

void CallEveryHandler::reset(Cookie cookie)
{
    std::lock_guard<std::mutex> lock(_mutex);
    auto it = std::find_if(_entries.begin(), _entries.end(), [&](const Entry& entry) {
        return entry.cookie == cookie;
    });
    if (it != _entries.end()) {
        it->last_time = _time.steady_time();
        it->immediate = false;
    }
}

void CallEveryHandler::call_soon(Cookie cookie)
{
    {
        std::lock_guard<std::mutex> lock(_mutex);
        auto it = std::find_if(_entries.begin(), _entries.end(), [&](const Entry& entry) {
            return entry.cookie == cookie;
        });
        if (it == _entries.end()) {
            return;
        }
        make_due_now(*it);
    }

    if (_wakeup_callback) {
        _wakeup_callback();
    }
}

void CallEveryHandler::make_due_now(Entry& entry)
{
    const auto now = _time.steady_time();
    entry.last_time = now;
    // Preserve the phase established by the usual immediate call. At the bottom of an
    // injected clock's range, backdating can saturate before it makes the entry due.
    _time.shift_steady_time_by(entry.last_time, -entry.interval_s - 0.001);
    entry.immediate = _time.has_steady_time_source() && due_time(entry) >= now;
}

std::optional<SteadyTimePoint> CallEveryHandler::next_deadline()
{
    std::lock_guard<std::mutex> lock(_mutex);
    return earliest_with_lock();
}

std::optional<SteadyTimePoint> CallEveryHandler::earliest_with_lock() const
{
    std::optional<SteadyTimePoint> earliest;
    for (const auto& entry : _entries) {
        const auto due = entry.immediate ? SteadyTimePoint::min() : due_time(entry);
        if (!earliest || due < *earliest) {
            earliest = due;
        }
    }
    return earliest;
}

SteadyTimePoint::duration CallEveryHandler::interval_duration(const Entry& entry)
{
    return Time::rounded_duration(entry.interval_s, SteadyTimePoint::duration(1));
}

SteadyTimePoint CallEveryHandler::due_time(const Entry& entry) const
{
    // At the steady clock's precision, like the elapsed time run_once() compares with the
    // interval: rounding to whole milliseconds would report a 100.4 ms interval due after
    // 100 ms, and a timer armed for that would wake up to nothing.
    //
    // Saturating: with a time source reading near the top of the range, a plain sum would
    // wrap around into the past, and the owner's timer would spin on a deadline that
    // run_once() never finds due.
    return Time::saturating_add(entry.last_time, interval_duration(entry));
}

void CallEveryHandler::set_wakeup_callback(std::function<void()> callback)
{
    _wakeup_callback = std::move(callback);
}

void CallEveryHandler::remove(Cookie cookie)
{
    remove_impl(cookie, false);
}

void CallEveryHandler::remove_blocking(Cookie cookie)
{
    remove_impl(cookie, true);
}

void CallEveryHandler::remove_impl(Cookie cookie, bool blocking)
{
    // Cookie 0 is never handed out by add(), so it means "nothing registered" --
    // callers keep a default-initialised cookie around for a timer they may never
    // have started. Bail out before the wait below, which uses 0 for "not executing"
    // and would otherwise never be satisfied.
    if (cookie == 0) {
        return;
    }

    std::unique_lock<std::mutex> lock(_mutex);

    _entries.remove_if([&](const Entry& entry) { return entry.cookie == cookie; });
    // Also drop it if run_once() has already found it due but has not gotten around to
    // invoking it yet -- otherwise removing an entry would not actually stop it from firing.
    _due.remove(cookie);

    if (!blocking) {
        return;
    }

    // The callback is running right now: wait for it to return so that the caller can
    // destroy whatever it captured. Unless we are being called from that very callback, in
    // which case waiting would deadlock on ourselves.
    _callback_done.wait(lock, [&]() {
        return _executing_cookie != cookie || _executing_thread == std::this_thread::get_id();
    });
}

void CallEveryHandler::run_once()
{
    std::unique_lock<std::mutex> lock(_mutex);

    // With a time source, an entry is due once the deadline that next_deadline() reports is
    // strictly past, and running it moves it on by exactly the interval that deadline is
    // computed from, so it keeps its phase however the interval falls between whole
    // milliseconds.
    //
    // A source may also step forward by many intervals at once (e.g. a simulation that was
    // paused in the debugger or skips ahead). Replaying every missed interval would only
    // send a burst of messages stamped with the current time, so an entry that is still
    // more than one interval behind after that runs once and is next due one interval
    // after now.
    //
    // Without a source the entry is due once more than the interval has passed (so at the
    // latest once the reported deadline is strictly past), running it moves it on by the
    // interval rounded to whole milliseconds, and a late poll catches up one interval per
    // run, all as they always have.
    const bool time_source = _time.has_steady_time_source();

    for (auto& entry : _entries) {
        const auto now = _time.steady_time();
        bool due = false;
        if (time_source) {
            const auto deadline = due_time(entry);
            if (entry.immediate || now > deadline) {
                due = true;
                entry.last_time = entry.immediate ? now : deadline;
                entry.immediate = false;
                if (now > due_time(entry)) {
                    entry.last_time = now;
                }
            }
        } else {
            const double elapsed_s = std::chrono::duration<double>(now - entry.last_time).count();
            if (elapsed_s > double(entry.interval_s)) {
                due = true;
                // Update the timestamp before potentially executing
                _time.shift_steady_time_by(entry.last_time, double(entry.interval_s));
            }
        }

        if (due && entry.callback) {
            _due.push_back(entry.cookie);
        }
    }

    // Note that the entries are looked up again by cookie right before they are invoked, so
    // that a callback removing another due entry actually prevents it from running.
    while (!_due.empty()) {
        const auto cookie = _due.front();
        _due.pop_front();

        auto it = std::find_if(_entries.begin(), _entries.end(), [&](const Entry& entry) {
            return entry.cookie == cookie;
        });
        if (it == _entries.end() || !it->callback) {
            continue;
        }

        auto callback = it->callback;

        _executing_cookie = cookie;
        _executing_thread = std::this_thread::get_id();

        lock.unlock();
        callback();
        // Drop whatever the callback captured while we are not holding the lock, in case
        // its destructor calls back into us.
        callback = nullptr;
        lock.lock();

        _executing_cookie = 0;
        _executing_thread = {};
        _callback_done.notify_all();
    }
}

} // namespace mavsdk
