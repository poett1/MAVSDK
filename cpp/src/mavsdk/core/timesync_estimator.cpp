#include "timesync_estimator.hpp"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <limits>

namespace mavsdk {

namespace {

constexpr auto min_ns = std::numeric_limits<int64_t>::min();
constexpr auto max_ns = std::numeric_limits<int64_t>::max();

bool difference_fits(int64_t lhs, int64_t rhs)
{
    return (rhs <= 0 || lhs >= min_ns + rhs) && (rhs >= 0 || lhs <= max_ns + rhs);
}

bool sum_fits(int64_t lhs, int64_t rhs)
{
    return (rhs <= 0 || lhs <= max_ns - rhs) && (rhs >= 0 || lhs >= min_ns - rhs);
}

// Subtract before converting to double to keep small differences exact even when
// the absolute timestamps or offsets are far from zero.
double relative_ns(int64_t lhs, int64_t rhs)
{
    if (lhs >= rhs) {
        return static_cast<double>(static_cast<uint64_t>(lhs) - static_cast<uint64_t>(rhs));
    }
    return -static_cast<double>(static_cast<uint64_t>(rhs) - static_cast<uint64_t>(lhs));
}

bool fits_int64(double ns)
{
    constexpr double limit = -static_cast<double>(min_ns);
    return ns >= -limit && ns < limit;
}

} // namespace

TimesyncEstimator::TimesyncEstimator(int64_t window_ns) : _window_ns(window_ns) {}

void TimesyncEstimator::set_local_resolution_ns(int64_t resolution_ns)
{
    // A local stamp t of a clock with this resolution was taken at a true time t' within
    // resolution_ns of it, either way (whether the clock truncates or rounds). A bound
    // that holds at t' moves by (t - t') * (1 + rate) when taken at t instead (the offset
    // bound changes with the time by -1, and the line by the drift rate), so by at most
    // resolution_ns * (1 + MAX_DRIFT_PPM * 1e-6). The widening is the same for every
    // drift, which keeps the width concave and the interval edges rising with the drift.
    _slack_ns = ROUNDING_NS;
    if (resolution_ns > 1) {
        _slack_ns += static_cast<double>(resolution_ns) * (1.0 + MAX_DRIFT_PPM * 1e-6);
    }
    update();
}

void TimesyncEstimator::reset()
{
    _exchanges.clear();
    _estimate = {};
}

void TimesyncEstimator::add(const Exchange& exchange)
{
    if (exchange.local_recv_ns < exchange.local_send_ns ||
        !difference_fits(exchange.remote_ns, exchange.local_send_ns) ||
        !difference_fits(exchange.remote_ns, exchange.local_recv_ns)) {
        return;
    }
    _exchanges.push_back(exchange);
    while (!_exchanges.empty() &&
           relative_ns(exchange.local_send_ns, _exchanges.front().local_send_ns) >
               static_cast<double>(_window_ns)) {
        _exchanges.pop_front();
    }
    update();
}

void TimesyncEstimator::interval(double drift_ppm, double& lo, double& hi, size_t first) const
{
    // The clock line is offset(t) = offset_ref + rate * (t - _ref_ns). The remote stamps
    // remote_ns at some local time h between local_send_ns and local_recv_ns, so
    // remote_ns = h + offset(h). The remote clock t + offset(t) only moves forward, so
    //
    //     local_send_ns + offset(local_send_ns) <= remote_ns
    //                                          <= local_recv_ns + offset(local_recv_ns)
    //
    // which bounds the line from above at the send time and from below at the receive
    // time:
    //
    //     offset(local_send_ns) <= remote_ns - local_send_ns
    //     offset(local_recv_ns) >= remote_ns - local_recv_ns
    //
    // At the reference time these become
    //
    //     offset_ref <= remote_ns - local_send_ns - rate * (local_send_ns - _ref_ns)
    //     offset_ref >= remote_ns - local_recv_ns - rate * (local_recv_ns - _ref_ns)
    //
    // Taking both at one time, as if the offset did not move during the round trip, is
    // off by up to the drift times the round trip, which can be more than the uncertainty
    // when exchanges with a zero round trip pin the line.
    //
    // Times relative to the reference, offsets relative to _base_ns, both in doubles: the
    // window is at most minutes long, so the values stay far inside double precision.
    const double rate = drift_ppm * 1e-6;
    lo = -std::numeric_limits<double>::infinity();
    hi = std::numeric_limits<double>::infinity();
    for (auto it = _exchanges.begin() + static_cast<std::ptrdiff_t>(first); it != _exchanges.end();
         ++it) {
        const auto& e = *it;
        const double t_send = relative_ns(e.local_send_ns, _ref_ns);
        const double t_recv = relative_ns(e.local_recv_ns, _ref_ns);
        lo = std::max(lo, relative_ns(e.remote_ns - e.local_recv_ns, _base_ns) - rate * t_recv);
        hi = std::min(hi, relative_ns(e.remote_ns - e.local_send_ns, _base_ns) - rate * t_send);
    }
    // Every stamp is a whole number of nanoseconds, so each bound can be off by up to
    // ROUNDING_NS, and by the local resolution if the local clock is coarser (see
    // set_local_resolution_ns()). Widening both by that keeps every offset the stamps
    // allow, including that of a line the exchanges sit on exactly.
    lo -= _slack_ns;
    hi += _slack_ns;
}

double TimesyncEstimator::width(double drift_ppm, size_t first) const
{
    double lo, hi;
    interval(drift_ppm, lo, hi, first);
    return hi - lo;
}

double TimesyncEstimator::best_drift(size_t first) const
{
    // The width is a minimum of linear functions minus a maximum of linear functions of the
    // drift, so it is concave and a golden-section search finds its maximum.
    const double inv_phi = (std::sqrt(5.0) - 1.0) / 2.0;
    double a = -MAX_DRIFT_PPM;
    double b = MAX_DRIFT_PPM;
    double c = b - inv_phi * (b - a);
    double d = a + inv_phi * (b - a);
    double wc = width(c, first);
    double wd = width(d, first);
    while (b - a > 1e-4) {
        if (wc >= wd) {
            b = d;
            d = c;
            wd = wc;
            c = b - inv_phi * (b - a);
            wc = width(c, first);
        } else {
            a = c;
            c = d;
            wc = wd;
            d = a + inv_phi * (b - a);
            wd = width(d, first);
        }
    }
    const double found = (a + b) / 2.0;
    // The search ends near the widest band, not on it. That matters when the band has
    // little width to spare (only the rounding allowance) and the search lands just
    // outside it, so also try the drifts where such a band can sit exactly and keep the
    // widest:
    //
    // - Either end of the search range. The search never evaluates them, but the widest
    //   band can be at one, and when exactly one drift fits, that can be the end itself.
    // - The line through the outermost zero-round-trip exchanges. Exchanges whose request
    //   and reply fall within one tick of a clock both sides share (e.g. a stepped
    //   simulation) each pin the offset to a point, and only the exact drift passes through
    //   all of them.
    //
    // The caller decides whether the band fits, so exchanges that no line fits stay
    // rejected.
    double best = found;
    double best_width = width(found, first);
    const auto consider = [&](double drift_ppm) {
        const double w = width(drift_ppm, first);
        if (w > best_width) {
            best = drift_ppm;
            best_width = w;
        }
    };
    consider(-MAX_DRIFT_PPM);
    consider(MAX_DRIFT_PPM);
    if (const auto exact_fit = exact_drift(first)) {
        consider(*exact_fit);
    }
    return best;
}

std::optional<double> TimesyncEstimator::exact_drift(size_t first) const
{
    const auto begin = _exchanges.begin() + static_cast<std::ptrdiff_t>(first);
    const auto is_exact = [](const Exchange& e) { return e.local_send_ns == e.local_recv_ns; };
    const auto oldest = std::find_if(begin, _exchanges.end(), is_exact);
    const auto newest =
        std::find_if(_exchanges.rbegin(), std::make_reverse_iterator(begin), is_exact);
    if (oldest == _exchanges.end() || newest.base() - 1 == oldest) {
        return std::nullopt;
    }
    const double dt = relative_ns(newest->local_send_ns, oldest->local_send_ns);
    if (dt <= 0) {
        return std::nullopt;
    }
    const double d_offset = relative_ns(
        newest->remote_ns - newest->local_send_ns, oldest->remote_ns - oldest->local_send_ns);
    const double drift_ppm = d_offset * 1e6 / dt;
    if (std::abs(drift_ppm) > MAX_DRIFT_PPM) {
        return std::nullopt;
    }
    return drift_ppm;
}

double TimesyncEstimator::feasible_drift_edge(double inside, double outside) const
{
    // The width is concave, so between a feasible drift and the end of the search range
    // it crosses the band_fits() threshold at most once. update() only passes an inside
    // that band_fits() accepted, so the edge found here is one of the same fit.
    if (band_fits(width(outside))) {
        return outside;
    }
    for (int i = 0; i < 60; ++i) {
        const double mid = (inside + outside) / 2.0;
        if (band_fits(width(mid))) {
            inside = mid;
        } else {
            outside = mid;
        }
    }
    return inside;
}

void TimesyncEstimator::drop_inconsistent()
{
    // Dropping old exchanges only removes constraints, so once the rest fits, dropping more
    // keeps it fitting: bisect for the cut instead of dropping one exchange per drift
    // search, which took 35 ms for a full 10 Hz window on a Raspberry Pi 5, on the thread
    // that handles all MAVLink traffic. The newest exchange alone always fits.
    size_t fits = _exchanges.size() - 1;
    size_t fails = 0;
    while (fits - fails > 1) {
        const size_t mid = fails + (fits - fails) / 2;
        if (band_fits(width(best_drift(mid), mid))) {
            fits = mid;
        } else {
            fails = mid;
        }
    }
    _exchanges.erase(_exchanges.begin(), _exchanges.begin() + static_cast<std::ptrdiff_t>(fits));
}

void TimesyncEstimator::update()
{
    if (_exchanges.empty()) {
        _estimate = {};
        return;
    }

    set_reference();

    // A single exchange cannot tell drift; keep it at zero rather than at whatever end of
    // the flat search range the search lands on.
    double drift_ppm = _exchanges.size() > 1 ? best_drift() : 0.0;
    double lo = 0.0;
    double hi = 0.0;
    interval(drift_ppm, lo, hi);
    if (!band_fits(hi - lo)) {
        // No line fits: a clock stepped. The newest exchange is the one to trust.
        drop_inconsistent();
        set_reference();
        drift_ppm = _exchanges.size() > 1 ? best_drift() : 0.0;
        interval(drift_ppm, lo, hi);
    }

    // The true clock line may have any drift that still fits, and each gives its own
    // interval. Every send and receive time lies at or before the reference time, so both
    // interval edges rise with the drift: the offsets any fitting line allows run from the
    // lower edge at the smallest fitting drift to the upper edge at the largest.
    double drift_min = drift_ppm;
    double drift_max = drift_ppm;
    if (_exchanges.size() > 1) {
        drift_min = feasible_drift_edge(drift_ppm, -MAX_DRIFT_PPM);
        drift_max = feasible_drift_edge(drift_ppm, MAX_DRIFT_PPM);
        // Until the exchanges bound the drift (a few close together right after start),
        // the widest band sits at whichever end of the search range, -10000 ppm or so,
        // which then also extrapolates the offset badly. Take the fitting drift closest to
        // zero instead; the uncertainty below covers all of them either way. Exchanges
        // that pin the drift to a sliver at the very end of the range (only the rounding
        // of the stamps leaves any room) do bound it, so they keep the widest band.
        const double margin = MAX_DRIFT_PPM * 0.001;
        const double edge = MAX_DRIFT_PPM - margin;
        const bool reaches_end = drift_min <= -edge || drift_max >= edge;
        if (reaches_end && drift_max - drift_min > margin) {
            drift_ppm = std::clamp(0.0, drift_min, drift_max);
            interval(drift_ppm, lo, hi);
        }
    }

    // The estimate is the centre of the interval at the chosen drift. The band fits, so
    // the interval is not empty.
    const double centre = (lo + hi) / 2.0;
    double reach = (hi - lo) / 2.0;
    if (_exchanges.size() > 1) {
        double lo_min, hi_ignored, lo_ignored, hi_max;
        interval(drift_min, lo_min, hi_ignored);
        interval(drift_max, lo_ignored, hi_max);
        reach = std::max({reach, centre - lo_min, hi_max - centre});
    }

    const double rounded_centre = std::round(centre);
    // Round up and include the rounding of the offset to cover every fitting line.
    const double uncertainty = std::ceil(reach + std::abs(rounded_centre - centre));
    _estimate = {};
    _estimate.exchanges = static_cast<uint32_t>(_exchanges.size());
    if (!fits_int64(rounded_centre) || !fits_int64(uncertainty)) {
        return;
    }
    const auto correction = static_cast<int64_t>(rounded_centre);
    if (!sum_fits(_base_ns, correction)) {
        return;
    }
    _estimate.valid = _estimate.exchanges >= MIN_EXCHANGES;
    _estimate.local_ns = _ref_ns;
    _estimate.offset_ns = _base_ns + correction;
    _estimate.drift_ppm = drift_ppm;
    _estimate.uncertainty_ns = static_cast<int64_t>(uncertainty);
}

void TimesyncEstimator::set_reference()
{
    // The latest time any exchange of the window bounds the line at, so that all bounds
    // lie at or before it: the newest exchange's receive time, as replies come in order,
    // but taken as the maximum so that one added out of order is covered as well.
    _ref_ns = _exchanges.front().local_recv_ns;
    for (const auto& e : _exchanges) {
        _ref_ns = std::max(_ref_ns, e.local_recv_ns);
    }
    const auto& newest = _exchanges.back();
    _base_ns = newest.remote_ns - newest.local_recv_ns;
}

int64_t TimesyncEstimator::to_remote(const Estimate& estimate, int64_t local_ns)
{
    const double dt = static_cast<double>(local_ns - estimate.local_ns);
    return local_ns + estimate.offset_ns +
           static_cast<int64_t>(std::llround(dt * estimate.drift_ppm * 1e-6));
}

int64_t TimesyncEstimator::to_local(const Estimate& estimate, int64_t remote_ns)
{
    // remote = local + offset + drift * (local - local_ref), solved for local.
    const int64_t remote_ref = estimate.local_ns + estimate.offset_ns;
    const double dt_remote = static_cast<double>(remote_ns - remote_ref);
    return estimate.local_ns +
           static_cast<int64_t>(std::llround(dt_remote / (1.0 + estimate.drift_ppm * 1e-6)));
}

} // namespace mavsdk
