#pragma once

#include <cstddef>
#include <cstdint>
#include <deque>
#include <optional>

#include "mavsdk_export.h"

namespace mavsdk {

/**
 * Estimates the offset and drift between the local clock and a remote clock from
 * TIMESYNC exchanges, without assuming that both legs of the round trip take equally long.
 *
 * Every exchange bounds the true offset (remote minus local), at the times the bounds hold:
 *
 *     offset(local_send)  <=  remote - local_send
 *     offset(local_recv)  >=  remote - local_recv
 *
 * whatever the link asymmetry and whenever within the round trip the remote stamps the
 * request. A remote that stamps its receive time late (ArduPilot stamps when its main loop
 * gets to the message, up to a whole loop after arrival) moves the round-trip midpoint by
 * half that wait, but never breaks the bounds. The estimator fits the line
 * offset(t) = offset + drift * t that passes between all bounds in the window with the
 * widest margin and reports the centre of the remaining interval at the newest receive
 * time. The uncertainty covers every line that fits, so the true offset is never further
 * away.
 *
 * If no line fits (a clock stepped, e.g. the autopilot rebooted), the oldest exchanges are
 * dropped until one does.
 */
class MAVSDK_TEST_EXPORT TimesyncEstimator {
public:
    struct Exchange {
        int64_t local_send_ns; // local time just before the request was sent (ts1)
        int64_t remote_ns; // remote time at which it handled the request (tc1)
        int64_t local_recv_ns; // local time the reply was received
    };

    struct Estimate {
        bool valid{false};
        int64_t local_ns{0}; // local time the offset below refers to: the newest reply's
                             // receive time
        int64_t offset_ns{0}; // remote minus local, at local_ns
        double drift_ppm{0.0}; // how much faster the remote clock runs, in ppm
        int64_t uncertainty_ns{0}; // farthest the true offset at local_ns can be from offset_ns
        uint32_t exchanges{0}; // exchanges in the window
    };

    explicit TimesyncEstimator(int64_t window_ns = DEFAULT_WINDOW_NS);

    // Ignore exchanges whose timestamp order is invalid or whose offset bounds cannot
    // be represented as signed nanoseconds.
    void add(const Exchange& exchange);
    void reset();
    // The step of the local clock (e.g. a simulated clock that advances in whole
    // milliseconds): its stamps may be off from the true time by up to that much, so an
    // exchange with a zero round trip only pins the offset to within it. The default of
    // 1 ns takes the stamps as exact to their rounding. Set it before adding exchanges.
    void set_local_resolution_ns(int64_t resolution_ns);
    const Estimate& estimate() const { return _estimate; }

    static int64_t to_remote(const Estimate& estimate, int64_t local_ns);
    static int64_t to_local(const Estimate& estimate, int64_t remote_ns);

    static constexpr int64_t DEFAULT_WINDOW_NS = 60'000'000'000;
    static constexpr uint32_t MIN_EXCHANGES = 3;
    // Search range for the drift. Crystals are within 100 ppm; a ceramic resonator was
    // measured at 860 ppm on an ArduPilot H7 board.
    static constexpr double MAX_DRIFT_PPM = 10000.0;

private:
    // Feasible interval [lo, hi] of the offset at the reference time _ref_ns for a given
    // drift, relative to _base_ns, using the exchanges from index first on. Each bound is
    // widened by _slack_ns for the rounding and resolution of the stamps.
    void interval(double drift_ppm, double& lo, double& hi, size_t first = 0) const;
    double width(double drift_ppm, size_t first = 0) const;
    double best_drift(size_t first = 0) const;
    // Drift of the line through the oldest and newest zero-round-trip exchanges from index
    // first on, if there are two.
    std::optional<double> exact_drift(size_t first) const;
    // Whether a band of this width fits. The one test for both the fit and the search for
    // the range of drifts that fit, so the uncertainty covers exactly the lines the fit
    // accepts. interval() already allows for the rounding of the stamps.
    static bool band_fits(double width) { return width >= 0.0; }
    // Every stamp is a whole number of nanoseconds, so an offset bound, the difference of
    // two stamps, can be off by up to this much.
    static constexpr double ROUNDING_NS = 1.0;
    // Drops the fewest oldest exchanges that make the rest fit a line again.
    void drop_inconsistent();
    // Drift between inside (fits) and outside where the band closes.
    double feasible_drift_edge(double inside, double outside) const;
    void update();
    // Sets _ref_ns and _base_ns from the exchanges in the window.
    void set_reference();

    int64_t _window_ns;
    std::deque<Exchange> _exchanges{};
    int64_t _base_ns{0};
    // Time the offsets are computed at: the latest receive time in the window.
    int64_t _ref_ns{0};
    // How far interval() widens each bound: ROUNDING_NS, plus the local resolution if
    // that is coarser than a nanosecond.
    double _slack_ns{ROUNDING_NS};
    Estimate _estimate{};
};

} // namespace mavsdk
