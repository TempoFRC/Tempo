#pragma once

// auto-regression helper, turn the deterministic TempoSimulator into a CI
// guardrail. `assert_path` throws std::runtime_error (with a descriptive message)
// if a path fails to complete or breaches a time / tracking-error / end-distance
// budget. Header-only and WPILib-free. C++ parity with Python `tempo.sim.assert_path`.
//
//   tempo::detail::assert_path(start, end, tempo::Alliance::Blue,
//                              {.max_duration_s = 4.0,
//                               .max_tracking_error_m = 0.15,
//                               .end_within_m = 0.10});

#include <cmath>
#include <limits>
#include <optional>
#include <sstream>
#include <stdexcept>

#include "tempo/Alliance.h"
#include "tempo/Types.h"
#include "tempo/sim/TempoSimulator.h"

namespace tempo {
namespace detail {

/// Budget for assert_path; only the engaged (non-nullopt) limits are checked.
struct PathBudget {
    std::optional<double> max_duration_s;
    std::optional<double> max_tracking_error_m;
    std::optional<double> end_within_m;
    /// the heading the robot turns to by the end of the run, radians; unset
    /// holds the start heading.
    std::optional<double> end_heading_rad;
    double drift_stdev_per_tick_m = 0.0;
};

/// simulate start -> end and assert it meets `budget`. Throws std::runtime_error
/// on any breach (or a planning failure); returns the completed simulator.
inline TempoSimulator assert_path(const detail::Pose2d& start_pose, const detail::Point2d& end_point,
                                  Alliance alliance, const PathBudget& budget = {}) {
    TempoSimulator sim(start_pose, end_point, alliance, budget.end_heading_rad,
                       budget.drift_stdev_per_tick_m);

    auto fail = [&](const std::string& msg) {
        std::ostringstream os;
        os << "path (" << start_pose.x_m << ", " << start_pose.y_m << ") -> ("
           << end_point.x_m << ", " << end_point.y_m << "): " << msg;
        throw std::runtime_error(os.str());
    };

    try {
        sim.run();
    } catch (const std::exception& e) {
        fail(std::string("did not complete (no path found): ") + e.what());
    }

    const auto& frames = sim.frames();
    if (frames.empty() || !frames.back().complete)
        fail("did not complete (hit the 30 s safety cap)");

    if (budget.max_duration_s && sim.duration_s() > *budget.max_duration_s)
        fail("took " + std::to_string(sim.duration_s()) + " s, over budget "
             + std::to_string(*budget.max_duration_s) + " s");

    if (budget.max_tracking_error_m && sim.max_tracking_error_m() > *budget.max_tracking_error_m)
        fail("peak tracking error " + std::to_string(sim.max_tracking_error_m())
             + " m over budget " + std::to_string(*budget.max_tracking_error_m) + " m");

    if (budget.end_within_m) {
        detail::Pose2d f = sim.final_pose();
        double dist = std::hypot(f.x_m - end_point.x_m, f.y_m - end_point.y_m);
        if (dist > *budget.end_within_m)
            fail("ended " + std::to_string(dist) + " m from target, budget "
                 + std::to_string(*budget.end_within_m) + " m");
    }

    return sim;
}

}  // namespace detail
}  // namespace tempo
