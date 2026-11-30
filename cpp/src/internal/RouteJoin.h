#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <optional>

#include "tempo/Types.h"

namespace tempo::detail {

/// the test a route after an auto's first runs as it starts: true when `live`
/// misses `start` by more than `translation_tolerance_m`, or, with
/// `compare_heading` on a holonomic drive, by more than
/// `heading_tolerance_rad` of heading. The tolerances are the arrival
/// tolerance of the route that just ended, the one that route itself accepted
/// as arriving; with no route before the join, the configured default arrival
/// tolerance. A `differential` drive's connecting drive ends on arriving in
/// position, with its heading along its path, so it cannot correct a heading
/// alone and the heading is not compared. Both poses are in the route's
/// runtime frame. A pose with any component not finite never needs a
/// connecting drive: there is nothing to plan from. After a route that ended
/// moving into this one, the robot also counts as at the start while it passes
/// through it within that route's moving handover distance. The same test runs
/// in Java (`RouteJoin.needsConnector`) and Python.
/// whether the join compares headings at all: whenever the next route's first
/// waypoint names a heading, unless the robot last drove a route that ends on
/// a dynamic heading (`previous_end_static` false). A route whose first
/// waypoint names no heading starts from the heading the robot has, so it is
/// joined by position alone. `tests/fixtures/sequencing/routeJoins.json` holds
/// the cases all three bindings read (Java `RouteJoin.comparesHeading`).
inline bool compares_heading(bool previous_end_static, bool next_start_free) {
    return previous_end_static && !next_start_free;
}

/// `flow` is how the route before the join flowed into this one: the
/// field-frame velocity it left the robot with (`flow[0]`, `flow[1]`) and its
/// last leg's moving handover distance (`flow[3]`), or empty where it ended at
/// rest. Such a robot passes through the start while it stands within that
/// distance of it along its travel and across it: the parts of its offset
/// beyond that distance, along and across, are compared with the translation
/// tolerance as one distance. A travel at rest or not finite compares as no
/// flow. The core makes the same test (its `route_join`) as the route before
/// chooses whether to end moving.
inline bool needs_connector(const detail::Pose2d& live, const detail::Pose2d& start, bool compare_heading,
                            bool differential, double translation_tolerance_m,
                            double heading_tolerance_rad,
                            const std::optional<std::array<double, 5>>& flow = std::nullopt) {
    const auto finite = [](const detail::Pose2d& pose) {
        return std::isfinite(pose.x_m) && std::isfinite(pose.y_m) &&
               std::isfinite(pose.heading_rad);
    };
    if (!finite(live) || !finite(start)) return false;
    // a gap measured at the tolerance itself still meets.
    constexpr double kSlack = 1e-12;
    const double dx = live.x_m - start.x_m;
    const double dy = live.y_m - start.y_m;
    double distance = std::hypot(dx, dy);
    if (flow) {
        const double speed = std::hypot((*flow)[0], (*flow)[1]);
        const double reach = (*flow)[3];
        if (std::isfinite(speed) && speed > 0.0 && std::isfinite(reach)) {
            const double along = (dx * (*flow)[0] + dy * (*flow)[1]) / speed;
            const double across = (dy * (*flow)[0] - dx * (*flow)[1]) / speed;
            const double excused = std::max(reach, 0.0);
            distance = std::hypot(std::max(std::abs(along) - excused, 0.0),
                                  std::max(std::abs(across) - excused, 0.0));
        }
    }
    if (distance > translation_tolerance_m + kSlack) return true;
    if (!compare_heading || differential) return false;
    const double error = live.heading_rad - start.heading_rad;
    return std::abs(std::atan2(std::sin(error), std::cos(error)))
        > heading_tolerance_rad + kSlack;
}

}  // namespace tempo::detail
