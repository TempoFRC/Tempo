#pragma once

#include <cmath>
#include <vector>

#include "tempo/RobotFootprint.h"
#include "tempo/TempoConfig.h"
#include "tempo/Types.h"

namespace tempo::detail {

/// True for the 32-gon `RobotFootprint::circle(radius_m)` produces: an outline
/// the core's radius already describes, so a leg without an extension need
/// not carry it.
inline bool is_plain_circular_footprint(const std::vector<detail::Point2d>& vertices, double radius_m) {
    if (vertices.size() != 32 || !std::isfinite(radius_m) || radius_m <= 0.0) return false;
    for (const detail::Point2d& p : vertices) {
        if (std::abs(std::hypot(p.x_m, p.y_m) - radius_m) > 1e-9) return false;
    }
    return true;
}

/// the outline the core plans with: the config's vertices, or a 32-gon circle
/// of the clearance radius when it states none. Java requires a footprint and
/// Python resolves the same circle. The core builds its swept outline, and so
/// applies a leg's extension, only from vertices it was given, so a
/// radius-only config must still hand it some. A radius the core cannot use
/// yields no outline and is left for the core to refuse.
inline std::vector<detail::Point2d> resolved_footprint_vertices(const detail::RobotConfig& config) {
    if (!config.footprint_vertices.empty()) {
        std::vector<detail::Point2d> out;
        out.reserve(config.footprint_vertices.size());
        for (const auto& v : config.footprint_vertices) out.emplace_back(v[0], v[1]);
        return out;
    }
    if (!std::isfinite(config.robot_radius_m) || config.robot_radius_m <= 0.0) return {};
    return GeometryAccess::vertices(RobotFootprint::circle(config.robot_radius_m));
}

} // namespace tempo::detail
