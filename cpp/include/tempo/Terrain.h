#pragma once

#include <cmath>
#include <optional>
#include <stdexcept>
#include <string>
#include "Types.h"

namespace tempo {

/// a crossable terrain feature from the loaded game pack, referenced by its
/// TOML `id`.
///
/// used with `Composer::cross(Terrain)` to declare an ordered terrain crossing.
/// the id is resolved against the game pack when the route is built and an
/// unknown id throws.
///
/// ```cpp
/// .cross(Terrain::named("bumpLeft"))
/// .cross(Terrain::named("bumpLeft").crossing_depth(1.0))
/// ```
class Terrain {
public:
    /// the terrain with the given game-pack `id` (the TOML `[[terrain]] id` field).
    ///
    /// @param id the terrain's `id` in the game pack; not empty
    /// @return a reference to that terrain
    /// @throws std::invalid_argument if `id` is empty
    static Terrain named(std::string id) {
        if (id.empty()) {
            throw std::invalid_argument("terrain id must not be blank");
        }
        return Terrain(std::move(id));
    }

    /// the game-pack id this refers to.
    ///
    /// @return the terrain id
    const std::string& id() const { return id_; }

    /// move an automatic off-line crossing inward by this distance in meters.
    /// Depth is measured from the near-edge crossing point toward the terrain
    /// centroid and clamped there. Direct legs already crossing the terrain are
    /// unchanged. Positive depth cannot be combined with a target.
    ///
    /// @param depth_m distance inward from the near edge, in meters; 0 is the edge itself
    /// @return a new `Terrain` with the depth set
    /// @throws std::invalid_argument if the depth is negative or not finite, or is positive and a
    ///     target is set
    Terrain crossing_depth(double depth_m) const {
        validate_depth(depth_m);
        if (depth_m > 0 && target_) {
            throw std::invalid_argument("[Tempo] positive crossing depth cannot be combined with a target");
        }
        Terrain result = *this;
        result.crossing_depth_m_ = depth_m;
        return result;
    }

    /// require this position, in meters, while holding the crossing's entry heading.
    ///
    /// @param x_m field x of the point the crossing passes through, in meters
    /// @param y_m field y of the point the crossing passes through, in meters
    /// @return a new `Terrain` with the target set
    Terrain target(double x_m, double y_m) const {
        if (crossing_depth_m_ > 0) {
            throw std::invalid_argument("[Tempo] positive crossing depth cannot be combined with a target");
        }
        if (!std::isfinite(x_m) || !std::isfinite(y_m)) {
            throw std::invalid_argument("[Tempo] crossing target coordinates must be finite");
        }
        Terrain result = *this;
        result.target_ = detail::Point2d{x_m, y_m};
        result.heading_rad_.reset();
        return result;
    }

    /// require this position and hold a fixed heading in radians while crossing.
    ///
    /// @param x_m field x of the point the crossing passes through, in meters
    /// @param y_m field y of the point the crossing passes through, in meters
    /// @param heading_rad heading held through the crossing, in radians
    /// @return a new `Terrain` with the target set
    Terrain target(double x_m, double y_m, double heading_rad) const {
        Terrain result = target(x_m, y_m);
        if (!std::isfinite(heading_rad)) {
            throw std::invalid_argument("[Tempo] crossing heading must be finite");
        }
        result.heading_rad_ = heading_rad;
        return result;
    }

    /// require this field position, a WPILib Translation2d, while holding the
    /// crossing's entry heading.
    ///
    /// @param point field position the crossing passes through, in meters
    /// @return a new `Terrain` with the target set
    template <detail::TranslationLike T>
    Terrain target(const T& point) const {
        const detail::Point2d p = detail::point_of(point);
        return target(p.x_m, p.y_m);
    }

    /// require this field position, a WPILib Translation2d, and hold the given
    /// heading in radians while crossing.
    ///
    /// @param point field position the crossing passes through, in meters
    /// @param heading_rad heading held through the crossing, in radians
    /// @return a new `Terrain` with the target set
    template <detail::TranslationLike T>
    Terrain target(const T& point, double heading_rad) const {
        const detail::Point2d p = detail::point_of(point);
        return target(p.x_m, p.y_m, heading_rad);
    }

    /// require a WPILib Pose2d's position and heading while crossing.
    ///
    /// @param pose field position and heading held through the crossing
    /// @return a new `Terrain` with the target set
    template <detail::PoseLike P>
    Terrain target(const P& pose) const {
        const detail::Pose2d p = detail::pose_of(pose);
        return target(p.x_m, p.y_m, p.heading_rad);
    }

    /// require a WPILib Pose2d's position and replace its heading with the
    /// given radians.
    ///
    /// @param pose field position the crossing passes through; its rotation is ignored
    /// @param heading_rad heading held through the crossing, in radians
    /// @return a new `Terrain` with the target set
    template <detail::PoseLike P>
    Terrain target(const P& pose, double heading_rad) const {
        const detail::Pose2d p = detail::pose_of(pose);
        return target(p.x_m, p.y_m, heading_rad);
    }

    /// the fixed heading held through the crossing, empty to hold the entry heading.
    ///
    /// @return the heading in radians, or empty
    const std::optional<double>& heading_rad() const { return heading_rad_; }

private:
    friend class Composer;
    friend struct detail::GeometryAccess;

    const std::optional<detail::Point2d>& target_point() const { return target_; }

    static void validate_depth(double depth_m) {
        if (!std::isfinite(depth_m) || depth_m < 0) {
            throw std::invalid_argument("[Tempo] crossing depth must be finite and >= 0");
        }
        if (!std::isfinite(2 * depth_m)) {
            throw std::invalid_argument("[Tempo] crossing depth is too large");
        }
    }

    void validate_crossing() const {
        validate_depth(crossing_depth_m_);
        if (crossing_depth_m_ > 0 && target_) {
            throw std::invalid_argument("[Tempo] positive crossing depth cannot be combined with a target");
        }
        if (heading_rad_ && !target_) {
            throw std::invalid_argument("[Tempo] crossing heading requires a target");
        }
    }

    explicit Terrain(std::string id) : id_(std::move(id)) {}
    std::string id_;
    std::optional<detail::Point2d> target_;
    std::optional<double> heading_rad_;
    double crossing_depth_m_ = 0;
};

} // namespace tempo
