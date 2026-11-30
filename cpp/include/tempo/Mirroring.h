#pragma once

#include <cmath>
#include <limits>
#include <numbers>

#include "Types.h"

namespace tempo {

namespace detail {

/// wrap an angle to [-π, π] with the core's wrap_pi arithmetic, so a flip
/// returns the core's bits (the cases in
/// tests/fixtures/api/mirroredHeadings.json). An angle in range comes back
/// unchanged. Any other finite angle takes std::fmod by 2π, which is exact,
/// and one correction by 2π. A non-finite angle comes back NaN, which the
/// host's finite-pose checks refuse; the core maps it to 0. AimEvaluator
/// keeps the same wrap. The Java wrap matches it on every angle; Python's
/// matches on every finite angle and on NaN, and raises ValueError for an
/// infinite one.
inline double mirror_wrap_pi(double a) {
    if (a >= -std::numbers::pi && a <= std::numbers::pi) {
        return a;
    }
    if (!std::isfinite(a)) {
        return std::numeric_limits<double>::quiet_NaN();
    }
    constexpr double tau = 2.0 * std::numbers::pi;
    const double r = std::fmod(a, tau);
    if (r > std::numbers::pi) {
        return r - tau;
    }
    if (r < -std::numbers::pi) {
        return r + tau;
    }
    return r;
}

/// the centerRotate flip of a point: a 180° rotation about `center`.
inline Point2d mirror(const Point2d& p, const Point2d& center) {
    return {2.0 * center.x_m - p.x_m, 2.0 * center.y_m - p.y_m};
}

inline Pose2d mirror(const Pose2d& p, const Point2d& center) {
    return {2.0 * center.x_m - p.x_m,
            2.0 * center.y_m - p.y_m,
            mirror_wrap_pi(p.heading_rad + std::numbers::pi)};
}

/// the flip for a pack's symmetry code (tempo_pack_symmetry): 0 rotational, 1
/// mirror, 2 none (treated as rotational, matching the core). Mirror reflects
/// across x = cx: y preserved, headings map theta -> pi - theta.
inline Point2d mirror(const Point2d& p, const Point2d& center, int symmetry) {
    if (symmetry == 1) {
        return {2.0 * center.x_m - p.x_m, p.y_m};
    }
    return mirror(p, center);
}

inline Pose2d mirror(const Pose2d& p, const Point2d& center, int symmetry) {
    if (symmetry == 1) {
        return {2.0 * center.x_m - p.x_m, p.y_m, mirror_wrap_pi(std::numbers::pi - p.heading_rad)};
    }
    return mirror(p, center);
}

}  // namespace detail

/// Alliance-mirror transform (centerRotate): a 180° rotation about the field
/// center. `x' = 2*cx - x`, `y' = 2*cy - y`, `theta' = theta + pi`. Header-only;
/// mirrors the Java / Python `Mirroring` helpers. Points and centers are WPILib
/// Translation2d, poses WPILib Pose2d; each flip returns the type it was given.
struct Mirroring {
    /// a point rotated 180 degrees about `center`.
    ///
    /// @param p the point to flip
    /// @param center the field's mirroring center
    /// @return the flipped point
    template <detail::TranslationLike T, detail::TranslationLike C>
    static T flip(const T& p, const C& center) {
        return detail::make_point<T>(detail::mirror(detail::point_of(p), detail::point_of(center)));
    }

    /// a pose rotated 180 degrees about `center`, its heading turned by pi.
    ///
    /// @param p the pose to flip
    /// @param center the field's mirroring center
    /// @return the flipped pose
    template <detail::PoseLike P, detail::TranslationLike C>
    static P flip(const P& p, const C& center) {
        return detail::make_pose<P>(detail::mirror(detail::pose_of(p), detail::point_of(center)));
    }

    /// the flip for a pack's symmetry code: 0 rotational, 1 mirror, 2 none
    /// (treated as rotational, matching the core). Mirror reflects across the
    /// line x = cx and keeps y.
    ///
    /// @param p the point to flip
    /// @param center the field's mirroring center
    /// @param symmetry the pack's symmetry code
    /// @return the flipped point
    template <detail::TranslationLike T, detail::TranslationLike C>
    static T flip(const T& p, const C& center, int symmetry) {
        return detail::make_point<T>(
            detail::mirror(detail::point_of(p), detail::point_of(center), symmetry));
    }

    /// the flip of a pose for a pack's symmetry code: 0 rotational, 1 mirror,
    /// 2 none (treated as rotational, matching the core). Mirror reflects
    /// across the line x = cx, keeps y and maps a heading theta -> pi - theta.
    ///
    /// @param p the pose to flip
    /// @param center the field's mirroring center
    /// @param symmetry the pack's symmetry code
    /// @return the flipped pose
    template <detail::PoseLike P, detail::TranslationLike C>
    static P flip(const P& p, const C& center, int symmetry) {
        return detail::make_pose<P>(
            detail::mirror(detail::pose_of(p), detail::point_of(center), symmetry));
    }

    /// flip a field-frame heading for a pack's symmetry code: theta -> pi -
    /// theta for mirror (1), theta + pi otherwise, wrapped to [-pi, pi].
    ///
    /// @param rad the heading, in radians
    /// @param symmetry the pack's symmetry code
    /// @return the flipped heading, in radians
    static double flip_heading(double rad, int symmetry) {
        return symmetry == 1 ? detail::mirror_wrap_pi(std::numbers::pi - rad) : flip_heading(rad);
    }

    /// flip a field-frame heading by π (independent of the pivot), wrapped to
    /// [-π, π].
    ///
    /// @param rad the heading, in radians
    /// @return the flipped heading, in radians
    static double flip_heading(double rad) {
        return detail::mirror_wrap_pi(rad + std::numbers::pi);
    }
};

} // namespace tempo
