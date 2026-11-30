#pragma once

#include <numbers>

namespace tempo {

/// heading factories for the rotation targeting surface
/// (`Composer::rotation_target`, a waypoint heading).
///
/// the core C++ wrapper is WPILib-free, so, unlike the Java `Angles` class that
/// returns `Rotation2d`, these are plain free functions returning radians. Keeps
/// call sites unit-explicit: `angles::deg(90)`, `angles::turn_fraction(0.25)`.
///
/// every angle here names a heading to face rather than an amount to spin. The core
/// wraps each commanded heading into [-pi, pi] before the follower reads it, so
/// `deg(450)` and `deg(90)` are the same target. Angular rates live in
/// `tempo::rates`, which wraps nothing.
namespace angles {

/// a heading from degrees, returned in radians.
///
/// @param degrees the heading, in degrees
/// @return the heading, in radians
inline double deg(double degrees) {
    // one rounding of pi/180, then one product, as Math.toRadians and math.radians
    // convert. Multiplying by pi first and dividing by 180 differs by an ulp on
    // some inputs.
    return degrees * (std::numbers::pi / 180.0);
}

/// a heading in radians (identity; for symmetry with `deg`).
///
/// @param radians the heading, in radians
/// @return the heading, in radians
inline double rad(double radians) { return radians; }

/// a heading from a fraction of a full turn, returned in radians. `0.25` faces a
/// quarter turn counter-clockwise, `-0.5` faces the opposite direction. The
/// value is returned unwrapped: `0.75` gives `1.5 * pi`. A route faces the same
/// heading as it does for `-0.25`.
///
/// @param fraction the heading, as a fraction of a full counter-clockwise turn
/// @return the heading, in radians
inline double turn_fraction(double fraction) {
    return fraction * 2.0 * std::numbers::pi;
}

} // namespace angles
} // namespace tempo
