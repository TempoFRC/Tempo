#pragma once

#include <numbers>

namespace tempo {

/// angular rate factories for the rotation targeting surface (the turn rate
/// cap on `Composer::rotation_target` and `Composer::aim_target`).
///
/// the core C++ wrapper is WPILib-free, so, unlike the Java `Rates` class that
/// returns `AngularVelocity`, these are plain free functions returning
/// radians/sec. Keeps call sites unit-explicit: `rates::deg_per_sec(180)`,
/// `rates::rot_per_sec(2)`.
///
/// a rate is a magnitude, so nothing here is wrapped: `rot_per_sec(2)` is
/// two full turns per second. Headings live in `tempo::angles`, which the core
/// does wrap into [-pi, pi].
namespace rates {

/// an angular velocity in degrees/sec, returned in radians/sec.
///
/// @param degrees_per_second the rate, in degrees per second
/// @return the rate, in radians per second
inline double deg_per_sec(double degrees_per_second) {
    // one rounding of pi/180, then one product, as in angles::deg.
    return degrees_per_second * (std::numbers::pi / 180.0);
}

/// an angular velocity in radians/sec (identity).
///
/// @param radians_per_second the rate, in radians per second
/// @return the rate, in radians per second
inline double rad_per_sec(double radians_per_second) { return radians_per_second; }

/// an angular velocity in rotations/sec, returned in radians/sec.
///
/// @param rotations_per_second the rate, in full turns per second
/// @return the rate, in radians per second
inline double rot_per_sec(double rotations_per_second) {
    return rotations_per_second * 2.0 * std::numbers::pi;
}

} // namespace rates
} // namespace tempo
