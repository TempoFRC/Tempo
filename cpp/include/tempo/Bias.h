#pragma once

#include <cmath>
#include <concepts>
#include <stdexcept>

#include "detail/CoreMath.h"

// WPILib units overloads of Bias::Toward. The core stays WPILib-free: the
// overloads exist only when the season's units headers are on the include
// path, as they are in every robot project. TEMPO_WPILIB_YEAR, when defined,
// picks the season the same way include/tempo/wpi/WpiCompat.h does.
#ifndef TEMPO_BIAS_UNITS_SEASON
#  if defined(__has_include)
#    if (!defined(TEMPO_WPILIB_YEAR) || TEMPO_WPILIB_YEAR >= 2027) \
        && __has_include(<wpi/units/angle.hpp>) && __has_include(<wpi/units/length.hpp>)
#      define TEMPO_BIAS_UNITS_SEASON 2027
#    elif (!defined(TEMPO_WPILIB_YEAR) || TEMPO_WPILIB_YEAR < 2027) \
        && __has_include(<units/angle.h>) && __has_include(<units/length.h>)
#      define TEMPO_BIAS_UNITS_SEASON 2026
#    else
#      define TEMPO_BIAS_UNITS_SEASON 0
#    endif
#  else
#    define TEMPO_BIAS_UNITS_SEASON 0
#  endif
#endif

#if TEMPO_BIAS_UNITS_SEASON >= 2027
#include <wpi/units/angle.hpp>
#include <wpi/units/length.hpp>
#elif TEMPO_BIAS_UNITS_SEASON > 0
#include <units/angle.h>
#include <units/length.h>
#endif

namespace tempo {

/// a curve shape at one waypoint: the path passes through the waypoint heading
/// in `direction`, and `reach` is how far the curve's control point sits from
/// the waypoint on each side, as a control point does in a Bezier path. A longer
/// reach holds the direction longer and swings wider before the curve bends
/// toward its neighbors. The waypoint itself never moves.
///
/// one reach applies on both sides: the leg arriving at the waypoint ends along
/// the direction and the leg leaving it starts along it. A bias on a route's
/// last waypoint is the direction the robot arrives from. A bias on the start
/// pose, given to `Composer::start_at(pose, bias)`, is the direction the first
/// leg leaves the start in when the robot starts from rest. The direction is in
/// the field frame the route is authored in, and mirrors with the route for the
/// other alliance. A `CurveStyle::Straight` leg runs along its chord and takes
/// no bias, so a bias beside one shapes only the curved leg on its other side,
/// and only where the robot stops at the waypoint; driving through it, that leg
/// meets the straight one along its chord.
///
/// if the biased curve would collide, the core cuts the reach by 30%, up to
/// eight times, then tries it clamped to the neighboring route point, and keeps
/// the first shorter bias that clears, printing a warning that it was shortened. Only when none clears is the leg planned around the
/// obstacle without the bias, with a warning that it was dropped. A
/// differential drive takes a waypoint bias the same way; its start bias must
/// point along the start heading or straight back from it.
///
/// ```cpp
/// // plain numbers: radians and meters
/// route.to(5.0, 3.0, tempo::angles::deg(90), tempo::Bias::Toward(tempo::angles::deg(90), 0.5));
/// // unit types, where the WPILib units headers are on the include path
/// route.to(5.0, 3.0, tempo::Bias::Toward(30_deg, 0.8_m));
/// ```
class Bias {
public:
    /// the message thrown for a reach that is not positive and finite.
    static constexpr const char* kReachError = "Bias reach must be a positive, finite distance.";
    /// the message thrown for a direction that is not finite.
    static constexpr const char* kDirectionError = "Bias direction must be a finite angle.";

    /// a bias along `direction_rad` radians, with a reach of `reach_m` meters.
    ///
    /// @param direction_rad the direction the path passes through the waypoint
    ///     heading, in radians in the authored field frame
    /// @param reach_m how far the control point sits from the waypoint on each
    ///     side, in meters; positive
    /// @return the bias
    /// @throws std::invalid_argument if the direction is not finite or the reach
    ///     is not positive and finite
    static Bias Toward(double direction_rad, double reach_m) {
        return Bias(direction_rad, reach_m);
    }

    /// a bias along a rotation (a WPILib `Rotation2d`, or anything whose
    /// `Radians().value()` is radians), with a reach of `reach_m` meters.
    ///
    /// @param direction the direction the path passes through the waypoint
    ///     heading, in the authored field frame
    /// @param reach_m how far the control point sits from the waypoint on each
    ///     side, in meters; positive
    /// @return the bias
    /// @throws std::invalid_argument if the direction is not finite or the reach
    ///     is not positive and finite
    template <class Rotation>
        requires requires(const Rotation& r) {
            { r.Radians().value() } -> std::convertible_to<double>;
        }
    static Bias Toward(const Rotation& direction, double reach_m) {
        return Bias(static_cast<double>(direction.Radians().value()), reach_m);
    }

#if TEMPO_BIAS_UNITS_SEASON >= 2027
    /// the season's WPILib angle type, in radians.
    using radian_t = ::wpi::units::radian_t;
    /// the season's WPILib length type, in meters.
    using meter_t = ::wpi::units::meter_t;
#elif TEMPO_BIAS_UNITS_SEASON > 0
    /// the season's WPILib angle type, in radians.
    using radian_t = ::units::radian_t;
    /// the season's WPILib length type, in meters.
    using meter_t = ::units::meter_t;
#endif

#if TEMPO_BIAS_UNITS_SEASON > 0
    /// a bias along any angle unit (`30_deg`), with a reach in any length unit (`0.8_m`).
    ///
    /// @param direction the direction the path passes through the waypoint
    ///     heading, in the authored field frame
    /// @param reach how far the control point sits from the waypoint on each
    ///     side; positive
    /// @return the bias
    /// @throws std::invalid_argument if the direction is not finite or the reach
    ///     is not positive and finite
    static Bias Toward(radian_t direction, meter_t reach) {
        return Bias(direction.value(), reach.value());
    }

    /// a bias along any angle unit, with a reach of `reach_m` meters.
    ///
    /// @param direction the direction the path passes through the waypoint
    ///     heading, in the authored field frame
    /// @param reach_m how far the control point sits from the waypoint on each
    ///     side, in meters; positive
    /// @return the bias
    /// @throws std::invalid_argument if the direction is not finite or the reach
    ///     is not positive and finite
    static Bias Toward(radian_t direction, double reach_m) {
        return Bias(direction.value(), reach_m);
    }

    /// a bias along `direction_rad` radians, with a reach in any length unit.
    ///
    /// @param direction_rad the direction the path passes through the waypoint
    ///     heading, in radians in the authored field frame
    /// @param reach how far the control point sits from the waypoint on each
    ///     side; positive
    /// @return the bias
    /// @throws std::invalid_argument if the direction is not finite or the reach
    ///     is not positive and finite
    static Bias Toward(double direction_rad, meter_t reach) {
        return Bias(direction_rad, reach.value());
    }

    /// a bias along a rotation, with a reach in any length unit.
    ///
    /// @param direction the direction the path passes through the waypoint
    ///     heading, a WPILib Rotation2d in the authored field frame
    /// @param reach how far the control point sits from the waypoint on each
    ///     side; positive
    /// @return the bias
    /// @throws std::invalid_argument if the direction is not finite or the reach
    ///     is not positive and finite
    template <class Rotation>
        requires requires(const Rotation& r) {
            { r.Radians().value() } -> std::convertible_to<double>;
        }
    static Bias Toward(const Rotation& direction, meter_t reach) {
        return Bias(static_cast<double>(direction.Radians().value()), reach.value());
    }
#endif

    /// the direction, radians in the authored field frame.
    ///
    /// @return the direction, in radians
    double direction_rad() const { return direction_rad_; }
    /// how far the control point sits from the waypoint on each side, meters.
    ///
    /// @return the reach, in meters
    double reach_m() const { return reach_m_; }
    /// x of the field-frame vector `reach*cos(direction)`. The correctly rounded
    /// cosine keeps the vector bit-identical to the Java and Python bindings.
    ///
    /// @return the x component, in meters
    double dx_m() const { return reach_m_ * detail::core_cos(direction_rad_); }
    /// y of the field-frame vector `reach*sin(direction)`.
    ///
    /// @return the y component, in meters
    double dy_m() const { return reach_m_ * detail::core_sin(direction_rad_); }

    /// two biases are equal when their direction and reach are.
    bool operator==(const Bias&) const = default;

private:
    Bias(double direction_rad, double reach_m)
        : direction_rad_(direction_rad), reach_m_(reach_m) {
        if (!std::isfinite(direction_rad)) {
            throw std::invalid_argument(kDirectionError);
        }
        if (!std::isfinite(reach_m) || reach_m <= 0.0) {
            throw std::invalid_argument(kReachError);
        }
    }

    double direction_rad_;
    double reach_m_;
};

} // namespace tempo
