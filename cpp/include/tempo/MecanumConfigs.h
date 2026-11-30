#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "tempo/detail/ConfigUnits.h"
#include "tempo/detail/NumberText.h"
#include "tempo/detail/Offsets.h"

namespace tempo {

namespace detail { class ConfigAssembler; }

namespace detail {

inline double require_mecanum_margin(double margin) {
    if (!std::isfinite(margin) || margin < 0.0 || margin >= 1.0) {
        throw std::invalid_argument(
            "[Tempo] mecanum margin must be finite, at least 0 and below 1");
    }
    return margin;
}

inline double require_strafe_efficiency(double efficiency) {
    if (!std::isfinite(efficiency) || efficiency <= 0.0 || efficiency > 1.0) {
        throw std::invalid_argument(
            "[Tempo] mecanum strafe efficiency must be above 0 and at most 1; got "
            + number_text(efficiency));
    }
    return efficiency;
}

/// the four offsets, FL, FR, BL, BR, checked wheel by wheel.
inline const std::vector<std::array<double, 2>>& require_wheel_offsets(
        const std::vector<std::array<double, 2>>& offsets_m) {
    static constexpr const char* kWheels[] = {
        "front-left", "front-right", "back-left", "back-right"};
    if (offsets_m.size() != 4) {
        throw std::invalid_argument(
            "[Tempo] mecanum wheel offsets are four, FL, FR, BL, BR; got "
            + std::to_string(offsets_m.size()));
    }
    for (std::size_t i = 0; i < 4; ++i) {
        if (!std::isfinite(offsets_m[i][0]) || !std::isfinite(offsets_m[i][1])) {
            throw std::invalid_argument(std::string(
                "[Tempo] mecanum wheel offsets must be finite; the ") + kWheels[i]
                + " offset is not");
        }
    }
    return offsets_m;
}

}  // namespace detail

/// the mecanum settings of a `Mecanum` drivetrain, `detail::RobotConfig::mecanum`.
struct MecanumSettings {
    /// the share of commanded sideways speed the wheels deliver, in (0, 1]; the
    /// planner limits speed by direction relative to the robot with it, so a
    /// strafe runs slower than a forward drive.
    double strafe_efficiency = 0.8;
    /// the four wheel positions FL, FR, BL, BR in the robot frame (+x forward,
    /// +y left, meters), or empty when not given. The planner shares wheel speed
    /// with turning about the largest |x| + |y| among them, and takes that
    /// radius from the footprint without them.
    std::optional<std::vector<std::array<double, 2>>> wheel_offsets_m;
    /// Fraction of wheel speed and acceleration held for battery sag and roller slip.
    double mecanum_margin = 0.0;

    /// the turning radius the planner shares wheel speed with: the largest
    /// |x| + |y| over the wheel offsets, or empty without them.
    ///
    /// @return the turning radius in meters, or empty
    std::optional<double> turn_radius_m() const {
        if (!wheel_offsets_m) return std::nullopt;
        double radius = 0.0;
        for (const auto& offset : *wheel_offsets_m) {
            radius = std::max(radius, std::abs(offset[0]) + std::abs(offset[1]));
        }
        return radius;
    }
};

/// a mecanum drivetrain. Holonomic: Tempo emits robot-relative chassis speeds and
/// the robot's `MecanumDriveKinematics` turns them into wheel speeds. The planner
/// limits speed by direction relative to the robot, so strafing runs slower than
/// driving forward, and the wheels share their speed between translation and
/// turning. Mecanum has no steerable modules to derive limits from, so pair it
/// with `TempoConfig::with_limits(...)`.
///
/// ```cpp
/// auto mecanum = tempo::MecanumConfigs{}
///     .strafe_efficiency(0.75)
///     .wheel_offsets({{0.3, 0.3}, {0.3, -0.3}, {-0.3, 0.3}, {-0.3, -0.3}});
/// ```
///
/// Without `wheel_offsets`, the planner takes the turning radius from the footprint.
class MecanumConfigs {
public:
    /// the share of commanded sideways speed a mecanum wheel delivers when unset.
    static constexpr double kDefaultStrafeEfficiency = 0.8;

    /// a mecanum drivetrain, strafing at the default efficiency (0.8).
    MecanumConfigs() = default;

    /// fraction of wheel speed and acceleration held for battery sag and roller slip.
    ///
    /// @param value the fraction held back, in [0, 1); 0 by default
    /// @return this `MecanumConfigs`, for chaining
    /// @throws std::invalid_argument if `value` is outside [0, 1)
    MecanumConfigs& margin(double value) & {
        settings_.mecanum_margin = detail::require_mecanum_margin(value);
        return *this;
    }
    TEMPO_DETAIL_CHAIN(MecanumConfigs, margin, (double value), (value))

    /// the share of commanded sideways speed the wheels deliver, since the
    /// rollers slip when strafing. Finite, above 0 and at most 1; default 0.8.
    /// Measure it by commanding a pure strafe and dividing the speed the robot
    /// reaches by the speed commanded.
    ///
    /// @param value the share of commanded sideways speed delivered, in (0, 1]
    /// @return this `MecanumConfigs`, for chaining
    /// @throws std::invalid_argument if `value` is outside (0, 1]
    MecanumConfigs& strafe_efficiency(double value) & {
        settings_.strafe_efficiency = detail::require_strafe_efficiency(value);
        return *this;
    }
    TEMPO_DETAIL_CHAIN(MecanumConfigs, strafe_efficiency, (double value), (value))

    /// the four wheel positions {x, y} FL, FR, BL, BR in the robot frame (+x
    /// forward, +y left, meters). The planner takes the turning radius, the
    /// largest |x| + |y| over the wheels, from them; without them it uses the
    /// footprint.
    ///
    /// @param offsets_m the four wheel positions {x, y} FL, FR, BL, BR in the robot frame, in meters
    /// @return this `MecanumConfigs`, for chaining
    /// @throws std::invalid_argument if there are not four offsets, or one is not finite
    MecanumConfigs& wheel_offsets(std::vector<std::array<double, 2>> offsets_m) & {
        detail::require_wheel_offsets(offsets_m);
        settings_.wheel_offsets_m = std::move(offsets_m);
        return *this;
    }
    TEMPO_DETAIL_CHAIN(MecanumConfigs, wheel_offsets,
                       (std::vector<std::array<double, 2>> offsets_m), (std::move(offsets_m)))

    /// the four wheel positions as {x, y} pairs in meters.
    ///
    /// @param front_left the front-left wheel
    /// @param front_right the front-right wheel
    /// @param back_left the back-left wheel
    /// @param back_right the back-right wheel
    /// @return this `MecanumConfigs`, for chaining
    /// @throws std::invalid_argument if an offset is not finite
    MecanumConfigs& wheel_offsets(std::array<double, 2> front_left, std::array<double, 2> front_right,
                                  std::array<double, 2> back_left, std::array<double, 2> back_right) & {
        return wheel_offsets(std::vector<std::array<double, 2>>{front_left, front_right, back_left,
                                                                back_right});
    }
    TEMPO_DETAIL_CHAIN(MecanumConfigs, wheel_offsets,
                       (std::array<double, 2> front_left, std::array<double, 2> front_right,
                        std::array<double, 2> back_left, std::array<double, 2> back_right),
                       (front_left, front_right, back_left, back_right))

    /// the four wheel positions as WPILib `Translation2d`.
    ///
    /// @param front_left the front-left wheel
    /// @param front_right the front-right wheel
    /// @param back_left the back-left wheel
    /// @param back_right the back-right wheel
    /// @return this `MecanumConfigs`, for chaining
    /// @throws std::invalid_argument if an offset is not finite
    template <detail::TranslationLike T>
    MecanumConfigs& wheel_offsets(const T& front_left, const T& front_right, const T& back_left,
                                  const T& back_right) & {
        return wheel_offsets(detail::offsets_of(
            std::array<T, 4>{front_left, front_right, back_left, back_right}));
    }
    template <detail::TranslationLike T>
    TEMPO_DETAIL_CHAIN(MecanumConfigs, wheel_offsets,
                       (const T& front_left, const T& front_right, const T& back_left,
                        const T& back_right),
                       (front_left, front_right, back_left, back_right))

    /// the four wheel positions as one array of WPILib `Translation2d`.
    ///
    /// @param offsets the four wheel positions, FL, FR, BL, BR
    /// @return this `MecanumConfigs`, for chaining
    /// @throws std::invalid_argument if there are not four offsets, or one is not finite
    template <detail::TranslationRange R>
    MecanumConfigs& wheel_offsets(const R& offsets) & {
        return wheel_offsets(detail::offsets_of(offsets));
    }
    template <detail::TranslationRange R>
    TEMPO_DETAIL_CHAIN(MecanumConfigs, wheel_offsets, (const R& offsets), (offsets))

private:
    MecanumSettings settings_;
    friend class detail::ConfigAssembler;
};

}  // namespace tempo
