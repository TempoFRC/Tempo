#pragma once

#include <array>
#include <limits>
#include <string>
#include <vector>

#include "tempo/MeasuredConfigs.h"

namespace tempo {

/// what a calibration auto (`TempoCalibration::Routine`) measured so far. Values not measured are NaN.
/// Mirrors Java `com.tempo.TempoCalibrationResult`.
struct TempoCalibrationResult {
    /// the routine that last ended, by name (`wheelRadius`, `lag`,
    /// `translation`, `rotation`, `turning`, `topSpeed`), empty before one
    /// has.
    std::string routine;
    /// whether the calibration has ended, every routine run or stopped early.
    bool finished = false;
    /// the measured top speed (m/s).
    double max_velocity_mps = std::numeric_limits<double>::quiet_NaN();
    /// the measured acceleration (m/s^2).
    double max_acceleration_mps2 = std::numeric_limits<double>::quiet_NaN();
    /// the measured braking deceleration (m/s^2).
    double max_deceleration_mps2 = std::numeric_limits<double>::quiet_NaN();
    /// the measured top turn rate in place (rad/s).
    double max_angular_velocity_rad_s = std::numeric_limits<double>::quiet_NaN();
    /// the measured angular acceleration in place (rad/s^2).
    double max_angular_acceleration_rad_s2 = std::numeric_limits<double>::quiet_NaN();
    /// the measured command lag (s).
    double lag_s = std::numeric_limits<double>::quiet_NaN();
    /// the measured steering lag of a swerve drive (s).
    double steering_lag_s = std::numeric_limits<double>::quiet_NaN();
    /// the measured wheel radius (m).
    double wheel_radius_m = std::numeric_limits<double>::quiet_NaN();
    /// the acceleration curve, `{speed, acceleration}` per point (m/s, m/s^2).
    std::vector<std::array<double, 2>> acceleration;
    /// the turning headroom, `{speed, rate, acceleration}` per point (m/s,
    /// rad/s, rad/s^2).
    std::vector<std::array<double, 3>> turning;
    /// the readings at a configured limit the routines kept to
    /// (`TempoCalibration::Routine::respect_limits()`), by their `measured`
    /// key, such as `maxVelocityMps`: the robot may reach more.
    std::vector<std::string> capped;
    /// where the space ended every drive below the top speed, the fastest
    /// speed the acceleration was measured at (m/s); the curve above it and
    /// the top speed are estimated. NaN where the drives reached the top
    /// speed.
    double extrapolated_above_mps = std::numeric_limits<double>::quiet_NaN();
    /// the printed report, with the config line.
    std::string report;
    /// the result as saved (`tempo.calibration/v1`).
    std::string json;

    /// the measured limits, to hand to `TempoConfig::with_measured(...)`.
    ///
    /// @return the limits parsed from `json`
    MeasuredConfigs limits() const { return MeasuredConfigs::from_json(json); }
};

}  // namespace tempo
