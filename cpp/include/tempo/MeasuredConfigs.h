#pragma once

#include <array>
#include <filesystem>
#include <limits>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "detail/ConfigUnits.h"

namespace tempo {

namespace detail { class ConfigAssembler; }

/// limits measured on the robot by `TempoCalibration`. Each measured value
/// takes the place of the one Tempo derives from the motor, gearing, current
/// limit and wheel friction; a limit stated in `LimitsConfigs` stays a ceiling
/// over it. Routes plan their acceleration with the smaller of the measured
/// acceleration and deceleration, under the measured acceleration at each speed
/// where the drive speeds up, and a swerve leg that turns while it drives keeps
/// its speed plus its turn rate within the module speed fitted to the measured
/// turning headroom. Goes in `TempoConfig::with_measured(...)`.
///
/// Paste the block a calibration prints, or load the file it saved:
///
/// ```cpp
/// config.with_measured(tempo::MeasuredConfigs{}
///     .max_velocity(3.962).max_acceleration(8.104)
///     .acceleration_at(1.21, 8.104).acceleration_at(2.37, 6.82).acceleration_at(3.30, 4.10)
///     .max_deceleration(7.951)
///     .max_angular_velocity(11.03).max_angular_acceleration(37.07)
///     .lag(0.042).steering_lag(0.031)
///     .turning_at(0.99, 8.31, 30.2).turning_at(1.98, 5.52, 22.1));
///
/// config.with_measured(tempo::MeasuredConfigs::saved());
/// ```
///
/// A plain number is SI: meters per second, meters per second squared, radians
/// per second, radians per second squared and seconds. Each setter also takes
/// a WPILib unit. Mirrors Java `com.tempo.config.MeasuredConfigs`.
class MeasuredConfigs {
public:
    /// the file a calibration saves its result to, under the robot's
    /// operating directory.
    static constexpr std::string_view kSavedFile = "tempo/calibration.json";

    /// no measured limits yet; add each with the setters below.
    MeasuredConfigs() = default;

    /// the limits the last calibration saved on this robot (`saved_file()`),
    /// else the copy kept in `deploy/tempo/calibration.json`, else none, with
    /// a printed note.
    ///
    /// @return the saved limits, or empty limits when no file exists
    static MeasuredConfigs saved();

    /// the measured limits in `file`, a calibration's saved result. A file
    /// that cannot be read throws `std::invalid_argument`.
    ///
    /// @param file a calibration's saved result file
    /// @return the limits in the file
    static MeasuredConfigs from_file(const std::filesystem::path& file);

    /// the measured limits in `json`: a calibration's result
    /// (`tempo.calibration/v1`) or its `measured` block alone. Text that is
    /// not such JSON throws `std::invalid_argument`.
    ///
    /// @param json a `tempo.calibration/v1` result, or its `measured` block
    /// @return the limits in the JSON
    static MeasuredConfigs from_json(std::string_view json);

    /// where a calibration saves its result on this robot:
    /// `tempo/calibration.json` under the operating directory, `/home/lvuser`
    /// on a roboRIO and `/home/systemcore` on a SystemCore, which a deploy
    /// leaves alone. Outside a WPILib build, the current directory.
    ///
    /// @return the path a calibration saves to and `saved()` reads first
    static std::filesystem::path saved_file();

    /// save to and read from `file` instead; `std::nullopt` restores the
    /// default. A test seam.
    ///
    /// @param file the file to use, or `std::nullopt` for the default
    static void saved_file_for_testing(std::optional<std::filesystem::path> file);

    /// the measured top speed (m/s).
    ///
    /// @param mps the measured top speed, in meters per second; finite and positive
    /// @return this `MeasuredConfigs`, for chaining
    /// @throws std::invalid_argument if the value is out of range
    MeasuredConfigs& max_velocity(double mps) &;
    TEMPO_DETAIL_CHAIN(MeasuredConfigs, max_velocity, (double mps), (mps))
    TEMPO_DETAIL_UNIT_SETTER(MeasuredConfigs, max_velocity, meters_per_second_t)
    /// the measured acceleration (m/s^2).
    ///
    /// @param mps2 the measured acceleration, in meters per second squared; finite and positive
    /// @return this `MeasuredConfigs`, for chaining
    /// @throws std::invalid_argument if the value is out of range
    MeasuredConfigs& max_acceleration(double mps2) &;
    TEMPO_DETAIL_CHAIN(MeasuredConfigs, max_acceleration, (double mps2), (mps2))
    TEMPO_DETAIL_UNIT_SETTER(MeasuredConfigs, max_acceleration, meters_per_second_squared_t)
    /// one point of the acceleration curve: the acceleration (m/s^2) the
    /// robot reached while speeding up through `speed_mps`. Routes speed up
    /// within the curve, read on a straight line between points, the slowest
    /// point's below them and the fastest's beyond them; a point reading more
    /// than a slower one is lowered to it.
    ///
    /// @param speed_mps the speed of the point, in meters per second; not negative
    /// @param acceleration_mps2 the acceleration reached through that speed, in meters per second
    ///     squared; not negative
    /// @return this `MeasuredConfigs`, for chaining
    /// @throws std::invalid_argument if the value is out of range
    MeasuredConfigs& acceleration_at(double speed_mps, double acceleration_mps2) &;
    TEMPO_DETAIL_CHAIN(MeasuredConfigs, acceleration_at,
                       (double speed_mps, double acceleration_mps2),
                       (speed_mps, acceleration_mps2))
#if TEMPO_CONFIG_UNITS_SEASON > 0
    /// one point of the acceleration curve, in any speed and acceleration units.
    ///
    /// @param speed the speed of the point
    /// @param acceleration the acceleration reached through that speed
    /// @return this `MeasuredConfigs`, for chaining
    MeasuredConfigs& acceleration_at(detail::config_units::meters_per_second_t speed,
                                     detail::config_units::meters_per_second_squared_t acceleration) & {
        return acceleration_at(speed.value(), acceleration.value());
    }
    TEMPO_DETAIL_CHAIN(MeasuredConfigs, acceleration_at,
                       (detail::config_units::meters_per_second_t speed,
                        detail::config_units::meters_per_second_squared_t acceleration),
                       (speed.value(), acceleration.value()))
#endif
    /// the measured braking deceleration (m/s^2).
    ///
    /// @param mps2 the measured braking deceleration, in meters per second squared; finite and
    ///     positive
    /// @return this `MeasuredConfigs`, for chaining
    /// @throws std::invalid_argument if the value is out of range
    MeasuredConfigs& max_deceleration(double mps2) &;
    TEMPO_DETAIL_CHAIN(MeasuredConfigs, max_deceleration, (double mps2), (mps2))
    TEMPO_DETAIL_UNIT_SETTER(MeasuredConfigs, max_deceleration, meters_per_second_squared_t)
    /// the measured top turn rate in place (rad/s).
    ///
    /// @param rad_per_sec the measured top turn rate, in radians per second; finite and positive
    /// @return this `MeasuredConfigs`, for chaining
    /// @throws std::invalid_argument if the value is out of range
    MeasuredConfigs& max_angular_velocity(double rad_per_sec) &;
    TEMPO_DETAIL_CHAIN(MeasuredConfigs, max_angular_velocity, (double rad_per_sec), (rad_per_sec))
    TEMPO_DETAIL_UNIT_SETTER(MeasuredConfigs, max_angular_velocity, radians_per_second_t)
    /// the measured angular acceleration in place (rad/s^2).
    ///
    /// @param rad_per_sec2 the measured angular acceleration, in radians per second squared;
    ///     finite and positive
    /// @return this `MeasuredConfigs`, for chaining
    /// @throws std::invalid_argument if the value is out of range
    MeasuredConfigs& max_angular_acceleration(double rad_per_sec2) &;
    TEMPO_DETAIL_CHAIN(MeasuredConfigs, max_angular_acceleration, (double rad_per_sec2), (rad_per_sec2))
    TEMPO_DETAIL_UNIT_SETTER(MeasuredConfigs, max_angular_acceleration, radians_per_second_squared_t)
    /// the measured command lag (s): how long after a command the drivetrain
    /// moves with it. It becomes the follower latency unless the drivetrain
    /// config states one.
    ///
    /// @param seconds the measured command lag, in seconds; not negative
    /// @return this `MeasuredConfigs`, for chaining
    /// @throws std::invalid_argument if the value is out of range
    MeasuredConfigs& lag(double seconds) &;
    TEMPO_DETAIL_CHAIN(MeasuredConfigs, lag, (double seconds), (seconds))
    TEMPO_DETAIL_UNIT_SETTER(MeasuredConfigs, lag, second_t)
    /// the measured steering lag (s) of a swerve drive: how long after a
    /// command the robot travels in the direction commanded, where `lag` is
    /// how long after it the wheels reach the speed commanded. Where the
    /// follower latency is the measured lag, the direction of the route's
    /// motion is sent this much ahead and its speed the lag ahead.
    ///
    /// @param seconds the measured steering lag, in seconds; not negative
    /// @return this `MeasuredConfigs`, for chaining
    /// @throws std::invalid_argument if the value is out of range
    MeasuredConfigs& steering_lag(double seconds) &;
    TEMPO_DETAIL_CHAIN(MeasuredConfigs, steering_lag, (double seconds), (seconds))
    TEMPO_DETAIL_UNIT_SETTER(MeasuredConfigs, steering_lag, second_t)
    /// one point of the turning headroom: the turn rate (rad/s) and angular
    /// acceleration (rad/s^2) the robot reached while driving at `speed_mps`.
    ///
    /// @param speed_mps the speed of the point, in meters per second; not negative
    /// @param rate_rad_per_sec the turn rate reached at that speed, in radians per second; not
    ///     negative
    /// @param acceleration_rad_per_sec2 the angular acceleration reached at that speed, in
    ///     radians per second squared; finite and positive
    /// @return this `MeasuredConfigs`, for chaining
    /// @throws std::invalid_argument if the value is out of range
    MeasuredConfigs& turning_at(double speed_mps, double rate_rad_per_sec,
                                double acceleration_rad_per_sec2) &;
    TEMPO_DETAIL_CHAIN(MeasuredConfigs, turning_at,
                       (double speed_mps, double rate_rad_per_sec, double acceleration_rad_per_sec2),
                       (speed_mps, rate_rad_per_sec, acceleration_rad_per_sec2))
#if TEMPO_CONFIG_UNITS_SEASON > 0
    /// one point of the turning headroom, in any speed, turn rate and angular
    /// acceleration units.
    ///
    /// @param speed the speed of the point
    /// @param rate the turn rate reached at that speed
    /// @param acceleration the angular acceleration reached at that speed
    /// @return this `MeasuredConfigs`, for chaining
    MeasuredConfigs& turning_at(detail::config_units::meters_per_second_t speed,
                                detail::config_units::radians_per_second_t rate,
                                detail::config_units::radians_per_second_squared_t acceleration) & {
        return turning_at(speed.value(), rate.value(), acceleration.value());
    }
    TEMPO_DETAIL_CHAIN(MeasuredConfigs, turning_at,
                       (detail::config_units::meters_per_second_t speed,
                        detail::config_units::radians_per_second_t rate,
                        detail::config_units::radians_per_second_squared_t acceleration),
                       (speed.value(), rate.value(), acceleration.value()))
#endif
    /// the measured top speed (m/s), NaN where not measured.
    ///
    /// @return the top speed in meters per second, or NaN
    double max_velocity_mps() const { return max_velocity_mps_; }
    /// the measured acceleration (m/s^2), NaN where not measured.
    ///
    /// @return the acceleration in meters per second squared, or NaN
    double max_acceleration_mps2() const { return max_acceleration_mps2_; }
    /// the measured deceleration (m/s^2), NaN where not measured.
    ///
    /// @return the deceleration in meters per second squared, or NaN
    double max_deceleration_mps2() const { return max_deceleration_mps2_; }
    /// the measured top turn rate (rad/s), NaN where not measured.
    ///
    /// @return the turn rate in radians per second, or NaN
    double max_angular_velocity_rad_s() const { return max_angular_velocity_rad_s_; }
    /// the measured angular acceleration (rad/s^2), NaN where not measured.
    ///
    /// @return the angular acceleration in radians per second squared, or NaN
    double max_angular_acceleration_rad_s2() const { return max_angular_acceleration_rad_s2_; }
    /// the measured command lag (s), NaN where not measured.
    ///
    /// @return the lag in seconds, or NaN
    double lag_s() const { return lag_s_; }
    /// the measured steering lag (s), NaN where not measured.
    ///
    /// @return the steering lag in seconds, or NaN
    double steering_lag_s() const { return steering_lag_s_; }
    /// the measured wheel radius (m), NaN where not measured.
    ///
    /// @return the wheel radius in meters, or NaN
    double wheel_radius_m() const { return wheel_radius_m_; }
    /// the acceleration curve, `{speed, acceleration}` per point.
    ///
    /// @return the points, speed in meters per second and acceleration in meters per second
    ///     squared
    const std::vector<std::array<double, 2>>& acceleration() const { return acceleration_; }
    /// the turning headroom, `{speed, rate, acceleration}` per point.
    ///
    /// @return the points, speed in meters per second, rate in radians per second and
    ///     acceleration in radians per second squared
    const std::vector<std::array<double, 3>>& turning() const { return turning_; }

    /// the acceleration routes plan with: the smaller of the measured
    /// acceleration (else the acceleration curve's slowest point) and
    /// deceleration, NaN with neither.
    ///
    /// @return the planning acceleration in meters per second squared, or NaN
    double planning_acceleration_mps2() const;

    /// whether nothing was measured.
    ///
    /// @return true if no value or point is set
    bool is_empty() const;

    /// the route config's `measured` block, as JSON text.
    ///
    /// @return the measured values as JSON, unset values left out
    std::string to_json() const;

private:

    /// the measured wheel radius, kept in the JSON of a saved calibration.
    MeasuredConfigs& wheel_radius(double meters);

    static constexpr double kNone = std::numeric_limits<double>::quiet_NaN();
    double max_velocity_mps_ = kNone;
    double max_acceleration_mps2_ = kNone;
    double max_deceleration_mps2_ = kNone;
    double max_angular_velocity_rad_s_ = kNone;
    double max_angular_acceleration_rad_s2_ = kNone;
    double lag_s_ = kNone;
    double steering_lag_s_ = kNone;
    double wheel_radius_m_ = kNone;
    std::vector<std::array<double, 2>> acceleration_;
    std::vector<std::array<double, 3>> turning_;
};

}  // namespace tempo
