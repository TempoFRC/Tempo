#pragma once

#include <array>
#include <cmath>
#include <functional>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "BumperConfigs.h"
#include "GamePacks.h"
#include "LimitsConfigs.h"
#include "MeasuredConfigs.h"
#include "MecanumConfigs.h"
#include "ModuleConfigs.h"
#include "PlanningConfigs.h"
#include "ReplanningConfigs.h"
#include "RobotFootprint.h"
#include "Speed.h"
#include "SwerveModules.h"
#include "TankConfigs.h"
#include "TerrainConfigs.h"
#include "Types.h"
#include "detail/ConfigUnits.h"
#include "detail/LiveValues.h"
#include "detail/NumberText.h"
#include "detail/Offsets.h"
#include "detail/RobotConfig.h"

namespace tempo {

namespace detail { class ConfigAssembler; }

/// the robot's configuration, written as one chain and handed to
/// `Tempo::configure(...)` or `tempo::wpi::configure(...)`.
///
/// ```cpp
/// inline const tempo::TempoConfig kConfig = tempo::TempoConfig{}
///     .with_module(tempo::SwerveModules::SDS::MK4i(
///         tempo::SwerveModules::SdsMk4iGear::L3, tempo::DcMotor::kraken_x60_foc(), 60.0))
///     .with_module_offsets({{0.279, 0.279}, {0.279, -0.279}, {-0.279, 0.279}, {-0.279, -0.279}})
///     .with_mass(54)
///     .with_frame(0.66, 0.66)
///     .with_bumpers(tempo::BumperConfigs{}.thickness(0.083));
/// ```
///
/// Every call changes this config and returns it, so a call on its own line
/// works too. A group passed to a `with_` call is copied. The order of the calls
/// never matters: nothing is resolved until `Tempo::configure(...)` reads the
/// config, which keeps its own copy. A bad single value throws on its own call;
/// a config missing a drivetrain, an outline or limits throws when it is
/// configured.
///
/// A plain number is SI: m, kg, s, A, m/s, m/s^2, rad, rad/s, rad/s^2 and Hz. Each
/// setting with a unit also takes a WPILib unit, such as `3.25_in`, `125_lb` or
/// `80_A`, where the season's units headers are on the include path.
///
/// A tunable setting also takes a callable returning a plain SI number. Tempo
/// samples it at 5 Hz, on the robot loop, and never on each tick. New PID gains
/// reach a running route at once. Any other new value goes to a helper thread,
/// which builds the new config, and reaches the next route Tempo builds; a route
/// warmed while disabled is built again once the value has held. A callable that
/// throws or answers an invalid value keeps that setting's last good value and
/// prints one line naming it. The other settings still apply.
class TempoConfig {
public:
    /// a config with nothing set.
    TempoConfig() = default;

    /// the swerve module, the same for all four.
    ///
    /// @param module a preset from `SwerveModules`, or a `ModuleConfigs`
    /// @return this `TempoConfig`, for chaining
    TempoConfig& with_module(const ModuleConfigs& module) & {
        module_ = module;
        return *this;
    }
    TEMPO_DETAIL_CHAIN(TempoConfig, with_module, (const ModuleConfigs& module), (module))

    /// where each swerve module is, {x, y} in meters from the robot's center
    /// (+x forward, +y left), in the order FL, FR, BL, BR.
    ///
    /// @param offsets_m the module positions
    /// @return this `TempoConfig`, for chaining
    /// @throws std::invalid_argument if `offsets_m` is empty
    TempoConfig& with_module_offsets(std::vector<std::array<double, 2>> offsets_m) & {
        if (offsets_m.empty()) {
            throw std::invalid_argument("module_offsets needs at least one offset");
        }
        module_offsets_m_ = std::move(offsets_m);
        return *this;
    }
    TEMPO_DETAIL_CHAIN(TempoConfig, with_module_offsets,
                       (std::vector<std::array<double, 2>> offsets_m), (std::move(offsets_m)))

    /// where each swerve module is, as four {x, y} pairs in meters.
    ///
    /// @param front_left the front-left module
    /// @param front_right the front-right module
    /// @param back_left the back-left module
    /// @param back_right the back-right module
    /// @return this `TempoConfig`, for chaining
    TempoConfig& with_module_offsets(std::array<double, 2> front_left,
                                     std::array<double, 2> front_right,
                                     std::array<double, 2> back_left,
                                     std::array<double, 2> back_right) & {
        return with_module_offsets(
            std::vector<std::array<double, 2>>{front_left, front_right, back_left, back_right});
    }
    TEMPO_DETAIL_CHAIN(TempoConfig, with_module_offsets,
                       (std::array<double, 2> front_left, std::array<double, 2> front_right,
                        std::array<double, 2> back_left, std::array<double, 2> back_right),
                       (front_left, front_right, back_left, back_right))

    /// where each swerve module is, as four WPILib `Translation2d`.
    ///
    /// @param front_left the front-left module
    /// @param front_right the front-right module
    /// @param back_left the back-left module
    /// @param back_right the back-right module
    /// @return this `TempoConfig`, for chaining
    template <detail::TranslationLike T>
    TempoConfig& with_module_offsets(const T& front_left, const T& front_right, const T& back_left,
                                     const T& back_right) & {
        return with_module_offsets(detail::offsets_of(
            std::array<T, 4>{front_left, front_right, back_left, back_right}));
    }
    template <detail::TranslationLike T>
    TEMPO_DETAIL_CHAIN(TempoConfig, with_module_offsets,
                       (const T& front_left, const T& front_right, const T& back_left,
                        const T& back_right),
                       (front_left, front_right, back_left, back_right))

    /// where each swerve module is, as one array of WPILib `Translation2d`.
    ///
    /// @param offsets the module positions, FL, FR, BL, BR
    /// @return this `TempoConfig`, for chaining
    /// @throws std::invalid_argument if `offsets` is empty
    template <detail::TranslationRange R>
    TempoConfig& with_module_offsets(const R& offsets) & {
        return with_module_offsets(detail::offsets_of(offsets));
    }
    template <detail::TranslationRange R>
    TEMPO_DETAIL_CHAIN(TempoConfig, with_module_offsets, (const R& offsets), (offsets))

    /// a tank drivetrain.
    ///
    /// @param tank the two sides, top speed and track width
    /// @return this `TempoConfig`, for chaining
    TempoConfig& with_tank(const TankConfigs& tank) & {
        tank_ = tank;
        return *this;
    }
    TEMPO_DETAIL_CHAIN(TempoConfig, with_tank, (const TankConfigs& tank), (tank))

    /// a mecanum drivetrain.
    ///
    /// @param mecanum the mecanum settings
    /// @return this `TempoConfig`, for chaining
    TempoConfig& with_mecanum(const MecanumConfigs& mecanum) & {
        mecanum_ = mecanum;
        return *this;
    }
    TEMPO_DETAIL_CHAIN(TempoConfig, with_mecanum, (const MecanumConfigs& mecanum), (mecanum))

    /// total robot mass, bumpers and battery included.
    ///
    /// @param kilograms the mass, in kilograms; positive
    /// @return this `TempoConfig`, for chaining
    /// @throws std::invalid_argument if the mass is not positive
    TempoConfig& with_mass(double kilograms) & {
        if (!(kilograms > 0.0)) throw std::invalid_argument("mass must be positive");
        mass_kg_ = kilograms;
        return *this;
    }
    TEMPO_DETAIL_CHAIN(TempoConfig, with_mass, (double kilograms), (kilograms))
    TEMPO_DETAIL_UNIT_SETTER(TempoConfig, with_mass, kilogram_t)

    /// the frame size without bumpers.
    ///
    /// @param width frame width left to right (Y), in meters; finite and positive
    /// @param length frame length front to back (X), in meters; finite and positive
    /// @return this `TempoConfig`, for chaining
    /// @throws std::invalid_argument if a dimension is not finite and positive
    TempoConfig& with_frame(double width, double length) & {
        if (!std::isfinite(width) || !std::isfinite(length) || width <= 0.0 || length <= 0.0) {
            throw std::invalid_argument("frame dimensions must be finite and positive");
        }
        frame_m_ = std::array<double, 2>{width, length};
        return *this;
    }
    TEMPO_DETAIL_CHAIN(TempoConfig, with_frame, (double width, double length), (width, length))
#if TEMPO_CONFIG_UNITS_SEASON > 0
    /// the frame size without bumpers, in any length unit.
    ///
    /// @param width frame width left to right (Y); finite and positive
    /// @param length frame length front to back (X); finite and positive
    /// @return this `TempoConfig`, for chaining
    /// @throws std::invalid_argument if a dimension is not finite and positive
    TempoConfig& with_frame(detail::config_units::meter_t width,
                            detail::config_units::meter_t length) & {
        return with_frame(width.value(), length.value());
    }
    TEMPO_DETAIL_CHAIN(TempoConfig, with_frame,
                       (detail::config_units::meter_t width, detail::config_units::meter_t length),
                       (width.value(), length.value()))
#endif

    /// the bumpers around the frame. Leave it out for none.
    ///
    /// @param bumpers the bumpers
    /// @return this `TempoConfig`, for chaining
    TempoConfig& with_bumpers(const BumperConfigs& bumpers) & {
        bumpers_ = bumpers;
        return *this;
    }
    TEMPO_DETAIL_CHAIN(TempoConfig, with_bumpers, (const BumperConfigs& bumpers), (bumpers))

    /// a whole custom outline, bumpers included, in place of the frame and bumpers.
    ///
    /// @param outline the robot's outline
    /// @return this `TempoConfig`, for chaining
    TempoConfig& with_footprint(const RobotFootprint& outline) & {
        footprint_ = outline;
        return *this;
    }
    TEMPO_DETAIL_CHAIN(TempoConfig, with_footprint, (const RobotFootprint& outline), (outline))

    /// the path-following gains.
    ///
    /// @param translation PID gains on translation error
    /// @param rotation PID gains on heading error
    /// @return this `TempoConfig`, for chaining
    /// @throws std::invalid_argument if a gain is not finite
    TempoConfig& with_pid(const PidConstants& translation, const PidConstants& rotation) & {
        FollowerGains gains;
        gains.translation = translation;
        gains.rotation = rotation;
        require_finite_gains(gains);
        gains_ = [gains] { return gains; };
        clear_live_gains();
        return *this;
    }
    TEMPO_DETAIL_CHAIN(TempoConfig, with_pid,
                       (const PidConstants& translation, const PidConstants& rotation),
                       (translation, rotation))

    /// the path-following proportional gains.
    ///
    /// @param translation_kp proportional gain on translation error
    /// @param rotation_kp proportional gain on heading error
    /// @return this `TempoConfig`, for chaining
    /// @throws std::invalid_argument if a gain is not finite
    TempoConfig& with_pid(double translation_kp, double rotation_kp) & {
        return with_pid(PidConstants{translation_kp, 0.0, 0.0},
                        PidConstants{rotation_kp, 0.0, 0.0});
    }
    TEMPO_DETAIL_CHAIN(TempoConfig, with_pid, (double translation_kp, double rotation_kp),
                       (translation_kp, rotation_kp))

    /// the path-following gains, read live from the suppliers. A running route
    /// takes a new value within 200 ms, on the leg it is driving and every later
    /// one.
    ///
    /// @param translation supplies the PID gains on translation error
    /// @param rotation supplies the PID gains on heading error
    /// @return this `TempoConfig`, for chaining
    /// @throws std::invalid_argument if a supplier is empty
    TempoConfig& with_tunable_pid(std::function<PidConstants()> translation,
                                  std::function<PidConstants()> rotation) & {
        if (!translation || !rotation) {
            throw std::invalid_argument("live gains need a supplier for each axis");
        }
        clear_live_gains();
        gains_ = [translation_pid = live_pid("gains.translation", std::move(translation)),
                  rotation_pid = live_pid("gains.rotation", std::move(rotation))] {
            FollowerGains gains;
            gains.translation = translation_pid();
            gains.rotation = rotation_pid();
            return gains;
        };
        return *this;
    }
    TEMPO_DETAIL_CHAIN(TempoConfig, with_tunable_pid,
                       (std::function<PidConstants()> translation,
                        std::function<PidConstants()> rotation),
                       (std::move(translation), std::move(rotation)))

    /// the path-following proportional gains, read live from the suppliers.
    ///
    /// @param translation_kp supplies the proportional gain on translation error
    /// @param rotation_kp supplies the proportional gain on heading error
    /// @return this `TempoConfig`, for chaining
    /// @throws std::invalid_argument if a supplier is empty
    TempoConfig& with_pid(detail::NumberSupplier translation_supplied,
                          detail::NumberSupplier rotation_supplied) & {
        std::function<double()> translation_kp = std::move(translation_supplied).take();
        std::function<double()> rotation_kp = std::move(rotation_supplied).take();
        if (!translation_kp || !rotation_kp) {
            throw std::invalid_argument("live gains need a supplier for each axis");
        }
        clear_live_gains();
        gains_ = [translation = live_.tunable("gains.translation_kp", std::move(translation_kp),
                                              require_finite_gain),
                  rotation = live_.tunable("gains.rotation_kp", std::move(rotation_kp),
                                           require_finite_gain)] {
            FollowerGains gains;
            gains.translation = PidConstants{translation(), 0.0, 0.0};
            gains.rotation = PidConstants{rotation(), 0.0, 0.0};
            return gains;
        };
        return *this;
    }
    TEMPO_DETAIL_CHAIN(TempoConfig, with_pid,
                       (detail::NumberSupplier translation_kp,
                        detail::NumberSupplier rotation_kp),
                       (std::move(translation_kp), std::move(rotation_kp)))

    /// how close counts as arrived where a leg sets none. Defaults to 5 cm / 3 deg.
    ///
    /// @param translation_m distance from a waypoint that counts as arrived, in meters;
    ///     finite and positive
    /// @param rotation_rad heading error that counts as arrived, in radians; finite and
    ///     positive
    /// @return this `TempoConfig`, for chaining
    /// @throws std::invalid_argument if a tolerance is not finite and positive
    TempoConfig& with_tolerance(double translation_m, double rotation_rad) & {
        require_tolerances(translation_m, rotation_rad);
        translation_tolerance_ = [translation_m] { return translation_m; };
        rotation_tolerance_ = [rotation_rad] { return rotation_rad; };
        live_.clear("translation_tolerance");
        live_.clear("rotation_tolerance");
        return *this;
    }
    TEMPO_DETAIL_CHAIN(TempoConfig, with_tolerance, (double translation_m, double rotation_rad),
                       (translation_m, rotation_rad))
#if TEMPO_CONFIG_UNITS_SEASON > 0
    /// how close counts as arrived, in any length and angle units.
    ///
    /// @param translation distance from a waypoint that counts as arrived; finite and positive
    /// @param rotation heading error that counts as arrived; finite and positive
    /// @return this `TempoConfig`, for chaining
    /// @throws std::invalid_argument if a tolerance is not finite and positive
    TempoConfig& with_tolerance(detail::config_units::meter_t translation,
                                detail::config_units::radian_t rotation) & {
        return with_tolerance(translation.value(), rotation.value());
    }
    TEMPO_DETAIL_CHAIN(TempoConfig, with_tolerance,
                       (detail::config_units::meter_t translation,
                        detail::config_units::radian_t rotation),
                       (translation.value(), rotation.value()))

    /// how close counts as arrived: a plain distance in meters with an angle unit.
    ///
    /// @param translation_m distance from a waypoint that counts as arrived, in meters
    /// @param rotation heading error that counts as arrived; finite and positive
    /// @return this `TempoConfig`, for chaining
    /// @throws std::invalid_argument if a tolerance is not finite and positive
    TempoConfig& with_tolerance(double translation_m, detail::config_units::radian_t rotation) & {
        return with_tolerance(translation_m, rotation.value());
    }
    TEMPO_DETAIL_CHAIN(TempoConfig, with_tolerance,
                       (double translation_m, detail::config_units::radian_t rotation),
                       (translation_m, rotation.value()))
#endif

    /// how close counts as arrived, read live from the suppliers. The next route
    /// Tempo builds uses a new value. A value that is not finite and positive is
    /// ignored and the previous one kept.
    ///
    /// @param translation_m supplies the arrival distance, in meters
    /// @param rotation_rad supplies the arrival heading error, in radians
    /// @return this `TempoConfig`, for chaining
    /// @throws std::invalid_argument if a supplier is empty
    TempoConfig& with_tolerance(detail::NumberSupplier translation_supplied,
                                detail::NumberSupplier rotation_supplied) & {
        std::function<double()> translation_m = std::move(translation_supplied).take();
        std::function<double()> rotation_rad = std::move(rotation_supplied).take();
        if (!translation_m || !rotation_rad) {
            throw std::invalid_argument("live tolerances need a supplier for each");
        }
        translation_tolerance_ = live_.tunable("translation_tolerance", std::move(translation_m),
                                               require_translation_tolerance);
        rotation_tolerance_ = live_.tunable("rotation_tolerance", std::move(rotation_rad),
                                            require_rotation_tolerance);
        return *this;
    }
    TEMPO_DETAIL_CHAIN(TempoConfig, with_tolerance,
                       (detail::NumberSupplier translation_m,
                        detail::NumberSupplier rotation_rad),
                       (std::move(translation_m), std::move(rotation_rad)))

    /// how far the follower leads its commands: the sensor and actuation latency.
    /// Left out, the lead is seeded from the drive model, and a route replaces it
    /// with the lag it measures on the drivetrain once that reads more than half
    /// a loop longer. Zero means no lead.
    ///
    /// The same delay sets where a route brakes for a stop: the follower counts
    /// the motion its recent commands still owe as in flight.
    ///
    /// @param seconds the feedforward lead, in seconds; finite and not negative
    /// @return this `TempoConfig`, for chaining
    /// @throws std::invalid_argument if the lag is negative or not finite
    TempoConfig& with_lag(double seconds) & {
        require_lag(seconds);
        lag_s_ = [seconds] { return seconds; };
        live_.clear("lag");
        return *this;
    }
    TEMPO_DETAIL_CHAIN(TempoConfig, with_lag, (double seconds), (seconds))
    TEMPO_DETAIL_UNIT_SETTER(TempoConfig, with_lag, second_t)

    /// how far the follower leads its commands, read live from `seconds`; the next
    /// route Tempo builds uses a new value.
    ///
    /// @param seconds supplies the feedforward lead, in seconds, sampled at 5 Hz
    /// @return this `TempoConfig`, for chaining
    /// @throws std::invalid_argument if the supplier is empty
    TempoConfig& with_lag(detail::NumberSupplier supplied) & {
        std::function<double()> seconds = std::move(supplied).take();
        if (!seconds) throw std::invalid_argument("a live lag needs a supplier");
        lag_s_ = live_.tunable("lag", std::move(seconds), require_lag);
        return *this;
    }
    TEMPO_DETAIL_CHAIN(TempoConfig, with_lag, (detail::NumberSupplier seconds),
                       (std::move(seconds)))

    /// the speed and acceleration caps. Any cap left out comes from the drivetrain.
    ///
    /// @param limits the caps
    /// @return this `TempoConfig`, for chaining
    TempoConfig& with_limits(const LimitsConfigs& limits) & {
        limits_ = limits;
        return *this;
    }
    TEMPO_DETAIL_CHAIN(TempoConfig, with_limits, (const LimitsConfigs& limits), (limits))

    /// limits measured by calibration.
    ///
    /// @param measured the measured limits
    /// @return this `TempoConfig`, for chaining
    TempoConfig& with_measured(const MeasuredConfigs& measured) & {
        measured_ = measured;
        return *this;
    }
    TEMPO_DETAIL_CHAIN(TempoConfig, with_measured, (const MeasuredConfigs& measured), (measured))

    /// extra space kept from obstacles beyond the physical body. Default 0.10 m;
    /// zero disables it. The planner favors this gap within a small drive-time
    /// budget.
    ///
    /// @param meters the preferred gap, in meters; finite and not negative
    /// @return this `TempoConfig`, for chaining
    /// @throws std::invalid_argument if the margin is negative or not finite
    TempoConfig& with_obstacle_margin(double meters) & {
        require_margin(meters);
        obstacle_margin_ = [meters] { return meters; };
        live_.clear("obstacle_margin");
        return *this;
    }
    TEMPO_DETAIL_CHAIN(TempoConfig, with_obstacle_margin, (double meters), (meters))
    TEMPO_DETAIL_UNIT_SETTER(TempoConfig, with_obstacle_margin, meter_t)

    /// extra space kept from obstacles, read live from `meters`; the next route
    /// Tempo builds uses a new value.
    ///
    /// @param meters supplies the preferred gap, in meters
    /// @return this `TempoConfig`, for chaining
    /// @throws std::invalid_argument if the supplier is empty
    TempoConfig& with_obstacle_margin(detail::NumberSupplier supplied) & {
        std::function<double()> meters = std::move(supplied).take();
        if (!meters) throw std::invalid_argument("a live obstacle margin needs a supplier");
        obstacle_margin_ = live_.tunable("obstacle_margin", std::move(meters), require_margin);
        return *this;
    }
    TEMPO_DETAIL_CHAIN(TempoConfig, with_obstacle_margin, (detail::NumberSupplier meters),
                       (std::move(meters)))

    /// when and where Tempo plans.
    ///
    /// @param planning the planning settings
    /// @return this `TempoConfig`, for chaining
    TempoConfig& with_planning(const PlanningConfigs& planning) & {
        planning_ = planning;
        return *this;
    }
    TEMPO_DETAIL_CHAIN(TempoConfig, with_planning, (const PlanningConfigs& planning), (planning))

    /// when and how Tempo replans.
    ///
    /// @param replanning the replanning settings
    /// @return this `TempoConfig`, for chaining
    TempoConfig& with_replanning(const ReplanningConfigs& replanning) & {
        replanning_ = replanning;
        return *this;
    }
    TEMPO_DETAIL_CHAIN(TempoConfig, with_replanning, (const ReplanningConfigs& replanning),
                       (replanning))

    /// speed caps over terrain.
    ///
    /// @param terrain the caps
    /// @return this `TempoConfig`, for chaining
    TempoConfig& with_terrain(const TerrainConfigs& terrain) & {
        terrain_ = terrain;
        return *this;
    }
    TEMPO_DETAIL_CHAIN(TempoConfig, with_terrain, (const TerrainConfigs& terrain), (terrain))

    /// a shipped game pack, loaded when the config is installed. With no pack,
    /// Tempo uses deploy/tempo/game.toml, then the bundled pack for the season.
    ///
    /// @param pack the shipped pack
    /// @return this `TempoConfig`, for chaining
    TempoConfig& with_game_pack(GamePacks::Id pack) & {
        bundled_pack_ = pack;
        loaded_pack_.reset();
        return *this;
    }
    TEMPO_DETAIL_CHAIN(TempoConfig, with_game_pack, (GamePacks::Id pack), (pack))

    /// a loaded game pack, which this config and its copies share.
    ///
    /// @param pack the loaded pack
    /// @return this `TempoConfig`, for chaining
    /// @throws std::invalid_argument if the pack is empty because it was moved from
    TempoConfig& with_game_pack(GamePack&& pack) &;
    TEMPO_DETAIL_CHAIN(TempoConfig, with_game_pack, (GamePack && pack), (std::move(pack)))

private:
    friend class detail::ConfigAssembler;
    friend struct detail::RobotConfig;
    friend detail::RobotConfig detail::resolve(const TempoConfig& config);

    // whether any setting was given, which a config standing for resolved values refuses.
    bool has_settings() const {
        return module_ || !module_offsets_m_.empty() || tank_ || mecanum_ || mass_kg_ != 0.0
            || frame_m_ || bumpers_ || footprint_ || gains_ || translation_tolerance_
            || rotation_tolerance_ || lag_s_ || limits_ || measured_ || obstacle_margin_
            || planning_ || replanning_ || terrain_ || bundled_pack_ || loaded_pack_;
    }

    void clear_live_gains() {
        live_.clear("gains.translation");
        live_.clear("gains.rotation");
        live_.clear("gains.translation_kp");
        live_.clear("gains.rotation_kp");
    }

    // a live PID setting of three numbers: what the config reads is the answer a
    // rebuild was handed, or else the supplier's.
    std::function<PidConstants()> live_pid(const std::string& setting,
                                           std::function<PidConstants()> source) {
        auto shared = std::make_shared<std::function<PidConstants()>>(std::move(source));
        live_.set(
            setting, 3,
            [shared](double* out) {
                const PidConstants pid = (*shared)();
                out[0] = pid.kp;
                out[1] = pid.ki;
                out[2] = pid.kd;
            },
            [](const double* pid) {
                for (int i = 0; i < 3; ++i) require_finite_gain(pid[i]);
            });
        return [setting, shared]() -> PidConstants {
            if (const detail::LiveAnswers* answers = detail::LiveAnswers::current()) {
                const double* pid = answers->of(setting);
                return PidConstants{pid[0], pid[1], pid[2]};
            }
            return (*shared)();
        };
    }

    static double require_finite_gain(double value) {
        if (!std::isfinite(value)) {
            throw std::invalid_argument("follower gains must be finite; got "
                                        + std::to_string(value));
        }
        return value;
    }

    static void require_finite_gains(const FollowerGains& g) {
        for (const double value : {g.translation.kp, g.translation.ki, g.translation.kd,
                                   g.rotation.kp, g.rotation.ki, g.rotation.kd}) {
            require_finite_gain(value);
        }
    }

    static double require_translation_tolerance(double meters) {
        if (!std::isfinite(meters) || meters <= 0.0) {
            throw std::invalid_argument("translation_tolerance_m must be finite and positive");
        }
        return meters;
    }

    static double require_rotation_tolerance(double radians) {
        if (!std::isfinite(radians) || radians <= 0.0) {
            throw std::invalid_argument("rotation_tolerance_rad must be finite and positive");
        }
        return radians;
    }

    static void require_tolerances(double translation_m, double rotation_rad) {
        require_translation_tolerance(translation_m);
        require_rotation_tolerance(rotation_rad);
    }

    static double require_lag(double seconds) {
        if (!std::isfinite(seconds) || seconds < 0.0) {
            throw std::invalid_argument("follower_latency_s must be finite and non-negative");
        }
        return seconds;
    }

    static double require_margin(double meters) {
        if (!std::isfinite(meters) || meters < 0.0) {
            throw std::invalid_argument(
                "[Tempo] obstacle margin must be finite and non-negative; got "
                + detail::number_text(meters));
        }
        return meters;
    }

    std::optional<ModuleConfigs> module_;
    std::vector<std::array<double, 2>> module_offsets_m_;
    std::optional<TankConfigs> tank_;
    std::optional<MecanumConfigs> mecanum_;
    double mass_kg_ = 0.0;
    std::optional<std::array<double, 2>> frame_m_;
    std::optional<BumperConfigs> bumpers_;
    std::optional<RobotFootprint> footprint_;
    std::function<FollowerGains()> gains_;
    std::function<double()> translation_tolerance_;
    std::function<double()> rotation_tolerance_;
    std::function<double()> lag_s_;
    std::optional<LimitsConfigs> limits_;
    std::optional<MeasuredConfigs> measured_;
    std::function<double()> obstacle_margin_;
    std::optional<PlanningConfigs> planning_;
    std::optional<ReplanningConfigs> replanning_;
    std::optional<TerrainConfigs> terrain_;
    std::optional<GamePacks::Id> bundled_pack_;
    std::shared_ptr<GamePack> loaded_pack_;
    // the suppliers among the settings above, sampled to tell when a live config changed.
    detail::LiveValues live_;
    // already-resolved values this config stands for; see `detail::RobotConfig`.
    std::shared_ptr<const detail::RobotConfig> resolved_;
};

/// the limits a speed level resolves to under `config`. Half and Crawl are shares
/// of every one of Full's resolved limits. An angular limit left at zero inherits
/// the robot-wide cap, and the share applies to that cap.
///
/// @param level the speed level
/// @param config the robot configuration to derive it from
/// @return the constraints for that level
TrajectoryConstraints speed_of(Speed level, const TempoConfig& config);

} // namespace tempo

// resolution and the setters that need a complete `GamePack`.
#include "detail/ConfigAssembler.h"
#include "Facade.h"
