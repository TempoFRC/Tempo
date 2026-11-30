#pragma once

#include <cmath>
#include <functional>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>

#include "DcMotor.h"
#include "Types.h"
#include "WheelTread.h"
#include "detail/ConfigUnits.h"
#include "detail/DriveModels.h"
#include "detail/LiveValues.h"

namespace tempo {

class ModuleConfigs;

namespace detail {
class ConfigAssembler;
/// `module` resolved; a missing required setting throws.
ModuleModel module_model(const ModuleConfigs& module);
}  // namespace detail

/// one swerve module, the same for all four. Start from a preset in
/// `SwerveModules`, or from `ModuleConfigs{}` with the wheel radius, motor,
/// gear ratio and stator current limit:
///
/// ```cpp
/// auto module = tempo::SwerveModules::SDS::MK5n(
///         tempo::SwerveModules::SdsMk5Gear::R2, tempo::DcMotor::kraken_x60_foc(), 80.0, 60.0)
///     .wheel_radius(0.0495).cof(1.45).top_speed(4.62);
///
/// auto custom = tempo::ModuleConfigs{}
///     .wheel_radius(0.0508).motor(tempo::DcMotor::neo()).ratio(6.75).stator_current_limit(50.0);
/// ```
///
/// Each setter changes this object and returns it. The order of the calls does
/// not matter: an unset top speed is the geared motor's free speed at the final
/// wheel radius, and an unset grip is the unmeasured default of 1.0.
///
/// `cof`, `top_speed`, `stator_current_limit` and `supply_current_limit` also
/// take a callable returning a plain SI number. Tempo samples it at 5 Hz, and the
/// next route it builds uses the limits a new value derives. A route warmed
/// while disabled is built again once the value has held.
class ModuleConfigs {
public:
    /// a module with nothing set.
    ModuleConfigs() = default;

    /// the wheel radius.
    ///
    /// @param meters wheel radius, in meters; finite and positive
    /// @return this `ModuleConfigs`, for chaining
    /// @throws std::invalid_argument if the radius is not finite and positive
    ModuleConfigs& wheel_radius(double meters) & {
        if (!std::isfinite(meters) || meters <= 0.0)
            throw std::invalid_argument("wheel_radius_m must be finite and positive");
        wheel_radius_m_ = meters;
        return *this;
    }
    TEMPO_DETAIL_CHAIN(ModuleConfigs, wheel_radius, (double meters), (meters))
    TEMPO_DETAIL_UNIT_SETTER(ModuleConfigs, wheel_radius, meter_t)

    /// the wheel's grip on the carpet.
    ///
    /// @param value coefficient of friction between wheel and carpet; finite and positive
    /// @return this `ModuleConfigs`, for chaining
    /// @throws std::invalid_argument if the value is not finite and positive
    ModuleConfigs& cof(double value) & {
        cof_.set(require_cof(value));
        live_.clear("module.cof");
        return *this;
    }
    TEMPO_DETAIL_CHAIN(ModuleConfigs, cof, (double value), (value))

    /// the wheel's grip, read live from `value`.
    ///
    /// @param value supplies the coefficient of friction, sampled at 5 Hz
    /// @return this `ModuleConfigs`, for chaining
    /// @throws std::invalid_argument if the supplier is empty
    ModuleConfigs& cof(detail::NumberSupplier supplied) & {
        std::function<double()> value = std::move(supplied).take();
        require_source(value);
        cof_.set(live_.tunable("module.cof", std::move(value), require_cof));
        return *this;
    }
    TEMPO_DETAIL_CHAIN(ModuleConfigs, cof, (detail::NumberSupplier value), (std::move(value)))

    /// the wheel tread, which sets the grip.
    ///
    /// @param wheel_tread the tread whose starting coefficient of friction to use
    /// @return this `ModuleConfigs`, for chaining
    ModuleConfigs& tread(WheelTread wheel_tread) & { return cof(wheel_tread_cof(wheel_tread)); }
    TEMPO_DETAIL_CHAIN(ModuleConfigs, tread, (WheelTread wheel_tread), (wheel_tread))

    /// the robot's real top speed at 12 V. Unset, it is estimated from the geared
    /// motor's free speed and the wheel radius.
    ///
    /// @param mps measured top speed at 12 V, in meters per second; finite and positive
    /// @return this `ModuleConfigs`, for chaining
    /// @throws std::invalid_argument if the speed is not finite and positive
    ModuleConfigs& top_speed(double mps) & {
        top_speed_mps_.set(require_top_speed(mps));
        live_.clear("module.top_speed");
        return *this;
    }
    TEMPO_DETAIL_CHAIN(ModuleConfigs, top_speed, (double mps), (mps))
    TEMPO_DETAIL_UNIT_SETTER(ModuleConfigs, top_speed, meters_per_second_t)

    /// the robot's real top speed at 12 V, read live from `mps`.
    ///
    /// @param mps supplies the top speed, in meters per second, sampled at 5 Hz
    /// @return this `ModuleConfigs`, for chaining
    /// @throws std::invalid_argument if the supplier is empty
    ModuleConfigs& top_speed(detail::NumberSupplier supplied) & {
        std::function<double()> mps = std::move(supplied).take();
        require_source(mps);
        top_speed_mps_.set(live_.tunable("module.top_speed", std::move(mps), require_top_speed));
        return *this;
    }
    TEMPO_DETAIL_CHAIN(ModuleConfigs, top_speed, (detail::NumberSupplier mps), (std::move(mps)))

    /// the drive motor, before the gear reduction.
    ///
    /// @param base_motor one drive motor before reduction, such as `DcMotor::kraken_x60_foc()`
    /// @return this `ModuleConfigs`, for chaining
    ModuleConfigs& motor(DcMotor base_motor) & {
        motor_ = base_motor;
        return *this;
    }
    TEMPO_DETAIL_CHAIN(ModuleConfigs, motor, (DcMotor base_motor), (base_motor))

    /// how many drive motors each module has. Defaults to 1.
    ///
    /// @param count drive motors per module; at least 1
    /// @return this `ModuleConfigs`, for chaining
    /// @throws std::invalid_argument if `count` is below 1
    ModuleConfigs& motor_count(int count) & {
        if (count < 1) throw std::invalid_argument("drive_motor_count must be >= 1");
        motor_count_ = count;
        return *this;
    }
    TEMPO_DETAIL_CHAIN(ModuleConfigs, motor_count, (int count), (count))

    /// the drive gear ratio.
    ///
    /// @param value motor rotations per wheel rotation; finite and positive
    /// @return this `ModuleConfigs`, for chaining
    /// @throws std::invalid_argument if the ratio is not finite and positive
    ModuleConfigs& ratio(double value) & {
        detail::ModuleModel::validate_ratio(value);
        ratio_ = value;
        return *this;
    }
    TEMPO_DETAIL_CHAIN(ModuleConfigs, ratio, (double value), (value))

    /// the stator current limit of each drive motor.
    ///
    /// @param amps stator current limit per drive motor, in amps; finite and positive
    /// @return this `ModuleConfigs`, for chaining
    /// @throws std::invalid_argument if the limit is not finite and positive
    ModuleConfigs& stator_current_limit(double amps) & {
        stator_limit_a_.set(require_stator(amps));
        live_.clear("module.stator_current_limit");
        return *this;
    }
    TEMPO_DETAIL_CHAIN(ModuleConfigs, stator_current_limit, (double amps), (amps))
    TEMPO_DETAIL_UNIT_SETTER(ModuleConfigs, stator_current_limit, ampere_t)

    /// the stator current limit of each drive motor, read live from `amps`.
    ///
    /// @param amps supplies the stator current limit, in amps, sampled at 5 Hz
    /// @return this `ModuleConfigs`, for chaining
    /// @throws std::invalid_argument if the supplier is empty
    ModuleConfigs& stator_current_limit(detail::NumberSupplier supplied) & {
        std::function<double()> amps = std::move(supplied).take();
        require_source(amps);
        stator_limit_a_.set(
            live_.tunable("module.stator_current_limit", std::move(amps), require_stator));
        return *this;
    }
    TEMPO_DETAIL_CHAIN(ModuleConfigs, stator_current_limit, (detail::NumberSupplier amps),
                       (std::move(amps)))

    /// the supply (battery-side) current limit of each drive motor.
    ///
    /// A motor controller's supply current is about its motor current times the
    /// share of the bus voltage it applies, so the supply limit leaves the launch
    /// alone and takes more torque the faster the motor turns. Planned
    /// acceleration at speed follows it. A drive whose limits change with the
    /// robot's mode states the one it runs in autonomous. A curve measured by the
    /// calibration routines already includes it.
    ///
    /// @param amps supply current limit per drive motor, in amps; finite and positive
    /// @return this `ModuleConfigs`, for chaining
    /// @throws std::invalid_argument if the limit is not finite and positive
    ModuleConfigs& supply_current_limit(double amps) & {
        supply_limit_a_.set(require_supply(amps));
        live_.clear("module.supply_current_limit");
        return *this;
    }
    TEMPO_DETAIL_CHAIN(ModuleConfigs, supply_current_limit, (double amps), (amps))
    TEMPO_DETAIL_UNIT_SETTER(ModuleConfigs, supply_current_limit, ampere_t)

    /// the supply current limit of each drive motor, read live from `amps`.
    ///
    /// @param amps supplies the supply current limit, in amps, sampled at 5 Hz
    /// @return this `ModuleConfigs`, for chaining
    /// @throws std::invalid_argument if the supplier is empty
    ModuleConfigs& supply_current_limit(detail::NumberSupplier supplied) & {
        std::function<double()> amps = std::move(supplied).take();
        require_source(amps);
        supply_limit_a_.set(
            live_.tunable("module.supply_current_limit", std::move(amps), require_supply));
        return *this;
    }
    TEMPO_DETAIL_CHAIN(ModuleConfigs, supply_current_limit, (detail::NumberSupplier amps),
                       (std::move(amps)))

    /// wheel-side torque at the per-motor current limit, capped at nominal stall
    /// current and scaled by the number of geared drive motors.
    ///
    /// @return the wheel torque, in newton-meters
    /// @throws std::invalid_argument if a required setting is missing
    double drive_wheel_torque_nm() const { return model().drive_wheel_torque_nm(); }

    /// `TrajectoryConstraints` derived from net wheel torque from rest, after the
    /// static share of the loss calibrated at the top speed at 12 V, bounded by
    /// grip. Centripetal acceleration is COF * 9.81.
    ///
    /// @param robot_mass_kg total robot mass in kilograms (bumpers included)
    /// @param num_modules number of swerve modules. Defaults to 4.
    /// @return trajectory constraints derived from hardware physics
    /// @throws std::invalid_argument if a required setting is missing
    TrajectoryConstraints derive_constraints(double robot_mass_kg, int num_modules = 4) const {
        return model().derive_constraints(robot_mass_kg, num_modules);
    }

    /// conservative physics-seeded feedforward lead for the time-controlled
    /// followers; `TempoConfig::with_lag(...)` overrides it.
    ///
    /// @param robot_mass_kg total robot mass in kilograms (bumpers included)
    /// @param num_modules number of drive modules. Defaults to 4.
    /// @return the feedforward lead, in seconds (0 to 0.05)
    /// @throws std::invalid_argument if a required setting is missing
    double derive_feedforward_latency(double robot_mass_kg, int num_modules = 4) const {
        return model().derive_feedforward_latency(robot_mass_kg, num_modules);
    }

    /// the wheel radius.
    ///
    /// @return the wheel radius, in meters
    /// @throws std::invalid_argument if a required setting is missing
    double wheel_radius_m() const { return model().wheel_radius_m(); }
    /// the maximum wheel surface speed at 12 V, measured or estimated from the motor's free speed.
    ///
    /// @return the top speed, in meters per second
    /// @throws std::invalid_argument if a required setting is missing
    double max_drive_speed_mps() const { return model().max_drive_speed_mps(); }
    /// the coefficient of friction between wheel and carpet.
    ///
    /// @return the coefficient of friction
    /// @throws std::invalid_argument if a required setting is missing
    double wheel_cof() const { return model().wheel_cof(); }
    /// one drive motor with the gear reduction applied.
    ///
    /// @return the geared drive motor model
    /// @throws std::invalid_argument if a required setting is missing
    DcMotor drive_motor() const { return model().drive_motor(); }
    /// the stator current limit per drive motor.
    ///
    /// @return the current limit, in amps
    /// @throws std::invalid_argument if a required setting is missing
    double drive_current_limit_a() const { return model().drive_current_limit_a(); }
    /// the supply (battery-side) current limit per drive motor.
    ///
    /// @return the supply current limit, in amps, or none
    std::optional<double> supply_current_limit_a() const {
        return supply_limit_a_.read(require_supply);
    }
    /// the number of drive motors per module.
    ///
    /// @return the drive motor count
    int drive_motor_count() const { return motor_count_; }

private:
    friend class SwerveModules;
    friend class detail::ConfigAssembler;
    friend detail::ModuleModel detail::module_model(const ModuleConfigs& module);

    static constexpr double kUnmeasuredWheelCof = 1.0;

    static double require_cof(double value) {
        if (!std::isfinite(value) || value <= 0.0)
            throw std::invalid_argument("wheel_cof must be finite and positive");
        return value;
    }

    static double require_top_speed(double mps) {
        if (!std::isfinite(mps) || mps <= 0.0)
            throw std::invalid_argument("max_drive_speed_mps must be finite and positive");
        return mps;
    }

    static double require_stator(double amps) {
        if (!std::isfinite(amps) || amps <= 0.0)
            throw std::invalid_argument("drive_current_limit_a must be finite and positive");
        return amps;
    }

    static double require_supply(double amps) {
        if (!std::isfinite(amps) || amps <= 0.0)
            throw std::invalid_argument("supply_current_limit_a must be finite and positive");
        return amps;
    }

    static void require_source(const std::function<double()>& source) {
        if (!source) throw std::invalid_argument("a live module setting needs a supplier");
    }

    /// the resolved module, every supplier read once; a missing required setting is
    /// refused here.
    detail::ModuleModel model() const {
        const std::string missing = detail::join_unset(
            {{"wheel_radius", !wheel_radius_m_},
             {"motor", !motor_},
             {"ratio", !ratio_},
             {"stator_current_limit", !stator_limit_a_.is_set()}});
        if (!missing.empty()) {
            throw std::invalid_argument(
                "ModuleConfigs needs wheel_radius, motor, ratio and stator_current_limit; missing "
                + missing);
        }
        const double grip = cof_.read(require_cof).value_or(kUnmeasuredWheelCof);
        const double stator = *stator_limit_a_.read(require_stator);
        const std::optional<double> top_speed = top_speed_mps_.read(require_top_speed);
        const std::optional<double> supply = supply_limit_a_.read(require_supply);
        detail::ModuleModel out = top_speed
            ? detail::ModuleModel::from_gearing(*wheel_radius_m_, *top_speed, grip, *motor_,
                                                *ratio_, stator, motor_count_)
            : detail::ModuleModel::from_estimated_gearing(*wheel_radius_m_, grip, *motor_, *ratio_,
                                                          stator, motor_count_);
        return supply ? out.supply_current_limit(*supply) : out;
    }

    std::optional<double> wheel_radius_m_;
    detail::TunableNumber cof_;
    detail::TunableNumber top_speed_mps_;
    std::optional<DcMotor> motor_;
    int motor_count_ = 1;
    std::optional<double> ratio_;
    detail::TunableNumber stator_limit_a_;
    detail::TunableNumber supply_limit_a_;
    // the suppliers among the settings above.
    detail::LiveValues live_;
};

inline detail::ModuleModel detail::module_model(const ModuleConfigs& module) {
    return module.model();
}

}  // namespace tempo
