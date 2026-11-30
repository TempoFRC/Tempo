#pragma once

#include <algorithm>
#include <cmath>
#include <optional>
#include <stdexcept>
#include <string>

#include "../DcMotor.h"
#include "../Types.h"
#include "../WheelTread.h"

namespace tempo::detail {

/// one swerve module's resolved hardware: what `ModuleConfigs` reads back and
/// what the route config sends the core. The drive motor includes the gear
/// reduction.
class ModuleModel {
public:
    /// physical hardware parameters for one swerve module.
    ///
    /// @param wheel_radius_m wheel radius in meters; e.g. `0.0508` for a 4-inch wheel
    /// @param max_drive_speed_mps measured max wheel surface speed at 12 V, in meters per second
    /// @param wheel_cof coefficient of friction between wheel and carpet
    /// @param drive_motor one drive motor with the gear reduction already applied via
    ///     `DcMotor::with_reduction`
    /// @param drive_current_limit_a stator current limit per drive motor, in amps
    /// @param drive_motor_count drive motors per module. Defaults to 1.
    /// @throws std::invalid_argument if a value is not finite and positive, or
    ///     `drive_motor_count` is below 1
    ModuleModel(double wheel_radius_m, double max_drive_speed_mps, double wheel_cof,
                      DcMotor drive_motor, double drive_current_limit_a, int drive_motor_count = 1)
        : wheel_radius_m_(wheel_radius_m),
          max_drive_speed_mps_(max_drive_speed_mps),
          wheel_cof_(wheel_cof),
          drive_motor_(drive_motor),
          drive_current_limit_a_(drive_current_limit_a),
          drive_motor_count_(drive_motor_count) {
        if (!std::isfinite(wheel_radius_m) || wheel_radius_m <= 0.0)
            throw std::invalid_argument("wheel_radius_m must be finite and positive");
        if (!std::isfinite(max_drive_speed_mps) || max_drive_speed_mps <= 0.0)
            throw std::invalid_argument("max_drive_speed_mps must be finite and positive");
        if (!std::isfinite(wheel_cof) || wheel_cof <= 0.0)
            throw std::invalid_argument("wheel_cof must be finite and positive");
        if (!std::isfinite(drive_current_limit_a) || drive_current_limit_a <= 0.0)
            throw std::invalid_argument("drive_current_limit_a must be finite and positive");
        if (drive_motor_count < 1) throw std::invalid_argument("drive_motor_count must be >= 1");
    }

    /// a module with a stated top speed, from an un-reduced motor and its reduction.
    ///
    /// @param wheel_radius_m wheel radius, in meters
    /// @param max_drive_speed_mps measured maximum wheel speed at 12 V, in meters per second
    /// @param wheel_cof coefficient of friction between wheel and carpet
    /// @param base_motor motor model for one drive motor before reduction
    /// @param gear_reduction motor rotations per wheel rotation; finite and positive
    /// @param drive_current_limit_a stator current limit per motor, in amps
    /// @param drive_motor_count drive motors per module. Defaults to 1.
    /// @return the module
    static ModuleModel from_gearing(double wheel_radius_m, double max_drive_speed_mps,
                                    double wheel_cof, DcMotor base_motor, double gear_reduction,
                                    double drive_current_limit_a, int drive_motor_count = 1) {
        validate_ratio(gear_reduction);
        return ModuleModel(wheel_radius_m, max_drive_speed_mps, wheel_cof,
                           base_motor.with_reduction(gear_reduction), drive_current_limit_a,
                           drive_motor_count);
    }

    /// a module whose top speed is estimated from the geared motor's free speed.
    ///
    /// @param wheel_radius_m wheel radius, in meters
    /// @param wheel_cof coefficient of friction between wheel and carpet
    /// @param base_motor motor model for one drive motor before reduction
    /// @param drive_ratio motor rotations per wheel rotation; finite and positive
    /// @param drive_current_limit_a stator current limit per motor, in amps
    /// @param drive_motor_count drive motors per module. Defaults to 1.
    /// @return the module
    static ModuleModel from_estimated_gearing(double wheel_radius_m, double wheel_cof,
                                              DcMotor base_motor, double drive_ratio,
                                              double drive_current_limit_a,
                                              int drive_motor_count = 1) {
        validate_ratio(drive_ratio);
        double speed = base_motor.with_reduction(drive_ratio).free_speed_rad_per_s * wheel_radius_m;
        auto result = from_gearing(wheel_radius_m, speed, wheel_cof, base_motor, drive_ratio,
                                   drive_current_limit_a, drive_motor_count);
        result.estimated_speed_ = true;
        return result;
    }

    /// Set the per-motor supply (battery-side) current limit in amps.
    ///
    /// A motor controller's supply current is about its motor current times the
    /// share of the bus voltage it applies, so the supply limit leaves the launch
    /// alone and takes more torque the faster the motor turns. Planned
    /// acceleration at speed follows it. A drive whose limits change with the
    /// robot's mode states the one it runs in autonomous. A curve measured by the
    /// calibration routines already includes it.
    ///
    /// @param supply_current_limit_a supply current limit per drive motor, in amps;
    ///     finite and positive
    /// @return a copy with the limit
    /// @throws std::invalid_argument if the limit is not finite and positive
    ModuleModel supply_current_limit(double supply_current_limit_a) const {
        if (!std::isfinite(supply_current_limit_a) || supply_current_limit_a <= 0.0)
            throw std::invalid_argument("supply_current_limit_a must be finite and positive");
        auto result = *this;
        result.supply_current_limit_a_ = supply_current_limit_a;
        return result;
    }

    /// wheel-side torque at the per-motor current limit, capped at nominal stall
    /// current and scaled by the number of geared drive motors.
    ///
    /// @return the wheel torque, in newton-meters
    double drive_wheel_torque_nm() const {
        return detail::drive_wheel_torque_nm(drive_motor_, drive_current_limit_a_, drive_motor_count_);
    }

    /// derive `TrajectoryConstraints` from net wheel torque from rest, after the
    /// static share of the loss calibrated at the measured maximum speed at 12 V,
    /// bounded by grip. The rest of that loss grows with speed, and the planner
    /// lowers acceleration at speed to match.
    /// Centripetal acceleration is COF * 9.81. Equal peaks indicate grip-limited
    /// acceleration; trajectory profiling shares longitudinal and lateral demand.
    ///
    /// @param robot_mass_kg total robot mass in kilograms (bumpers included)
    /// @param num_modules number of swerve modules. Defaults to 4.
    /// @return trajectory constraints derived from hardware physics
    TrajectoryConstraints derive_constraints(double robot_mass_kg, int num_modules = 4) const {
        if (!std::isfinite(robot_mass_kg) || robot_mass_kg <= 0.0)
            throw std::invalid_argument("robot_mass_kg must be finite and positive");
        if (num_modules < 1)
            throw std::invalid_argument("num_modules must be >= 1");
        double max_vel = max_drive_speed_mps_;
        // a preset's estimate is the model free speed itself, so only an explicit speed
        // carries a claim the motor model can contradict.
        if (!estimated_speed_) {
            report_drive_calibration("drive module", drive_motor_, drive_current_limit_a_,
                                             max_drive_speed_mps_, wheel_radius_m_);
        }
        double accel_from_torque = net_drive_wheel_torque_nm(drive_motor_, drive_current_limit_a_,
            drive_motor_count_, max_drive_speed_mps_, wheel_radius_m_, 1.0)
            / wheel_radius_m_ * num_modules / robot_mass_kg;
        if (accel_from_torque <= 0.0)
            throw std::invalid_argument("Drive current budget cannot overcome calibrated drivetrain losses at 12 V");
        double accel_from_friction = wheel_cof_ * kG;
        double max_accel = std::min(accel_from_torque, accel_from_friction);
        double max_centripetal = wheel_cof_ * kG;
        return TrajectoryConstraints{max_vel, max_accel, max_centripetal, 0.0, 0.0};
    }

    /// conservative physics-seeded feedforward lead (s) for the time-controlled followers, from the
    /// same hardware model, so the controller that *tracks* the trajectory isn't blind to the
    /// robot. Estimates the open-loop velocity time constant `tau = (mass/num_modules)*wheelRadius*
    /// maxDriveSpeed / (stallTorque*motorCount)` and takes a conservative, clamped fraction. A
    /// starting point; `TempoConfig::with_lag(...)` overrides it.
    ///
    /// @param robot_mass_kg total robot mass in kilograms (bumpers included)
    /// @param num_modules number of drive modules. Defaults to 4.
    /// @return the feedforward lead, in seconds (0 to 0.05)
    double derive_feedforward_latency(double robot_mass_kg, int num_modules = 4) const;

    /// the wheel radius.
    ///
    /// @return the wheel radius, in meters
    double wheel_radius_m() const { return wheel_radius_m_; }
    /// the maximum wheel surface speed at 12 V, measured or estimated from the motor's free speed.
    ///
    /// @return the top speed, in meters per second
    double max_drive_speed_mps() const { return max_drive_speed_mps_; }
    /// the coefficient of friction between wheel and carpet.
    ///
    /// @return the coefficient of friction
    double wheel_cof() const { return wheel_cof_; }
    /// one drive motor with the gear reduction applied.
    ///
    /// @return the geared drive motor model
    const DcMotor& drive_motor() const { return drive_motor_; }
    /// the stator current limit per drive motor.
    ///
    /// @return the current limit, in amps
    double drive_current_limit_a() const { return drive_current_limit_a_; }
    /// the supply (battery-side) current limit per drive motor.
    ///
    /// @return the supply current limit, in amps, or none
    std::optional<double> supply_current_limit_a() const { return supply_current_limit_a_; }
    /// the number of drive motors per module.
    ///
    /// @return the drive motor count
    int drive_motor_count() const { return drive_motor_count_; }

    /// checks a gear reduction.
    ///
    /// @param drive_ratio motor rotations per wheel rotation
    /// @throws std::invalid_argument if the ratio is not finite and positive
    static void validate_ratio(double drive_ratio) {
        if (!std::isfinite(drive_ratio) || drive_ratio <= 0.0)
            throw std::invalid_argument("[Tempo] driveRatio must be finite and positive; got "
                                        + std::to_string(drive_ratio));
    }

private:
    static constexpr double kG = 9.81;

    double wheel_radius_m_;
    double max_drive_speed_mps_;
    double wheel_cof_;
    DcMotor drive_motor_;
    double drive_current_limit_a_;
    int drive_motor_count_;
    bool estimated_speed_ = false;
    std::optional<double> supply_current_limit_a_;
};


/// One gearbox (side) of a differential/tank drive: a `DcMotor` with the gear
/// reduction already applied via `with_reduction()`, the motor count on this side,
/// the wheel radius, and the drive current limit. FRC R502 caps a robot at 4
/// propulsion motors, so each side has 1 or 2 (the config enforces a total of at most 4).
struct DifferentialSideModel {
    /// one drive motor with the gear reduction applied.
    DcMotor drive_motor{};
    /// how many drive motors are on this side; at least 1. Defaults to 1.
    int motor_count = 1;
    /// wheel radius, in meters. Defaults to 0.0762 (3 in).
    double wheel_radius_m = 0.0762;
    /// drive current limit of each motor, in amps. Defaults to 60.
    double drive_current_limit_a = 60.0;

    /// wheel-side tractive force at the per-motor current limit, capped at stall current (N).
    ///
    /// @return the tractive force, in newtons
    double tractive_force_n() const {
        return drive_wheel_torque_nm(drive_motor, drive_current_limit_a, motor_count) / wheel_radius_m;
    }

    /// checks the side's values.
    ///
    /// @param label the side's name in the error message, such as "left"
    /// @throws std::invalid_argument if a value is out of range
    void validate(const char* label) const {
        if (motor_count < 1)
            throw std::invalid_argument(std::string(label) + " differential side needs >= 1 motor");
        if (!std::isfinite(wheel_radius_m) || wheel_radius_m <= 0.0)
            throw std::invalid_argument(std::string(label) + " wheel_radius_m must be finite and positive");
        if (!std::isfinite(drive_current_limit_a) || drive_current_limit_a <= 0.0)
            throw std::invalid_argument(std::string(label) + " drive_current_limit_a must be finite and positive");
    }
};

/// a tank drivetrain's resolved hardware, independent left and right gearboxes
/// plus a track width, that derives `TrajectoryConstraints` from physics.
class DifferentialModel {
public:
    /// physical hardware for a tank drivetrain.
    ///
    /// @param left the left gearbox
    /// @param right the right gearbox
    /// @param max_drive_speed_mps measured top speed at 12 V, in meters per second
    /// @param track_width_m distance between the left and right wheels, in meters
    /// @param wheel_cof coefficient of friction. Defaults to 1.1 (Colson on carpet).
    /// @throws std::invalid_argument if the sides have more than 4 motors together, or a
    ///     value is not finite and positive
    DifferentialModel(DifferentialSideModel left, DifferentialSideModel right,
                            double max_drive_speed_mps, double track_width_m,
                            double wheel_cof = 1.1)
        : left_(left),
          right_(right),
          max_drive_speed_mps_(max_drive_speed_mps),
          track_width_m_(track_width_m),
          wheel_cof_(wheel_cof) {
        left.validate("left");
        right.validate("right");
        int total = left.motor_count + right.motor_count;
        if (total > 4)
            throw std::invalid_argument(
                "differential drive exceeds the FRC R502 limit of 4 propulsion motors");
        if (!std::isfinite(max_drive_speed_mps) || max_drive_speed_mps <= 0.0)
            throw std::invalid_argument("max_drive_speed_mps must be finite and positive");
        if (!std::isfinite(track_width_m) || track_width_m <= 0.0)
            throw std::invalid_argument("track_width_m must be finite and positive");
        if (!std::isfinite(wheel_cof) || wheel_cof <= 0.0)
            throw std::invalid_argument("wheel_cof must be finite and positive");
    }

    /// top speed = rated drive speed; acceleration = tighter of summed two-side
    /// net force and grip. Both gearboxes use the measured maximum speed at 12 V
    /// to calibrate their losses, and a launch from rest pays their static share.
    ///
    /// @param robot_mass_kg total robot mass in kilograms (bumpers included)
    /// @return the derived constraints
    /// @throws std::invalid_argument if the mass is not finite and positive, or the current
    ///     budget cannot overcome the drivetrain's losses
    TrajectoryConstraints derive_constraints(double robot_mass_kg) const {
        constexpr double kG = 9.81;
        if (!std::isfinite(robot_mass_kg) || robot_mass_kg <= 0.0)
            throw std::invalid_argument("robot_mass_kg must be finite and positive");
        double max_vel = max_drive_speed_mps_;
        // one shared speed calibrates both gearboxes, so each is checked against its own
        // motor model and current limit.
        report_drive_calibration("left gearbox", left_.drive_motor,
            left_.drive_current_limit_a, max_drive_speed_mps_, left_.wheel_radius_m);
        report_drive_calibration("right gearbox", right_.drive_motor,
            right_.drive_current_limit_a, max_drive_speed_mps_, right_.wheel_radius_m);
        const auto net_force = [&](const DifferentialSideModel& side) {
            return net_drive_wheel_torque_nm(side.drive_motor, side.drive_current_limit_a,
                side.motor_count, max_drive_speed_mps_, side.wheel_radius_m, 1.0) / side.wheel_radius_m;
        };
        double force = net_force(left_) + net_force(right_);
        if (force <= 0.0)
            throw std::invalid_argument("Drive current budget cannot overcome calibrated drivetrain losses at 12 V");
        double accel_from_torque = force / robot_mass_kg;
        double accel_from_friction = wheel_cof_ * kG;
        double max_accel = std::min(accel_from_torque, accel_from_friction);
        double max_centripetal = wheel_cof_ * kG;
        return TrajectoryConstraints{max_vel, max_accel, max_centripetal, 0.0, 0.0};
    }

    /// conservative physics-seeded feedforward lead (s) for the time-controlled followers, the
    /// differential analogue of `ModuleModel::derive_feedforward_latency`. Estimates the
    /// open-loop velocity time constant `tau = mass*wheelRadius*maxDriveSpeed / totalStallTorque`,
    /// takes a conservative clamped fraction, as a starting point.
    /// Defined in the library, which rounds each product before the sum of the two
    /// sides' stall torques.
    ///
    /// @param robot_mass_kg total robot mass in kilograms (bumpers included)
    /// @return the feedforward lead, in seconds
    double derive_feedforward_latency(double robot_mass_kg) const;

    /// the distance between the left and right wheels.
    ///
    /// @return the track width, in meters
    double track_width_m() const { return track_width_m_; }
    /// the left gearbox.
    ///
    /// @return the left side
    const DifferentialSideModel& left() const { return left_; }
    /// the right gearbox.
    ///
    /// @return the right side
    const DifferentialSideModel& right() const { return right_; }
    /// the measured top speed at 12 V.
    ///
    /// @return the top speed, in meters per second
    double max_drive_speed_mps() const { return max_drive_speed_mps_; }
    /// the wheel coefficient of friction.
    ///
    /// @return the coefficient of friction
    double wheel_cof() const { return wheel_cof_; }

private:
    DifferentialSideModel left_, right_;
    double max_drive_speed_mps_, track_width_m_, wheel_cof_;
};

}  // namespace tempo::detail
