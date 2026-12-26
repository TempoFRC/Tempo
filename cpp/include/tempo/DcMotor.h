#pragma once

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <numbers>
#include <optional>
#include <stdexcept>
#include <string>

#include "Types.h"
#include "WheelTread.h"

#include "detail/Console.h"

// the motor presets read WPILib's own DCMotor when its header is on the include
// path, so a robot program gets the constants Java and Python read on the same
// WPILib release (WPILib 2027 alpha-8 changed the Kraken X60 ones).
// An explicit -DTEMPO_WPILIB_YEAR picks between the two when both are present.
#if (!defined(TEMPO_WPILIB_YEAR) || TEMPO_WPILIB_YEAR >= 2027) && __has_include(<wpi/math/system/DCMotor.hpp>)
#include <wpi/math/system/DCMotor.hpp>
#define TEMPO_DCMOTOR_PRESETS_FROM_WPILIB 1
namespace tempo::detail {
using WpilibDcMotor = ::wpi::math::DCMotor;
}  // namespace tempo::detail
#elif (!defined(TEMPO_WPILIB_YEAR) || TEMPO_WPILIB_YEAR < 2027) && __has_include(<frc/system/plant/DCMotor.h>)
#include <frc/system/plant/DCMotor.h>
#define TEMPO_DCMOTOR_PRESETS_FROM_WPILIB 1
namespace tempo::detail {
using WpilibDcMotor = ::frc::DCMotor;
}  // namespace tempo::detail
#endif

namespace tempo {

/// WPILib-free `DCMotor` model: `torque(current) = current * Kt`, where
/// `Kt = stall_torque / stall_current`. `with_reduction(r)` returns the
/// wheel-side motor after a gear reduction (scales `Kt` by `r`), matching
/// PathPlanner / WPILib `DCMotor::withReduction`.
///
/// the presets are WPILib's `DCMotor` models for the WPILib on the include
/// path, so constraints derived here match the Java and Python wrappers on the
/// same WPILib release.
struct DcMotor {
    /// voltage the other constants are rated at, in volts. Defaults to 12.
    double nominal_voltage_v = 12.0;
    /// torque at stall, in newton-meters.
    double stall_torque_nm = 0.0;
    /// current at stall, in amps.
    double stall_current_a = 1.0;
    /// current with no load, in amps.
    double free_current_a = 0.0;
    /// speed with no load, in radians per second.
    double free_speed_rad_per_s = 0.0;

    /// torque constant (N·m per amp).
    ///
    /// @return the torque constant, in newton-meters per amp
    double kt() const { return stall_torque_nm / stall_current_a; }

    /// torque (N·m) produced at `current_a` amps.
    ///
    /// @param current_a the motor current, in amps
    /// @return the torque, in newton-meters
    double torque(double current_a) const { return current_a * kt(); }

    /// this motor behind a `ratio:1` gear reduction (wheel-side).
    ///
    /// @param ratio motor rotations per output rotation
    /// @return the geared motor model
    DcMotor with_reduction(double ratio) const {
        return DcMotor{nominal_voltage_v, stall_torque_nm * ratio, stall_current_a,
                       free_current_a, free_speed_rad_per_s / ratio};
    }

    // Presets: one motor, before gearing. With WPILib's DCMotor header on the
    // include path, each preset is that DCMotor factory's model; without WPILib
    // (desktop builds), the constants WPILib 2026.2.1 and 2027 alpha-6 and alpha-7 ship.
    // tests/fixtures/api/motorPresets.json lists them per WPILib release.
    //
    // WPILib 2027 beta 1 spells three of the factories differently (NEO -> Neo), so
    // those presets name both spellings and call the one the header declares.
#if defined(TEMPO_DCMOTOR_PRESETS_FROM_WPILIB)
#define TEMPO_DCMOTOR_PRESET(wpilib, ...) return from_wpilib(detail::WpilibDcMotor::wpilib())
#define TEMPO_DCMOTOR_PRESET_EITHER(alpha, beta, ...)                                      \
    return from_wpilib([]<typename Motor>(const Motor*) {                                  \
        if constexpr (requires { Motor::beta(); }) return Motor::beta();                   \
        else return Motor::alpha();                                                        \
    }(static_cast<const detail::WpilibDcMotor*>(nullptr)))
#else
#define TEMPO_DCMOTOR_PRESET(wpilib, ...) return DcMotor{__VA_ARGS__}
#define TEMPO_DCMOTOR_PRESET_EITHER(alpha, beta, ...) return DcMotor{__VA_ARGS__}
#endif
    /// one Kraken X60, before gearing.
    ///
    /// @return the motor model
    static DcMotor kraken_x60()     { TEMPO_DCMOTOR_PRESET(KrakenX60,    12.0, 7.09, 366.0, 2.0,   6000 * std::numbers::pi / 30); }
    /// one Kraken X60 with FOC, before gearing.
    ///
    /// @return the motor model
    static DcMotor kraken_x60_foc() { TEMPO_DCMOTOR_PRESET_EITHER(KrakenX60FOC, KrakenX60Foc, 12.0, 9.37, 483.0, 2.0,   5800 * std::numbers::pi / 30); }
    /// one Falcon 500, before gearing.
    ///
    /// @return the motor model
    static DcMotor falcon500()      { TEMPO_DCMOTOR_PRESET(Falcon500,    12.0, 4.69, 257.0, 1.5,   6380 * std::numbers::pi / 30); }
    /// one Falcon 500 with FOC, before gearing.
    ///
    /// @return the motor model
    static DcMotor falcon500_foc()  { TEMPO_DCMOTOR_PRESET_EITHER(Falcon500FOC, Falcon500Foc, 12.0, 5.84, 304.0, 1.5,   6080 * std::numbers::pi / 30); }
    /// one REV NEO, before gearing.
    ///
    /// @return the motor model
    static DcMotor neo()            { TEMPO_DCMOTOR_PRESET_EITHER(NEO, Neo, 12.0, 2.60, 105.0, 1.8,   5676 * std::numbers::pi / 30); }
    /// one REV NEO Vortex, before gearing.
    ///
    /// @return the motor model
    static DcMotor neo_vortex()     { TEMPO_DCMOTOR_PRESET(NeoVortex,    12.0, 3.60, 211.0, 3.615, 6784 * std::numbers::pi / 30); }
    /// one CIM, before gearing.
    ///
    /// @return the motor model
    static DcMotor cim()            { TEMPO_DCMOTOR_PRESET(CIM,          12.0, 2.42, 133.0, 2.7,   5310 * std::numbers::pi / 30); }
    /// one Mini CIM, before gearing.
    ///
    /// @return the motor model
    static DcMotor mini_cim()       { TEMPO_DCMOTOR_PRESET(MiniCIM,      12.0, 1.41, 89.0,  3.0,   5840 * std::numbers::pi / 30); }
#undef TEMPO_DCMOTOR_PRESET
#undef TEMPO_DCMOTOR_PRESET_EITHER

private:
#if defined(TEMPO_DCMOTOR_PRESETS_FROM_WPILIB)
    static DcMotor from_wpilib(const detail::WpilibDcMotor& motor) {
        return DcMotor{motor.nominalVoltage.value(), motor.stallTorque.value(),
                       motor.stallCurrent.value(), motor.freeCurrent.value(),
                       motor.freeSpeed.value()};
    }
#endif
};

namespace detail {

// current budgets apply before the nominal-voltage stall-current cap.
inline double drive_wheel_torque_nm(const DcMotor& motor, double current_per_motor_a, int motor_count) {
    return motor.torque(std::min(current_per_motor_a, motor.stall_current_a)) * motor_count;
}

// measured maximum wheel speed at 12 V calibrates physical losses independently
// of a preset's operating-current budget or a trajectory's velocity cap.
//
double net_drive_wheel_torque_nm(const DcMotor& motor, double current_per_motor_a,
        int motor_count, double max_drive_speed_mps, double wheel_radius_m, double current_fraction);

/// the drivetrain-loss calibration warning for a supplied 12 V wheel speed, or an empty
/// string when the speed explains itself as a measurement. `group` names the motor group
/// the numbers belong to.
///
/// Java, C++, Python and the editor evaluate the same two predicates on the same
/// quantities and report the same sentences.
/// The Rust core evaluates the calibration and formats the message.
std::string drive_calibration_warning(const char* group, const DcMotor& motor,
        double current_per_motor_a, double max_drive_speed_mps, double wheel_radius_m);

/// hand a calibration warning to the `LiveWarningScope` on this thread.
///
/// @param message the warning
/// @return whether a scope took it
bool say_in_live_scope(const std::string& message);

/// Report `drive_calibration_warning` on stderr. Warning severity, not a throw: a slow
/// drivetrain remains a buildable configuration, and the constraints derive either way.
/// The hard failure stays with a loss that takes the whole current budget, where no
/// acceleration is left to derive.
inline void report_drive_calibration(const char* group, const DcMotor& motor,
        double current_per_motor_a, double max_drive_speed_mps, double wheel_radius_m) {
    const std::string message = drive_calibration_warning(group, motor, current_per_motor_a,
                                                          max_drive_speed_mps, wheel_radius_m);
    if (message.empty() || say_in_live_scope(message)) return;
    if (!detail::console_quiet()) {
        std::fputs(message.c_str(), stderr);
        std::fputc('\n', stderr);
    }
}

}  // namespace detail

} // namespace tempo
