#pragma once

#include <optional>

#include "ModuleConfigs.h"
#include "WheelTread.h"
#include "detail/ConfigUnits.h"

// the unit form of a preset: the stator limit and the optional supply limit in
// any current unit.
#if TEMPO_CONFIG_UNITS_SEASON > 0
#define TEMPO_DETAIL_PRESET_UNITS(name, Gear)                                           \
    static ModuleConfigs name(Gear gear, DcMotor motor,                                 \
                              ::tempo::detail::config_units::ampere_t stator_limit,     \
                              std::optional<::tempo::detail::config_units::ampere_t>    \
                                  supply_limit = std::nullopt) {                        \
        return name(gear, motor, stator_limit.value(),                                  \
                    supply_limit ? std::optional<double>(supply_limit->value())         \
                                 : std::nullopt);                                       \
    }
#else
#define TEMPO_DETAIL_PRESET_UNITS(name, Gear)
#endif

namespace tempo {

/// `ModuleConfigs` presets for common FRC swerve modules.
/// Each preset takes the drive motor, the stator current limit and, optionally,
/// the supply current limit. Wheel radius and
/// gear ratio are the vendor's published values, to the two decimals the vendor
/// prints. The default grip is the `WheelTread` value for the wheel the vendor
/// lists first for that module; a module with no named tread defaults to a COF
/// of 1.0, which is an assumption. Maximum speed is estimated from geared motor
/// free speed.
///
/// ```cpp
/// auto module = tempo::SwerveModules::SDS::MK4i(
///     tempo::SwerveModules::SdsMk4iGear::L2, tempo::DcMotor::kraken_x60_foc(), 60.0);
/// ```
///
/// the factory names keep the vendors' product capitalization (MK4i,
/// SwerveX2s, MaxSwerve).
///
/// `.tread(...)`, `.cof(...)`, `.wheel_radius(...)` and `.top_speed(...)` on the
/// result state the installed wheel and measured performance.
///
/// Derived constraints require these values to match the robot's hardware revision.
class SwerveModules {
public:
    SwerveModules() = delete;

    /// Drive gear ratios for the SDS MK4 swerve module.
    enum class SdsMk4Gear {
        L1, ///< 8.14:1.
        L2, ///< 6.75:1.
        L3, ///< 6.12:1.
        L4  ///< 5.14:1.
    };
    /// Drive gear ratios for the SDS MK4i swerve module.
    /// The plus ratios are the L ratios with the 16T Drive Pinion Adapter Kit fitted in
    /// place of the 14T pinion.
    enum class SdsMk4iGear {
        L1,      ///< 8.14:1.
        L2,      ///< 6.75:1.
        L3,      ///< 6.12:1.
        L1_Plus, ///< 7.13:1, with the 16T drive pinion adapter kit.
        L2_Plus, ///< 5.90:1, with the 16T drive pinion adapter kit.
        L3_Plus  ///< 5.36:1, with the 16T drive pinion adapter kit.
    };
    /// Drive gear ratios for the SDS MK4n swerve module.
    enum class SdsMk4nGear {
        L1_Plus, ///< 7.13:1.
        L2_Plus, ///< 5.90:1.
        L3_Plus  ///< 5.36:1.
    };
    /// Drive gear ratios for the SDS MK4c swerve module.
    enum class SdsMk4cGear {
        L1_Plus, ///< 7.13:1.
        L2_Plus, ///< 5.90:1.
        L3_Plus  ///< 5.36:1.
    };
    /// Drive gear ratios for SDS MK5-family swerve modules.
    enum class SdsMk5Gear {
        R1, ///< 7.03:1, 12T pinion.
        R2, ///< 6.03:1, 14T pinion.
        R3  ///< 5.27:1, 16T pinion.
    };
    /// Drive gear ratios for the Thrifty Swerve module.
    /// Each is named by its motor pinion and second-stage gear: T12_18 is the 12T pinion
    /// with the 18T gear.
    enum class ThriftySwerveGear {
        T12_18, ///< 6.75:1.
        T13_18, ///< 6.23:1.
        T14_18, ///< 5.79:1.
        T12_16, ///< 6.00:1.
        T13_16, ///< 5.54:1.
        T14_16  ///< 5.14:1.
    };
    /// Drive gear ratios for the WCP Swerve X module.
    enum class WcpSwerveXGear {
        X1_10T, ///< 7.85:1.
        X1_11T, ///< 7.13:1.
        X1_12T, ///< 6.54:1.
        X2_10T, ///< 6.56:1.
        X2_11T, ///< 5.96:1.
        X2_12T, ///< 5.46:1.
        X3_12T, ///< 5.14:1.
        X3_13T, ///< 4.75:1.
        X3_14T  ///< 4.41:1.
    };
    /// Drive gear ratios for the WCP Swerve X module in its flipped, gear-driven configuration.
    enum class WcpSwerveXFlippedGear {
        X1_10T, ///< 8.10:1.
        X1_11T, ///< 7.36:1.
        X1_12T, ///< 6.75:1.
        X2_10T, ///< 6.72:1.
        X2_11T, ///< 6.11:1.
        X2_12T, ///< 5.60:1.
        X3_10T, ///< 5.51:1.
        X3_11T, ///< 5.01:1.
        X3_12T  ///< 4.59:1.
    };
    /// Drive gear ratios for the WCP Swerve X module in its flipped, belt-driven configuration.
    /// WCP names these belt kits by their ratio.
    enum class WcpSwerveXFlippedBeltGear {
        Ratio_7_80, ///< 7.80:1.
        Ratio_6_55, ///< 6.55:1.
        Ratio_5_50  ///< 5.50:1.
    };
    /// Drive gear ratios for the WCP Swerve X2 module.
    enum class WcpSwerveX2Gear {
        X1_10T, ///< 7.67:1.
        X1_11T, ///< 6.98:1.
        X1_12T, ///< 6.39:1.
        X2_10T, ///< 6.82:1.
        X2_11T, ///< 6.20:1.
        X2_12T, ///< 5.68:1.
        X3_10T, ///< 6.48:1.
        X3_11T, ///< 5.89:1.
        X3_12T, ///< 5.40:1.
        X4_10T, ///< 5.67:1.
        X4_11T, ///< 5.15:1.
        X4_12T  ///< 4.73:1.
    };
    /// Drive gear ratios for the WCP Swerve X2S module.
    enum class WcpSwerveX2sGear {
        X1_15T, ///< 6.00:1.
        X1_16T, ///< 5.63:1.
        X1_17T, ///< 5.29:1.
        X2_17T, ///< 4.94:1.
        X2_18T, ///< 4.67:1.
        X2_19T, ///< 4.42:1.
        X3_19T, ///< 4.11:1.
        X3_20T, ///< 3.90:1.
        X3_21T  ///< 3.71:1.
    };
    /// Drive gear ratios for the WCP Swerve XS module.
    enum class WcpSwerveXsGear {
        X1_12T, ///< 6.00:1.
        X1_13T, ///< 5.54:1.
        X1_14T, ///< 5.14:1.
        X2_14T, ///< 4.71:1.
        X2_15T, ///< 4.40:1.
        X2_16T  ///< 4.13:1.
    };
    /// Drive gear ratios for the REV MAXSwerve module.
    /// The names are REV's, except that REV calls Mid "Medium". Low, Mid and High come in
    /// the base kit; the extra-high ratios need the Gear Ratio Upgrade Kit. A Kraken X60 or
    /// NEO 2.0 fits through the 15T Spline Input Kit, whose 14T pinion gives High,
    /// ExtraHigh1 and ExtraHigh2 only.
    enum class RevMaxSwerveGear {
        Low,        ///< 5.50:1, 12T pinion, 22T spur gear.
        Mid,        ///< 5.08:1, 13T pinion, 22T spur gear.
        High,       ///< 4.71:1, 14T pinion, 22T spur gear.
        ExtraHigh1, ///< 4.50:1, 14T pinion, 21T spur gear.
        ExtraHigh2, ///< 4.29:1, 14T pinion, 20T spur gear.
        ExtraHigh3, ///< 4.00:1, 15T pinion, 20T spur gear.
        ExtraHigh4, ///< 3.75:1, 16T pinion, 20T spur gear.
        ExtraHigh5  ///< 3.56:1, 16T pinion, 19T spur gear.
    };

    /// Swerve Drive Specialties.
    struct SDS {
        /// SDS MK4: 4 in wheel. The default grip is the Colson wheel's
        /// (`WheelTread::Colson`, 0.899), the wheel option SDS lists first; the billet
        /// wheel with neoprene tread grips differently.
        ///
        /// @param gear the module's drive gearing
        /// @param motor one drive motor before reduction, such as `DcMotor::kraken_x60_foc()`
        /// @param current_limit_a stator current limit per drive motor, in amps
        /// @param supply_limit_a supply current limit per drive motor, in amps; none by default
        /// @return the module config, with its top speed estimated from the motor's free speed
        static ModuleConfigs MK4(SdsMk4Gear gear, DcMotor motor, double current_limit_a,
            std::optional<double> supply_limit_a = std::nullopt) {
            return module(kSdsFourInWheelRadiusM, wheel_tread_cof(WheelTread::Colson), mk4_ratio(gear), motor,
                          current_limit_a, supply_limit_a);
        }
        TEMPO_DETAIL_PRESET_UNITS(MK4, SdsMk4Gear)
        /// SDS MK4i: 4 in wheel. The default grip is the Colson wheel's
        /// (`WheelTread::Colson`, 0.899), the wheel option SDS lists first; the billet
        /// wheel with neoprene tread grips differently.
        ///
        /// @param gear the module's drive gearing
        /// @param motor one drive motor before reduction, such as `DcMotor::kraken_x60_foc()`
        /// @param current_limit_a stator current limit per drive motor, in amps
        /// @param supply_limit_a supply current limit per drive motor, in amps; none by default
        /// @return the module config, with its top speed estimated from the motor's free speed
        static ModuleConfigs MK4i(SdsMk4iGear gear, DcMotor motor, double current_limit_a,
            std::optional<double> supply_limit_a = std::nullopt) {
            return module(kSdsFourInWheelRadiusM, wheel_tread_cof(WheelTread::Colson), mk4i_ratio(gear), motor,
                          current_limit_a, supply_limit_a);
        }
        TEMPO_DETAIL_PRESET_UNITS(MK4i, SdsMk4iGear)
        /// SDS MK4c: 4 in wheel. The default grip is the Colson wheel's
        /// (`WheelTread::Colson`, 0.899), the wheel option SDS lists first; the billet
        /// wheel with neoprene tread grips differently.
        ///
        /// @param gear the module's drive gearing
        /// @param motor one drive motor before reduction, such as `DcMotor::kraken_x60_foc()`
        /// @param current_limit_a stator current limit per drive motor, in amps
        /// @param supply_limit_a supply current limit per drive motor, in amps; none by default
        /// @return the module config, with its top speed estimated from the motor's free speed
        static ModuleConfigs MK4c(SdsMk4cGear gear, DcMotor motor, double current_limit_a,
            std::optional<double> supply_limit_a = std::nullopt) {
            return module(kSdsFourInWheelRadiusM, wheel_tread_cof(WheelTread::Colson), mk4c_ratio(gear), motor,
                          current_limit_a, supply_limit_a);
        }
        TEMPO_DETAIL_PRESET_UNITS(MK4c, SdsMk4cGear)
        /// SDS MK4n: 4 in wheel. The default grip is the Colson wheel's
        /// (`WheelTread::Colson`, 0.899), the wheel option SDS lists first; the billet
        /// wheel with neoprene tread grips differently.
        ///
        /// @param gear the module's drive gearing
        /// @param motor one drive motor before reduction, such as `DcMotor::kraken_x60_foc()`
        /// @param current_limit_a stator current limit per drive motor, in amps
        /// @param supply_limit_a supply current limit per drive motor, in amps; none by default
        /// @return the module config, with its top speed estimated from the motor's free speed
        static ModuleConfigs MK4n(SdsMk4nGear gear, DcMotor motor, double current_limit_a,
            std::optional<double> supply_limit_a = std::nullopt) {
            return module(kSdsFourInWheelRadiusM, wheel_tread_cof(WheelTread::Colson), mk4n_ratio(gear), motor,
                          current_limit_a, supply_limit_a);
        }
        TEMPO_DETAIL_PRESET_UNITS(MK4n, SdsMk4nGear)
        /// SDS MK5i: 4 in wheel. The default grip is the molded Spike Grip wheel's
        /// (`WheelTread::SpikeGrip`, 1.6), the wheel option SDS lists first.
        ///
        /// @param gear the module's drive gearing
        /// @param motor one drive motor before reduction, such as `DcMotor::kraken_x60_foc()`
        /// @param current_limit_a stator current limit per drive motor, in amps
        /// @param supply_limit_a supply current limit per drive motor, in amps; none by default
        /// @return the module config, with its top speed estimated from the motor's free speed
        static ModuleConfigs MK5i(SdsMk5Gear gear, DcMotor motor, double current_limit_a,
            std::optional<double> supply_limit_a = std::nullopt) {
            return module(kSdsFourInWheelRadiusM, wheel_tread_cof(WheelTread::SpikeGrip), mk5_ratio(gear), motor,
                          current_limit_a, supply_limit_a);
        }
        TEMPO_DETAIL_PRESET_UNITS(MK5i, SdsMk5Gear)
        /// SDS MK5n: 4 in wheel. The default grip is the molded Spike Grip wheel's
        /// (`WheelTread::SpikeGrip`, 1.6), the wheel option SDS lists first.
        ///
        /// @param gear the module's drive gearing
        /// @param motor one drive motor before reduction, such as `DcMotor::kraken_x60_foc()`
        /// @param current_limit_a stator current limit per drive motor, in amps
        /// @param supply_limit_a supply current limit per drive motor, in amps; none by default
        /// @return the module config, with its top speed estimated from the motor's free speed
        static ModuleConfigs MK5n(SdsMk5Gear gear, DcMotor motor, double current_limit_a,
            std::optional<double> supply_limit_a = std::nullopt) {
            return module(kSdsFourInWheelRadiusM, wheel_tread_cof(WheelTread::SpikeGrip), mk5_ratio(gear), motor,
                          current_limit_a, supply_limit_a);
        }
        TEMPO_DETAIL_PRESET_UNITS(MK5n, SdsMk5Gear)
    };

    /// WestCoast Products.
    struct WCP {
        /// WCP Swerve X: 4 in wheel. The default COF of 1.0 is an assumption with no
        /// measurement behind it; state the installed tread or COF.
        ///
        /// @param gear the module's drive gearing
        /// @param motor one drive motor before reduction, such as `DcMotor::kraken_x60_foc()`
        /// @param current_limit_a stator current limit per drive motor, in amps
        /// @param supply_limit_a supply current limit per drive motor, in amps; none by default
        /// @return the module config, with its top speed estimated from the motor's free speed
        static ModuleConfigs SwerveX(WcpSwerveXGear gear, DcMotor motor, double current_limit_a,
            std::optional<double> supply_limit_a = std::nullopt) {
            return module(kWcpFourInWheelRadiusM, kUnmeasuredWheelCof, swerve_x_ratio(gear), motor,
                          current_limit_a, supply_limit_a);
        }
        TEMPO_DETAIL_PRESET_UNITS(SwerveX, WcpSwerveXGear)
        /// WCP Swerve X, flipped with gears below: 4 in wheel. The default COF of 1.0 is an
        /// assumption with no measurement behind it; state the installed tread or COF.
        ///
        /// @param gear the module's drive gearing
        /// @param motor one drive motor before reduction, such as `DcMotor::kraken_x60_foc()`
        /// @param current_limit_a stator current limit per drive motor, in amps
        /// @param supply_limit_a supply current limit per drive motor, in amps; none by default
        /// @return the module config, with its top speed estimated from the motor's free speed
        static ModuleConfigs SwerveXFlipped(WcpSwerveXFlippedGear gear, DcMotor motor, double current_limit_a,
            std::optional<double> supply_limit_a = std::nullopt) {
            return module(kWcpFourInWheelRadiusM, kUnmeasuredWheelCof, swerve_x_flipped_ratio(gear), motor,
                          current_limit_a, supply_limit_a);
        }
        TEMPO_DETAIL_PRESET_UNITS(SwerveXFlipped, WcpSwerveXFlippedGear)
        /// WCP Swerve X, flipped with belts: 4 in wheel. The default COF of 1.0 is an
        /// assumption with no measurement behind it; state the installed tread or COF.
        ///
        /// @param gear the module's drive gearing
        /// @param motor one drive motor before reduction, such as `DcMotor::kraken_x60_foc()`
        /// @param current_limit_a stator current limit per drive motor, in amps
        /// @param supply_limit_a supply current limit per drive motor, in amps; none by default
        /// @return the module config, with its top speed estimated from the motor's free speed
        static ModuleConfigs SwerveXFlippedBelt(WcpSwerveXFlippedBeltGear gear, DcMotor motor, double current_limit_a,
            std::optional<double> supply_limit_a = std::nullopt) {
            return module(kWcpFourInWheelRadiusM, kUnmeasuredWheelCof, swerve_x_flipped_belt_ratio(gear), motor,
                          current_limit_a, supply_limit_a);
        }
        TEMPO_DETAIL_PRESET_UNITS(SwerveXFlippedBelt, WcpSwerveXFlippedBeltGear)
        /// WCP Swerve X2: 4 in wheel. The default COF of 1.0 is an assumption with no
        /// measurement behind it; state the installed tread or COF.
        ///
        /// @param gear the module's drive gearing
        /// @param motor one drive motor before reduction, such as `DcMotor::kraken_x60_foc()`
        /// @param current_limit_a stator current limit per drive motor, in amps
        /// @param supply_limit_a supply current limit per drive motor, in amps; none by default
        /// @return the module config, with its top speed estimated from the motor's free speed
        static ModuleConfigs SwerveX2(WcpSwerveX2Gear gear, DcMotor motor, double current_limit_a,
            std::optional<double> supply_limit_a = std::nullopt) {
            return module(kWcpFourInWheelRadiusM, kUnmeasuredWheelCof, swerve_x2_ratio(gear), motor,
                          current_limit_a, supply_limit_a);
        }
        TEMPO_DETAIL_PRESET_UNITS(SwerveX2, WcpSwerveX2Gear)
        /// WCP Swerve X2S: 3.5 in wheel. The default COF of 1.0 is an assumption with no
        /// measurement behind it; state the installed tread or COF.
        ///
        /// @param gear the module's drive gearing
        /// @param motor one drive motor before reduction, such as `DcMotor::kraken_x60_foc()`
        /// @param current_limit_a stator current limit per drive motor, in amps
        /// @param supply_limit_a supply current limit per drive motor, in amps; none by default
        /// @return the module config, with its top speed estimated from the motor's free speed
        static ModuleConfigs SwerveX2s(WcpSwerveX2sGear gear, DcMotor motor, double current_limit_a,
            std::optional<double> supply_limit_a = std::nullopt) {
            return module(kWcpThreeAndHalfInWheelRadiusM, kUnmeasuredWheelCof, swerve_x2s_ratio(gear), motor,
                          current_limit_a, supply_limit_a);
        }
        TEMPO_DETAIL_PRESET_UNITS(SwerveX2s, WcpSwerveX2sGear)
        /// WCP Swerve XS: 3 in wheel. The default COF of 1.0 is an assumption with no
        /// measurement behind it; state the installed tread or COF.
        ///
        /// @param gear the module's drive gearing
        /// @param motor one drive motor before reduction, such as `DcMotor::kraken_x60_foc()`
        /// @param current_limit_a stator current limit per drive motor, in amps
        /// @param supply_limit_a supply current limit per drive motor, in amps; none by default
        /// @return the module config, with its top speed estimated from the motor's free speed
        static ModuleConfigs SwerveXs(WcpSwerveXsGear gear, DcMotor motor, double current_limit_a,
            std::optional<double> supply_limit_a = std::nullopt) {
            return module(kWcpThreeInWheelRadiusM, kUnmeasuredWheelCof, swerve_xs_ratio(gear), motor,
                          current_limit_a, supply_limit_a);
        }
        TEMPO_DETAIL_PRESET_UNITS(SwerveXs, WcpSwerveXsGear)
    };

    /// REV Robotics.
    struct REV {
        /// REV MAXSwerve: 3 in wheel. The default COF of 1.0 is an assumption with no
        /// measurement behind it; state the installed tread or COF.
        ///
        /// @param gear the module's drive gearing
        /// @param motor one drive motor before reduction, such as `DcMotor::kraken_x60_foc()`
        /// @param current_limit_a stator current limit per drive motor, in amps
        /// @param supply_limit_a supply current limit per drive motor, in amps; none by default
        /// @return the module config, with its top speed estimated from the motor's free speed
        static ModuleConfigs MaxSwerve(RevMaxSwerveGear gear, DcMotor motor, double current_limit_a,
            std::optional<double> supply_limit_a = std::nullopt) {
            return module(kMaxswerveWheelRadiusM, kUnmeasuredWheelCof, max_swerve_ratio(gear), motor,
                          current_limit_a, supply_limit_a);
        }
        TEMPO_DETAIL_PRESET_UNITS(MaxSwerve, RevMaxSwerveGear)
    };

    /// The Thrifty Bot.
    struct TTB {
        /// Thrifty Swerve: 4 in wheel. The default COF of 1.0 is an assumption with no
        /// measurement behind it; state the installed tread or COF.
        ///
        /// @param gear the module's drive gearing
        /// @param motor one drive motor before reduction, such as `DcMotor::kraken_x60_foc()`
        /// @param current_limit_a stator current limit per drive motor, in amps
        /// @param supply_limit_a supply current limit per drive motor, in amps; none by default
        /// @return the module config, with its top speed estimated from the motor's free speed
        static ModuleConfigs ThriftySwerve(ThriftySwerveGear gear, DcMotor motor, double current_limit_a,
            std::optional<double> supply_limit_a = std::nullopt) {
            return module(kThriftyWheelRadiusM, kUnmeasuredWheelCof, thrifty_swerve_ratio(gear), motor,
                          current_limit_a, supply_limit_a);
        }
        TEMPO_DETAIL_PRESET_UNITS(ThriftySwerve, ThriftySwerveGear)
    };

private:
    static constexpr double kSdsFourInWheelRadiusM = 0.0508;
    static constexpr double kThriftyWheelRadiusM = 0.0508;
    static constexpr double kWcpFourInWheelRadiusM = 0.0508;
    static constexpr double kWcpThreeAndHalfInWheelRadiusM = 0.04445;
    static constexpr double kWcpThreeInWheelRadiusM = 0.0381;
    static constexpr double kMaxswerveWheelRadiusM = 0.0381;
    static constexpr double kUnmeasuredWheelCof = 1.0;

    static ModuleConfigs module(double wheel_radius_m, double wheel_cof, double drive_ratio,
                                DcMotor drive_motor, double current_limit_a,
                                std::optional<double> supply_limit_a) {
        ModuleConfigs out;
        out.wheel_radius(wheel_radius_m).cof(wheel_cof).motor(drive_motor).ratio(drive_ratio)
            .stator_current_limit(current_limit_a);
        if (supply_limit_a) out.supply_current_limit(*supply_limit_a);
        return out;
    }

    static double mk4_ratio(SdsMk4Gear g) {
        switch (g) {
            case SdsMk4Gear::L1: return 8.14;
            case SdsMk4Gear::L2: return 6.75;
            case SdsMk4Gear::L3: return 6.12;
            case SdsMk4Gear::L4: return 5.14;
        }
        return 6.75;
    }
    static double mk4i_ratio(SdsMk4iGear g) {
        switch (g) {
            case SdsMk4iGear::L1: return 8.14;
            case SdsMk4iGear::L2: return 6.75;
            case SdsMk4iGear::L3: return 6.12;
            case SdsMk4iGear::L1_Plus: return 7.13;
            case SdsMk4iGear::L2_Plus: return 5.90;
            case SdsMk4iGear::L3_Plus: return 5.36;
        }
        return 6.75;
    }
    static double mk4n_ratio(SdsMk4nGear g) {
        switch (g) {
            case SdsMk4nGear::L1_Plus: return 7.13;
            case SdsMk4nGear::L2_Plus: return 5.90;
            case SdsMk4nGear::L3_Plus: return 5.36;
        }
        return 5.90;
    }
    static double mk4c_ratio(SdsMk4cGear g) {
        switch (g) {
            case SdsMk4cGear::L1_Plus: return 7.13;
            case SdsMk4cGear::L2_Plus: return 5.90;
            case SdsMk4cGear::L3_Plus: return 5.36;
        }
        return 5.90;
    }
    static double mk5_ratio(SdsMk5Gear g) {
        switch (g) {
            case SdsMk5Gear::R1: return 7.03;
            case SdsMk5Gear::R2: return 6.03;
            case SdsMk5Gear::R3: return 5.27;
        }
        return 6.03;
    }
    static double thrifty_swerve_ratio(ThriftySwerveGear g) {
        switch (g) {
            case ThriftySwerveGear::T12_18: return 6.75;
            case ThriftySwerveGear::T13_18: return 6.23;
            case ThriftySwerveGear::T14_18: return 5.79;
            case ThriftySwerveGear::T12_16: return 6.00;
            case ThriftySwerveGear::T13_16: return 5.54;
            case ThriftySwerveGear::T14_16: return 5.14;
        }
        return 6.75;
    }
    static double swerve_x_ratio(WcpSwerveXGear g) {
        switch (g) {
            case WcpSwerveXGear::X1_10T: return 7.85;
            case WcpSwerveXGear::X1_11T: return 7.13;
            case WcpSwerveXGear::X1_12T: return 6.54;
            case WcpSwerveXGear::X2_10T: return 6.56;
            case WcpSwerveXGear::X2_11T: return 5.96;
            case WcpSwerveXGear::X2_12T: return 5.46;
            case WcpSwerveXGear::X3_12T: return 5.14;
            case WcpSwerveXGear::X3_13T: return 4.75;
            case WcpSwerveXGear::X3_14T: return 4.41;
        }
        return 6.54;
    }
    static double swerve_x_flipped_ratio(WcpSwerveXFlippedGear g) {
        switch (g) {
            case WcpSwerveXFlippedGear::X1_10T: return 8.10;
            case WcpSwerveXFlippedGear::X1_11T: return 7.36;
            case WcpSwerveXFlippedGear::X1_12T: return 6.75;
            case WcpSwerveXFlippedGear::X2_10T: return 6.72;
            case WcpSwerveXFlippedGear::X2_11T: return 6.11;
            case WcpSwerveXFlippedGear::X2_12T: return 5.60;
            case WcpSwerveXFlippedGear::X3_10T: return 5.51;
            case WcpSwerveXFlippedGear::X3_11T: return 5.01;
            case WcpSwerveXFlippedGear::X3_12T: return 4.59;
        }
        return 8.10;
    }
    static double swerve_x_flipped_belt_ratio(WcpSwerveXFlippedBeltGear g) {
        switch (g) {
            case WcpSwerveXFlippedBeltGear::Ratio_7_80: return 7.80;
            case WcpSwerveXFlippedBeltGear::Ratio_6_55: return 6.55;
            case WcpSwerveXFlippedBeltGear::Ratio_5_50: return 5.50;
        }
        return 7.80;
    }
    static double swerve_x2_ratio(WcpSwerveX2Gear g) {
        switch (g) {
            case WcpSwerveX2Gear::X1_10T: return 7.67;
            case WcpSwerveX2Gear::X1_11T: return 6.98;
            case WcpSwerveX2Gear::X1_12T: return 6.39;
            case WcpSwerveX2Gear::X2_10T: return 6.82;
            case WcpSwerveX2Gear::X2_11T: return 6.20;
            case WcpSwerveX2Gear::X2_12T: return 5.68;
            case WcpSwerveX2Gear::X3_10T: return 6.48;
            case WcpSwerveX2Gear::X3_11T: return 5.89;
            case WcpSwerveX2Gear::X3_12T: return 5.40;
            case WcpSwerveX2Gear::X4_10T: return 5.67;
            case WcpSwerveX2Gear::X4_11T: return 5.15;
            case WcpSwerveX2Gear::X4_12T: return 4.73;
        }
        return 7.67;
    }
    static double swerve_x2s_ratio(WcpSwerveX2sGear g) {
        switch (g) {
            case WcpSwerveX2sGear::X1_15T: return 6.00;
            case WcpSwerveX2sGear::X1_16T: return 5.63;
            case WcpSwerveX2sGear::X1_17T: return 5.29;
            case WcpSwerveX2sGear::X2_17T: return 4.94;
            case WcpSwerveX2sGear::X2_18T: return 4.67;
            case WcpSwerveX2sGear::X2_19T: return 4.42;
            case WcpSwerveX2sGear::X3_19T: return 4.11;
            case WcpSwerveX2sGear::X3_20T: return 3.90;
            case WcpSwerveX2sGear::X3_21T: return 3.71;
        }
        return 6.00;
    }
    static double swerve_xs_ratio(WcpSwerveXsGear g) {
        switch (g) {
            case WcpSwerveXsGear::X1_12T: return 6.00;
            case WcpSwerveXsGear::X1_13T: return 5.54;
            case WcpSwerveXsGear::X1_14T: return 5.14;
            case WcpSwerveXsGear::X2_14T: return 4.71;
            case WcpSwerveXsGear::X2_15T: return 4.40;
            case WcpSwerveXsGear::X2_16T: return 4.13;
        }
        return 6.00;
    }
    static double max_swerve_ratio(RevMaxSwerveGear g) {
        switch (g) {
            case RevMaxSwerveGear::Low: return 5.50;
            case RevMaxSwerveGear::Mid: return 5.08;
            case RevMaxSwerveGear::High: return 4.71;
            case RevMaxSwerveGear::ExtraHigh1: return 4.50;
            case RevMaxSwerveGear::ExtraHigh2: return 4.29;
            case RevMaxSwerveGear::ExtraHigh3: return 4.00;
            case RevMaxSwerveGear::ExtraHigh4: return 3.75;
            case RevMaxSwerveGear::ExtraHigh5: return 3.56;
        }
        return 5.08;
    }
};

} // namespace tempo
