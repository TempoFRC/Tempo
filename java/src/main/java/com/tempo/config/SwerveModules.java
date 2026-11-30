package com.tempo.config;

import static edu.wpi.first.units.Units.Amps;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.units.measure.Current;

/**
 * Prebuilt {@link ModuleConfigs} factories for common FRC swerve modules.
 *
 * <p>Each factory accepts one un-reduced drive motor, a stator current limit, and optionally a
 * supply current limit as its fourth argument, which means the same as
 * {@link ModuleConfigs#supplyCurrentLimit(double)}. Plain numbers are amps.
 * Wheel radius and gear ratio are the vendor's published values, to the two decimals
 * the vendor prints. The default grip is the {@link WheelTread} value for the wheel
 * the vendor lists first for that module; a module with no named tread defaults to
 * a COF of 1.0, which is an assumption. {@link ModuleConfigs#tread(WheelTread)} and
 * {@link ModuleConfigs#cof(double)} state the installed tread or a custom grip.
 *
 * <p>Example:
 * <pre>{@code
 * ModuleConfigs module = SwerveModules.SDS.MK4i(
 *     SwerveModules.SdsMk4iGear.L2,
 *     DCMotor.getKrakenX60Foc(1),
 *     60);
 * }</pre>
 *
 * <p>Each call returns a new module to adjust. The estimated speed follows the wheel radius,
 * ratio and motor until {@link ModuleConfigs#topSpeed(double)} states a measured one. Unlisted
 * hardware starts from {@code new ModuleConfigs()}.
 *
 * <p>Derived constraints require these values to match the robot's hardware revision.
 */
public final class SwerveModules {

    private SwerveModules() {}

    private static ModuleConfigs module(
            double wheelRadiusM,
            double wheelCof,
            double driveRatio,
            DCMotor driveMotor,
            double currentLimitA) {
        return ModuleConfigs.preset(wheelRadiusM, wheelCof, driveRatio, driveMotor, currentLimitA);
    }

    /**
     * Drive gear ratios for the SDS MK4 swerve module.
     */
    public enum SdsMk4Gear {
        /** 8.14:1. */
        L1(8.14),
        /** 6.75:1. */
        L2(6.75),
        /** 6.12:1. */
        L3(6.12),
        /** 5.14:1. */
        L4(5.14);

        private final double driveRatio;

        SdsMk4Gear(double driveRatio) { this.driveRatio = driveRatio; }

        /**
         * returns the drive gear reduction (motor-to-wheel ratio).
         *
         * @return motor rotations per wheel rotation
         */
        public double driveRatio() { return driveRatio; }
    }

    /**
     * Drive gear ratios for the SDS MK4i swerve module.
     *
     * <p>The plus ratios are the L ratios with the 16T Drive Pinion Adapter Kit fitted in
     * place of the 14T pinion.
     */
    public enum SdsMk4iGear {
        /** 8.14:1. */
        L1(8.14),
        /** 6.75:1. */
        L2(6.75),
        /** 6.12:1. */
        L3(6.12),
        /** 7.13:1, with the 16T drive pinion adapter kit. */
        L1_PLUS(7.13),
        /** 5.90:1, with the 16T drive pinion adapter kit. */
        L2_PLUS(5.90),
        /** 5.36:1, with the 16T drive pinion adapter kit. */
        L3_PLUS(5.36);

        private final double driveRatio;

        SdsMk4iGear(double driveRatio) { this.driveRatio = driveRatio; }

        /**
         * returns the drive gear reduction (motor-to-wheel ratio).
         *
         * @return motor rotations per wheel rotation
         */
        public double driveRatio() { return driveRatio; }
    }

    /**
     * Drive gear ratios for the SDS MK4n swerve module.
     */
    public enum SdsMk4nGear {
        /** 7.13:1. */
        L1_PLUS(7.13),
        /** 5.90:1. */
        L2_PLUS(5.90),
        /** 5.36:1. */
        L3_PLUS(5.36);

        private final double driveRatio;

        SdsMk4nGear(double driveRatio) { this.driveRatio = driveRatio; }

        /**
         * returns the drive gear reduction (motor-to-wheel ratio).
         *
         * @return motor rotations per wheel rotation
         */
        public double driveRatio() { return driveRatio; }
    }

    /**
     * Drive gear ratios for the SDS MK4c swerve module.
     */
    public enum SdsMk4cGear {
        /** 7.13:1. */
        L1_PLUS(7.13),
        /** 5.90:1. */
        L2_PLUS(5.90),
        /** 5.36:1. */
        L3_PLUS(5.36);

        private final double driveRatio;

        SdsMk4cGear(double driveRatio) { this.driveRatio = driveRatio; }

        /**
         * returns the drive gear reduction (motor-to-wheel ratio).
         *
         * @return motor rotations per wheel rotation
         */
        public double driveRatio() { return driveRatio; }
    }

    /**
     * Drive gear ratios for SDS MK5-family swerve modules.
     */
    public enum SdsMk5Gear {
        /** 7.03:1, 12T pinion. */
        R1(7.03),
        /** 6.03:1, 14T pinion. */
        R2(6.03),
        /** 5.27:1, 16T pinion. */
        R3(5.27);

        private final double driveRatio;

        SdsMk5Gear(double driveRatio) { this.driveRatio = driveRatio; }

        /**
         * returns the drive gear reduction (motor-to-wheel ratio).
         *
         * @return motor rotations per wheel rotation
         */
        public double driveRatio() { return driveRatio; }
    }

    /**
     * Drive gear ratios for the Thrifty Swerve module.
     *
     * <p>Each is named by its motor pinion and second-stage gear: {@link #T12_18} is the
     * 12T pinion with the 18T gear.
     */
    public enum ThriftySwerveGear {
        /** 6.75:1. */
        T12_18(6.75),
        /** 6.23:1. */
        T13_18(6.23),
        /** 5.79:1. */
        T14_18(5.79),
        /** 6.00:1. */
        T12_16(6.00),
        /** 5.54:1. */
        T13_16(5.54),
        /** 5.14:1. */
        T14_16(5.14);

        private final double driveRatio;

        ThriftySwerveGear(double driveRatio) { this.driveRatio = driveRatio; }

        /**
         * returns the drive gear reduction (motor-to-wheel ratio).
         *
         * @return motor rotations per wheel rotation
         */
        public double driveRatio() { return driveRatio; }
    }

    /**
     * Drive gear ratios for the WCP Swerve X module.
     */
    public enum WcpSwerveXGear {
        /** 7.85:1. */
        X1_10T(7.85),
        /** 7.13:1. */
        X1_11T(7.13),
        /** 6.54:1. */
        X1_12T(6.54),
        /** 6.56:1. */
        X2_10T(6.56),
        /** 5.96:1. */
        X2_11T(5.96),
        /** 5.46:1. */
        X2_12T(5.46),
        /** 5.14:1. */
        X3_12T(5.14),
        /** 4.75:1. */
        X3_13T(4.75),
        /** 4.41:1. */
        X3_14T(4.41);

        private final double driveRatio;

        WcpSwerveXGear(double driveRatio) { this.driveRatio = driveRatio; }

        /**
         * returns the drive gear reduction (motor-to-wheel ratio).
         *
         * @return motor rotations per wheel rotation
         */
        public double driveRatio() { return driveRatio; }
    }

    /**
     * Drive gear ratios for the WCP Swerve X module in its flipped, gear-driven configuration.
     */
    public enum WcpSwerveXFlippedGear {
        /** 8.10:1. */
        X1_10T(8.10),
        /** 7.36:1. */
        X1_11T(7.36),
        /** 6.75:1. */
        X1_12T(6.75),
        /** 6.72:1. */
        X2_10T(6.72),
        /** 6.11:1. */
        X2_11T(6.11),
        /** 5.60:1. */
        X2_12T(5.60),
        /** 5.51:1. */
        X3_10T(5.51),
        /** 5.01:1. */
        X3_11T(5.01),
        /** 4.59:1. */
        X3_12T(4.59);

        private final double driveRatio;

        WcpSwerveXFlippedGear(double driveRatio) { this.driveRatio = driveRatio; }

        /**
         * returns the drive gear reduction (motor-to-wheel ratio).
         *
         * @return motor rotations per wheel rotation
         */
        public double driveRatio() { return driveRatio; }
    }

    /**
     * Drive gear ratios for the WCP Swerve X module in its flipped, belt-driven configuration.
     *
     * <p>WCP names these belt kits by their ratio.
     */
    public enum WcpSwerveXFlippedBeltGear {
        /** 7.80:1. */
        RATIO_7_80(7.80),
        /** 6.55:1. */
        RATIO_6_55(6.55),
        /** 5.50:1. */
        RATIO_5_50(5.50);

        private final double driveRatio;

        WcpSwerveXFlippedBeltGear(double driveRatio) { this.driveRatio = driveRatio; }

        /**
         * returns the drive gear reduction (motor-to-wheel ratio).
         *
         * @return motor rotations per wheel rotation
         */
        public double driveRatio() { return driveRatio; }
    }

    /**
     * Drive gear ratios for the WCP Swerve X2 module.
     */
    public enum WcpSwerveX2Gear {
        /** 7.67:1. */
        X1_10T(7.67),
        /** 6.98:1. */
        X1_11T(6.98),
        /** 6.39:1. */
        X1_12T(6.39),
        /** 6.82:1. */
        X2_10T(6.82),
        /** 6.20:1. */
        X2_11T(6.20),
        /** 5.68:1. */
        X2_12T(5.68),
        /** 6.48:1. */
        X3_10T(6.48),
        /** 5.89:1. */
        X3_11T(5.89),
        /** 5.40:1. */
        X3_12T(5.40),
        /** 5.67:1. */
        X4_10T(5.67),
        /** 5.15:1. */
        X4_11T(5.15),
        /** 4.73:1. */
        X4_12T(4.73);

        private final double driveRatio;

        WcpSwerveX2Gear(double driveRatio) { this.driveRatio = driveRatio; }

        /**
         * returns the drive gear reduction (motor-to-wheel ratio).
         *
         * @return motor rotations per wheel rotation
         */
        public double driveRatio() { return driveRatio; }
    }

    /**
     * Drive gear ratios for the WCP Swerve X2S module.
     */
    public enum WcpSwerveX2sGear {
        /** 6.00:1. */
        X1_15T(6.00),
        /** 5.63:1. */
        X1_16T(5.63),
        /** 5.29:1. */
        X1_17T(5.29),
        /** 4.94:1. */
        X2_17T(4.94),
        /** 4.67:1. */
        X2_18T(4.67),
        /** 4.42:1. */
        X2_19T(4.42),
        /** 4.11:1. */
        X3_19T(4.11),
        /** 3.90:1. */
        X3_20T(3.90),
        /** 3.71:1. */
        X3_21T(3.71);

        private final double driveRatio;

        WcpSwerveX2sGear(double driveRatio) { this.driveRatio = driveRatio; }

        /**
         * returns the drive gear reduction (motor-to-wheel ratio).
         *
         * @return motor rotations per wheel rotation
         */
        public double driveRatio() { return driveRatio; }
    }

    /**
     * Drive gear ratios for the WCP Swerve XS module.
     */
    public enum WcpSwerveXsGear {
        /** 6.00:1. */
        X1_12T(6.00),
        /** 5.54:1. */
        X1_13T(5.54),
        /** 5.14:1. */
        X1_14T(5.14),
        /** 4.71:1. */
        X2_14T(4.71),
        /** 4.40:1. */
        X2_15T(4.40),
        /** 4.13:1. */
        X2_16T(4.13);

        private final double driveRatio;

        WcpSwerveXsGear(double driveRatio) { this.driveRatio = driveRatio; }

        /**
         * returns the drive gear reduction (motor-to-wheel ratio).
         *
         * @return motor rotations per wheel rotation
         */
        public double driveRatio() { return driveRatio; }
    }

    /**
     * Drive gear ratios for the REV MAXSwerve module.
     *
     * <p>The names are REV's, except that REV calls {@link #MID} &quot;Medium&quot;. {@link
     * #LOW}, {@link #MID} and {@link #HIGH} come in the base kit; the extra-high ratios
     * need the Gear Ratio Upgrade Kit. A Kraken X60 or NEO 2.0 fits through the 15T Spline
     * Input Kit, whose 14T pinion gives {@link #HIGH}, {@link #EXTRA_HIGH_1} and {@link
     * #EXTRA_HIGH_2} only.
     */
    public enum RevMaxSwerveGear {
        /** 5.50:1, 12T pinion, 22T spur gear. */
        LOW(5.50),
        /** 5.08:1, 13T pinion, 22T spur gear. */
        MID(5.08),
        /** 4.71:1, 14T pinion, 22T spur gear. */
        HIGH(4.71),
        /** 4.50:1, 14T pinion, 21T spur gear. */
        EXTRA_HIGH_1(4.50),
        /** 4.29:1, 14T pinion, 20T spur gear. */
        EXTRA_HIGH_2(4.29),
        /** 4.00:1, 15T pinion, 20T spur gear. */
        EXTRA_HIGH_3(4.00),
        /** 3.75:1, 16T pinion, 20T spur gear. */
        EXTRA_HIGH_4(3.75),
        /** 3.56:1, 16T pinion, 19T spur gear. */
        EXTRA_HIGH_5(3.56);

        private final double driveRatio;

        RevMaxSwerveGear(double driveRatio) { this.driveRatio = driveRatio; }

        /**
         * returns the drive gear reduction (motor-to-wheel ratio).
         *
         * @return motor rotations per wheel rotation
         */
        public double driveRatio() { return driveRatio; }
    }

    private static final double SDS_FOUR_IN_WHEEL_RADIUS_M = 0.0508;
    private static final double THRIFTY_WHEEL_RADIUS_M = 0.0508;
    private static final double WCP_FOUR_IN_WHEEL_RADIUS_M = 0.0508;
    private static final double WCP_THREE_AND_HALF_IN_WHEEL_RADIUS_M = 0.04445;
    private static final double WCP_THREE_IN_WHEEL_RADIUS_M = 0.0381;
    private static final double MAXSWERVE_WHEEL_RADIUS_M = 0.0381;
    private static final double UNMEASURED_WHEEL_COF = 1.0;

    /** Swerve Drive Specialties. */
    public static final class SDS {
        private SDS() {}

        /**
         * SDS MK4: 4 in wheel. The default grip is the Colson wheel's ({@link
         * WheelTread#COLSON}, 0.899), the wheel option SDS lists first; the billet wheel
         * with neoprene tread grips differently.
         *
         * @param gear the module's drive gearing
         * @param driveMotor one drive motor before reduction, such as
         *     {@code DCMotor.getKrakenX60Foc(1)}
         * @param currentLimit stator current limit per drive motor
         * @return the module config, with its top speed estimated from the motor's free speed
         */
        public static ModuleConfigs MK4(
                SdsMk4Gear gear, DCMotor driveMotor, Current currentLimit) {
            return MK4(gear, driveMotor, currentLimit.in(Amps));
        }

        /**
         * {@link #MK4(SdsMk4Gear, DCMotor, Current)} with the limit in amps.
         *
         * @param gear the drive gear ratio
         * @param driveMotor one un-reduced drive motor
         * @param currentLimitA stator current limit per motor, in amps
         * @return the module
         */
        public static ModuleConfigs MK4(
                SdsMk4Gear gear, DCMotor driveMotor, double currentLimitA) {
            return module(
                SDS_FOUR_IN_WHEEL_RADIUS_M,
                WheelTread.COLSON.cof(),
                gear.driveRatio,
                driveMotor,
                currentLimitA);
        }

        /**
         * {@link #MK4(SdsMk4Gear, DCMotor, Current)} with a supply current limit.
         *
         * @param gear the drive gear ratio
         * @param driveMotor one un-reduced drive motor
         * @param currentLimit stator current limit per motor
         * @param supplyLimit supply current limit per motor
         * @return the module
         */
        public static ModuleConfigs MK4(
                SdsMk4Gear gear, DCMotor driveMotor, Current currentLimit, Current supplyLimit) {
            return MK4(gear, driveMotor, currentLimit).supplyCurrentLimit(supplyLimit);
        }

        /**
         * {@link #MK4(SdsMk4Gear, DCMotor, Current)} with both limits in amps.
         *
         * @param gear the drive gear ratio
         * @param driveMotor one un-reduced drive motor
         * @param currentLimitA stator current limit per motor, in amps
         * @param supplyLimitA supply current limit per motor, in amps
         * @return the module
         */
        public static ModuleConfigs MK4(
                SdsMk4Gear gear, DCMotor driveMotor, double currentLimitA, double supplyLimitA) {
            return MK4(gear, driveMotor, currentLimitA).supplyCurrentLimit(supplyLimitA);
        }

        /**
         * SDS MK4i: 4 in wheel. The default grip is the Colson wheel's ({@link
         * WheelTread#COLSON}, 0.899), the wheel option SDS lists first; the billet wheel
         * with neoprene tread grips differently.
         *
         * @param gear the module's drive gearing
         * @param driveMotor one drive motor before reduction, such as
         *     {@code DCMotor.getKrakenX60Foc(1)}
         * @param currentLimit stator current limit per drive motor
         * @return the module config, with its top speed estimated from the motor's free speed
         */
        public static ModuleConfigs MK4i(
                SdsMk4iGear gear, DCMotor driveMotor, Current currentLimit) {
            return MK4i(gear, driveMotor, currentLimit.in(Amps));
        }

        /**
         * {@link #MK4i(SdsMk4iGear, DCMotor, Current)} with the limit in amps.
         *
         * @param gear the drive gear ratio
         * @param driveMotor one un-reduced drive motor
         * @param currentLimitA stator current limit per motor, in amps
         * @return the module
         */
        public static ModuleConfigs MK4i(
                SdsMk4iGear gear, DCMotor driveMotor, double currentLimitA) {
            return module(
                SDS_FOUR_IN_WHEEL_RADIUS_M,
                WheelTread.COLSON.cof(),
                gear.driveRatio,
                driveMotor,
                currentLimitA);
        }

        /**
         * {@link #MK4i(SdsMk4iGear, DCMotor, Current)} with a supply current limit.
         *
         * @param gear the drive gear ratio
         * @param driveMotor one un-reduced drive motor
         * @param currentLimit stator current limit per motor
         * @param supplyLimit supply current limit per motor
         * @return the module
         */
        public static ModuleConfigs MK4i(
                SdsMk4iGear gear, DCMotor driveMotor, Current currentLimit, Current supplyLimit) {
            return MK4i(gear, driveMotor, currentLimit).supplyCurrentLimit(supplyLimit);
        }

        /**
         * {@link #MK4i(SdsMk4iGear, DCMotor, Current)} with both limits in amps.
         *
         * @param gear the drive gear ratio
         * @param driveMotor one un-reduced drive motor
         * @param currentLimitA stator current limit per motor, in amps
         * @param supplyLimitA supply current limit per motor, in amps
         * @return the module
         */
        public static ModuleConfigs MK4i(
                SdsMk4iGear gear, DCMotor driveMotor, double currentLimitA, double supplyLimitA) {
            return MK4i(gear, driveMotor, currentLimitA).supplyCurrentLimit(supplyLimitA);
        }

        /**
         * SDS MK4c: 4 in wheel. The default grip is the Colson wheel's ({@link
         * WheelTread#COLSON}, 0.899), the wheel option SDS lists first; the billet wheel
         * with neoprene tread grips differently.
         *
         * @param gear the module's drive gearing
         * @param driveMotor one drive motor before reduction, such as
         *     {@code DCMotor.getKrakenX60Foc(1)}
         * @param currentLimit stator current limit per drive motor
         * @return the module config, with its top speed estimated from the motor's free speed
         */
        public static ModuleConfigs MK4c(
                SdsMk4cGear gear, DCMotor driveMotor, Current currentLimit) {
            return MK4c(gear, driveMotor, currentLimit.in(Amps));
        }

        /**
         * {@link #MK4c(SdsMk4cGear, DCMotor, Current)} with the limit in amps.
         *
         * @param gear the drive gear ratio
         * @param driveMotor one un-reduced drive motor
         * @param currentLimitA stator current limit per motor, in amps
         * @return the module
         */
        public static ModuleConfigs MK4c(
                SdsMk4cGear gear, DCMotor driveMotor, double currentLimitA) {
            return module(
                SDS_FOUR_IN_WHEEL_RADIUS_M,
                WheelTread.COLSON.cof(),
                gear.driveRatio,
                driveMotor,
                currentLimitA);
        }

        /**
         * {@link #MK4c(SdsMk4cGear, DCMotor, Current)} with a supply current limit.
         *
         * @param gear the drive gear ratio
         * @param driveMotor one un-reduced drive motor
         * @param currentLimit stator current limit per motor
         * @param supplyLimit supply current limit per motor
         * @return the module
         */
        public static ModuleConfigs MK4c(
                SdsMk4cGear gear, DCMotor driveMotor, Current currentLimit, Current supplyLimit) {
            return MK4c(gear, driveMotor, currentLimit).supplyCurrentLimit(supplyLimit);
        }

        /**
         * {@link #MK4c(SdsMk4cGear, DCMotor, Current)} with both limits in amps.
         *
         * @param gear the drive gear ratio
         * @param driveMotor one un-reduced drive motor
         * @param currentLimitA stator current limit per motor, in amps
         * @param supplyLimitA supply current limit per motor, in amps
         * @return the module
         */
        public static ModuleConfigs MK4c(
                SdsMk4cGear gear, DCMotor driveMotor, double currentLimitA, double supplyLimitA) {
            return MK4c(gear, driveMotor, currentLimitA).supplyCurrentLimit(supplyLimitA);
        }

        /**
         * SDS MK4n: 4 in wheel. The default grip is the Colson wheel's ({@link
         * WheelTread#COLSON}, 0.899), the wheel option SDS lists first; the billet wheel
         * with neoprene tread grips differently.
         *
         * @param gear the module's drive gearing
         * @param driveMotor one drive motor before reduction, such as
         *     {@code DCMotor.getKrakenX60Foc(1)}
         * @param currentLimit stator current limit per drive motor
         * @return the module config, with its top speed estimated from the motor's free speed
         */
        public static ModuleConfigs MK4n(
                SdsMk4nGear gear, DCMotor driveMotor, Current currentLimit) {
            return MK4n(gear, driveMotor, currentLimit.in(Amps));
        }

        /**
         * {@link #MK4n(SdsMk4nGear, DCMotor, Current)} with the limit in amps.
         *
         * @param gear the drive gear ratio
         * @param driveMotor one un-reduced drive motor
         * @param currentLimitA stator current limit per motor, in amps
         * @return the module
         */
        public static ModuleConfigs MK4n(
                SdsMk4nGear gear, DCMotor driveMotor, double currentLimitA) {
            return module(
                SDS_FOUR_IN_WHEEL_RADIUS_M,
                WheelTread.COLSON.cof(),
                gear.driveRatio,
                driveMotor,
                currentLimitA);
        }

        /**
         * {@link #MK4n(SdsMk4nGear, DCMotor, Current)} with a supply current limit.
         *
         * @param gear the drive gear ratio
         * @param driveMotor one un-reduced drive motor
         * @param currentLimit stator current limit per motor
         * @param supplyLimit supply current limit per motor
         * @return the module
         */
        public static ModuleConfigs MK4n(
                SdsMk4nGear gear, DCMotor driveMotor, Current currentLimit, Current supplyLimit) {
            return MK4n(gear, driveMotor, currentLimit).supplyCurrentLimit(supplyLimit);
        }

        /**
         * {@link #MK4n(SdsMk4nGear, DCMotor, Current)} with both limits in amps.
         *
         * @param gear the drive gear ratio
         * @param driveMotor one un-reduced drive motor
         * @param currentLimitA stator current limit per motor, in amps
         * @param supplyLimitA supply current limit per motor, in amps
         * @return the module
         */
        public static ModuleConfigs MK4n(
                SdsMk4nGear gear, DCMotor driveMotor, double currentLimitA, double supplyLimitA) {
            return MK4n(gear, driveMotor, currentLimitA).supplyCurrentLimit(supplyLimitA);
        }

        /**
         * SDS MK5i: 4 in wheel. The default grip is the molded Spike Grip wheel's ({@link
         * WheelTread#SPIKE_GRIP}, 1.6), the wheel option SDS lists first.
         *
         * @param gear the module's drive gearing
         * @param driveMotor one drive motor before reduction, such as
         *     {@code DCMotor.getKrakenX60Foc(1)}
         * @param currentLimit stator current limit per drive motor
         * @return the module config, with its top speed estimated from the motor's free speed
         */
        public static ModuleConfigs MK5i(
                SdsMk5Gear gear, DCMotor driveMotor, Current currentLimit) {
            return MK5i(gear, driveMotor, currentLimit.in(Amps));
        }

        /**
         * {@link #MK5i(SdsMk5Gear, DCMotor, Current)} with the limit in amps.
         *
         * @param gear the drive gear ratio
         * @param driveMotor one un-reduced drive motor
         * @param currentLimitA stator current limit per motor, in amps
         * @return the module
         */
        public static ModuleConfigs MK5i(
                SdsMk5Gear gear, DCMotor driveMotor, double currentLimitA) {
            return module(
                SDS_FOUR_IN_WHEEL_RADIUS_M,
                WheelTread.SPIKE_GRIP.cof(),
                gear.driveRatio,
                driveMotor,
                currentLimitA);
        }

        /**
         * {@link #MK5i(SdsMk5Gear, DCMotor, Current)} with a supply current limit.
         *
         * @param gear the drive gear ratio
         * @param driveMotor one un-reduced drive motor
         * @param currentLimit stator current limit per motor
         * @param supplyLimit supply current limit per motor
         * @return the module
         */
        public static ModuleConfigs MK5i(
                SdsMk5Gear gear, DCMotor driveMotor, Current currentLimit, Current supplyLimit) {
            return MK5i(gear, driveMotor, currentLimit).supplyCurrentLimit(supplyLimit);
        }

        /**
         * {@link #MK5i(SdsMk5Gear, DCMotor, Current)} with both limits in amps.
         *
         * @param gear the drive gear ratio
         * @param driveMotor one un-reduced drive motor
         * @param currentLimitA stator current limit per motor, in amps
         * @param supplyLimitA supply current limit per motor, in amps
         * @return the module
         */
        public static ModuleConfigs MK5i(
                SdsMk5Gear gear, DCMotor driveMotor, double currentLimitA, double supplyLimitA) {
            return MK5i(gear, driveMotor, currentLimitA).supplyCurrentLimit(supplyLimitA);
        }

        /**
         * SDS MK5n: 4 in wheel. The default grip is the molded Spike Grip wheel's ({@link
         * WheelTread#SPIKE_GRIP}, 1.6), the wheel option SDS lists first.
         *
         * @param gear the module's drive gearing
         * @param driveMotor one drive motor before reduction, such as
         *     {@code DCMotor.getKrakenX60Foc(1)}
         * @param currentLimit stator current limit per drive motor
         * @return the module config, with its top speed estimated from the motor's free speed
         */
        public static ModuleConfigs MK5n(
                SdsMk5Gear gear, DCMotor driveMotor, Current currentLimit) {
            return MK5n(gear, driveMotor, currentLimit.in(Amps));
        }

        /**
         * {@link #MK5n(SdsMk5Gear, DCMotor, Current)} with the limit in amps.
         *
         * @param gear the drive gear ratio
         * @param driveMotor one un-reduced drive motor
         * @param currentLimitA stator current limit per motor, in amps
         * @return the module
         */
        public static ModuleConfigs MK5n(
                SdsMk5Gear gear, DCMotor driveMotor, double currentLimitA) {
            return module(
                SDS_FOUR_IN_WHEEL_RADIUS_M,
                WheelTread.SPIKE_GRIP.cof(),
                gear.driveRatio,
                driveMotor,
                currentLimitA);
        }

        /**
         * {@link #MK5n(SdsMk5Gear, DCMotor, Current)} with a supply current limit.
         *
         * @param gear the drive gear ratio
         * @param driveMotor one un-reduced drive motor
         * @param currentLimit stator current limit per motor
         * @param supplyLimit supply current limit per motor
         * @return the module
         */
        public static ModuleConfigs MK5n(
                SdsMk5Gear gear, DCMotor driveMotor, Current currentLimit, Current supplyLimit) {
            return MK5n(gear, driveMotor, currentLimit).supplyCurrentLimit(supplyLimit);
        }

        /**
         * {@link #MK5n(SdsMk5Gear, DCMotor, Current)} with both limits in amps.
         *
         * @param gear the drive gear ratio
         * @param driveMotor one un-reduced drive motor
         * @param currentLimitA stator current limit per motor, in amps
         * @param supplyLimitA supply current limit per motor, in amps
         * @return the module
         */
        public static ModuleConfigs MK5n(
                SdsMk5Gear gear, DCMotor driveMotor, double currentLimitA, double supplyLimitA) {
            return MK5n(gear, driveMotor, currentLimitA).supplyCurrentLimit(supplyLimitA);
        }
    }

    /** WestCoast Products. */
    public static final class WCP {
        private WCP() {}

        /**
         * WCP Swerve X: 4 in wheel. The default COF of 1.0 is an assumption with no
         * measurement behind it; state the installed tread or COF.
         *
         * @param gear the module's drive gearing
         * @param driveMotor one drive motor before reduction, such as
         *     {@code DCMotor.getKrakenX60Foc(1)}
         * @param currentLimit stator current limit per drive motor
         * @return the module config, with its top speed estimated from the motor's free speed
         */
        public static ModuleConfigs SwerveX(
                WcpSwerveXGear gear, DCMotor driveMotor, Current currentLimit) {
            return SwerveX(gear, driveMotor, currentLimit.in(Amps));
        }

        /**
         * {@link #SwerveX(WcpSwerveXGear, DCMotor, Current)} with the limit in amps.
         *
         * @param gear the drive gear ratio
         * @param driveMotor one un-reduced drive motor
         * @param currentLimitA stator current limit per motor, in amps
         * @return the module
         */
        public static ModuleConfigs SwerveX(
                WcpSwerveXGear gear, DCMotor driveMotor, double currentLimitA) {
            return module(
                WCP_FOUR_IN_WHEEL_RADIUS_M,
                UNMEASURED_WHEEL_COF,
                gear.driveRatio,
                driveMotor,
                currentLimitA);
        }

        /**
         * {@link #SwerveX(WcpSwerveXGear, DCMotor, Current)} with a supply current limit.
         *
         * @param gear the drive gear ratio
         * @param driveMotor one un-reduced drive motor
         * @param currentLimit stator current limit per motor
         * @param supplyLimit supply current limit per motor
         * @return the module
         */
        public static ModuleConfigs SwerveX(
                WcpSwerveXGear gear, DCMotor driveMotor, Current currentLimit, Current supplyLimit) {
            return SwerveX(gear, driveMotor, currentLimit).supplyCurrentLimit(supplyLimit);
        }

        /**
         * {@link #SwerveX(WcpSwerveXGear, DCMotor, Current)} with both limits in amps.
         *
         * @param gear the drive gear ratio
         * @param driveMotor one un-reduced drive motor
         * @param currentLimitA stator current limit per motor, in amps
         * @param supplyLimitA supply current limit per motor, in amps
         * @return the module
         */
        public static ModuleConfigs SwerveX(
                WcpSwerveXGear gear, DCMotor driveMotor, double currentLimitA, double supplyLimitA) {
            return SwerveX(gear, driveMotor, currentLimitA).supplyCurrentLimit(supplyLimitA);
        }

        /**
         * WCP Swerve X, flipped with gears below: 4 in wheel. The default COF of 1.0 is an
         * assumption with no measurement behind it; state the installed tread or COF.
         *
         * @param gear the module's drive gearing
         * @param driveMotor one drive motor before reduction, such as
         *     {@code DCMotor.getKrakenX60Foc(1)}
         * @param currentLimit stator current limit per drive motor
         * @return the module config, with its top speed estimated from the motor's free speed
         */
        public static ModuleConfigs SwerveXFlipped(
                WcpSwerveXFlippedGear gear, DCMotor driveMotor, Current currentLimit) {
            return SwerveXFlipped(gear, driveMotor, currentLimit.in(Amps));
        }

        /**
         * {@link #SwerveXFlipped(WcpSwerveXFlippedGear, DCMotor, Current)} with the limit in amps.
         *
         * @param gear the drive gear ratio
         * @param driveMotor one un-reduced drive motor
         * @param currentLimitA stator current limit per motor, in amps
         * @return the module
         */
        public static ModuleConfigs SwerveXFlipped(
                WcpSwerveXFlippedGear gear, DCMotor driveMotor, double currentLimitA) {
            return module(
                WCP_FOUR_IN_WHEEL_RADIUS_M,
                UNMEASURED_WHEEL_COF,
                gear.driveRatio,
                driveMotor,
                currentLimitA);
        }

        /**
         * {@link #SwerveXFlipped(WcpSwerveXFlippedGear, DCMotor, Current)} with a supply current limit.
         *
         * @param gear the drive gear ratio
         * @param driveMotor one un-reduced drive motor
         * @param currentLimit stator current limit per motor
         * @param supplyLimit supply current limit per motor
         * @return the module
         */
        public static ModuleConfigs SwerveXFlipped(
                WcpSwerveXFlippedGear gear, DCMotor driveMotor, Current currentLimit, Current supplyLimit) {
            return SwerveXFlipped(gear, driveMotor, currentLimit).supplyCurrentLimit(supplyLimit);
        }

        /**
         * {@link #SwerveXFlipped(WcpSwerveXFlippedGear, DCMotor, Current)} with both limits in amps.
         *
         * @param gear the drive gear ratio
         * @param driveMotor one un-reduced drive motor
         * @param currentLimitA stator current limit per motor, in amps
         * @param supplyLimitA supply current limit per motor, in amps
         * @return the module
         */
        public static ModuleConfigs SwerveXFlipped(
                WcpSwerveXFlippedGear gear, DCMotor driveMotor, double currentLimitA, double supplyLimitA) {
            return SwerveXFlipped(gear, driveMotor, currentLimitA).supplyCurrentLimit(supplyLimitA);
        }

        /**
         * WCP Swerve X, flipped with belts: 4 in wheel. The default COF of 1.0 is an
         * assumption with no measurement behind it; state the installed tread or COF.
         *
         * @param gear the module's drive gearing
         * @param driveMotor one drive motor before reduction, such as
         *     {@code DCMotor.getKrakenX60Foc(1)}
         * @param currentLimit stator current limit per drive motor
         * @return the module config, with its top speed estimated from the motor's free speed
         */
        public static ModuleConfigs SwerveXFlippedBelt(
                WcpSwerveXFlippedBeltGear gear, DCMotor driveMotor, Current currentLimit) {
            return SwerveXFlippedBelt(gear, driveMotor, currentLimit.in(Amps));
        }

        /**
         * {@link #SwerveXFlippedBelt(WcpSwerveXFlippedBeltGear, DCMotor, Current)} with the limit in amps.
         *
         * @param gear the drive gear ratio
         * @param driveMotor one un-reduced drive motor
         * @param currentLimitA stator current limit per motor, in amps
         * @return the module
         */
        public static ModuleConfigs SwerveXFlippedBelt(
                WcpSwerveXFlippedBeltGear gear, DCMotor driveMotor, double currentLimitA) {
            return module(
                WCP_FOUR_IN_WHEEL_RADIUS_M,
                UNMEASURED_WHEEL_COF,
                gear.driveRatio,
                driveMotor,
                currentLimitA);
        }

        /**
         * {@link #SwerveXFlippedBelt(WcpSwerveXFlippedBeltGear, DCMotor, Current)} with a supply current limit.
         *
         * @param gear the drive gear ratio
         * @param driveMotor one un-reduced drive motor
         * @param currentLimit stator current limit per motor
         * @param supplyLimit supply current limit per motor
         * @return the module
         */
        public static ModuleConfigs SwerveXFlippedBelt(
                WcpSwerveXFlippedBeltGear gear, DCMotor driveMotor, Current currentLimit, Current supplyLimit) {
            return SwerveXFlippedBelt(gear, driveMotor, currentLimit).supplyCurrentLimit(supplyLimit);
        }

        /**
         * {@link #SwerveXFlippedBelt(WcpSwerveXFlippedBeltGear, DCMotor, Current)} with both limits in amps.
         *
         * @param gear the drive gear ratio
         * @param driveMotor one un-reduced drive motor
         * @param currentLimitA stator current limit per motor, in amps
         * @param supplyLimitA supply current limit per motor, in amps
         * @return the module
         */
        public static ModuleConfigs SwerveXFlippedBelt(
                WcpSwerveXFlippedBeltGear gear, DCMotor driveMotor, double currentLimitA, double supplyLimitA) {
            return SwerveXFlippedBelt(gear, driveMotor, currentLimitA).supplyCurrentLimit(supplyLimitA);
        }

        /**
         * WCP Swerve X2: 4 in wheel. The default COF of 1.0 is an assumption with no
         * measurement behind it; state the installed tread or COF.
         *
         * @param gear the module's drive gearing
         * @param driveMotor one drive motor before reduction, such as
         *     {@code DCMotor.getKrakenX60Foc(1)}
         * @param currentLimit stator current limit per drive motor
         * @return the module config, with its top speed estimated from the motor's free speed
         */
        public static ModuleConfigs SwerveX2(
                WcpSwerveX2Gear gear, DCMotor driveMotor, Current currentLimit) {
            return SwerveX2(gear, driveMotor, currentLimit.in(Amps));
        }

        /**
         * {@link #SwerveX2(WcpSwerveX2Gear, DCMotor, Current)} with the limit in amps.
         *
         * @param gear the drive gear ratio
         * @param driveMotor one un-reduced drive motor
         * @param currentLimitA stator current limit per motor, in amps
         * @return the module
         */
        public static ModuleConfigs SwerveX2(
                WcpSwerveX2Gear gear, DCMotor driveMotor, double currentLimitA) {
            return module(
                WCP_FOUR_IN_WHEEL_RADIUS_M,
                UNMEASURED_WHEEL_COF,
                gear.driveRatio,
                driveMotor,
                currentLimitA);
        }

        /**
         * {@link #SwerveX2(WcpSwerveX2Gear, DCMotor, Current)} with a supply current limit.
         *
         * @param gear the drive gear ratio
         * @param driveMotor one un-reduced drive motor
         * @param currentLimit stator current limit per motor
         * @param supplyLimit supply current limit per motor
         * @return the module
         */
        public static ModuleConfigs SwerveX2(
                WcpSwerveX2Gear gear, DCMotor driveMotor, Current currentLimit, Current supplyLimit) {
            return SwerveX2(gear, driveMotor, currentLimit).supplyCurrentLimit(supplyLimit);
        }

        /**
         * {@link #SwerveX2(WcpSwerveX2Gear, DCMotor, Current)} with both limits in amps.
         *
         * @param gear the drive gear ratio
         * @param driveMotor one un-reduced drive motor
         * @param currentLimitA stator current limit per motor, in amps
         * @param supplyLimitA supply current limit per motor, in amps
         * @return the module
         */
        public static ModuleConfigs SwerveX2(
                WcpSwerveX2Gear gear, DCMotor driveMotor, double currentLimitA, double supplyLimitA) {
            return SwerveX2(gear, driveMotor, currentLimitA).supplyCurrentLimit(supplyLimitA);
        }

        /**
         * WCP Swerve X2S: 3.5 in wheel. The default COF of 1.0 is an assumption with no
         * measurement behind it; state the installed tread or COF.
         *
         * @param gear the module's drive gearing
         * @param driveMotor one drive motor before reduction, such as
         *     {@code DCMotor.getKrakenX60Foc(1)}
         * @param currentLimit stator current limit per drive motor
         * @return the module config, with its top speed estimated from the motor's free speed
         */
        public static ModuleConfigs SwerveX2s(
                WcpSwerveX2sGear gear, DCMotor driveMotor, Current currentLimit) {
            return SwerveX2s(gear, driveMotor, currentLimit.in(Amps));
        }

        /**
         * {@link #SwerveX2s(WcpSwerveX2sGear, DCMotor, Current)} with the limit in amps.
         *
         * @param gear the drive gear ratio
         * @param driveMotor one un-reduced drive motor
         * @param currentLimitA stator current limit per motor, in amps
         * @return the module
         */
        public static ModuleConfigs SwerveX2s(
                WcpSwerveX2sGear gear, DCMotor driveMotor, double currentLimitA) {
            return module(
                WCP_THREE_AND_HALF_IN_WHEEL_RADIUS_M,
                UNMEASURED_WHEEL_COF,
                gear.driveRatio,
                driveMotor,
                currentLimitA);
        }

        /**
         * {@link #SwerveX2s(WcpSwerveX2sGear, DCMotor, Current)} with a supply current limit.
         *
         * @param gear the drive gear ratio
         * @param driveMotor one un-reduced drive motor
         * @param currentLimit stator current limit per motor
         * @param supplyLimit supply current limit per motor
         * @return the module
         */
        public static ModuleConfigs SwerveX2s(
                WcpSwerveX2sGear gear, DCMotor driveMotor, Current currentLimit, Current supplyLimit) {
            return SwerveX2s(gear, driveMotor, currentLimit).supplyCurrentLimit(supplyLimit);
        }

        /**
         * {@link #SwerveX2s(WcpSwerveX2sGear, DCMotor, Current)} with both limits in amps.
         *
         * @param gear the drive gear ratio
         * @param driveMotor one un-reduced drive motor
         * @param currentLimitA stator current limit per motor, in amps
         * @param supplyLimitA supply current limit per motor, in amps
         * @return the module
         */
        public static ModuleConfigs SwerveX2s(
                WcpSwerveX2sGear gear, DCMotor driveMotor, double currentLimitA, double supplyLimitA) {
            return SwerveX2s(gear, driveMotor, currentLimitA).supplyCurrentLimit(supplyLimitA);
        }

        /**
         * WCP Swerve XS: 3 in wheel. The default COF of 1.0 is an assumption with no
         * measurement behind it; state the installed tread or COF.
         *
         * @param gear the module's drive gearing
         * @param driveMotor one drive motor before reduction, such as
         *     {@code DCMotor.getKrakenX60Foc(1)}
         * @param currentLimit stator current limit per drive motor
         * @return the module config, with its top speed estimated from the motor's free speed
         */
        public static ModuleConfigs SwerveXs(
                WcpSwerveXsGear gear, DCMotor driveMotor, Current currentLimit) {
            return SwerveXs(gear, driveMotor, currentLimit.in(Amps));
        }

        /**
         * {@link #SwerveXs(WcpSwerveXsGear, DCMotor, Current)} with the limit in amps.
         *
         * @param gear the drive gear ratio
         * @param driveMotor one un-reduced drive motor
         * @param currentLimitA stator current limit per motor, in amps
         * @return the module
         */
        public static ModuleConfigs SwerveXs(
                WcpSwerveXsGear gear, DCMotor driveMotor, double currentLimitA) {
            return module(
                WCP_THREE_IN_WHEEL_RADIUS_M,
                UNMEASURED_WHEEL_COF,
                gear.driveRatio,
                driveMotor,
                currentLimitA);
        }

        /**
         * {@link #SwerveXs(WcpSwerveXsGear, DCMotor, Current)} with a supply current limit.
         *
         * @param gear the drive gear ratio
         * @param driveMotor one un-reduced drive motor
         * @param currentLimit stator current limit per motor
         * @param supplyLimit supply current limit per motor
         * @return the module
         */
        public static ModuleConfigs SwerveXs(
                WcpSwerveXsGear gear, DCMotor driveMotor, Current currentLimit, Current supplyLimit) {
            return SwerveXs(gear, driveMotor, currentLimit).supplyCurrentLimit(supplyLimit);
        }

        /**
         * {@link #SwerveXs(WcpSwerveXsGear, DCMotor, Current)} with both limits in amps.
         *
         * @param gear the drive gear ratio
         * @param driveMotor one un-reduced drive motor
         * @param currentLimitA stator current limit per motor, in amps
         * @param supplyLimitA supply current limit per motor, in amps
         * @return the module
         */
        public static ModuleConfigs SwerveXs(
                WcpSwerveXsGear gear, DCMotor driveMotor, double currentLimitA, double supplyLimitA) {
            return SwerveXs(gear, driveMotor, currentLimitA).supplyCurrentLimit(supplyLimitA);
        }
    }

    /** REV Robotics. */
    public static final class REV {
        private REV() {}

        /**
         * REV MAXSwerve: 3 in wheel. The default COF of 1.0 is an assumption with no
         * measurement behind it; state the installed tread or COF.
         *
         * @param gear the module's drive gearing
         * @param driveMotor one drive motor before reduction, such as
         *     {@code DCMotor.getKrakenX60Foc(1)}
         * @param currentLimit stator current limit per drive motor
         * @return the module config, with its top speed estimated from the motor's free speed
         */
        public static ModuleConfigs MaxSwerve(
                RevMaxSwerveGear gear, DCMotor driveMotor, Current currentLimit) {
            return MaxSwerve(gear, driveMotor, currentLimit.in(Amps));
        }

        /**
         * {@link #MaxSwerve(RevMaxSwerveGear, DCMotor, Current)} with the limit in amps.
         *
         * @param gear the drive gear ratio
         * @param driveMotor one un-reduced drive motor
         * @param currentLimitA stator current limit per motor, in amps
         * @return the module
         */
        public static ModuleConfigs MaxSwerve(
                RevMaxSwerveGear gear, DCMotor driveMotor, double currentLimitA) {
            return module(
                MAXSWERVE_WHEEL_RADIUS_M,
                UNMEASURED_WHEEL_COF,
                gear.driveRatio,
                driveMotor,
                currentLimitA);
        }

        /**
         * {@link #MaxSwerve(RevMaxSwerveGear, DCMotor, Current)} with a supply current limit.
         *
         * @param gear the drive gear ratio
         * @param driveMotor one un-reduced drive motor
         * @param currentLimit stator current limit per motor
         * @param supplyLimit supply current limit per motor
         * @return the module
         */
        public static ModuleConfigs MaxSwerve(
                RevMaxSwerveGear gear, DCMotor driveMotor, Current currentLimit, Current supplyLimit) {
            return MaxSwerve(gear, driveMotor, currentLimit).supplyCurrentLimit(supplyLimit);
        }

        /**
         * {@link #MaxSwerve(RevMaxSwerveGear, DCMotor, Current)} with both limits in amps.
         *
         * @param gear the drive gear ratio
         * @param driveMotor one un-reduced drive motor
         * @param currentLimitA stator current limit per motor, in amps
         * @param supplyLimitA supply current limit per motor, in amps
         * @return the module
         */
        public static ModuleConfigs MaxSwerve(
                RevMaxSwerveGear gear, DCMotor driveMotor, double currentLimitA, double supplyLimitA) {
            return MaxSwerve(gear, driveMotor, currentLimitA).supplyCurrentLimit(supplyLimitA);
        }
    }

    /** The Thrifty Bot. */
    public static final class TTB {
        private TTB() {}

        /**
         * Thrifty Swerve: 4 in wheel. The default COF of 1.0 is an assumption with no
         * measurement behind it; state the installed tread or COF.
         *
         * @param gear the module's drive gearing
         * @param driveMotor one drive motor before reduction, such as
         *     {@code DCMotor.getKrakenX60Foc(1)}
         * @param currentLimit stator current limit per drive motor
         * @return the module config, with its top speed estimated from the motor's free speed
         */
        public static ModuleConfigs ThriftySwerve(
                ThriftySwerveGear gear, DCMotor driveMotor, Current currentLimit) {
            return ThriftySwerve(gear, driveMotor, currentLimit.in(Amps));
        }

        /**
         * {@link #ThriftySwerve(ThriftySwerveGear, DCMotor, Current)} with the limit in amps.
         *
         * @param gear the drive gear ratio
         * @param driveMotor one un-reduced drive motor
         * @param currentLimitA stator current limit per motor, in amps
         * @return the module
         */
        public static ModuleConfigs ThriftySwerve(
                ThriftySwerveGear gear, DCMotor driveMotor, double currentLimitA) {
            return module(
                THRIFTY_WHEEL_RADIUS_M,
                UNMEASURED_WHEEL_COF,
                gear.driveRatio,
                driveMotor,
                currentLimitA);
        }

        /**
         * {@link #ThriftySwerve(ThriftySwerveGear, DCMotor, Current)} with a supply current limit.
         *
         * @param gear the drive gear ratio
         * @param driveMotor one un-reduced drive motor
         * @param currentLimit stator current limit per motor
         * @param supplyLimit supply current limit per motor
         * @return the module
         */
        public static ModuleConfigs ThriftySwerve(
                ThriftySwerveGear gear, DCMotor driveMotor, Current currentLimit, Current supplyLimit) {
            return ThriftySwerve(gear, driveMotor, currentLimit).supplyCurrentLimit(supplyLimit);
        }

        /**
         * {@link #ThriftySwerve(ThriftySwerveGear, DCMotor, Current)} with both limits in amps.
         *
         * @param gear the drive gear ratio
         * @param driveMotor one un-reduced drive motor
         * @param currentLimitA stator current limit per motor, in amps
         * @param supplyLimitA supply current limit per motor, in amps
         * @return the module
         */
        public static ModuleConfigs ThriftySwerve(
                ThriftySwerveGear gear, DCMotor driveMotor, double currentLimitA, double supplyLimitA) {
            return ThriftySwerve(gear, driveMotor, currentLimitA).supplyCurrentLimit(supplyLimitA);
        }
    }
}
