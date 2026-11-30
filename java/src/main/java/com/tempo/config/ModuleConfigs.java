package com.tempo.config;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.MetersPerSecond;

import com.tempo.TrajectoryConstraints;
import com.tempo.internal.DrivePhysics;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.LinearVelocity;
import java.util.ArrayList;
import java.util.List;
import java.util.Objects;
import java.util.OptionalDouble;
import java.util.function.DoubleSupplier;

/**
 * the hardware of one swerve module, shared by all four. Starts from a {@link SwerveModules}
 * preset or from {@code new ModuleConfigs()}, which needs {@link #wheelRadius(double)},
 * {@link #motor(DCMotor)}, {@link #ratio(double)} and {@link #statorCurrentLimit(double)}.
 *
 * <pre>{@code
 * SwerveModules.SDS.MK4i(SdsMk4iGear.L2, DCMotor.getKrakenX60Foc(1), 60)
 *     .wheelRadius(0.0495)
 *     .cof(1.45)
 *     .topSpeed(4.62)
 *
 * new ModuleConfigs()
 *     .wheelRadius(TunerConstants.FrontLeft.WheelRadius)
 *     .motor(DCMotor.getKrakenX60Foc(1))
 *     .ratio(TunerConstants.FrontLeft.DriveMotorGearRatio)
 *     .statorCurrentLimit(TunerConstants.FrontLeft.SlipCurrent)
 *     .topSpeed(TunerConstants.kSpeedAt12Volts)
 * }</pre>
 *
 * <p>{@link #motor(DCMotor)} takes one motor before its reduction and {@link #ratio(double)} the
 * reduction. Without {@link #topSpeed(double)} the speed is the motor's free speed through the
 * reduction at the wheel radius. Without {@link #cof(double)} or {@link #tread(WheelTread)} the
 * wheel grip is an assumed 1.0.
 *
 * <p>{@link #cof(DoubleSupplier)}, {@link #topSpeed(DoubleSupplier)},
 * {@link #statorCurrentLimit(DoubleSupplier)} and {@link #supplyCurrentLimit(DoubleSupplier)} take
 * a plain SI supplier, such as a {@code LoggedTunableNumber}. Tempo samples it at 5 Hz, derives
 * the limits that depend on it as it would from the same number, and the next route it builds
 * uses them.
 */
public final class ModuleConfigs {

    private static final double UNMEASURED_WHEEL_COF = 1.0;

    private double wheelRadiusM = Double.NaN;
    // NaN: estimated from the motor's free speed, the reduction and the wheel radius
    private double topSpeedMps = Double.NaN;
    private double wheelCof = UNMEASURED_WHEEL_COF;
    private DCMotor baseMotor;
    // the motor through its reduction, made once by the thread that resolves the config: a
    // team's own DCMotor class runs only there
    private volatile DCMotor gearedMotor;
    private double driveRatio = Double.NaN;
    private double statorCurrentLimitA = Double.NaN;
    // NaN: no supply current limit
    private double supplyCurrentLimitA = Double.NaN;
    private int motorCount = 1;
    // a tunable setting's supplier, in place of its number; null where it has none
    private DoubleSupplier cofSource;
    private DoubleSupplier topSpeedSource;
    private DoubleSupplier statorSource;
    private DoubleSupplier supplySource;
    final LiveValues live = new LiveValues();

    /** a module with nothing set. */
    public ModuleConfigs() {}

    static ModuleConfigs preset(double wheelRadiusM, double wheelCof, double driveRatio,
            DCMotor motor, double statorCurrentLimitA) {
        return new ModuleConfigs().wheelRadius(wheelRadiusM).cof(wheelCof).ratio(driveRatio)
            .motor(motor).statorCurrentLimit(statorCurrentLimitA);
    }

    ModuleConfigs copy() {
        ModuleConfigs out = new ModuleConfigs();
        out.wheelRadiusM = wheelRadiusM;
        out.topSpeedMps = topSpeedMps;
        out.wheelCof = wheelCof;
        out.baseMotor = baseMotor;
        out.gearedMotor = gearedMotor;
        out.driveRatio = driveRatio;
        out.statorCurrentLimitA = statorCurrentLimitA;
        out.supplyCurrentLimitA = supplyCurrentLimitA;
        out.motorCount = motorCount;
        out.cofSource = cofSource;
        out.topSpeedSource = topSpeedSource;
        out.statorSource = statorSource;
        out.supplySource = supplySource;
        out.live.addAll(live);
        return out;
    }

    /** this module with each live setting given its answer as a plain number. */
    ModuleConfigs answered(LiveValues.Answers answers) {
        if (live.isEmpty()) {
            return this;
        }
        ModuleConfigs out = copy();
        answers.apply("module.cof", out::cof);
        answers.apply("module.topSpeed", out::topSpeed);
        answers.apply("module.statorCurrentLimit", out::statorCurrentLimit);
        answers.apply("module.supplyCurrentLimit", out::supplyCurrentLimit);
        return out;
    }

    /** this module with each supplier read once and checked as its number would be. */
    ModuleConfigs sampled() {
        if (cofSource == null && topSpeedSource == null && statorSource == null
                && supplySource == null) {
            return this;
        }
        ModuleConfigs out = copy();
        if (cofSource != null) out.cof(cofSource.getAsDouble());
        if (topSpeedSource != null) out.topSpeed(topSpeedSource.getAsDouble());
        if (statorSource != null) out.statorCurrentLimit(statorSource.getAsDouble());
        if (supplySource != null) out.supplyCurrentLimit(supplySource.getAsDouble());
        return out;
    }

    /**
     * the wheel radius.
     *
     * @param meters wheel radius, in meters; finite and positive
     * @return this {@code ModuleConfigs}, for chaining
     */
    public ModuleConfigs wheelRadius(double meters) {
        if (!Double.isFinite(meters) || meters <= 0) {
            throw new IllegalArgumentException(
                "wheelRadiusM must be finite and positive; got " + meters);
        }
        wheelRadiusM = meters;
        return this;
    }

    /**
     * the wheel radius.
     *
     * @param radius wheel radius; finite and positive
     * @return this {@code ModuleConfigs}, for chaining
     */
    public ModuleConfigs wheelRadius(Distance radius) {
        return wheelRadius(Objects.requireNonNull(radius, "wheelRadius must not be null").in(Meters));
    }

    /**
     * the wheel grip, the coefficient of friction between wheel and carpet.
     *
     * @param value coefficient of friction; finite and positive
     * @return this {@code ModuleConfigs}, for chaining
     */
    public ModuleConfigs cof(double value) {
        if (!Double.isFinite(value) || value <= 0) {
            throw new IllegalArgumentException("wheelCof must be finite and positive; got " + value);
        }
        wheelCof = value;
        cofSource = null;
        live.clear("module.cof");
        return this;
    }

    /**
     * the wheel grip, read live from {@code value}.
     *
     * @param value supplies the coefficient of friction, sampled at 5 Hz
     * @return this {@code ModuleConfigs}, for chaining
     */
    public ModuleConfigs cof(DoubleSupplier value) {
        cofSource = Objects.requireNonNull(value, "cof");
        live.set("module.cof", value::getAsDouble,
            answer -> new ModuleConfigs().cof(LiveValues.number(answer)));
        return this;
    }

    /**
     * the wheel tread, which sets the grip to that tread's starting value.
     *
     * @param tread the wheel tread
     * @return this {@code ModuleConfigs}, for chaining
     */
    public ModuleConfigs tread(WheelTread tread) {
        return cof(Objects.requireNonNull(tread, "tread must not be null").cof());
    }

    /**
     * the robot's real top speed at 12 V. Without it the speed is estimated from the motor.
     *
     * @param mps measured top speed at 12 V, in meters per second; finite and positive
     * @return this {@code ModuleConfigs}, for chaining
     */
    public ModuleConfigs topSpeed(double mps) {
        if (!Double.isFinite(mps) || mps <= 0) {
            throw new IllegalArgumentException(
                "maxDriveSpeedMps must be finite and positive; got " + mps);
        }
        topSpeedMps = mps;
        topSpeedSource = null;
        live.clear("module.topSpeed");
        return this;
    }

    /**
     * the robot's real top speed at 12 V.
     *
     * @param speed measured top speed at 12 V; finite and positive
     * @return this {@code ModuleConfigs}, for chaining
     */
    public ModuleConfigs topSpeed(LinearVelocity speed) {
        return topSpeed(Objects.requireNonNull(speed, "maxDriveSpeed must not be null").in(MetersPerSecond));
    }

    /**
     * the robot's real top speed at 12 V, read live from {@code mps}.
     *
     * @param mps supplies the top speed at 12 V, in meters per second, sampled at 5 Hz
     * @return this {@code ModuleConfigs}, for chaining
     */
    public ModuleConfigs topSpeed(DoubleSupplier mps) {
        topSpeedSource = Objects.requireNonNull(mps, "topSpeed");
        live.set("module.topSpeed", mps::getAsDouble,
            answer -> new ModuleConfigs().topSpeed(LiveValues.number(answer)));
        return this;
    }

    /**
     * the drive motor, one motor before its reduction.
     *
     * @param motor one un-reduced drive motor
     * @return this {@code ModuleConfigs}, for chaining
     */
    public ModuleConfigs motor(DCMotor motor) {
        baseMotor = Objects.requireNonNull(motor, "baseMotor must not be null");
        gearedMotor = null;
        return this;
    }

    /**
     * how many drive motors each module has. Default 1.
     *
     * @param count drive motors per module; at least 1
     * @return this {@code ModuleConfigs}, for chaining
     */
    public ModuleConfigs motorCount(int count) {
        if (count < 1) {
            throw new IllegalArgumentException("driveMotorCount must be >= 1; got " + count);
        }
        motorCount = count;
        return this;
    }

    /**
     * the drive gear ratio.
     *
     * @param ratio motor rotations per wheel rotation; finite and positive
     * @return this {@code ModuleConfigs}, for chaining
     */
    public ModuleConfigs ratio(double ratio) {
        if (!Double.isFinite(ratio) || ratio <= 0) {
            throw new IllegalArgumentException(
                "[Tempo] driveRatio must be finite and positive; got " + ratio);
        }
        driveRatio = ratio;
        gearedMotor = null;
        return this;
    }

    /**
     * the stator current limit per drive motor.
     *
     * @param amps stator current limit, in amps; finite and positive
     * @return this {@code ModuleConfigs}, for chaining
     */
    public ModuleConfigs statorCurrentLimit(double amps) {
        if (!Double.isFinite(amps) || amps <= 0) {
            throw new IllegalArgumentException(
                "driveCurrentLimitA must be finite and positive; got " + amps);
        }
        statorCurrentLimitA = amps;
        statorSource = null;
        live.clear("module.statorCurrentLimit");
        return this;
    }

    /**
     * the stator current limit per drive motor.
     *
     * @param limit stator current limit; finite and positive
     * @return this {@code ModuleConfigs}, for chaining
     */
    public ModuleConfigs statorCurrentLimit(Current limit) {
        return statorCurrentLimit(
            Objects.requireNonNull(limit, "driveCurrentLimit must not be null").in(Amps));
    }

    /**
     * the stator current limit per drive motor, read live from {@code amps}.
     *
     * @param amps supplies the stator current limit, in amps, sampled at 5 Hz
     * @return this {@code ModuleConfigs}, for chaining
     */
    public ModuleConfigs statorCurrentLimit(DoubleSupplier amps) {
        statorSource = Objects.requireNonNull(amps, "statorCurrentLimit");
        live.set("module.statorCurrentLimit", amps::getAsDouble,
            answer -> new ModuleConfigs().statorCurrentLimit(LiveValues.number(answer)));
        return this;
    }

    /**
     * the supply (battery-side) current limit per drive motor.
     *
     * <p>A motor controller's supply current is about its motor current times the share of the
     * bus voltage it applies, so the supply limit leaves the launch alone and takes more torque
     * the faster the motor turns. Planned acceleration at speed follows it. A drive whose limits
     * change with the robot's mode states the one it runs in autonomous. A curve measured by the
     * calibration routines already includes it.
     *
     * @param amps supply current limit, in amps; finite and positive
     * @return this {@code ModuleConfigs}, for chaining
     * @throws IllegalArgumentException if the limit is not finite and positive
     */
    public ModuleConfigs supplyCurrentLimit(double amps) {
        if (!Double.isFinite(amps) || amps <= 0) {
            throw new IllegalArgumentException(
                "supplyCurrentLimitA must be finite and positive; got " + amps);
        }
        supplyCurrentLimitA = amps;
        supplySource = null;
        live.clear("module.supplyCurrentLimit");
        return this;
    }

    /**
     * the supply (battery-side) current limit per drive motor.
     *
     * @param limit supply current limit; finite and positive
     * @return this {@code ModuleConfigs}, for chaining
     * @throws IllegalArgumentException if the limit is not finite and positive
     * @see #supplyCurrentLimit(double)
     */
    public ModuleConfigs supplyCurrentLimit(Current limit) {
        return supplyCurrentLimit(
            Objects.requireNonNull(limit, "supplyCurrentLimit must not be null").in(Amps));
    }

    /**
     * the supply (battery-side) current limit per drive motor, read live from {@code amps}.
     *
     * @param amps supplies the supply current limit, in amps, sampled at 5 Hz
     * @return this {@code ModuleConfigs}, for chaining
     * @see #supplyCurrentLimit(double)
     */
    public ModuleConfigs supplyCurrentLimit(DoubleSupplier amps) {
        supplySource = Objects.requireNonNull(amps, "supplyCurrentLimit");
        live.set("module.supplyCurrentLimit", amps::getAsDouble,
            answer -> new ModuleConfigs().supplyCurrentLimit(LiveValues.number(answer)));
        return this;
    }

    /** refuses a module missing a setting that has no default. */
    void requireComplete() {
        List<String> missing = new ArrayList<>();
        if (Double.isNaN(wheelRadiusM)) missing.add("wheelRadius");
        if (baseMotor == null) missing.add("motor");
        if (Double.isNaN(driveRatio)) missing.add("ratio");
        if (Double.isNaN(statorCurrentLimitA) && statorSource == null) {
            missing.add("statorCurrentLimit");
        }
        if (!missing.isEmpty()) {
            throw new IllegalStateException("ModuleConfigs needs wheelRadius, motor, ratio and"
                + " statorCurrentLimit; missing " + String.join(", ", missing));
        }
    }

    /**
     * the wheel radius.
     *
     * @return the wheel radius, in meters, or NaN where unset
     */
    public double wheelRadiusM() { return wheelRadiusM; }

    /**
     * the maximum wheel surface speed at 12 V, measured or estimated from the motor's free speed.
     *
     * @return the top speed, in meters per second
     * @throws IllegalStateException if the speed is unset and the module cannot estimate it
     */
    public double maxDriveSpeedMps() {
        ModuleConfigs read = sampled();
        if (read != this) return read.maxDriveSpeedMps();
        if (!Double.isNaN(topSpeedMps)) return topSpeedMps;
        requireComplete();
        return driveMotor().freeSpeedRadPerSec * wheelRadiusM;
    }

    /**
     * the coefficient of friction between wheel and carpet.
     *
     * @return the coefficient of friction
     */
    public double wheelCof() {
        return sampled().wheelCof;
    }

    /**
     * one drive motor with the gear reduction applied.
     *
     * @return the geared drive motor model
     * @throws IllegalStateException if the motor or the ratio is unset
     */
    public DCMotor driveMotor() {
        requireComplete();
        DCMotor geared = gearedMotor;
        if (geared == null) {
            geared = baseMotor.withReduction(driveRatio);
            gearedMotor = geared;
        }
        return geared;
    }

    /** whether the drive motor is a class of the team's own rather than WPILib's. */
    boolean hasTeamMotor() {
        return baseMotor != null && baseMotor.getClass() != DCMotor.class;
    }

    /**
     * the stator current limit per drive motor.
     *
     * @return the current limit, in amps, or NaN where unset
     */
    public double driveCurrentLimitA() {
        return sampled().statorCurrentLimitA;
    }

    /**
     * the supply (battery-side) current limit per drive motor.
     *
     * @return the supply current limit, in amps, or empty for none
     */
    public OptionalDouble supplyCurrentLimitA() {
        ModuleConfigs read = sampled();
        if (read != this) return read.supplyCurrentLimitA();
        return Double.isNaN(supplyCurrentLimitA)
            ? OptionalDouble.empty() : OptionalDouble.of(supplyCurrentLimitA);
    }

    /**
     * the number of drive motors per module.
     *
     * @return the drive motor count
     */
    public int driveMotorCount() { return motorCount; }

    /**
     * Torque delivered to the wheel by all drive motors on this module at the per-motor current
     * limit, capped at nominal-voltage stall current, in Newton-meters.
     *
     * @return the wheel torque, in newton-meters
     */
    public double driveWheelTorqueNm() {
        ModuleConfigs read = sampled();
        if (read != this) return read.driveWheelTorqueNm();
        return DrivePhysics.wheelTorqueNm(driveMotor(), statorCurrentLimitA, motorCount);
    }

    /**
     * derives {@link TrajectoryConstraints} for a robot with this module configuration.
     * Straight-line acceleration is the smaller of net wheel force / mass and
     * {@code wheelCof * 9.81}. Wheel force from rest subtracts the static share of the loss
     * inferred from the measured maximum speed at 12 V; the rest of that loss grows with speed,
     * and the planner lowers acceleration at speed to match. Centripetal acceleration is the
     * grip limit. These separate peaks coincide for a grip-limited drivetrain; trajectory
     * profiling shares longitudinal and lateral demand through an acceleration ellipse.
     *
     * @param robotMassKg total robot mass in kilograms (bumpers included)
     * @param numModules  number of swerve modules (usually 4)
     * @return trajectory constraints derived from hardware physics
     */
    public TrajectoryConstraints deriveConstraints(double robotMassKg, int numModules) {
        ModuleConfigs read = sampled();
        if (read != this) return read.deriveConstraints(robotMassKg, numModules);
        if (!Double.isFinite(robotMassKg) || robotMassKg <= 0) {
            throw new IllegalArgumentException("robotMassKg must be finite and positive; got " + robotMassKg);
        }
        if (numModules < 1) {
            throw new IllegalArgumentException("numModules must be >= 1; got " + numModules);
        }
        DCMotor geared = driveMotor();
        double speedMps = maxDriveSpeedMps();

        // an estimate is the model free speed itself, so only a stated speed carries a claim the
        // motor model can contradict.
        if (!Double.isNaN(topSpeedMps)) {
            DrivePhysics.reportCalibration("drive module", geared, statorCurrentLimitA,
                speedMps, wheelRadiusM);
        }

        double accelFromTorque = DrivePhysics.netWheelTorqueNm(geared, statorCurrentLimitA,
            motorCount, speedMps, wheelRadiusM, 1.0) / wheelRadiusM * numModules / robotMassKg;
        if (accelFromTorque <= 0.0) {
            throw new IllegalArgumentException(
                "Drive current budget cannot overcome calibrated drivetrain losses at 12 V");
        }
        double accelFromFriction = wheelCof * 9.81;
        double maxAccelMps2 = Math.min(accelFromTorque, accelFromFriction);
        double maxCentripetalMps2 = wheelCof * 9.81;
        return new TrajectoryConstraints(speedMps, maxAccelMps2, maxCentripetalMps2, 0.0, 0.0);
    }

    /**
     * derive a feedforward lead (seconds) for the time-controlled followers from the same
     * hardware model the trajectory constraints come from, so the controller that tracks the
     * trajectory is sized to this drivetrain.
     *
     * <p>It estimates the drivetrain's open-loop velocity time constant
     * {@code tau = J * omega_free / T_stall} (which, for a motor driving the reflected chassis
     * inertia, reduces to {@code (mass/numModules) * wheelRadius * maxDriveSpeed /
     * (stallTorque * motorCount)}), then takes a conservative fraction of it, clamped. This is a
     * physics-seeded starting point: validate it against measured tracking;
     * {@link TempoConfig#withLag(double)} overrides it.
     *
     * @param robotMassKg total robot mass (bumpers included)
     * @param numModules  number of drive modules (usually 4)
     * @return a conservative feedforward lead in seconds (0..0.05)
     */
    public double deriveFeedforwardLatency(double robotMassKg, int numModules) {
        ModuleConfigs read = sampled();
        if (read != this) return read.deriveFeedforwardLatency(robotMassKg, numModules);
        return com.tempo.internal.AuthoringQuery.scalar("latency",
            new String[] {"mass", "radius", "speed", "torque"},
            robotMassKg / numModules, wheelRadiusM, maxDriveSpeedMps(),
            driveMotor().stallTorqueNewtonMeters * motorCount);
    }
}
