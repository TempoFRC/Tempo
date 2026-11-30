package com.tempo.config;

import com.tempo.internal.DrivePhysics;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Distance;
import java.util.ArrayList;
import java.util.List;
import java.util.Objects;

/**
 * one side of a tank drivetrain. Needs {@link #motor(DCMotor)}, {@link #ratio(double)},
 * {@link #wheelRadius(double)} and {@link #statorCurrentLimit(double)}.
 *
 * <p>FRC R502 caps a robot at 4 propulsion motors, so {@link #motorCount(int)} is 1 or 2 per side;
 * {@link TankConfigs} caps the total at 4.
 *
 * <pre>{@code
 * new TankSideConfigs()
 *     .motor(DCMotor.getKrakenX60Foc(1))
 *     .motorCount(2)
 *     .ratio(8.45)
 *     .wheelRadius(0.0762)
 *     .statorCurrentLimit(60)
 * }</pre>
 */
public final class TankSideConfigs {

    private DCMotor baseMotor;
    // the motor through its reduction, made once by the thread that resolves the config: a
    // team's own DCMotor class runs only there
    private volatile DCMotor gearedMotor;
    private int motorCount = 1;
    private double driveRatio = Double.NaN;
    private double wheelRadiusM = Double.NaN;
    private double statorCurrentLimitA = Double.NaN;

    /** a side with nothing set. */
    public TankSideConfigs() {}

    TankSideConfigs copy() {
        TankSideConfigs out = new TankSideConfigs();
        out.baseMotor = baseMotor;
        out.gearedMotor = gearedMotor;
        out.motorCount = motorCount;
        out.driveRatio = driveRatio;
        out.wheelRadiusM = wheelRadiusM;
        out.statorCurrentLimitA = statorCurrentLimitA;
        return out;
    }

    /**
     * the drive motor, one motor before its reduction.
     *
     * @param motor one un-reduced drive motor
     * @return this {@code TankSideConfigs}, for chaining
     */
    public TankSideConfigs motor(DCMotor motor) {
        baseMotor = Objects.requireNonNull(motor, "driveMotor must not be null");
        gearedMotor = null;
        return this;
    }

    /**
     * how many motors drive this side. Default 1.
     *
     * @param count motors on this side; at least 1
     * @return this {@code TankSideConfigs}, for chaining
     */
    public TankSideConfigs motorCount(int count) {
        if (count < 1) {
            throw new IllegalArgumentException("motorCount must be >= 1; got " + count);
        }
        motorCount = count;
        return this;
    }

    /**
     * the drive gear ratio.
     *
     * @param ratio motor rotations per wheel rotation; finite and positive
     * @return this {@code TankSideConfigs}, for chaining
     */
    public TankSideConfigs ratio(double ratio) {
        if (!Double.isFinite(ratio) || ratio <= 0) {
            throw new IllegalArgumentException(
                "[Tempo] driveRatio must be finite and positive; got " + ratio);
        }
        driveRatio = ratio;
        gearedMotor = null;
        return this;
    }

    /**
     * the wheel radius.
     *
     * @param meters wheel radius, in meters; finite and positive
     * @return this {@code TankSideConfigs}, for chaining
     */
    public TankSideConfigs wheelRadius(double meters) {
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
     * @return this {@code TankSideConfigs}, for chaining
     */
    public TankSideConfigs wheelRadius(Distance radius) {
        return wheelRadius(Objects.requireNonNull(radius, "wheelRadius").in(Units.Meters));
    }

    /**
     * the stator current limit of each motor.
     *
     * @param amps stator current limit, in amps; finite and positive
     * @return this {@code TankSideConfigs}, for chaining
     */
    public TankSideConfigs statorCurrentLimit(double amps) {
        if (!Double.isFinite(amps) || amps <= 0) {
            throw new IllegalArgumentException(
                "driveCurrentLimitA must be finite and positive; got " + amps);
        }
        statorCurrentLimitA = amps;
        return this;
    }

    /**
     * the stator current limit of each motor.
     *
     * @param limit stator current limit; finite and positive
     * @return this {@code TankSideConfigs}, for chaining
     */
    public TankSideConfigs statorCurrentLimit(Current limit) {
        return statorCurrentLimit(
            Objects.requireNonNull(limit, "statorCurrentLimit").in(Units.Amps));
    }

    /** refuses a side missing a setting that has no default. */
    void requireComplete() {
        requireComplete("this side");
    }

    /**
     * refuses a side missing a setting that has no default.
     *
     * @param side how the refusal names this side
     */
    void requireComplete(String side) {
        List<String> missing = new ArrayList<>();
        if (baseMotor == null) missing.add("motor");
        if (Double.isNaN(driveRatio)) missing.add("ratio");
        if (Double.isNaN(wheelRadiusM)) missing.add("wheelRadius");
        if (Double.isNaN(statorCurrentLimitA)) missing.add("statorCurrentLimit");
        if (!missing.isEmpty()) {
            throw new IllegalStateException("TankSideConfigs needs motor, ratio, wheelRadius and"
                + " statorCurrentLimit; " + side + " is missing " + String.join(", ", missing));
        }
    }

    /**
     * one drive motor with the gear reduction applied.
     *
     * @return the geared drive motor model
     * @throws IllegalStateException if a required setting is unset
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
     * how many drive motors are on this side.
     *
     * @return the motor count
     */
    public int motorCount() { return motorCount; }

    /**
     * the wheel radius.
     *
     * @return the wheel radius, in meters, or NaN where unset
     */
    public double wheelRadiusM() { return wheelRadiusM; }

    /**
     * the stator current limit of each motor.
     *
     * @return the current limit, in amps, or NaN where unset
     */
    public double driveCurrentLimitA() { return statorCurrentLimitA; }

    /**
     * Wheel-side tractive force this side puts down at the current limit, in Newtons:
     * {@code motorCount * torque(min(currentLimit, stallCurrent)) / wheelRadius}.
     *
     * @return the tractive force, in newtons
     */
    public double tractiveForceN() {
        return DrivePhysics.wheelTorqueNm(driveMotor(), statorCurrentLimitA, motorCount)
            / wheelRadiusM;
    }
}
