package com.tempo.config;

import com.tempo.TrajectoryConstraints;
import com.tempo.internal.DrivePhysics;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.LinearVelocity;
import java.util.ArrayList;
import java.util.List;
import java.util.Objects;

/**
 * a tank drivetrain: its two sides, top speed and track width. {@code Control.standard()} reads
 * the track width from here. Needs {@link #left(TankSideConfigs)},
 * {@link #right(TankSideConfigs)}, {@link #topSpeed(double)} and {@link #trackWidth(double)}.
 *
 * <p>FRC R502 caps a robot at 4 propulsion motors, so the two sides' motor counts add up to at
 * most 4.
 *
 * <pre>{@code
 * var side = new TankSideConfigs().motor(DCMotor.getKrakenX60Foc(1)).motorCount(2)
 *     .ratio(8.45).wheelRadius(0.0762).statorCurrentLimit(60);
 * new TempoConfig()
 *     .withTank(new TankConfigs().left(side).right(side).topSpeed(5.5).trackWidth(0.6))
 *     .withMass(54)
 *     .withFootprint(RobotFootprint.square(0.78));
 * }</pre>
 */
public final class TankConfigs {

    private TankSideConfigs left;
    private TankSideConfigs right;
    private double topSpeedMps = Double.NaN;
    private double trackWidthM = Double.NaN;
    private double wheelCof = 1.1;

    /** a tank drivetrain with nothing set and a wheel grip of 1.1 (Colson on carpet). */
    public TankConfigs() {}

    TankConfigs copy() {
        TankConfigs out = new TankConfigs();
        out.left = left == null ? null : left.copy();
        out.right = right == null ? null : right.copy();
        out.topSpeedMps = topSpeedMps;
        out.trackWidthM = trackWidthM;
        out.wheelCof = wheelCof;
        return out;
    }

    /**
     * the left side. Later changes to {@code side} do not reach this config.
     *
     * @param side the left side
     * @return this {@code TankConfigs}, for chaining
     */
    public TankConfigs left(TankSideConfigs side) {
        left = Objects.requireNonNull(side, "left must not be null").copy();
        return this;
    }

    /**
     * the right side. Later changes to {@code side} do not reach this config.
     *
     * @param side the right side
     * @return this {@code TankConfigs}, for chaining
     */
    public TankConfigs right(TankSideConfigs side) {
        right = Objects.requireNonNull(side, "right must not be null").copy();
        return this;
    }

    /**
     * the robot's real top speed at 12 V.
     *
     * @param mps measured top speed at 12 V, in meters per second; finite and positive
     * @return this {@code TankConfigs}, for chaining
     */
    public TankConfigs topSpeed(double mps) {
        if (!Double.isFinite(mps) || mps <= 0) {
            throw new IllegalArgumentException(
                "maxDriveSpeedMps must be finite and positive; got " + mps);
        }
        topSpeedMps = mps;
        return this;
    }

    /**
     * the robot's real top speed at 12 V.
     *
     * @param speed measured top speed at 12 V; finite and positive
     * @return this {@code TankConfigs}, for chaining
     */
    public TankConfigs topSpeed(LinearVelocity speed) {
        return topSpeed(Objects.requireNonNull(speed, "speed").in(Units.MetersPerSecond));
    }

    /**
     * the distance between the left and right wheels.
     *
     * @param meters the track width, in meters; finite and positive
     * @return this {@code TankConfigs}, for chaining
     */
    public TankConfigs trackWidth(double meters) {
        if (!Double.isFinite(meters) || meters <= 0) {
            throw new IllegalArgumentException(
                "trackWidthM must be finite and positive; got " + meters);
        }
        trackWidthM = meters;
        return this;
    }

    /**
     * the distance between the left and right wheels.
     *
     * @param width the track width; finite and positive
     * @return this {@code TankConfigs}, for chaining
     */
    public TankConfigs trackWidth(Distance width) {
        return trackWidth(Objects.requireNonNull(width, "width").in(Units.Meters));
    }

    /**
     * the wheel grip. Default 1.1.
     *
     * @param value coefficient of friction; finite and positive
     * @return this {@code TankConfigs}, for chaining
     */
    public TankConfigs cof(double value) {
        if (!Double.isFinite(value) || value <= 0) {
            throw new IllegalArgumentException("wheelCof must be finite and positive; got " + value);
        }
        wheelCof = value;
        return this;
    }

    /** refuses a drivetrain missing a required setting or over the motor cap. */
    /** whether a side's drive motor is a class of the team's own rather than WPILib's. */
    boolean hasTeamMotor() {
        return left != null && left.hasTeamMotor() || right != null && right.hasTeamMotor();
    }

    /** make each side's geared motor on this thread, which keeps it. */
    void gearMotors() {
        left.driveMotor();
        right.driveMotor();
    }

    void requireComplete() {
        List<String> missing = new ArrayList<>();
        if (left == null) missing.add("left");
        if (right == null) missing.add("right");
        if (Double.isNaN(topSpeedMps)) missing.add("topSpeed");
        if (Double.isNaN(trackWidthM)) missing.add("trackWidth");
        if (!missing.isEmpty()) {
            throw new IllegalStateException("TankConfigs needs left, right, topSpeed and"
                + " trackWidth; missing " + String.join(", ", missing));
        }
        left.requireComplete("the left side");
        right.requireComplete("the right side");
        int total = left.motorCount() + right.motorCount();
        if (total > 4) {
            throw new IllegalArgumentException(
                "differential drive has " + total + " propulsion motors; FRC R502 allows at most 4");
        }
    }

    /**
     * the left side.
     *
     * @return a copy of the left side, or null where unset
     */
    public TankSideConfigs left() { return left == null ? null : left.copy(); }

    /**
     * the right side.
     *
     * @return a copy of the right side, or null where unset
     */
    public TankSideConfigs right() { return right == null ? null : right.copy(); }

    /**
     * the measured top speed at 12 V.
     *
     * @return the top speed, in meters per second, or NaN where unset
     */
    public double maxDriveSpeedMps() { return topSpeedMps; }

    /**
     * the distance between the left and right wheels.
     *
     * @return the track width, in meters, or NaN where unset
     */
    public double trackWidthM() { return trackWidthM; }

    /**
     * the wheel coefficient of friction.
     *
     * @return the coefficient of friction
     */
    public double wheelCof() { return wheelCof; }

    /**
     * derives {@link TrajectoryConstraints} from tank physics: top speed = the rated drive speed;
     * acceleration = the tighter of the summed two-side net wheel force and the traction limit.
     * Each gearbox's losses are calibrated at the shared measured maximum drive speed at 12 V,
     * and a launch from rest pays their static share.
     *
     * @param robotMassKg total robot mass in kilograms (bumpers included)
     * @return the derived constraints
     * @throws IllegalArgumentException if the mass is not finite and positive, or the current
     *     budget cannot overcome the drivetrain's losses
     */
    public TrajectoryConstraints deriveConstraints(double robotMassKg) {
        requireComplete();
        if (!Double.isFinite(robotMassKg) || robotMassKg <= 0) {
            throw new IllegalArgumentException(
                    "robotMassKg must be finite and positive; got " + robotMassKg);
        }
        // one shared speed calibrates both gearboxes, so each is checked against its own
        // motor model and current limit.
        DrivePhysics.reportCalibration("left gearbox", left.driveMotor(), left.driveCurrentLimitA(),
                topSpeedMps, left.wheelRadiusM());
        DrivePhysics.reportCalibration("right gearbox", right.driveMotor(), right.driveCurrentLimitA(),
                topSpeedMps, right.wheelRadiusM());
        double force = DrivePhysics.netWheelTorqueNm(left.driveMotor(), left.driveCurrentLimitA(),
                left.motorCount(), topSpeedMps, left.wheelRadiusM(), 1.0) / left.wheelRadiusM()
                + DrivePhysics.netWheelTorqueNm(right.driveMotor(), right.driveCurrentLimitA(),
                        right.motorCount(), topSpeedMps, right.wheelRadiusM(), 1.0) / right.wheelRadiusM();
        double accelFromTorque = force / robotMassKg;
        if (accelFromTorque <= 0.0) {
            throw new IllegalArgumentException(
                    "Drive current budget cannot overcome calibrated drivetrain losses at 12 V");
        }
        double accelFromFriction = wheelCof * 9.81;
        double maxAccel = Math.min(accelFromTorque, accelFromFriction);
        double maxCentripetal = wheelCof * 9.81;
        return new TrajectoryConstraints(topSpeedMps, maxAccel, maxCentripetal, 0.0, 0.0);
    }

    /**
     * derive a conservative feedforward lead (seconds) for the time-controlled followers from the
     * tank physics: the open-loop velocity time constant {@code tau = mass * wheelRadius *
     * maxDriveSpeed / totalStallTorque}, a conservative fraction of it, clamped. A
     * physics-seeded starting point; a tank config always uses it.
     *
     * @param robotMassKg total robot mass in kilograms (bumpers included)
     * @return the feedforward lead, in seconds
     */
    public double deriveFeedforwardLatency(double robotMassKg) {
        requireComplete();
        double stallTorque =
                left.driveMotor().stallTorqueNewtonMeters * left.motorCount()
                        + right.driveMotor().stallTorqueNewtonMeters * right.motorCount();
        return com.tempo.internal.AuthoringQuery.scalar("latency",
            new String[] {"mass", "radius", "speed", "torque"},
            robotMassKg, left.wheelRadiusM(), topSpeedMps, stallTorque);
    }
}
