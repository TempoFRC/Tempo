package com.tempo.config;

import com.tempo.TrajectoryConstraints;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.AngularAcceleration;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.LinearAcceleration;
import edu.wpi.first.units.measure.LinearVelocity;
import java.util.Objects;
import java.util.function.DoubleSupplier;

/**
 * how hard trajectories may drive. Optional: with no limits, they are derived from the
 * drivetrain's hardware.
 *
 * <p>With a drive model (swerve modules with the mass and four module offsets, a tank's two
 * sides), a value here replaces the estimate Tempo derives, up to the drivetrain's ceiling from
 * simple physics: the theoretical wheel free speed, the force at the drive current limit over
 * the mass within grip, and grip for cornering. A value above a ceiling plans at the ceiling.
 * Measured limits are ceilings in place of those. With neither, as on mecanum, the values here
 * stand.
 *
 * <pre>{@code
 * new LimitsConfigs().maxVelocity(4.5).maxAcceleration(3.0).maxCentripetal(5.0)
 * }</pre>
 *
 * <p>Every limit also takes a plain SI supplier, such as a {@code LoggedTunableNumber}, which
 * makes it live: Tempo samples it at 5 Hz and the next route it builds uses the new value. A
 * route warmed while disabled is built again. Convert other units in a lambda.
 * <pre>{@code
 * new LimitsConfigs().maxVelocity(kMaxSpeed)
 * }</pre>
 *
 * <p>On a swerve drive the turn rate and turn acceleration set here are robot-wide caps every
 * route runs under. On mecanum and tank they are limits of the planned trajectory. Angular values
 * carried inside {@link #of(TrajectoryConstraints)} stay in the trajectory limits on every
 * drivetrain until {@link #maxAngularVelocity(double)} or
 * {@link #maxAngularAcceleration(double)} replaces them.
 */
public final class LimitsConfigs {

    // each limit is read when the config resolves, and again on every rebuild of a live one.
    private DoubleSupplier maxVelocityMps;
    private DoubleSupplier maxAccelerationMps2;
    private DoubleSupplier maxCentripetalMps2;
    private DoubleSupplier maxAngularVelocityRadS;
    private DoubleSupplier maxAngularAccelerationRadS2;
    // the start speed, end speed and steer-rate cap no setter states, and the values no setter
    // has replaced
    private TrajectoryConstraints full;
    final LiveValues live = new LiveValues();

    /** no limits yet; whatever is left unset comes from the drivetrain. */
    public LimitsConfigs() {}

    /**
     * starts from a whole {@link TrajectoryConstraints}, including its start speed, end speed
     * and steer-rate cap. A setter called on the result changes only that value.
     *
     * @param constraints the whole constraint set
     * @return a new limits config
     */
    public static LimitsConfigs of(TrajectoryConstraints constraints) {
        LimitsConfigs out = new LimitsConfigs();
        out.full = Objects.requireNonNull(constraints, "constraints");
        return out;
    }

    LimitsConfigs copy() {
        LimitsConfigs out = new LimitsConfigs();
        out.maxVelocityMps = maxVelocityMps;
        out.maxAccelerationMps2 = maxAccelerationMps2;
        out.maxCentripetalMps2 = maxCentripetalMps2;
        out.maxAngularVelocityRadS = maxAngularVelocityRadS;
        out.maxAngularAccelerationRadS2 = maxAngularAccelerationRadS2;
        out.full = full;
        out.live.addAll(live);
        return out;
    }

    /** these limits with each live setting given its answer as a plain number. */
    LimitsConfigs answered(LiveValues.Answers answers) {
        if (live.isEmpty()) {
            return this;
        }
        LimitsConfigs out = copy();
        answers.apply("limits.maxVelocity", out::maxVelocity);
        answers.apply("limits.maxAcceleration", out::maxAcceleration);
        answers.apply("limits.maxCentripetal", out::maxCentripetal);
        answers.apply("limits.maxAngularVelocity", out::maxAngularVelocity);
        answers.apply("limits.maxAngularAcceleration", out::maxAngularAcceleration);
        return out;
    }

    private static double requirePositive(double value, String label) {
        if (!Double.isFinite(value) || value <= 0.0) {
            throw new IllegalArgumentException(label + " must be positive; got " + value);
        }
        return value;
    }

    private static double requireAngularVelocity(double radps) {
        if (Double.isNaN(radps) || radps < 0) {
            throw new IllegalArgumentException(
                "maxAngularVelocityRadps must not be negative or NaN; got " + radps);
        }
        return radps;
    }

    private static double requireAngularAcceleration(double radps2) {
        if (Double.isNaN(radps2) || radps2 < 0.0) {
            throw new IllegalArgumentException(
                "maxAngularAccelerationRadps2 must not be negative or NaN; got " + radps2);
        }
        return radps2;
    }

    static double requireFiniteAngular(double value) {
        if (!Double.isFinite(value) || value < 0.0) {
            throw new IllegalArgumentException("Angular limit must be finite and non-negative");
        }
        return value;
    }

    /**
     * top planned speed.
     *
     * @param mps the top speed, in meters per second; finite and positive
     * @return this {@code LimitsConfigs}, for chaining
     */
    public LimitsConfigs maxVelocity(double mps) {
        double value = requirePositive(mps, "maxVelocityMps");
        maxVelocityMps = () -> value;
        live.clear("limits.maxVelocity");
        return this;
    }

    /**
     * top planned speed.
     *
     * @param velocity the top speed; finite and positive
     * @return this {@code LimitsConfigs}, for chaining
     */
    public LimitsConfigs maxVelocity(LinearVelocity velocity) {
        return maxVelocity(Objects.requireNonNull(velocity, "velocity").in(Units.MetersPerSecond));
    }

    /**
     * top planned speed, read live from {@code mps}. A {@code LoggedTunableNumber} passes
     * directly.
     *
     * @param mps supplies the top speed, in meters per second, sampled at 5 Hz
     * @return this {@code LimitsConfigs}, for chaining
     */
    public LimitsConfigs maxVelocity(DoubleSupplier mps) {
        Objects.requireNonNull(mps, "velocity");
        maxVelocityMps = mps;
        live.set("limits.maxVelocity", mps::getAsDouble,
            answer -> requirePositive(LiveValues.number(answer), "maxVelocityMps"));
        return this;
    }

    /**
     * top planned acceleration.
     *
     * @param mps2 the peak acceleration, in meters per second squared; finite and positive
     * @return this {@code LimitsConfigs}, for chaining
     */
    public LimitsConfigs maxAcceleration(double mps2) {
        double value = requirePositive(mps2, "maxAccelerationMps2");
        maxAccelerationMps2 = () -> value;
        live.clear("limits.maxAcceleration");
        return this;
    }

    /**
     * top planned acceleration.
     *
     * @param acceleration the peak acceleration; finite and positive
     * @return this {@code LimitsConfigs}, for chaining
     */
    public LimitsConfigs maxAcceleration(LinearAcceleration acceleration) {
        return maxAcceleration(Objects.requireNonNull(acceleration, "acceleration")
            .in(Units.MetersPerSecondPerSecond));
    }

    /**
     * top planned acceleration, read live from {@code mps2}. A {@code LoggedTunableNumber}
     * passes directly.
     *
     * @param mps2 supplies the peak acceleration, in meters per second squared, sampled at
     *     5 Hz
     * @return this {@code LimitsConfigs}, for chaining
     */
    public LimitsConfigs maxAcceleration(DoubleSupplier mps2) {
        Objects.requireNonNull(mps2, "acceleration");
        maxAccelerationMps2 = mps2;
        live.set("limits.maxAcceleration", mps2::getAsDouble,
            answer -> requirePositive(LiveValues.number(answer), "maxAccelerationMps2"));
        return this;
    }

    /**
     * top acceleration through a curve; defaults to the acceleration cap when one is set here,
     * else the drivetrain's.
     *
     * @param mps2 the peak centripetal acceleration, in meters per second squared; finite and
     *     positive
     * @return this {@code LimitsConfigs}, for chaining
     */
    public LimitsConfigs maxCentripetal(double mps2) {
        double value = requirePositive(mps2, "maxCentripetalMps2");
        maxCentripetalMps2 = () -> value;
        live.clear("limits.maxCentripetal");
        return this;
    }

    /**
     * top acceleration through a curve.
     *
     * @param acceleration the peak centripetal acceleration; finite and positive
     * @return this {@code LimitsConfigs}, for chaining
     */
    public LimitsConfigs maxCentripetal(LinearAcceleration acceleration) {
        return maxCentripetal(Objects.requireNonNull(acceleration, "acceleration")
            .in(Units.MetersPerSecondPerSecond));
    }

    /**
     * top acceleration through a curve, read live from {@code mps2}. A
     * {@code LoggedTunableNumber} passes directly.
     *
     * @param mps2 supplies the peak centripetal acceleration, in meters per second squared,
     *     sampled at 5 Hz
     * @return this {@code LimitsConfigs}, for chaining
     */
    public LimitsConfigs maxCentripetal(DoubleSupplier mps2) {
        Objects.requireNonNull(mps2, "acceleration");
        maxCentripetalMps2 = mps2;
        live.set("limits.maxCentripetal", mps2::getAsDouble,
            answer -> requirePositive(LiveValues.number(answer), "maxCentripetalMps2"));
        return this;
    }

    /**
     * top turn rate. The planner slew-limits the reference heading to it. Heading feedback adds
     * to the planned rate and may pass it, up to the turn rate the drivetrain's free speed gives.
     * Left unset, or zero, routes turn within the rate that drives the outermost module at the
     * robot's full speed. A stated rate can rise above that one up to the theoretical wheel free
     * speed over the largest module offset (a measured turn rate where the robot was calibrated);
     * a rate above that plans and runs at it. On a swerve drive that includes infinity.
     *
     * @param radps the turn rate, in radians per second; zero derives it
     * @return this {@code LimitsConfigs}, for chaining
     * @throws IllegalArgumentException if {@code radps} is negative or NaN
     */
    public LimitsConfigs maxAngularVelocity(double radps) {
        double value = requireAngularVelocity(radps);
        maxAngularVelocityRadS = () -> value;
        live.clear("limits.maxAngularVelocity");
        return this;
    }

    /**
     * top turn rate; see {@link #maxAngularVelocity(double)}.
     *
     * @param rate the turn rate; zero derives it
     * @return this {@code LimitsConfigs}, for chaining
     * @throws IllegalArgumentException if {@code rate} is negative or NaN
     */
    public LimitsConfigs maxAngularVelocity(AngularVelocity rate) {
        return maxAngularVelocity(Objects.requireNonNull(rate, "rate").in(Units.RadiansPerSecond));
    }

    /**
     * top turn rate, read live from {@code radps}. A {@code LoggedTunableNumber} passes
     * directly.
     *
     * @param radps supplies the turn rate, in radians per second, sampled at 5 Hz
     * @return this {@code LimitsConfigs}, for chaining
     */
    public LimitsConfigs maxAngularVelocity(DoubleSupplier radps) {
        Objects.requireNonNull(radps, "rate");
        maxAngularVelocityRadS = radps;
        live.set("limits.maxAngularVelocity", radps::getAsDouble,
            answer -> requireAngularVelocity(LiveValues.number(answer)));
        return this;
    }

    /**
     * top turn acceleration. The commanded turn rate, heading feedback included, changes by no
     * more from one loop to the next than the angular acceleration the force at the drive
     * current limit within grip gives. Left unset, or zero, routes take the angular acceleration
     * the wheels' force at the robot's full acceleration gives the chassis: that force through
     * the modules' average distance from the center, over the moment of inertia of the bumper
     * outline. A stated limit can rise above the default up to the angular acceleration the
     * force at the drive current limit within grip gives (a measured one where the robot was
     * calibrated); a limit above that plans and runs at it. On a swerve drive that includes
     * infinity.
     *
     * @param radps2 the angular acceleration, in radians per second squared; zero derives it
     * @return this {@code LimitsConfigs}, for chaining
     * @throws IllegalArgumentException if {@code radps2} is negative or NaN
     */
    public LimitsConfigs maxAngularAcceleration(double radps2) {
        double value = requireAngularAcceleration(radps2);
        maxAngularAccelerationRadS2 = () -> value;
        live.clear("limits.maxAngularAcceleration");
        return this;
    }

    /**
     * top turn acceleration; see {@link #maxAngularAcceleration(double)}.
     *
     * @param acceleration the angular acceleration; zero derives it
     * @return this {@code LimitsConfigs}, for chaining
     * @throws IllegalArgumentException if {@code acceleration} is negative or NaN
     */
    public LimitsConfigs maxAngularAcceleration(AngularAcceleration acceleration) {
        return maxAngularAcceleration(Objects.requireNonNull(acceleration, "acceleration")
            .in(Units.RadiansPerSecondPerSecond));
    }

    /**
     * top turn acceleration, read live from {@code radps2}. A {@code LoggedTunableNumber}
     * passes directly.
     *
     * @param radps2 supplies the angular acceleration, in radians per second squared, sampled
     *     at 5 Hz
     * @return this {@code LimitsConfigs}, for chaining
     */
    public LimitsConfigs maxAngularAcceleration(DoubleSupplier radps2) {
        Objects.requireNonNull(radps2, "acceleration");
        maxAngularAccelerationRadS2 = radps2;
        live.set("limits.maxAngularAcceleration", radps2::getAsDouble,
            answer -> requireAngularAcceleration(LiveValues.number(answer)));
        return this;
    }

    /** the robot-wide turn rate a swerve drive runs under; 0 where unset. */
    double robotAngularVelocityRadS() {
        return maxAngularVelocityRadS == null
            ? 0.0 : requireAngularVelocity(maxAngularVelocityRadS.getAsDouble());
    }

    /** the robot-wide turn acceleration a swerve drive runs under; 0 where unset. */
    double robotAngularAccelerationRadS2() {
        return maxAngularAccelerationRadS2 == null
            ? 0.0 : requireAngularAcceleration(maxAngularAccelerationRadS2.getAsDouble());
    }

    /** whether a linear limit is stated, so a swerve drive's limits are more than its caps. */
    boolean statesLinear() {
        return full != null || maxVelocityMps != null || maxAccelerationMps2 != null
            || maxCentripetalMps2 != null;
    }

    private static Double read(DoubleSupplier source, String label) {
        return source == null ? null : requirePositive(source.getAsDouble(), label);
    }

    private static Double angular(DoubleSupplier source) {
        return source == null ? null : requireFiniteAngular(source.getAsDouble());
    }

    /**
     * the constraints these limits ask for, over the ones the drivetrain derives.
     *
     * <p>A speed ceiling on its own is a choice about how fast to drive a path, not a statement
     * about the drivetrain, so it keeps {@code hardware}'s acceleration limit. A cornering cap
     * named beside it is still a choice and still applies, as the angular caps do.
     * {@code hardware} is {@code null} when no drive model gives limits, and then these limits
     * have to carry a velocity and an acceleration.
     *
     * @param hardware the limits the drive model gives, or null
     * @param swerve whether the turn limits are the robot-wide caps instead of trajectory limits
     */
    TrajectoryConstraints resolveAgainst(TrajectoryConstraints hardware, boolean swerve) {
        Double angularVelocity = swerve ? null : angular(maxAngularVelocityRadS);
        Double angularAcceleration = swerve ? null : angular(maxAngularAccelerationRadS2);
        Double velocity = read(maxVelocityMps, "maxVelocityMps");
        Double acceleration = read(maxAccelerationMps2, "maxAccelerationMps2");
        Double centripetal = read(maxCentripetalMps2, "maxCentripetalMps2");
        if (full != null) {
            double insideVelocity = swerve && maxAngularVelocityRadS != null
                ? 0.0 : full.maxAngularVelocityRadS();
            double insideAcceleration = swerve && maxAngularAccelerationRadS2 != null
                ? 0.0 : full.maxAngularAccelerationRadS2();
            return new TrajectoryConstraints(
                velocity == null ? full.maxVelocityMps() : velocity,
                acceleration == null ? full.maxAccelerationMps2() : acceleration,
                centripetal == null ? full.maxCentripetalMps2() : centripetal,
                full.startVelocityMps(), full.endVelocityMps(), full.maxSteerRateRadps(),
                angularVelocity == null ? insideVelocity : angularVelocity,
                angularAcceleration == null ? insideAcceleration : angularAcceleration);
        }
        if (hardware == null) {
            if (velocity != null && acceleration == null) {
                throw new IllegalStateException(
                    "LimitsConfigs needs .maxAcceleration(...) beside .maxVelocity(...), "
                    + "or a drivetrain to take the acceleration from");
            }
            if (velocity == null) {
                throw new IllegalStateException(
                    "LimitsConfigs needs .maxVelocity(...) beside .maxAcceleration(...), "
                    + "or a drivetrain to take the velocity from");
            }
        }
        if (acceleration == null) {
            return new TrajectoryConstraints(
                velocity == null ? hardware.maxVelocityMps() : velocity,
                hardware.maxAccelerationMps2(),
                centripetal == null ? hardware.maxCentripetalMps2() : centripetal,
                hardware.startVelocityMps(), hardware.endVelocityMps(),
                hardware.maxSteerRateRadps(),
                angularVelocity == null ? hardware.maxAngularVelocityRadS() : angularVelocity,
                angularAcceleration == null
                    ? hardware.maxAngularAccelerationRadS2() : angularAcceleration);
        }
        return new TrajectoryConstraints(
            velocity == null ? hardware.maxVelocityMps() : velocity,
            acceleration, centripetal != null ? centripetal : acceleration, 0.0, 0.0, 0.0,
            angularVelocity == null ? 0.0 : angularVelocity,
            angularAcceleration == null ? 0.0 : angularAcceleration);
    }
}
