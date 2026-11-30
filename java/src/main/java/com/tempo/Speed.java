package com.tempo;

import com.tempo.config.TempoConfig;
import com.tempo.internal.AuthoringQuery;

/**
 * Named leg limits. {@link #FULL} is the default.
 *
 * <pre>{@code
 * .speed(Speed.CAREFUL).to(PICKUP_LEFT)
 * .speed(Speed.FULL).to(HUB)
 * }</pre>
 *
 * <p>{@link #FULL} and {@link #CAREFUL} are budgets. With a drivetrain model, each
 * budgets rated velocity, drive current, and available traction before deriving
 * acceleration. Explicit robot limits remain caps. Configurations without hardware
 * use the scalar fractions exposed by {@link #of(TrajectoryConstraints)}.
 *
 * <p>{@link #HALF} and {@link #CRAWL} are shares of {@link #FULL}: every limit
 * (velocity, acceleration, centripetal, angular velocity and angular acceleration)
 * is {@link #FULL}'s resolved value times the share, with or without a drivetrain
 * model. An angular limit left at zero inherits the robot-wide cap, and
 * {@link #of(TempoConfig)} scales that cap. They take no current fraction of their
 * own, so a drivetrain whose calibrated losses leave little current headroom still
 * resolves them.
 *
 * <p>{@link #CAREFUL}'s 80% speed and 50% acceleration are its fractions without a
 * drivetrain model. With one, it budgets 95% of rated velocity, 85% of drive current
 * and 90% of grip, and acceleration follows from those.
 *
 * <table>
 *   <caption>Factors per level</caption>
 *   <tr><th>Level</th><th>Velocity</th><th>Acceleration</th><th>Centripetal</th>
 *       <th>Rated velocity</th><th>Current</th><th>Grip</th></tr>
 *   <tr><td></td><td colspan="3">without a drivetrain model</td>
 *       <td colspan="3">with a drivetrain model</td></tr>
 *   <tr><td>FULL</td><td>1.00</td><td>1.00</td><td>1.00</td><td>1.00</td><td>1.00</td><td>1.00</td></tr>
 *   <tr><td>CAREFUL</td><td>0.80</td><td>0.50</td><td>0.71</td><td>0.95</td><td>0.85</td><td>0.90</td></tr>
 *   <tr><td>HALF</td><td>0.50</td><td>0.50</td><td>0.50</td><td colspan="3">0.50 of FULL</td></tr>
 *   <tr><td>CRAWL</td><td>0.25</td><td>0.25</td><td>0.25</td><td colspan="3">0.25 of FULL</td></tr>
 * </table>
 *
 * <p>a level resolves against the config active each time the route is built for a run,
 * so a route built again after Tempo is reconfigured drives the same word at the new
 * numbers, and {@link #constraints()} is not a constant.
 */
public enum Speed {
    /** everything the robot is configured for. The default. */
    FULL(1.00, 1.00),

    /**
     * current and traction headroom: 95% rated velocity, 85% current and 90% grip with
     * a drivetrain model; 80% speed and 50% acceleration without one.
     */
    CAREFUL(0.80, 0.50),

    /** half of every FULL limit, angular limits included. */
    HALF(0.50),

    /** a quarter of every FULL limit, angular limits included. */
    CRAWL(0.25);

    private final double velocityFraction;
    private final double accelerationFraction;
    Speed(double velocityFraction, double accelerationFraction) {
        this.velocityFraction = velocityFraction;
        this.accelerationFraction = accelerationFraction;
    }

    Speed(double shareOfFull) {
        this(shareOfFull, shareOfFull);
    }

    /**
     * velocity fraction for scalar-only constraints, without a drivetrain model.
     *
     * @return the velocity fraction, 0 to 1
     */
    public double velocityFraction() {
        return velocityFraction;
    }

    /**
     * Acceleration fraction for scalar-only constraints, without a drivetrain model.
     *
     * @return the acceleration fraction, 0 to 1
     */
    public double accelerationFraction() {
        return accelerationFraction;
    }

    /**
     * this level resolved against the robot's configured limits.
     *
     * @throws IllegalStateException if {@code Tempo.configure(...)} has not run;
     *     there is nothing to take a fraction of yet
     *
     * @return this level's limits under the active config
     */
    public TrajectoryConstraints constraints() {
        return of(Tempo.config());
    }

    /**
     * derive this level from hardware, or scale bare constraints when no model is present.
     *
     * @param config the robot config to resolve against
     * @return this level's limits
     */
    public TrajectoryConstraints of(TempoConfig config) {
        java.util.Objects.requireNonNull(config, "config");
        // the core resolves every level of an immutable config once (ConfigHandle)
        return com.tempo.internal.ConfigHandle.of(config).speed(ordinal());
    }

    /**
     * this level resolved against {@code ceiling} rather than the active config.
     *
     * @param ceiling the limits to scale
     * @return this level's limits
     */
    public TrajectoryConstraints of(TrajectoryConstraints ceiling) {
        java.util.Objects.requireNonNull(ceiling, "ceiling");
        return resolve(ceiling);
    }

    private TrajectoryConstraints resolve(TrajectoryConstraints c) {
        var request = new com.google.gson.JsonObject();
        request.addProperty("op", "speed");
        request.addProperty("level", ordinal());
        request.add("constraints", AuthoringQuery.numbers(c.maxVelocityMps(), c.maxAccelerationMps2(),
            c.maxCentripetalMps2(), c.startVelocityMps(), c.endVelocityMps(), c.maxSteerRateRadps(),
            c.maxAngularVelocityRadS(), c.maxAngularAccelerationRadS2()));
        var result = AuthoringQuery.call(request, null).getAsJsonObject().getAsJsonArray("limits");
        return new TrajectoryConstraints(result.get(0).getAsDouble(), result.get(1).getAsDouble(),
            result.get(2).getAsDouble(), result.get(3).getAsDouble(), result.get(4).getAsDouble(),
            result.get(5).getAsDouble(), result.get(6).getAsDouble(), result.get(7).getAsDouble());
    }
}
