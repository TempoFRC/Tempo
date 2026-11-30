package com.tempo;

import com.tempo.internal.CoreMath;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Distance;
import java.util.Objects;

/**
 * a curve shape at one waypoint: the path passes through the waypoint heading in
 * {@code direction}, and {@code reach} is how far the curve's control point sits from the
 * waypoint on each side, as a control point does in a Bezier path. A longer reach holds the
 * direction longer and swings wider before the curve bends toward its neighbors. The waypoint
 * itself never moves.
 *
 * <p>one reach applies on both sides: the leg arriving at the waypoint ends along the
 * direction and the leg leaving it starts along it. A bias on a route's last waypoint is
 * the direction the robot arrives from. A bias on the start pose, given to
 * {@link Composer#startAt(edu.wpi.first.math.geometry.Pose2d, Bias)}, is the direction the
 * first leg leaves the start in when the robot starts from rest. The direction is in the
 * field frame the route is authored in, and mirrors with the route for the other alliance.
 * A {@code CurveStyle.STRAIGHT} leg runs along its chord and takes no bias, so a bias beside
 * one shapes only the curved leg on its other side, and only where the robot stops at the
 * waypoint; driving through it, that leg meets the straight one along its chord.
 *
 * <p>if the biased curve would collide, the core cuts the reach by 30%, up to eight times,
 * then tries it clamped to the neighboring route point, and keeps the first shorter bias that
 * clears, printing a warning that it was shortened. Only
 * when none clears is the leg planned around the obstacle without the bias, with a warning
 * that it was dropped. A differential drive takes a waypoint bias the same way; its start
 * bias must point along the start heading or straight back from it.
 *
 * <p>{@code Composer.startAt(start).to(5.0, 3.0, Bias.toward(Degrees.of(30), 0.8))}
 */
public final class Bias {
    static final String REACH_ERROR = "Bias reach must be a positive, finite distance.";
    static final String DIRECTION_ERROR = "Bias direction must be a finite angle.";

    private final double directionRad;
    private final double reachM;

    private Bias(double directionRad, double reachM) {
        if (!Double.isFinite(directionRad)) {
            throw new IllegalArgumentException(DIRECTION_ERROR);
        }
        if (!Double.isFinite(reachM) || reachM <= 0.0) {
            throw new IllegalArgumentException(REACH_ERROR);
        }
        this.directionRad = directionRad;
        this.reachM = reachM;
    }

    /**
     * a bias along {@code directionRad} radians, with a reach of {@code reachM} meters.
     *
     * @param directionRad the direction the path passes through the waypoint, in radians, in the
     *     authored field frame
     * @param reachM how far the control point sits from the waypoint on each side, in meters;
     *     positive
     * @return the bias
     */
    public static Bias toward(double directionRad, double reachM) {
        return new Bias(directionRad, reachM);
    }

    /**
     * a bias along {@code direction}, with a reach of {@code reachM} meters.
     *
     * @param direction the direction the path passes through the waypoint, in the authored field
     *     frame
     * @param reachM how far the control point sits from the waypoint on each side, in meters;
     *     positive
     * @return the bias
     */
    public static Bias toward(Rotation2d direction, double reachM) {
        Objects.requireNonNull(direction, "direction");
        return new Bias(direction.getRadians(), reachM);
    }

    /**
     * a bias along {@code direction}, with a reach of {@code reachM} meters.
     *
     * @param direction the direction the path passes through the waypoint, in the authored field
     *     frame
     * @param reachM how far the control point sits from the waypoint on each side, in meters;
     *     positive
     * @return the bias
     */
    public static Bias toward(Angle direction, double reachM) {
        Objects.requireNonNull(direction, "direction");
        return new Bias(direction.in(Units.Radians), reachM);
    }

    /**
     * a bias along {@code directionRad} radians, with a reach of {@code reach}.
     *
     * @param directionRad the direction the path passes through the waypoint, in radians, in the
     *     authored field frame
     * @param reach how far the control point sits from the waypoint on each side; positive
     * @return the bias
     */
    public static Bias toward(double directionRad, Distance reach) {
        Objects.requireNonNull(reach, "reach");
        return new Bias(directionRad, reach.in(Units.Meters));
    }

    /**
     * a bias along {@code direction}, with a reach of {@code reach}.
     *
     * @param direction the direction the path passes through the waypoint, in the authored field
     *     frame
     * @param reach how far the control point sits from the waypoint on each side; positive
     * @return the bias
     */
    public static Bias toward(Rotation2d direction, Distance reach) {
        Objects.requireNonNull(direction, "direction");
        Objects.requireNonNull(reach, "reach");
        return new Bias(direction.getRadians(), reach.in(Units.Meters));
    }

    /**
     * a bias along {@code direction}, with a reach of {@code reach}.
     *
     * @param direction the direction the path passes through the waypoint, in the authored field
     *     frame
     * @param reach how far the control point sits from the waypoint on each side; positive
     * @return the bias
     */
    public static Bias toward(Angle direction, Distance reach) {
        Objects.requireNonNull(direction, "direction");
        Objects.requireNonNull(reach, "reach");
        return new Bias(direction.in(Units.Radians), reach.in(Units.Meters));
    }

    /**
     * the direction, radians in the authored field frame.
     *
     * @return the direction, in radians
     */
    public double directionRad() {
        return directionRad;
    }

    /**
     * how far the control point sits from the waypoint on each side, meters.
     *
     * @return the reach, in meters
     */
    public double reachM() {
        return reachM;
    }

    /**
     * the field-frame vector {@code [reach*cos(direction), reach*sin(direction)]}. The
     * correctly rounded sine and cosine keep it bit-identical to the Python and C++ bindings.
     */
    double[] vector() {
        return new double[] {
            reachM * CoreMath.cos(directionRad), reachM * CoreMath.sin(directionRad)};
    }

    @Override
    public boolean equals(Object other) {
        return other instanceof Bias b
            && Double.compare(directionRad, b.directionRad) == 0
            && Double.compare(reachM, b.reachM) == 0;
    }

    @Override
    public int hashCode() {
        return Objects.hash(directionRad, reachM);
    }

    @Override
    public String toString() {
        return "Bias.toward(" + directionRad + " rad, " + reachM + " m)";
    }
}
