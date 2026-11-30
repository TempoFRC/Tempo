package com.tempo;

import com.tempo.internal.CorePose;

import com.tempo.internal.CoreMath;
import com.tempo.internal.Point2d;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import java.util.Objects;
import java.util.OptionalDouble;
import java.util.function.Supplier;

/**
 * the internal record of one rotation request on a leg: where the robot points,
 * when that heading becomes active, when it stops, and how fast to turn.
 * {@link Composer#rotationTarget(double, double)} and the
 * {@link Composer#aimTarget(edu.wpi.first.math.geometry.Translation2d)} family
 * build these; {@link AimEvaluator} and the route serializer read them.
 *
 * <p>an {@link Kind#HEADING} aim with no {@link #condition()} is <em>static</em>: it
 * bakes into the segment's deterministic heading profile and costs nothing at run
 * time. Everything else resolves per tick against the live robot pose and feeds
 * the follower's heading-override channel.
 *
 * <p>immutable. Every modifier returns a new {@code Aim}.
 */
final class Aim {

    /** what the aim points at. */
    enum Kind {
        /** a fixed field-frame angle. */
        HEADING,
        /** a dynamically-supplied field-frame angle. */
        SUPPLIED_HEADING,
        /** Point at a fixed field point. */
        TOWARD_POINT,
        /** Point at a fixed pose's translation. */
        TOWARD_POSE,
        /** Point at a dynamically-supplied field point. */
        TOWARD_SUPPLIER
    }

    private final Kind kind;
    private final Rotation2d angle;                   // HEADING
    private final Supplier<Rotation2d> angleSupplier; // SUPPLIED_HEADING
    private final Point2d point;                      // TOWARD_POINT
    private final CorePose pose;                        // TOWARD_POSE
    private final Supplier<Point2d> pointSupplier;    // TOWARD_SUPPLIER

    // Activation: at most one of these is set. Both null = active for the whole segment.
    private final Double atFraction;
    private final Condition condition;
    // Where an aim armed at atFraction retires; null = the end of the leg.
    private final Double untilFraction;

    private final Double turnRateRadS;

    private Aim(Kind kind, Rotation2d angle, Supplier<Rotation2d> angleSupplier,
                Point2d point, CorePose pose, Supplier<Point2d> pointSupplier,
                Double atFraction, Condition condition, Double untilFraction,
                Double turnRateRadS) {
        this.kind = kind;
        this.angle = angle;
        this.angleSupplier = angleSupplier;
        this.point = point;
        this.pose = pose;
        this.pointSupplier = pointSupplier;
        this.atFraction = atFraction;
        this.condition = condition;
        this.untilFraction = untilFraction;
        this.turnRateRadS = turnRateRadS;
    }

    // targets

    /** a fixed field-frame heading. */
    static Aim heading(Rotation2d angle) {
        Objects.requireNonNull(angle, "angle");
        return new Aim(Kind.HEADING, angle, null, null, null, null, null, null, null, null);
    }

    /** a fixed field-frame heading. */
    static Aim heading(Angle angle) {
        Objects.requireNonNull(angle, "angle");
        return heading(new Rotation2d(angle.in(Units.Radians)));
    }

    /** a fixed field-frame heading, in radians. */
    static Aim heading(double radians) {
        return heading(new Rotation2d(radians));
    }

    /** a heading supplied fresh each tick. */
    static Aim heading(Supplier<Rotation2d> angleSupplier) {
        Objects.requireNonNull(angleSupplier, "angleSupplier");
        return new Aim(Kind.SUPPLIED_HEADING, null, angleSupplier,
            null, null, null, null, null, null, null);
    }

    /** Point at a fixed field point, as a WPILib Translation2d. */
    static Aim toward(edu.wpi.first.math.geometry.Translation2d point) {
        Objects.requireNonNull(point, "point");
        return toward(new Point2d(point.getX(), point.getY()));
    }

    /** Package-private: internal Point2d path; robot code uses the Translation2d overload. */
    static Aim toward(Point2d point) {
        Objects.requireNonNull(point, "point");
        return new Aim(Kind.TOWARD_POINT, null, null, point, null, null, null, null, null, null);
    }

    /** Point at a fixed pose's translation. */
    static Aim toward(CorePose pose) {
        Objects.requireNonNull(pose, "pose");
        return new Aim(Kind.TOWARD_POSE, null, null, null, pose, null, null, null, null, null);
    }

    /**
     * Point at a field point supplied fresh each tick, as a WPILib
     * {@link edu.wpi.first.math.geometry.Translation2d}: the type robot code already has.
     */
    static Aim toward(Supplier<edu.wpi.first.math.geometry.Translation2d> pointSupplier) {
        Objects.requireNonNull(pointSupplier, "pointSupplier");
        return towardPoints(() -> {
            edu.wpi.first.math.geometry.Translation2d p = pointSupplier.get();
            return p == null ? null : new Point2d(p.getX(), p.getY());
        });
    }

    /** Package-private: internal Point2d supplier path (loader / serializer round-trips). */
    static Aim towardPoints(Supplier<Point2d> pointSupplier) {
        Objects.requireNonNull(pointSupplier, "pointSupplier");
        return new Aim(Kind.TOWARD_SUPPLIER, null, null, null, null, pointSupplier,
            null, null, null, null);
    }

    // modifiers

    /**
     * place a fixed-heading keyframe at this fraction of the distance along the planned
     * path (0 leaving the previous waypoint, 1 arriving). The profile turns toward the
     * requested angle to reach it there. Point and supplier aims activate once the robot
     * has covered this fraction of the path. Clears any condition set by
     * {@link #when(Condition)}.
     */
    Aim from(double fraction) {
        if (!Double.isFinite(fraction) || fraction < 0.0 || fraction > 1.0) {
            throw new IllegalArgumentException("fraction must be in [0, 1]; got " + fraction);
        }
        return new Aim(kind, angle, angleSupplier, point, pose, pointSupplier,
            fraction, null, null, turnRateRadS);
    }

    /**
     * arm this aim once the robot has covered {@code from} of the leg's path distance
     * and retire it at {@code to}; {@code to} of 1 aims to the end of the leg.
     */
    Aim window(double from, double to) {
        Aim armed = from(from);
        if (!Double.isFinite(to) || to <= from || to > 1.0) {
            throw new IllegalArgumentException(
                "[Tempo] an aim target's window must start before it ends; got " + from + " to " + to);
        }
        return to >= 1.0 ? armed : new Aim(kind, angle, angleSupplier, point, pose, pointSupplier,
            from, null, to, turnRateRadS);
    }

    /**
     * arm this aim on {@code condition}. An event condition ({@code passed},
     * {@code entered}, {@code exited}) keeps it armed to the end of the segment once it
     * fires; a state condition ({@code inside}, {@code when}, {@code always}) keeps it
     * armed only while the condition holds, and it arms again when it holds again.
     */
    Aim when(Condition condition) {
        Objects.requireNonNull(condition, "condition");
        return new Aim(kind, angle, angleSupplier, point, pose, pointSupplier,
            null, condition, null, turnRateRadS);
    }

    /**
     * cap the heading reference's angular speed. A static keyframe can be
     * reached late when the cap prevents reaching its angle at the requested
     * fraction. A reactive aim slews from the planned heading toward its
     * resolved heading at this cap when it starts, and the cap applies to every
     * reference change while that aim is active.
     */
    Aim turningAt(AngularVelocity rate) {
        Objects.requireNonNull(rate, "rate");
        double radS = rate.in(Units.RadiansPerSecond);
        if (!Double.isFinite(radS) || radS <= 0.0) {
            throw new IllegalArgumentException("turn rate must be positive; got " + radS);
        }
        return new Aim(kind, angle, angleSupplier, point, pose, pointSupplier,
            atFraction, condition, untilFraction, radS);
    }

    /** this aim with a turn-rate cap in rad/s, or unchanged for {@code null}. */
    Aim withTurnRate(Double radPerSec) {
        return radPerSec == null ? this : new Aim(kind, angle, angleSupplier, point, pose,
            pointSupplier, atFraction, condition, untilFraction, radPerSec);
    }

    // queries

    /** what this aim points at. */
    Kind kind() {
        return kind;
    }

    /**
     * True when this aim is a fixed angle that is not gated on a {@link Condition};
     * the only case that bakes into the deterministic heading profile. Everything
     * else resolves per tick.
     */
    boolean isStatic() {
        return kind == Kind.HEADING && condition == null;
    }

    /**
     * the fixed heading in radians.
     *
     * @throws IllegalStateException if this aim is not a fixed {@link Kind#HEADING}
     */
    double headingRad() {
        if (angle == null) {
            throw new IllegalStateException("headingRad() is only valid for a fixed-heading Aim");
        }
        return angle.getRadians();
    }

    /** the fixed heading, or {@code null}. */
    Rotation2d angle() {
        return angle;
    }

    /** the aimed-at point, or {@code null}. */
    Point2d point() {
        return point;
    }

    /** the aimed-at pose, or {@code null}. */
    CorePose pose() {
        return pose;
    }

    /** the live point supplier, or {@code null}. */
    Supplier<Point2d> pointSupplier() {
        return pointSupplier;
    }

    /** the live heading supplier, or {@code null}. */
    Supplier<Rotation2d> headingSupplier() {
        return angleSupplier;
    }

    /** the keyframe or activation fraction set by {@link #from(double)}, or {@code null}. */
    Double atFraction() {
        return atFraction;
    }

    /** where a window set by {@link #window(double, double)} ends, or {@code null}. */
    Double untilFraction() {
        return untilFraction;
    }

    /** the arming condition set by {@link #when(Condition)}, or {@code null}. */
    Condition condition() {
        return condition;
    }

    /** the slew cap in rad/s set by {@link #turningAt(AngularVelocity)}, or {@code null}. */
    Double turnRateRadS() {
        return turnRateRadS;
    }

    /**
     * the commanded field-frame heading (radians) this aim implies for
     * {@code robotPose}, resolved <em>this tick</em>. Empty only when a supplier
     * yields {@code null}, which tells the caller to fall back to the baked profile.
     */
    OptionalDouble resolveHeadingRad(CorePose robotPose) {
        switch (kind) {
            case HEADING:
                return OptionalDouble.of(angle.getRadians());
            case SUPPLIED_HEADING: {
                Rotation2d r = angleSupplier.get();
                return r == null ? OptionalDouble.empty() : OptionalDouble.of(r.getRadians());
            }
            case TOWARD_POINT:
                return OptionalDouble.of(aimAt(point.xM(), point.yM(), robotPose));
            case TOWARD_POSE:
                return OptionalDouble.of(aimAt(pose.xM(), pose.yM(), robotPose));
            case TOWARD_SUPPLIER: {
                Point2d p = pointSupplier.get();
                return p == null
                    ? OptionalDouble.empty()
                    : OptionalDouble.of(aimAt(p.xM(), p.yM(), robotPose));
            }
            default:
                return OptionalDouble.empty();
        }
    }

    /**
     * the heading a fixed target implies when standing at {@code from}, how a
     * {@code toward(...)} aim bakes for a drive whose end position is known ahead
     * of time (a one-shot {@code Replanner} drive). Empty for supplier-backed aims.
     */
    OptionalDouble bakedHeadingRad(Point2d from) {
        switch (kind) {
            case HEADING:
                return OptionalDouble.of(angle.getRadians());
            case TOWARD_POINT:
                return OptionalDouble.of(
                    CoreMath.atan2(point.yM() - from.yM(), point.xM() - from.xM()));
            case TOWARD_POSE:
                return OptionalDouble.of(
                    CoreMath.atan2(pose.yM() - from.yM(), pose.xM() - from.xM()));
            default:
                return OptionalDouble.empty();
        }
    }

    private static double aimAt(double tx, double ty, CorePose robotPose) {
        return CoreMath.atan2(ty - robotPose.yM(), tx - robotPose.xM());
    }

    /**
     * Alliance-mirror this aim about {@code center}. Fixed angles and fixed
     * points/poses flip; supplier-backed aims are returned as-is; the user
     * computes them live and owns the alliance question.
     */
    Aim flipped(Point2d center, int symmetry) {
        switch (kind) {
            case HEADING:
                return copyTarget(Kind.HEADING,
                    new Rotation2d(Mirroring.flipHeading(angle.getRadians(), symmetry)),
                    null, null, null, null);
            case TOWARD_POINT:
                return copyTarget(Kind.TOWARD_POINT, null, null,
                    Mirroring.flip(point, center, symmetry), null, null);
            case TOWARD_POSE:
                return copyTarget(Kind.TOWARD_POSE, null, null, null,
                    Mirroring.flip(pose, center, symmetry), null);
            case SUPPLIED_HEADING:
            case TOWARD_SUPPLIER:
            default:
                return this;
        }
    }

    private Aim copyTarget(Kind newKind, Rotation2d newAngle, Supplier<Rotation2d> newAngleSupplier,
                           Point2d newPoint, CorePose newPose, Supplier<Point2d> newPointSupplier) {
        return new Aim(newKind, newAngle, newAngleSupplier, newPoint, newPose, newPointSupplier,
            atFraction, condition, untilFraction, turnRateRadS);
    }

    /** this aim armed from the start of the segment when it carries no activation of its own. */
    Aim armedByDefault() {
        return (atFraction == null && condition == null) ? from(0.0) : this;
    }
}
