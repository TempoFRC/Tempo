package com.tempo;

import edu.wpi.first.math.geometry.Pose2d;

import com.tempo.internal.Point2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Distance;
import java.util.Objects;

/**
 * a crossable terrain feature from the loaded game pack, referenced by its TOML {@code id}.
 *
 * <p>used with {@link Composer#cross(Terrain)} to declare an ordered terrain crossing. The id is
 * resolved against the game pack when the route is built; an unknown id throws.
 *
 * <pre>{@code
 * .cross(Terrain.named("bumpLeft"))
 * .cross(Terrain.named("bumpLeft").crossingDepth(Meters.of(1)))
 * }</pre>
 */
public final class Terrain {

    private final String id;
    private final Point2d target;
    private final Double headingRad;
    private final double crossingDepthM;

    private Terrain(String id) {
        this(id, null, null, 0.0);
    }

    private Terrain(String id, Point2d target, Double headingRad, double crossingDepthM) {
        this.id = id;
        this.target = target;
        this.headingRad = headingRad;
        this.crossingDepthM = crossingDepthM;
    }

    /**
     * the terrain with the given game-pack {@code id} (the TOML {@code [[terrain]] id} field).
     *
     * <p>a blank id throws {@link TempoException}, the same type an id that is not in the
     * pack throws from {@link Composer#cross(Terrain)}, so one catch covers every way of
     * getting a pack id wrong.
     *
     * @param id the terrain's {@code id} in the game pack; not blank
     * @return a reference to that terrain
     * @throws TempoException if {@code id} is blank
     */
    public static Terrain named(String id) {
        Objects.requireNonNull(id, "id");
        if (id.isBlank()) {
            throw new TempoException("terrain id must not be blank");
        }
        return new Terrain(id);
    }

    /**
     * the game-pack id this refers to.
     *
     * @return the terrain id
     */
    public String id() {
        return id;
    }

    /**
     * move the automatic crossing point this far inward from the nearest terrain edge,
     * toward its center, when the direct leg misses the terrain. Depth is capped at the
     * distance to the center.
     * direct intersections keep their crossing point. A positive depth excludes a target.
     *
     * @param depth distance inward from the near edge; 0 is the edge itself
     * @return a new {@code Terrain} with the depth set
     * @throws IllegalArgumentException if the depth is negative or not finite, or is positive
     *     and a target is set
     */
    public Terrain crossingDepth(Distance depth) {
        Objects.requireNonNull(depth, "depth");
        return crossingDepth(depth.in(Units.Meters));
    }

    /**
     * set the automatic crossing depth in meters.
     *
     * @param depthM distance inward from the near edge, in meters; 0 is the edge itself
     * @return a new {@code Terrain} with the depth set
     * @throws IllegalArgumentException if the depth is negative or not finite, or is positive
     *     and a target is set
     */
    public Terrain crossingDepth(double depthM) {
        if (!Double.isFinite(depthM) || depthM < 0.0) {
            throw new IllegalArgumentException("[Tempo] crossing depth must be finite and >= 0");
        }
        if (!Double.isFinite(2.0 * depthM)) {
            throw new IllegalArgumentException("[Tempo] crossing depth is too large");
        }
        if (depthM > 0.0 && target != null) {
            throw new IllegalArgumentException("[Tempo] positive crossing depth cannot be combined with a target");
        }
        return new Terrain(id, target, headingRad, depthM);
    }

    /**
     * require this position in meters while holding the crossing's entry heading.
     *
     * @param xM field x of the point the crossing passes through, in meters
     * @param yM field y of the point the crossing passes through, in meters
     * @return a new {@code Terrain} with the target set
     */
    public Terrain target(double xM, double yM) {
        return withTarget(xM, yM, null);
    }

    /**
     * require this position in meters and heading in radians.
     *
     * @param xM field x of the point the crossing passes through, in meters
     * @param yM field y of the point the crossing passes through, in meters
     * @param headingRad heading held through the crossing, in radians
     * @return a new {@code Terrain} with the target set
     */
    public Terrain target(double xM, double yM, double headingRad) {
        return withTarget(xM, yM, headingRad);
    }

    /**
     * require this position in meters and fixed heading.
     *
     * @param xM field x of the point the crossing passes through, in meters
     * @param yM field y of the point the crossing passes through, in meters
     * @param heading heading held through the crossing
     * @return a new {@code Terrain} with the target set
     */
    public Terrain target(double xM, double yM, Rotation2d heading) {
        Objects.requireNonNull(heading, "heading");
        return target(xM, yM, heading.getRadians());
    }

    /**
     * require this position in meters and fixed heading.
     *
     * @param xM field x of the point the crossing passes through, in meters
     * @param yM field y of the point the crossing passes through, in meters
     * @param heading heading held through the crossing
     * @return a new {@code Terrain} with the target set
     */
    public Terrain target(double xM, double yM, Angle heading) {
        Objects.requireNonNull(heading, "heading");
        return target(xM, yM, heading.in(Units.Radians));
    }

    private Terrain withTarget(double xM, double yM, Double headingRad) {
        if (!Double.isFinite(xM) || !Double.isFinite(yM)) {
            throw new IllegalArgumentException("[Tempo] crossing target coordinates must be finite");
        }
        if (headingRad != null && !Double.isFinite(headingRad)) {
            throw new IllegalArgumentException("[Tempo] crossing heading must be finite");
        }
        if (crossingDepthM > 0.0) {
            throw new IllegalArgumentException("[Tempo] positive crossing depth cannot be combined with a target");
        }
        return new Terrain(id, new Point2d(xM, yM), headingRad, 0.0);
    }

    /**
     * require the crossing to pass through this field position, holding the crossing's
     * entry heading.
     *
     * @param point field position the crossing passes through, in meters
     * @return a new {@code Terrain} with the target set
     */
    public Terrain target(Translation2d point) {
        Objects.requireNonNull(point, "point");
        return target(point.getX(), point.getY());
    }

    /**
     * require this field position and heading in radians.
     *
     * @param point field position the crossing passes through, in meters
     * @param headingRad heading held through the crossing, in radians
     * @return a new {@code Terrain} with the target set
     */
    public Terrain target(Translation2d point, double headingRad) {
        Objects.requireNonNull(point, "point");
        return target(point.getX(), point.getY(), headingRad);
    }

    /**
     * require this field position and fixed heading.
     *
     * @param point field position the crossing passes through, in meters
     * @param heading heading held through the crossing
     * @return a new {@code Terrain} with the target set
     */
    public Terrain target(Translation2d point, Rotation2d heading) {
        Objects.requireNonNull(point, "point");
        return target(point.getX(), point.getY(), heading);
    }

    /**
     * require this field position and fixed heading.
     *
     * @param point field position the crossing passes through, in meters
     * @param heading heading held through the crossing
     * @return a new {@code Terrain} with the target set
     */
    public Terrain target(Translation2d point, Angle heading) {
        Objects.requireNonNull(point, "point");
        return target(point.getX(), point.getY(), heading);
    }

    /**
     * require the crossing to pass through the pose's position with its heading.
     *
     * @param pose field position and heading held through the crossing
     * @return a new {@code Terrain} with the target set
     */
    public Terrain target(Pose2d pose) {
        Objects.requireNonNull(pose, "pose");
        return target(pose.getX(), pose.getY(), pose.getRotation());
    }

    /**
     * use the pose's position with a replacement heading in radians.
     *
     * @param pose field position the crossing passes through; its rotation is ignored
     * @param headingOverride heading held through the crossing, in radians
     * @return a new {@code Terrain} with the target set
     */
    public Terrain target(Pose2d pose, double headingOverride) {
        Objects.requireNonNull(pose, "pose");
        return target(pose.getX(), pose.getY(), headingOverride);
    }

    /**
     * use the pose's position with a replacement heading.
     *
     * @param pose field position the crossing passes through; its rotation is ignored
     * @param headingOverride heading held through the crossing
     * @return a new {@code Terrain} with the target set
     */
    public Terrain target(Pose2d pose, Rotation2d headingOverride) {
        Objects.requireNonNull(pose, "pose");
        return target(pose.getX(), pose.getY(), headingOverride);
    }

    /**
     * use the pose's position with a replacement heading.
     *
     * @param pose field position the crossing passes through; its rotation is ignored
     * @param headingOverride heading held through the crossing
     * @return a new {@code Terrain} with the target set
     */
    public Terrain target(Pose2d pose, Angle headingOverride) {
        Objects.requireNonNull(pose, "pose");
        return target(pose.getX(), pose.getY(), headingOverride);
    }

    Point2d targetPoint() {
        return target;
    }

    Double headingRad() {
        return headingRad;
    }

    double crossingDepthM() {
        return crossingDepthM;
    }

    @Override
    public String toString() {
        return "Terrain(" + id + ")";
    }
}
