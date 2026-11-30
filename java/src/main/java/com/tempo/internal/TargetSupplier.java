package com.tempo.internal;

import edu.wpi.first.math.geometry.Pose2d;

import java.util.Objects;
import java.util.function.Supplier;

/**
 * a leg's target chosen as its run starts: robot code's supplier, read once on the robot loop as
 * the route's command starts, after which the leg drives to that value as to any fixed target. Its
 * value is in the field frame the robot drives in, so it is never mirrored; a pose also names the
 * heading the leg arrives at, a point names none.
 */
public final class TargetSupplier {
    private final Supplier<Pose2d> pose;
    private final Supplier<edu.wpi.first.math.geometry.Translation2d> point;

    private TargetSupplier(Supplier<Pose2d> pose,
            Supplier<edu.wpi.first.math.geometry.Translation2d> point) {
        this.pose = pose;
        this.point = point;
    }

    /** a pose: the leg drives to its position and arrives facing its heading. */
    public static TargetSupplier pose(Supplier<Pose2d> pose) {
        return new TargetSupplier(requireSupplier(pose), null);
    }

    /** a point: the leg drives to it with no heading required there. */
    public static TargetSupplier point(Supplier<edu.wpi.first.math.geometry.Translation2d> point) {
        return new TargetSupplier(null, requireSupplier(point));
    }

    private static <T> T requireSupplier(T supplier) {
        return Objects.requireNonNull(supplier, "[Tempo] a target supplier is required; got none");
    }

    /**
     * read the supplier once into {@code out}: x and y in meters and the heading in radians, NaN
     * for a point's heading. Returns null, or the console line saying why the drive to waypoint
     * {@code waypoint} (counting from 1) fails: the supplier answered no target, or threw. Never
     * throws what the supplier threw.
     */
    public String read(double[] out, int waypoint) {
        double x;
        double y;
        double heading = Double.NaN;
        try {
            if (pose != null) {
                Pose2d value = pose.get();
                if (value == null) return empty(waypoint);
                x = value.getX();
                y = value.getY();
                heading = value.getRotation().getRadians();
            } else {
                edu.wpi.first.math.geometry.Translation2d value = point.get();
                if (value == null) return empty(waypoint);
                x = value.getX();
                y = value.getY();
            }
        } catch (RuntimeException failure) {
            // tests/fixtures/api/pointToPoint.json, messages.supplierThrew
            return "[Tempo] the target supplier of waypoint " + waypoint + " threw as its route"
                + " started (" + failure + "); the drive fails";
        }
        if (!Double.isFinite(x) || !Double.isFinite(y)) return empty(waypoint);
        out[0] = x;
        out[1] = y;
        out[2] = heading;
        return null;
    }

    // tests/fixtures/api/pointToPoint.json, messages.supplierEmpty
    private static String empty(int waypoint) {
        return "[Tempo] the target supplier of waypoint " + waypoint + " answered no target as its"
            + " route started; the drive fails";
    }

    /** the supplier this target reads, for an auto's content fingerprint. */
    public Object source() {
        return pose != null ? pose : point;
    }
}
