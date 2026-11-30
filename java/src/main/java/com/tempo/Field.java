package com.tempo;

import com.tempo.internal.CorePose;
import edu.wpi.first.math.geometry.Pose2d;

import com.tempo.internal.Point2d;

/**
 * the loaded field in one type: dimensions, zone membership, and alliance mirroring,
 * without reaching through {@code Tempo.pack()} and a separate mirroring helper.
 * everything here reads the game pack {@link Tempo#configure} loaded.
 */
public final class Field {

    private Field() {}

    /**
     * field length, from the loaded game pack.
     *
     * @return the field length, in meters
     */
    public static double length() {
        return Tempo.pack().fieldLengthM();
    }

    /**
     * field width, from the loaded game pack.
     *
     * @return the field width, in meters
     */
    public static double width() {
        return Tempo.pack().fieldWidthM();
    }

    /**
     * the mirroring center of the field.
     *
     * @return the pack's mirroring center, in meters
     */
    public static edu.wpi.first.math.geometry.Translation2d center() {
        Point2d c = Tempo.pack().fieldCenter();
        return new edu.wpi.first.math.geometry.Translation2d(c.xM(), c.yM());
    }

    /**
     * whether {@code point} is inside the named zone.
     *
     * @param zoneId the zone's id in the game pack
     * @param point the point to test, in meters, in the field frame
     * @return true when the point is inside the zone
     */
    public static boolean contains(String zoneId, edu.wpi.first.math.geometry.Translation2d point) {
        return contains(zoneId, new Point2d(point.getX(), point.getY()));
    }

    static boolean contains(String zoneId, Point2d point) {
        return Tempo.pack().pointInZone(point, zoneId);
    }

    /**
     * {@code point} mirrored to the other alliance, about the pack's mirroring center.
     *
     * @param point the point to mirror, in meters
     * @return the mirrored point
     */
    public static edu.wpi.first.math.geometry.Translation2d mirror(
            edu.wpi.first.math.geometry.Translation2d point) {
        Point2d flipped = mirror(new Point2d(point.getX(), point.getY()));
        return new edu.wpi.first.math.geometry.Translation2d(flipped.xM(), flipped.yM());
    }

    static Point2d mirror(Point2d point) {
        return Mirroring.flip(point, Tempo.pack().fieldCenter(), Tempo.pack().symmetryCode());
    }

    /**
     * {@code pose} mirrored to the other alliance, about the pack's mirroring center.
     *
     * @param pose the pose to mirror
     * @return the mirrored pose, its heading mirrored with it
     */
    public static Pose2d mirror(Pose2d pose) {
        return mirror(CorePose.of(pose)).toWpi();
    }

    static CorePose mirror(CorePose pose) {
        return Mirroring.flip(pose, Tempo.pack().fieldCenter(), Tempo.pack().symmetryCode());
    }
}
