package com.tempo.logging;

import edu.wpi.first.math.geometry.Pose2d;

/**
 * where {@link TempoLogging#everything(String, TempoLogSink)} writes: one method per kind of
 * value, each given the full key, such as {@code Tempo/Pose}. Calls arrive on the robot
 * loop. A sink for AdvantageKit, NetworkTables, DataLog or SmartDashboard is a few lines; the
 * documentation has one for each.
 */
public interface TempoLogSink {

    /**
     * a pose.
     *
     * @param key the full key, such as {@code Tempo/Pose}
     * @param value the pose, in meters and radians
     */
    void pose(String key, Pose2d value);

    /**
     * a list of poses, such as a path or a zone's outline.
     *
     * @param key the full key, such as {@code Tempo/Path}
     * @param value the poses, in meters and radians
     */
    void poses(String key, Pose2d[] value);

    /**
     * a number, in the unit the key table gives.
     *
     * @param key the full key, such as {@code Tempo/Replans/Count}
     * @param value the number
     */
    void number(String key, double value);

    /**
     * a piece of text.
     *
     * @param key the full key, such as {@code Tempo/Replans/Reason}
     * @param value the text
     */
    void text(String key, String value);

    /**
     * a true or false value.
     *
     * @param key the full key, such as {@code Tempo/Replans/Installed}
     * @param value the value
     */
    void flag(String key, boolean value);
}
