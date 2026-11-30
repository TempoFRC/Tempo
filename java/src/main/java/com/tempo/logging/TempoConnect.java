package com.tempo.logging;

import edu.wpi.first.math.geometry.Pose2d;

/**
 * a connecting drive: before a Setlist route after the auto's first, the robot stood outside
 * the arrival tolerance of the route's start, so it drove there first.
 *
 * @param step the route the drive connects to, counting the auto's routes from 0 in the order
 *     they run
 * @param from where the robot stood
 * @param to the route's start
 */
public record TempoConnect(int step, Pose2d from, Pose2d to) {}
