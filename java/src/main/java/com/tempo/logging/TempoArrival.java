package com.tempo.logging;

/**
 * one of the route's legs ended, and how close it got.
 *
 * @param leg the leg, counting from 0
 * @param reached whether the robot ended within the leg's translation tolerance of its target
 *     with every terrain crossing it named driven. Heading is not part of it. False for a leg an
 *     {@code endWhen} condition ended short of its target, one handed over into the next leg
 *     while moving on a course that passes outside it, and one that stopped closing on its
 *     target and ended within the settle band past its tolerance, which the route counts as
 *     arrived
 * @param translationErrorMeters the robot's distance from the leg's target, meters; for a leg
 *     handed over while moving, which ends up to a loop's travel before or past its target,
 *     the least distance its course passes the target at
 * @param rotationErrorRadians the robot's heading minus the leg's end heading, radians in
 *     (-pi, pi]; NaN for a leg with no end heading
 */
public record TempoArrival(
        int leg, boolean reached, double translationErrorMeters, double rotationErrorRadians) {}
