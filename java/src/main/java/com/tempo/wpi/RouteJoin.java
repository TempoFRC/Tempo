package com.tempo.wpi;

import com.tempo.internal.CorePose;


/**
 * the test a route after an auto's first runs as it starts: whether the robot must drive to
 * the route's start before the route runs. The robot counts as at the start when it is inside
 * the arrival tolerance of the route that just ended, the tolerance that route itself
 * accepted as arriving; with no route before the join, the configured default arrival
 * tolerance. After a route that ended moving into this one, the robot also counts as at the
 * start while it passes through it within that route's moving handover distance. The Python
 * and C++ bindings run the same test.
 */
final class RouteJoin {
    // a gap measured at the tolerance itself still meets.
    private static final double SLACK = 1e-12;

    private RouteJoin() {}

    /**
     * whether the join compares headings at all: whenever the next route's first waypoint
     * names a heading, unless the robot last drove a route that ends on a dynamic heading
     * ({@code previousEndStatic} false). A route whose first waypoint names no heading starts
     * from the heading the robot has, so it is joined by position alone.
     * {@code tests/fixtures/sequencing/routeJoins.json} holds the cases all three bindings
     * read.
     */
    static boolean comparesHeading(boolean previousEndStatic, boolean nextStartFree) {
        return previousEndStatic && !nextStartFree;
    }

    /**
     * true when {@code live} misses {@code start} by more than {@code translationToleranceM},
     * or, with {@code compareHeading} on a holonomic drive, by more than
     * {@code headingToleranceRad} of heading. A {@code differential} drive's connecting
     * drive ends on arriving in position, with its heading along its path, so it cannot
     * correct a heading alone and the heading is not compared. Both poses are in the route's
     * runtime frame. A pose with any component not finite never needs one: there is nothing
     * to plan from.
     */
    static boolean needsConnector(CorePose live, CorePose start, boolean compareHeading,
            boolean differential, double translationToleranceM, double headingToleranceRad) {
        return needsConnector(live, start, compareHeading, differential, translationToleranceM,
            headingToleranceRad, null);
    }

    /**
     * {@link #needsConnector(CorePose, CorePose, boolean, boolean, double, double)} after a
     * route that ended moving into this one: {@code flow} holds the field-frame velocity it
     * left the robot with ({@code flow[0]}, {@code flow[1]}) and its last leg's moving handover
     * distance ({@code flow[3]}), or is null where it ended at rest. Such a robot passes
     * through the start while it stands within that distance of it along its travel and
     * across it: the parts of its offset beyond that distance, along and across, are compared
     * with the translation tolerance as one distance. A travel at rest or not finite compares
     * as no flow. The core makes the same test (its {@code route_join}) as the route before
     * chooses whether to end moving.
     */
    static boolean needsConnector(CorePose live, CorePose start, boolean compareHeading,
            boolean differential, double translationToleranceM, double headingToleranceRad,
            double[] flow) {
        if (!finite(live) || !finite(start)) {
            return false;
        }
        double dx = live.xM() - start.xM();
        double dy = live.yM() - start.yM();
        double distance = Math.hypot(dx, dy);
        if (flow != null) {
            double speed = Math.hypot(flow[0], flow[1]);
            double reach = flow[3];
            if (Double.isFinite(speed) && speed > 0.0 && Double.isFinite(reach)) {
                double along = (dx * flow[0] + dy * flow[1]) / speed;
                double across = (dy * flow[0] - dx * flow[1]) / speed;
                double excused = Math.max(reach, 0.0);
                distance = Math.hypot(Math.max(Math.abs(along) - excused, 0.0),
                    Math.max(Math.abs(across) - excused, 0.0));
            }
        }
        if (distance > translationToleranceM + SLACK) {
            return true;
        }
        if (!compareHeading || differential) {
            return false;
        }
        double error = live.headingRad() - start.headingRad();
        return Math.abs(Math.atan2(Math.sin(error), Math.cos(error)))
            > headingToleranceRad + SLACK;
    }

    private static boolean finite(CorePose pose) {
        return Double.isFinite(pose.xM()) && Double.isFinite(pose.yM())
            && Double.isFinite(pose.headingRad());
    }
}
