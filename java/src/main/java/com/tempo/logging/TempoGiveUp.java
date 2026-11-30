package com.tempo.logging;

import edu.wpi.first.math.geometry.Pose2d;

/**
 * one of the route's legs gave up.
 *
 * @param leg the leg, counting from 0
 * @param cause why it gave up
 * @param pose where the robot was, or null when no pose was known
 */
public record TempoGiveUp(int leg, Cause cause, Pose2d pose) {

    /** why a leg gave up. */
    public enum Cause {
        /** the leg's {@code giveUpAfter} time ran out. */
        TIMEOUT("timeout"),
        /** no route to the leg's target exists; the leg was skipped. */
        NO_ROUTE("noRoute"),
        /** the leg's plan did not finish within the planning watchdog; the leg was skipped. */
        PLAN_STUCK("planStuck"),
        /** the stall watchdog ended the leg. */
        STALLED("stalled"),
        /** a terrain crossing the leg named failed or was not driven. */
        CROSSING("crossing");

        private final String text;

        Cause(String text) {
            this.text = text;
        }

        /** the name the {@code GiveUps/Cause} key carries, such as {@code timeout}. */
        @Override
        public String toString() {
            return text;
        }
    }
}
