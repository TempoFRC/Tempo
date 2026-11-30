package com.tempo.logging;

/**
 * a replan one of the route's legs asked for, and how it ended.
 *
 * @param leg the leg, counting from 0
 * @param reason why the leg asked for a new plan
 * @param installed whether the new plan replaced the old one; false when no route was found
 * @param trackingErrorMeters how far the robot was from the planned path when the replan was
 *     asked for, meters; NaN for a replan that drift did not ask for
 */
public record TempoReplan(int leg, Reason reason, boolean installed, double trackingErrorMeters) {

    /** why a leg asked for a new plan. */
    public enum Reason {
        /** the robot was farther from the planned path than the replan threshold. */
        OFF_PATH("offPath"),
        /** the robot was on its path but more than twice the replan threshold behind schedule. */
        BEHIND_SCHEDULE("behindSchedule"),
        /** the pose estimate jumped farther than the robot can move in one loop. */
        RELOCALIZED("relocalized"),
        /** the leg started on a partial route made for speed and asked for its full route. */
        FULL_ROUTE("fullRoute"),
        /** the robot reached a point of a terrain crossing while a plan was being made. */
        CROSSING("crossing");

        private final String text;

        Reason(String text) {
            this.text = text;
        }

        /** the name the {@code Replans/Reason} key carries, such as {@code offPath}. */
        @Override
        public String toString() {
            return text;
        }
    }
}
