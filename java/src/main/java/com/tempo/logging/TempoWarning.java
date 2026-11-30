package com.tempo.logging;

/**
 * a warning the route's runtime printed to the console.
 *
 * @param code what kind of warning it is
 * @param message the console line
 */
public record TempoWarning(Code code, String message) {

    /** what kind of warning a {@link TempoWarning} is. */
    public enum Code {
        /** a leg's accepted narrow-turn exception. */
        NARROW_TURN("narrowTurn"),
        /** a leg held at rest for its plan. */
        PLAN_WAIT("planWait"),
        /** a leg gave up while it held for its plan. */
        LEG_GAVE_UP("legGaveUp"),
        /** a planning worker failed; the auto stops. */
        WORKER_FAULT("workerFault"),
        /** the route's junctions were not worked out in time; every leg plans to a stop. */
        JUNCTIONS("junctions"),
        /** a coast toward a stop was slowed to stay clear of an obstacle. */
        COAST("coast"),
        /** an {@code arrival(through)} corner carries no speed, or a stopping leg misses its arrival. */
        ARRIVAL("arrival"),
        /** the follower holds its path but not its planned speed. */
        SPEED_DEFICIT("speedDeficit"),
        /**
         * a terrain crossing was left out of its leg's plan, left the leg without a route,
         * failed, or was still owed when the leg ended.
         */
        CROSSING_FAILED("crossingFailed"),
        /** the pose getter did not show the route's odometry reset in time. */
        POSE_RESET("poseReset"),
        /** a waypoint's bias was shortened or left out to clear an obstacle. */
        BIAS("bias"),
        /**
         * a replan found no clear way back onto the planned path ahead and drove a new path to the
         * target.
         */
        REJOIN("rejoin");

        private final String text;

        Code(String text) {
            this.text = text;
        }

        /** the name the {@code Warnings/Code} key carries, such as {@code planWait}. */
        @Override
        public String toString() {
            return text;
        }
    }
}
