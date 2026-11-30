package com.tempo;

import edu.wpi.first.math.geometry.Pose2d;

/**
 * a read-only view of the route a {@link Composer} is running, or last ran.
 *
 * <p>{@code Composer.command()} hands back a bare WPILib {@code Command}, which reports
 * only that it finished, and a route that drove nothing finishes the same way. This is the
 * public route to {@link TempoAuto}'s state, so a run that reported DONE on tick one with
 * 0.000 m travelled can be told apart from a clean one without logging setup.
 *
 * <p>get one from {@link Composer#handle()}. It is bound to the route, not to one run:
 * a Composer builds a fresh runtime on every {@code initialize}, and the handle always
 * reports the most recent one. Every getter is safe before the first run (they answer
 * "nothing has happened yet") and after the last one (they answer with the final state),
 * so a dashboard or a unit test can poll it without lifecycle bookkeeping.
 *
 * <pre>{@code
 * Composer route = Composer.startAt(start).to(3.2, 4.0).to(6.5, 1.9);
 * Command auto = route.command();
 * // ... after the auto ...
 * if (route.handle().skippedSegments() > 0) {
 *     DriverStation.reportError("legs " + Arrays.toString(
 *         route.handle().skippedSegmentIndices()) + " had no route", false);
 * }
 * }</pre>
 *
 * <p>{@code TempoAuto} itself stays an internal runtime concept: this exposes its
 * read-only state and none of its controls.
 */
public final class RouteHandle {

    private final Composer route;

    RouteHandle(Composer route) {
        this.route = route;
    }

    /**
     * True once this route has built a runtime, i.e. once it has been scheduled at least once.
     *
     * @return true once the route has built a runtime
     */
    public boolean started() {
        return route.liveRuntime() != null;
    }

    /**
     * where the routine is in its own state machine. {@link TempoAuto.Phase#NOT_STARTED}
     * before the first run.
     *
     * @return the routine's phase
     */
    public TempoAuto.Phase phase() {
        TempoAuto auto = route.liveRuntime();
        return auto == null ? TempoAuto.Phase.NOT_STARTED : auto.phase();
    }

    /**
     * which leg, of how many, and for how long. {@code elapsedS} counts from the start of the
     * auto: the route's own start, or the Setlist's when the route runs inside one. Zeros
     * before the first run; after a run, the last leg it reached.
     *
     * <p>A route that robot code ticks itself, such as a simulation's, takes the time it is
     * ticked with.
     *
     * @param nowS the current time, in seconds, from WPILib's {@code Timer.getTimestamp()}
     * @return the current leg, the leg count and the time since the auto started
     */
    public TempoAuto.Progress progress(double nowS) {
        TempoAuto auto = route.liveRuntime();
        if (auto == null) {
            return new TempoAuto.Progress(0, 0, 0.0);
        }
        TempoAuto.Progress progress = auto.progress(auto.tickTime(nowS));
        // a runtime built ahead of its run has no clock yet
        return Double.isNaN(progress.elapsedS())
            ? new TempoAuto.Progress(progress.leg(), progress.of(), 0.0) : progress;
    }

    /**
     * True if the leg currently driving is commanded to move but is not progressing.
     *
     * @return true while the active leg is commanded to move but not progressing
     */
    public boolean wedged() {
        TempoAuto auto = route.liveRuntime();
        return auto != null && auto.wedged();
    }

    /**
     * the reference pose the active leg's follower is tracking at {@code nowS}: where the
     * robot is <em>expected</em> to be. {@code null} when not driving.
     *
     * <p>A route that robot code ticks itself, such as a simulation's, takes the time it is
     * ticked with.
     *
     * @param nowS the current time, in seconds, from WPILib's {@code Timer.getTimestamp()}
     * @return the reference pose, or {@code null} when not driving
     */
    public Pose2d expectedPose(double nowS) {
        TempoAuto auto = route.liveRuntime();
        return auto == null ? null : auto.expectedPose(auto.tickTime(nowS));
    }

    /**
     * how many replans have installed a new trajectory, across all legs.
     *
     * @return the number of replans installed
     */
    public int replans() {
        TempoAuto auto = route.liveRuntime();
        return auto == null ? 0 : auto.replans();
    }

    /**
     * True once any replan attempt failed outright. Latched for the run.
     *
     * @return true once a replan attempt failed
     */
    public boolean replanFailed() {
        TempoAuto auto = route.liveRuntime();
        return auto != null && auto.replanFailed();
    }

    /**
     * how many legs were dropped because the planner found no route to their target.
     *
     * <p>this is the number that separates "the auto ran" from "the auto ended". A route
     * whose every leg was unplannable finishes exactly like one that drove them all.
     *
     * @return the number of legs dropped for want of a route
     */
    public int skippedSegments() {
        TempoAuto auto = route.liveRuntime();
        return auto == null ? 0 : auto.skippedSegments();
    }

    /**
     * which legs were dropped for want of a route, in drive order (0-based).
     *
     * @return the dropped legs' indices, 0-based
     */
    public int[] skippedSegmentIndices() {
        TempoAuto auto = route.liveRuntime();
        return auto == null ? new int[0] : auto.skippedSegmentIndices();
    }

    /**
     * Whether the route has started and no leg so far was skipped for want of a route.
     * False before the first run, and false for a run that skipped anything. It does not
     * check that the run finished: a run interrupted partway that skipped nothing reads true.
     *
     * <p>A leg can drive and end metres from its target. {@link #arrivedEveryLeg()}
     * checks arrival at each target.
     *
     * @return true if the route has started and no leg so far was skipped
     */
    public boolean droveEveryLeg() {
        TempoAuto auto = route.liveRuntime();
        return auto != null && auto.skippedSegments() == 0
            && auto.phase() != TempoAuto.Phase.NOT_STARTED;
    }

    /**
     * how many legs drove but ended out of tolerance of their target.
     *
     * <p>a leg is held until everything attached to it is done: inside its arrival
     * tolerance of its target, with every authored crossing driven through. A leg
     * only lands here when it ran out of ways to get there: its {@code giveUpAfter}
     * deadline, the wedged-robot watchdog, or the point where it stopped closing on the
     * target at all. This is the number that separates those from a clean run.
     *
     * @return the number of legs that ended out of tolerance
     */
    public int missedSegments() {
        TempoAuto auto = route.liveRuntime();
        return auto == null ? 0 : auto.missedSegments();
    }

    /**
     * which legs ended out of tolerance, in drive order (0-based).
     *
     * @return the missed legs' indices, 0-based
     */
    public int[] missedSegmentIndices() {
        TempoAuto auto = route.liveRuntime();
        return auto == null ? new int[0] : auto.missedSegmentIndices();
    }

    /**
     * the stronger one-line health check: the route has started, no leg so far was skipped,
     * and no leg it drove was a miss ({@link #missedSegments()}). A leg that settled within
     * twice its translation tolerance, or that {@code endWhen} ended, is not a miss. Like
     * {@link #droveEveryLeg()} it does not check that the run finished.
     *
     * <p>{@link #droveEveryLeg()} answers "did it try"; this answers "did it work".
     *
     * @return true if the route has started and no leg so far was skipped or missed
     */
    public boolean arrivedEveryLeg() {
        return droveEveryLeg() && missedSegments() == 0;
    }

    @Override
    public String toString() {
        TempoAuto auto = route.liveRuntime();
        if (auto == null) {
            return "RouteHandle(not started)";
        }
        return "RouteHandle(phase=" + auto.phase()
            + ", skippedLegs=" + auto.skippedSegments()
            + ", missedLegs=" + auto.missedSegments()
            + ", replans=" + auto.replans() + ")";
    }
}
