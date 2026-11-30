package com.tempo;

import com.tempo.config.TestConfigs;
import static com.tempo.testcommands.TestCommands.*;

import com.tempo.internal.CorePose;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertDoesNotThrow;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.tempo.config.RobotFootprint;
import com.tempo.config.TempoConfig;
import java.nio.file.Path;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/**
 * a {@link RouteHandle} reports how its route ran.
 *
 * <p>{@code command()} returns a bare WPILib {@code Command}, whose completion is equally
 * true of a route that drove 0.000 m. The handle carries the facts the command cannot:
 * phase, progress, replans, and which legs were skipped, with no logging consumer installed.
 */
class RouteHandleTest {

    private static final double TICK_S = 0.02;
    // Leg 0's target sits outside a keep-in the robot cannot leave, so that leg has no route.
    private static final CorePose START = new CorePose(6.00, 4.03, 0.0);

    @BeforeEach
    void setUp() {
        Tempo.resetForTesting();
        Tempo.configureForTesting(TestConfigs.exact(
            ReplanSettings.defaults(),
            TrajectoryConstraints.defaults(),
            FollowerGains.defaults(),
            RobotFootprint.circle(0.46)),
            Path.of("../tests/fixtures/planning/fields/rebuilt2026Legacy.toml"));
    }

    @AfterEach
    void cleanup() {
        Tempo.resetForTesting();
    }

    private static void pump(TempoAuto auto, int ticks) {
        double t = 0.0;
        for (int i = 0; i < ticks && !auto.isComplete(t); i++) {
            auto.tick(START, t);
            commands(auto.drainPendingScheduleCommands());
            TempoAuto.Phase phase = auto.phase();
            if (phase == TempoAuto.Phase.PRE_BLOCKING
                    || phase == TempoAuto.Phase.POST_BLOCKING) {
                commands(auto.drainPendingBlockingCommands());
                auto.notifyBlockingDone(t);
            }
            t += TICK_S;
        }
    }

    private static Composer doomedThenReachable() {
        Composer route = Composer.startAt(START).originAlliance(Alliance.BLUE);
        route.to(10.00, 4.03).stayWithin(Region.rectangle(5.50, 3.00, 8.00, 5.00));
        route.to(7.00, 4.03);
        return route;
    }

    /** every getter answers before the route has been scheduled. */
    @Test
    void aHandleIsInertUntilItsRouteRuns() {
        RouteHandle handle = doomedThenReachable().handle();

        assertFalse(handle.started());
        assertEquals(TempoAuto.Phase.NOT_STARTED, handle.phase());
        assertEquals(new TempoAuto.Progress(0, 0, 0.0), handle.progress(0.0));
        assertFalse(handle.wedged());
        assertNull(handle.expectedPose(0.0));
        assertEquals(0, handle.replans());
        assertFalse(handle.replanFailed());
        assertEquals(0, handle.skippedSegments());
        assertEquals(0, handle.skippedSegmentIndices().length);
        assertFalse(handle.droveEveryLeg(), "a route that never ran did not drive every leg");
        assertTrue(handle.toString().contains("not started"), handle.toString());
    }

    /**
     * the route "completes" whether or not a leg was dropped; the handle is what tells a
     * clean run from one that lost a leg on tick 1.
     */
    @Test
    void aHandleReportsTheLegThatHadNoRoute() {
        Composer route = doomedThenReachable();
        RouteHandle handle = route.handle();

        TempoAuto auto = com.tempo.internal.ComposerAccess.newRuntime(route);
        assertTrue(handle.started(), "building the occurrence's runtime is the route running");
        pump(auto, 25);

        assertEquals(1, handle.skippedSegments());
        assertArrayEquals(new int[] {0}, handle.skippedSegmentIndices());
        assertFalse(handle.droveEveryLeg());
        // the route does not stop: it moves on to leg 1 and reports health otherwise, so
        // the skipped-leg count is the only thing that tells the two runs apart.
        assertEquals(1, handle.progress(25 * TICK_S).leg(), "the auto advanced past leg 0");
        assertTrue(handle.toString().contains("skippedLegs=1"), handle.toString());

        auto.close();
        // the answers survive the runtime, which is when robot code reads them.
        assertDoesNotThrow(handle::phase);
        assertEquals(1, handle.skippedSegments(), "the answer must outlive the runtime");
        assertArrayEquals(new int[] {0}, handle.skippedSegmentIndices());
    }

    @Test
    void aHealthyRouteReportsThatItDroveEveryLeg() {
        Composer route = Composer.startAt(START).originAlliance(Alliance.BLUE);
        route.to(7.00, 4.03);
        RouteHandle handle = route.handle();

        TempoAuto auto = com.tempo.internal.ComposerAccess.newRuntime(route);
        pump(auto, 200);

        assertEquals(0, handle.skippedSegments());
        assertFalse(handle.replanFailed());
        assertTrue(handle.droveEveryLeg());
        assertEquals(1, handle.progress(0.0).of(), "one authored leg");
        auto.close();
    }

    /**
     * a route builds a fresh runtime on every initialize, so the handle resolves the current
     * occurrence rather than holding on to the first one and reporting a stale run.
     */
    @Test
    void aHandleFollowsTheCurrentOccurrenceNotTheFirst() {
        Composer route = Composer.startAt(START).originAlliance(Alliance.BLUE);
        route.to(7.00, 4.03);
        RouteHandle handle = route.handle();

        TempoAuto first = com.tempo.internal.ComposerAccess.newRuntime(route);
        pump(first, 200);
        assertTrue(handle.droveEveryLeg());
        first.close();

        // a second occurrence of the same frozen route, not yet ticked.
        TempoAuto second = com.tempo.internal.ComposerAccess.newRuntime(route);
        assertEquals(TempoAuto.Phase.NOT_STARTED, handle.phase(),
            "the handle must report the run in progress, not the one that ended");
        pump(second, 200);
        assertTrue(handle.droveEveryLeg());
        second.close();
    }
}
