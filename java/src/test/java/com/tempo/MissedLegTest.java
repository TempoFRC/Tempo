package com.tempo;

import com.tempo.config.TestConfigs;
import static com.tempo.testcommands.TestCommands.*;

import edu.wpi.first.math.geometry.Pose2d;

import com.tempo.internal.CorePose;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.tempo.config.RobotFootprint;
import com.tempo.config.TempoConfig;
import java.nio.file.Path;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/**
 * "The leg completed" is a weaker claim than "the robot arrived".
 *
 * <p>three exits take a leg out of DRIVING and none of them is an arrival: the trajectory
 * clock, the leg's own {@code .timeout()}, and the fail-case watchdog giving up on a
 * wedged robot. The tolerance check ({@code arriveWithin}) is an early-out: it can make a
 * leg finish sooner and cannot hold it open, so a leg can report done far from its target:
 * five crossing legs measured between 1.698 m and 4.889 m out against a 0.050 m tolerance.
 *
 * <p>a leg that ended that way says so, through the same {@link RouteHandle} the
 * skipped-leg signal uses, so a run that missed is distinguishable from a clean one.
 */
class MissedLegTest {

    private static final double TICK_S = 0.02;
    private static final CorePose START = new CorePose(6.00, 4.03, 0.0);
    private static final double TARGET_X = 9.00;
    private static final double TARGET_Y = 4.03;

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

    private static Composer oneLeg() {
        Composer route = Composer.startAt(START).originAlliance(Alliance.BLUE);
        route.to(TARGET_X, TARGET_Y);
        return route;
    }

    /** tick with a perfect follower, or with a robot that never moves. */
    private static void pump(TempoAuto auto, boolean follow, int ticks) {
        CorePose pose = START;
        double t = 0.0;
        for (int i = 0; i < ticks && !auto.isComplete(t); i++) {
            auto.tick(pose, t);
            commands(auto.drainPendingScheduleCommands());
            TempoAuto.Phase phase = auto.phase();
            if (phase == TempoAuto.Phase.PRE_BLOCKING || phase == TempoAuto.Phase.POST_BLOCKING) {
                commands(auto.drainPendingBlockingCommands());
                auto.notifyBlockingDone(t);
            }
            if (follow) {
                CorePose expected = auto.coreExpectedPose(t);
                if (expected != null) {
                    pose = expected;
                }
            }
            t += TICK_S;
        }
    }

    /**
     * a robot pinned 3 m from its target, abandoned by the same watchdog
     * {@code com.tempo.wpi.RouteCommand} runs for a wedged robot. The route ends either way; only the
     * handle tells the two apart.
     */
    @Test
    void aLegAbandonedFarFromItsTargetSaysSo() {
        Composer route = oneLeg();
        RouteHandle handle = route.handle();

        TempoAuto auto = com.tempo.internal.ComposerAccess.newRuntime(route);
        pump(auto, false, 100);
        assertTrue(auto.wedged(), "a robot that never moved is wedged");
        // what com.tempo.wpi.RouteCommand's failure watchdog does on a stall.
        auto.coordination().notifySegmentFailed(100 * TICK_S);
        pump(auto, false, 50);

        assertEquals(1, handle.missedSegments());
        assertArrayEquals(new int[] {0}, handle.missedSegmentIndices());
        assertFalse(handle.arrivedEveryLeg(), "3 m short is not an arrival");
        // the other half of the surface is unaffected: the leg ran, and missed.
        assertEquals(0, handle.skippedSegments());
        assertTrue(handle.droveEveryLeg(), "every authored leg had a route");
        assertTrue(handle.toString().contains("missedLegs=1"), handle.toString());

        auto.close();
        // Asked after the auto, which is when a team asks it.
        assertEquals(1, handle.missedSegments(), "the answer must outlive the runtime");
        assertArrayEquals(new int[] {0}, handle.missedSegmentIndices());
    }

    /** a leg that arrives reports no miss. */
    @Test
    void aLegThatArrivesReportsNothing() {
        Composer route = oneLeg();
        RouteHandle handle = route.handle();

        TempoAuto auto = com.tempo.internal.ComposerAccess.newRuntime(route);
        pump(auto, true, 600);

        assertEquals(0, handle.missedSegments(),
            "a leg driven to its target must not be reported missed");
        assertTrue(handle.arrivedEveryLeg());
        auto.close();
    }

    /** nothing has happened yet, so nothing is claimed either way. */
    @org.junit.jupiter.api.Test
    void aHandleIsInertUntilItsRouteRuns() {
        RouteHandle handle = oneLeg().handle();
        assertEquals(0, handle.missedSegments());
        assertEquals(0, handle.missedSegmentIndices().length);
        assertFalse(handle.arrivedEveryLeg(), "a route that never ran did not arrive anywhere");
    }
}
