package com.tempo;

import com.tempo.config.TestConfigs;
import static com.tempo.testcommands.TestCommands.*;

import edu.wpi.first.math.geometry.Pose2d;

import com.tempo.internal.CorePose;

import static org.junit.jupiter.api.Assertions.assertTrue;

import com.tempo.config.RobotFootprint;
import com.tempo.config.TempoConfig;
import java.nio.file.Path;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/**
 * {@code .cross()} scopes to the one leg it is authored on, whatever the length of the
 * route.
 *
 * <p>Consecutive flow-through legs merge into a single planning group, and a merged group
 * is planned from the group-start spec alone. Two consequences are pinned here: a crossing
 * authored on any leg of a merged group applies, not only one authored on the group start;
 * and a crossing leg's plan runs to that leg's own target rather than the group's last
 * target.
 *
 * <p>{@code canMerge} is mirrored on both sides of the FFI.
 */
class CrossingPerLegTest {

    private static final double TICK_S = 0.02;
    private static final CorePose START = new CorePose(2.60, 5.50, 0.0);

    @BeforeEach
    void setUp() {
        Tempo.resetForTesting();
        Tempo.configureForTesting(TestConfigs.exact(
            ReplanSettings.defaults(),
            TrajectoryConstraints.defaults(),
            FollowerGains.defaults(),
            RobotFootprint.circle(0.46)),
            // the v2 test pack is the one that declares [[terrain]].
            Path.of("../tests/fixtures/planning/fields/rebuilt2026Derived.toml"));
    }

    @AfterEach
    void cleanup() {
        Tempo.resetForTesting();
    }

    /** Drive with a perfect follower, collecting every planned pose published on the way. */
    private static java.util.List<CorePose> drive(TempoAuto auto) {
        java.util.List<CorePose> seen = new java.util.ArrayList<>();
        CorePose pose = START;
        double t = 0.0;
        for (int i = 0; i < 1500 && !auto.isComplete(t); i++) {
            auto.tick(pose, t);
            commands(auto.drainPendingScheduleCommands());
            TempoAuto.Phase phase = auto.phase();
            if (phase == TempoAuto.Phase.PRE_BLOCKING || phase == TempoAuto.Phase.POST_BLOCKING) {
                commands(auto.drainPendingBlockingCommands());
                auto.notifyBlockingDone(t);
            }
            java.util.Collections.addAll(seen, auto.plannedPoses(250));
            CorePose expected = auto.coreExpectedPose(t);
            if (expected != null) {
                pose = expected;
            }
            t += TICK_S;
        }
        return seen;
    }

    private static boolean anyInside(java.util.List<CorePose> poses, String terrainId) {
        double[] b = Tempo.pack().elementBounds(terrainId);
        assertTrue(b != null, "pack must declare " + terrainId);
        for (CorePose p : poses) {
            if (p.xM() >= b[0] && p.xM() <= b[2] && p.yM() >= b[1] && p.yM() <= b[3]) {
                return true;
            }
        }
        return false;
    }

    /** the crossing sits on the last leg of two, past the group-start spec the plan reads. */
    @Test
    void aCrossingOnTheSecondLegIsStillCrossed() {
        Composer route = Composer.startAt(START).originAlliance(Alliance.BLUE);
        route.to(2.60, 7.00);
        route.to(7.00, 5.50).cross(Terrain.named("bumpLeft"));

        TempoAuto auto = com.tempo.internal.ComposerAccess.newRuntime(route);
        java.util.List<CorePose> seen = drive(auto);
        auto.close();

        assertTrue(anyInside(seen, "bumpLeft"),
            "leg 1 opted into bumpLeft; no planned pose ever entered it");
    }

    /**
     * the crossing is on the group start, and the plan it shapes ends at leg 1's own
     * target, so it is anchored against the line the robot drives.
     */
    @Test
    void aCrossingLegPlansToItsOwnTarget() {
        Composer route = Composer.startAt(START).originAlliance(Alliance.BLUE);
        route.to(6.60, 5.50).cross(Terrain.named("bumpLeft"));
        route.to(6.60, 3.50);

        TempoAuto auto = com.tempo.internal.ComposerAccess.newRuntime(route);
        auto.tick(START, 0.0);
        Pose2d[] plan = auto.plannedPath();
        auto.close();

        assertTrue(plan.length > 0, "the route planned nothing at all");
        Pose2d end = plan[plan.length - 1];
        double err = Math.hypot(end.getX() - 6.60, end.getY() - 5.50);
        assertTrue(err < 0.10,
            "the crossing leg's plan must end at ITS target (6.60, 5.50), not the merged"
                + " group's; ended at (" + end.getX() + ", " + end.getY() + ")");
    }

    /**
     * the merge is a latency optimization that a route declaring no crossing keeps: two
     * flow-through legs plan as one trajectory running to the last target.
     */
    @Test
    void legsWithoutACrossingStillMerge() {
        Composer route = Composer.startAt(START).originAlliance(Alliance.BLUE);
        route.to(6.60, 5.50);
        route.to(6.60, 3.50);

        TempoAuto auto = com.tempo.internal.ComposerAccess.newRuntime(route);
        auto.tick(START, 0.0);
        Pose2d[] plan = auto.plannedPath();
        auto.close();

        assertTrue(plan.length > 0, "the route planned nothing at all");
        Pose2d end = plan[plan.length - 1];
        double err = Math.hypot(end.getX() - 6.60, end.getY() - 3.50);
        assertTrue(err < 0.10,
            "two hookless smooth legs must still merge into one plan ending at the group's"
                + " last target; ended at (" + end.getX() + ", " + end.getY() + ")");
    }
}
