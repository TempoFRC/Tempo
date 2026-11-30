package com.tempo;

import com.tempo.config.TestConfigs;
import static com.tempo.testcommands.TestCommands.*;

import static com.tempo.TestPoses.wpiPose;

import com.tempo.internal.CorePose;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.tempo.config.RobotFootprint;
import com.tempo.config.TempoConfig;
import java.nio.file.Path;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/**
 * a start pose inside a {@code .avoid(Region)} plans an escape rather than leaving the leg
 * without a route: start (6.50, 6.60), an avoid circle of radius 1.00 m centred on that
 * exact point, target (9.50, 6.60). Every candidate edge out of the start begins with the
 * robot centre inside the circle, so a planner that required containment from the first
 * edge would isolate the start node and skip the leg.
 *
 * <p>an {@code .avoid(Region)} is a policy keep-out, not matter. Being inside one is an
 * ordinary situation, so the robot drives out of it and it binds again from there.
 */
class StartInsideAvoidTest {

    private static final double TICK_S = 0.02;
    // the avoid circle is centred on the start pose.
    private static final CorePose START = new CorePose(6.50, 6.60, 0.0);
    private static final double CX = 6.50;
    private static final double CY = 6.60;
    private static final double R = 1.00;

    @BeforeEach
    void setUp() {
        Tempo.resetForTesting();
        Tempo.configureForTesting(TestConfigs.exact(
            ReplanSettings.defaults(),
            TrajectoryConstraints.defaults(),
            FollowerGains.defaults(),
            RobotFootprint.rectangle(0.86, 0.90)),
            Path.of("../tests/fixtures/planning/fields/rebuilt2026Legacy.toml"));
    }

    @AfterEach
    void cleanup() {
        Tempo.resetForTesting();
    }

    private static void pump(TempoAuto auto) {
        double t = 0.0;
        for (int i = 0; i < 25 && !auto.isComplete(t); i++) {
            auto.tick(START, t);
            commands(auto.drainPendingScheduleCommands());
            TempoAuto.Phase phase = auto.phase();
            if (phase == TempoAuto.Phase.PRE_BLOCKING || phase == TempoAuto.Phase.POST_BLOCKING) {
                commands(auto.drainPendingBlockingCommands());
                auto.notifyBlockingDone(t);
            }
            t += TICK_S;
        }
    }

    @Test
    void aStartInsideACustomAvoidRegionDrivesOutInsteadOfBrickingTheLeg() {
        TempoAuto auto = Composer.startAt(START)
            .originAlliance(Alliance.BLUE)
            .avoid(Region.circle(CX, CY, R))
            .to(9.50, 6.60)
            .build();

        pump(auto);

        assertEquals(0, auto.skippedSegments(),
            "a start inside a policy keep-out must plan an escape, not skip the leg");
        CorePose[] plan = auto.coordination().plannedPoses(60);
        assertTrue(plan.length > 1, "the leg must have a trajectory to follow");

        // the escape ignores the region until it is out of it, and then the region
        // binds: the sampled plan leaves the circle exactly once.
        boolean left = false;
        for (CorePose p : plan) {
            boolean inside = Math.hypot(p.xM() - CX, p.yM() - CY) < R - 1e-6;
            if (inside && left) {
                throw new AssertionError(
                    "the plan re-entered the avoid region at (" + p.xM() + ", " + p.yM() + ")");
            }
            if (!inside) {
                left = true;
            }
        }
        assertTrue(left, "the plan has to actually leave the region");
        auto.close();
    }

    @Test
    void aGoalInsideACustomAvoidRegionHasNoRoute() {
        TempoAuto auto = Composer.startAt(wpiPose(3.50, 6.60, 0.0))
            .originAlliance(Alliance.BLUE)
            .avoid(Region.circle(CX, CY, R))
            .to(CX, CY)
            .build();

        pump(auto);

        assertEquals(1, auto.skippedSegments(),
            "an authored destination cannot override an explicit avoid region");
        auto.close();
    }

    /**
     * a pack obstacle is matter: a pose inside one is a localization error, and planning
     * out of it would be planning through it, so the leg has no route. The blue hub is a
     * convex hexagon, so the centre of its bounding box lies inside it.
     */
    @Test
    void aStartInsideAPackObstacleStillHasNoRoute() {
        double[] hub = Tempo.pack().elementBounds("hubBlue");
        CorePose inHub = new CorePose(
            (hub[0] + hub[2]) / 2.0, (hub[1] + hub[3]) / 2.0, 0.0);

        TempoAuto auto = Composer.startAt(inHub)
            .originAlliance(Alliance.BLUE)
            .to(1.50, 1.50)
            .build();

        double t = 0.0;
        for (int i = 0; i < 25 && !auto.isComplete(t); i++) {
            auto.tick(inHub, t);
            commands(auto.drainPendingScheduleCommands());
            t += TICK_S;
        }

        assertEquals(1, auto.skippedSegments(),
            "a pose inside a solid field element is a localization error, not a route");
        auto.close();
    }
}
