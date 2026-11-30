package com.tempo;

import com.tempo.config.TestConfigs;
import static com.tempo.testcommands.TestCommands.*;

import edu.wpi.first.math.geometry.Pose2d;

import com.tempo.internal.CoreSpeeds;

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
 * a leg ends when everything attached to it has done.
 *
 * <p>a trajectory clock running out does not end it. That clock expires anywhere inside the
 * replan tracking-error threshold (~0.7 m for a robot-sized footprint, against a 0.05 m
 * arrival tolerance), so the arrival gate holds the leg open past it until the robot gets
 * there. {@code arriveWithin(...)} moves that finish only <em>sooner</em>. Crossing legs
 * ended on the clock alone report done 1.7 m past their targets coming down off a bump
 * ({@code perLegScope} 1.745 m, {@code crossOnLastLegOfTwo} 1.761 m).
 *
 * <p>these drive the stress rig's own routes against a chassis with momentum: commanded
 * velocity arrives through a first-order lag, so a profile that ends at rest hands back a
 * robot that is still rolling and coasts past the target. The rule lives in the core
 * sequencer and is checked here through the Java wrapper.
 */
class LegEndSemanticsTest {

    private static final double TICK_S = 0.02;
    private static final double TOLERANCE_M = 0.05;
    /** the start pose every crossing route below drives from. */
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

    /**
     * a chassis with momentum. Commanded velocity arrives through a first-order lag (~0.2 s
     * time constant), so the robot is still rolling when a profile that ends at rest runs
     * out; it coasts past the target instead of stopping on it. Heading is held at zero on
     * these routes, so robot-frame speeds are field-frame.
     */
    private static final class Coaster {
        private static final double LAG = 0.10;
        double xM = START.xM();
        double yM = START.yM();
        double vx;
        double vy;

        void step(CoreSpeeds cmd) {
            vx += (cmd.vxMps() - vx) * LAG;
            vy += (cmd.vyMps() - vy) * LAG;
            xM += vx * TICK_S;
            yM += vy * TICK_S;
        }

        CorePose pose() {
            return new CorePose(xM, yM, 0.0);
        }

        double distanceTo(double gx, double gy) {
            return Math.hypot(xM - gx, yM - gy);
        }
    }

    /**
     * Drive the route to completion against a coaster; returns the error to the goal on the
     * loop the last leg ends. The route then slows its last command to rest, which the
     * coaster's lag carries on past that loop.
     */
    private static double driveCoasting(TempoAuto auto, double goalX, double goalY) {
        Coaster robot = new Coaster();
        double t = 0.0;
        double error = Double.NaN;
        for (int i = 0; i < 2000 && !auto.isComplete(t); i++) {
            CoreSpeeds cmd = auto.tick(robot.pose(), t);
            commands(auto.drainPendingScheduleCommands());
            TempoAuto.Phase phase = auto.phase();
            if (phase == TempoAuto.Phase.PRE_BLOCKING || phase == TempoAuto.Phase.POST_BLOCKING) {
                commands(auto.drainPendingBlockingCommands());
                auto.notifyBlockingDone(t);
            }
            if (phase == TempoAuto.Phase.DONE && Double.isNaN(error)) {
                error = robot.distanceTo(goalX, goalY);
            }
            robot.step(cmd);
            t += TICK_S;
        }
        assertTrue(auto.isComplete(t), "the route must end");
        return error;
    }

    /**
     * one leg, (2.60, 5.50) -> (8.00, 5.50), crossing bumpLeft. The rig measured it
     * finishing 1.698 m past its target with
     * {@code maxX = 9.698}; it coasted through and stopped there.
     */
    @Test
    void aLegThatCoastsPastItsTargetDrivesBackAndArrives() {
        Composer route = Composer.startAt(START).originAlliance(Alliance.BLUE);
        route.to(8.00, 5.50).cross(Terrain.named("bumpLeft"));
        RouteHandle handle = route.handle();

        TempoAuto auto = com.tempo.internal.ComposerAccess.newRuntime(route);
        double error = driveCoasting(auto, 8.00, 5.50);

        assertTrue(error < TOLERANCE_M,
            "crossBumpLeft finished " + String.format("%.3f", error) + " m out");
        assertEquals(0, handle.missedSegments(), "a leg that arrived is not a miss");
        assertTrue(handle.arrivedEveryLeg());
        auto.close();
    }

    /**
     * (2.60, 5.50) -> (8.00, 5.50) crossing bumpLeft,
     * then (8.00, 2.50) with no crossing of its own. Every leg holds to its own target, not
     * just the last one.
     */
    @Test
    void everyLegOfThePerLegScopeRouteReachesItsOwnTarget() {
        Composer route = Composer.startAt(START).originAlliance(Alliance.BLUE);
        route.to(8.00, 5.50).cross(Terrain.named("bumpLeft"));
        route.to(8.00, 2.50);
        RouteHandle handle = route.handle();

        TempoAuto auto = com.tempo.internal.ComposerAccess.newRuntime(route);
        double error = driveCoasting(auto, 8.00, 2.50);

        assertTrue(error < TOLERANCE_M,
            "perLegScope finished " + String.format("%.3f", error) + " m from (8.00, 2.50)");
        assertEquals(0, handle.missedSegments(), "neither leg should report a miss");
        auto.close();
    }

    /**
     * (2.60, 5.50) -> (2.60, 7.00) ->
     * (8.00, 5.50) with the crossing on the LAST leg. Measured at 1.761 m out.
     */
    @Test
    void theCrossingOnTheLastLegOfTwoStillArrives() {
        Composer route = Composer.startAt(START).originAlliance(Alliance.BLUE);
        route.to(2.60, 7.00);
        route.to(8.00, 5.50).cross(Terrain.named("bumpLeft"));
        RouteHandle handle = route.handle();

        TempoAuto auto = com.tempo.internal.ComposerAccess.newRuntime(route);
        double error = driveCoasting(auto, 8.00, 5.50);

        assertTrue(error < TOLERANCE_M,
            "crossOnLastLegOfTwo finished " + String.format("%.3f", error) + " m out");
        assertEquals(0, handle.missedSegments(), "neither leg should report a miss");
        auto.close();
    }

    /**
     * a leg the robot tracks cleanly is untouched by the arrival gate. Driven twice (once
     * with the real 0.05 m tolerance, once with a tolerance so wide the gate is trivially
     * satisfied), the two take the same number of ticks, so a perfectly tracked leg pays
     * nothing for the settle watchdog.
     */
    @Test
    void aLegThatTracksItsProfileIsNotHeldOpen() {
        assertEquals(ticksWithTolerance(null), ticksWithTolerance(10.0),
            "a leg that tracks its profile must not pay settle time");
    }

    /** Perfect follower: the robot IS the reference every tick. Returns the tick count. */
    private static int ticksWithTolerance(Double toleranceM) {
        Composer route = Composer.startAt(START).originAlliance(Alliance.BLUE);
        route.to(8.00, 5.50);
        if (toleranceM != null) {
            route.arriveWithin(
                edu.wpi.first.units.Units.Meters.of(toleranceM),
                edu.wpi.first.units.Units.Degrees.of(180.0));
        }
        TempoAuto auto = com.tempo.internal.ComposerAccess.newRuntime(route);
        CorePose pose = START;
        double t = 0.0;
        int ticks = 0;
        for (int i = 0; i < 2000 && !auto.isComplete(t); i++) {
            auto.tick(pose, t);
            commands(auto.drainPendingScheduleCommands());
            TempoAuto.Phase phase = auto.phase();
            if (phase == TempoAuto.Phase.PRE_BLOCKING || phase == TempoAuto.Phase.POST_BLOCKING) {
                commands(auto.drainPendingBlockingCommands());
                auto.notifyBlockingDone(t);
            }
            CorePose expected = auto.coreExpectedPose(t);
            if (expected != null) {
                pose = expected;
            }
            t += TICK_S;
            ticks++;
        }
        assertTrue(auto.isComplete(t), "the route must end");
        auto.close();
        return ticks;
    }
}
