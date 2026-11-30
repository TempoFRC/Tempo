package com.tempo;

import com.tempo.config.TestConfigs;
import static com.tempo.testcommands.TestCommands.*;

import static com.tempo.TestPoses.wpiPose;

import com.tempo.internal.CoreSpeeds;

import com.tempo.internal.CorePose;

import com.tempo.internal.Point2d;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.tempo.config.RobotFootprint;
import com.tempo.config.TempoConfig;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

/**
 * Junction.Smooth carries velocity through the waypoint (the documented {@code
 * velocityFraction * min(maxV)} semantics) instead of stopping and replanning from rest.
 * End-to-end through the real native replanner.
 */
class SmoothJunctionTest {

    private static final String PACK =
            "[meta]\nname=\"J\"\nyear=2026\nversion=1\n\n"
                    + "[field]\nlengthM=16.0\nwidthM=8.0\norigin=\"alwaysBlue\"\nsymmetry=\"none\"\n";

    private static final double VMAX = 4.0;
    private static final double AMAX = 3.0;

    private static TempoConfig config() {
        return TestConfigs.exact(
                ReplanSettings.defaults(),
                new TrajectoryConstraints(VMAX, AMAX, AMAX, 0.0, 0.0),
                FollowerGains.defaults(),
                RobotFootprint.circle(0.3));
    }

    @BeforeEach
    void setUp(@TempDir Path dir) throws IOException {
        Path pack = dir.resolve("junction.toml");
        Files.writeString(pack, PACK);
        Tempo.configureForTesting(config(), pack);
    }

    @AfterEach
    void tearDown() {
        Tempo.resetForTesting();
    }

    /**
     * Drives (1,4) -> (6,4) -> (11,4) and returns {duration, min commanded speed between x=4 and x=8}:
     * the speed low-point bracketing the junction at x=6.
     */
    private static double[] runTwoLegAuto(java.util.function.Consumer<Composer> exitJunction) {
        Composer route =
                Composer.startAt(wpiPose(1.0, 4.0, 0.0))
                        .originAlliance(Alliance.BLUE)
                        .limits(new TrajectoryConstraints(VMAX, AMAX, AMAX, 0.0, 0.0))
                        .to(new Point2d(6.0, 4.0));
        // the junction is authored on the leg it leaves; the next to(...) carries it on
        // as that segment's entry junction.
        exitJunction.accept(route);
        TempoAuto auto = route.to(new Point2d(11.0, 4.0)).build();

        CorePose pose = new CorePose(1.0, 4.0, 0.0);
        double tickS = 0.02;
        double minMidSpeed = Double.MAX_VALUE;
        double t = 0.0;
        try {
            while (t <= 30.0 && !auto.isComplete(t)) {
                CoreSpeeds cmd = auto.tick(pose, t);
                TempoAuto.Phase phase = auto.phase();
                if (phase == TempoAuto.Phase.PRE_BLOCKING || phase == TempoAuto.Phase.POST_BLOCKING) {
                    commands(auto.drainPendingBlockingCommands());
                    auto.notifyBlockingDone(t);
                    continue;
                }
                if (pose.xM() >= 4.0 && pose.xM() <= 8.0) {
                    minMidSpeed = Math.min(minMidSpeed, Math.hypot(cmd.vxMps(), cmd.vyMps()));
                }
                double cos = Math.cos(pose.headingRad());
                double sin = Math.sin(pose.headingRad());
                pose =
                        new CorePose(
                                pose.xM() + (cmd.vxMps() * cos - cmd.vyMps() * sin) * tickS,
                                pose.yM() + (cmd.vxMps() * sin + cmd.vyMps() * cos) * tickS,
                                pose.headingRad() + cmd.omegaRadPs() * tickS);
                t += tickS;
            }
            assertTrue(auto.isComplete(t), "auto never completed");
            assertTrue(
                    Math.abs(pose.xM() - 11.0) < 0.15 && Math.abs(pose.yM() - 4.0) < 0.15,
                    "missed final target: (" + pose.xM() + ", " + pose.yM() + ")");
            return new double[] {t, minMidSpeed};
        } finally {
            auto.cancel();
        }
    }

    @Test
    void smoothJunctionCarriesVelocityThroughWaypoint() {
        double[] r = runTwoLegAuto(c -> c.junction(com.tempo.Junction.smooth(1.0)));
        // smooth(1.0) carries min(maxV) fully through the junction, so the commanded
        // speed stays well clear of rest around x=6.
        assertTrue(
                r[1] > 3.0,
                "speed dropped to " + r[1] + " m/s at the junction - Smooth is behaving like Stop");
        // 10 m with one flow-through junction: near the 3.83 s kinematic optimum,
        // far under the ~5.2 s stop-at-waypoint time.
        assertTrue(r[0] < 4.6, "took " + r[0] + " s - junction stop suspected");
    }

    @Test
    void stopJunctionStillStops() {
        double[] r = runTwoLegAuto(c -> c.arrival(Arrival.STOP));
        assertTrue(
                r[1] < 0.5, "Stop junction should brake to rest at the waypoint, got " + r[1] + " m/s");
    }

    /** lowest commanded speed within 1.5 m of {@code corner} while driving {@code points}. */
    private static double minSpeedNear(Point2d[] points, Point2d corner) {
        return minSpeedNear(points, corner, 1.0);
    }

    /** as above, at an authored flow-through {@code fraction}. */
    private static double minSpeedNear(Point2d[] points, Point2d corner, double fraction) {
        Composer c =
                Composer.startAt(wpiPose(points[0].xM(), points[0].yM(), 0.0))
                        .originAlliance(Alliance.BLUE)
                        .limits(new TrajectoryConstraints(VMAX, AMAX, AMAX, 0.0, 0.0))
                                .junction(com.tempo.Junction.smooth(fraction));
        for (int i = 1; i < points.length; i++) {
            c = c.to(points[i]);
        }
        TempoAuto auto = c.build();
        CorePose pose = new CorePose(points[0].xM(), points[0].yM(), 0.0);
        double tickS = 0.02;
        double lowest = Double.MAX_VALUE;
        double t = 0.0;
        try {
            while (t <= 30.0 && !auto.isComplete(t)) {
                CoreSpeeds cmd = auto.tick(pose, t);
                TempoAuto.Phase phase = auto.phase();
                if (phase == TempoAuto.Phase.PRE_BLOCKING || phase == TempoAuto.Phase.POST_BLOCKING) {
                    commands(auto.drainPendingBlockingCommands());
                    auto.notifyBlockingDone(t);
                    continue;
                }
                if (Math.hypot(pose.xM() - corner.xM(), pose.yM() - corner.yM()) < 1.5) {
                    lowest = Math.min(lowest, Math.hypot(cmd.vxMps(), cmd.vyMps()));
                }
                double cos = Math.cos(pose.headingRad());
                double sin = Math.sin(pose.headingRad());
                pose =
                        new CorePose(
                                pose.xM() + (cmd.vxMps() * cos - cmd.vyMps() * sin) * tickS,
                                pose.yM() + (cmd.vxMps() * sin + cmd.vyMps() * cos) * tickS,
                                pose.headingRad() + cmd.omegaRadPs() * tickS);
                t += tickS;
            }
            assertTrue(auto.isComplete(t), "auto never completed");
            return lowest;
        } finally {
            auto.cancel();
        }
    }

    /**
     * {@code Arrival.through(f)} caps speed at an interior via, not only at the ends of a
     * merged group. Consecutive smooth legs collapse into one spline and one velocity
     * profile, so a junction in the middle of that group is a bare spline knot unless the
     * authored fraction is applied to it as well.
     *
     * <p>the route is a straight line, so the cosine-of-turn term is 1 and the fraction is
     * the only thing that can slow the robot down.
     */
    @Test
    void lowFractionCapsSpeedAtAnInteriorVia() {
        Point2d via = new Point2d(6.0, 4.0);
        Point2d[] straight = {new Point2d(2.0, 4.0), via, new Point2d(10.0, 4.0)};
        double capped = minSpeedNear(straight, via, 0.05);
        double free = minSpeedNear(straight, via, 1.0);
        assertTrue(
                capped < 0.5,
                "through(0.05) on a straight line should crawl through the waypoint, got "
                        + capped + " m/s");
        assertTrue(
                free > 3.0,
                "through(1.0) is still flow-through and must not slow down, got " + free + " m/s");
    }

    @Test
    void rightAngleCornersOnAnArc() {
        // Merged groups drive a curved arc through the corner, so the speed there is
        // centripetal-limited: above rest and below vmax.
        Point2d corner = new Point2d(8.0, 4.0);
        double lowest =
                minSpeedNear(
                        new Point2d[] {new Point2d(2.0, 4.0), corner, new Point2d(8.0, 7.0)}, corner);
        assertTrue(
                lowest > 0.5 && lowest < 3.5,
                "corner speed " + lowest + " m/s; expected a curvature-limited arc "
                        + "(>0.5: not a stop; <3.5: not teleporting the velocity vector)");
    }

    @Test
    void shallowAngleCarriesPartialVelocity() {
        // ~26 degree bend: cos = 0.89 -> carry ~3.6 m/s.
        Point2d corner = new Point2d(8.0, 4.0);
        double lowest =
                minSpeedNear(
                        new Point2d[] {new Point2d(2.0, 4.0), corner, new Point2d(14.0, 7.0)}, corner);
        assertTrue(lowest > 2.0, "shallow bend should flow through, dropped to " + lowest + " m/s");
    }

    @Test
    void smoothRunMergesIntoOneFlowingPlan() {
        // two smooth-joined collinear segments = one via plan: total time near the one-shot
        // optimum, far under stop-at-waypoint.
        double[] r = runTwoLegAuto(c -> c.junction(com.tempo.Junction.smooth(1.0)));
        assertTrue(r[0] < 4.2, "took " + r[0] + "s - not merged into one plan");
        assertTrue(r[1] > 3.5, "slowed mid-plan: " + r[1] + " m/s");
    }

    @Test
    void standardSegmentsMergeAndDriveFromStartOfClosedLoop() {
        // a closed-loop group must leave its start before its arrival gate can finish.
        TempoAuto auto =
                Composer.startAt(wpiPose(4.0, 4.0, 0.0))
                        .originAlliance(Alliance.BLUE)
                        .limits(new TrajectoryConstraints(VMAX, AMAX, AMAX, 0.0, 0.0))
                                .junction(com.tempo.Junction.smooth(1.0))
                                .control(Control.standard())
                        .to(new Point2d(10.0, 4.0))
                        .to(new Point2d(10.0, 7.0))
                        .to(new Point2d(4.0, 7.0))
                        .to(new Point2d(4.0, 4.0))
                        .build();

        CorePose pose = new CorePose(4.0, 4.0, 0.0);
        final double startX = 4.0;
        final double startY = 4.0;
        double tickS = 0.02;
        double t = 0.0;
        double earlySpeed = 0.0;
        double maxDistFromStart = 0.0;
        try {
            while (t <= 30.0 && !auto.isComplete(t)) {
                CoreSpeeds cmd = auto.tick(pose, t);
                TempoAuto.Phase phase = auto.phase();
                if (phase == TempoAuto.Phase.PRE_BLOCKING || phase == TempoAuto.Phase.POST_BLOCKING) {
                    commands(auto.drainPendingBlockingCommands());
                    auto.notifyBlockingDone(t);
                    continue;
                }
                double speed = Math.hypot(cmd.vxMps(), cmd.vyMps());
                if (t <= 0.5) earlySpeed = Math.max(earlySpeed, speed);
                maxDistFromStart =
                        Math.max(maxDistFromStart, Math.hypot(pose.xM() - startX, pose.yM() - startY));
                double cos = Math.cos(pose.headingRad());
                double sin = Math.sin(pose.headingRad());
                pose =
                        new CorePose(
                                pose.xM() + (cmd.vxMps() * cos - cmd.vyMps() * sin) * tickS,
                                pose.yM() + (cmd.vxMps() * sin + cmd.vyMps() * cos) * tickS,
                                pose.headingRad() + cmd.omegaRadPs() * tickS);
                t += tickS;
            }
            assertTrue(
                    earlySpeed > 0.5,
                    "closed loop did not accelerate within 0.5 s: " + earlySpeed + " m/s");
            assertTrue(auto.isComplete(t), "auto never completed");
            // the robot drove the loop, going well away from the start before returning.
            assertTrue(
                    maxDistFromStart > 3.0,
                    "robot never left the start region (max dist " + maxDistFromStart + " m)");
            assertTrue(
                    Math.hypot(pose.xM() - startX, pose.yM() - startY) < 0.40,
                    "did not return to the loop start: (" + pose.xM() + ", " + pose.yM() + ")");
        } finally {
            auto.cancel();
        }
    }

    @Test
    void unmergeableSegmentsKeepPerSegmentBehavior() {
        // a blocking runBefore on segment 2 prevents merging; the command is surfaced via
        // drainPendingBlockingCommands; the robot still reaches (11,4) within 0.15 m.
        Command sentinel = new InstantCommand();
        TempoAuto auto =
                Composer.startAt(wpiPose(1.0, 4.0, 0.0))
                        .originAlliance(Alliance.BLUE)
                        .limits(new TrajectoryConstraints(VMAX, AMAX, AMAX, 0.0, 0.0))
                                .junction(com.tempo.Junction.smooth(1.0))
                        .to(new Point2d(6.0, 4.0))
                        .to(new Point2d(11.0, 4.0))
                                .runBefore(sentinel)
                        .build();
        CorePose pose = new CorePose(1.0, 4.0, 0.0);
        double tickS = 0.02;
        double t = 0.0;
        List<Command> collected = new ArrayList<>();
        try {
            while (t <= 30.0 && !auto.isComplete(t)) {
                auto.tick(pose, t);
                TempoAuto.Phase phase = auto.phase();
                if (phase == TempoAuto.Phase.PRE_BLOCKING || phase == TempoAuto.Phase.POST_BLOCKING) {
                    collected.addAll(commands(auto.drainPendingBlockingCommands()));
                    auto.notifyBlockingDone(t);
                    continue;
                }
                CoreSpeeds cmd = auto.tick(pose, t);
                double cos = Math.cos(pose.headingRad());
                double sin = Math.sin(pose.headingRad());
                pose =
                        new CorePose(
                                pose.xM() + (cmd.vxMps() * cos - cmd.vyMps() * sin) * tickS,
                                pose.yM() + (cmd.vxMps() * sin + cmd.vyMps() * cos) * tickS,
                                pose.headingRad() + cmd.omegaRadPs() * tickS);
                t += tickS;
            }
            assertTrue(auto.isComplete(t), "auto never completed");
            assertTrue(collected.contains(sentinel), "blocking run_before was not surfaced");
            assertTrue(
                    Math.abs(pose.xM() - 11.0) < 0.15 && Math.abs(pose.yM() - 4.0) < 0.15,
                    "missed final target: (" + pose.xM() + ", " + pose.yM() + ")");
        } finally {
            auto.cancel();
        }
    }

    @Test
    void toleranceArrivalDoesNotTerminateMergedGroupAtInteriorVia() {
        // the WPILib adapter calls notifySegmentArrivedByTolerance() whenever the robot is within
        // tolerance of currentSegmentTarget(). Inside a merged Smooth group, currentSegmentTarget()
        // tracks the interior leg's target and the merged arc passes through each via, so that
        // notification is ignored at an interior via: acting on it would splinter the group at the
        // first via, end the driving phase early, and force a hard-vertex replan that brakes to ~0
        // at a 90-degree corner. The merged plan instead survives and carries curvature-limited
        // speed through the corner.
        Point2d corner = new Point2d(8.0, 4.0);
        TempoAuto auto =
                Composer.startAt(wpiPose(2.0, 4.0, 0.0))
                        .originAlliance(Alliance.BLUE)
                        .limits(new TrajectoryConstraints(VMAX, AMAX, AMAX, 0.0, 0.0))
                                .junction(com.tempo.Junction.smooth(1.0))
                        .to(corner)
                        .to(new Point2d(8.0, 7.0))
                        .build();
        CorePose pose = new CorePose(2.0, 4.0, 0.0);
        double tickS = 0.02;
        double t = 0.0;
        double tol = 0.30; // realistic team-configured global tolerance
        double lowestNearCorner = Double.MAX_VALUE;
        try {
            while (t <= 30.0 && !auto.isComplete(t)) {
                CoreSpeeds cmd = auto.tick(pose, t);
                TempoAuto.Phase phase = auto.phase();
                if (phase == TempoAuto.Phase.PRE_BLOCKING || phase == TempoAuto.Phase.POST_BLOCKING) {
                    commands(auto.drainPendingBlockingCommands());
                    auto.notifyBlockingDone(t);
                    continue;
                }
                if (auto.isComplete(t)) {
                    break;
                }
                // Mimic the adapter: check tolerance against the current segment target.
                Point2d target = auto.currentSegmentTarget();
                if (target != null) {
                    double dist = Math.hypot(pose.xM() - target.xM(), pose.yM() - target.yM());
                    if (dist <= tol) {
                        auto.notifySegmentArrivedByTolerance(t);
                    }
                }
                if (Math.hypot(pose.xM() - corner.xM(), pose.yM() - corner.yM()) < 1.5) {
                    lowestNearCorner = Math.min(lowestNearCorner, Math.hypot(cmd.vxMps(), cmd.vyMps()));
                }
                double cos = Math.cos(pose.headingRad());
                double sin = Math.sin(pose.headingRad());
                pose =
                        new CorePose(
                                pose.xM() + (cmd.vxMps() * cos - cmd.vyMps() * sin) * tickS,
                                pose.yM() + (cmd.vxMps() * sin + cmd.vyMps() * cos) * tickS,
                                pose.headingRad() + cmd.omegaRadPs() * tickS);
                t += tickS;
            }
            assertTrue(auto.isComplete(t), "auto never completed");
            // the merged arc survives the adapter's tolerance checks: a splintered group would
            // corner at a vertex and drop to ~0 m/s here.
            assertTrue(
                    lowestNearCorner > 0.5,
                    "corner speed " + lowestNearCorner
                            + " m/s - the tolerance notification splintered the merged group at the interior via");
            // Tolerance-aware arrival still applies at the final target.
            assertTrue(
                    Math.hypot(pose.xM() - 8.0, pose.yM() - 7.0) < 0.35,
                    "missed final target: (" + pose.xM() + ", " + pose.yM() + ")");
        } finally {
            auto.cancel();
        }
    }

    @Test
    void smoothRunDuringFiresAfterViaCrossed() {
        // run_during on segment 2 fires only once the robot is past x > 5.5, i.e. after the
        // via at x=6 has been crossed: the command appears from
        // drainPendingScheduleCommands() after the crossing.
        Command marker = new InstantCommand();
        TempoAuto auto =
                Composer.startAt(wpiPose(1.0, 4.0, 0.0))
                        .originAlliance(Alliance.BLUE)
                        .limits(new TrajectoryConstraints(VMAX, AMAX, AMAX, 0.0, 0.0))
                                .junction(com.tempo.Junction.smooth(1.0))
                        .to(new Point2d(6.0, 4.0))
                        .to(new Point2d(11.0, 4.0))
                                .run(0, 1, marker)
                        .build();
        CorePose pose = new CorePose(1.0, 4.0, 0.0);
        double tickS = 0.02;
        double t = 0.0;
        Double firedAtX = null;
        try {
            while (t <= 30.0 && !auto.isComplete(t)) {
                CoreSpeeds cmd = auto.tick(pose, t);
                TempoAuto.Phase phase = auto.phase();
                if (phase == TempoAuto.Phase.PRE_BLOCKING || phase == TempoAuto.Phase.POST_BLOCKING) {
                    commands(auto.drainPendingBlockingCommands());
                    auto.notifyBlockingDone(t);
                    continue;
                }
                if (auto.isComplete(t)) {
                    break;
                }
                List<Command> scheduled = commands(auto.drainPendingScheduleCommands());
                if (scheduled.contains(marker) && firedAtX == null) {
                    firedAtX = pose.xM();
                }
                double cos = Math.cos(pose.headingRad());
                double sin = Math.sin(pose.headingRad());
                pose =
                        new CorePose(
                                pose.xM() + (cmd.vxMps() * cos - cmd.vyMps() * sin) * tickS,
                                pose.yM() + (cmd.vxMps() * sin + cmd.vyMps() * cos) * tickS,
                                pose.headingRad() + cmd.omegaRadPs() * tickS);
                t += tickS;
            }
            assertTrue(auto.isComplete(t), "auto never completed");
            assertTrue(
                    firedAtX != null,
                    "run_during marker was never fired; check via advancement in tickDriving");
            assertTrue(
                    firedAtX > 5.5,
                    "run_during marker fired too early at x=" + firedAtX + " (expected after via at x=6)");
        } finally {
            auto.cancel();
        }
    }
}
