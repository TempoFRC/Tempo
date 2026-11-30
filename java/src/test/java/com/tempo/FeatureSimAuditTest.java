package com.tempo;

import com.tempo.config.TestConfigs;
import static com.tempo.testcommands.TestCommands.*;

import edu.wpi.first.math.kinematics.ChassisSpeeds;

import edu.wpi.first.math.geometry.Rotation2d;

import edu.wpi.first.math.geometry.Pose2d;

import com.tempo.internal.Point2d;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.tempo.config.RobotFootprint;
import com.tempo.config.TempoConfig;
import com.tempo.internal.AutoCoordination;
import com.tempo.internal.ComposerAccess;
import com.tempo.internal.TestPlanGate;
import com.tempo.sim.Realism;
import com.tempo.sim.SimAssert;
import com.tempo.sim.SimRun;
import edu.wpi.first.units.Units;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.IdentityHashMap;
import java.util.List;
import java.util.Map;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Nested;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

/**
 * Exercises every authoring method and runtime query in simulation using the shared
 * core physics integrator. The conformance fixtures check the core sequencer's
 * output; these tests check that the simulated behavior matches the API docs.
 */
class FeatureSimAuditTest {

    private static final double TICK_S = 0.02;

    @AfterEach
    void tearDown() {
        Tempo.resetForTesting();
    }

    // shared drivers

    private static void configureRebuilt() {
        Tempo.resetForTesting();
        Tempo.configureForTesting(TestConfigs.exact(
            ReplanSettings.defaults(), TrajectoryConstraints.defaults(),
            FollowerGains.defaults(), RobotFootprint.circle(0.46)),
            Path.of("../tests/fixtures/planning/fields/rebuilt2026Legacy.toml"));
    }

    private record Fired(double timeS, String label, TempoAuto.Phase phase) {}

    private record Drive(
        List<SimRun.Frame> frames,
        List<Fired> fired,
        Pose2d finalPose,
        double durationS,
        TempoAuto.Progress lastProgress,
        int replans,
        boolean sawPlannedPath,
        boolean sawExpectedPose,
        boolean sawPlannedAhead) {}

    /** SimRun's loop with command/introspection recording (perfect physics). */
    private static Drive drive(Composer route, Map<Command, String> labels) {
        return drive(route, labels, false);
    }

    /**
     * {@link #drive(Composer, Map)}, landing each plan a worker makes before the tick after the
     * one that asked for it when {@code landEachPlan}: the plans wait in the core's test gate and
     * are released, and waited for, after each tick. A look-ahead plan then shows in the readers
     * on that next tick, however busy the workers are; the commands are the same either way.
     */
    private static Drive drive(Composer route, Map<Command, String> labels,
            boolean landEachPlan) {
        TempoAuto auto = ComposerAccess.newRuntime(route);
        AutoCoordination coordination = auto.coordination();
        double tol = Tempo.config().defaultTranslationToleranceM();
        List<SimRun.Frame> frames = new ArrayList<>();
        List<Fired> fired = new ArrayList<>();
        Pose2d pose = coordination.runtimeStartPose().toWpi();
        TempoAuto.Progress lastProgress = null;
        boolean sawPlannedPath = false;
        boolean sawExpected = false;
        boolean sawAhead = false;
        double t = 0.0;
        if (landEachPlan) {
            TestPlanGate.close();
        }
        try {
            while (t <= 30.0 && !auto.isComplete(t)) {
                ChassisSpeeds cmd = auto.tick(pose, t);
                TempoAuto.Phase phase = auto.phase();
                if (phase == TempoAuto.Phase.PRE_BLOCKING
                        || phase == TempoAuto.Phase.POST_BLOCKING) {
                    for (Command c : commands(coordination.drainPendingBlockingCommands())) {
                        fired.add(new Fired(t, labels.getOrDefault(c, "?"), phase));
                    }
                    coordination.notifyBlockingDone(t);
                } else if (phase == TempoAuto.Phase.DRIVING) {
                    Point2d target = coordination.currentSegmentTarget();
                    Double legTol = coordination.currentTranslationToleranceM();
                    double segTol = legTol != null ? legTol : tol;
                    if (target != null && Math.hypot(pose.getX() - target.xM(),
                            pose.getY() - target.yM()) <= segTol) {
                        coordination.notifySegmentArrivedByTolerance(t);
                    }
                    sawPlannedPath |= coordination.plannedPoses(50).length > 0;
                    sawExpected |= auto.expectedPose(t) != null;
                    sawAhead |= coordination.plannedPosesAhead(10).length > 0;
                }
                for (Command c : commands(coordination.drainPendingScheduleCommands())) {
                    fired.add(new Fired(t, labels.getOrDefault(c, "?"), auto.phase()));
                }
                lastProgress = auto.progress(t);
                if (landEachPlan && TestPlanGate.held() > 0) {
                    assertTrue(TestPlanGate.release(), "a held plan did not land");
                    TestPlanGate.close();
                }
                frames.add(new SimRun.Frame(t, pose, cmd, 0.0));
                double cos = Math.cos(pose.getRotation().getRadians());
                double sin = Math.sin(pose.getRotation().getRadians());
                pose = new Pose2d(pose.getX() + (cmd.vxMetersPerSecond * cos - cmd.vyMetersPerSecond * sin) * TICK_S, pose.getY() + (cmd.vxMetersPerSecond * sin + cmd.vyMetersPerSecond * cos) * TICK_S, new Rotation2d(pose.getRotation().getRadians() + cmd.omegaRadiansPerSecond * TICK_S));
                t += TICK_S;
            }
            return new Drive(frames, fired, pose, t, lastProgress, auto.replans(),
                sawPlannedPath, sawExpected, sawAhead);
        } finally {
            if (landEachPlan) {
                TestPlanGate.remove();
            }
            auto.close();
        }
    }

    private static Drive drive(Composer route) {
        return drive(route, new IdentityHashMap<>());
    }

    private static Command label(Map<Command, String> labels, String name) {
        Command c = Commands.none();
        labels.put(c, name);
        return c;
    }

    private static double speedOf(SimRun.Frame f) {
        return Math.hypot(f.command().vxMetersPerSecond, f.command().vyMetersPerSecond);
    }

    private static double firedAt(Drive d, String name) {
        return d.fired().stream().filter(f -> f.label().equals(name))
            .mapToDouble(Fired::timeS).findFirst().orElse(Double.NaN);
    }

    // movement, targets, headings

    @Test
    void toDrivesToTheTarget() {
        configureRebuilt();
        SimAssert.that(Composer.startAt(new Pose2d(1.5, 6.5, new Rotation2d(0)))
                .originAlliance(Alliance.BLUE).to(2.5, 4.0))
            .endsWithin(Units.Meters.of(0.15))
            .finishesWithin(Units.Seconds.of(10))
            .check();
    }

    @Test
    void toTargetTypeOverloadsAgree() {
        configureRebuilt();
        Pose2d f1 = SimRun.of(Composer.startAt(new Pose2d(1.5, 6.5, new Rotation2d(0)))
            .originAlliance(Alliance.BLUE).to(2.5, 4.0)).go().finalPose();
        Pose2d f2 = SimRun.of(Composer.startAt(new Pose2d(1.5, 6.5, new Rotation2d(0)))
            .originAlliance(Alliance.BLUE)
            .to(new edu.wpi.first.math.geometry.Translation2d(2.5, 4.0))).go().finalPose();
        Pose2d f3 = SimRun.of(Composer.startAt(
                new Pose2d(1.5, 6.5,
                    edu.wpi.first.math.geometry.Rotation2d.kZero))
            .originAlliance(Alliance.BLUE).to(2.5, 4.0)).go().finalPose();
        assertEquals(f1.getX(), f2.getX(), 1e-9);
        assertEquals(f1.getY(), f2.getY(), 1e-9);
        assertEquals(f1.getX(), f3.getX(), 1e-9);
    }

    @Test
    void toWithHeadingEndsAtThatHeading() {
        configureRebuilt();
        Pose2d end = SimRun.of(Composer.startAt(new Pose2d(1.5, 6.5, new Rotation2d(0)))
            .originAlliance(Alliance.BLUE)
            .to(2.5, 4.0, Angles.deg(90))).go().finalPose();
        assertEquals(Math.PI / 2, end.getRotation().getRadians(), 0.15);
    }

    @Test
    void angleWaypointHeadingEndsAtThatHeading() {
        configureRebuilt();
        Pose2d end = SimRun.of(Composer.startAt(new Pose2d(1.5, 6.5, new Rotation2d(0)))
            .originAlliance(Alliance.BLUE)
            .to(2.5, 4.0, new edu.wpi.first.math.geometry.Rotation2d(Units.Degrees.of(-90)))).go().finalPose();
        assertEquals(-Math.PI / 2, end.getRotation().getRadians(), 0.15);
    }

    @Test
    void aimTargetPointEndsAimedAtIt() {
        configureRebuilt();
        Pose2d end = SimRun.of(Composer.startAt(new Pose2d(1.5, 6.5, new Rotation2d(0)))
            .originAlliance(Alliance.BLUE)
            .to(2.5, 4.0)
            .aimTarget(new edu.wpi.first.math.geometry.Translation2d(6.0, 4.0)))
            .go().finalPose();
        double want = Math.atan2(4.0 - end.getY(), 6.0 - end.getX());
        assertEquals(want, end.getRotation().getRadians(), 0.15);
    }

    @Test
    void aimTargetHeadingSupplierFollowsTheLiveHeading() {
        configureRebuilt();
        Pose2d end = SimRun.of(Composer.startAt(new Pose2d(1.5, 6.5, new Rotation2d(0)))
            .originAlliance(Alliance.BLUE)
            .to(2.5, 4.0)
            .aimTarget(() -> edu.wpi.first.math.geometry.Rotation2d.fromDegrees(45)))
            .go().finalPose();
        assertEquals(Math.PI / 4, end.getRotation().getRadians(), 0.15);
    }

    @Test
    void aimFromFractionArmsOnlyPastThatProgress() {
        configureRebuilt();
        Drive d = drive(Composer.startAt(new Pose2d(1.5, 6.5, new Rotation2d(0)))
            .originAlliance(Alliance.BLUE)
            .to(2.5, 2.5).aimTarget(
                0.6, new edu.wpi.first.math.geometry.Translation2d(6.0, 6.0)));
        // the aim arms at 0.6, so the heading holds through every frame below it; the
        // run's first movement is at 0.646, spatial progress trailing the straight-line
        // measure here. By the end it aims at the target point.
        double total = Math.hypot(2.5 - 1.5, 2.5 - 6.5);
        for (SimRun.Frame f : d.frames()) {
            double progress = Math.hypot(f.pose().getX() - 1.5, f.pose().getY() - 6.5) / total;
            if (progress < 0.6) {
                assertEquals(0.0, f.pose().getRotation().getRadians(), 0.05,
                    "heading moved before the arming fraction, at progress " + progress);
            }
        }
        double want = Math.atan2(6.0 - d.finalPose().getY(), 6.0 - d.finalPose().getX());
        assertEquals(want, d.finalPose().getRotation().getRadians(), 0.2);
    }

    @Test
    void aimTurnRateCapReachesTheTargetHeading() {
        configureRebuilt();
        // the aim starts while the plan steers, so the reference slews from the
        // planned heading at the cap: 170 degrees at 180 deg/s takes under a second
        // of a leg that drives for longer. Check that it reaches the requested heading.
        Drive d = drive(Composer.startAt(new Pose2d(1.5, 6.5, new Rotation2d(0)))
            .originAlliance(Alliance.BLUE)
            .to(2.5, 2.5).aimTarget(Condition.always(),
                () -> edu.wpi.first.math.geometry.Rotation2d.fromDegrees(170),
                Units.DegreesPerSecond.of(180)));
        assertEquals(Math.toRadians(170), d.finalPose().getRotation().getRadians(), 0.2);
    }

    @Test
    void facingTravelTracksTheDirectionOfMotion() {
        configureRebuilt();
        Drive d = drive(Composer.startAt(new Pose2d(1.5, 6.5, new Rotation2d(0)))
            .originAlliance(Alliance.BLUE)
            .to(2.5, 2.5).facingTravel());
        // the leg departs 1.33 rad off its travel direction and makes that
        // turn while it accelerates, so the heading lags travel until the
        // turn ends: 0.41 rad at 0.5 s, 0.20 rad at 0.6 s, under 1e-3 rad
        // from 0.8 s. The departure transient is that turn; the promise is
        // the tracking after it.
        int checked = 0;
        for (SimRun.Frame f : d.frames()) {
            if (f.timeS() >= 0.65 && speedOf(f) > 0.5) {
                // Field-frame velocity direction vs heading.
                double cos = Math.cos(f.pose().getRotation().getRadians());
                double sin = Math.sin(f.pose().getRotation().getRadians());
                double vxF = f.command().vxMetersPerSecond * cos - f.command().vyMetersPerSecond * sin;
                double vyF = f.command().vxMetersPerSecond * sin + f.command().vyMetersPerSecond * cos;
                double travel = Math.atan2(vyF, vxF);
                double err = Math.abs(Math.atan2(
                    Math.sin(travel - f.pose().getRotation().getRadians()),
                    Math.cos(travel - f.pose().getRotation().getRadians())));
                assertTrue(err < 0.3, "heading strays from travel by " + err
                    + " at t=" + f.timeS());
                checked++;
            }
        }
        assertTrue(checked > 10, "route never reached checkable speed");
    }

    @Test
    void aLegWithoutRotationRequestsKeepsTheStartHeading() {
        configureRebuilt();
        Drive d = drive(Composer.startAt(new Pose2d(1.5, 6.5, new Rotation2d(0)))
            .originAlliance(Alliance.BLUE)
            .to(2.5, 2.5));
        for (SimRun.Frame f : d.frames()) {
            assertEquals(0.0, f.pose().getRotation().getRadians(), 0.05, "heading drifted");
        }
    }

    // speed, limits, junctions, curves

    @Test
    void speedPresetsOrderDurations() {
        configureRebuilt();
        double full = SimRun.of(Composer.startAt(new Pose2d(1.5, 6.5, new Rotation2d(0)))
            .originAlliance(Alliance.BLUE).speed(Speed.FULL).to(2.5, 2.5)).go().duration();
        double half = SimRun.of(Composer.startAt(new Pose2d(1.5, 6.5, new Rotation2d(0)))
            .originAlliance(Alliance.BLUE).speed(Speed.HALF).to(2.5, 2.5)).go().duration();
        assertTrue(full < half, "FULL " + full + " !< HALF " + half);
    }

    @Test
    void limitsCapTheCommandedSpeed() {
        configureRebuilt();
        Drive d = drive(Composer.startAt(new Pose2d(1.5, 6.5, new Rotation2d(0)))
            .originAlliance(Alliance.BLUE)
            .limits(new TrajectoryConstraints(1.0, 2.0, 3.0, 0, 0))
            .to(2.5, 2.5));
        double maxSpeed = d.frames().stream().mapToDouble(FeatureSimAuditTest::speedOf)
            .max().orElse(0);
        assertTrue(maxSpeed <= 1.15, "commanded " + maxSpeed + " over a 1.0 limit");
    }

    @Test
    void arrivalStopHaltsAtTheWaypointAndThroughCarriesSpeed() {
        configureRebuilt();
        // straight two-leg line so mid-waypoint speed is meaningful.
        java.util.function.Function<Arrival, Double> midSpeed = arrival -> {
            Composer c = Composer.startAt(new Pose2d(1.5, 6.5, new Rotation2d(0)))
                .originAlliance(Alliance.BLUE);
            c.to(1.5, 4.5).arrival(arrival);
            c.to(1.5, 2.5);
            Drive d = drive(c);
            double min = Double.MAX_VALUE;
            for (SimRun.Frame f : d.frames()) {
                if (Math.abs(f.pose().getY() - 4.5) < 0.35) {
                    min = Math.min(min, speedOf(f));
                }
            }
            return min;
        };
        double stopSpeed = midSpeed.apply(Arrival.STOP);
        double throughSpeed = midSpeed.apply(Arrival.through(0.9));
        assertTrue(stopSpeed < 0.4, "STOP mid-waypoint speed " + stopSpeed);
        assertTrue(throughSpeed > stopSpeed + 0.5,
            "through(0.9) " + throughSpeed + " vs STOP " + stopSpeed);
    }

    @Test
    void arrivalPauseDwellsAtTheWaypoint() {
        configureRebuilt();
        Composer c = Composer.startAt(new Pose2d(1.5, 6.5, new Rotation2d(0)))
            .originAlliance(Alliance.BLUE);
        c.to(1.5, 4.5).arrival(Arrival.pause(Units.Seconds.of(0.4)));
        c.to(1.5, 2.5);
        Drive d = drive(c);
        double stopped = d.frames().stream()
            .filter(f -> Math.abs(f.pose().getY() - 4.5) < 0.3 && speedOf(f) < 0.05)
            .count() * TICK_S;
        assertTrue(stopped >= 0.35, "dwell " + stopped + "s for a 0.4s pause");
    }

    @Test
    void curveStylesBothCompleteAndShapeTheRouteDifferently() {
        configureRebuilt();
        // a leg that pathfinds around obstacles, so the spline has interior
        // corners for the styles to shape differently.
        java.util.function.Function<CurveStyle, Drive> run = style -> {
            Composer c = Composer.startAt(new Pose2d(1.5, 6.5, new Rotation2d(0)))
                .originAlliance(Alliance.BLUE).curve(style)
                // force a detour so the spline has interior corners.
                .avoid(Region.circle(2.2, 4.5, 0.5));
            c.to(2.5, 2.5);
            return drive(c);
        };
        Drive straight = run.apply(CurveStyle.STRAIGHT);
        Drive smooth = run.apply(CurveStyle.SMOOTH);
        assertEquals(2.5, straight.finalPose().getY(), 0.25, "STRAIGHT never arrived");
        assertEquals(2.5, smooth.finalPose().getY(), 0.25, "SMOOTH never arrived");
        int n = Math.min(straight.frames().size(), smooth.frames().size());
        double maxGap = 0;
        for (int i = 0; i < n; i++) {
            maxGap = Math.max(maxGap, Math.hypot(
                straight.frames().get(i).pose().getX() - smooth.frames().get(i).pose().getX(),
                straight.frames().get(i).pose().getY() - smooth.frames().get(i).pose().getY()));
        }
        assertTrue(maxGap > 0.03, "curve styles produced identical motion");
    }

    @Test
    void defaultJunctionsFlowThroughAMergedGroupWithoutStopping() {
        configureRebuilt();
        Composer c = Composer.startAt(new Pose2d(1.5, 6.5, new Rotation2d(0)))
            .originAlliance(Alliance.BLUE);
        c.to(1.5, 4.5);
        c.to(1.5, 2.5);
        Drive d = drive(c);
        double minMid = d.frames().stream()
            .filter(f -> Math.abs(f.pose().getY() - 4.5) < 0.3)
            .mapToDouble(FeatureSimAuditTest::speedOf).min().orElse(0);
        assertTrue(minMid > 0.5, "flow-through junction dipped to " + minMid);
    }

    // commands and triggers

    @Test
    void runBeforeDuringAfterFireInPhaseOrder() {
        configureRebuilt();
        Map<Command, String> labels = new IdentityHashMap<>();
        Composer c = Composer.startAt(new Pose2d(1.5, 6.5, new Rotation2d(0)))
            .originAlliance(Alliance.BLUE);
        c.to(2.5, 4.0)
            .runBefore(label(labels, "before"))
            .run(0, 1, label(labels, "during"))
            .runAfter(label(labels, "after"));
        Drive d = drive(c, labels);
        double tBefore = firedAt(d, "before");
        double tDuring = firedAt(d, "during");
        double tAfter = firedAt(d, "after");
        assertFalse(Double.isNaN(tBefore) || Double.isNaN(tDuring) || Double.isNaN(tAfter),
            "a hook never fired: " + d.fired());
        assertTrue(tBefore <= tDuring && tDuring < tAfter,
            "phase order violated: " + d.fired());
        assertTrue(tAfter > d.durationS() - 5.0, "runAfter fired long before the end");
    }

    @Test
    void runProgressFiresNearTheFraction() {
        configureRebuilt();
        Map<Command, String> labels = new IdentityHashMap<>();
        Composer c = Composer.startAt(new Pose2d(1.5, 6.5, new Rotation2d(0)))
            .originAlliance(Alliance.BLUE);
        c.to(2.5, 2.5).run(Condition.progress(0.5), label(labels, "half"));
        Drive d = drive(c, labels);
        double at = firedAt(d, "half");
        assertFalse(Double.isNaN(at), "progress trigger never fired");
        // the robot's progress along the leg at the tick the trigger fired.
        SimRun.Frame frame = d.frames().get((int) Math.round(at / TICK_S));
        double total = Math.hypot(2.5 - 1.5, 2.5 - 6.5);
        double progress = Math.hypot(frame.pose().getX() - 1.5, frame.pose().getY() - 6.5) / total;
        assertEquals(0.5, progress, 0.15, "fired at progress " + progress);
    }

    @Test
    void runEnteredExitedAndPassedFireInSpatialOrderOnTheLane() {
        configureRebuilt();
        Map<Command, String> labels = new IdentityHashMap<>();
        Composer c = Composer.startAt(new Pose2d(2.0, 7.5, new Rotation2d(0)))
            .originAlliance(Alliance.BLUE);
        c.to(12.0, 7.5)
            .run(Condition.entered("neutralZone"), label(labels, "in"))
            .run(Condition.exited("neutralZone"), label(labels, "out"))
            .run(Condition.passed("hubBlue"), label(labels, "past"));
        Drive d = drive(c, labels);
        double in = firedAt(d, "in");
        double out = firedAt(d, "out");
        double past = firedAt(d, "past");
        assertFalse(Double.isNaN(in) || Double.isNaN(out) || Double.isNaN(past),
            "a zone trigger never fired: " + d.fired());
        // the lane runs east along y=7.5: the hub's projection onto it precedes the
        // neutral zone's west edge, which precedes its east edge.
        assertTrue(past < in, "passed(hubBlue) at " + past + ", entered at " + in);
        assertTrue(in < out, "entered at " + in + ", exited at " + out);
        assertTrue(past > 0, "passed(hubBlue) at t=0");
    }

    @Test
    void runWhenAndMatchTimeFireOnTheirClocks() {
        configureRebuilt();
        Map<Command, String> labels = new IdentityHashMap<>();
        boolean[] flag = {false};
        Composer c = Composer.startAt(new Pose2d(1.5, 6.5, new Rotation2d(0)))
            .originAlliance(Alliance.BLUE);
        c.to(2.5, 2.5)
            .run(Condition.when(() -> flag[0]), label(labels, "flag"))
            .run(Condition.matchTime(Units.Seconds.of(0.5)), label(labels, "clock"));
        // Flip the flag from a runDuring side effect at a known time instead of
        // wall clock: flip after 0.8s using the drive loop's timeline.
        TempoAuto auto = ComposerAccess.newRuntime(c);
        AutoCoordination coordination = auto.coordination();
        List<Fired> fired = new ArrayList<>();
        Pose2d pose = coordination.runtimeStartPose().toWpi();
        double t = 0.0;
        try {
            while (t <= 20.0 && !auto.isComplete(t)) {
                flag[0] = t >= 0.8;
                ChassisSpeeds cmd = auto.tick(pose, t);
                TempoAuto.Phase phase = auto.phase();
                if (phase == TempoAuto.Phase.PRE_BLOCKING
                        || phase == TempoAuto.Phase.POST_BLOCKING) {
                    commands(coordination.drainPendingBlockingCommands());
                    coordination.notifyBlockingDone(t);
                }
                for (Command cc : commands(coordination.drainPendingScheduleCommands())) {
                    fired.add(new Fired(t, labels.getOrDefault(cc, "?"), phase));
                }
                double cos = Math.cos(pose.getRotation().getRadians());
                double sin = Math.sin(pose.getRotation().getRadians());
                pose = new Pose2d(pose.getX() + (cmd.vxMetersPerSecond * cos - cmd.vyMetersPerSecond * sin) * TICK_S, pose.getY() + (cmd.vxMetersPerSecond * sin + cmd.vyMetersPerSecond * cos) * TICK_S, new Rotation2d(pose.getRotation().getRadians() + cmd.omegaRadiansPerSecond * TICK_S));
                t += TICK_S;
            }
        } finally {
            auto.close();
        }
        double flagAt = fired.stream().filter(f -> f.label().equals("flag"))
            .mapToDouble(Fired::timeS).findFirst().orElse(Double.NaN);
        double clockAt = fired.stream().filter(f -> f.label().equals("clock"))
            .mapToDouble(Fired::timeS).findFirst().orElse(Double.NaN);
        assertEquals(0.8, flagAt, 0.1, "when() fired at " + flagAt);
        assertEquals(0.5, clockAt, 0.1, "matchTime fired at " + clockAt);
    }

    @Test
    void requiredHoldsTheLegUntilTheTriggerFires() {
        configureRebuilt();
        Map<Command, String> labels = new IdentityHashMap<>();
        Composer c = Composer.startAt(new Pose2d(1.5, 6.5, new Rotation2d(0)))
            .originAlliance(Alliance.BLUE);
        c.to(2.5, 4.5)
            .run(Condition.progress(0.95), label(labels, "late"))
            .giveUpAfter(Units.Seconds.of(15));
        Drive d = drive(c, labels);
        double at = firedAt(d, "late");
        assertFalse(Double.isNaN(at), "required trigger never fired");
        assertTrue(d.durationS() >= at, "leg ended before its required trigger");
    }

    @Test
    void endWhenEndsTheLegEarly() {
        configureRebuilt();
        double[] clock = {0.0};
        Composer c = Composer.startAt(new Pose2d(1.5, 6.5, new Rotation2d(0)))
            .originAlliance(Alliance.BLUE);
        c.to(2.5, 1.5).endWhen(() -> clock[0] >= 0.5);
        TempoAuto auto = ComposerAccess.newRuntime(c);
        AutoCoordination coordination = auto.coordination();
        Pose2d pose = coordination.runtimeStartPose().toWpi();
        double t = 0.0;
        try {
            while (t <= 20.0 && !auto.isComplete(t)) {
                clock[0] = t;
                ChassisSpeeds cmd = auto.tick(pose, t);
                TempoAuto.Phase phase = auto.phase();
                if (phase == TempoAuto.Phase.PRE_BLOCKING
                        || phase == TempoAuto.Phase.POST_BLOCKING) {
                    commands(coordination.drainPendingBlockingCommands());
                    coordination.notifyBlockingDone(t);
                }
                commands(coordination.drainPendingScheduleCommands());
                double cos = Math.cos(pose.getRotation().getRadians());
                double sin = Math.sin(pose.getRotation().getRadians());
                pose = new Pose2d(pose.getX() + (cmd.vxMetersPerSecond * cos - cmd.vyMetersPerSecond * sin) * TICK_S, pose.getY() + (cmd.vxMetersPerSecond * sin + cmd.vyMetersPerSecond * cos) * TICK_S, new Rotation2d(pose.getRotation().getRadians() + cmd.omegaRadiansPerSecond * TICK_S));
                t += TICK_S;
            }
        } finally {
            auto.close();
        }
        assertTrue(t < 2.0, "endWhen did not end the leg early (duration " + t + ")");
    }

    @Test
    void giveUpAfterFiresTheFailureFallbackAndMovesOn() {
        configureRebuilt();
        Map<Command, String> labels = new IdentityHashMap<>();
        Composer c = Composer.startAt(new Pose2d(1.5, 6.5, new Rotation2d(0)))
            .originAlliance(Alliance.BLUE)
            // a crawl so the 0.5s deadline hits mid-leg.
            .limits(new TrajectoryConstraints(0.2, 0.5, 1.0, 0, 0));
        c.to(2.5, 1.5)
            .giveUpAfter(Units.Seconds.of(0.5))
            .runOnFailure(label(labels, "recover"));
        c.to(1.5, 6.0);
        Drive d = drive(c, labels);
        double at = firedAt(d, "recover");
        assertEquals(0.5, at, 0.15, "fallback fired at " + at);
        assertEquals(1, d.lastProgress().leg(), "auto never moved past the failed leg");
    }

    @Test
    void arriveWithinLooseToleranceNeverFinishesLater() {
        configureRebuilt();
        double tight = SimRun.of(Composer.startAt(new Pose2d(1.5, 6.5, new Rotation2d(0)))
            .originAlliance(Alliance.BLUE)
            .to(2.5, 2.5)
            .arriveWithin(Units.Meters.of(0.03), Units.Degrees.of(3))).go().duration();
        double loose = SimRun.of(Composer.startAt(new Pose2d(1.5, 6.5, new Rotation2d(0)))
            .originAlliance(Alliance.BLUE)
            .to(2.5, 2.5)
            .arriveWithin(Units.Meters.of(0.6), Units.Degrees.of(45))).go().duration();
        // a leg that ends at rest arrives once its reference has slowed to rest, wherever the
        // tolerance lets the robot stand, so a loose tolerance never ends it later
        assertTrue(loose <= tight, "loose " + loose + " > tight " + tight);
    }

    // control laws, gains, replanning

    @Test
    void standardControlCompletesTheLeg() {
        configureRebuilt();
        for (Control law : List.of(Control.standard())) {
            SimAssert.that(Composer.startAt(new Pose2d(1.5, 6.5, new Rotation2d(0)))
                    .originAlliance(Alliance.BLUE)
                    .control(law).to(2.5, 4.0))
                .endsWithin(Units.Meters.of(0.2))
                .finishesWithin(Units.Seconds.of(15))
                .check();
        }
    }

    @Test
    void customControlOutputIsWhatDrivesTheRobot() {
        configureRebuilt();
        Drive d = drive(Composer.startAt(new Pose2d(1.5, 6.5, new Rotation2d(0)))
            .originAlliance(Alliance.BLUE)
            .to(2.5, 4.0)
            .control(Control.custom(ctx -> new ChassisSpeeds(
                Math.min(0.5, Math.max(-0.5, ctx.suggested().vxMetersPerSecond)),
                Math.min(0.5, Math.max(-0.5, ctx.suggested().vyMetersPerSecond)),
                ctx.suggested().omegaRadiansPerSecond))));
        double maxSpeed = d.frames().stream().mapToDouble(FeatureSimAuditTest::speedOf)
            .max().orElse(0);
        assertTrue(maxSpeed <= 0.5 * Math.sqrt(2) + 1e-6,
            "custom clamp violated: " + maxSpeed);
        assertEquals(2.5, d.finalPose().getX(), 0.25);
        assertEquals(4.0, d.finalPose().getY(), 0.25);
    }

    @Test
    void thenFilterEditsTheBuiltInCommand() {
        configureRebuilt();
        java.util.function.Function<Control, Double> maxSpeed = law -> drive(
            Composer.startAt(new Pose2d(1.5, 6.5, new Rotation2d(0)))
                .originAlliance(Alliance.BLUE)
                .to(2.5, 4.0).control(law))
            .frames().stream().mapToDouble(FeatureSimAuditTest::speedOf).max().orElse(0);
        double plain = maxSpeed.apply(Control.standard());
        double filtered = maxSpeed.apply(Control.standard().thenFilter(
            cmd -> new ChassisSpeeds(
                0.6 * cmd.vxMetersPerSecond, 0.6 * cmd.vyMetersPerSecond, 0.6 * cmd.omegaRadiansPerSecond)));
        // a hook-paced leg falls behind its clock, so the suggested command
        // grows to the velocity cap; the filter's 0.6 of that cap is the
        // ceiling the drivetrain can ever see.
        double vmax = Tempo.config().constraints().maxVelocityMps();
        assertTrue(filtered <= 0.6 * vmax * Math.sqrt(2) + 1e-6,
            "filter ceiling violated: " + filtered);
        assertTrue(filtered < plain - 0.3,
            "filtered " + filtered + " not visibly below plain " + plain);
    }

    @Test
    void slewFilteredLegStopsAtTheTarget() {
        configureRebuilt();
        // the filter slews each component at 3 m/s^2 against the leg's 6 m/s^2,
        // so the robot first reaches the target too fast to stop inside the
        // tolerance; the leg drives it back and ends where the robot can stop
        double step = 3.0 * TICK_S;
        double[] held = new double[2];
        java.util.function.DoubleBinaryOperator slew = (index, wanted) -> {
            int i = (int) index;
            held[i] += Math.max(-step, Math.min(step, wanted - held[i]));
            return held[i];
        };
        Drive d = drive(Composer.startAt(new Pose2d(1.5, 6.5, new Rotation2d(0)))
            .originAlliance(Alliance.BLUE)
            .to(2.5, 4.0)
            .control(Control.standard().thenFilter(cmd -> new ChassisSpeeds(
                slew.applyAsDouble(0, cmd.vxMetersPerSecond),
                slew.applyAsDouble(1, cmd.vyMetersPerSecond),
                cmd.omegaRadiansPerSecond))));
        double tol = Tempo.config().defaultTranslationToleranceM();
        double reached = d.frames().stream()
            .filter(f -> Math.hypot(f.pose().getX() - 2.5, f.pose().getY() - 4.0) <= tol)
            .mapToDouble(FeatureSimAuditTest::speedOf).findFirst().orElse(0);
        double stoppable = Math.sqrt(2.0 * Tempo.config().constraints().maxAccelerationMps2() * tol);
        assertTrue(reached > stoppable, "first reached the target at " + reached + " m/s");
        assertTrue(d.durationS() < 30.0, "the route did not end");
        assertEquals(2.5, d.finalPose().getX(), tol);
        assertEquals(4.0, d.finalPose().getY(), tol);
    }

    @Test
    void customLegPushingInsideItsToleranceArrivesAfterASecond() {
        configureRebuilt();
        // the controller keeps commanding 1.5 m/s into a wall 2 cm short of
        // the target, inside the tolerance: too fast to stop there, so the leg
        // arrives once the robot has stayed inside the tolerance for a second
        TempoAuto auto = ComposerAccess.newRuntime(
            Composer.startAt(new Pose2d(1.5, 6.5, new Rotation2d(0)))
                .originAlliance(Alliance.BLUE)
                .to(2.5, 6.5)
                .control(Control.custom(ctx -> new ChassisSpeeds(1.5, 0, 0))));
        AutoCoordination coordination = auto.coordination();
        double tol = Tempo.config().defaultTranslationToleranceM();
        double wallX = 2.5 - 0.02;
        double x = 1.5;
        double t = 0.0;
        double insideS = -1.0;
        double arrivedS = -1.0;
        try {
            while (t <= 30.0 && !auto.isComplete(t)) {
                Pose2d pose = new Pose2d(x, 6.5, new Rotation2d(0));
                ChassisSpeeds cmd = auto.tick(pose, t);
                TempoAuto.Phase phase = auto.phase();
                if (phase == TempoAuto.Phase.PRE_BLOCKING
                        || phase == TempoAuto.Phase.POST_BLOCKING) {
                    if (arrivedS < 0) arrivedS = t;
                    coordination.drainPendingBlockingCommands();
                    coordination.notifyBlockingDone(t);
                } else if (phase == TempoAuto.Phase.DRIVING
                        && Math.abs(x - 2.5) <= tol) {
                    if (insideS < 0) insideS = t;
                    coordination.notifySegmentArrivedByTolerance(t);
                    if (auto.phase() != TempoAuto.Phase.DRIVING && arrivedS < 0) arrivedS = t;
                }
                coordination.drainPendingScheduleCommands();
                x = Math.min(x + cmd.vxMetersPerSecond * TICK_S, wallX);
                t += TICK_S;
            }
        } finally {
            auto.close();
        }
        assertTrue(insideS >= 0, "the robot never reached the tolerance");
        assertTrue(arrivedS >= 0, "the leg never arrived");
        assertTrue(arrivedS - insideS >= 1.0 - 1e-9 && arrivedS - insideS < 1.0 + 2 * TICK_S,
            "arrived " + (arrivedS - insideS) + " s after entering the tolerance");
        assertTrue(t - insideS < 1.5, "completed at " + t);
    }

    @Test
    void gainsOverrideChangesTrackingBehavior() {
        configureRebuilt();
        Realism lag = Realism.none().motorLagTau(0.35).seed(7);
        double loose = SimRun.of(Composer.startAt(new Pose2d(1.5, 6.5, new Rotation2d(0)))
            .originAlliance(Alliance.BLUE)
            .to(2.5, 2.5).gains(new FollowerGains(0.5, 0, 0, 0.5, 0, 0)))
            .withRealism(lag).go().duration();
        double tight = SimRun.of(Composer.startAt(new Pose2d(1.5, 6.5, new Rotation2d(0)))
            .originAlliance(Alliance.BLUE)
            .to(2.5, 2.5).gains(new FollowerGains(8.0, 0, 0.2, 8.0, 0, 0.2)))
            .withRealism(lag).go().duration();
        // the commands stay within the leg's acceleration limit, so on a drivetrain this
        // slow to follow them the gains show in how the leg settles onto its target, and the
        // tracking error stays bounded by the replans that rejoin the plan where the robot
        // stands: the stiff gains finish in 2.98 s and the loose ones in 3.38 s
        assertTrue(Math.abs(tight - loose) > 0.1, "tight gains " + tight + " s ~ loose " + loose);
    }

    @Test
    void replanningRecoversFromABumpAndNoReplanningStaysQuiet() {
        configureRebuilt();
        java.util.function.Function<Boolean, Integer> replansWithBump = enabled -> {
            Composer c = Composer.startAt(new Pose2d(1.5, 6.5, new Rotation2d(0)))
                .originAlliance(Alliance.BLUE);
            c.to(2.5, 1.5);
            if (!enabled) {
                c.noReplanning();
            }
            TempoAuto auto = ComposerAccess.newRuntime(c);
            AutoCoordination coordination = auto.coordination();
            Pose2d pose = coordination.runtimeStartPose().toWpi();
            double t = 0.0;
            try {
                while (t <= 20.0 && !auto.isComplete(t)) {
                    // a sustained 0.5m offset mid-drive: guaranteed over the
                    // 0.25m replan threshold.
                    Pose2d reported = (t > 1.0 && t < 1.4)
                        ? new Pose2d(pose.getX() + 0.5, pose.getY(), new Rotation2d(pose.getRotation().getRadians()))
                        : pose;
                    ChassisSpeeds cmd = auto.tick(reported, t);
                    TempoAuto.Phase phase = auto.phase();
                    if (phase == TempoAuto.Phase.PRE_BLOCKING
                            || phase == TempoAuto.Phase.POST_BLOCKING) {
                        commands(coordination.drainPendingBlockingCommands());
                        coordination.notifyBlockingDone(t);
                    } else if (phase == TempoAuto.Phase.DRIVING) {
                        Point2d target = coordination.currentSegmentTarget();
                        if (target != null && Math.hypot(pose.getX() - target.xM(),
                                pose.getY() - target.yM())
                                    <= Tempo.config().defaultTranslationToleranceM()) {
                            coordination.notifySegmentArrivedByTolerance(t);
                        }
                    }
                    commands(coordination.drainPendingScheduleCommands());
                    double cos = Math.cos(pose.getRotation().getRadians());
                    double sin = Math.sin(pose.getRotation().getRadians());
                    pose = new Pose2d(pose.getX() + (cmd.vxMetersPerSecond * cos - cmd.vyMetersPerSecond * sin) * TICK_S, pose.getY() + (cmd.vxMetersPerSecond * sin + cmd.vyMetersPerSecond * cos) * TICK_S, new Rotation2d(pose.getRotation().getRadians() + cmd.omegaRadiansPerSecond * TICK_S));
                    t += TICK_S;
                }
                return auto.replans();
            } finally {
                auto.close();
            }
        };
        assertTrue(replansWithBump.apply(true) > 0, "no replan despite a 0.5m bump");
        assertEquals(0, replansWithBump.apply(false), "noReplanning still replanned");
    }

    @Test
    void applyGainsMidRunStillCompletes() {
        configureRebuilt();
        Composer c = Composer.startAt(new Pose2d(1.5, 6.5, new Rotation2d(0)))
            .originAlliance(Alliance.BLUE);
        c.to(2.5, 2.5);
        TempoAuto auto = ComposerAccess.newRuntime(c);
        AutoCoordination coordination = auto.coordination();
        Pose2d pose = coordination.runtimeStartPose().toWpi();
        double t = 0.0;
        try {
            while (t <= 20.0 && !auto.isComplete(t)) {
                if (Math.abs(t - 0.6) < 1e-9) {
                    auto.applyGains(new FollowerGains(7.0, 0, 0.3, 7.0, 0, 0.3));
                }
                ChassisSpeeds cmd = auto.tick(pose, t);
                TempoAuto.Phase phase = auto.phase();
                if (phase == TempoAuto.Phase.PRE_BLOCKING
                        || phase == TempoAuto.Phase.POST_BLOCKING) {
                    commands(coordination.drainPendingBlockingCommands());
                    coordination.notifyBlockingDone(t);
                }
                commands(coordination.drainPendingScheduleCommands());
                double cos = Math.cos(pose.getRotation().getRadians());
                double sin = Math.sin(pose.getRotation().getRadians());
                pose = new Pose2d(pose.getX() + (cmd.vxMetersPerSecond * cos - cmd.vyMetersPerSecond * sin) * TICK_S, pose.getY() + (cmd.vxMetersPerSecond * sin + cmd.vyMetersPerSecond * cos) * TICK_S, new Rotation2d(pose.getRotation().getRadians() + cmd.omegaRadiansPerSecond * TICK_S));
                t += TICK_S;
            }
        } finally {
            auto.close();
        }
        assertTrue(t < 20.0, "never completed after a live gains change");
        assertEquals(2.5, pose.getX(), 0.25);
    }

    // spatial constraints

    @Test
    void stayWithinKeepsEveryFrameInsideTheRegion() {
        configureRebuilt();
        Drive d = drive(Composer.startAt(new Pose2d(1.5, 6.5, new Rotation2d(0)))
            .originAlliance(Alliance.BLUE)
            .to(2.6, 2.0).stayWithin(Region.rectangle(1.0, 1.0, 3.2, 7.0)));
        for (SimRun.Frame f : d.frames()) {
            assertTrue(f.pose().getX() > 0.8 && f.pose().getX() < 3.4
                    && f.pose().getY() > 0.8 && f.pose().getY() < 7.2,
                "left the corridor at " + f.pose());
        }
    }

    @Test
    void avoidRegionKeepsTheRouteOut() {
        configureRebuilt();
        // the straight line (1.5,6.5)->(2.5,2.5) passes near (2.2,4.5); a
        // custom circle there must push the route away.
        Drive d = drive(Composer.startAt(new Pose2d(1.5, 6.5, new Rotation2d(0)))
            .originAlliance(Alliance.BLUE)
            .avoid(Region.circle(2.2, 4.5, 0.5))
            .to(2.5, 2.5));
        double minDist = d.frames().stream()
            .mapToDouble(f -> Math.hypot(f.pose().getX() - 2.2, f.pose().getY() - 4.5))
            .min().orElse(Double.MAX_VALUE);
        assertTrue(minDist > 0.4, "route entered the avoid circle: " + minDist);
    }

    /**
     * the extension's effect on planned clearance is pinned by the oracle 'extension'
     * trace. What this lane shows is that authoring one costs nothing where there is
     * room for it: the leg south past the blue hub plans, drives and arrives either
     * way, and holds the same line, within 1 mm of straight, in both runs.
     */
    @Test
    void anExtendedLegArrivesOnTheSameLineAsAnUnextendedOne() {
        configureRebuilt();
        java.util.function.Function<RobotExtension, Drive> run = ext -> {
            Composer c = Composer.startAt(new Pose2d(2.0, 7.5, new Rotation2d(0)))
                .originAlliance(Alliance.BLUE);
            c.to(2.0, 1.0).extension(ext);
            return drive(c);
        };
        double[] offLine = new double[2];
        RobotExtension[] extensions = {RobotExtension.none(), RobotExtension.front(0.35)};
        for (int i = 0; i < extensions.length; i++) {
            Drive d = run.apply(extensions[i]);
            assertEquals(2.0, d.finalPose().getX(), 0.1, "x of " + extensions[i]);
            assertEquals(1.0, d.finalPose().getY(), 0.1, "y of " + extensions[i]);
            offLine[i] = d.frames().stream()
                .mapToDouble(f -> Math.abs(f.pose().getX() - 2.0))
                .max().orElse(Double.MAX_VALUE);
        }
        assertEquals(offLine[0], offLine[1], 1e-3,
            "the extension moved the line: " + offLine[0] + " against " + offLine[1]);
    }

    @Test
    void nullYieldingSupplierFallsBackToTheBakedHeading() {
        configureRebuilt();
        // the supplier yields nothing for the first 0.5s: the baked profile
        // (hold 0) applies; once it yields 45 degrees, the heading follows.
        double[] clock = {0.0};
        Composer c = Composer.startAt(new Pose2d(1.5, 6.5, new Rotation2d(0)))
            .originAlliance(Alliance.BLUE);
        c.to(2.5, 2.5).aimTarget(() -> clock[0] < 0.5
            ? null
            : edu.wpi.first.math.geometry.Rotation2d.fromDegrees(45));
        TempoAuto auto = ComposerAccess.newRuntime(c);
        AutoCoordination coordination = auto.coordination();
        Pose2d pose = coordination.runtimeStartPose().toWpi();
        double t = 0.0;
        try {
            while (t <= 20.0 && !auto.isComplete(t)) {
                clock[0] = t;
                ChassisSpeeds cmd = auto.tick(pose, t);
                TempoAuto.Phase phase = auto.phase();
                if (phase == TempoAuto.Phase.PRE_BLOCKING
                        || phase == TempoAuto.Phase.POST_BLOCKING) {
                    commands(coordination.drainPendingBlockingCommands());
                    coordination.notifyBlockingDone(t);
                }
                commands(coordination.drainPendingScheduleCommands());
                if (t < 0.4) {
                    assertEquals(0.0, pose.getRotation().getRadians(), 0.05,
                        "heading moved while the supplier yielded null");
                }
                double cos = Math.cos(pose.getRotation().getRadians());
                double sin = Math.sin(pose.getRotation().getRadians());
                pose = new Pose2d(pose.getX() + (cmd.vxMetersPerSecond * cos - cmd.vyMetersPerSecond * sin) * TICK_S, pose.getY() + (cmd.vxMetersPerSecond * sin + cmd.vyMetersPerSecond * cos) * TICK_S, new Rotation2d(pose.getRotation().getRadians() + cmd.omegaRadiansPerSecond * TICK_S));
                t += TICK_S;
            }
        } finally {
            auto.close();
        }
        assertEquals(Math.PI / 4, pose.getRotation().getRadians(), 0.2,
            "heading never followed the supplier once it yielded");
    }

    // alliance flip

    @Test
    void redAllianceRunMirrorsTheWholeRoute() {
        configureRebuilt();
        com.tempo.internal.LiveAlliance.sourceForTesting(() -> Alliance.RED);
        Composer c = Composer.startAt(new Pose2d(1.5, 6.5, new Rotation2d(0)))
            .originAlliance(Alliance.BLUE);
        c.to(2.5, 2.5);
        Drive d = drive(c);
        // rebuilt-2026 mirrors about the field center; the run must live on
        // the red half and end at the mirrored target.
        double fieldLength = 16.541;
        assertTrue(d.frames().get(0).pose().getX() > fieldLength / 2,
            "flipped run started on the blue half");
        assertEquals(fieldLength - 2.5, d.finalPose().getX(), 0.3);
    }

    @Test
    void neutralOriginNeverFlips() {
        configureRebuilt();
        // a NEUTRAL-origin route ignores the alliance source.
        com.tempo.internal.LiveAlliance.sourceForTesting(() -> Alliance.RED);
        Composer c = Composer.startAt(new Pose2d(1.5, 6.5, new Rotation2d(0)))
            .originAlliance(Alliance.NEUTRAL);
        c.to(2.5, 2.5);
        Drive d = drive(c);
        assertEquals(1.5, d.frames().get(0).pose().getX(), 1e-9,
            "NEUTRAL origin mirrored the start");
        assertEquals(2.5, d.finalPose().getX(), 0.2, "NEUTRAL origin mirrored the target");
    }

    // runtime observability

    @Test
    void runtimeReadsStayLiveWhileDriving() {
        configureRebuilt();
        Composer c = Composer.startAt(new Pose2d(1.5, 6.5, new Rotation2d(0)))
            .originAlliance(Alliance.BLUE).preplanAhead(2);
        c.to(2.5, 5.0).arrival(Arrival.STOP);
        c.to(2.5, 2.5);
        // the look-ahead is planned on a worker; each plan lands before the
        // next tick, so the first leg's driving ticks read it
        Drive d = drive(c, Map.of(), true);
        assertTrue(d.sawPlannedPath(), "plannedPath never non-empty while driving");
        assertTrue(d.sawExpectedPose(), "expectedPose never available while driving");
        assertTrue(d.sawPlannedAhead(), "preplanAhead(2) never produced a look-ahead");
        assertEquals(1, d.lastProgress().leg(), "progress.leg never reached the last leg");
        assertEquals(2, d.lastProgress().of());
    }

    @Test
    void cancelZeroesOutputAndCompletes() {
        configureRebuilt();
        Composer c = Composer.startAt(new Pose2d(1.5, 6.5, new Rotation2d(0)))
            .originAlliance(Alliance.BLUE);
        c.to(2.5, 2.5);
        TempoAuto auto = ComposerAccess.newRuntime(c);
        try {
            for (int i = 0; i < 20; i++) {
                auto.tick(new Pose2d(1.5, 6.5, new Rotation2d(0)), i * TICK_S);
            }
            auto.cancel();
            assertTrue(auto.isComplete(1.0));
            assertEquals(TempoAuto.Phase.CANCELLED, auto.phase());
            ChassisSpeeds z = auto.tick(new Pose2d(1.5, 6.5, new Rotation2d(0)), 0.5);
            assertEquals(0.0, Math.hypot(z.vxMetersPerSecond, z.vyMetersPerSecond), 1e-12);
        } finally {
            auto.close();
        }
    }

    @Test
    void withExtensionRebuildsARunnableAuto() {
        configureRebuilt();
        Composer c = Composer.startAt(new Pose2d(1.5, 6.5, new Rotation2d(0)))
            .originAlliance(Alliance.BLUE);
        c.to(2.5, 4.0);
        TempoAuto base = ComposerAccess.newRuntime(c);
        TempoAuto extended = base.withExtension(RobotExtension.front(0.3));
        base.close();
        AutoCoordination coordination = extended.coordination();
        Pose2d pose = coordination.runtimeStartPose().toWpi();
        double t = 0.0;
        try {
            while (t <= 20.0 && !extended.isComplete(t)) {
                ChassisSpeeds cmd = extended.tick(pose, t);
                TempoAuto.Phase phase = extended.phase();
                if (phase == TempoAuto.Phase.PRE_BLOCKING
                        || phase == TempoAuto.Phase.POST_BLOCKING) {
                    commands(coordination.drainPendingBlockingCommands());
                    coordination.notifyBlockingDone(t);
                } else if (phase == TempoAuto.Phase.DRIVING) {
                    Point2d target = coordination.currentSegmentTarget();
                    if (target != null && Math.hypot(pose.getX() - target.xM(),
                            pose.getY() - target.yM())
                                <= Tempo.config().defaultTranslationToleranceM()) {
                        coordination.notifySegmentArrivedByTolerance(t);
                    }
                }
                commands(coordination.drainPendingScheduleCommands());
                double cos = Math.cos(pose.getRotation().getRadians());
                double sin = Math.sin(pose.getRotation().getRadians());
                pose = new Pose2d(pose.getX() + (cmd.vxMetersPerSecond * cos - cmd.vyMetersPerSecond * sin) * TICK_S, pose.getY() + (cmd.vxMetersPerSecond * sin + cmd.vyMetersPerSecond * cos) * TICK_S, new Rotation2d(pose.getRotation().getRadians() + cmd.omegaRadiansPerSecond * TICK_S));
                t += TICK_S;
            }
        } finally {
            extended.close();
        }
        assertTrue(t < 20.0, "withExtension auto never completed");
        assertEquals(2.5, pose.getX(), 0.25);
    }

    // terrain + avoid-mask packs

    @Nested
    class CustomPackFeatures {
        private static final String TERRAIN_PACK =
            "[meta]\nname=\"T\"\nyear=2026\nversion=1\n\n"
                + "[field]\nlengthM=16.0\nwidthM=8.0\norigin=\"alwaysBlue\"\nsymmetry=\"none\"\n\n"
                + "[[terrain]]\nid=\"block\"\nshape=\"rectangle\"\nminM=[7.0,2.0]\nmaxM=[9.0,6.0]\n"
                + "alliance=\"neutral\"\n";

        private static final String AVOID_PACK =
            "[meta]\nname=\"A\"\nyear=2026\nversion=1\n\n"
                + "[field]\nlengthM=16.0\nwidthM=8.0\norigin=\"alwaysBlue\"\nsymmetry=\"none\"\n\n"
                + "[[regions]]\nid=\"keepOut\"\nshape=\"rectangle\"\n"
                + "minM=[7.0,2.0]\nmaxM=[9.0,6.0]\nalliance=\"neutral\"\neffect=\"avoid\"\n";

        @TempDir
        Path dir;

        private void configure(String pack, String name) throws IOException {
            Path file = dir.resolve(name);
            Files.writeString(file, pack);
            Tempo.resetForTesting();
            Tempo.configureForTesting(TestConfigs.exact(
                ReplanSettings.defaults(), TrajectoryConstraints.defaults(),
                FollowerGains.defaults(), RobotFootprint.circle(0.3)), file);
        }

        private boolean anyFrameInBlock(Drive d) {
            return d.frames().stream().anyMatch(f ->
                f.pose().getX() >= 7.0 && f.pose().getX() <= 9.0
                    && f.pose().getY() >= 2.0 && f.pose().getY() <= 6.0);
        }

        @Test
        void crossRoutesThroughTerrainOtherwiseAround() throws IOException {
            configure(TERRAIN_PACK, "terrain.toml");
            Composer around = Composer.startAt(new Pose2d(1.0, 4.0, new Rotation2d(0)))
                .originAlliance(Alliance.BLUE);
            around.to(15.0, 4.0);
            assertFalse(anyFrameInBlock(drive(around)),
                "route without cross() drove through terrain");

            Composer through = Composer.startAt(new Pose2d(1.0, 4.0, new Rotation2d(0)))
                .originAlliance(Alliance.BLUE);
            through.to(15.0, 4.0).cross(Terrain.named("block"));
            assertTrue(anyFrameInBlock(drive(through)),
                "cross() still detoured around the terrain");
        }

        private static final String ROTATIONAL_PACK =
            "[meta]\nname=\"R\"\nyear=2026\nversion=1\n\n"
                + "[field]\nlengthM=16.0\nwidthM=8.0\norigin=\"alwaysBlue\"\n"
                + "symmetry=\"rotational\"\n\n"
                + "[[obstacles]]\nid=\"post\"\nshape=\"circle\"\n"
                + "centerM=[5.0,4.0]\nradiusM=0.4\nalliance=\"neutral\"\n";

        @Test
        void rotationalSymmetryFlipMirrorsHeadings() throws IOException {
            configure(ROTATIONAL_PACK, "rotational.toml");
            // authored BLUE, run RED on a 180-degree-rotational pack: the
            // fixed facing must flip by theta+pi, not pi-theta.
            com.tempo.internal.LiveAlliance.sourceForTesting(() -> Alliance.RED);
            Composer c = Composer.startAt(new Pose2d(2.0, 3.0, new Rotation2d(0)))
                .originAlliance(Alliance.BLUE);
            c.to(6.5, 5.0, new edu.wpi.first.math.geometry.Rotation2d(Units.Degrees.of(30)));
            Drive core = drive(c);
            // Rotational mirror of (6.5, 5.0) about (8, 4) is (9.5, 3.0); the
            // 30-degree facing flips to 30+180 = -150 degrees.
            assertEquals(9.5, core.finalPose().getX(), 0.3);
            assertEquals(3.0, core.finalPose().getY(), 0.3);
            double want = Math.toRadians(30) + Math.PI;
            double got = core.finalPose().getRotation().getRadians();
            double err = Math.abs(Math.atan2(Math.sin(got - want), Math.cos(got - want)));
            assertTrue(err < 0.25, "rotational heading flip off by " + err);
        }

        @Test
        void ignoreDisablesAnAvoidZoneAndAllowRestoresIt() throws IOException {
            configure(AVOID_PACK, "avoid.toml");
            Composer detour = Composer.startAt(new Pose2d(1.0, 4.0, new Rotation2d(0)))
                .originAlliance(Alliance.BLUE);
            detour.to(15.0, 4.0);
            assertFalse(anyFrameInBlock(drive(detour)),
                "default route ignored a default-enabled avoid zone");

            Composer through = Composer.startAt(new Pose2d(1.0, 4.0, new Rotation2d(0)))
                .originAlliance(Alliance.BLUE)
                .ignore(Zone.named("keepOut"));
            through.to(15.0, 4.0);
            assertTrue(anyFrameInBlock(drive(through)),
                "ignore() did not free the zone");

            Composer restored = Composer.startAt(new Pose2d(1.0, 4.0, new Rotation2d(0)))
                .originAlliance(Alliance.BLUE)
                .ignore(Zone.named("keepOut"))
                .allow(Zone.named("keepOut"));
            restored.to(15.0, 4.0);
            assertFalse(anyFrameInBlock(drive(restored)),
                "allow() did not restore the zone");
        }

        // A rotational pack derives a second "keepOut" copy at x 11..13 under
        // the same id. The route below drives the far half only, so it meets
        // the derived copy and never the authored one.
        private static final String SYMMETRIC_AVOID_PACK =
            "[meta]\nname=\"S\"\nyear=2026\nversion=1\n\n"
                + "[field]\nlengthM=16.0\nwidthM=8.0\norigin=\"alwaysBlue\"\n"
                + "symmetry=\"rotational\"\n\n"
                + "[[regions]]\nid=\"keepOut\"\nshape=\"rectangle\"\n"
                + "minM=[3.0,2.0]\nmaxM=[5.0,6.0]\neffect=\"avoid\"\nenabled=true\n";

        private boolean anyFrameInDerivedCopy(Drive d) {
            return d.frames().stream().anyMatch(f ->
                f.pose().getX() >= 11.0 && f.pose().getX() <= 13.0
                    && f.pose().getY() >= 2.0 && f.pose().getY() <= 6.0);
        }

        private Composer farHalfRoute() {
            return Composer.startAt(new Pose2d(9.5, 4.0, new Rotation2d(0)))
                .originAlliance(Alliance.BLUE);
        }

        @Test
        void ignoreAndAllowReachTheDerivedCopyOfAZone() throws IOException {
            configure(SYMMETRIC_AVOID_PACK, "symmetricAvoid.toml");
            assertEquals(2, Tempo.pack().avoidZoneCount());
            assertEquals(0b11L, Tempo.pack().avoidZoneMask("keepOut"));
            assertEquals(0L, Tempo.pack().avoidZoneMask("nope"));

            Composer detour = farHalfRoute();
            detour.to(15.0, 4.0);
            assertFalse(anyFrameInDerivedCopy(drive(detour)),
                "default route ignored the derived copy of a default-enabled avoid zone");

            Composer through = farHalfRoute().ignore(Zone.named("keepOut"));
            through.to(15.0, 4.0);
            assertTrue(anyFrameInDerivedCopy(drive(through)),
                "ignore() did not free the derived copy");

            configure(SYMMETRIC_AVOID_PACK.replace("enabled=true", "enabled=false"),
                "symmetricAvoidOff.toml");
            Composer open = farHalfRoute();
            open.to(15.0, 4.0);
            assertTrue(anyFrameInDerivedCopy(drive(open)),
                "a zone disabled in the pack blocked the route");

            Composer restored = farHalfRoute().allow(Zone.named("keepOut"));
            restored.to(15.0, 4.0);
            assertFalse(anyFrameInDerivedCopy(drive(restored)),
                "allow() did not enable the derived copy");
        }
    }
}
