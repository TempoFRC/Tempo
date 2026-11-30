package com.tempo;

import com.tempo.config.LimitsConfigs;
import com.tempo.config.TankConfigs;
import com.tempo.config.TankSideConfigs;
import com.tempo.config.TestConfigs;
import static com.tempo.testcommands.TestCommands.*;

import com.tempo.internal.CoreSpeeds;

import edu.wpi.first.math.kinematics.ChassisSpeeds;

import com.tempo.internal.CorePose;

import com.tempo.internal.Point2d;

import static org.junit.jupiter.api.Assertions.*;

import com.tempo.config.RobotFootprint;
import com.tempo.config.TempoConfig;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/** standard and custom controllers drive a point-mass through the native sequencer. */
class ControlTest {

    private static final double TICK_S = 0.02;
    private static final double SAFETY_MAX_S = 30.0;

    private static final String SIMPLE_PACK = """
        [meta]
        name = "FollowTest"
        year = 2026
        schemaVersion = 1
        tempoVersion = "^1.0"

        [field]
        lengthM = 20.0
        widthM = 20.0
        origin = "alwaysBlue"

        [mirroring.alliance]
        strategy = "centerRotate"
        fieldCenterM = [10.0, 10.0]

        [mirroring.naming]
        allianceSwaps = []
        symmetrySwaps = []
        """;

    private static final TankSideConfigs TANK_SIDE =
        new TankSideConfigs().motor(edu.wpi.first.math.system.plant.DCMotor.getKrakenX60Foc(1)).ratio(8.45).motorCount(2).wheelRadius(0.0762).statorCurrentLimit(60.0);
    private static final TankConfigs TANK =
        new TankConfigs().left(TANK_SIDE).right(TANK_SIDE).topSpeed(5.5).trackWidth(0.6);

    private static final CorePose START = new CorePose(5.0, 10.0, 0.0);
    private static final Point2d TARGET = new Point2d(13.0, 10.0);

    @BeforeEach
    void setUp() throws IOException {
        Path tmp = Files.createTempFile("follow-test-", ".toml");
        Files.writeString(tmp, SIMPLE_PACK);
        Tempo.configureForTesting(
            TestConfigs.exact(
                ReplanSettings.defaults(),
                TrajectoryConstraints.defaults(),
                FollowerGains.defaults(),
                RobotFootprint.circle(0.2)),
            tmp);
    }

    @AfterEach
    void cleanup() {
        Tempo.resetForTesting();
    }

    private record RunResult(CorePose finalPose, double durationS) {}

    /** reconfigure the active Tempo as a tank robot, keeping this file's pack. */
    private void configureAsTank() throws IOException {
        Path tmp = Files.createTempFile("follow-tank-", ".toml");
        Files.writeString(tmp, SIMPLE_PACK);
        Tempo.configureForTesting(
            new TempoConfig().withTank(TANK).withMass(edu.wpi.first.units.Units.Kilograms.of(55)).withFootprint(RobotFootprint.circle(0.2)).withLimits(LimitsConfigs.of(TrajectoryConstraints.defaults())),
            tmp);
    }

    @Test
    void standardResolvesAgainstTheConfiguredDrivetrain() throws IOException {
        Control standard = Control.standard();
        Control filtered = standard.thenFilter(speeds -> speeds);
        assertEquals(Control.Base.TRAJECTORY, standard.resolvedBase());
        configureAsTank();
        assertEquals(Control.Base.DIFFERENTIAL, standard.resolvedBase());
        assertEquals(Control.Base.DIFFERENTIAL, filtered.resolvedBase());
        assertEquals(2, standard.kindCode());
    }

    @Test
    void hooksRemainExemptAndNativeBrakingStepsFromTheirOutput() {
        for (boolean filtered : new boolean[] {false, true}) {
            int[] calls = {0};
            Control control = filtered
                ? Control.standard().thenFilter(speeds ->
                    calls[0]++ == 0 ? new ChassisSpeeds(2, 0, 0) : speeds)
                : Control.custom(ctx ->
                    calls[0]++ == 0 ? new ChassisSpeeds(2, 0, 0) : ctx.suggested());
            Composer route = Composer.startAt(START).limits(1, 1, 1).to(TARGET)
                .control(control).endWhen(() -> calls[0] > 0);
            try (TempoAuto auto = route.build()) {
                assertEquals(2.0, auto.tick(START, 0.0).vxMps(), 1e-9);
                assertEquals(1.98, auto.tick(START, TICK_S).vxMps(), 1e-9);
                assertEquals(1, calls[0]);
            }
        }
    }

    @Test
    void customHooksAndFiltersRejectNull() {
        assertThrows(NullPointerException.class, () -> Control.custom((PathFollower) null));
        assertThrows(NullPointerException.class, () -> Control.standard().thenFilter(null));
    }

    @Test
    void standardIsTheOnlyBuiltInFactory() {
        var factories = java.util.Arrays.stream(Control.class.getDeclaredMethods())
            .filter(method -> java.lang.reflect.Modifier.isPublic(method.getModifiers()))
            .filter(method -> java.lang.reflect.Modifier.isStatic(method.getModifiers()))
            .map(java.lang.reflect.Method::getName)
            .collect(java.util.stream.Collectors.toSet());
        assertEquals(java.util.Set.of("standard", "custom"), factories);
    }

    /**
     * Drive an auto with a holonomic point-mass, replicating the wrapper's
     * blocking-phase advance and tolerance-based segment completion (so
     * time-insensitive followers, which never clock-complete, can finish).
     */
    private RunResult run(TempoAuto auto, double toleranceM) {
        CorePose pose = START;
        double t = 0.0;
        while (!auto.isComplete(t) && t < SAFETY_MAX_S) {
            CoreSpeeds cmd = auto.tick(pose, t);
            commands(auto.drainPendingScheduleCommands());

            TempoAuto.Phase phase = auto.phase();
            if (phase == TempoAuto.Phase.PRE_BLOCKING || phase == TempoAuto.Phase.POST_BLOCKING) {
                commands(auto.drainPendingBlockingCommands());
                auto.notifyBlockingDone(t);
            } else if (phase == TempoAuto.Phase.DRIVING) {
                Composer.SegmentSpec spec = auto.currentSegmentSpec();
                if (spec != null) {
                    double d = Math.hypot(pose.xM() - spec.target().xM(), pose.yM() - spec.target().yM());
                    if (d <= toleranceM) {
                        auto.notifySegmentArrivedByTolerance(t);
                    }
                }
            }

            double cos = Math.cos(pose.headingRad());
            double sin = Math.sin(pose.headingRad());
            double fvx = cmd.vxMps() * cos - cmd.vyMps() * sin;
            double fvy = cmd.vxMps() * sin + cmd.vyMps() * cos;
            pose = new CorePose(
                pose.xM() + fvx * TICK_S,
                pose.yM() + fvy * TICK_S,
                pose.headingRad() + cmd.omegaRadPs() * TICK_S);
            t += TICK_S;
        }
        return new RunResult(pose, t);
    }

    private static double distToTarget(CorePose p) {
        return Math.hypot(p.xM() - TARGET.xM(), p.yM() - TARGET.yM());
    }

    @Test
    void composerStoresPerLegControl() {
        TempoAuto auto = Composer.startAt(START)
            .originAlliance(Alliance.NEUTRAL)
            .to(new Point2d(9.0, 10.0)).control(Control.standard())
            .to(TARGET).control(Control.custom(ControlContext::suggested))
            .build();

        Control m0 = auto.segmentsView().get(0).followMode();
        Control m1 = auto.segmentsView().get(1).followMode();
        assertEquals(Control.Base.TRAJECTORY, m0.base());
        assertFalse(m0.hasHook());
        assertEquals(Control.Base.TRAJECTORY, m1.base());
        assertTrue(m1.hasHook());
    }

    @Test
    void standardFollowerReachesTarget() {
        TempoAuto auto = Composer.startAt(START)
            .originAlliance(Alliance.NEUTRAL)
            .to(TARGET).control(Control.standard())
            .build();

        RunResult r = run(auto, 0.1);
        assertTrue(r.durationS() < SAFETY_MAX_S, "standard should arrive (by tolerance) before cap");
        assertTrue(distToTarget(r.finalPose()) < 0.15,
            "standard final pose should be within 15cm, got " + distToTarget(r.finalPose()));
    }

    @Test
    void differentialSecondLegArrivesWithoutHeadingGate() throws IOException {
        configureAsTank();
        // Tank arrival follows translation tolerance independently of the authored heading.
        TempoAuto auto = Composer.startAt(START)
            .originAlliance(Alliance.NEUTRAL)
            .to(new Point2d(9.0, 10.0)).control(Control.standard())
            .to(new Point2d(12.0, 8.9)).control(Control.standard())
            .build();
        assertEquals(Control.Base.DIFFERENTIAL,
            auto.segmentsView().get(1).followMode().resolvedBase());

        double transTol = Tempo.config().defaultTranslationToleranceM();
        double rotTol = Tempo.config().defaultRotationToleranceRad();

        CorePose pose = START;
        double t = 0.0;
        while (!auto.isComplete(t) && t < SAFETY_MAX_S) {
            CoreSpeeds cmd = auto.tick(pose, t);
            commands(auto.drainPendingScheduleCommands());
            TempoAuto.Phase phase = auto.phase();
            if (phase == TempoAuto.Phase.PRE_BLOCKING || phase == TempoAuto.Phase.POST_BLOCKING) {
                commands(auto.drainPendingBlockingCommands());
                auto.notifyBlockingDone(t);
            } else if (phase == TempoAuto.Phase.DRIVING
                    && auto.arrivedByTolerance(pose, transTol, rotTol)) {
                // the predicate the WPILib adapter runs, heading term and all; the
                // distance-only shortcut the other follower tests take would leave
                // the heading term of the arrival gate unexercised.
                auto.notifySegmentArrivedByTolerance(t);
            }
            // Tank point-mass: no strafe.
            double h = pose.headingRad();
            pose = new CorePose(
                pose.xM() + cmd.vxMps() * Math.cos(h) * TICK_S,
                pose.yM() + cmd.vxMps() * Math.sin(h) * TICK_S,
                h + cmd.omegaRadPs() * TICK_S);
            t += TICK_S;
        }

        assertTrue(auto.isComplete(t),
            "a differential leg whose travel direction differs from the authored heading never"
                + " ended: phase " + auto.phase() + " after " + t + " s, "
                + Math.hypot(pose.xM() - 12.0, pose.yM() - 8.9) + " m from its target");
        assertTrue(Math.hypot(pose.xM() - 12.0, pose.yM() - 8.9) < 0.15,
            "differential should finish near the second target, off by "
                + Math.hypot(pose.xM() - 12.0, pose.yM() - 8.9));
    }

    @Test
    void customFollowerIsInvokedAndDrives() {
        int[] calls = {0};
        // a simple P-to-reference holonomic follower (field frame -> robot frame).
        Control custom = Control.custom(ctx -> {
            calls[0]++;
            double kp = 3.0;
            double fvx = ctx.setpointVxMps() + kp * (ctx.setpointPose().getX() - ctx.robotPose().getX());
            double fvy = ctx.setpointVyMps() + kp * (ctx.setpointPose().getY() - ctx.robotPose().getY());
            double h = ctx.robotPose().getRotation().getRadians();
            double rvx = fvx * Math.cos(h) + fvy * Math.sin(h);
            double rvy = -fvx * Math.sin(h) + fvy * Math.cos(h);
            return new ChassisSpeeds(rvx, rvy, 0.0);
        });

        TempoAuto auto = Composer.startAt(START)
            .originAlliance(Alliance.NEUTRAL)
            .to(TARGET).control(custom)
            .build();

        RunResult r = run(auto, 0.1);
        assertTrue(calls[0] > 0, "the custom follower should have been invoked");
        assertTrue(distToTarget(r.finalPose()) < 0.2,
            "custom follower should arrive near target, got " + distToTarget(r.finalPose()));
    }

    @Test
    void filteredFollowerEditsBuiltinAndReachesTarget() {
        // a filter that scales the built-in command; proves the base command is
        // computed and passed through the editor, and the robot still arrives.
        int[] calls = {0};
        Control mode = Control.standard().thenFilter(s -> {
            calls[0]++;
            return new ChassisSpeeds(s.vxMetersPerSecond * 0.8, s.vyMetersPerSecond * 0.8, s.omegaRadiansPerSecond);
        });

        TempoAuto auto = Composer.startAt(START)
            .originAlliance(Alliance.NEUTRAL)
            .to(TARGET).control(mode)
            .build();

        RunResult r = run(auto, 0.1);
        assertTrue(calls[0] > 0, "the filter should have run");
        assertTrue(distToTarget(r.finalPose()) < 0.2,
            "filtered follower should still arrive, got " + distToTarget(r.finalPose()));
    }

    @Test
    void customFollowerCanReadTempoCommand() {
        // a custom follower that forwards Tempo's own command; shows the
        // built-in command is available in the context to edit or pass through.
        Control mode = Control.custom(ctx -> ctx.suggested());

        TempoAuto auto = Composer.startAt(START)
            .originAlliance(Alliance.NEUTRAL)
            .to(TARGET).control(mode)
            .build();

        RunResult r = run(auto, 0.1);
        assertTrue(distToTarget(r.finalPose()) < 0.15,
            "forwarding Tempo's command should arrive like the built-in, got "
                + distToTarget(r.finalPose()));
    }

    @Test
    void differentialFollowerNeverStrafesAndArrives() {
        // Drive a TANK point-mass: integrate forward in the robot's heading only
        // (vy is asserted to be zero every tick), turning by omega.
        TempoAuto auto = Composer.startAt(START)
            .originAlliance(Alliance.NEUTRAL)
            .to(TARGET).control(Control.ofBase(Control.Base.DIFFERENTIAL, 0.0, 0.6))
            .build();

        CorePose pose = START;
        double t = 0.0;
        boolean arrived = false;
        while (t < SAFETY_MAX_S) {
            CoreSpeeds cmd = auto.tick(pose, t);
            commands(auto.drainPendingScheduleCommands());
            TempoAuto.Phase phase = auto.phase();
            if (phase == TempoAuto.Phase.PRE_BLOCKING || phase == TempoAuto.Phase.POST_BLOCKING) {
                commands(auto.drainPendingBlockingCommands());
                auto.notifyBlockingDone(t);
            } else if (phase == TempoAuto.Phase.DRIVING) {
                assertEquals(0.0, cmd.vyMps(), 1e-12, "differential must never command lateral velocity");
                if (distToTarget(pose) <= 0.12) auto.notifySegmentArrivedByTolerance(t);
            }
            // Unicycle integration: forward along heading, turn by omega.
            double h = pose.headingRad();
            pose = new CorePose(
                pose.xM() + cmd.vxMps() * Math.cos(h) * TICK_S,
                pose.yM() + cmd.vxMps() * Math.sin(h) * TICK_S,
                h + cmd.omegaRadPs() * TICK_S);
            if (auto.isComplete(t)) { arrived = true; break; }
            t += TICK_S;
        }
        assertTrue(arrived, "differential auto should complete");
        assertTrue(distToTarget(pose) < 0.15, "should arrive near target, off by " + distToTarget(pose));
    }

    @Test
    void differentialBacksToAPointBehind() {
        // a tank facing +x drives a leg to a point behind it backward: it never turns, stays on
        // the line, and commands a negative speed on the way.
        Point2d behind = new Point2d(START.xM() - 3.0, START.yM());
        TempoAuto auto = Composer.startAt(START)
            .originAlliance(Alliance.NEUTRAL)
            .to(behind.xM(), behind.yM()).control(Control.ofBase(Control.Base.DIFFERENTIAL, 0.0, 0.6))
            .build();

        CorePose pose = START;
        double t = 0.0;
        double slowest = 0.0;
        double offLine = 0.0;
        double turned = 0.0;
        boolean arrived = false;
        while (t < SAFETY_MAX_S) {
            CoreSpeeds cmd = auto.tick(pose, t);
            commands(auto.drainPendingScheduleCommands());
            TempoAuto.Phase phase = auto.phase();
            if (phase == TempoAuto.Phase.PRE_BLOCKING || phase == TempoAuto.Phase.POST_BLOCKING) {
                commands(auto.drainPendingBlockingCommands());
                auto.notifyBlockingDone(t);
            }
            slowest = Math.min(slowest, cmd.vxMps());
            double h = pose.headingRad();
            pose = new CorePose(
                pose.xM() + cmd.vxMps() * Math.cos(h) * TICK_S,
                pose.yM() + cmd.vxMps() * Math.sin(h) * TICK_S,
                h + cmd.omegaRadPs() * TICK_S);
            offLine = Math.max(offLine, Math.abs(pose.yM() - START.yM()));
            turned = Math.max(turned, Math.abs(Math.IEEEremainder(pose.headingRad(), 2.0 * Math.PI)));
            if (auto.isComplete(t)) { arrived = true; break; }
            t += TICK_S;
        }
        assertTrue(arrived, "the tank auto should complete");
        assertTrue(Math.hypot(pose.xM() - behind.xM(), pose.yM() - behind.yM()) < 0.15,
            "should arrive behind the start, ended at " + pose);
        assertTrue(slowest < -1.0, "the robot never backed up: " + slowest);
        assertTrue(offLine < 0.02, "the robot left the line by " + offLine);
        assertTrue(turned < 0.02, "the robot turned " + turned);
    }

    @Test
    void mixedFollowersInOneAutoBothArrive() {
        Point2d mid = new Point2d(9.0, 10.0);
        TempoAuto auto = Composer.startAt(START)
            .originAlliance(Alliance.NEUTRAL)
            .to(mid).control(Control.standard())
            .to(TARGET).control(Control.custom(ControlContext::suggested))
            .build();

        RunResult r = run(auto, 0.1);
        assertTrue(auto.isComplete(r.durationS()), "mixed-follower auto should complete");
        assertTrue(distToTarget(r.finalPose()) < 0.2,
            "should finish near final target, got " + distToTarget(r.finalPose()));
    }

    @Test
    void straightCurveStyleRunsAndArrives() {
        // exercises the full FFI path: Composer.curve(STRAIGHT) -> CReplannerConfig
        // -> Rust Spline::fit_with_modes(Straight). The auto must still plan + arrive.
        TempoAuto auto = Composer.startAt(START)
            .originAlliance(Alliance.NEUTRAL)
            .to(TARGET).curve(CurveStyle.STRAIGHT)
            .build();
        assertEquals(CurveStyle.STRAIGHT, auto.segmentsView().get(0).curveStyle());
        RunResult r = run(auto, 0.1);
        assertTrue(distToTarget(r.finalPose()) < 0.15,
            "straight-curve auto should arrive, off by " + distToTarget(r.finalPose()));
    }

    @Test
    void untilTriggerEndsSegmentEarly() {
        // a far target the robot would take seconds to reach; the until-trigger
        // flips at ~0.4 s, so the segment must end early, far from the waypoint
        // and without a timeout or tolerance arrival.
        boolean[] stop = {false};
        Point2d FAR = new Point2d(18.0, 10.0); // ~13 m from START
        TempoAuto auto = Composer.startAt(START)
            .originAlliance(Alliance.NEUTRAL)
            .to(FAR).endWhen(() -> stop[0])
            .build();

        CorePose pose = START;
        double t = 0.0;
        boolean completed = false;
        while (t < SAFETY_MAX_S) {
            CoreSpeeds cmd = auto.tick(pose, t);
            commands(auto.drainPendingScheduleCommands());
            TempoAuto.Phase phase = auto.phase();
            if (phase == TempoAuto.Phase.PRE_BLOCKING || phase == TempoAuto.Phase.POST_BLOCKING) {
                commands(auto.drainPendingBlockingCommands());
                auto.notifyBlockingDone(t);
            }
            if (t >= 0.4) stop[0] = true; // sensor "event" fires
            double cos = Math.cos(pose.headingRad()), sin = Math.sin(pose.headingRad());
            double fvx = cmd.vxMps() * cos - cmd.vyMps() * sin;
            double fvy = cmd.vxMps() * sin + cmd.vyMps() * cos;
            pose = new CorePose(pose.xM() + fvx * TICK_S, pose.yM() + fvy * TICK_S,
                pose.headingRad() + cmd.omegaRadPs() * TICK_S);
            if (auto.isComplete(t)) { completed = true; break; }
            t += TICK_S;
        }
        assertTrue(completed, "auto should complete via the until-trigger");
        assertTrue(t < 2.0, "should end shortly after the trigger fires, got t=" + t);
        double dFar = Math.hypot(pose.xM() - FAR.xM(), pose.yM() - FAR.yM());
        assertTrue(dFar > 5.0, "should NOT have reached the far waypoint (early exit), off by " + dFar);
    }
}
