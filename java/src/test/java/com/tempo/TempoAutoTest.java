package com.tempo;

import com.tempo.config.TestConfigs;
import static com.tempo.testcommands.TestCommands.*;

import static com.tempo.TestPoses.wpiPose;

import com.tempo.internal.CoreSpeeds;

import com.tempo.internal.CorePose;

import com.tempo.internal.Point2d;

import static edu.wpi.first.units.Units.Seconds;
import com.tempo.config.RobotFootprint;
import com.tempo.config.TempoConfig;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;

import static org.junit.jupiter.api.Assertions.*;

/**
 * tests for the TempoAuto runtime: multi-segment execution, junctions,
 * waits, timeouts, cancellation. Hook tests (runBefore/runDuring/runAfter
 * with WPILib Commands) live in tests/robot/java_sim; they require a
 * CommandScheduler running in a sim/robot context.
 */
class TempoAutoTest {

    private static final double TICK_S = 0.02;
    private static final double SAFETY_MAX_S = 30.0;

    private static final String SIMPLE_PACK = """
        [meta]
        name = "AutoTest"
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

    private static final Point2d NORTH = new Point2d(10.0, 15.0);
    private static final Point2d EAST = new Point2d(15.0, 10.0);

    private static TempoConfig makeTestConfig() {
        return TestConfigs.exact(
            ReplanSettings.defaults(),
            TrajectoryConstraints.defaults(),
            FollowerGains.defaults(),
            RobotFootprint.circle(0.46));
    }

    @BeforeEach
    void setUp() throws IOException {
        Path tmp = Files.createTempFile("auto-test-", ".toml");
        Files.writeString(tmp, SIMPLE_PACK);
        Tempo.configureForTesting(makeTestConfig(), tmp);
    }

    @AfterEach
    void cleanup() {
        Tempo.resetForTesting();
    }

    private record RunResult(CorePose finalPose, double durationS) {}

    /**
     * Drive the auto through tick() until completion or safety cap. Auto-
     * advances past empty PRE_BLOCKING / POST_BLOCKING phases since these
     * unit tests don't use real WPILib commands.
     */
    private RunResult runToCompletion(TempoAuto auto, CorePose startPose) {
        CorePose pose = startPose;
        double t = 0.0;
        while (!auto.isComplete(t) && t < SAFETY_MAX_S) {
            CoreSpeeds cmd = auto.tick(pose, t);

            // Drain (and ignore) any pending fire-and-forget commands.
            commands(auto.drainPendingScheduleCommands());

            // Auto-advance past empty blocking phases (no Commands to await).
            TempoAuto.Phase phase = auto.phase();
            if (phase == TempoAuto.Phase.PRE_BLOCKING
                    || phase == TempoAuto.Phase.POST_BLOCKING) {
                commands(auto.drainPendingBlockingCommands());
                auto.notifyBlockingDone(t);
            }

            double cos = Math.cos(pose.headingRad());
            double sin = Math.sin(pose.headingRad());
            double fvx = cmd.vxMps() * cos - cmd.vyMps() * sin;
            double fvy = cmd.vxMps() * sin + cmd.vyMps() * cos;
            pose = new CorePose(
                pose.xM() + fvx * TICK_S,
                pose.yM() + fvy * TICK_S,
                pose.headingRad() + cmd.omegaRadPs() * TICK_S
            );
            t += TICK_S;
        }
        return new RunResult(pose, t);
    }

    @Test
    void singleSegmentDrivesToTarget() {
        CorePose start = new CorePose(5.0, 10.0, 0.0);
        TempoAuto auto = Composer.startAt(start)
            .originAlliance(Alliance.NEUTRAL)
            .to(EAST)
            .build();

        RunResult r = runToCompletion(auto, start);

        assertTrue(auto.isComplete(r.durationS()), "should be complete");
        assertTrue(r.durationS() < SAFETY_MAX_S, "should not hit safety cap");
        assertTrue(Math.abs(r.finalPose().xM() - 15.0) < 0.2,
            "final x should be near 15.0, got " + r.finalPose().xM());
        assertTrue(Math.abs(r.finalPose().yM() - 10.0) < 0.2,
            "final y should be near 10.0, got " + r.finalPose().yM());
    }

    @Test
    void notStartedBeforeFirstTick() {
        TempoAuto auto = Composer.startAt(wpiPose(5.0, 10.0, 0.0))
            .originAlliance(Alliance.NEUTRAL)
            .to(EAST)
            .build();
        assertEquals(-1, auto.currentSegment());
        assertFalse(auto.isComplete(0.0));
    }

    @Test
    void multiSegmentSmoothJunction() {
        CorePose start = new CorePose(5.0, 10.0, 0.0);
        TempoAuto auto = Composer.startAt(start)
            .originAlliance(Alliance.NEUTRAL)
            .to(EAST)
            .to(NORTH)
            .build();

        RunResult r = runToCompletion(auto, start);
        assertTrue(auto.isComplete(r.durationS()));
        assertTrue(Math.abs(r.finalPose().xM() - 10.0) < 0.4);
        assertTrue(Math.abs(r.finalPose().yM() - 15.0) < 0.4);
    }

    @Test
    void waitJunctionPausesRobot() {
        CorePose start = new CorePose(5.0, 10.0, 0.0);
        TempoAuto auto = Composer.startAt(start)
            .originAlliance(Alliance.NEUTRAL)
            .to(EAST).arrival(Arrival.pause(Seconds.of(2.0)))
            .to(NORTH)
            .build();

        RunResult r = runToCompletion(auto, start);
        assertTrue(auto.isComplete(r.durationS()));
        // wait of 2s should noticeably extend the run (~10m at 5m/s plus 2s wait).
        assertTrue(r.durationS() > 3.5, "with 2s wait, total should exceed 3.5s, got " + r.durationS());
    }

    @Test
    void timeoutEndsSegmentEarly() {
        CorePose start = new CorePose(5.0, 10.0, 0.0);
        TempoAuto auto = Composer.startAt(start)
            .originAlliance(Alliance.NEUTRAL)
            .to(EAST).giveUpAfter(Seconds.of(0.5))
            .build();

        RunResult r = runToCompletion(auto, start);
        // the 10 m leg gives up at 0.5 s, then the robot stops within the leg's
        // acceleration limit: at most 5 m/s down at 6 m/s^2
        assertTrue(r.durationS() < 0.5 + 5.0 / 6.0 + 0.04,
            "timeout should end segment early, got " + r.durationS());
        assertTrue(r.finalPose().xM() < 10.0, "the robot drove the whole leg: " + r.finalPose());
    }

    @Test
    void cancelStopsAuto() {
        CorePose start = new CorePose(5.0, 10.0, 0.0);
        TempoAuto auto = Composer.startAt(start)
            .originAlliance(Alliance.NEUTRAL)
            .to(EAST)
            .to(NORTH)
            .build();

        auto.tick(start, 0.0);
        // Drive past PRE_BLOCKING.
        commands(auto.drainPendingBlockingCommands());
        auto.notifyBlockingDone(0.0);
        auto.tick(start, 0.02);
        assertFalse(auto.isComplete(0.04));

        auto.cancel();
        assertTrue(auto.isComplete(0.04));

        CoreSpeeds cmd = auto.tick(start, 0.10);
        assertEquals(0.0, cmd.vxMps());
        assertEquals(0.0, cmd.vyMps());
        assertEquals(0.0, cmd.omegaRadPs());
    }

    @Test
    void cancelBeforeFirstTickWorks() {
        TempoAuto auto = Composer.startAt(wpiPose(5.0, 10.0, 0.0))
            .originAlliance(Alliance.NEUTRAL)
            .to(EAST)
            .build();

        auto.cancel();
        assertTrue(auto.isComplete(0.0));
    }

    @Test
    void resetOdometryDefaultsFalse() {
        TempoAuto auto = Composer.startAt(wpiPose(5.0, 10.0, 0.0))
            .originAlliance(Alliance.NEUTRAL)
            .to(EAST)
            .build();
        assertFalse(auto.resetOdometry(),
            ".resetOdometry() default should be false");
    }

    @Test
    void resetOdometryFlagPropagates() {
        TempoAuto auto = Composer.startAt(wpiPose(5.0, 10.0, 0.0))
            .originAlliance(Alliance.NEUTRAL)
            .resetOdometry(true)
            .to(EAST)
            .build();
        assertTrue(auto.resetOdometry());
    }

    /**
     * build a one-leg route on {@code control} and tick it into DRIVING, so the
     * segment accessors have a current segment to answer about.
     */
    private TempoAuto drivingLeg(Control control) {
        return driving(Composer.startAt(wpiPose(5.0, 10.0, 0.0))
            .originAlliance(Alliance.NEUTRAL)
            .to(EAST).control(control)
            .build());
    }

    /** tick {@code auto} from its start into DRIVING. */
    private TempoAuto driving(TempoAuto auto) {
        CorePose pose = new CorePose(5.0, 10.0, 0.0);
        for (int i = 0; i < 20 && auto.phase() != TempoAuto.Phase.DRIVING; i++) {
            auto.tick(pose, i * TICK_S);
            commands(auto.drainPendingScheduleCommands());
            if (auto.phase() == TempoAuto.Phase.PRE_BLOCKING
                    || auto.phase() == TempoAuto.Phase.POST_BLOCKING) {
                commands(auto.drainPendingBlockingCommands());
                auto.notifyBlockingDone(i * TICK_S);
            }
        }
        assertEquals(TempoAuto.Phase.DRIVING, auto.phase(), "leg should be driving by now");
        return auto;
    }

    @Test
    void headingCoupledLawsHaveNoDeterminateEndHeading() {
        // DIFFERENTIAL puts the chassis on the path tangent without reading the
        // segment's rotation profile, so there is no authored heading for an arrival
        // check to be "within"; a heading gate on that law holds the robot short of
        // its target indefinitely. TRAJECTORY tracks the baked profile, so it carries
        // the heading gate.
        for (Control.Base coupled :
                java.util.List.of(Control.Base.DIFFERENTIAL)) {
            try (TempoAuto auto = drivingLeg(Control.ofBase(coupled, 2.0, 0.6))) {
                assertTrue(auto.currentTargetHeadingRad().isEmpty(),
                    coupled + " faces where it drives; it has no end heading to be within");
            }
        }
        for (Control.Base tracked :
                java.util.List.of(Control.Base.TRAJECTORY)) {
            try (TempoAuto auto = drivingLeg(Control.ofBase(tracked, 0.5, 0.0))) {
                assertEquals(0.0, auto.currentTargetHeadingRad().orElseThrow(), 1e-9,
                    tracked + " tracks the baked heading profile; the gate must stay");
            }
        }
    }

    @Test
    void arrivalGateIgnoresHeadingOnlyForHeadingCoupledLaws() {
        // the same rule through the predicate the robot runs: a pose on target but
        // 20 degrees off the authored heading arrives on DIFFERENTIAL and does not on
        // the trajectory follower.
        CorePose onTargetTurned = new CorePose(EAST.xM(), EAST.yM(), Math.toRadians(-20.0));
        double transTol = Tempo.config().defaultTranslationToleranceM();
        double rotTol = Tempo.config().defaultRotationToleranceRad();

        try (TempoAuto differential = drivingLeg(Control.ofBase(Control.Base.DIFFERENTIAL, 2.0, 0.6))) {
            assertTrue(differential.arrivedByTolerance(onTargetTurned, transTol, rotTol),
                "a DIFFERENTIAL leg on its target has arrived; its heading is the tangent");
        }
        try (TempoAuto trajectory = drivingLeg(Control.standard())) {
            assertFalse(trajectory.arrivedByTolerance(onTargetTurned, transTol, rotTol),
                "a trajectory leg still has to finish its rotation");
        }
    }

    @Test
    void aNaNPoseSampleNeverArrives() {
        // a NaN coordinate makes the distance NaN, which is within no tolerance. On a leg
        // with no heading goal nothing is checked after the distance, so a NaN let through
        // would end the leg on one bad odometry sample.
        double transTol = Tempo.config().defaultTranslationToleranceM();
        double rotTol = Tempo.config().defaultRotationToleranceRad();
        try (TempoAuto differential = drivingLeg(Control.ofBase(Control.Base.DIFFERENTIAL, 2.0, 0.6))) {
            assertFalse(differential.arrivedByTolerance(
                new CorePose(Double.NaN, EAST.yM(), 0.0), transTol, rotTol));
            assertFalse(differential.arrivedByTolerance(
                new CorePose(EAST.xM(), Double.NaN, 0.0), transTol, rotTol));
            assertTrue(differential.arrivedByTolerance(
                new CorePose(EAST.xM(), EAST.yM(), 0.0), transTol, rotTol));
        }
    }

    @Test
    void aLegFacingATargetReactivelyHasNoDeterminateEndHeading() {
        // .aimTarget(point) turns toward the point on every tick while the rotation profile
        // holds the start heading. Gating arrival on that held heading would keep the leg
        // from ever arriving by tolerance; Composer.freeze reads the same leg as having no
        // exit heading.
        double transTol = Tempo.config().defaultTranslationToleranceM();
        double rotTol = Tempo.config().defaultRotationToleranceRad();
        try (TempoAuto facing = driving(Composer.startAt(wpiPose(5.0, 10.0, 0.0))
                .originAlliance(Alliance.NEUTRAL)
                .to(EAST).aimTarget(new edu.wpi.first.math.geometry.Translation2d(10.0, 18.0))
                .build())) {
            assertTrue(facing.currentTargetHeadingRad().isEmpty());
            double towardAim = Math.atan2(18.0 - EAST.yM(), 10.0 - EAST.xM());
            assertTrue(facing.arrivedByTolerance(
                new CorePose(EAST.xM(), EAST.yM(), towardAim), transTol, rotTol),
                "on target and facing the aim point is arrived");
        }
    }

    @Test
    void aHoldLegAfterAReactiveAimArrivesOnTheHeadingTheAimLeft() {
        // a leg with no rotation holds the heading it starts at. After a reactive aim
        // that is the heading the aim left the robot at, which only the core knows, so
        // arrival asks it rather than holding the route's pre-aim heading.
        double transTol = Tempo.config().defaultTranslationToleranceM();
        double rotTol = Tempo.config().defaultRotationToleranceRad();
        try (TempoAuto auto = Composer.startAt(wpiPose(5.0, 10.0, 0.0))
                .originAlliance(Alliance.NEUTRAL)
                .to(new Point2d(10.0, 10.0))
                    .aimTarget(new edu.wpi.first.math.geometry.Translation2d(10.0, 14.0))
                    .arrival(Arrival.STOP)
                .to(new Point2d(14.0, 10.0))
                .build()) {
            CorePose pose = new CorePose(5.0, 10.0, 0.0);
            double now = 0.0;
            for (int i = 0; i < 1000 && auto.currentSegment() < 1; i++, now += TICK_S) {
                CoreSpeeds cmd = auto.tick(pose, now);
                commands(auto.drainPendingScheduleCommands());
                if (auto.phase() == TempoAuto.Phase.PRE_BLOCKING
                        || auto.phase() == TempoAuto.Phase.POST_BLOCKING) {
                    commands(auto.drainPendingBlockingCommands());
                    auto.notifyBlockingDone(now);
                } else if (auto.phase() == TempoAuto.Phase.DRIVING
                        && auto.arrivedByTolerance(pose, transTol, rotTol)) {
                    auto.notifySegmentArrivedByTolerance(now);
                }
                double c = Math.cos(pose.headingRad());
                double s = Math.sin(pose.headingRad());
                pose = new CorePose(
                    pose.xM() + (cmd.vxMps() * c - cmd.vyMps() * s) * TICK_S,
                    pose.yM() + (cmd.vxMps() * s + cmd.vyMps() * c) * TICK_S,
                    pose.headingRad() + cmd.omegaRadPs() * TICK_S);
            }
            assertEquals(1, auto.currentSegment());
            assertTrue(Math.abs(pose.headingRad()) > 0.3, "the aim turned the robot");
            java.util.OptionalDouble held = auto.currentTargetHeadingRad();
            assertTrue(held.isPresent());
            assertEquals(0.0, Math.IEEEremainder(held.getAsDouble() - pose.headingRad(),
                2.0 * Math.PI), 0.05);
        }
    }
}
