package com.tempo.sim;

import com.tempo.config.TestConfigs;
import static com.tempo.TestPoses.wpiPose;

import edu.wpi.first.math.geometry.Rotation2d;

import edu.wpi.first.math.geometry.Pose2d;

import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.Seconds;
import static org.junit.jupiter.api.Assertions.*;

import com.tempo.Alliance;
import com.tempo.Composer;
import com.tempo.Field;
import com.tempo.internal.Point2d;
import com.tempo.Tempo;
import com.tempo.ReplanSettings;
import com.tempo.TrajectoryConstraints;
import com.tempo.FollowerGains;
import com.tempo.config.RobotFootprint;
import com.tempo.config.TempoConfig;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/** {@link SimRun} / {@link SimAssert} (whole-route headless sim) and {@link Field}. */
class SimRunTest {

    private static final String PACK = """
        [meta]
        name = "SimRun"
        year = 2026
        schemaVersion = 1
        tempoVersion = "^1.0"
        [field]
        lengthM = 20.0
        widthM = 16.0
        origin = "alwaysBlue"

        [[field.zones]]
        id = "midZone"
        type = "rectangle"
        minM = [8.0, 6.0]
        maxM = [12.0, 10.0]

        [mirroring.alliance]
        strategy = "centerRotate"
        fieldCenterM = [10.0, 8.0]
        [mirroring.naming]
        allianceSwaps = []
        symmetrySwaps = []
        """;

    private Path packPath;

    @BeforeEach
    void setUp() throws IOException {
        packPath = Files.createTempFile("tempo-simrun-", ".toml");
        Files.writeString(packPath, PACK);
        Tempo.configureForTesting(
            TestConfigs.exact(
                ReplanSettings.defaults(),
                TrajectoryConstraints.defaults(),
                FollowerGains.defaults(),
                RobotFootprint.circle(0.4)),
            packPath);
    }

    @AfterEach
    void tearDown() throws IOException {
        Tempo.resetForTesting();
        Files.deleteIfExists(packPath);
    }

    private static Composer twoLegRoute() {
        return Composer.startAt(wpiPose(2.0, 8.0, 0.0))
            .originAlliance(Alliance.NEUTRAL)
            .to(new edu.wpi.first.math.geometry.Translation2d(6.0, 8.0))
            .to(new edu.wpi.first.math.geometry.Translation2d(6.0, 12.0));
    }

    @Test
    void simRunDrivesTheWholeRouteAndRecordsFrames() {
        SimRun run = SimRun.of(twoLegRoute()).go();
        assertTrue(run.duration() > 0.5, "route should take real time");
        assertFalse(run.frames().isEmpty());
        assertTrue(
            Math.hypot(run.finalPose().getX() - 6.0, run.finalPose().getY() - 12.0) < 0.5,
            "should end at the route's last target, got " + run.finalPose());
        assertTrue(run.maxError() < 0.5, "perfect robot should track tightly");
    }

    @Test
    void realismDegradesTrackingButStillArrives() {
        SimRun run = SimRun.of(twoLegRoute()).withRealism(Realism.typical()).go();
        assertTrue(
            Math.hypot(run.finalPose().getX() - 6.0, run.finalPose().getY() - 12.0) < 1.0,
            "realism should not prevent arrival, got " + run.finalPose());
    }

    @Test
    void simAssertPassesGenerousBoundsAndFailsImpossibleOnes() {
        assertDoesNotThrow(() -> SimAssert.that(twoLegRoute())
            .finishesWithin(Seconds.of(30))
            .staysWithin(Meters.of(1.0))
            .endsWithin(Meters.of(0.5))
            .check());

        AssertionError tooFast = assertThrows(AssertionError.class,
            () -> SimAssert.that(twoLegRoute()).finishesWithin(Seconds.of(0.1)).check());
        assertTrue(tooFast.getMessage().contains("bound"), tooFast.getMessage());
    }

    @Test
    void simRunGatesArrivalOnHeadingTheSameWayTheRobotDoes() {
        // SimRun gates arrival on heading as well as distance, the same way com.tempo.wpi.RouteCommand
        // does, so a route that passes here does not hang on the field. A loose
        // arriveWithin separates the two: translation is satisfied 0.6 m out, long before
        // the rotation profile has finished turning.
        Composer route = Composer.startAt(wpiPose(2.0, 8.0, 0.0))
            .originAlliance(Alliance.NEUTRAL)
            .to(new Pose2d(
                12.0, 8.0, edu.wpi.first.math.geometry.Rotation2d.fromDegrees(90.0)))
            .arriveWithin(Meters.of(0.6), edu.wpi.first.units.Units.Degrees.of(3.0));

        SimRun run = SimRun.of(route).go();
        double headingErrDeg = Math.toDegrees(Math.abs(Math.atan2(
            Math.sin(run.finalPose().getRotation().getRadians() - Math.PI / 2.0),
            Math.cos(run.finalPose().getRotation().getRadians() - Math.PI / 2.0))));
        assertTrue(headingErrDeg <= 3.0 + 1e-6,
            "SimRun ended the leg " + headingErrDeg + "° off the authored heading; the"
                + " robot's own arrival check would still be waiting");
    }

    /** a command that answers to a name, without WPILib's HAL-backed withName wrapper. */
    private static edu.wpi.first.wpilibj2.command.Command named(String name) {
        edu.wpi.first.wpilibj2.command.Command command =
            edu.wpi.first.wpilibj2.command.Commands.none();
        command.setName(name);
        return command;
    }

    /**
     * SimRun records the hooks a route schedules (runBefore, runDuring, run on both a
     * progress and a matchTime condition, and runAfter), each with the phase it fired in
     * and in the order they fired.
     *
     * <p>robot-code/testing-autos.mdx presents SimRun/SimAssert as the way to test autos, so a
     * trigger the recorder drops is a trigger no route test can reach. The commands
     * themselves do not execute; what is recorded is the schedule decision, which is what
     * an author asserts on.
     */
    @Test
    void simRunRecordsWhichHooksFiredAndInWhatOrder() {
        Composer route = Composer.startAt(wpiPose(2.0, 8.0, 0.0))
            .originAlliance(Alliance.NEUTRAL)
            .to(new edu.wpi.first.math.geometry.Translation2d(12.0, 8.0))
            .runBefore(named("deploy"))
            .run(0, 1, named("intake"))
            .run(com.tempo.Condition.progress(0.75), named("aim"))
            .run(com.tempo.Condition.matchTime(Seconds.of(0.5)), named("spinUp"))
            .runAfter(named("shoot"));

        SimRun run = SimRun.of(route).go();

        assertTrue(run.firedAny("deploy"), "runBefore must be recorded");
        assertTrue(run.firedAny("intake"), "runDuring must be recorded");
        assertTrue(run.firedAny("aim"), "a progress trigger must be recorded");
        assertTrue(run.firedAny("spinUp"), "a matchTime trigger must be recorded");
        assertTrue(run.firedAny("shoot"), "runAfter must be recorded");
        assertFalse(run.firedAny("neverAuthored"));

        // the phase each hook belongs to is what distinguishes runBefore from runAfter.
        assertEquals(com.tempo.TempoAuto.Phase.PRE_BLOCKING,
            run.fired().stream().filter(f -> f.name().equals("deploy"))
                .findFirst().orElseThrow().phase());
        assertEquals(com.tempo.TempoAuto.Phase.POST_BLOCKING,
            run.fired().stream().filter(f -> f.name().equals("shoot"))
                .findFirst().orElseThrow().phase());

        // the documented phase order holds end to end.
        assertDoesNotThrow(() -> SimAssert.that(route)
            .firesInOrder("deploy", "intake", "aim", "shoot")
            .neverFires("neverAuthored")
            .check());

        AssertionError missing = assertThrows(AssertionError.class,
            () -> SimAssert.that(route).fires("neverAuthored").check());
        assertTrue(missing.getMessage().contains("never fired"), missing.getMessage());

        AssertionError outOfOrder = assertThrows(AssertionError.class,
            () -> SimAssert.that(route).firesInOrder("shoot", "deploy").check());
        assertTrue(outOfOrder.getMessage().contains("out of order"), outOfOrder.getMessage());
    }

    @Test
    void aFailedPhysicsStepFailsTheRunInsteadOfRepeatingATick() {
        // the core reports 0 from tempo_sim_physics_step only after a panic inside
        // the step, which leaves the output buffer holding the previous tick.
        // Python and C++ fail the run on the same status.
        assertDoesNotThrow(() -> SimRun.requireStepped((byte) 1));
        com.tempo.TempoException failure = assertThrows(
            com.tempo.TempoException.class, () -> SimRun.requireStepped((byte) 0));
        assertTrue(failure.getMessage().startsWith("tempo: sim physics step failed: "),
            failure.getMessage());
    }

    @Test
    void fieldIsOneNounOverThePack() {
        assertEquals(20.0, Field.length());
        assertEquals(16.0, Field.width());
        assertEquals(10.0, Field.center().getX());
        assertTrue(Field.contains("midZone", new edu.wpi.first.math.geometry.Translation2d(10.0, 8.0)));
        assertFalse(Field.contains("midZone", new edu.wpi.first.math.geometry.Translation2d(1.0, 1.0)));
        edu.wpi.first.math.geometry.Translation2d mirrored =
            Field.mirror(new edu.wpi.first.math.geometry.Translation2d(2.0, 8.0));
        assertEquals(18.0, mirrored.getX(), 1e-9, "centerRotate mirrors across the center");
        assertEquals(8.0, mirrored.getY(), 1e-9);
    }

    /**
     * a simulated arriveWith command reaches its waypoint (robot-code/arrive-with.mdx): SimRun
     * records the command at the handover, places the robot at the waypoint at rest, and the
     * next leg drives from there to the route's end.
     */
    @Test
    void anArriveWithLegEndsAtTheWaypointAndTheNextLegStartsThere() {
        Composer route = Composer.startAt(wpiPose(2.0, 8.0, 0.0))
            .originAlliance(Alliance.NEUTRAL)
            .to(new Pose2d(6.0, 8.0, Rotation2d.fromDegrees(30.0)))
            .arriveWith(0.75, named("align"))
            .to(new edu.wpi.first.math.geometry.Translation2d(6.0, 12.0));

        SimRun run = SimRun.of(route).go();

        assertTrue(run.firedAny("align"), "the arriveWith command must be recorded");
        // the frame after the handover holds the robot at the waypoint, at its end heading.
        boolean atWaypoint = false;
        for (SimRun.Frame frame : run.frames()) {
            Pose2d pose = frame.pose();
            if (Math.hypot(pose.getX() - 6.0, pose.getY() - 8.0) < 0.05) {
                assertEquals(30.0, pose.getRotation().getDegrees(), 3.0,
                    "the robot arrives at the leg's end heading");
                atWaypoint = true;
                break;
            }
        }
        assertTrue(atWaypoint, "the robot never stood at the arriveWith waypoint");
        assertTrue(
            Math.hypot(run.finalPose().getX() - 6.0, run.finalPose().getY() - 12.0) < 0.1,
            "should end at the route's last target, got " + run.finalPose());
    }

    /**
     * placing the robot at an arriveWith waypoint moves it without the follower: the frame of
     * the placement measures its error from where the robot handed over, and the run's clock
     * goes on from the handover, whether a leg follows or the route ends there. All three
     * bindings pin this.
     */
    @org.junit.jupiter.params.ParameterizedTest
    @org.junit.jupiter.params.provider.ValueSource(booleans = {false, true})
    void theArriveWithPlacementIsNotTrackingErrorAndTimeGoesOn(boolean last) {
        Composer route = Composer.startAt(wpiPose(2.0, 8.0, 0.0))
            .originAlliance(Alliance.NEUTRAL)
            .to(new Pose2d(6.0, 8.0, Rotation2d.fromDegrees(30.0)))
            .arriveWith(0.75, named("align"));
        if (!last) {
            route.to(new edu.wpi.first.math.geometry.Translation2d(6.0, 12.0));
        }

        SimRun run = SimRun.of(route).go();

        double handover = run.firstFiredAt("align");
        List<SimRun.Frame> frames = run.frames();
        for (int i = 1; i < frames.size(); i++) {
            assertTrue(frames.get(i).timeS() > frames.get(i - 1).timeS(),
                "frame times must increase, got " + frames.get(i - 1).timeS() + " then "
                    + frames.get(i).timeS());
        }
        assertTrue(run.duration() > handover, "the run ended before its handover");
        // the handover sits a quarter of the 4 m leg (1 m) short of the waypoint.
        assertTrue(run.maxError() < 0.1, "max error " + run.maxError());
    }
}
