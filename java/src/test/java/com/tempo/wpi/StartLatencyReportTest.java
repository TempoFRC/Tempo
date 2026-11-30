package com.tempo.wpi;

import com.tempo.config.TestConfigs;
import static com.tempo.TestPoses.wpiPose;


import edu.wpi.first.math.geometry.Pose2d;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.tempo.Alliance;
import com.tempo.Composer;
import com.tempo.FollowerGains;
import com.tempo.ReplanSettings;
import com.tempo.Tempo;
import com.tempo.TempoAuto;
import com.tempo.TrajectoryConstraints;
import com.tempo.config.RobotFootprint;
import com.tempo.config.TempoConfig;
import edu.wpi.first.wpilibj2.command.Subsystem;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.OptionalDouble;
import java.util.concurrent.atomic.AtomicReference;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/**
 * Enable-to-motion timing spans and plan-source reporting.
 *
 * <p>Microsecond measurements display as milliseconds with magnitude-dependent precision,
 * retaining both sub-millisecond spans and 25.5 ms overruns. The source token distinguishes
 * warm adoption, live plans, pending plans, and {@code no plan}.
 *
 * <p>without HAL natives, these tests use the {@code initialize()} clock overload and
 * {@link RouteCommand#firstTickLine}.
 */
class StartLatencyReportTest {

    private static final String PACK = """
        [meta]
        name = "StartLatency"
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

    private Path packPath;

    @BeforeEach
    void setUp() throws IOException {
        packPath = Files.createTempFile("tempo-start-latency-", ".toml");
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

    private static Composer route() {
        return Composer.startAt(wpiPose(2.0, 10.0, 0.0))
            .originAlliance(Alliance.NEUTRAL)
            .to(8.0, 10.0);
    }

    /** a command whose start-pose publish is a no-op, since NT has no native here. */
    private static final class HeadlessCommand extends RouteCommand {
        HeadlessCommand(java.util.function.Consumer<Pose2d> poseSetter,
            java.util.function.Supplier<TempoAuto> autoFactory) {
            super(new Subsystem() {}, Pose2d::new, poseSetter,
                ignored -> {}, autoFactory, ResetPolicy.FORCE_RESET);
        }
    }

    /**
     * The init span covers all of {@code initialize()}, including alliance resolution,
     * the robot's odometry reset and the JVM's first NT struct publisher. Together these
     * account for a 25 ms cold start; runtime creation alone omits them.
     *
     * <p>The assertion inside the pose-reset callback checks that init cost remains
     * unavailable until initialization finishes.
     */
    @Test
    void theInitSpanCoversTheTeamsOwnPoseResetInsteadOfClosingBeforeIt() throws Exception {
        AtomicReference<OptionalDouble> seenDuringReset = new AtomicReference<>();
        Composer route = route();
        try (TempoAuto runtime = com.tempo.internal.ComposerAccess.newRuntime(route)) {
            HeadlessCommand[] holder = new HeadlessCommand[1];
            HeadlessCommand command = new HeadlessCommand(
                pose -> {
                    seenDuringReset.set(holder[0].initMicros());
                    sleepMillis(5);
                },
                () -> runtime);
            holder[0] = command;

            command.initialize(0.0);

            assertEquals(OptionalDouble.empty(), seenDuringReset.get(),
                "the init span must still be open while the pose reset runs");
            assertTrue(command.initMicros().orElseThrow() >= 4_000.0,
                "a 5 ms odometry reset has to show up in init, got "
                    + command.initMicros().orElseThrow() + " us");
            assertTrue(command.poseResetMicros().orElseThrow() >= 4_000.0,
                "the team's callback is broken out so it is not read as Tempo being slow");
            assertTrue(
                command.initMicros().orElseThrow() >= command.poseResetMicros().orElseThrow(),
                "the reset is part of init, not something alongside it");
        }
    }

    /** a run that does not reset odometry still reports a defined, zero, callback cost. */
    @Test
    void aRunThatDoesNotResetOdometryReportsZeroRatherThanNothing() throws Exception {
        Composer route = route();
        try (TempoAuto runtime = com.tempo.internal.ComposerAccess.newRuntime(route)) {
            RouteCommand command = new RouteCommand(
                new Subsystem() {}, Pose2d::new,
                pose -> { throw new AssertionError("no reset was asked for"); },
                ignored -> {}, () -> runtime, RouteCommand.ResetPolicy.FORCE_NO_RESET) {
            };

            command.initialize(0.0);

            assertEquals(0.0, command.poseResetMicros().orElseThrow());
            assertTrue(command.initMicros().orElseThrow() > 0.0);
        }
    }

    /**
     * the plan-source token reports what the core decided the first leg drives, and before it
     * has decided, whether there is a plan: a route with no trajectory reads "no plan" rather
     * than "live plan", the only console output an unplannable route produces.
     */
    @Test
    void theTokenNamesWhatTheCoreDroveOrWhetherThereIsAPlanYet() {
        assertEquals("live plan",
            RouteCommand.planSource(0, 250, TempoAuto.Phase.DRIVING));
        // goal in an obstacle, start in an obstacle, goal in an avoid region: every leg is
        // skipped, no replanner is installed, so the sampled path is empty and the auto is
        // already done.
        assertEquals("no plan",
            RouteCommand.planSource(0, 0, TempoAuto.Phase.DONE));
        // ...and a route still driving with nothing to follow is no better.
        assertEquals("no plan",
            RouteCommand.planSource(0, 0, TempoAuto.Phase.DRIVING));
        // a leg with a runBefore hook parks its proven plan on the probe and spends tick 1
        // blocking, so its empty sample is "not yet", not "never".
        assertEquals("plan pending",
            RouteCommand.planSource(0, 0, TempoAuto.Phase.PRE_BLOCKING));
        assertEquals("plan pending",
            RouteCommand.planSource(0, 0, TempoAuto.Phase.WAITING));
        assertEquals("warm-adopted plan",
            RouteCommand.planSource(1, 250, TempoAuto.Phase.DRIVING));
        // a live plan says why the warmed one was not taken, whatever the samples read
        assertEquals("live plan (start offset beyond tolerance)",
            RouteCommand.planSource(3, 250, TempoAuto.Phase.DRIVING));
        assertEquals("live plan (no warmed plan)",
            RouteCommand.planSource(2, 0, TempoAuto.Phase.WAITING));
    }

    /**
     * The complete line uses milliseconds, matching the 20 ms loop budget, at three
     * significant figures: 812 us and 340 us remain distinct as 0.812 ms and 0.340 ms,
     * and a 25532 us cold start reads as 25.5 ms.
     */
    @Test
    void theLineReadsInMillisecondsAndStillResolvesASubMillisecondSpan() {
        String line =
            RouteCommand.firstTickLine(340.0, 12.0, 812.0, 0, 250, TempoAuto.Phase.DRIVING);

        assertEquals(
            "[Tempo] first tick 0.812 ms (init 0.340 ms, odometry reset 0.012 ms, live plan, "
                + "phase DRIVING)",
            line);
        assertFalse(line.contains(" 0 ms"), "sub-millisecond spans must survive the report");
        assertFalse(line.contains(" us"), "the line is in milliseconds now");

        // a cold start: the overrun has to be legible as one at a glance.
        assertEquals(
            "[Tempo] first tick 0.091 ms (init 25.5 ms, odometry reset 22.1 ms, no plan, "
                + "phase DONE)",
            RouteCommand.firstTickLine(25532.0, 22100.0, 91.0, 0, 0, TempoAuto.Phase.DONE));

        // Past 100 ms the fraction stops meaning anything; past a second it must not go
        // scientific on a console someone is reading between matches.
        assertEquals(
            "[Tempo] first tick 998 ms (init 4.06 ms, odometry reset 0.500 ms, live plan, "
                + "phase DRIVING)",
            RouteCommand.firstTickLine(
                4060.0, 500.0, 998_000.0, 0, 250, TempoAuto.Phase.DRIVING));
    }

    private static void sleepMillis(long millis) {
        try {
            Thread.sleep(millis);
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
            throw new AssertionError(e);
        }
    }
}
