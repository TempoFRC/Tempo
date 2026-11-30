package com.tempo.wpi;

import com.tempo.config.TestConfigs;
import static com.tempo.TestPoses.wpiPose;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.tempo.Alliance;
import com.tempo.Composer;
import com.tempo.Condition;
import com.tempo.FollowerGains;
import com.tempo.ReplanSettings;
import com.tempo.Tempo;
import com.tempo.TrajectoryConstraints;
import com.tempo.config.RobotFootprint;
import com.tempo.config.TempoConfig;
import com.tempo.logging.TempoLogging;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.units.Units;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.Timer;
import java.lang.reflect.Field;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.function.LongSupplier;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

/**
 * a recorded run replayed the way AdvantageKit replays one: its log's timestamps installed as
 * the robot's time source ({@code RobotController.setTimeSource}, which AdvantageKit's
 * {@code Logger.start()} calls), and the pose each loop read handed back on the same loop.
 * Routes read the robot clock {@code Timer.getTimestamp()}, which follows that source, so the
 * replay commands the drivetrain, fires its hooks and logs exactly what the recorded run did.
 * The recorded loops are uneven, as a robot's are, so a replay on any other clock moves the
 * time-based hooks and the commanded speeds.
 */
class ReplayClockTest {
    private static final String PACK = """
        [meta]
        name = "ReplayClock"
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
    private static final Pose2d START = wpiPose(2.0, 2.0, 0.0);

    @TempDir Path scratch;
    private LongSupplier robotTimeSource;
    private double timeUnitsPerSecond;

    @BeforeEach
    void setUp() throws Exception {
        Path pack = scratch.resolve("pack.toml");
        Files.writeString(pack, PACK);
        Tempo.configureForTesting(TestConfigs.exact(ReplanSettings.defaults(),
            TrajectoryConstraints.defaults(), FollowerGains.defaults(),
            RobotFootprint.circle(0.2)), pack);
        com.tempo.internal.LiveAlliance.sourceForTesting(() -> Alliance.BLUE);
        robotTimeSource = timeSource();
        // RobotController.getTime counts microseconds on 2026 and nanoseconds on 2027.
        RobotController.setTimeSource(() -> 1_000_000_000L);
        timeUnitsPerSecond = 1e9 / Timer.getTimestamp();
    }

    @AfterEach
    void tearDown() {
        RobotController.setTimeSource(robotTimeSource);
        TempoLogging.off();
        Tempo.resetForTesting();
    }

    private static LongSupplier timeSource() throws ReflectiveOperationException {
        Field field = RobotController.class.getDeclaredField("m_timeSource");
        field.setAccessible(true);
        return (LongSupplier) field.get(null);
    }

    /** what one run read each loop, and everything it did with it. */
    private static final class Run {
        final List<Double> clockS = new ArrayList<>();
        final List<Pose2d> poses = new ArrayList<>();
        final List<String> outputs = new ArrayList<>();
    }

    /**
     * a two-route auto with hooks on the auto clock, run once on the harness physics with the
     * robot clock at {@code clockAt(loop)}; {@code replayed}, when given, supplies the pose each
     * loop reads in place of the physics.
     */
    private Run run(java.util.function.IntToDoubleFunction clockAt, Run replayed) {
        Run run = new Run();
        SetlistHarness harness = new SetlistHarness();
        try {
            Setlist.useRobotClockForTesting();
            harness.place(START);
            RobotController.setTimeSource(() -> Math.round(
                clockAt.applyAsDouble(harness.ticks.size()) * timeUnitsPerSecond));
            if (replayed != null) {
                harness.reported = truth -> replayed.poses.get(
                    Math.min(harness.ticks.size(), replayed.poses.size() - 1));
            }
            TempoLogging.pose(pose -> run.outputs.add("pose " + pose))
                .plannedPose(pose -> run.outputs.add("planned " + pose))
                .speeds(speeds -> run.outputs.add("speeds " + speeds))
                .plannedSpeeds(speeds -> run.outputs.add("plannedSpeeds " + speeds))
                .arrivals(arrival -> run.outputs.add("arrival " + arrival))
                .commands(command -> run.outputs.add("command " + command))
                .state(state -> run.outputs.add("state " + state))
                .apply();
            Composer first = Composer.startAt(START)
                .to(new Translation2d(6.0, 2.0))
                .to(new Translation2d(6.0, 5.0));
            Composer second = Composer.startAt(wpiPose(6.0, 5.0, 0.0))
                .to(new Translation2d(10.0, 5.0));
            Setlist auto = Setlist.named("replayed")
                .drive(first)
                .run(Condition.matchTime(Units.Seconds.of(0.71)),
                    (Runnable) () -> run.outputs.add("matchTime 0.71 on loop " + harness.ticks.size()))
                .drive(second)
                .run(Condition.matchTime(Units.Seconds.of(4.05)),
                    (Runnable) () -> run.outputs.add("matchTime 4.05 on loop " + harness.ticks.size()))
                .giveUpAfter(Units.Seconds.of(1.37))
                .runOnFailure(
                    (Runnable) () -> run.outputs.add("gave up on loop " + harness.ticks.size()));
            Setlist.CompiledRoutes compiled = auto.compiledRoutesForTesting();
            compiled.run().markStart(Timer.getTimestamp());
            for (int step = 0; step < compiled.steps().size(); step++) {
                harness.runStep(compiled, step, 20.0);
            }
            for (int loop = 0; loop < harness.ticks.size(); loop++) {
                SetlistHarness.Tick tick = harness.ticks.get(loop);
                run.clockS.add(clockAt.applyAsDouble(loop));
                run.poses.add(replayed != null
                    ? replayed.poses.get(Math.min(loop, replayed.poses.size() - 1))
                    : tick.pose());
                run.outputs.add("loop " + loop + " step " + tick.step() + " speeds "
                    + tick.speeds() + " reference " + tick.reference());
            }
            return run;
        } finally {
            TempoLogging.off();
            harness.close();
        }
    }

    /** a robot loop's uneven period: 20 ms with up to 6 ms of jitter, the same every run. */
    private static double jittered(int loop) {
        double t = 100.0;
        for (int i = 0; i < loop; i++) {
            t += 0.020 + 0.006 * Math.sin(i * 1.7);
        }
        return t;
    }

    @Test
    void aReplayOnTheLoggedTimestampsReproducesTheRun() {
        Run recorded = run(ReplayClockTest::jittered, null);
        assertTrue(recorded.outputs.stream().anyMatch(line -> line.startsWith("matchTime 0.71")),
            "the first route's time hook never fired");
        assertTrue(recorded.outputs.stream().anyMatch(line -> line.startsWith("gave up")),
            "the second route never gave up");

        Run replay = run(loop -> recorded.clockS.get(Math.min(loop, recorded.clockS.size() - 1)),
            recorded);
        assertEquals(recorded.outputs, replay.outputs);
    }

    @Test
    void aReplayOnAnotherClockDoesNotReproduceTheRun() {
        Run recorded = run(ReplayClockTest::jittered, null);
        // the robot's own clock, as a route reading the hardware clock would see it in replay.
        Run replay = run(loop -> 5000.0 + 0.020 * loop, recorded);
        assertFalse(replay.outputs.isEmpty());
        assertNotEquals(recorded.outputs, replay.outputs);
    }
}
