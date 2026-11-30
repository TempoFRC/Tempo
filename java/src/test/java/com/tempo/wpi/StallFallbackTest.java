package com.tempo.wpi;

import com.tempo.config.TestConfigs;
import static com.tempo.testcommands.TestCommands.*;

import com.tempo.ComposerTestAccess;

import static com.tempo.TestPoses.wpiPose;

import com.tempo.internal.CorePose;

import edu.wpi.first.math.geometry.Pose2d;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNull;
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
import com.tempo.internal.AutoCoordination;
import com.tempo.internal.ComposerAccess;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Subsystem;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/**
 * a leg with {@code runOnFailure} and no {@code giveUpAfter} fires its fallback when the
 * robot stalls. The runtime here is real and the robot is pinned at the start pose, so
 * the core's stuck detector (0.15 m/s commanded, under 5 cm of headway for 0.75 s) is what
 * latches {@code wedged()}; RouteCommand's own watchdog then schedules the fallback and
 * ends the leg. Fallbacks the core queues are counted with the watchdog's, so a double
 * fire from the two sources fails the test.
 */
class StallFallbackTest {

    private static final double TICK_S = 0.02;

    private static final String PACK = """
        [meta]
        name = "Stall"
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
        packPath = Files.createTempFile("tempo-stall-", ".toml");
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

    @Test
    void aPinnedRobotFiresTheFallbackWithoutADeadline() {
        Command unstick = new Command() {};
        Pose2d start = wpiPose(2.0, 10.0, 0.0);
        Composer route = Composer.startAt(start).originAlliance(Alliance.NEUTRAL);
        route.to(8.0, 10.0).runOnFailure(unstick);
        route.to(2.0, 12.0);

        RouteCommand command = new RouteCommand(
            new Subsystem() {},
            Pose2d::new,
            ignored -> {},
            ignored -> {},
            () -> {
                throw new AssertionError("the test hands the command its runtime directly");
            });
        List<Double> scheduledAt = new ArrayList<>();
        try (TempoAuto auto = ComposerAccess.newRuntime(route)) {
            AutoCoordination coordination = auto.coordination();
            double t = 0.0;
            while (t <= 3.0 && coordination.currentSegment() < 1) {
                double now = t;
                auto.tick(start, now);
                // what the core queues itself counts too: a fallback from both the core
                // and the watchdog would be a double fire.
                for (Command c : commands(coordination.drainPendingScheduleCommands())) {
                    if (c == unstick) {
                        scheduledAt.add(now);
                    }
                }
                TempoAuto.Phase phase = auto.phase();
                if (phase == TempoAuto.Phase.PRE_BLOCKING
                        || phase == TempoAuto.Phase.POST_BLOCKING) {
                    commands(coordination.drainPendingBlockingCommands());
                    coordination.notifyBlockingDone(now);
                } else if (phase == TempoAuto.Phase.DRIVING) {
                    ComposerTestAccess.Leg spec = ComposerTestAccess.currentLeg(auto);
                    assertNull(spec.failCaseTimeoutS(), "no deadline was authored");
                    command.handleDrivingCompletion(
                        false,
                        coordination.currentSegment(),
                        auto::wedged,
                        spec.failCaseTimeoutS(),
                        () -> coordination.currentSegmentElapsedS(now),
                        lifecycle(spec.failCaseFallback()),
                        now,
                        () -> {},
                        fallback -> {
                            assertEquals(unstick, exported(fallback));
                            scheduledAt.add(now);
                        },
                        coordination::notifySegmentFailed);
                }
                t += TICK_S;
            }
            assertEquals(1, scheduledAt.size(), "the fallback fires once: " + scheduledAt);
            double at = scheduledAt.get(0);
            assertTrue(at >= 0.75 && at <= 1.5,
                "a stall latches after 0.75 s without headway; fired at " + at + " s");
            assertTrue(coordination.currentSegment() >= 1, "the route moves past the stalled leg");
        }
    }
}
