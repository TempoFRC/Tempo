package com.tempo;

import com.tempo.config.TestConfigs;
import static com.tempo.testcommands.TestCommands.*;

import com.tempo.internal.CorePose;

import static edu.wpi.first.units.Units.Seconds;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.tempo.config.RobotFootprint;
import com.tempo.config.TempoConfig;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/**
 * the {@code .runOnFailure(...)} fallback fires when a leg hits its
 * {@code .giveUpAfter(...)} deadline.
 *
 * <p>the auto tick processes the deadline before the wrapper's DRIVING watchdog.
 * the timeout transition must therefore queue the fallback for the wrapper to drain
 * and schedule on that tick, even after the leg has left DRIVING.
 */
class TempoAutoFailureFallbackTest {

    private static final double TICK_S = 0.02;

    private static final String PACK_TOML = """
        [meta]
        name = "FailureFallbackTest"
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

    @BeforeEach
    void setUp() throws IOException {
        Path tmp = Files.createTempFile("failure-fallback-test-", ".toml");
        Files.writeString(tmp, PACK_TOML);
        Tempo.configureForTesting(TestConfigs.exact(
            ReplanSettings.defaults(),
            TrajectoryConstraints.defaults(),
            FollowerGains.defaults(),
            RobotFootprint.circle(0.46)), tmp);
    }

    @AfterEach
    void cleanup() {
        Tempo.resetForTesting();
    }

    /** run the auto headless (wrapper-style drain loop), collecting every
     *  fire-and-forget command it queues. The pose is held at the start so the
     *  leg can only end by clock. */
    private List<Command> runCollectingScheduled(TempoAuto auto, CorePose pose, double maxS) {
        List<Command> scheduled = new ArrayList<>();
        double t = 0.0;
        while (!auto.isComplete(t) && t < maxS) {
            auto.tick(pose, t);
            scheduled.addAll(commands(auto.drainPendingScheduleCommands()));
            TempoAuto.Phase phase = auto.phase();
            if (phase == TempoAuto.Phase.PRE_BLOCKING
                    || phase == TempoAuto.Phase.POST_BLOCKING) {
                commands(auto.drainPendingBlockingCommands());
                auto.notifyBlockingDone(t);
            }
            t += TICK_S;
        }
        assertTrue(auto.isComplete(t), "auto should complete within the safety cap");
        return scheduled;
    }

    @Test
    void giveUpTimeoutQueuesOnFailureFallbackExactlyOnce() {
        CorePose start = new CorePose(5.0, 10.0, 0.0);
        Command fallback = Commands.none();

        // 10 m leg with a 0.5 s deadline: the trajectory cannot finish, so the leg
        // ends on the give-up timeout rather than by arriving.
        TempoAuto auto = Composer.startAt(start)
            .originAlliance(Alliance.NEUTRAL)
            .to(15.0, 10.0).giveUpAfter(Seconds.of(0.5)).runOnFailure(fallback)
            .build();

        List<Command> scheduled = runCollectingScheduled(auto, start, 5.0);
        assertEquals(1, scheduled.stream().filter(c -> c == fallback).count(),
            "onFailure fallback must be queued exactly once on the give-up timeout");
    }

    /**
     * failure fallbacks outlive the auto; other fire-and-forget commands are canceled
     * at its end. This test checks ownership classification without a CommandScheduler.
     * the scheduler lifecycle is covered by tests/robot/java_sim simulation tests.
     */
    @Test
    void coordinationClassifiesFallbacksForEndOfAutoOwnership() {
        CorePose start = new CorePose(5.0, 10.0, 0.0);
        Command fallback = Commands.none();
        Command during = Commands.none();
        Command unrelated = Commands.none();

        TempoAuto auto = Composer.startAt(start)
            .originAlliance(Alliance.NEUTRAL)
            .to(15.0, 10.0).run(0, 1, during)
                .giveUpAfter(Seconds.of(0.5)).runOnFailure(fallback)
            .build();

        assertTrue(auto.coordination().isFailureFallback(lifecycle(fallback)),
            "the authored onFailure command must be classified as a fallback");
        assertFalse(auto.coordination().isFailureFallback(lifecycle(during)),
            "a whileDriving command is auto-owned and must be cancelled at end");
        assertFalse(auto.coordination().isFailureFallback(lifecycle(unrelated)));
    }

    @Test
    void normalCompletionDoesNotQueueFallback() {
        CorePose start = new CorePose(5.0, 10.0, 0.0);
        Command fallback = Commands.none();

        // short leg, generous deadline: the robot arrives well before the give-up
        // timeout and the fallback stays unfired. Completion is arrival-gated, so a
        // robot parked at the start would exhaust the deadline and fire the fail-case;
        // this plant steps to the target after the first few ticks.
        TempoAuto auto = Composer.startAt(start)
            .originAlliance(Alliance.NEUTRAL)
            .to(5.5, 10.0).giveUpAfter(Seconds.of(20.0)).runOnFailure(fallback)
            .build();

        List<Command> scheduled = new ArrayList<>();
        CorePose atTarget = new CorePose(5.5, 10.0, 0.0);
        double t = 0.0;
        while (!auto.isComplete(t) && t < 25.0) {
            auto.tick(t < 0.1 ? start : atTarget, t);
            scheduled.addAll(commands(auto.drainPendingScheduleCommands()));
            TempoAuto.Phase phase = auto.phase();
            if (phase == TempoAuto.Phase.PRE_BLOCKING
                    || phase == TempoAuto.Phase.POST_BLOCKING) {
                commands(auto.drainPendingBlockingCommands());
                auto.notifyBlockingDone(t);
            }
            t += TICK_S;
        }
        assertTrue(auto.isComplete(t), "auto should complete within the safety cap");
        assertEquals(0, scheduled.stream().filter(c -> c == fallback).count(),
            "fallback must not fire when the leg completes before the deadline");
    }
}
