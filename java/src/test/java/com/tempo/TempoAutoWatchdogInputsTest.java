package com.tempo;

import com.tempo.config.TestConfigs;
import static com.tempo.testcommands.TestCommands.*;

import static com.tempo.TestPoses.wpiPose;

import com.tempo.internal.CorePose;

import static edu.wpi.first.units.Units.Seconds;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.tempo.config.RobotFootprint;
import com.tempo.config.TempoConfig;
import com.tempo.internal.AutoCoordination;
import com.tempo.internal.ComposerAccess;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import java.nio.file.Path;
import java.util.List;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/**
 * com.tempo.wpi.RouteCommand's fail-case watchdog reads {@code currentSegmentElapsedS} and
 * {@code wedged} through the coordination interface, plus the runtime's
 * giveUpAfter deadline. A NaN elapsed clock disables the watchdog; these tests
 * require a finite clock that advances.
 */
class TempoAutoWatchdogInputsTest {

    private static final Path PACK_PATH = Path.of("../tests/fixtures/planning/fields/rebuilt2026Legacy.toml");

    @BeforeEach
    void setUp() {
        Tempo.resetForTesting();
        Tempo.configureForTesting(TestConfigs.exact(
            ReplanSettings.defaults(),
            TrajectoryConstraints.defaults(),
            FollowerGains.defaults(),
            RobotFootprint.circle(0.46)), PACK_PATH);
    }

    @AfterEach
    void tearDown() {
        Tempo.resetForTesting();
    }

    @Test
    void segmentElapsedIsAliveWhileDriving() {
        Composer route = Composer.startAt(wpiPose(1.5, 6.5, 0))
            .originAlliance(Alliance.BLUE)
            .to(2.5, 4.0);
        TempoAuto auto = ComposerAccess.newRuntime(route);
        try {
            AutoCoordination coordination = auto.coordination();
            auto.tick(new CorePose(1.5, 6.5, 0), 10.0);
            assertEquals(TempoAuto.Phase.DRIVING, auto.phase());
            double e0 = coordination.currentSegmentElapsedS(10.0);
            double e1 = coordination.currentSegmentElapsedS(10.5);
            assertFalse(Double.isNaN(e0), "elapsed must be a real clock while DRIVING");
            assertTrue(e1 > e0, "elapsed must advance: " + e0 + " -> " + e1);
            assertFalse(auto.wedged(), "a fresh segment is not wedged");
        } finally {
            auto.close();
        }
    }

    @Test
    void giveUpDeadlineFiresTheFallbackAndAdvances() {
        Command fallback = Commands.none();
        Composer route = Composer.startAt(wpiPose(2.0, 7.5, 0))
            .originAlliance(Alliance.BLUE);
        route.to(12.0, 7.5)
            .giveUpAfter(Seconds.of(0.3))
            .runOnFailure(fallback);
        route.to(10.0, 7.5);
        TempoAuto auto = ComposerAccess.newRuntime(route);
        try {
            AutoCoordination coordination = auto.coordination();
            // the robot never moves, so the deadline is what ends the leg.
            CorePose pose = new CorePose(2.0, 7.5, 0);
            boolean fallbackFired = false;
            double t = 0.0;
            for (int i = 0; i < 40 && !auto.isComplete(t); i++) {
                auto.tick(pose, t);
                if (auto.phase() == TempoAuto.Phase.PRE_BLOCKING
                        || auto.phase() == TempoAuto.Phase.POST_BLOCKING) {
                    commands(coordination.drainPendingBlockingCommands());
                    coordination.notifyBlockingDone(t);
                }
                List<Command> fired = commands(coordination.drainPendingScheduleCommands());
                fallbackFired |= fired.contains(fallback);
                t += 0.02;
            }
            assertTrue(fallbackFired, "runOnFailure must fire when the deadline hits");
            assertTrue(coordination.currentSegment() >= 1,
                "the auto must advance past the failed leg");
        } finally {
            auto.close();
        }
    }
}
