package com.tempo;

import com.tempo.config.TestConfigs;
import static com.tempo.testcommands.TestCommands.*;

import com.tempo.internal.CoreSpeeds;

import com.tempo.internal.CorePose;

import com.tempo.internal.Point2d;

import com.tempo.config.RobotFootprint;
import com.tempo.config.TempoConfig;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.concurrent.atomic.AtomicInteger;

import static org.junit.jupiter.api.Assertions.*;

/**
 * Segment transition behaviour at the boundary between legs.
 *
 * <p><strong>Start pose of a following segment:</strong>
 * advancing past segment N plans segment N+1 from the robot's current pose
 * rather than the auto's initial {@code startPose}, so path planning for
 * segments 2+ begins from where the robot is.
 *
 * <p><strong>Trajectory clock across runBefore:</strong>
 * {@code Replanner.build()} runs in {@code startSegment()} with the
 * {@code nowS} of the PRE_BLOCKING to DRIVING edge, not of PRE_BLOCKING entry,
 * so a runBefore that blocks longer than the trajectory duration leaves the
 * segment with a full trajectory ahead of it instead of one already elapsed.
 */
class TempoAutoRunBeforeTest {

    private static final double TICK_S = 0.02;
    private static final double SAFETY_MAX_S = 30.0;

    private static final String PACK_TOML = """
        [meta]
        name = "RunBeforeTest"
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

    private static final Point2d MID = new Point2d(10.0, 10.0);
    private static final Point2d FAR = new Point2d(15.0, 10.0);

    @BeforeEach
    void setUp() throws IOException {
        Path tmp = Files.createTempFile("runbefore-test-", ".toml");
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

    // a following segment is planned from the robot's current pose

    /**
     * a two-segment auto plans its second segment from near where the robot
     * arrived after segment 1.
     *
     * <p>Observed through the run itself: the auto completes, ends close to the
     * second target, and the total time stays under a bound that only a plan
     * starting from the arrival pose can meet; a replanner working from the
     * auto's original start pose self-corrects, but travels much further first.
     */
    @Test
    void aSecondSegmentIsPlannedFromTheArrivalPose() {
        CorePose start = new CorePose(5.0, 10.0, 0.0);

        TempoAuto auto = Composer.startAt(start)
            .originAlliance(Alliance.NEUTRAL)
            .speed(Speed.FULL)
            .to(MID) // segment 0: (5,10) -> (10,10)
            .to(FAR) // segment 1: should start from ~(10,10), not from (5,10)
            .build();

        CorePose pose = start;
        double t = 0.0;

        while (!auto.isComplete(t) && t < SAFETY_MAX_S) {
            CoreSpeeds cmd = auto.tick(pose, t);
            commands(auto.drainPendingScheduleCommands());

            TempoAuto.Phase phase = auto.phase();
            if (phase == TempoAuto.Phase.PRE_BLOCKING
                    || phase == TempoAuto.Phase.POST_BLOCKING) {
                commands(auto.drainPendingBlockingCommands());
                auto.notifyBlockingDone(t);
            }

            double cos = Math.cos(pose.headingRad());
            double sin = Math.sin(pose.headingRad());
            pose = new CorePose(
                pose.xM() + (cmd.vxMps() * cos - cmd.vyMps() * sin) * TICK_S,
                pose.yM() + (cmd.vxMps() * sin + cmd.vyMps() * cos) * TICK_S,
                pose.headingRad() + cmd.omegaRadPs() * TICK_S);
            t += TICK_S;
        }

        assertTrue(auto.isComplete(t), "auto should complete within safety cap");

        // Robot should reach the second target (15,10).
        assertEquals(15.0, pose.xM(), 0.4, "final x near 15.0");
        assertEquals(10.0, pose.yM(), 0.4, "final y near 10.0");

        // Segment 1 covers 5m from (10,10) to (15,10); planned from the auto's
        // start pose it would be a 10m journey. A clean 5m path finishes in
        // well under 10s even at CRAWL speed, so a cap of 8s is reasonable.
        assertTrue(t < 8.0,
            "should finish in < 8s if second segment is planned from the correct position, took " + t + "s");
    }

    // a segment whose runBefore outlasts its trajectory still drives

    /**
     * a CRAWL segment covers 2.5m at <= 1.25 m/s, giving a trajectory duration
     * of roughly 2-4 s. The runBefore here blocks for 5s, longer than any
     * trajectory this segment can produce.
     *
     * <p>the trajectory clock starts when DRIVING starts, so the first
     * {@code tickDriving()} call sees an elapsed time near zero rather than the
     * 5s spent blocking, and the segment commands motion instead of reporting
     * {@code isComplete(5.0) == true} and skipping itself.
     *
     * <p>the leg carries a runBefore to reach PRE_BLOCKING at all: a hookless leg
     * enters DRIVING inside its first tick, which {@code TempoAutoEmptyPhaseTest}
     * pins.
     */
    @Test
    void aRunBeforeLongerThanTheTrajectoryDoesNotSkipTheLeg() {
        CorePose start = new CorePose(5.0, 10.0, 0.0);
        // 2.5m at CRAWL (1.25 m/s max) -> trajectory ~2-4 s
        Point2d nearTarget = new Point2d(7.5, 10.0);

        AtomicBoolean blockingDone = new AtomicBoolean(false);
        AtomicInteger driveTickCount = new AtomicInteger(0);

        TempoAuto auto = Composer.startAt(start)
            .originAlliance(Alliance.NEUTRAL)
            .speed(Speed.CRAWL)
            .to(nearTarget)
            .runBefore(edu.wpi.first.wpilibj2.command.Commands.none())
            .build();

        CorePose pose = start;
        double t = 0.0;
        double firstDrivingS = Double.NaN;

        // 5 seconds of PRE_BLOCKING (runBefore commands running) before
        // blocking is notified done.
        double blockUntilS = 5.0;

        while (!auto.isComplete(t) && t < SAFETY_MAX_S) {
            CoreSpeeds cmd = auto.tick(pose, t);
            commands(auto.drainPendingScheduleCommands());

            TempoAuto.Phase phase = auto.phase();

            if (phase == TempoAuto.Phase.PRE_BLOCKING) {
                // Drain commands, holding notifyBlockingDone until the block expires.
                commands(auto.drainPendingBlockingCommands());
                if (t >= blockUntilS && !blockingDone.get()) {
                    blockingDone.set(true);
                    auto.notifyBlockingDone(t);
                }
            } else if (phase == TempoAuto.Phase.POST_BLOCKING) {
                commands(auto.drainPendingBlockingCommands());
                auto.notifyBlockingDone(t);
            }

            if (phase == TempoAuto.Phase.DRIVING) {
                driveTickCount.incrementAndGet();
                if (Double.isNaN(firstDrivingS)) {
                    firstDrivingS = t;
                }
            }

            double cos = Math.cos(pose.headingRad());
            double sin = Math.sin(pose.headingRad());
            pose = new CorePose(
                pose.xM() + (cmd.vxMps() * cos - cmd.vyMps() * sin) * TICK_S,
                pose.yM() + (cmd.vxMps() * sin + cmd.vyMps() * cos) * TICK_S,
                pose.headingRad() + cmd.omegaRadPs() * TICK_S);
            t += TICK_S;
        }

        assertTrue(auto.isComplete(t), "auto should complete");
        assertTrue(blockingDone.get(), "the leg has to have waited on its runBefore");
        assertTrue(firstDrivingS >= blockUntilS,
            "driving started at " + firstDrivingS + "s, before the runBefore finished");
        assertTrue(driveTickCount.get() > 5,
            "robot should have driven at least a few ticks, got " + driveTickCount.get()
                + "; the segment was skipped");

        // Robot should have moved toward nearTarget (7.5, 10.0).
        assertTrue(pose.xM() > 6.0,
            "robot should have moved toward target (x > 6.0), got x=" + pose.xM()
                + "; the segment was skipped");
    }
}
