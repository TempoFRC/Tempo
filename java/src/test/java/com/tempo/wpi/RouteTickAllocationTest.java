package com.tempo.wpi;

import com.tempo.config.TestConfigs;
import static com.tempo.testcommands.TestCommands.*;

import static com.tempo.TestPoses.wpiPose;

import edu.wpi.first.math.geometry.Rotation2d;

import edu.wpi.first.math.geometry.Pose2d;

import static org.junit.jupiter.api.Assertions.assertEquals;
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
import com.tempo.internal.ComposerAccess;
import com.tempo.internal.TestSchedulerPort;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Subsystem;
import java.lang.management.ManagementFactory;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.function.Consumer;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

/**
 * a route command's loop allocates a few hundred bytes a tick, none of it per telemetry topic
 * or per native query: the tick call returns the status block, the telemetry is written into a
 * preallocated frame, and a polyline is sampled only when the plan changes. The bound is an
 * order of magnitude above what a tick takes, and far under what sampling and converting the
 * polylines each tick would.
 */
class RouteTickAllocationTest {
    private static final Pose2d START = wpiPose(2.0, 10.0, 0.0);
    private static final long MAX_BYTES_PER_TICK = 800;
    @TempDir Path scratch;

    @BeforeEach
    void setUp() throws Exception {
        Path pack = scratch.resolve("pack.toml");
        Files.writeString(pack, """
            [meta]
            name = "TickAllocation"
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
            """);
        Tempo.configureForTesting(TestConfigs.exact(ReplanSettings.defaults(),
            TrajectoryConstraints.defaults(), FollowerGains.defaults(),
            RobotFootprint.circle(0.4)), pack);
    }

    @AfterEach void tearDown() { Tempo.resetForTesting(); }

    private static final class IdleScheduler implements TestSchedulerPort {
        @Override public boolean isScheduled(Command command) { return false; }
        @Override public void schedule(Command command) {}
        @Override public void cancel(Command command) {}
        @Override public Command requiring(Subsystem subsystem) { return null; }
        @Override public Command defaultCommand(Subsystem subsystem) { return null; }
        @Override public Object identity() { return this; }
        @Override public void onCommandEnd(Consumer<Command> action) {}
        @Override public void onCommandInitialize(Consumer<Command> action) {}
        @Override public void onLoopStart(Runnable action) {}
    }

    private static final com.sun.management.ThreadMXBean THREADS =
        (com.sun.management.ThreadMXBean) ManagementFactory.getThreadMXBean();

    private static long allocated() {
        return THREADS.getCurrentThreadAllocatedBytes();
    }

    @Test
    void aDrivingTickAllocatesAFewHundredBytes() {
        // a long leg at a modest speed, so the measured ticks all drive; the robot follows the
        // command exactly.
        Composer route = Composer.startAt(START).originAlliance(Alliance.NEUTRAL)
            .limits(1.0, 1.0, 3.0).to(18.0, 10.0);
        double[] clock = {0.0};
        double[] pose = {START.getX(), START.getY()};
        double[] speeds = {0.0};
        // the shared telemetry, whose thread finds no NetworkTables here and ends the publishing
        // after the first frames; what a tick costs the loop is the same.
        RouteCommand command = new RouteCommand(new Subsystem() {},
            () -> new Pose2d(pose[0], pose[1],
                new edu.wpi.first.math.geometry.Rotation2d()),
            reset -> {}, commanded -> speeds[0] = commanded.vxMetersPerSecond,
            () -> ComposerAccess.newRuntime(route), RouteCommand.ResetPolicy.FORCE_RESET,
            () -> clock[0], new IdleScheduler().neutral());
        command.initialize(0.0);
        try {
            long bytes = 0;
            int measured = 0;
            for (int i = 0; i < 600; i++, clock[0] += 0.02) {
                long before = allocated();
                command.execute();
                long used = allocated() - before;
                pose[0] += speeds[0] * 0.02;
                if (i >= 200) {
                    bytes += used;
                    measured++;
                }
            }
            assertEquals(TempoAuto.Phase.DRIVING, command.auto().phase());
            long perTick = bytes / measured;
            assertTrue(perTick <= MAX_BYTES_PER_TICK,
                "a driving tick allocated " + perTick + " bytes");
        } finally {
            command.end(true);
        }
    }
}
