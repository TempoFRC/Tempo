package com.tempo.wpi;

import com.tempo.config.TestConfigs;
import static com.tempo.testcommands.TestCommands.*;

import com.tempo.ComposerTestAccess;

import static com.tempo.TestPoses.wpiPose;

import com.tempo.internal.CorePose;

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
import edu.wpi.first.wpilibj2.command.Subsystem;
import java.io.IOException;
import java.lang.management.ManagementFactory;
import java.nio.file.Files;
import java.nio.file.Path;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/**
 * a DRIVING tick's arrival-or-failure step allocates nothing.
 *
 * <p>the step runs at 50 Hz on the roboRIO, on a path {@code RouteCommand} otherwise keeps
 * allocation-free: the watchdog inputs it needs (wedged, elapsed, the notify seams) read
 * off the runtime this command holds, so they are bound once to the command rather than
 * captured per tick. Measured with the thread's own allocation counter rather than a
 * profiler: a thousand steps must not add up to a single tick's worth of lambdas.
 */
class DrivingTickAllocationTest {

    private static final String PACK = """
        [meta]
        name = "DrivingAllocation"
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

    private static final Pose2d START = wpiPose(2.0, 10.0, 0.0);
    // Five capturing lambdas a tick, at 16 to 32 bytes each, are 80 KB and more over the
    // measured thousand; the bound sits an order of magnitude under that and far above
    // any accounting noise of the counter itself.
    private static final long MAX_BYTES_PER_THOUSAND = 8 * 1024;

    private Path packPath;

    @BeforeEach
    void setUp() throws IOException {
        packPath = Files.createTempFile("tempo-driving-allocation-", ".toml");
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

    /** a command whose start-pose publish is a no-op, since NT has no native here. */
    private static final class HeadlessCommand extends RouteCommand {
        HeadlessCommand(java.util.function.Supplier<TempoAuto> autoFactory) {
            super(new Subsystem() {}, Pose2d::new, ignored -> {},
                ignored -> {}, autoFactory, ResetPolicy.FORCE_RESET);
        }
    }

    private static long allocatedBytes() {
        com.sun.management.ThreadMXBean threads =
            (com.sun.management.ThreadMXBean) ManagementFactory.getThreadMXBean();
        return threads.getThreadAllocatedBytes(Thread.currentThread().getId());
    }

    @Test
    void aThousandDrivingStepsAllocateNothing() {
        Composer route = Composer.startAt(START).originAlliance(Alliance.NEUTRAL).to(8.0, 10.0);
        HeadlessCommand command = new HeadlessCommand(
            () -> com.tempo.internal.ComposerAccess.newRuntime(route));
        command.initialize(0.0);
        TempoAuto auto = command.auto();
        double t = 0.0;
        for (int i = 0; i < 10; i++, t += 0.02) {
            auto.tick(START, t);
        }
        assertEquals(TempoAuto.Phase.DRIVING, auto.phase());
        ComposerTestAccess.Leg spec = ComposerTestAccess.currentLeg(auto);
        int segment = auto.coordination().currentSegment();
        // not arrived, not wedged, no fail-case timeout: the step polls the watchdog
        // inputs and fires nothing, which is the shape of every ordinary driving tick.
        for (int i = 0; i < 5_000; i++) {
            command.completeDrivingTick(
                false, segment, spec.failCaseTimeoutS(), lifecycle(spec.failCaseFallback()), t);
        }

        long before = allocatedBytes();
        for (int i = 0; i < 1_000; i++) {
            command.completeDrivingTick(
                false, segment, spec.failCaseTimeoutS(), lifecycle(spec.failCaseFallback()), t);
        }
        long allocated = allocatedBytes() - before;

        assertTrue(allocated <= MAX_BYTES_PER_THOUSAND,
            "a thousand driving steps allocated " + allocated + " bytes");
        assertEquals(TempoAuto.Phase.DRIVING, auto.phase(), "the steps changed nothing");
        command.end(false);
    }
}
