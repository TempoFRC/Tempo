package com.tempo;

import com.tempo.config.TestConfigs;
import com.tempo.internal.CoreSpeeds;

import com.tempo.internal.CorePose;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.tempo.config.RobotFootprint;
import com.tempo.config.TempoConfig;
import java.io.IOException;
import java.lang.management.ManagementFactory;
import java.nio.file.Files;
import java.nio.file.Path;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/**
 * a leg that aims at a supplier ticks through the same per-runtime buffers as any other.
 *
 * <p>the predicate bits, the commanded speeds and the fired references already cross on
 * storage the runtime owns. The supplied aim values are the remaining per-tick array: two
 * slots per aim, rebuilt every tick of every {@code .aimTarget(supplier)} leg at 50 Hz.
 * Measured with the thread's own allocation counter, as the replanner and driving-step
 * pins are.
 */
class AutoTickAllocationTest {

    private static final String PACK = """
        [meta]
        name = "AutoTickAllocation"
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

    private static final CorePose START = new CorePose(2.0, 10.0, 0.0);
    // a thousand ticks of a two-aim leg held 48,096 to 48,160 bytes once the supplied
    // values write into runtime storage: the CoreSpeeds record per tick and nothing
    // else. Two fresh four-slot arrays a tick are another 80 KB per thousand, an order
    // of magnitude over the bound.
    private static final long MAX_BYTES_PER_THOUSAND_TICKS = 100_000L;

    private Path packPath;

    @BeforeEach
    void setUp() throws IOException {
        packPath = Files.createTempFile("tempo-auto-alloc-", ".toml");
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

    private static long allocatedBytes() {
        com.sun.management.ThreadMXBean threads =
            (com.sun.management.ThreadMXBean) ManagementFactory.getThreadMXBean();
        return threads.getThreadAllocatedBytes(Thread.currentThread().getId());
    }

    @Test
    void aThousandSupplierAimTicksStayWithinTheSteadyStateBound() {
        // both supplier kinds, so the leg fills all four slots the aims declare.
        edu.wpi.first.math.geometry.Rotation2d heading =
            edu.wpi.first.math.geometry.Rotation2d.fromDegrees(45);
        edu.wpi.first.math.geometry.Translation2d point =
            new edu.wpi.first.math.geometry.Translation2d(18.0, 12.0);
        Composer route = Composer.startAt(START).originAlliance(Alliance.NEUTRAL);
        route.to(16.0, 10.0)
            .aimTarget(0.1, () -> heading)
            .aimTarget(0.2, () -> point);
        try (TempoAuto auto = com.tempo.internal.ComposerAccess.newRuntime(route)) {
            // the clock holds still through the measurement, as the replanner and driving
            // pins do: the leg keeps driving the same trajectory tick after tick.
            double t = 0.0;
            for (int i = 0; i < 20; i++, t += 0.02) {
                auto.tick(START, t);
            }
            assertEquals(TempoAuto.Phase.DRIVING, auto.phase());
            for (int i = 0; i < 3_000; i++) {
                auto.tick(START, t);
            }

            long before = allocatedBytes();
            for (int i = 0; i < 1_000; i++) {
                auto.tick(START, t);
            }
            long allocated = allocatedBytes() - before;

            System.out.println("[AutoTickAllocationTest] 1000 supplier-aim ticks allocated "
                + allocated + " bytes");
            assertTrue(allocated <= MAX_BYTES_PER_THOUSAND_TICKS,
                "a thousand supplier-aim ticks allocated " + allocated + " bytes");
        }
    }
}
