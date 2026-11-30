package com.tempo;

import com.tempo.config.TestConfigs;
import com.tempo.internal.CoreSpeeds;

import com.tempo.internal.CorePose;

import static org.junit.jupiter.api.Assertions.assertTrue;

import com.sun.jna.Pointer;
import com.tempo.config.RobotFootprint;
import com.tempo.config.TempoConfig;
import com.tempo.internal.CPose2d;
import com.tempo.internal.Point2d;
import com.tempo.internal.TempoNativeFast;
import java.io.IOException;
import java.lang.management.ManagementFactory;
import java.lang.reflect.Method;
import java.lang.reflect.Modifier;
import java.nio.file.Files;
import java.nio.file.Path;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/**
 * the standalone replanner's per-tick calls cross JNA by direct mapping, with one pose
 * buffer and one command array per replanner, the same way the auto tick does.
 *
 * <p>every {@code Control} hook segment ticks a replanner at 50 Hz inside the auto. Interface mapping routes each call through a
 * dynamic proxy, a reflective invoke and boxed arguments, and a by-value Structure in
 * either direction is a fresh object with its own native memory every call. Direct
 * mapping is a plain JNI stub, the pose is written from a buffer the replanner owns, and
 * the command comes back through a primitive array it owns.
 *
 * <p>measured with the thread's own allocation counter on JNA 5.14 and a JDK 17, a
 * thousand ticks cost 3.65 MB through interface mapping, 2.3 to 2.7 MB through direct
 * mapping with a by-value {@code CRobotSpeeds} return, and 253 KB through the
 * out-pointer twins with the pose buffer filled field by field: the {@code CoreSpeeds}
 * record handed to the caller and the boxed field writes. With the pose written straight
 * to the buffer's memory only the {@code CoreSpeeds} records remain: 41 KB a thousand
 * ticks on a JDK 21, and under 1 KB a thousand tracking-error reads. The bound sits a
 * little over twice that steady state, so boxed pose writes, or a by-value Structure on
 * either side of the call, land over it.
 */
class ReplannerTickAllocationTest {

    private static final String PACK = """
        [meta]
        name = "ReplannerTickAllocation"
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

    // Three runs of a thousand ticks measured 40,792 bytes on a JDK 21. The boxed pose
    // writes add about 104 KB per thousand there, and one by-value structure per tick, as
    // a return or as an argument, about 2.3 MB, so this bound catches either with room for
    // JIT and GC noise between JDKs.
    private static final long MAX_BYTES_PER_THOUSAND_TICKS = 100_000L;

    private Path packPath;

    @BeforeEach
    void setUp() throws IOException {
        packPath = Files.createTempFile("tempo-replanner-alloc-", ".toml");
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

    private static void assertDirectMapped(String name, Class<?>... parameters)
            throws NoSuchMethodException {
        Method method = TempoNativeFast.class.getDeclaredMethod(name, parameters);
        assertTrue(Modifier.isNative(method.getModifiers()),
            name + " must be a direct-mapped native on TempoNativeFast");
        assertTrue(Modifier.isStatic(method.getModifiers()));
    }

    /**
     * the calls a replanner makes per tick are bound by direct mapping, and the two that
     * produce a command write it through a caller-owned array.
     */
    @Test
    void thePerTickReplannerCallsAreDirectMapped() throws NoSuchMethodException {
        assertDirectMapped("tempo_replanner_tick_into",
            Pointer.class, CPose2d.ByValue.class, double.class, double.class, double[].class);
        assertDirectMapped("tempo_replanner_compute_into",
            Pointer.class, CPose2d.ByValue.class, double.class, double.class, double[].class);
        assertDirectMapped("tempo_replanner_target_state",
            Pointer.class, double.class, Pointer.class);
        assertDirectMapped("tempo_replanner_tracking_error",
            Pointer.class, CPose2d.ByValue.class, double.class);
    }

    /**
     * the tracking-error read is on the same footing: a simulation frame and a dashboard
     * plot both take it beside the tick, and it takes the same pose.
     */
    @Test
    void aThousandTrackingErrorReadsStayWithinTheSteadyStateBound() {
        CorePose pose = new CorePose(2.0, 10.0, 0.0);
        try (Replanner replanner = Replanner.build(
                Tempo.pack(), Tempo.config(), Alliance.NEUTRAL,
                com.tempo.internal.HeadingSpec.hold(0.0),
                pose, new Point2d(8.0, 10.0), 0.0)) {
            for (int i = 0; i < 3_000; i++) {
                replanner.trackingErrorM(pose, 0.0);
            }

            long before = allocatedBytes();
            for (int i = 0; i < 1_000; i++) {
                replanner.trackingErrorM(pose, 0.0);
            }
            long allocated = allocatedBytes() - before;

            System.out.println("[ReplannerTickAllocationTest] 1000 tracking-error reads allocated "
                + allocated + " bytes");
            assertTrue(allocated <= MAX_BYTES_PER_THOUSAND_TICKS,
                "a thousand tracking-error reads allocated " + allocated + " bytes");
        }
    }

    @Test
    void aThousandTicksStayWithinTheSteadyStateBound() {
        CorePose pose = new CorePose(2.0, 10.0, 0.0);
        try (Replanner replanner = Replanner.build(
                Tempo.pack(), Tempo.config(), Alliance.NEUTRAL,
                com.tempo.internal.HeadingSpec.hold(0.0),
                pose, new Point2d(8.0, 10.0), 0.0)) {
            // a stationary pose keeps the follower ticking the same trajectory without ever
            // arriving.
            for (int i = 0; i < 3_000; i++) {
                replanner.tick(pose, 0.0);
            }

            long before = allocatedBytes();
            for (int i = 0; i < 1_000; i++) {
                replanner.tick(pose, 0.0);
            }
            long allocated = allocatedBytes() - before;

            System.out.println("[ReplannerTickAllocationTest] 1000 ticks allocated " + allocated
                + " bytes");
            assertTrue(allocated <= MAX_BYTES_PER_THOUSAND_TICKS,
                "a thousand replanner ticks allocated " + allocated + " bytes");
        }
    }
}
