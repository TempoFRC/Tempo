package com.tempo;

import com.tempo.config.TestConfigs;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.tempo.config.RobotFootprint;
import com.tempo.config.TempoConfig;
import com.tempo.internal.LoopPriority;
import com.tempo.internal.TempoConsole;
import java.io.ByteArrayOutputStream;
import java.io.PrintStream;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.concurrent.CountDownLatch;
import java.util.concurrent.TimeUnit;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/**
 * the boot warm-up drives throwaway route commands on a thread of its own, which is never the
 * robot loop and never real-time. The once-only loop-priority check stays unspent through it,
 * so the first robot loop that does Tempo work is the thread checked.
 */
class BootWarmupLoopPriorityTest {
    private static final String PACK = """
        [meta]
        name = "WarmupProbe"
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
    void setUp() throws Exception {
        packPath = Files.createTempFile("tempo-boot-warmup-", ".toml");
        Files.writeString(packPath, PACK);
        Tempo.configureForTesting(
            TestConfigs.exact(ReplanSettings.defaults(), TrajectoryConstraints.defaults(),
                FollowerGains.defaults(), RobotFootprint.circle(0.4)),
            packPath);
    }

    @AfterEach
    void tearDown() throws Exception {
        Tempo.resetForTesting();
        Files.deleteIfExists(packPath);
    }

    @Test
    void theWarmupLeavesTheLoopPriorityCheckForTheRobotLoop() throws Exception {
        Thread loop = Thread.currentThread();
        java.util.List<String> checkedOn = new java.util.concurrent.CopyOnWriteArrayList<>();
        // a roboRIO whose robot loop thread is real-time; every other thread is not
        LoopPriority.seamsForTesting(() -> true, () -> {
            checkedOn.add(Thread.currentThread().getName());
            return Thread.currentThread() == loop;
        });
        PrintStream out = System.out;
        PrintStream err = System.err;
        ByteArrayOutputStream captured = new ByteArrayOutputStream();
        PrintStream sink = new PrintStream(captured, true, StandardCharsets.UTF_8);
        System.setOut(sink);
        System.setErr(sink);
        try {
            // arm() reads the policy once on this thread to load the C library binding
            LoopPriority.arm();
            checkedOn.clear();
            CountDownLatch done = new CountDownLatch(1);
            Tempo.startWarmup(done::countDown, () -> true);
            assertTrue(done.await(120, TimeUnit.SECONDS), "the warm-up did not end");
            assertEquals(java.util.List.of(), checkedOn, "the warm-up spent the check");
            // the robot loop's first Tempo work
            LoopPriority.checkOnce();
            TempoConsole.flush();
        } finally {
            System.setOut(out);
            System.setErr(err);
        }
        String printed = captured.toString(StandardCharsets.UTF_8);
        assertEquals(java.util.List.of(loop.getName()), checkedOn);
        assertFalse(printed.contains(LoopPriority.NOT_REAL_TIME), printed);

        // a loop at normal priority is still told, after the same warm-up
        LoopPriority.seamsForTesting(() -> true, () -> false);
        captured.reset();
        System.setErr(sink);
        try {
            LoopPriority.arm();
            LoopPriority.checkOnce();
            TempoConsole.flush();
        } finally {
            System.setErr(err);
        }
        assertTrue(captured.toString(StandardCharsets.UTF_8).contains(LoopPriority.NOT_REAL_TIME));
    }
}
