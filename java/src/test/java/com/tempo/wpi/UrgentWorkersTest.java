package com.tempo.wpi;

import com.tempo.config.TestConfigs;
import static com.tempo.TestPoses.wpiPose;




import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.tempo.Alliance;
import com.tempo.Composer;
import com.tempo.FollowerGains;
import com.tempo.GamePack;
import com.tempo.ReplanSettings;
import com.tempo.Tempo;
import com.tempo.TrajectoryConstraints;
import com.tempo.config.RobotFootprint;
import com.tempo.config.TempoConfig;
import com.tempo.internal.Background;
import com.tempo.internal.ComposerAccess;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.TimeUnit;
import java.util.stream.Stream;
import org.junit.jupiter.api.Assumptions;
import org.junit.jupiter.api.Test;

/**
 * the first runtime of a process, built on the background helper after {@code Tempo.configure},
 * leaves the core's urgent planning worker at the configuring thread's nice, and the urgent
 * helper too though a thread at nice 19 hands it its first work, as the warm-up thread can:
 * configure starts the core's workers and then both helpers from its own thread. The probe runs
 * in a fresh JVM, where nothing has started either yet. Mirrors the C++ {@code Background} probe
 * and Python {@code test_background}.
 */
class UrgentWorkersTest {

    /** a pack with nothing on a 20 m square field. */
    private static final String OPEN_PACK = """
        [meta]
        name = "Open"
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

    @Test
    void theFirstRuntimeBuiltOnAHelperLeavesTheUrgentWorkersAtTheConfiguringNice()
            throws Exception {
        Assumptions.assumeTrue(Files.exists(Path.of("/proc/thread-self/stat")), "Linux only");
        List<String> command = new ArrayList<>();
        command.add(Path.of(System.getProperty("java.home"), "bin", "java").toString());
        command.add("-Djna.library.path=" + System.getProperty("jna.library.path", ""));
        command.add("-cp");
        command.add(System.getProperty("java.class.path"));
        command.add(Probe.class.getName());
        Process probe = new ProcessBuilder(command).redirectErrorStream(true).start();
        assertTrue(probe.waitFor(60, TimeUnit.SECONDS), "the probe never finished");
        String output = new String(probe.getInputStream().readAllBytes(), StandardCharsets.UTF_8);
        assertEquals(0, probe.exitValue(), output);
        String line = output.lines().filter(text -> text.startsWith("nice "))
            .findFirst().orElseThrow(() -> new AssertionError(output));
        // own, urgent worker, urgent helper, background helper, and the build's helper
        String[] read = line.substring("nice ".length()).split(" ");
        long own = Long.parseLong(read[0]);
        assertEquals(own, Long.parseLong(read[1]), "the core's urgent worker: " + line);
        assertEquals(own, Long.parseLong(read[2]), "the urgent helper: " + line);
        assertEquals(Math.max(own, 19L), Long.parseLong(read[3]), "the background helper: " + line);
        assertEquals("TempoBuild", read[4], "the first runtime was built on " + read[4]);
    }

    /**
     * configure, then build the process's first runtime on the background helper, and hand
     * the urgent helper its first work from a thread at nice 19; prints what it read.
     */
    static final class Probe {
        public static void main(String[] args) throws Exception {
            com.tempo.ChildJvm.prepare();
            Tempo.useGamePackForTesting(GamePack.fromToml(OPEN_PACK));
            Tempo.configure(TestConfigs.exact(ReplanSettings.defaults(),
                TrajectoryConstraints.defaults(), FollowerGains.defaults(),
                RobotFootprint.circle(0.2)));
            long own = Math.max(scheduling()[1], 0L);
            Composer route = Composer.startAt(wpiPose(2, 2, 0)).originAlliance(Alliance.BLUE)
                .resetOdometry(true).to(6.0, 2.0);
            RouteBuild build = RouteBuild.ahead(() -> ComposerAccess.newRuntime(route),
                Alliance.BLUE, RouteCommand.ResetPolicy.AUTHORED);
            long deadline = System.nanoTime() + 30_000_000_000L;
            while (!build.landed() && System.nanoTime() < deadline) {
                Thread.sleep(1);
            }
            RouteBuild.Warmed warmed = build.take();
            if (warmed.failure() != null) {
                throw new IllegalStateException(warmed.failure());
            }
            String builtOn = build.ranOnForTesting().getName();
            Background.Task<long[]> below = Background.submit(UrgentWorkersTest::scheduling);
            awaitDone(below);
            long[][] urgent = new long[1][];
            Thread lowered = new Thread(() -> {
                Background.belowTheLoop();
                Background.Task<long[]> task =
                    Background.submitUrgent(UrgentWorkersTest::scheduling);
                awaitDone(task);
                urgent[0] = task.result();
            });
            lowered.start();
            lowered.join();
            System.out.println("nice " + own + " " + niceOf("tempo-urgent") + " "
                + urgent[0][1] + " " + below.result()[1] + " " + builtOn);
            warmed.auto().close();
            System.exit(0);
        }
    }

    private static void awaitDone(Background.Task<?> task) {
        long deadline = System.nanoTime() + 10_000_000_000L;
        while (!task.isDone() && System.nanoTime() < deadline) {
            Thread.onSpinWait();
        }
        if (!task.isDone()) {
            throw new IllegalStateException("a helper never ran its task");
        }
    }

    /** the nice value of the first thread of this process named {@code name}, from /proc. */
    private static long niceOf(String name) throws IOException, InterruptedException {
        long deadline = System.nanoTime() + 10_000_000_000L;
        while (System.nanoTime() < deadline) {
            try (Stream<Path> tasks = Files.list(Path.of("/proc/self/task"))) {
                for (Path task : (Iterable<Path>) tasks::iterator) {
                    if (Files.readString(task.resolve("comm")).strip().equals(name)) {
                        return fields(Files.readString(task.resolve("stat")))[1];
                    }
                }
            }
            Thread.sleep(1);
        }
        throw new IllegalStateException("no thread named " + name);
    }

    /** the calling thread's scheduling policy and nice value, from /proc. */
    private static long[] scheduling() {
        try {
            return fields(Files.readString(Path.of("/proc/thread-self/stat")));
        } catch (IOException unreadable) {
            throw new IllegalStateException(unreadable);
        }
    }

    /** a thread's scheduling policy and nice value from the text of its stat file. */
    private static long[] fields(String stat) {
        // the fields after the parenthesized command name, from field 3 on.
        String[] fields = stat.substring(stat.lastIndexOf(')') + 2).split(" ");
        return new long[] {Long.parseLong(fields[38]), Long.parseLong(fields[16])};
    }
}
