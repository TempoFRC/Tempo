package com.tempo;

import com.tempo.config.TestConfigs;
import com.tempo.internal.CoreSpeeds;

import static com.tempo.TestPoses.wpiPose;

import com.tempo.internal.CorePose;

import static org.junit.jupiter.api.Assertions.*;

import com.sun.jna.Pointer;
import com.tempo.config.RobotFootprint;
import com.tempo.config.TempoConfig;
import java.io.ByteArrayOutputStream;
import java.io.PrintStream;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Test;

/**
 * the field prebake {@link Tempo#configure(TempoConfig)} runs: the pack's plan graph for the
 * configured robot, baked on both alliances with the outline and avoid mask a route sends, so
 * the first auto's runtime and first plan find the field indexed. A bake that fails says so and
 * leaves configure working. Mirrors the C++ {@code FieldPrebakeTest} and Python
 * {@code test_field_prebake}.
 */
class TempoPrebakeTest {

    /** one avoid region, enabled by default, so the default avoid mask is not zero. */
    private static final String AVOID_PACK = """
        [meta]
        name = "Prebake"
        year = 2026
        version = 1

        [field]
        lengthM = 16.0
        widthM = 8.0
        origin = "alwaysBlue"
        symmetry = "rotational"
        fieldCenterM = [8.0, 4.0]

        [[obstacles]]
        id = "hub"
        shape = "rectangle"
        minM = [3.0, 3.0]
        maxM = [4.0, 5.0]

        [[regions]]
        id = "allianceZone"
        shape = "rectangle"
        minM = [0.0, 0.0]
        maxM = [1.0, 8.0]
        effect = "avoid"
        """;

    private record Bake(Pointer pack, byte alliance, double robotRadiusM, double[] footprintXy,
            byte plainCircle, long avoidMask) {}

    private final List<Bake> bakes = new ArrayList<>();

    @AfterEach
    void cleanup() {
        Tempo.fieldPrebakeForTesting(null);
        Tempo.resetForTesting();
    }

    private void record(int status) {
        Tempo.fieldPrebakeForTesting((pack, alliance, radius, xy, count, plain, mask) -> {
            bakes.add(new Bake(pack, alliance, radius, java.util.Arrays.copyOf(xy, 2 * count),
                plain, mask));
            return status;
        });
    }

    private static TempoConfig robot(RobotFootprint footprint) {
        return TestConfigs.exact(ReplanSettings.defaults(), TrajectoryConstraints.defaults(),
            FollowerGains.defaults(), footprint);
    }

    private static String captureErr(Runnable body) {
        PrintStream original = System.err;
        ByteArrayOutputStream captured = new ByteArrayOutputStream();
        System.setErr(new PrintStream(captured, true, StandardCharsets.UTF_8));
        try {
            body.run();
        } finally {
            System.setErr(original);
        }
        return captured.toString(StandardCharsets.UTF_8);
    }

    /**
     * the commands of a route's first {@code loops} ticks from its start, on the active pack. The
     * route is over open floor whichever origin the bundled pack measures from.
     */
    private static List<CoreSpeeds> drivePlainRoute(int loops) {
        List<CoreSpeeds> speeds = new ArrayList<>();
        try (TempoAuto auto = Composer.startAt(wpiPose(6.0, 2.0, 0.0)).to(7.4, 2.2).build()) {
            CorePose start = auto.coordination().runtimeStartPose();
            for (int i = 0; i < loops; i++) {
                speeds.add(auto.tick(start, 0.02 * i));
            }
        }
        return speeds;
    }

    @Test
    void configureBakesBothAlliancesWithTheOutlineAndMaskARouteSends() {
        record(0);
        TempoConfig config = robot(RobotFootprint.square(0.88));
        Tempo.useGamePackForTesting(GamePack.fromToml(AVOID_PACK));
        Tempo.configure(config);
        assertEquals(2, bakes.size());
        long mask = Tempo.pack().defaultAvoidMask();
        assertNotEquals(0L, mask);
        List<com.tempo.internal.Point2d> outline =
            com.tempo.internal.Point2d.ofAll(config.footprint().vertices());
        double[] xy = new double[2 * outline.size()];
        for (int i = 0; i < outline.size(); i++) {
            xy[2 * i] = outline.get(i).xM();
            xy[2 * i + 1] = outline.get(i).yM();
        }
        for (int i = 0; i < bakes.size(); i++) {
            Bake bake = bakes.get(i);
            assertEquals(i, bake.alliance(), "blue first, then red");
            assertEquals(Tempo.pack().nativeHandle(), bake.pack());
            assertEquals(config.robotRadiusM(), bake.robotRadiusM());
            assertArrayEquals(xy, bake.footprintXy());
            assertEquals(0, bake.plainCircle());
            assertEquals(mask, bake.avoidMask());
        }
    }

    /** a circular footprint is the one the core reads as the radius alone. */
    @Test
    void aCircleFootprintBakesAsThePlainCircleARouteSends() {
        record(0);
        Tempo.configure(robot(RobotFootprint.circle(0.5)));
        assertEquals(2, bakes.size());
        for (Bake bake : bakes) {
            assertEquals(1, bake.plainCircle());
            assertEquals(0.5, bake.robotRadiusM(), 1e-12);
        }
    }

    /**
     * configure starts the core's planning workers from the configuring thread: on Linux the
     * urgent worker runs at nice 0, or at this thread's nice where that is higher, since a worker
     * cannot lower the nice it starts with. Elsewhere the core reads no nice value. The probe
     * runs in a fresh JVM: the core starts its workers once per process, from whichever thread
     * asks first, so a test that ran earlier in this JVM could already have started them.
     */
    @Test
    void configureStartsThePlanningWorkersFromItsThread() throws Exception {
        if (!java.nio.file.Files.isReadable(java.nio.file.Path.of("/proc/thread-self/stat"))) {
            record(0);
            Tempo.configure(robot(RobotFootprint.square(0.88)));
            assertEquals(Integer.MIN_VALUE,
                com.tempo.internal.TempoNative.INSTANCE.tempo_pool_urgent_nice_v1());
            return;
        }
        List<String> command = new ArrayList<>();
        command.add(java.nio.file.Path.of(System.getProperty("java.home"), "bin", "java")
            .toString());
        command.add("-Djna.library.path=" + System.getProperty("jna.library.path", ""));
        command.add("-cp");
        command.add(System.getProperty("java.class.path"));
        command.add(WorkersProbe.class.getName());
        Process probe = new ProcessBuilder(command).redirectErrorStream(true).start();
        assertTrue(probe.waitFor(60, java.util.concurrent.TimeUnit.SECONDS),
            "the probe never finished");
        String output = new String(probe.getInputStream().readAllBytes(),
            StandardCharsets.UTF_8);
        assertEquals(0, probe.exitValue(), output);
        String line = output.lines().filter(text -> text.startsWith("nice "))
            .findFirst().orElseThrow(() -> new AssertionError(output));
        String[] read = line.substring("nice ".length()).split(" ");
        int own = Integer.parseInt(read[0]);
        assertEquals(Math.max(own, 0), Integer.parseInt(read[1]),
            "started from a thread at nice " + own);
    }

    /** configure in a fresh JVM, then print this thread's nice and the urgent worker's. */
    static final class WorkersProbe {
        public static void main(String[] args) throws Exception {
            com.tempo.ChildJvm.prepare();
            Tempo.configure(robot(RobotFootprint.square(0.88)));
            String text = java.nio.file.Files.readString(
                java.nio.file.Path.of("/proc/thread-self/stat"));
            // the fields after the command name; the nice value is the 19th field
            int own = Integer.parseInt(text.substring(text.lastIndexOf(')') + 2).split(" ")[16]);
            // a worker reports its nice once it has started
            long deadline = System.nanoTime() + 10_000_000_000L;
            int nice;
            while ((nice = com.tempo.internal.TempoNative.INSTANCE.tempo_pool_urgent_nice_v1())
                    == Integer.MIN_VALUE) {
                if (System.nanoTime() > deadline) {
                    throw new IllegalStateException("the urgent worker never started");
                }
                Thread.sleep(1);
            }
            System.out.println("nice " + own + " " + nice);
            System.exit(0);
        }
    }

    @Test
    void theCoreBakeSucceedsWithoutAConsoleLine() {
        String console = captureErr(() -> Tempo.configure(robot(RobotFootprint.square(0.88))));
        assertFalse(console.contains("prebake"), console);
    }

    /**
     * the core refusing the bake prints its reason once, bakes nothing more, and leaves Tempo
     * configured: a route still plans and drives.
     */
    @Test
    void aRefusedBakeSaysWhyAndLeavesConfigureWorking() {
        int[] calls = {0};
        Tempo.fieldPrebakeForTesting((pack, alliance, radius, xy, count, plain, mask) -> {
            calls[0]++;
            // the core's own refusal, reason and all.
            return com.tempo.internal.TempoNative.INSTANCE.tempo_auto_prebake_field(
                null, alliance, radius, xy, count, plain, mask);
        });
        String console = captureErr(() -> assertDoesNotThrow(
            () -> Tempo.configure(robot(RobotFootprint.square(0.88)))));
        assertEquals("[Tempo] field prebake skipped: pack is null" + System.lineSeparator(),
            console);
        assertEquals(1, calls[0]);
        assertTrue(Tempo.isReady());
        List<CoreSpeeds> speeds = drivePlainRoute(5);
        assertTrue(speeds.get(speeds.size() - 1).vxMps() > 0.0,
            "the route did not drive after a refused bake");
    }

    @Test
    void aThrowingBakeSaysWhyAndLeavesConfigureWorking() {
        Tempo.fieldPrebakeForTesting((pack, alliance, radius, xy, count, plain, mask) -> {
            throw new IllegalStateException("the bake ran out of memory");
        });
        String console = captureErr(() -> assertDoesNotThrow(
            () -> Tempo.configure(robot(RobotFootprint.square(0.88)))));
        assertEquals("[Tempo] field prebake skipped: the bake ran out of memory"
            + System.lineSeparator(), console, "the line names the reason alone, as C++ and"
            + " Python print it");
        assertTrue(Tempo.isReady());
        List<CoreSpeeds> speeds = drivePlainRoute(5);
        assertTrue(speeds.get(speeds.size() - 1).vxMps() > 0.0);
    }

    /** a throwable with no message is named by its class's simple name. */
    @Test
    void aThrowingBakeWithNoMessageSaysWhichThrowable() {
        Tempo.fieldPrebakeForTesting((pack, alliance, radius, xy, count, plain, mask) -> {
            throw new OutOfMemoryError();
        });
        String console = captureErr(() -> assertDoesNotThrow(
            () -> Tempo.configure(robot(RobotFootprint.square(0.88)))));
        assertEquals("[Tempo] field prebake skipped: OutOfMemoryError" + System.lineSeparator(),
            console);
        assertTrue(Tempo.isReady());
    }

    /** the bake changes no plan: a route on a baked pack commands what it does unbaked. */
    @Test
    void aBakedPackPlansExactlyAsAnUnbakedOne() {
        Tempo.fieldPrebakeForTesting((pack, alliance, radius, xy, count, plain, mask) -> 0);
        Tempo.useGamePackForTesting(Tempo.bundledGamePack());
        Tempo.configure(robot(RobotFootprint.square(0.88)));
        List<CoreSpeeds> unbaked = drivePlainRoute(50);

        Tempo.fieldPrebakeForTesting(null);
        Tempo.useGamePackForTesting(Tempo.bundledGamePack());
        Tempo.configure(robot(RobotFootprint.square(0.88)));
        List<CoreSpeeds> baked = drivePlainRoute(50);

        assertTrue(unbaked.get(unbaked.size() - 1).vxMps() > 0.0);
        assertEquals(unbaked, baked);
    }
}
