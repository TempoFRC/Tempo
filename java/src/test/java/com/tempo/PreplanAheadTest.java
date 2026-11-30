package com.tempo;

import com.tempo.config.PlanningConfigs;
import com.tempo.config.TestConfigs;
import static com.tempo.testcommands.TestCommands.*;

import static com.tempo.TestPoses.wpiPose;

import com.tempo.internal.CoreSpeeds;

import com.tempo.internal.CorePose;

import com.tempo.internal.Point2d;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertNotSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.tempo.config.RobotFootprint;
import com.tempo.config.TempoConfig;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

/**
 * {@link Composer#preplanAhead(int)} pre-generates upcoming planning units while the
 * robot drives the current one. It is a pure latency optimization: a routine driven
 * with pre-generation on must reach the same place, the same way, as with it off.
 * these tests drive identical multi-segment autos both ways through the real native
 * replanner and assert the driving is transparent (and that a drifted hand-off falls
 * back cleanly to an on-demand build).
 */
class PreplanAheadTest {

    private static final String PACK =
            "[meta]\nname=\"P\"\nyear=2026\nversion=1\n\n"
                    + "[field]\nlengthM=16.0\nwidthM=8.0\norigin=\"alwaysBlue\"\nsymmetry=\"none\"\n";

    private static final double VMAX = 4.0;
    private static final double AMAX = 3.0;

    private static volatile CorePose[] retainedSamples;

    /**
     * Tick at the start until a look-ahead unit is in. Worker threads plan the
     * look-ahead, so it lands some ticks after the tick that asks for it.
     */
    private static CorePose[] tickUntilLookahead(TempoAuto auto, int countPerUnit) {
        long deadline = System.nanoTime() + 60_000_000_000L;
        double t = 0.0;
        while (true) {
            auto.tick(new CorePose(1.0, 4.0, 0.0), t);
            CorePose[] ahead = auto.plannedPosesAhead(countPerUnit);
            if (ahead.length > 0) {
                return ahead;
            }
            assertTrue(System.nanoTime() < deadline, "the look-ahead never landed");
            try {
                Thread.sleep(1);
            } catch (InterruptedException e) {
                Thread.currentThread().interrupt();
                throw new AssertionError(e);
            }
            t += 0.02;
        }
    }

    @Test
    void lookaheadRejectsOverflowBeforeAllocatingOrCallingNative() {
        try (TempoAuto auto = route(2)) {
            CorePose[] expected = tickUntilLookahead(auto, 8);
            assertTrue(expected.length > 0);
            // the first count wraps the double-buffer size to eight; the second
            // wraps the pose capacity to eight. Neither may reach the native call.
            for (int count : new int[] {178_956_971, 536_870_913, Integer.MAX_VALUE}) {
                assertThrows(ArithmeticException.class, () -> auto.plannedPosesAhead(count));
                assertArrayEquals(expected, auto.plannedPosesAhead(8));
            }
            assertTrue(auto.plannedPosesAhead(160).length > expected.length,
                    "a representable request above the retained scratch size still works");
            assertArrayEquals(expected, auto.plannedPosesAhead(8));
        }
    }

    @Test
    void emptyLookaheadReusesBoundedScratch() {
        try (TempoAuto auto = route(0)) {
            auto.tick(new CorePose(1.0, 4.0, 0.0), 0.0);
            for (int i = 0; i < 5_000; i++) {
                retainedSamples = auto.plannedPosesAhead(80);
            }
            var threads = (com.sun.management.ThreadMXBean)
                    java.lang.management.ManagementFactory.getThreadMXBean();
            long thread = Thread.currentThread().getId();
            long before = threads.getThreadAllocatedBytes(thread);
            for (int i = 0; i < 1_000; i++) {
                retainedSamples = auto.plannedPosesAhead(80);
            }
            long allocated = threads.getThreadAllocatedBytes(thread) - before;
            System.out.println("[PreplanAheadTest] 1000 empty lookahead requests allocated "
                    + allocated + " bytes");
            assertEquals(0, retainedSamples.length);
            assertTrue(allocated < 100_000,
                    "empty lookahead allocated " + allocated + " bytes per thousand requests");
        }
    }

    @Test
    void lookaheadResultsOwnTheirStorageAcrossChangingCountsAndLifecycle() throws Exception {
        try (TempoAuto auto = route(2)) {
            CorePose[] original = tickUntilLookahead(auto, 8);
            assertTrue(original.length > 0);
            CorePose[] snapshot = original.clone();
            var runtimeField = TempoAuto.class.getDeclaredField("nativeRt");
            runtimeField.setAccessible(true);
            NativeAutoRuntime runtime = (NativeAutoRuntime) runtimeField.get(auto);
            var scratchField = NativeAutoRuntime.class.getDeclaredField("aheadScratch");
            scratchField.setAccessible(true);
            for (int count : new int[] {1, 80, 3, 160, 8, 0, 80}) {
                CorePose[] samples = auto.plannedPosesAhead(count);
                assertTrue(((double[]) scratchField.get(runtime)).length <= 3 * 80 * 8);
                assertNotSame(original, samples);
                assertArrayEquals(snapshot, original);
                if (count == 8) {
                    assertArrayEquals(snapshot, samples);
                    samples[0] = CorePose.ORIGIN;
                    assertArrayEquals(snapshot, original);
                }
            }
            auto.cancel();
            assertEquals(0, auto.plannedPosesAhead(80).length);
            assertArrayEquals(snapshot, original);
            auto.close();
            assertEquals(0, ((double[]) scratchField.get(runtime)).length);
            assertEquals(0, auto.plannedPosesAhead(80).length);
        }
        try (TempoAuto fresh = route(2)) {
            assertTrue(tickUntilLookahead(fresh, 8).length > 0);
        }
    }

    @BeforeEach
    void setUp(@TempDir Path dir) throws IOException {
        Path pack = dir.resolve("preplan.toml");
        Files.writeString(pack, PACK);
        Tempo.configureForTesting(
                TestConfigs.exact(
                        ReplanSettings.defaults(),
                        new TrajectoryConstraints(VMAX, AMAX, AMAX, 0.0, 0.0),
                        FollowerGains.defaults(),
                        RobotFootprint.circle(0.3)),
                pack);
    }

    @AfterEach
    void tearDown() {
        Tempo.resetForTesting();
    }

    /** a four-leg, STOP-bounded route so every leg is its own planning unit. */
    private static TempoAuto route(int preplanAhead) {
        return Composer.startAt(wpiPose(1.0, 4.0, 0.0))
                .originAlliance(Alliance.BLUE)
                .preplanAhead(preplanAhead)
                .limits(new TrajectoryConstraints(VMAX, AMAX, AMAX, 0.0, 0.0))
                        .junction(com.tempo.Junction.STOP)
                .to(new Point2d(4.0, 4.0))
                .to(new Point2d(7.0, 4.0))
                .to(new Point2d(10.0, 4.0))
                .build();
    }

    /** Drive an auto to completion by integrating its commands; return {finalX, finalY, duration}. */
    private static double[] drive(TempoAuto auto) {
        CorePose pose = new CorePose(1.0, 4.0, 0.0);
        double tickS = 0.02;
        double t = 0.0;
        try {
            while (t <= 40.0 && !auto.isComplete(t)) {
                CoreSpeeds cmd = auto.tick(pose, t);
                TempoAuto.Phase phase = auto.phase();
                if (phase == TempoAuto.Phase.PRE_BLOCKING || phase == TempoAuto.Phase.POST_BLOCKING) {
                    commands(auto.drainPendingBlockingCommands());
                    auto.notifyBlockingDone(t);
                    continue;
                }
                double cos = Math.cos(pose.headingRad());
                double sin = Math.sin(pose.headingRad());
                pose =
                        new CorePose(
                                pose.xM() + (cmd.vxMps() * cos - cmd.vyMps() * sin) * tickS,
                                pose.yM() + (cmd.vxMps() * sin + cmd.vyMps() * cos) * tickS,
                                pose.headingRad() + cmd.omegaRadPs() * tickS);
                t += tickS;
            }
            return new double[] {pose.xM(), pose.yM(), t};
        } finally {
            auto.cancel();
        }
    }

    @Test
    void preplanIsTransparentToDriving() {
        double[] off = drive(route(0));
        double[] on = drive(route(2));

        // both reach the final target.
        assertTrue(Math.hypot(off[0] - 10.0, off[1] - 4.0) < 0.15, "preplan-off missed target");
        assertTrue(Math.hypot(on[0] - 10.0, on[1] - 4.0) < 0.15, "preplan-on missed target");

        // Pre-generation must not change where or how the robot drives: same end pose
        // and the same total time, within tolerance.
        assertEquals(off[0], on[0], 0.05, "final X diverged with pre-generation on");
        assertEquals(off[1], on[1], 0.05, "final Y diverged with pre-generation on");
        assertEquals(off[2], on[2], 0.30, "duration diverged with pre-generation on");
    }

    @Test
    void preplanAheadIsExposedAndClamped() {
        assertEquals(0, route(0).preplanAhead());
        assertEquals(2, route(2).preplanAhead());
        assertEquals(0, route(-5).preplanAhead(), "negative preplanAhead clamps to 0");
    }

    @Test
    void unstatedPreplanAheadComesFromTheConfig() {
        // a route that never says .preplanAhead(...) inherits the config-level
        // default (PlanningConfigs.preplanAhead(n)), which itself defaults to 2.
        TempoAuto inherited =
                Composer.startAt(wpiPose(1.0, 4.0, 0.0))
                        .originAlliance(Alliance.BLUE)
                        .to(new Point2d(4.0, 4.0))
                        .to(new Point2d(7.0, 4.0))
                        .build();
        assertEquals(2, inherited.preplanAhead(), "config default is 2 when unset");
        // an inline .preplanAhead(...) on the route still overrides it.
        assertEquals(0, route(0).preplanAhead());
    }

    /**
     * the route's own {@code preplanAhead(n)} reaches the core sequencer: the serializer
     * writes the route's value into {@code config.preplanAhead}. Filling that field from
     * the global config instead runs {@code .preplanAhead(0)} and {@code .preplanAhead(3)}
     * identically to the tick, both at the config's 2.
     */
    @Test
    void theRoutesOwnPreplanAheadReachesTheCoreSequencer() throws Exception {
        assertEquals(0, serializedPreplanAhead(route(0)), "an explicit 0 must cross");
        assertEquals(3, serializedPreplanAhead(route(3)), "an explicit 3 must cross");
        TempoAuto inherited =
                Composer.startAt(wpiPose(1.0, 4.0, 0.0))
                        .originAlliance(Alliance.BLUE)
                        .to(new Point2d(4.0, 4.0))
                        .to(new Point2d(7.0, 4.0))
                        .build();
        assertEquals(2, serializedPreplanAhead(inherited),
                "a route that never states one still gets the config default");
    }

    /** the {@code config.preplanAhead} of the serialized route the core runtime is built from. */
    private static int serializedPreplanAhead(TempoAuto auto) throws Exception {
        // the core runtime is built on first use, not at construction, so ask for something
        // that needs it before reading what it was built from.
        auto.runtimeStartPose();
        String json = auto.routeJson();
        assertTrue(json != null, "this route must serialize for the core sequencer");
        int value = com.google.gson.JsonParser.parseString(json).getAsJsonObject()
                .getAsJsonObject("config").get("preplanAhead").getAsInt();
        auto.close();
        return value;
    }

    @Test
    void preplanSurvivesManyUnitsAhead() {
        // preplanAhead larger than the number of remaining units must be harmless
        // (the buffer stops at the end of the route).
        double[] r = drive(route(10));
        assertTrue(Math.hypot(r[0] - 10.0, r[1] - 4.0) < 0.15, "deep pre-generation broke the route");
    }
}
