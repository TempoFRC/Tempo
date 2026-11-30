package com.tempo;

import com.tempo.config.TestConfigs;
import edu.wpi.first.math.geometry.Pose2d;

import com.tempo.internal.CorePose;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.sun.jna.Pointer;
import com.tempo.config.RobotFootprint;
import com.tempo.config.TempoConfig;
import com.tempo.internal.ComposerAccess;
import com.tempo.internal.TempoNativeFast;
import java.lang.reflect.Field;
import java.nio.file.Files;
import java.nio.file.Path;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

/**
 * the status block the tick returns agrees, slot for slot, with the single queries it
 * replaces, at every point a wrapper reads it: after each tick, after a notify, at another
 * time than the tick's. The core's own test pins the block against the queries tick by tick on
 * recorded routes; this pins the binding's reading of it.
 */
class NativeStatusBlockTest {
    private static final CorePose START = new CorePose(2.0, 10.0, 0.0);
    @TempDir Path scratch;

    @BeforeEach
    void setUp() throws Exception {
        Path pack = scratch.resolve("pack.toml");
        Files.writeString(pack, """
            [meta]
            name = "StatusBlock"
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

    private static Object read(Class<?> type, String name, Object target) throws Exception {
        Field field = type.getDeclaredField(name);
        field.setAccessible(true);
        return field.get(target);
    }

    private static TempoAuto route() {
        return ComposerAccess.newRuntime(Composer.startAt(START).originAlliance(Alliance.NEUTRAL)
            .to(8.0, 10.0).runAfter(edu.wpi.first.wpilibj2.command.Commands.none())
            .to(8.0, 14.0));
    }

    private static void assertAgrees(NativeAutoRuntime runtime, Pointer ptr, double nowS) {
        double[] out3 = new double[3];
        double[] out2 = new double[2];
        double[] out1 = new double[1];
        assertEquals(TempoNativeFast.tempo_auto_phase(ptr), runtime.phaseCode());
        assertEquals(TempoNativeFast.tempo_auto_current_segment(ptr), runtime.currentSegment());
        assertEquals(TempoNativeFast.tempo_auto_wedged(ptr) != 0, runtime.wedged());
        assertEquals(Double.doubleToLongBits(TempoNativeFast.tempo_auto_segment_elapsed(ptr, nowS)),
            Double.doubleToLongBits(runtime.segmentElapsedS(nowS)));
        CorePose expected = runtime.expectedPose(nowS);
        if (TempoNativeFast.tempo_auto_expected_pose(ptr, nowS, out3) == 0) {
            assertEquals(null, expected);
        } else {
            assertEquals(out3[0], expected.xM());
            assertEquals(out3[1], expected.yM());
            assertEquals(out3[2], expected.headingRad());
        }
        com.tempo.internal.Point2d target = runtime.currentTarget();
        if (TempoNativeFast.tempo_auto_current_target(ptr, out2) == 0) {
            assertEquals(null, target);
        } else {
            assertEquals(out2[0], target.xM());
            assertEquals(out2[1], target.yM());
        }
        java.util.OptionalDouble heading = runtime.currentTargetHeading();
        if (TempoNativeFast.tempo_auto_current_target_heading(ptr, out1) == 0) {
            assertTrue(heading.isEmpty());
        } else {
            assertEquals(out1[0], heading.getAsDouble());
        }
        java.nio.IntBuffer completed = java.nio.IntBuffer.allocate(1);
        java.nio.DoubleBuffer lastAt = java.nio.DoubleBuffer.allocate(1);
        java.nio.ByteBuffer failed = java.nio.ByteBuffer.allocate(1);
        TempoNativeFast.tempo_auto_replan_stats(ptr, completed, lastAt, failed);
        double[] stats = runtime.replanStats();
        assertEquals(completed.get(0), (int) stats[0]);
        assertEquals(failed.get(0) != 0 ? 1.0 : 0.0, stats[2]);
        assertEquals(TempoNativeFast.tempo_auto_skipped_segments(ptr, null, 0),
            runtime.skippedCount());
        assertEquals(TempoNativeFast.tempo_auto_missed_segments(ptr, null, 0),
            runtime.missedCount());
    }

    @Test
    void theBlockAgreesWithTheSingleQueriesAtEveryRead() throws Exception {
        TempoAuto auto = route();
        auto.runtimeStartPose();
        NativeAutoRuntime runtime = (NativeAutoRuntime) read(TempoAuto.class, "nativeRt", auto);
        Pointer ptr = (Pointer) read(NativeAutoRuntime.class, "ptr", runtime);
        double now = 0.0;
        for (int tick = 0; tick < 400 && !auto.isComplete(now); tick++, now += 0.02) {
            CorePose at = auto.coreExpectedPose(now);
            auto.tick(at == null ? START : at, now);
            assertAgrees(runtime, ptr, now);
            // a read at another time than the tick's asks the core again.
            assertAgrees(runtime, ptr, now + 0.37);
            if (runtime.phaseCode() == 3) {
                auto.coordination().drainPendingBlockingCommands();
                auto.coordination().notifyBlockingDone(now);
                assertAgrees(runtime, ptr, now);
            }
        }
        assertTrue(auto.isComplete(now), "the route ran to its end");
        auto.close();
    }

    @Test
    void targetDistanceKeepsCoreBitsAcrossPosesAndNotifications() throws Exception {
        try (TempoAuto auto = route()) {
            CorePose pose = new CorePose(7.6, 9.6, 0.0);
            auto.tick(pose, 0.0);
            NativeAutoRuntime runtime = (NativeAutoRuntime) read(TempoAuto.class, "nativeRt", auto);
            for (CorePose query : new CorePose[] {pose, START,
                    new CorePose(Double.NaN, 10, 0)}) {
                var target = runtime.currentTarget();
                double expected = com.tempo.internal.CoreMath.hypot(
                    query.xM() - target.xM(), query.yM() - target.yM());
                assertEquals(Double.doubleToLongBits(expected),
                    Double.doubleToLongBits(runtime.currentTargetDistance(query)));
            }
            auto.coordination().notifyBlockingDone(0.0);
            auto.tick(START, 0.02);
            var target = runtime.currentTarget();
            assertEquals(com.tempo.internal.CoreMath.hypot(
                START.xM() - target.xM(), START.yM() - target.yM()),
                runtime.currentTargetDistance(START));
            auto.tick(new CorePose(Double.NaN, 10, 0), 0.04);
            assertTrue(Double.isNaN(runtime.currentTargetDistance(new CorePose(Double.NaN, 10, 0))));
        }
    }

    @Test
    void unavailableStatusCannotReportArrivalAtZero() throws Exception {
        try (TempoAuto auto = route()) {
            auto.tick(START, 0.0);
            NativeAutoRuntime runtime = (NativeAutoRuntime) read(TempoAuto.class, "nativeRt", auto);
            Field pointer = NativeAutoRuntime.class.getDeclaredField("ptr");
            Field valid = NativeAutoRuntime.class.getDeclaredField("statusValid");
            pointer.setAccessible(true);
            valid.setAccessible(true);
            Pointer ptr = (Pointer) pointer.get(runtime);
            try {
                pointer.set(runtime, null);
                valid.setBoolean(runtime, false);
                assertTrue(Double.isNaN(runtime.currentTargetDistance(new CorePose(0, 0, 0))));
            } finally {
                pointer.set(runtime, ptr);
                valid.setBoolean(runtime, false);
            }
        }
    }

    @Test
    void nativeStatusStorageMatchesArraysAtEveryPrefixAndKeepsCanaries() throws Exception {
        try (TempoAuto auto = route(); com.sun.jna.Memory memory = new com.sun.jna.Memory(256)) {
            auto.tick(START, 0.0);
            NativeAutoRuntime runtime = (NativeAutoRuntime) read(TempoAuto.class, "nativeRt", auto);
            Pointer ptr = (Pointer) read(NativeAutoRuntime.class, "ptr", runtime);
            for (int cap = 0; cap <= 28; cap++) {
                double[] expected = new double[cap];
                java.util.Arrays.fill(expected, -1234.5);
                memory.setMemory(0, memory.size(), (byte) 0x5a);
                for (int i = 0; i < cap; i++) memory.setDouble(8L + 8L * i, -1234.5);
                int count = TempoNativeFast.tempo_auto_status(ptr, 0.0, expected, cap);
                assertEquals(count, TempoNativeFast.tempo_auto_status(ptr, 0.0, memory.share(8), cap));
                for (int i = 0; i < cap; i++) {
                    assertEquals(Double.doubleToRawLongBits(expected[i]),
                        memory.getLong(8L + 8L * i), "slot " + i + " with capacity " + cap);
                }
                assertEquals(0x5a5a5a5a5a5a5a5aL, memory.getLong(0));
                assertEquals(0x5a5a5a5a5a5a5a5aL, memory.getLong(8L + 8L * cap));
            }
        }
    }

    @Test
    void thePlanKeyMovesWithAReplanAndAHandoffAndOtherwiseStands() {
        TempoAuto auto = route();
        auto.runtimeStartPose();
        long firstKey = 0;
        int changes = 0;
        long previous = 0;
        boolean shoved = false;
        double now = 0.0;
        for (int tick = 0; tick < 600 && !auto.isComplete(now); tick++, now += 0.02) {
            CorePose at = auto.coreExpectedPose(now);
            CorePose pose = at == null ? START : at;
            if (pose.xM() > 5.0) {
                shoved = true;
            }
            double y = shoved && auto.coordination().currentSegment() == 0
                ? pose.yM() + 0.6 : pose.yM();
            auto.tick(new CorePose(pose.xM(), y, pose.headingRad()), now);
            if (auto.phase() == TempoAuto.Phase.POST_BLOCKING) {
                auto.coordination().drainPendingBlockingCommands();
                auto.coordination().notifyBlockingDone(now);
            }
            long key = auto.coordination().planKey();
            if (tick == 0) {
                firstKey = key;
            } else if (key != previous) {
                changes++;
            }
            previous = key;
        }
        assertNotEquals(0L, firstKey);
        assertTrue(changes >= 2, "a replan and a handoff each moved the key: " + changes);
        auto.close();
    }
}
