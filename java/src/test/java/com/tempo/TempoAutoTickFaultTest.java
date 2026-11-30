package com.tempo;

import com.tempo.config.TestConfigs;
import com.tempo.internal.CoreSpeeds;

import com.tempo.internal.CorePose;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertSame;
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

/**
 * a tick the core refuses (-1) ends the auto with the core's reason and a zero command.
 *
 * <p>the core writes {@code [0, 0, 0]} and names the cause on every -1 path, and a handle
 * whose tick panicked keeps answering -1 until it is freed. The wrapper's half of that
 * contract is pinned here: the command for the refused tick is zero, the reason is read
 * off the error slot and latched, the auto reads CANCELLED and complete so the command
 * running it ends, and no later tick drives the handle again.
 *
 * <p>the mid-run case stands in for the poisoned handle through a seam that routes one
 * native call to a null handle, which is a -1 the core produces for real.
 *
 * <p>a -1 means the handle is unusable, nothing less. A first tick with a non-finite pose
 * is a tick the core cannot use, not a fault: it commands zero, leaves the route unstarted
 * and the next finite tick starts it, so one bad odometry frame at enable costs a loop
 * period and not the auto. That boundary is pinned here too.
 */
class TempoAutoTickFaultTest {

    private static final String PACK = """
        [meta]
        name = "TickFault"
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
    private static final double TICK_S = 0.02;

    private Path packPath;

    @BeforeEach
    void setUp() throws IOException {
        packPath = Files.createTempFile("tempo-tick-fault-", ".toml");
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

    /** a runtime on a null handle: every native read refuses, as it does on a null route. */
    private static NativeAutoRuntime refusingRuntime() throws Exception {
        java.lang.reflect.Constructor<NativeAutoRuntime> constructor =
            NativeAutoRuntime.class.getDeclaredConstructor(
                com.sun.jna.Pointer.class, java.util.List.class, TreeSlots.Layout.class);
        constructor.setAccessible(true);
        return constructor.newInstance(null, java.util.List.of(),
            new TreeSlots.Layout(java.util.List.of()));
    }

    private static TempoAuto runtime() {
        Composer route = Composer.startAt(START).originAlliance(Alliance.NEUTRAL).to(8.0, 10.0);
        return com.tempo.internal.ComposerAccess.newRuntime(route);
    }

    @Test
    void aFaultMidRunZeroesTheCommandNamesTheCauseAndEndsTheAuto() {
        try (TempoAuto auto = runtime()) {
            // Drive until the follower is commanding real motion, so the tick that
            // follows has a non-zero command to forget.
            boolean moving = false;
            double t = 0.0;
            for (int i = 0; i < 25 && !moving; i++, t += TICK_S) {
                CoreSpeeds cmd = auto.tick(START, t);
                moving = cmd.vxMps() != 0.0 || cmd.vyMps() != 0.0;
            }
            assertTrue(moving, "the route must be driving before the fault is injected");
            assertEquals(TempoAuto.Phase.DRIVING, auto.phase());
            assertNull(auto.tickFault(), "no fault before one is injected");

            auto.faultNextTickForTest();
            CoreSpeeds faulted = auto.tick(START, t);
            t += TICK_S;

            assertEquals(CoreSpeeds.ZERO, faulted, "a refused tick commands zero");
            assertTrue(auto.tickFault() != null && auto.tickFault().contains("auto handle is null"),
                "the core's reason is latched, got " + auto.tickFault());
            assertEquals(TempoAuto.Phase.CANCELLED, auto.phase(),
                "a refused tick ends the auto");
            assertTrue(auto.isComplete(t), "the wrapper command ends on isComplete()");

            // the handle is never driven again: every later tick is zero and the auto
            // stays cancelled with the same reason.
            for (int i = 0; i < 5; i++, t += TICK_S) {
                assertEquals(CoreSpeeds.ZERO, auto.tick(START, t));
            }
            assertEquals(TempoAuto.Phase.CANCELLED, auto.phase());
            assertTrue(auto.tickFault().contains("auto handle is null"));
        }
    }

    @Test
    void anUnusableFirstTickCommandsZeroAndLeavesTheAutoLive() {
        try (TempoAuto auto = runtime()) {
            CorePose unknown = new CorePose(Double.NaN, 10.0, 0.0);

            CoreSpeeds cmd = auto.tick(unknown, 0.0);

            assertEquals(CoreSpeeds.ZERO, cmd, "a tick the core cannot use commands a stop");
            assertNull(auto.tickFault(), "an unusable input is not a fault of the handle");
            assertEquals(TempoAuto.Phase.NOT_STARTED, auto.phase(), "the route stays unstarted");
            assertFalse(auto.isComplete(0.0), "the wrapper command keeps running");

            // the next finite tick starts the route, and it drives.
            boolean moving = false;
            double t = TICK_S;
            for (int i = 0; i < 25 && !moving; i++, t += TICK_S) {
                CoreSpeeds later = auto.tick(START, t);
                moving = later.vxMps() != 0.0 || later.vyMps() != 0.0;
            }
            assertEquals(TempoAuto.Phase.DRIVING, auto.phase(),
                "a finite pose after the skipped tick starts the auto");
            assertTrue(moving, "and the follower commands motion");
            assertNull(auto.tickFault());
        }
    }

    /**
     * the pose and progress reads share one out-parameter buffer with every other
     * three-double read on the runtime. The core answers each with a status byte and
     * leaves the buffer untouched when it refuses, so a refused read has to report
     * nothing rather than the numbers the previous read left behind.
     *
     * <p>a null handle is the refusal the core produces for real; the constructor is
     * reached directly because no route can hand the runtime one.
     */
    @Test
    void aRefusedReadReportsNothingInsteadOfThePreviousRead() throws Exception {
        NativeAutoRuntime refusing = refusingRuntime();

        java.lang.reflect.Field buffer = NativeAutoRuntime.class.getDeclaredField("out3");
        buffer.setAccessible(true);
        double[] previousRead = (double[]) buffer.get(refusing);
        previousRead[0] = 7.5;
        previousRead[1] = 3.25;
        previousRead[2] = 1.5;

        assertNull(refusing.runtimeStartPose(), "a refused start-pose read has no pose");
        assertNull(refusing.progress(0.5), "a refused progress read has no progress");
    }

    /**
     * and the auto answers a refused read from what it knows: the authored start in the
     * runtime frame, and the leg counters it keeps alongside the core's.
     */
    @Test
    void theAutoAnswersAPoseAndProgressTheCoreRefuses() throws Exception {
        try (TempoAuto auto = runtime()) {
            auto.tick(START, 0.0);
            auto.tick(START, TICK_S);

            java.lang.reflect.Field runtimeField = TempoAuto.class.getDeclaredField("nativeRt");
            runtimeField.setAccessible(true);
            Object live = runtimeField.get(auto);
            runtimeField.set(auto, refusingRuntime());
            try {
                assertEquals(START.xM(), auto.coordination().runtimeStartPose().xM(), 1e-9);
                assertEquals(START.yM(), auto.coordination().runtimeStartPose().yM(), 1e-9);
                TempoAuto.Progress progress = auto.progress(2.0 * TICK_S);
                assertEquals(1, progress.of(), "the auto counts its own legs");
                assertEquals(2.0 * TICK_S, progress.elapsedS(), 1e-9);
            } finally {
                runtimeField.set(auto, live);
            }
        }
    }

    /** the latched reason and the CANCELLED phase outlive the native handle. */
    @Test
    void theFaultIsStillReadableAfterClose() {
        TempoAuto auto = runtime();
        auto.tick(START, 0.0);
        auto.faultNextTickForTest();
        auto.tick(START, TICK_S);
        auto.close();

        assertEquals(TempoAuto.Phase.CANCELLED, auto.phase());
        assertTrue(auto.isComplete(TICK_S));
        assertTrue(auto.tickFault().contains("auto handle is null"));
    }

    /**
     * an end_when predicate that throws while the auto is ticked directly cancels the core
     * run before the exception reaches the caller, as Python's TempoAuto.tick does and C++'s
     * TempoAuto::tick does. It is not a tick fault. The run reads CANCELLED and complete,
     * and the next tick commands zero.
     */
    @Test
    void aThrowingEndWhenCancelsTheCoreRunBeforeItReachesTheCaller() {
        RuntimeException broken = new IllegalStateException("beam break read failed");
        boolean[] throwNext = {false};
        Composer route = Composer.startAt(START).originAlliance(Alliance.NEUTRAL).to(8.0, 10.0)
            .endWhen(() -> {
                if (throwNext[0]) {
                    throwNext[0] = false;
                    throw broken;
                }
                return false;
            });
        try (TempoAuto auto = com.tempo.internal.ComposerAccess.newRuntime(route)) {
            boolean moving = false;
            double t = 0.0;
            for (int i = 0; i < 25 && !moving; i++, t += TICK_S) {
                CoreSpeeds cmd = auto.tick(START, t);
                moving = cmd.vxMps() != 0.0 || cmd.vyMps() != 0.0;
            }
            assertTrue(moving, "the route must be driving before the predicate throws");

            throwNext[0] = true;
            double thrownAt = t;
            RuntimeException thrown = assertThrows(RuntimeException.class,
                () -> auto.tick(START, thrownAt));
            assertSame(broken, thrown);
            t += TICK_S;

            assertEquals(TempoAuto.Phase.CANCELLED, auto.phase(),
                "the core run is cancelled before the exception leaves the tick");
            assertTrue(auto.isComplete(t));
            assertNull(auto.tickFault(), "a robot-code exception is not a tick fault");
            assertEquals(CoreSpeeds.ZERO, auto.tick(START, t), "a later tick commands zero");
            assertEquals(TempoAuto.Phase.CANCELLED, auto.phase());
        }
    }
}
