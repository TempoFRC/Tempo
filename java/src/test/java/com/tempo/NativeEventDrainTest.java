package com.tempo;

import com.tempo.config.TestConfigs;
import static com.tempo.testcommands.TestCommands.*;

import com.tempo.internal.CorePose;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.tempo.config.RobotFootprint;
import com.tempo.config.SwerveModules;
import com.tempo.config.TempoConfig;
import com.tempo.internal.ComposerAccess;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.wpilibj2.command.Command;
import java.lang.reflect.Field;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.concurrent.atomic.AtomicInteger;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

class NativeEventDrainTest {
    private static final CorePose START = new CorePose(2.0, 10.0, 0.0);
    @TempDir Path scratch;

    @BeforeEach
    void setUp() throws Exception {
        Path pack = scratch.resolve("pack.toml");
        Files.writeString(pack, """
            [meta]
            name = "NativeEventDrain"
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
        Tempo.configureForTesting(TestConfigs.exact(ReplanSettings.defaults().disabled(),
            TrajectoryConstraints.defaults(), FollowerGains.defaults(),
            RobotFootprint.circle(0.4)), pack);
    }

    @AfterEach void tearDown() { Tempo.resetForTesting(); }

    private static NativeAutoRuntime nativeRuntime(TempoAuto auto) throws Exception {
        Field field = TempoAuto.class.getDeclaredField("nativeRt");
        field.setAccessible(true);
        return (NativeAutoRuntime) field.get(auto);
    }

    @Test
    void successfulTicksDrainJavaCommandsExactlyOnce() {
        Command during = new Command() {};
        try (TempoAuto auto = ComposerAccess.newRuntime(Composer.startAt(START)
                .originAlliance(Alliance.NEUTRAL).to(16.0, 10.0).run(0, 1, during))) {
            auto.tick(START, 0.0);
            assertEquals(List.of(during), commands(auto.drainPendingScheduleCommands()));
            assertTrue(commands(auto.drainPendingScheduleCommands()).isEmpty());
            for (int i = 0; i < 100; i++) {
                auto.tick(START, 0.0);
                assertTrue(commands(auto.drainPendingScheduleCommands()).isEmpty());
            }
        }
    }

    /** {@code count} leg-entry hooks, more than the 64 triggers a leg may carry. */
    private static List<Command> entryHooks(Composer composer, int count) {
        List<Command> hooks = new java.util.ArrayList<>();
        for (int i = 0; i < count; i++) {
            Command hook = new Command() {};
            hooks.add(hook);
            composer.runDuringForTesting(lifecycle(hook));
        }
        return hooks;
    }

    @Test
    void everyEventCountAcrossTwoBufferBoundariesPreservesOrder() {
        for (int count = 0; count <= 129; count++) {
            for (boolean notify : new boolean[] {false, true}) {
                Composer route = Composer.startAt(START).originAlliance(Alliance.NEUTRAL)
                    .to(16.0, 10.0);
                if (notify) route.runBefore(new Command() {});
                List<Command> hooks = entryHooks(route, count);
                try (TempoAuto auto = ComposerAccess.newRuntime(route)) {
                    auto.tick(START, 0.0);
                    if (notify) {
                        assertTrue(commands(auto.drainPendingScheduleCommands()).isEmpty());
                        auto.notifyBlockingDone(0.02);
                    }
                    assertEquals(hooks, commands(auto.drainPendingScheduleCommands()), "count " + count);
                    auto.tick(START, 0.04);
                    assertTrue(commands(auto.drainPendingScheduleCommands()).isEmpty());
                }
            }
        }
    }

    /**
     * the tick's buffer holds 64 firings and reports all 70. The six that did not fit
     * stay queued in the core, and the drain after the tick takes them on the same loop,
     * as C++ does, so none starts a loop late or is lost when the route finishes.
     */
    @Test
    void seventyHooksFiredByATickAllDrainOnThatLoop() {
        Composer route = Composer.startAt(START).originAlliance(Alliance.NEUTRAL).to(16.0, 10.0);
        List<Command> hooks = entryHooks(route, 70);
        try (TempoAuto auto = ComposerAccess.newRuntime(route)) {
            auto.tick(START, 0.0);
            assertEquals(hooks, commands(auto.drainPendingScheduleCommands()));
            assertTrue(commands(auto.drainPendingScheduleCommands()).isEmpty());
        }
    }

    /**
     * a drain writes at most 64 firings. A full buffer may leave more queued, so the
     * drain goes on until one comes back short.
     */
    @Test
    void seventyHooksFiredByANotificationAllDrainAtOnce() {
        Composer route = Composer.startAt(START).originAlliance(Alliance.NEUTRAL).to(16.0, 10.0)
            .runBefore(new Command() {});
        List<Command> hooks = entryHooks(route, 70);
        try (TempoAuto auto = ComposerAccess.newRuntime(route)) {
            auto.tick(START, 0.0);
            assertTrue(commands(auto.drainPendingScheduleCommands()).isEmpty());
            auto.notifyBlockingDone(0.02);
            assertEquals(hooks, commands(auto.drainPendingScheduleCommands()));
            assertTrue(commands(auto.drainPendingScheduleCommands()).isEmpty());
        }
    }

    /**
     * notifyFailed moves the leg out of DRIVING, so the phase the last tick cached is
     * stale; and like every notification it may queue firings, so the next drain asks
     * the core for them.
     */
    @Test
    void aFailureNotificationRereadsThePhaseAndTheQueue() throws Exception {
        Command during = new Command() {};
        try (TempoAuto auto = ComposerAccess.newRuntime(Composer.startAt(START)
                .originAlliance(Alliance.NEUTRAL).to(16.0, 10.0).run(0, 1, during))) {
            auto.tick(START, 0.0);
            assertEquals(List.of(during), commands(auto.drainPendingScheduleCommands()));
            assertEquals(TempoAuto.Phase.DRIVING, auto.phase());

            NativeAutoRuntime runtime = nativeRuntime(auto);
            Field pending = NativeAutoRuntime.class.getDeclaredField("nativeFiredMayBePending");
            pending.setAccessible(true);
            assertFalse(pending.getBoolean(runtime), "the tick left the queue known to be empty");

            auto.coordination().notifySegmentFailed(0.02);
            // the failed leg moves past its runAfter at once, and it was the route's last.
            assertEquals(TempoAuto.Phase.DONE, auto.phase());
            assertTrue(pending.getBoolean(runtime), "the drain after a notification asks the core");
            assertTrue(commands(auto.drainPendingScheduleCommands()).isEmpty());
        }
    }

    @Test
    void notificationFiresAreDrainedWithoutAnotherTick() {
        Command during = new Command() {};
        try (TempoAuto auto = ComposerAccess.newRuntime(Composer.startAt(START)
                .originAlliance(Alliance.NEUTRAL).to(16.0, 10.0)
                .runBefore(new Command() {}).run(0, 1, during))) {
            auto.tick(START, 0.0);
            assertTrue(commands(auto.drainPendingScheduleCommands()).isEmpty());
            auto.notifyBlockingDone(0.02);
            assertEquals(List.of(during), commands(auto.drainPendingScheduleCommands()));
            assertTrue(commands(auto.drainPendingScheduleCommands()).isEmpty());
            auto.notifySegmentArrivedByTolerance(0.04);
            auto.notifyBlockingDone(0.04);
            assertTrue(commands(auto.drainPendingScheduleCommands()).isEmpty());
        }
    }

    @Test
    void invalidAndFailedTicksDoNotForgetUndrainedNotifications() throws Exception {
        for (boolean fault : new boolean[] {false, true}) {
            Command during = new Command() {};
            try (TempoAuto auto = ComposerAccess.newRuntime(Composer.startAt(START)
                    .originAlliance(Alliance.NEUTRAL).to(16.0, 10.0)
                    .runBefore(new Command() {}).run(0, 1, during))) {
                auto.tick(START, 0.0);
                NativeAutoRuntime runtime = nativeRuntime(auto);
                auto.notifyBlockingDone(0.02);
                if (fault) runtime.faultNextTickForTest();
                runtime.tick(fault ? START : new CorePose(Double.NaN, 10.0, 0.0), 0.04);
                if (fault) assertTrue(runtime.tickFault().contains("auto handle is null"));
                assertEquals(List.of(new com.tempo.internal.AutoCoordination.HookEvent(lifecycle(during), false)),
                    runtime.drainFired());
                assertTrue(runtime.drainFired().isEmpty());
            }
        }
    }

    @Test
    void reentrantFollowerNotificationsPreserveLocalThenNativeEventOrder() {
        Command first = new Command() {};
        Command second = new Command() {};
        TempoAuto[] owner = new TempoAuto[1];
        AtomicBoolean notify = new AtomicBoolean(true);
        Composer route = Composer.startAt(START).originAlliance(Alliance.NEUTRAL)
            .to(8.0, 10.0).arrival(Arrival.STOP).run(0, 1, first)
            .control(Control.custom(context -> {
                if (notify.getAndSet(false)) {
                    owner[0].notifySegmentArrivedByTolerance(0.0);
                    owner[0].notifyBlockingDone(0.0);
                    owner[0].notifyBlockingDone(0.0);
                }
                return context.suggested();
            }))
            .to(16.0, 10.0).control(Control.standard())
            .runBefore(new Command() {}).run(0, 1, second);
        try (TempoAuto auto = ComposerAccess.newRuntime(route)) {
            owner[0] = auto;
            auto.tick(START, 0.0);
            assertFalse(notify.get(), "custom follower ran");
            assertEquals(1, auto.currentSegment());
            assertEquals(TempoAuto.Phase.DRIVING, auto.phase());
            assertEquals(List.of(first, second), commands(auto.drainPendingScheduleCommands()));
            assertTrue(commands(auto.drainPendingScheduleCommands()).isEmpty());
        }
    }

    @Test
    void freshInputReentryPreservesAllFiredCommands() {
        Command first = new Command() {};
        Command second = new Command() {};
        AtomicInteger firstReads = new AtomicInteger();
        AtomicInteger secondReads = new AtomicInteger();
        Composer route = Composer.startAt(START).originAlliance(Alliance.NEUTRAL)
            .to(8.0, 10.0).arrival(Arrival.STOP).run(0, 1, first)
            .endWhen(() -> { firstReads.incrementAndGet(); return true; })
            .to(16.0, 10.0).run(0, 1, second)
            .endWhen(() -> { secondReads.incrementAndGet(); return false; });
        try (TempoAuto auto = ComposerAccess.newRuntime(route)) {
            auto.tick(START, 0.0);
            assertTrue(firstReads.get() > 0);
            assertTrue(secondReads.get() > 0, "the new segment got fresh host inputs");
            assertEquals(1, auto.currentSegment());
            assertEquals(List.of(first, second), commands(auto.drainPendingScheduleCommands()));
            assertTrue(commands(auto.drainPendingScheduleCommands()).isEmpty());
        }
    }

    @Test
    void supplierExceptionAfterNativeReentryLeavesEventsDrainable() {
        Command first = new Command() {};
        Command second = new Command() {};
        AtomicBoolean advance = new AtomicBoolean();
        Composer route = Composer.startAt(START).originAlliance(Alliance.NEUTRAL)
            .to(8.0, 10.0).arrival(Arrival.STOP).run(0, 1, first)
            .endWhen(advance::get)
            .to(16.0, 10.0).run(0, 1, second)
            .endWhen(() -> { throw new IllegalStateException("supplier failed"); });
        try (TempoAuto auto = ComposerAccess.newRuntime(route)) {
            auto.tick(START, 0.0);
            assertEquals(List.of(first), commands(auto.drainPendingScheduleCommands()));
            advance.set(true);
            assertThrows(IllegalStateException.class, () -> auto.tick(START, 0.02));
            assertEquals(List.of(second), commands(auto.drainPendingScheduleCommands()));
            assertTrue(commands(auto.drainPendingScheduleCommands()).isEmpty());
        }
    }

    @Test
    void cancellationPreservesCommandsQueuedByNotification() {
        for (boolean tickBeforeCancel : new boolean[] {false, true}) {
            Command during = new Command() {};
            try (TempoAuto auto = ComposerAccess.newRuntime(Composer.startAt(START)
                    .originAlliance(Alliance.NEUTRAL).to(16.0, 10.0)
                    .runBefore(new Command() {}).run(0, 1, during))) {
                auto.tick(START, 0.0);
                assertTrue(commands(auto.drainPendingScheduleCommands()).isEmpty());
                auto.notifyBlockingDone(0.02);
                if (tickBeforeCancel) auto.tick(START, 0.04);
                auto.cancel();
                assertEquals(TempoAuto.Phase.CANCELLED, auto.phase());
                assertEquals(List.of(during), commands(auto.drainPendingScheduleCommands()));
                assertTrue(commands(auto.drainPendingScheduleCommands()).isEmpty());
            }
        }
    }

    @Test
    void predicateCallbackDrainCannotHideEventsFromTheFollowingNativeTick() {
        Tempo.configureForTesting(TestConfigs.exact(SwerveModules.SDS.MK4i(
            SwerveModules.SdsMk4iGear.L2, DCMotor.getKrakenX60Foc(1),
            edu.wpi.first.units.Units.Amps.of(60.0)), 52.0,
            new Translation2d[] {
                new Translation2d(0.31, 0.29), new Translation2d(0.31, -0.29),
                new Translation2d(-0.31, 0.29), new Translation2d(-0.31, -0.29)},
            ReplanSettings.defaults().disabled(), FollowerGains.defaults()),
            scratch.resolve("pack.toml"));
        TempoAuto[] owner = new TempoAuto[1];
        AtomicInteger predicateReads = new AtomicInteger();
        Command first = new Command() {};
        Command second = new Command() {};
        AtomicBoolean advance = new AtomicBoolean();
        Composer route = Composer.startAt(START).originAlliance(Alliance.NEUTRAL)
            .to(8.0, 10.0).arrival(Arrival.STOP).run(0, 1, first).control(Control.standard())
            .endWhen(() -> {
                predicateReads.incrementAndGet();
                assertTrue(owner[0].drainPendingScheduleCommands().isEmpty());
                return advance.get();
            })
            .to(16.0, 10.0).control(Control.standard()).run(0, 1, second)
            .endWhen(() -> { throw new IllegalStateException("supplier failed"); });
        try (TempoAuto auto = ComposerAccess.newRuntime(route)) {
            owner[0] = auto;
            auto.tick(START, 0.0);
            assertEquals(List.of(first), commands(auto.drainPendingScheduleCommands()));
            advance.set(true);
            assertThrows(IllegalStateException.class, () -> auto.tick(START, 0.02));
            assertTrue(predicateReads.get() >= 2);
            assertEquals(List.of(second), commands(auto.drainPendingScheduleCommands()));
            assertTrue(commands(auto.drainPendingScheduleCommands()).isEmpty());
        }
    }
}
