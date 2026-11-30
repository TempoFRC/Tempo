package com.tempo;

import com.tempo.config.TestConfigs;
import static com.tempo.testcommands.TestCommands.*;

import edu.wpi.first.math.kinematics.ChassisSpeeds;

import com.tempo.internal.CoreSpeeds;

import com.tempo.internal.CorePose;

import static org.junit.jupiter.api.Assertions.*;

import com.tempo.config.RobotFootprint;
import com.tempo.config.TempoConfig;
import com.tempo.internal.ComposerAccess;
import edu.wpi.first.wpilibj2.command.Commands;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.concurrent.atomic.AtomicInteger;
import java.util.concurrent.atomic.AtomicReference;
import java.util.function.Supplier;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

class TempoAutoWarmLifecycleTest {
    @TempDir Path directory;
    private static final CorePose START = new CorePose(2.0, 5.0, 0.0);

    @BeforeEach
    void configure() throws Exception {
        Path pack = directory.resolve("open.toml");
        Files.writeString(pack, """
            [meta]
            name = "Warm"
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

    @AfterEach
    void cleanup() { Tempo.resetForTesting(); }

    @Test
    void unknownAllianceWarmCacheIsInvalidatedWhenAllianceArrives() {
        AtomicReference<Alliance> alliance = new AtomicReference<>();
        com.tempo.internal.LiveAlliance.sourceForTesting(alliance::get);
        try (TempoAuto auto = ComposerAccess.newRuntime(Composer.startAt(START)
                .originAlliance(Alliance.BLUE).to(6.0, 5.0))) {
            auto.warm();
            assertTrue(auto.warmConsistent());
            alliance.set(Alliance.RED);
            assertFalse(auto.warmConsistent());
        }
    }

    @Test
    void warmCannotResurrectCancelledUnstartedRuntime() {
        try (TempoAuto auto = ComposerAccess.newRuntime(Composer.startAt(START)
                .originAlliance(Alliance.NEUTRAL).to(6.0, 5.0))) {
            auto.cancel();
            auto.warm();
            assertEquals(TempoAuto.Phase.CANCELLED, auto.phase());
            assertTrue(auto.isComplete(0.0));
            assertEquals(CoreSpeeds.ZERO, auto.tick(START, 0.0));
        }
    }

    @Test
    void warmLeavesGuardsTriggersAndControlHooksForTheEnabledTick() {
        AtomicInteger calls = new AtomicInteger();
        AtomicBoolean enabled = new AtomicBoolean();
        var trigger = Commands.none();
        Supplier<TempoAuto> route = () -> ComposerAccess.newRuntime(
            Composer.startAt(START).originAlliance(Alliance.NEUTRAL)
                .control(Control.custom(context -> {
                    calls.incrementAndGet();
                    return context.suggested();
                })).to(6.0, 5.0)
                .endWhen(() -> { calls.incrementAndGet(); return !enabled.get(); })
                .run(Condition.matchTime(0.0), trigger).to(8.0, 5.0));
        try (TempoAuto warm = route.get(); TempoAuto cold = route.get()) {
            warm.warm();
            warm.warm();
            assertEquals(0, calls.get());
            assertEquals(TempoAuto.Phase.NOT_STARTED, warm.phase());
            assertEquals(0, warm.currentSegment());
            assertEquals(8, warm.plannedPoses(8).length);
            assertTrue(commands(warm.drainPendingScheduleCommands()).isEmpty());
            enabled.set(true);
            for (double now : new double[] {12.0, 12.02, 12.1}) {
                assertEquals(cold.tick(START, now), warm.tick(START, now));
                assertEquals(cold.currentSegmentElapsedS(now), warm.currentSegmentElapsedS(now));
                assertEquals(commands(cold.drainPendingScheduleCommands()), commands(warm.drainPendingScheduleCommands()));
                assertEquals(0, warm.currentSegment());
            }
        }
    }

    @Test
    void warmDoesNotOfferBlockingHooksUntilFirstTick() {
        var before = Commands.none();
        try (TempoAuto auto = ComposerAccess.newRuntime(Composer.startAt(START)
                .originAlliance(Alliance.NEUTRAL).to(6.0, 5.0).runBefore(before))) {
            auto.warm();
            assertTrue(commands(auto.drainPendingBlockingCommands()).isEmpty());
            auto.tick(START, 15.0);
            assertEquals(java.util.List.of(before), commands(auto.drainPendingBlockingCommands()));
        }
    }

    @Test
    void invalidTicksDoNotSampleGuardsOrRunCustomControl() {
        for (boolean started : new boolean[] {false, true}) {
            AtomicInteger calls = new AtomicInteger();
            // a leg's Condition.when trigger, an aim's when activation and an aim supplier
            AtomicInteger whenCalls = new AtomicInteger();
            AtomicInteger aimWhenCalls = new AtomicInteger();
            AtomicInteger supplierCalls = new AtomicInteger();
            try (TempoAuto auto = ComposerAccess.newRuntime(Composer.startAt(START)
                    .originAlliance(Alliance.NEUTRAL)
                    .control(Control.custom(context -> {
                        calls.incrementAndGet();
                        return new ChassisSpeeds(1.0, 0.0, 0.0);
                    })).to(6.0, 5.0)
                    .endWhen(() -> { calls.incrementAndGet(); return false; })
                    .run(Condition.when(() -> { whenCalls.incrementAndGet(); return false; }),
                        Commands.none())
                    .aimTarget(Condition.when(
                        () -> { aimWhenCalls.incrementAndGet(); return false; }),
                        () -> new edu.wpi.first.math.geometry.Rotation2d(Math.PI / 2))
                    .aimTarget(() -> {
                        supplierCalls.incrementAndGet();
                        return new edu.wpi.first.math.geometry.Rotation2d();
                    }))) {
                if (started) {
                    auto.tick(START, 10.0);
                    assertTrue(whenCalls.get() > 0 && aimWhenCalls.get() > 0
                        && supplierCalls.get() > 0, "a tick with a pose samples all three");
                }
                calls.set(0);
                whenCalls.set(0);
                aimWhenCalls.set(0);
                supplierCalls.set(0);
                assertEquals(CoreSpeeds.ZERO, auto.tick(START, Double.NaN));
                assertEquals(CoreSpeeds.ZERO, auto.tick(START, Double.POSITIVE_INFINITY));
                assertEquals(CoreSpeeds.ZERO, auto.tick(new CorePose(Double.NaN, 5, 0), 10.02));
                assertEquals(CoreSpeeds.ZERO, auto.tick(new CorePose(2, 5, Double.NaN), 10.02));
                assertEquals(CoreSpeeds.ZERO,
                    auto.tick(new CorePose(2, 5, Double.POSITIVE_INFINITY), 10.02));
                assertEquals(CoreSpeeds.ZERO,
                    auto.tick(new CorePose(2, 5, Double.NEGATIVE_INFINITY), 10.02));
                assertEquals(0, calls.get());
                assertEquals(0, whenCalls.get(), "a Condition.when trigger sampled without a pose");
                assertEquals(0, aimWhenCalls.get(), "an aim's when sampled without a pose");
                assertEquals(0, supplierCalls.get(), "an aim supplier sampled without a pose");
                assertEquals(new CoreSpeeds(1.0, 0.0, 0.0), auto.tick(START, 10.04));
                assertEquals(2, calls.get());
                assertTrue(whenCalls.get() > 0, "the next tick with a pose samples the trigger");
                assertTrue(aimWhenCalls.get() > 0, "and the aim's when");
                assertTrue(supplierCalls.get() > 0, "and the aim supplier");
                assertNull(auto.tickFault());
            }
        }
    }
}
