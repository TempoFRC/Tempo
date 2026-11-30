package com.tempo.wpi;

import static com.tempo.TestPoses.wpiPose;
import static com.tempo.testcommands.TestCommands.*;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNotSame;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.tempo.Alliance;
import com.tempo.Composer;
import com.tempo.Tempo;
import com.tempo.TempoAuto;
import com.tempo.config.LimitsConfigs;
import com.tempo.config.MecanumConfigs;
import com.tempo.config.RobotFootprint;
import com.tempo.config.TempoConfig;
import com.tempo.internal.Background;
import com.tempo.internal.ComposerAccess;
import com.tempo.internal.CoreSpeeds;
import com.tempo.internal.LiveConfig;
import com.tempo.internal.TestSchedulerPort;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Subsystem;
import java.lang.reflect.Field;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Set;
import java.util.concurrent.ConcurrentHashMap;
import java.util.concurrent.CountDownLatch;
import java.util.concurrent.TimeUnit;
import java.util.function.Consumer;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/**
 * on a robot, where the loop does not wait for background work: a tunable change hands its
 * answers to the urgent helper, a later tick installs the finished config with one swap, and
 * team suppliers run only on the loop.
 */
class LiveRebuildTest {
    private static final Path PACK =
        Path.of("../tests/fixtures/planning/fields/rebuilt2026Legacy.toml");
    private static final Pose2d START = wpiPose(2.0, 2.0, 0.0);

    private final double[] speed = {3.0};
    private final double[] tolerance = {0.05};
    private final double[] kp = {5.0};
    private final Set<String> supplierThreads = ConcurrentHashMap.newKeySet();
    private CountDownLatch helperHeld;

    @BeforeEach
    void setUp() {
        Tempo.configureForTesting(new TempoConfig().withMecanum(new MecanumConfigs())
            .withFootprint(RobotFootprint.circle(0.4))
            .withLimits(new LimitsConfigs().maxVelocity(() -> {
                supplierThreads.add(Thread.currentThread().getName());
                return speed[0];
            }).maxAcceleration(4.0))
            .withTolerance(() -> tolerance[0], () -> 0.05)
            .withPID(() -> kp[0], () -> 3.0), PACK);
        com.tempo.internal.LiveAlliance.sourceForTesting(() -> Alliance.BLUE);
        WarmSelection.resetForTesting();
        Background.loopWaitsForTesting(false);
    }

    @AfterEach
    void tearDown() throws Exception {
        releaseHelper();
        awaitHelpers();
        Tempo.resetForTesting();
    }

    private void holdHelper() throws Exception {
        CountDownLatch running = new CountDownLatch(1);
        CountDownLatch release = new CountDownLatch(1);
        helperHeld = release;
        Background.submitUrgent(() -> {
            running.countDown();
            try {
                release.await(20, TimeUnit.SECONDS);
            } catch (InterruptedException interrupted) {
                Thread.currentThread().interrupt();
            }
            return null;
        });
        assertTrue(running.await(10, TimeUnit.SECONDS), "the helper took the holding task");
    }

    private void releaseHelper() {
        if (helperHeld != null) {
            helperHeld.countDown();
            helperHeld = null;
        }
    }

    private static void awaitHelpers() throws Exception {
        long deadline = System.nanoTime() + 20_000_000_000L;
        while (!Background.idle() && System.nanoTime() < deadline) {
            Thread.sleep(1);
        }
        assertTrue(Background.idle(), "the helpers finished");
    }

    // ticks until a finished rebuild is installed
    private static boolean landAfterHelpers() throws Exception {
        awaitHelpers();
        return LiveConfig.pollNow();
    }

    @Test
    void aChangeIsBuiltOffTheLoopAndInstalledOnALaterTick() throws Exception {
        TempoConfig before = Tempo.config();
        holdHelper();
        speed[0] = 2.0;
        assertFalse(LiveConfig.pollNow(), "the sample hands the answers over and returns");
        assertSame(before, Tempo.config(), "nothing is installed while the helper builds");
        assertTrue(LiveConfig.rebuilding());
        releaseHelper();
        assertTrue(landAfterHelpers());
        assertNotSame(before, Tempo.config());
        assertEquals(2.0, Tempo.config().constraints().maxVelocityMps());
        assertFalse(LiveConfig.rebuilding());
        assertEquals(Set.of(Thread.currentThread().getName()), supplierThreads,
            "a team supplier runs only on the loop");
    }

    @Test
    void theNewestAnswersWinAndOneRebuildIsInFlight() throws Exception {
        TempoConfig before = Tempo.config();
        holdHelper();
        speed[0] = 2.8;
        assertFalse(LiveConfig.pollNow());
        speed[0] = 2.6;
        assertFalse(LiveConfig.pollNow());
        speed[0] = 2.4;
        assertFalse(LiveConfig.pollNow());
        assertSame(before, Tempo.config());
        releaseHelper();

        List<Double> installed = new ArrayList<>();
        long deadline = System.nanoTime() + 20_000_000_000L;
        while (LiveConfig.rebuilding() && System.nanoTime() < deadline) {
            double now = Tempo.config().constraints().maxVelocityMps();
            if (installed.isEmpty() || installed.get(installed.size() - 1) != now) {
                installed.add(now);
            }
            Thread.sleep(1);
        }
        assertEquals(2.4, Tempo.config().constraints().maxVelocityMps());
        assertFalse(installed.contains(2.6), "an answer overtaken while waiting never installs");
    }

    @Test
    void aRouteBuildReadsOneWholeConfig() throws Exception {
        holdHelper();
        speed[0] = 2.0;
        tolerance[0] = 0.09;
        assertFalse(LiveConfig.pollNow());
        TempoConfig during = Tempo.config();
        assertEquals(3.0, during.constraints().maxVelocityMps());
        assertEquals(0.05, during.defaultTranslationToleranceM());
        releaseHelper();
        assertTrue(landAfterHelpers());
        TempoConfig after = Tempo.config();
        assertEquals(2.0, after.constraints().maxVelocityMps());
        assertEquals(0.09, after.defaultTranslationToleranceM());
    }

    @Test
    void aGainChangeReachesTheLoopBeforeItsRebuild() throws Exception {
        TempoConfig before = Tempo.config();
        holdHelper();
        kp[0] = 9.0;
        speed[0] = 2.0;
        assertFalse(LiveConfig.pollNow());
        assertSame(before, Tempo.config());
        assertEquals(5.0, Tempo.config().gains().kpXy(), "the rebuild has not landed");
        assertEquals(9.0, LiveConfig.gains().kpXy(), "the gain applies at the sample");

        // a gain moved again while the rebuild is out is not undone by its landing
        kp[0] = 7.0;
        assertFalse(LiveConfig.pollNow());
        assertEquals(7.0, LiveConfig.gains().kpXy());
        releaseHelper();
        long deadline = System.nanoTime() + 20_000_000_000L;
        while (LiveConfig.rebuilding() && System.nanoTime() < deadline) {
            assertEquals(7.0, LiveConfig.gains().kpXy());
            Thread.sleep(1);
        }
        assertEquals(7.0, Tempo.config().gains().kpXy());
        assertEquals(7.0, LiveConfig.gains().kpXy());
    }

    @Test
    void planningOnTheLoopRebuildsInsideThePoll() {
        double[] limit = {3.0};
        Background.loopWaitsForTesting(null);
        Tempo.configureForTesting(new TempoConfig().withMecanum(new MecanumConfigs())
            .withFootprint(RobotFootprint.circle(0.4))
            .withLimits(new LimitsConfigs().maxVelocity(() -> limit[0]).maxAcceleration(4.0))
            .withPlanning(new com.tempo.config.PlanningConfigs().inBackground(false)), PACK);
        limit[0] = 2.0;
        assertTrue(LiveConfig.pollNow(), "the poll builds and installs the config itself");
        assertEquals(2.0, Tempo.config().constraints().maxVelocityMps());
        assertFalse(LiveConfig.rebuilding());
    }

    @Test
    void aConfigureDropsARebuildInFlight() throws Exception {
        holdHelper();
        speed[0] = 2.0;
        assertFalse(LiveConfig.pollNow());
        TempoConfig plain = new TempoConfig().withMecanum(new MecanumConfigs())
            .withFootprint(RobotFootprint.circle(0.4))
            .withLimits(new LimitsConfigs().maxVelocity(1.5).maxAcceleration(4.0));
        Tempo.configureForTesting(plain, PACK);
        TempoConfig installed = Tempo.config();
        releaseHelper();
        awaitHelpers();
        assertFalse(LiveConfig.pollNow());
        assertSame(installed, Tempo.config());
        assertEquals(1.5, Tempo.config().constraints().maxVelocityMps());
    }

    private static final class IdleScheduler implements TestSchedulerPort {
        @Override public boolean isScheduled(Command command) { return false; }
        @Override public void schedule(Command command) {}
        @Override public void cancel(Command command) {}
        @Override public Command requiring(Subsystem subsystem) { return null; }
        @Override public Command defaultCommand(Subsystem subsystem) { return null; }
        @Override public Object identity() { return this; }
        @Override public void onCommandEnd(Consumer<Command> action) {}
        @Override public void onCommandInitialize(Consumer<Command> action) {}
        @Override public void onLoopStart(Runnable action) {}
    }

    @Test
    void aStartDuringARebuildRunsOnTheActiveConfig() throws Exception {
        double[] clock = {0.0};
        Composer route = Composer.startAt(START).originAlliance(Alliance.BLUE).to(6.0, 2.0);
        RouteCommand command = new RouteCommand(new Subsystem() {}, () -> START, reset -> { },
            speeds -> CoreSpeeds.of(speeds), () -> ComposerAccess.newRuntime(route),
            RouteCommand.ResetPolicy.FORCE_RESET, () -> clock[0], new IdleScheduler().neutral())
            .waitsForBuildsForTesting(true);
        command.warmup();
        command.settleWarmupForTesting();
        command.warmup();
        TempoAuto warmed = command.warmedAutoForTesting();
        assertNotNull(warmed);

        holdHelper();
        speed[0] = 2.0;
        assertFalse(LiveConfig.pollNow());
        command.initialize(clock[0]);
        try {
            assertSame(warmed, command.auto(), "the start does not wait for the rebuild");
            assertEquals(3.0,
                command.auto().coordination().builtConfig().constraints().maxVelocityMps());
            releaseHelper();
            assertTrue(landAfterHelpers(), "the finished config installs on a later tick");
            assertEquals(2.0, Tempo.config().constraints().maxVelocityMps());
            assertSame(warmed, command.auto(), "the running route keeps what it was built with");
        } finally {
            command.end(true);
        }
        RouteCommand next = new RouteCommand(new Subsystem() {}, () -> START, reset -> { },
            speeds -> CoreSpeeds.of(speeds), () -> ComposerAccess.newRuntime(route),
            RouteCommand.ResetPolicy.FORCE_RESET, () -> clock[0], new IdleScheduler().neutral())
            .waitsForBuildsForTesting(true);
        next.initialize(clock[0]);
        try {
            assertEquals(2.0,
                next.auto().coordination().builtConfig().constraints().maxVelocityMps(),
                "the next route built takes it");
        } finally {
            next.end(true);
        }
    }

    @Test
    void aRebuildInFlightDoesNotCountAsAValueThatHeld() throws Exception {
        double[] clock = {0.0};
        Composer route = Composer.startAt(START).originAlliance(Alliance.BLUE).to(6.0, 2.0);
        RouteCommand command = new RouteCommand(new Subsystem() {}, () -> START, reset -> { },
            speeds -> CoreSpeeds.of(speeds), () -> ComposerAccess.newRuntime(route),
            RouteCommand.ResetPolicy.FORCE_RESET, () -> clock[0], new IdleScheduler().neutral())
            .waitsForBuildsForTesting(true);
        command.warmup();
        command.settleWarmupForTesting();
        command.warmup();
        TempoAuto warmed = command.warmedAutoForTesting();
        assertNotNull(warmed);

        holdHelper();
        speed[0] = 2.0;
        for (int poll = 0; poll < 5; poll++) {
            clock[0] += 0.25;
            command.warmup();
            assertSame(warmed, command.warmedAutoForTesting(), "poll " + poll);
        }
        releaseHelper();
        awaitHelpers();
        // the new config lands, holds for two polls, and only then is the route built again
        clock[0] += 0.25;
        command.warmup();
        assertEquals(2.0, Tempo.config().constraints().maxVelocityMps());
        assertSame(warmed, command.warmedAutoForTesting(), "the poll that landed it");
        clock[0] += 0.25;
        command.warmup();
        assertSame(warmed, command.warmedAutoForTesting(), "one poll held");
        clock[0] += 0.25;
        command.warmup();
        command.settleWarmupForTesting();
        command.warmup();
        assertNotSame(warmed, command.warmedAutoForTesting(), "built again once it held");
        command.dropWarmup();
    }

    @Test
    void aRuntimeBuiltUnderAnOlderConfigIsComparedOnTheHelper() throws Exception {
        double[] clock = {0.0};
        Setlist.resetForTesting();
        com.tempo.internal.DirectRuns.disabledSourceForTesting(() -> false);
        Setlist.setClockForTesting(() -> clock[0]);
        Setlist.configure(() -> START, reset -> { }, speeds -> { });
        Setlist auto = Setlist.named("late").drive(
            Composer.startAt(START).originAlliance(Alliance.BLUE).to(6.0, 2.0));
        try {
            Background.loopWaitsForTesting(true);
            auto.warmup();
            RouteCommand route = Setlist.rootRoutesForTesting(
                lifecycle(exported(auto.startRootForTesting()))).get(0);
            route.waitsForBuildsForTesting(true);
            route.settleWarmupForTesting();
            auto.warmup();
            TempoAuto warmed = route.warmedAutoForTesting();
            assertNotNull(warmed);

            // a config that came in with nothing compared, as one landing during a build does
            speed[0] = 2.0;
            assertTrue(LiveConfig.pollNow());
            Field resolved = com.tempo.internal.AuthoredRoute.class.getDeclaredField("resolved");
            resolved.setAccessible(true);
            Field key = TempoAuto.class.getDeclaredField("builtKey");
            key.setAccessible(true);
            com.tempo.internal.RouteKey built = (com.tempo.internal.RouteKey) key.get(warmed);
            int before = ((List<?>) resolved.get(built.route())).size();

            Background.loopWaitsForTesting(false);
            route.waitsForBuildsForTesting(false);
            holdHelper();
            clock[0] += 0.25;
            route.warmupHere();
            assertEquals(before, ((List<?>) resolved.get(built.route())).size(),
                "the loop serialized nothing");
            assertSame(warmed, route.warmedAutoForTesting());
            releaseHelper();
            awaitHelpers();
            assertTrue(((List<?>) resolved.get(built.route())).size() > before,
                "the helper kept the serialized route");
        } finally {
            Tempo.stop();
            Setlist.resetForTesting();
        }
    }

    /** a Setlist's route, warmed under the 3 m/s config, with a 2 m/s config now active. */
    private RouteCommand routeWarmedBeforeAChange(double[] clock, String name) {
        Setlist.resetForTesting();
        com.tempo.internal.DirectRuns.disabledSourceForTesting(() -> false);
        Setlist.setClockForTesting(() -> clock[0]);
        Setlist.configure(() -> START, reset -> { }, speeds -> { });
        Setlist auto = Setlist.named(name).drive(
            Composer.startAt(START).originAlliance(Alliance.BLUE).to(6.0, 2.0));
        Background.loopWaitsForTesting(true);
        auto.warmup();
        RouteCommand route = Setlist.rootRoutesForTesting(
            lifecycle(exported(auto.startRootForTesting()))).get(0);
        route.waitsForBuildsForTesting(true);
        route.settleWarmupForTesting();
        auto.warmup();
        assertNotNull(route.warmedAutoForTesting());
        // installed with nothing compared, as a config landing during a build is
        speed[0] = 2.0;
        assertTrue(LiveConfig.pollNow());
        return route;
    }

    @Test
    void aStartDoesNotHoldWhileAComparisonIsPending() throws Exception {
        double[] clock = {0.0};
        try {
            RouteCommand route = routeWarmedBeforeAChange(clock, "pending");
            TempoAuto warmed = route.warmedAutoForTesting();
            Field resolved = com.tempo.internal.AuthoredRoute.class.getDeclaredField("resolved");
            resolved.setAccessible(true);
            Field key = TempoAuto.class.getDeclaredField("builtKey");
            key.setAccessible(true);
            com.tempo.internal.RouteKey built = (com.tempo.internal.RouteKey) key.get(warmed);
            int before = ((List<?>) resolved.get(built.route())).size();

            Background.loopWaitsForTesting(false);
            route.waitsForBuildsForTesting(false);
            holdHelper();
            clock[0] += 0.25;
            route.warmupHere();
            route.initialize(clock[0]);
            try {
                assertSame(warmed, route.auto(), "the run starts at once, as built");
                assertEquals(3.0,
                    route.auto().coordination().builtConfig().constraints().maxVelocityMps());
                assertEquals(before, ((List<?>) resolved.get(built.route())).size(),
                    "the loop serialized nothing");
            } finally {
                route.end(true);
            }
            releaseHelper();
            awaitHelpers();
            route.waitsForBuildsForTesting(true);
            route.initialize(clock[0]);
            try {
                assertEquals(2.0,
                    route.auto().coordination().builtConfig().constraints().maxVelocityMps(),
                    "the next route built takes the new value");
            } finally {
                route.end(true);
            }
        } finally {
            Tempo.stop();
            Setlist.resetForTesting();
        }
    }

    @Test
    void aStartBuildsAgainWhereTheComparisonFoundAChange() throws Exception {
        double[] clock = {0.0};
        try {
            RouteCommand route = routeWarmedBeforeAChange(clock, "compared");
            TempoAuto warmed = route.warmedAutoForTesting();
            Background.loopWaitsForTesting(false);
            route.waitsForBuildsForTesting(false);
            clock[0] += 0.25;
            route.warmupHere();
            awaitHelpers();
            route.initialize(clock[0]);
            try {
                long deadline = System.nanoTime() + 20_000_000_000L;
                while (route.auto() == null && System.nanoTime() < deadline) {
                    Thread.sleep(1);
                    clock[0] += 0.02;
                    route.execute();
                }
                assertNotNull(route.auto());
                assertNotSame(warmed, route.auto());
                assertEquals(2.0,
                    route.auto().coordination().builtConfig().constraints().maxVelocityMps());
            } finally {
                route.end(true);
            }
        } finally {
            Tempo.stop();
            Setlist.resetForTesting();
        }
    }

    @Test
    void aWarmedRouteIsComparedOnTheHelperBeforeTheSwap() throws Exception {
        double[] clock = {0.0};
        Setlist.resetForTesting();
        com.tempo.internal.DirectRuns.disabledSourceForTesting(() -> false);
        Setlist.setClockForTesting(() -> clock[0]);
        Setlist.configure(() -> START, reset -> { }, speeds -> { });
        Setlist auto = Setlist.named("compared").drive(
            Composer.startAt(START).originAlliance(Alliance.BLUE).to(6.0, 2.0));
        try {
            Background.loopWaitsForTesting(true);
            auto.warmup();
            RouteCommand route = Setlist.rootRoutesForTesting(
                lifecycle(exported(auto.startRootForTesting()))).get(0);
            route.waitsForBuildsForTesting(true);
            route.settleWarmupForTesting();
            auto.warmup();
            TempoAuto warmed = route.warmedAutoForTesting();
            assertNotNull(warmed);
            Background.loopWaitsForTesting(false);

            speed[0] = 2.0;
            assertFalse(LiveConfig.pollNow());
            awaitHelpers();
            // the helper resolved the route under the new config before the loop installed it
            Field resolved = com.tempo.internal.AuthoredRoute.class.getDeclaredField("resolved");
            resolved.setAccessible(true);
            Field key = TempoAuto.class.getDeclaredField("builtKey");
            key.setAccessible(true);
            com.tempo.internal.RouteKey built = (com.tempo.internal.RouteKey) key.get(warmed);
            int kept = ((List<?>) resolved.get(built.route())).size();
            assertTrue(kept >= 2, "the serialized route under both configs is kept: " + kept);
            assertTrue(LiveConfig.pollNow());
            assertEquals(2.0, Tempo.config().constraints().maxVelocityMps());
        } finally {
            Tempo.stop();
            Setlist.resetForTesting();
        }
    }
}
