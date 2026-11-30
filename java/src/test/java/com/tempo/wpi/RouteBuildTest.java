package com.tempo.wpi;

import com.tempo.config.TestConfigs;
import static com.tempo.testcommands.TestCommands.*;

import static com.tempo.TestPoses.wpiPose;

import com.tempo.internal.CorePose;




import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.tempo.Alliance;
import com.tempo.Composer;
import com.tempo.FollowerGains;
import com.tempo.GamePack;
import com.tempo.ReplanSettings;
import com.tempo.Tempo;
import com.tempo.TempoAuto;
import com.tempo.TrajectoryConstraints;
import com.tempo.config.RobotFootprint;
import com.tempo.config.TempoConfig;
import com.tempo.internal.Background;
import com.tempo.internal.BuildInputs;
import com.tempo.internal.ComposerAccess;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj2.command.Command;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;
import java.util.concurrent.CopyOnWriteArrayList;
import java.util.concurrent.CountDownLatch;
import java.util.concurrent.TimeUnit;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

/**
 * a route's runtime built off the loop: starting or cancelling a run never waits on the helper
 * that builds it. A run that starts while its warm-up's build is in flight starts on the first
 * loop after the build lands, and the build moves to the urgent helper; a cancel drops a queued
 * build without running it and leaves a running one to close what it made. A start with
 * nothing built has the urgent helper build it.
 */
class RouteBuildTest {
    @TempDir Path scratch;
    private SetlistHarness harness;
    private final List<Thread> builtOn = new CopyOnWriteArrayList<>();
    private final List<TempoAuto> built = new CopyOnWriteArrayList<>();
    private final CountDownLatch gate = new CountDownLatch(1);
    private CountDownLatch helperRelease;
    private CountDownLatch urgentRelease;

    @BeforeEach
    void setUp() throws Exception {
        Path pack = scratch.resolve("pack.toml");
        Files.writeString(pack, """
            [meta]
            name = "RouteBuild"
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
            RobotFootprint.circle(0.2)), pack);
        com.tempo.internal.LiveAlliance.sourceForTesting(() -> Alliance.BLUE);
        harness = new SetlistHarness();
    }

    @AfterEach
    void tearDown() {
        gate.countDown();
        if (helperRelease != null) {
            helperRelease.countDown();
        }
        if (urgentRelease != null) {
            urgentRelease.countDown();
        }
        Setlist.resetForTesting();
        Tempo.resetForTesting();
    }

    private static Composer straight() {
        return Composer.startAt(wpiPose(2, 2, 0)).originAlliance(Alliance.BLUE)
            .resetOdometry(true).to(6.0, 2.0);
    }

    /** a route that starts where {@link #straight()} ends and drives on from there. */
    private static Composer onward() {
        return Composer.startAt(wpiPose(6, 2, 0)).originAlliance(Alliance.BLUE)
            .to(6.0, 6.0);
    }

    /** a route command whose runtime build records its thread and waits at the gate. */
    private RouteCommand gated(boolean waitsForBuilds) {
        Composer route = straight();
        return new RouteCommand(harness.drive,
            () -> harness.pose(),
            reset -> harness.place(reset), harness::command,
            () -> {
                builtOn.add(Thread.currentThread());
                try {
                    gate.await(10, TimeUnit.SECONDS);
                } catch (InterruptedException interrupted) {
                    Thread.currentThread().interrupt();
                }
                TempoAuto auto = ComposerAccess.newRuntime(route);
                built.add(auto);
                return auto;
            },
            RouteCommand.ResetPolicy.AUTHORED, () -> harness.t, harness.scheduler.neutral())
            .waitsForBuildsForTesting(waitsForBuilds);
    }

    /** hold the background helper busy until {@link #helperRelease} opens. */
    private void occupyBackgroundHelper() throws InterruptedException {
        helperRelease = new CountDownLatch(1);
        CountDownLatch busy = new CountDownLatch(1);
        CountDownLatch release = helperRelease;
        Background.submit(() -> {
            busy.countDown();
            try {
                release.await(10, TimeUnit.SECONDS);
            } catch (InterruptedException interrupted) {
                Thread.currentThread().interrupt();
            }
            return null;
        });
        assertTrue(busy.await(10, TimeUnit.SECONDS));
    }

    /** release the background helper and return once it has passed everything queued. */
    private void drainBackgroundHelper() {
        helperRelease.countDown();
        Background.Task<Boolean> after = Background.submit(() -> true);
        await(after::isDone, "the background helper never drained");
    }

    /** hold the urgent helper busy until {@link #urgentRelease} opens. */
    private void occupyUrgentHelper() throws InterruptedException {
        urgentRelease = new CountDownLatch(1);
        CountDownLatch busy = new CountDownLatch(1);
        CountDownLatch release = urgentRelease;
        Background.submitUrgent(() -> {
            busy.countDown();
            try {
                release.await(10, TimeUnit.SECONDS);
            } catch (InterruptedException interrupted) {
                Thread.currentThread().interrupt();
            }
            return null;
        });
        assertTrue(busy.await(10, TimeUnit.SECONDS));
    }

    /** release the urgent helper and return once it has passed everything queued. */
    private void drainUrgentHelper() {
        urgentRelease.countDown();
        Background.Task<Boolean> after = Background.submitUrgent(() -> true);
        await(after::isDone, "the urgent helper never drained");
    }

    private static void await(java.util.function.BooleanSupplier condition, String what) {
        long deadline = System.nanoTime() + 10_000_000_000L;
        while (!condition.getAsBoolean() && System.nanoTime() < deadline) {
            Thread.onSpinWait();
        }
        assertTrue(condition.getAsBoolean(), what);
    }

    private static boolean closed(TempoAuto auto) {
        try {
            var field = TempoAuto.class.getDeclaredField("closed");
            field.setAccessible(true);
            return (boolean) field.get(auto);
        } catch (ReflectiveOperationException error) {
            throw new AssertionError(error);
        }
    }

    /**
     * an initialize that finds its warm-up's build running returns at once, holds the chassis at
     * rest while the build runs, and starts the run on the first execute after it lands.
     */
    @Test
    void initializeDuringARunningBuildIsBoundedAndTheRunStartsWhenItLands() {
        RouteCommand command = gated(false);
        harness.place(wpiPose(2, 2, 0));
        command.warmup();
        await(() -> builtOn.size() == 1, "the warm-up never started its build");
        long before = System.nanoTime();
        command.initialize(harness.t);
        long initializeNs = System.nanoTime() - before;
        assertTrue(initializeNs < 200_000_000L,
            "initialize waited " + initializeNs / 1_000_000 + " ms for the build");
        assertTrue(command.startPendingForTesting());
        assertNull(command.auto(), "a run started before its runtime landed");
        harness.command(new edu.wpi.first.math.kinematics.ChassisSpeeds(1.0, 0.0, 0.0));
        before = System.nanoTime();
        command.execute();
        assertTrue(System.nanoTime() - before < 200_000_000L, "an execute waited for the build");
        assertEquals(0.0, harness.speeds().vxMetersPerSecond,
            "a waiting run left the chassis moving");
        assertFalse(command.isFinished());
        gate.countDown();
        await(() -> {
            command.execute();
            return !command.startPendingForTesting();
        }, "the run never started after its build landed");
        assertNotNull(command.auto());
        assertTrue(built.contains(command.auto()), "the run drove a runtime no build made");
        for (Thread thread : builtOn) {
            assertFalse(thread == Thread.currentThread(), "a runtime was built on the loop");
        }
        command.end(true);
    }

    /**
     * an initialize that finds its warm-up's build still queued behind other work moves it to
     * the urgent helper, which builds it while the background helper is busy.
     */
    @Test
    void initializeMovesAQueuedBuildToTheUrgentHelper() throws Exception {
        gate.countDown();
        occupyBackgroundHelper();
        RouteCommand command = gated(false);
        harness.place(wpiPose(2, 2, 0));
        command.warmup();
        command.initialize(harness.t);
        assertTrue(command.startPendingForTesting());
        await(() -> {
            command.execute();
            return !command.startPendingForTesting();
        }, "the run never started while the background helper was busy");
        assertEquals(1, builtOn.size());
        assertEquals("TempoUrgent", builtOn.get(0).getName());
        command.end(true);
        drainBackgroundHelper();
    }

    /** a cancel right after a warm-up drops the queued build: no route is built at all. */
    @Test
    void cancellingRightAfterAWarmupBuildsNothingOnTheCallingThread() throws Exception {
        gate.countDown();
        occupyBackgroundHelper();
        RouteCommand command = gated(false);
        command.warmup();
        RouteBuild build = command.buildForTesting();
        assertNotNull(build);
        long before = System.nanoTime();
        command.discardUpcoming();
        assertTrue(System.nanoTime() - before < 200_000_000L, "the cancel waited");
        assertTrue(builtOn.isEmpty(), "a cancel built the route it dropped");
        drainBackgroundHelper();
        assertTrue(builtOn.isEmpty(), "a dropped build ran after the cancel");
        assertNull(build.ranOnForTesting());
    }

    /**
     * a cancel while the build runs returns at once; the build closes what it made on its own
     * thread once it ends.
     */
    @Test
    void cancellingDuringABuildLeavesItToCloseWhatItMade() {
        RouteCommand command = gated(false);
        command.warmup();
        await(() -> builtOn.size() == 1, "the warm-up never started its build");
        long before = System.nanoTime();
        command.discardUpcoming();
        assertTrue(System.nanoTime() - before < 200_000_000L, "the cancel waited for the build");
        gate.countDown();
        await(() -> built.size() == 1 && closed(built.get(0)),
            "the dropped build never closed the runtime it made");
        assertEquals("TempoBuild", builtOn.get(0).getName());
    }

    /**
     * a start with nothing built never builds on the loop: the urgent helper builds the runtime,
     * the chassis rests meanwhile, and the run starts on the first execute after it lands.
     */
    @Test
    void aStartWithNothingBuiltHoldsWhileTheUrgentHelperBuilds() {
        RouteCommand command = gated(false);
        harness.place(wpiPose(2, 2, 0));
        command.initialize(harness.t);
        gate.countDown();
        assertTrue(command.startPendingForTesting());
        assertNull(command.auto(), "a run started before its runtime landed");
        harness.command(new ChassisSpeeds(1.0, 0.0, 0.0));
        await(() -> {
            command.execute();
            return !command.startPendingForTesting();
        }, "the run never started after its build landed");
        assertNotNull(command.auto());
        assertEquals(1, builtOn.size());
        assertEquals("TempoUrgent", builtOn.get(0).getName());
        command.end(true);
    }

    /**
     * in the replay planning mode a start waits for its warm-up's build, as a replay tick
     * waits for each plan, and adopts what it built.
     */
    @Test
    void aReplayStartWaitsForTheBuildAndAdoptsIt() {
        RouteCommand command = gated(true);
        harness.place(wpiPose(2, 2, 0));
        command.warmup();
        await(() -> builtOn.size() == 1, "the warm-up never started its build");
        Thread opener = new Thread(() -> {
            try {
                Thread.sleep(50);
            } catch (InterruptedException interrupted) {
                Thread.currentThread().interrupt();
            }
            gate.countDown();
        });
        opener.start();
        command.initialize(harness.t);
        assertFalse(command.startPendingForTesting());
        assertSame(built.get(0), command.auto(), "the start did not adopt the warm-up's build");
        command.end(true);
    }

    /**
     * a Setlist root cancelled right after its warm-up drops its route builds still queued:
     * none runs, on the calling thread or anywhere.
     */
    @Test
    void cancellingASetlistRightAfterItsWarmupBuildsNoRoute() throws Exception {
        // the warm-up's builds run on a helper, as on a robot.
        Background.loopWaitsForTesting(false);
        occupyBackgroundHelper();
        // one route: a host without WPILib's natives cannot make a group of several.
        Command root = Setlist.named("cancelled").drive(straight()).command();
        ((Warmable) root).warmup();
        List<RouteBuild> builds = Setlist.rootRoutesForTesting(lifecycle(root)).stream()
            .map(RouteCommand::buildForTesting).toList();
        assertEquals(1, builds.size());
        assertNotNull(builds.get(0), "the warm-up started no build");
        long before = System.nanoTime();
        root.end(true);
        assertTrue(System.nanoTime() - before < 200_000_000L, "the cancel waited");
        drainBackgroundHelper();
        for (RouteBuild build : builds) {
            assertNull(build.ranOnForTesting(), "a cancelled auto built one of its routes");
        }
    }

    /**
     * a Setlist root started and cancelled while its route's build is queued never builds the
     * route on the calling thread: the start moves the build to the urgent helper.
     */
    @Test
    void aSetlistStartedAndCancelledBeforeItsBuildsLandNeverBuildsOnTheLoop() throws Exception {
        // the warm-up's builds run on a helper, as on a robot.
        Background.loopWaitsForTesting(false);
        occupyBackgroundHelper();
        harness.place(wpiPose(2, 2, 0));
        // one route: a host without WPILib's natives cannot make a group of several.
        Command root = Setlist.named("started").drive(straight()).command();
        ((Warmable) root).warmup();
        List<RouteCommand> routes = Setlist.rootRoutesForTesting(lifecycle(root));
        // on a robot, which never waits for a build
        routes.forEach(route -> route.waitsForBuildsForTesting(false));
        List<RouteBuild> builds = routes.stream().map(RouteCommand::buildForTesting).toList();
        harness.scheduler.direct = root;
        root.initialize();
        root.execute();
        root.end(true);
        harness.scheduler.direct = null;
        drainBackgroundHelper();
        for (RouteBuild build : builds) {
            assertFalse(build.ranOnForTesting() == Thread.currentThread(),
                "a route was built on the loop");
        }
    }

    /**
     * a Setlist step whose route is not the first of its run holds the chassis at rest while
     * the route's build is in flight, whatever a drivetrain command before it left standing,
     * and a cancel of the waiting step stops the chassis too.
     */
    @Test
    void aJoinWaitingForItsBuildHoldsTheChassisAtRest() throws Exception {
        harness.place(wpiPose(2, 2, 0));
        Command nudge = new edu.wpi.first.wpilibj2.command.InstantCommand(
            () -> harness.command(new ChassisSpeeds(1.0, 0.0, 0.0)), harness.drive);
        Setlist.CompiledRoutes compiled = Setlist.named("held").drive(straight()).then(nudge)
            .drive(onward()).compiledRoutesForTesting();
        compiled.run().markStart(harness.t);
        assertTrue(harness.runStep(compiled, 0, 20.0), "the first route never finished");
        assertTrue(harness.runStep(compiled, 1, 1.0), "the drive command never finished");
        assertEquals(1.0, harness.speeds().vxMetersPerSecond,
            "the drive command left no command standing");

        Command join = exported(compiled.steps().get(2));
        RouteCommand route = Setlist.routeForTesting(lifecycle(join));
        // on a robot, which never waits for a build, with both helpers busy so the build
        // stays in flight.
        route.waitsForBuildsForTesting(false);
        occupyBackgroundHelper();
        occupyUrgentHelper();
        route.warmup();
        join.initialize();
        assertEquals(0.0, harness.speeds().vxMetersPerSecond,
            "the step left the drive command's speed standing while its build ran");
        for (int loop = 0; loop < 3; loop++) {
            harness.command(new ChassisSpeeds(1.0, 0.0, 0.0));
            join.execute();
            assertEquals(0.0, harness.speeds().vxMetersPerSecond,
                "a loop waiting for the build left the chassis moving");
            assertNull(Setlist.connectorForTesting(lifecycle(join)), "the join was decided before the build");
            assertNull(route.auto(), "the route started before its build landed");
        }
        harness.command(new ChassisSpeeds(1.0, 0.0, 0.0));
        join.end(true);
        assertEquals(0.0, harness.speeds().vxMetersPerSecond,
            "a cancel while waiting for the build left the chassis moving");
        drainUrgentHelper();
        drainBackgroundHelper();
    }

    @org.junit.jupiter.params.ParameterizedTest
    @org.junit.jupiter.params.provider.ValueSource(strings = {"cancel", "endWhen", "timeout"})
    void endingAMovingBuildWaitWritesZero(String ending) throws Exception {
        harness.reportSpeeds(() -> new ChassisSpeeds(3, 0, 0));
        harness.place(wpiPose(2, 2, 0));
        boolean[] end = {false};
        Setlist list = Setlist.named("moving wait").drive(Composer.startAt(wpiPose(2, 2, 0)).limits(5, 1, 1).to(6, 2));
        if (ending.equals("endWhen")) list.endWhen(() -> end[0]);
        if (ending.equals("timeout")) list.giveUpAfter(edu.wpi.first.units.Units.Seconds.of(0.03));
        var compiled = list.compiledRoutesForTesting();
        compiled.run().markStart(harness.t);
        assertTrue(compiled.run().startsFirstRoute());
        Command join = exported(compiled.steps().get(0));
        RouteCommand route = Setlist.routeForTesting(lifecycle(join));
        route.waitsForBuildsForTesting(false);
        occupyBackgroundHelper();
        occupyUrgentHelper();
        route.warmup();
        join.initialize();
        assertEquals(2.98, harness.speeds().vxMetersPerSecond, 1e-9);
        harness.t += 0.02;
        join.execute();
        assertEquals(2.96, harness.speeds().vxMetersPerSecond, 1e-9);
        assertNull(route.auto());
        harness.t += 0.02;
        end[0] = true;
        if (ending.equals("cancel")) join.end(true);
        else {
            join.execute();
            assertTrue(join.isFinished());
            assertEquals(0.0, harness.speeds().vxMetersPerSecond);
            join.end(false);
        }
        assertEquals(0.0, harness.speeds().vxMetersPerSecond);
        drainUrgentHelper();
        drainBackgroundHelper();
    }

    /**
     * a configure on the loop while a build runs changes nothing the build reads: the build
     * resolves its frame against the pack, and serializes the config, the loop had as it started
     * the build, and that pack stays open until the build is done although configure replaced
     * it.
     */
    @Test
    void aConfigureDuringABuildLeavesTheBuildOnWhatItStartedWith() throws Exception {
        // the warm-up's builds run on a helper, as on a robot.
        Background.loopWaitsForTesting(false);
        GamePack started = Tempo.pack();
        // a red route on the blue alliance runs flipped about the pack's center.
        Composer route = Composer.startAt(wpiPose(2, 2, 0)).originAlliance(Alliance.RED)
            .to(4.0, 2.0);
        RouteCommand command = new RouteCommand(harness.drive,
            () -> harness.pose(),
            reset -> harness.place(reset), harness::command,
            () -> {
                builtOn.add(Thread.currentThread());
                try {
                    gate.await(10, TimeUnit.SECONDS);
                } catch (InterruptedException interrupted) {
                    Thread.currentThread().interrupt();
                }
                TempoAuto auto = ComposerAccess.newRuntime(route);
                built.add(auto);
                return auto;
            },
            RouteCommand.ResetPolicy.AUTHORED, () -> harness.t, harness.scheduler.neutral());
        command.warmup();
        await(() -> builtOn.size() == 1, "the warm-up never started its build");
        Path small = scratch.resolve("small.toml");
        Files.writeString(small, """
            [meta]
            name = "Small"
            year = 2026
            schemaVersion = 1
            tempoVersion = "^1.0"
            [field]
            lengthM = 16.0
            widthM = 8.0
            origin = "alwaysBlue"
            [mirroring.alliance]
            strategy = "centerRotate"
            fieldCenterM = [8.0, 4.0]
            [mirroring.naming]
            allianceSwaps = []
            symmetrySwaps = []
            """);
        Tempo.configureForTesting(TestConfigs.exact(ReplanSettings.defaults(),
            TrajectoryConstraints.defaults(), FollowerGains.defaults(),
            RobotFootprint.circle(0.45)), small);
        assertFalse(closed(started), "configure closed the pack a build still reads");
        gate.countDown();
        command.settleWarmupForTesting();
        TempoAuto warmed = built.get(0);
        assertTrue(warmed.isFlipped());
        // about (10, 10), the center of the pack the build started with; about the replacing
        // pack's (8, 4) it would be (14, 6).
        CorePose start = warmed.coordination().runtimeStartPose();
        assertEquals(18.0, start.xM(), 1e-9);
        assertEquals(18.0, start.yM(), 1e-9);
        assertTrue(closed(started), "the replaced pack outlived the build that read it");
        command.discardUpcoming();
    }

    /**
     * a second hold on the inputs of a build is refused once that build let its pack go, though
     * Tempo replaced the pack meanwhile: the pack is closed by the release, and the refused hold
     * leaves nothing that could close it again or keep it from closing.
     */
    @Test
    void aSecondHoldOnReleasedInputsIsRefusedAndLeavesTheClosedPackAlone() throws Exception {
        GamePack started = Tempo.pack();
        BuildInputs inputs = BuildInputs.capture();
        CountDownLatch running = new CountDownLatch(1);
        CountDownLatch finish = new CountDownLatch(1);
        Thread original = new Thread(() -> inputs.run(() -> {
            running.countDown();
            awaitQuietly(finish);
            return null;
        }));
        original.start();
        assertTrue(running.await(10, TimeUnit.SECONDS), "the build never started");
        replacePack();
        assertFalse(closed(started), "configure closed the pack a build still reads");
        // a rescue taken while the build runs holds the pack as well.
        BuildInputs rescue = inputs.again();
        // the build ends and lets its pack go before a rescue asks for another hold.
        finish.countDown();
        original.join(10_000);
        assertFalse(original.isAlive(), "the build never ended");
        assertFalse(closed(started), "the rescue's hold did not keep the pack open");
        IllegalStateException refused = assertThrows(IllegalStateException.class, inputs::again);
        assertTrue(refused.getMessage().contains("released"), refused.getMessage());
        rescue.release();
        assertTrue(closed(started), "the last hold let go and the replaced pack stayed open");
        assertThrows(IllegalStateException.class, inputs::again);
        assertThrows(IllegalStateException.class, rescue::again);
    }

    /**
     * closing a pack a build holds leaves the native pack open until that build lets it go, as a
     * replaced pack stays open: the build's helper thread can be inside a native call on it, and
     * freeing the pack under that call writes into freed memory.
     */
    @Test
    void aPackClosedWhileABuildHoldsItStaysOpenUntilTheBuildLetsItGo() throws Exception {
        GamePack started = Tempo.pack();
        int zones = started.avoidZoneCount();
        BuildInputs inputs = BuildInputs.capture();
        CountDownLatch closedLatch = new CountDownLatch(1);
        List<Integer> answers = new CopyOnWriteArrayList<>();
        Thread build = new Thread(() -> inputs.run(() -> {
            awaitQuietly(closedLatch);
            answers.add(Tempo.pack().avoidZoneCount());
            return null;
        }));
        build.start();
        try {
            started.close();
            assertFalse(closed(started), "close freed the pack a build still holds");
        } finally {
            closedLatch.countDown();
            build.join(10_000);
        }
        assertFalse(build.isAlive(), "the build never ended");
        assertEquals(List.of(zones), answers);
        assertTrue(closed(started), "the build let go and the closed pack stayed open");
    }

    /** the same refusal when the only hold is the build's own and it ended first. */
    @Test
    void aRescueAfterTheOnlyHoldEndedFindsTheInputsReleased() throws Exception {
        GamePack started = Tempo.pack();
        BuildInputs inputs = BuildInputs.capture();
        replacePack();
        assertFalse(closed(started));
        inputs.run(() -> null);
        assertTrue(closed(started));
        assertThrows(IllegalStateException.class, inputs::again);
    }

    private void replacePack() throws Exception {
        Path small = scratch.resolve("replacement.toml");
        Files.writeString(small, """
            [meta]
            name = "Small"
            year = 2026
            schemaVersion = 1
            tempoVersion = "^1.0"
            [field]
            lengthM = 16.0
            widthM = 8.0
            origin = "alwaysBlue"
            [mirroring.alliance]
            strategy = "centerRotate"
            fieldCenterM = [8.0, 4.0]
            [mirroring.naming]
            allianceSwaps = []
            symmetrySwaps = []
            """);
        Tempo.configureForTesting(TestConfigs.exact(ReplanSettings.defaults(),
            TrajectoryConstraints.defaults(), FollowerGains.defaults(),
            RobotFootprint.circle(0.45)), small);
    }

    private static void awaitQuietly(CountDownLatch latch) {
        try {
            latch.await(10, TimeUnit.SECONDS);
        } catch (InterruptedException interrupted) {
            Thread.currentThread().interrupt();
        }
    }

    private static boolean closed(GamePack pack) {
        try {
            var field = GamePack.class.getDeclaredField("handle");
            field.setAccessible(true);
            return field.get(pack) == null;
        } catch (ReflectiveOperationException error) {
            throw new AssertionError(error);
        }
    }

    /**
     * a run that starts while its warm-up's build runs on the background helper builds the
     * runtime again on the urgent helper, and adopts whichever lands first. The route's handle
     * reads the runtime the run adopted, though the losing rescue was built after it.
     */
    @Test
    void theRouteHandleReadsTheRuntimeARunAdoptsNotTheRescueThatLost() throws Exception {
        Composer route = straight();
        CountDownLatch firstBuilt = new CountDownLatch(1);
        CountDownLatch secondBuilt = new CountDownLatch(1);
        CountDownLatch releaseFirst = new CountDownLatch(1);
        CountDownLatch releaseSecond = new CountDownLatch(1);
        java.util.concurrent.atomic.AtomicInteger calls =
            new java.util.concurrent.atomic.AtomicInteger();
        RouteCommand command = new RouteCommand(harness.drive,
            () -> harness.pose(),
            reset -> harness.place(reset), harness::command,
            () -> {
                boolean first = calls.incrementAndGet() == 1;
                TempoAuto auto = ComposerAccess.newRuntime(route);
                built.add(auto);
                (first ? firstBuilt : secondBuilt).countDown();
                try {
                    (first ? releaseFirst : releaseSecond).await(10, TimeUnit.SECONDS);
                } catch (InterruptedException interrupted) {
                    Thread.currentThread().interrupt();
                }
                return auto;
            },
            RouteCommand.ResetPolicy.AUTHORED, () -> harness.t, harness.scheduler.neutral())
            .waitsForBuildsForTesting(false);
        harness.place(wpiPose(2, 2, 0));
        command.warmup();
        assertTrue(firstBuilt.await(10, TimeUnit.SECONDS), "the warm-up never built");
        // the start finds the background helper running the build and builds it again.
        command.initialize(harness.t);
        assertTrue(secondBuilt.await(10, TimeUnit.SECONDS), "the start built no rescue");
        releaseFirst.countDown();
        await(() -> {
            command.execute();
            return !command.startPendingForTesting();
        }, "the run never started after its build landed");
        TempoAuto adopted = command.auto();
        assertSame(built.get(0), adopted, "the run adopted the rescue that landed second");
        releaseSecond.countDown();
        await(() -> closed(built.get(1)), "the losing rescue was never closed");
        assertSame(adopted, liveRuntime(route), "the handle reads a runtime the run never drove");
        assertEquals(adopted.phase(), route.handle().phase());
        command.end(true);
    }

    private static TempoAuto liveRuntime(Composer route) {
        try {
            var method = Composer.class.getDeclaredMethod("liveRuntime");
            method.setAccessible(true);
            return (TempoAuto) method.invoke(route);
        } catch (ReflectiveOperationException error) {
            throw new AssertionError(error);
        }
    }
}
