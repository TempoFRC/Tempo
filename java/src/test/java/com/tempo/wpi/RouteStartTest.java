package com.tempo.wpi;

import com.tempo.config.TestConfigs;
import static com.tempo.testcommands.TestCommands.*;

import static com.tempo.TestPoses.wpiPose;





import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNotSame;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.google.gson.JsonObject;
import com.google.gson.JsonParser;
import com.tempo.Alliance;
import com.tempo.Composer;
import com.tempo.FollowerGains;
import com.tempo.PIDConstants;
import com.tempo.ReplanSettings;
import com.tempo.Tempo;
import com.tempo.TempoAuto;
import com.tempo.TrajectoryConstraints;
import com.tempo.config.RobotFootprint;
import com.tempo.config.TempoConfig;
import com.tempo.internal.Background;
import com.tempo.internal.ComposerAccess;
import com.tempo.internal.LiveConfig;
import com.tempo.internal.LoopPriority;
import com.tempo.internal.TempoConsole;
import edu.wpi.first.wpilibj2.command.Command;
import java.io.ByteArrayOutputStream;
import java.io.PrintStream;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;
import java.util.concurrent.CountDownLatch;
import java.util.concurrent.TimeUnit;
import java.util.concurrent.atomic.AtomicInteger;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

/**
 * a route command's start in the robot planning mode, with the decisions and lines of
 * {@code tests/fixtures/api/routeStart.json}: registered autos built ahead once, adopted only on
 * the same pack and route, a start holding at rest while its build is in flight, a failed start
 * build failing the drive, and the one-time real-time priority line.
 */
class RouteStartTest {
    @TempDir Path scratch;
    private SetlistHarness harness;
    private Path pack;
    private static final JsonObject FIXTURE = fixture();

    private static JsonObject fixture() {
        Path path = Path.of(System.getProperty("user.dir")).resolve("..")
            .resolve("tests/fixtures/api/routeStart.json");
        try {
            return JsonParser.parseString(Files.readString(path)).getAsJsonObject();
        } catch (java.io.IOException error) {
            throw new AssertionError(error);
        }
    }

    private static String message(String name) {
        return FIXTURE.getAsJsonObject("messages").get(name).getAsString();
    }

    private Path writePack(String name) throws java.io.IOException {
        Path path = scratch.resolve(name + ".toml");
        Files.writeString(path, """
            [meta]
            name = "%s"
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
            """.formatted(name));
        return path;
    }

    private static TempoConfig config(RobotFootprint footprint, FollowerGains gains) {
        return TestConfigs.exact(ReplanSettings.defaults(), TrajectoryConstraints.defaults(),
            gains, footprint);
    }

    @BeforeEach
    void setUp() throws Exception {
        Background.loopWaitsForTesting(false);
        pack = writePack("RouteStart");
        Tempo.configureForTesting(config(RobotFootprint.circle(0.2), FollowerGains.defaults()),
            pack);
        com.tempo.internal.LiveAlliance.sourceForTesting(() -> Alliance.BLUE);
        harness = new SetlistHarness();
    }

    @AfterEach
    void tearDown() {
        Setlist.resetForTesting();
        Tempo.resetForTesting();
    }

    private static Composer straight() {
        return straight(null);
    }

    private static Composer straight(String name) {
        Composer route = name == null ? Composer.startAt(wpiPose(2, 2, 0))
            : Composer.named(name).startAt(wpiPose(2, 2, 0));
        return route.originAlliance(Alliance.BLUE)
            .resetOdometry(true).to(6.0, 2.0);
    }

    private static void await(java.util.function.BooleanSupplier condition, String what) {
        long deadline = System.nanoTime() + 10_000_000_000L;
        while (!condition.getAsBoolean() && System.nanoTime() < deadline) {
            Thread.onSpinWait();
        }
        assertTrue(condition.getAsBoolean(), what);
    }

    /** the route command of {@code setlist}'s root that its start runs, and its root. */
    private static RouteCommand onlyRoute(Command root) {
        List<RouteCommand> routes = Setlist.rootRoutesForTesting(lifecycle(root));
        assertEquals(1, routes.size());
        return routes.get(0);
    }

    @Test
    void aBuildWaitKeepsTheZeroSentByTheCompletedRoute() {
        harness.reportSpeeds(() -> new edu.wpi.first.math.kinematics.ChassisSpeeds(0.3, 0, 0));
        Setlist first = Setlist.named("completed").drive(
            Composer.startAt(wpiPose(2, 2, 0)).limits(5, 1, 1).to(6, 2));
        first.command();
        RouteCommand a = onlyRoute(exported(first.rootForTesting(false)));
        a.holdAtRestForStart();
        assertEquals(0.28, harness.speeds().vxMetersPerSecond, 1e-9);
        a.end(false);
        assertEquals(0.0, harness.speeds().vxMetersPerSecond);
        Setlist second = Setlist.named("held after zero").drive(
            Composer.startAt(wpiPose(2, 2, 0)).limits(5, 1, 1).to(6, 2));
        second.command();
        RouteCommand b = onlyRoute(exported(second.rootForTesting(false)));
        b.holdAtRestForStart();
        assertEquals(0.0, harness.speeds().vxMetersPerSecond);
        a.discardUpcoming();
        b.discardUpcoming();
    }


    @Test
    void aJoinHeldForTheNextRuntimeBrakesFromTheMotionTheRouteBeforeLeft() {
        Setlist held = Setlist.named("held from a flow").drive(
            Composer.startAt(wpiPose(2, 2, 0)).limits(5, 1, 1).to(6, 2));
        held.command();
        RouteCommand route = onlyRoute(exported(held.rootForTesting(false)));
        // nothing measured and nothing sent: the route before left the robot at 1 m/s
        route.holdAtRestForStart(new double[] {1.0, 0.0, 0.0, 0.25});
        assertEquals(0.98, harness.speeds().vxMetersPerSecond, 1e-9);
        route.discardUpcoming();
    }

    @Test
    void heldRoutesBrakeMeasuredMotionAndShareTheLastOutput() {
        var measured = new edu.wpi.first.math.kinematics.ChassisSpeeds[] {
            new edu.wpi.first.math.kinematics.ChassisSpeeds(2, 0, 0)};
        harness.reportSpeeds(() -> measured[0]);
        Setlist first = Setlist.named("first held").drive(
            Composer.startAt(wpiPose(2, 2, 0)).limits(0.5, 1, 1).to(6, 2));
        first.command();
        RouteCommand a = onlyRoute(exported(first.rootForTesting(false)));
        a.holdAtRestForStart();
        assertEquals(1.98, harness.speeds().vxMetersPerSecond, 1e-9);
        measured[0] = null;
        Setlist second = Setlist.named("second held").drive(
            Composer.startAt(wpiPose(2, 2, 0)).limits(0.5, 0.5, 1).to(6, 2));
        second.command();
        RouteCommand b = onlyRoute(exported(second.rootForTesting(false)));
        b.holdAtRestForStart();
        assertEquals(1.97, harness.speeds().vxMetersPerSecond, 1e-9);
        b.holdAtRestForStart();
        assertEquals(1.97, harness.speeds().vxMetersPerSecond, 1e-9);
        for (int tick = 0; tick < 200; tick++) {
            double previous = harness.speeds().vxMetersPerSecond;
            harness.t += 0.02;
            b.holdAtRestForStart();
            double next = harness.speeds().vxMetersPerSecond;
            assertTrue(previous - next <= 0.01 + 1e-9);
            assertTrue(next >= 0);
        }
        assertEquals(0.0, harness.speeds().vxMetersPerSecond);
        a.discardUpcoming();
        b.discardUpcoming();
    }

    /**
     * a registered Setlist and a named Composer each build their route once ahead of a run,
     * with no plans, however often they are frozen and configured; a start adopts that runtime
     * on the loop it starts, with nothing built for it.
     */
    @Test
    void registeredAutosBuildTheirRoutesAheadOnceAndAStartAdoptsThem() {
        Setlist setlist = Setlist.named("Registered").drive(straight());
        Composer named = straight("Named");
        setlist.command();
        named.command();
        Command setlistRoot = exported(setlist.rootForTesting(false));
        Command composerRoot =
            exported(((Setlist) ComposerAccess.directAuto(named)).rootForTesting(false));
        assertSame(setlistRoot, exported(setlist.rootForTesting(false)), "a second root was made");
        for (Command root : List.of(setlistRoot, composerRoot)) {
            RouteCommand route = onlyRoute(root);
            RouteBuild build = route.buildForTesting();
            assertNotNull(build, "a registered auto built nothing ahead");
            assertFalse(build.asksForPlans(), "the build ahead asked for plans");
            // freezing again and configuring again build nothing more
            setlist.command();
            com.tempo.internal.AutoRegistry.prebuildAll();
            assertSame(build, route.buildForTesting(), "a second build was made");
            route.settleWarmupForTesting();
            TempoAuto prebuilt = route.warmedAutoForTesting();
            assertNotNull(prebuilt);
            harness.place(wpiPose(2, 2, 0));
            root.initialize();
            assertFalse(route.startPendingForTesting(), "the start held for a build");
            assertSame(prebuilt, route.auto(), "the start did not adopt the runtime built ahead");
            assertNull(route.buildForTesting(), "the start asked the urgent helper for a build");
            root.end(true);
        }
    }

    /**
     * the first pick of a registered auto freezes it, and the freeze starts the route's build
     * with no plans. The pick's warm-up has that build ask for the plans as well, so with a
     * helper that finishes between loops the pick is ready on the loop after it, and the route
     * is built once.
     */
    @Test
    void aFirstPickTakesItsPlansWithTheBuildItsFreezeStarted() throws Exception {
        Setlist setlist = Setlist.named("First pick").drive(straight());
        // the background helper is held through the first loop, so the build the freeze queued
        // is still waiting when the pick warms it
        CountDownLatch release = new CountDownLatch(1);
        CountDownLatch busy = new CountDownLatch(1);
        Background.submit(() -> {
            busy.countDown();
            try {
                release.await(10, TimeUnit.SECONDS);
            } catch (InterruptedException interrupted) {
                Thread.currentThread().interrupt();
            }
            return null;
        });
        assertTrue(busy.await(10, TimeUnit.SECONDS), "the background helper never ran");
        Warmable root;
        RouteBuild queued;
        try {
            setlist.prePlan(true);
            setlist.prePlan(false);
            root = (Warmable) lifecycle(exported(setlist.startRootForTesting()));
            queued = onlyRoute(exported(setlist.startRootForTesting())).buildForTesting();
            assertNotNull(queued, "the freeze built nothing ahead");
            assertFalse(root.warmProgress().ready());
        } finally {
            release.countDown();
        }
        await(queued::landed, "the build ahead never landed");
        setlist.prePlan(true);
        setlist.prePlan(false);
        assertTrue(root.warmProgress().ready(), "the first pick was not ready on the next loop");
        assertSame(root, lifecycle(exported(setlist.startRootForTesting())), "a second root was made");
    }

    /**
     * a start that comes before the warm-up has asked for a later route's plans: the route is
     * built with none, and asks for them while the route before it drives, so its join finds
     * them made.
     */
    @Test
    void aLaterRouteAsksForItsPlansWhileTheRouteBeforeItDrives() throws Exception {
        Setlist.ownGroupsForTesting(true);
        // later legs start where the leg before them ends, so each is asked for only once
        // that leg's plan has landed
        Composer second = Composer.startAt(wpiPose(6, 2, 0)).originAlliance(Alliance.BLUE)
            .arrival(com.tempo.Arrival.STOP).to(6.0, 6.0).to(10.0, 6.0).to(10.0, 10.0)
            .to(14.0, 10.0);
        Setlist setlist = Setlist.named("Enabled early").drive(straight()).drive(second);
        Command root = exported(setlist.rootForTesting(false));
        List<RouteCommand> routes = Setlist.rootRoutesForTesting(lifecycle(root));
        assertEquals(2, routes.size());
        RouteCommand later = routes.get(1);
        // the freeze built both routes ahead with no plans, and nothing warmed them
        assertNotNull(later.buildForTesting());
        assertFalse(later.buildForTesting().asksForPlans());
        harness.place(wpiPose(2, 2, 0));
        root.initialize();
        try {
            long deadline = System.nanoTime() + 60_000_000_000L;
            // only the root's loops read the progress here, as on a robot
            while (later.plansDueAhead() && System.nanoTime() < deadline) {
                root.execute();
                Thread.sleep(2);
            }
            assertFalse(later.plansDueAhead());
            WarmProgress progress = later.warmProgress();
            assertTrue(progress.ready(),
                "the later route's plans were not all made while the first drove: " + progress);
            assertEquals(progress.plansAsked(), progress.plansLanded());
            assertTrue(progress.plansAsked() >= 4, "every leg's plan is asked for: " + progress);
        } finally {
            root.end(true);
        }
    }

    /**
     * the scheduler's pre-planning makes the command the scheduler will run for the auto, so the
     * auto's schedule() makes none.
     */
    @Test
    void theSchedulersPrePlanningMakesTheScheduledCommandAhead() {
        Setlist setlist = Setlist.named("Exported ahead").drive(straight());
        assertTrue(setlist.prePlan(false), "the scheduler's loop did not pre-plan its root");
        Object made = setlist.rootForTesting(false).exported();
        assertNotNull(made, "the pre-planning made no command for the scheduler");
        assertSame(made, setlist.rootForTesting(false).exported());
        setlist.prePlan(false);
        assertSame(made, setlist.rootForTesting(false).exported(), "a second command was made");
    }

    /** a runtime built ahead on a pack Tempo has since replaced is not adopted. */
    @Test
    void aRuntimeBuiltOnAReplacedPackIsNotAdopted() throws Exception {
        Setlist setlist = Setlist.named("Repacked").drive(straight());
        setlist.command();
        Command root = exported(setlist.rootForTesting(false));
        RouteCommand route = onlyRoute(root);
        route.settleWarmupForTesting();
        TempoAuto prebuilt = route.warmedAutoForTesting();
        assertNotNull(prebuilt);
        Tempo.configureForTesting(config(RobotFootprint.circle(0.2), FollowerGains.defaults()),
            writePack("Replaced"));
        harness.place(wpiPose(2, 2, 0));
        root.initialize();
        await(() -> {
            root.execute();
            return route.auto() != null;
        }, "the start never ran");
        assertNotSame(prebuilt, route.auto(), "a runtime built on a replaced pack was adopted");
        root.end(true);
    }

    /**
     * where no serialized route can be compared, the footprint, its radius, the follower
     * latency and the gains still decide whether a runtime built ahead plans as one built now.
     */
    @Test
    void theFallbackComparisonCountsTheFootprintAndTheGains() {
        TempoConfig base = config(RobotFootprint.circle(0.2), FollowerGains.defaults());
        assertTrue(LiveConfig.sameRouteInputs(base,
            config(RobotFootprint.circle(0.2), FollowerGains.defaults())));
        assertFalse(LiveConfig.sameRouteInputs(base,
            config(RobotFootprint.circle(0.3), FollowerGains.defaults())),
            "a changed footprint compared the same");
        FollowerGains stiffer = new FollowerGains(new PIDConstants(9.0, 0.0, 0.0),
            FollowerGains.defaults().rotation());
        assertFalse(LiveConfig.sameRouteInputs(base,
            config(RobotFootprint.circle(0.2), stiffer)), "changed gains compared the same");
    }

    /** a route command built through the public constructors, from {@code factory}. */
    private RouteCommand command(java.util.function.Supplier<TempoAuto> factory) {
        return new RouteCommand(harness.drive,
            () -> harness.pose(),
            reset -> harness.place(reset), harness::command,
            factory, RouteCommand.ResetPolicy.AUTHORED, () -> harness.t, harness.scheduler.neutral());
    }

    /**
     * a start whose build has not landed rests from its initialize on, returns without waiting
     * for the build, and runs on a later loop once the build lands.
     */
    @Test
    void aStartBuildInFlightHoldsAtRestAndStartsOnALaterLoop() {
        Composer route = straight();
        CountDownLatch gate = new CountDownLatch(1);
        RouteCommand command = command(() -> {
            try {
                gate.await(10, TimeUnit.SECONDS);
            } catch (InterruptedException interrupted) {
                Thread.currentThread().interrupt();
            }
            return ComposerAccess.newRuntime(route);
        });
        harness.place(wpiPose(2, 2, 0));
        harness.command(new edu.wpi.first.math.kinematics.ChassisSpeeds(1.0, 0.0, 0.0));
        long before = System.nanoTime();
        command.initialize(harness.t);
        long waitedNs = System.nanoTime() - before;
        assertTrue(command.startPendingForTesting());
        assertEquals(0.0, harness.speeds().vxMetersPerSecond, "a pending start left the robot moving");
        assertTrue(waitedNs < 50_000_000L,
            "the start waited " + waitedNs / 1_000_000.0 + " ms for its build");
        gate.countDown();
        await(() -> {
            command.execute();
            return !command.startPendingForTesting();
        }, "the run never started after its build landed");
        assertNotNull(command.auto());
        command.end(true);
    }

    /** the line a pending start prints once, with the fixture's threshold. */
    @Test
    void aLongHeldStartSaysSoOnce() {
        assertEquals(message("startHeld"), RouteCommand.START_HELD);
        assertEquals(1_000_000_000L,
            (long) (FIXTURE.get("startHeldAfterS").getAsDouble() * 1e9));
        assertEquals(RouteCommand.START_HELD_SAY_NS,
            (long) (FIXTURE.get("startHeldAfterS").getAsDouble() * 1e9));
        Composer route = straight();
        CountDownLatch gate = new CountDownLatch(1);
        RouteCommand command = command(() -> {
            try {
                gate.await(10, TimeUnit.SECONDS);
            } catch (InterruptedException interrupted) {
                Thread.currentThread().interrupt();
            }
            return ComposerAccess.newRuntime(route);
        });
        String printed = captureErr(() -> {
            command.initialize(harness.t);
            long until = System.nanoTime() + 1_300_000_000L;
            while (System.nanoTime() < until) {
                command.execute();
                try {
                    Thread.sleep(20);
                } catch (InterruptedException interrupted) {
                    Thread.currentThread().interrupt();
                }
            }
        });
        gate.countDown();
        assertEquals(1, count(printed, RouteCommand.START_HELD), printed);
        command.end(true);
    }

    /**
     * a start whose runtime fails to build twice fails the drive: one line, the first leg's
     * runOnFailure, the leg-failure listener, and a finished command, never a throw.
     */
    @Test
    void aFailedStartBuildFailsTheDriveCleanly() {
        assertEquals(message("buildFailed"), RouteCommand.BUILD_FAILED);
        AtomicInteger recovered = new AtomicInteger();
        Command recovery = new edu.wpi.first.wpilibj2.command.InstantCommand(
            recovered::incrementAndGet);
        // a route with no start pose, built by a factory that never names the robot's pose:
        // its build fails after the factory made it, so the failure leaves its first leg
        Composer startless = Tempo.to(wpiPose(6.0, 2.0, 0.0)).runOnFailure(recovery);
        RouteCommand command = command(() -> ComposerAccess.newRuntime(startless));
        AtomicInteger failures = new AtomicInteger();
        command.onLegFailure(failures::incrementAndGet);
        harness.place(wpiPose(2, 2, 0));
        String printed = captureErr(() -> {
            command.initialize(harness.t);
            long deadline = System.nanoTime() + 5_000_000_000L;
            while (!command.isFinished() && System.nanoTime() < deadline) {
                command.execute();
            }
        });
        assertTrue(command.isFinished(), "the failed start never finished");
        assertEquals(1, failures.get(), "the leg-failure listener heard nothing");
        assertEquals(1, count(printed, "[Tempo] the route's runtime could not be built ("),
            printed);
        command.end(false);
        assertEquals(1, recovered.get(), "the first leg's runOnFailure did not run");
    }

    /** holds the urgent helper busy until {@link #close()}: its builds land only after. */
    private static final class UrgentHelperHeld implements AutoCloseable {
        private final CountDownLatch release = new CountDownLatch(1);

        UrgentHelperHeld() throws InterruptedException {
            CountDownLatch busy = new CountDownLatch(1);
            Background.submitUrgent(() -> {
                busy.countDown();
                try {
                    release.await(10, TimeUnit.SECONDS);
                } catch (InterruptedException interrupted) {
                    Thread.currentThread().interrupt();
                }
                return null;
            });
            assertTrue(busy.await(10, TimeUnit.SECONDS), "the urgent helper never ran");
        }

        @Override public void close() {
            release.countDown();
        }
    }

    private static void awaitLanded(RouteCommand command) {
        RouteBuild build = command.buildForTesting();
        assertNotNull(build, "the start asked for no build");
        await(build::landed, "the start's build never landed");
    }

    /**
     * a route that reads its target as it starts, whose start build lands after the config
     * changed, reads its target again and builds on the active config: it starts within a few
     * loops, and says once that its limits changed.
     */
    @Test
    void aTargetReadingStartRejectedOnceReadsItsTargetAgainAndStarts() throws Exception {
        Composer supplied = Tempo.to(() -> new edu.wpi.first.math.geometry.Translation2d(6.0, 2.0));
        Setlist setlist = Setlist.named("Supplied").drive(supplied);
        setlist.command();
        Command root = exported(setlist.rootForTesting(false));
        RouteCommand command = onlyRoute(root);
        harness.place(wpiPose(2, 2, 0));
        String printed = captureErr(() -> {
            try (UrgentHelperHeld held = new UrgentHelperHeld()) {
                root.initialize();
                assertTrue(command.startPendingForTesting());
                Tempo.configureForTesting(
                    config(RobotFootprint.circle(0.3), FollowerGains.defaults()), pack);
            } catch (InterruptedException interrupted) {
                throw new AssertionError(interrupted);
            }
            awaitLanded(command);
            for (int loop = 0; loop < 200 && command.auto() == null; loop++) {
                root.execute();
                if (command.buildForTesting() != null) {
                    awaitLanded(command);
                }
            }
        });
        assertNotNull(command.auto(), "the route never started: " + printed);
        assertEquals(1, count(printed, "limits changed"), printed);
        assertEquals(0, count(printed, "could not be built"), printed);
        root.end(true);
    }

    /**
     * a start whose builds land unfit twice fails the drive as a failed build does: one line
     * naming why, the first leg's runOnFailure, and a finished command, never a throw.
     */
    @Test
    void aStartWhoseBuildIsRejectedTwiceFailsTheDriveCleanly() throws Exception {
        assertEquals(message("rejected"), RouteCommand.START_REJECTED);
        AtomicInteger recovered = new AtomicInteger();
        Command recovery = new edu.wpi.first.wpilibj2.command.InstantCommand(
            recovered::incrementAndGet);
        Composer supplied = Tempo.to(() -> new edu.wpi.first.math.geometry.Translation2d(6.0, 2.0))
            .runOnFailure(recovery);
        RouteCommand command = command(() -> ComposerAccess.newRuntime(supplied))
            .startsAtLivePose(true).readsTargetsAtStart(true);
        harness.place(wpiPose(2, 2, 0));
        double[] radius = {0.3};
        String printed = captureErr(() -> {
            try {
                try (UrgentHelperHeld held = new UrgentHelperHeld()) {
                    command.initialize(harness.t);
                    Tempo.configureForTesting(
                        config(RobotFootprint.circle(radius[0]), FollowerGains.defaults()), pack);
                }
                for (int loop = 0; loop < 200 && !command.isFinished(); loop++) {
                    if (command.buildForTesting() != null) {
                        awaitLanded(command);
                    }
                    // every build the start asks for lands under a config that has moved on
                    try (UrgentHelperHeld held = new UrgentHelperHeld()) {
                        command.execute();
                        radius[0] += 0.05;
                        Tempo.configureForTesting(config(RobotFootprint.circle(radius[0]),
                            FollowerGains.defaults()), pack);
                    }
                }
            } catch (InterruptedException interrupted) {
                throw new AssertionError(interrupted);
            }
        });
        assertTrue(command.isFinished(), "the start never gave up: " + printed);
        assertEquals(1, count(printed, BUILD_FAILED_REJECTED), printed);
        assertEquals(1, recovered.get(), "the first leg's runOnFailure did not run");
        command.end(false);
    }

    private static final String BUILD_FAILED_REJECTED =
        RouteCommand.BUILD_FAILED.replace("{error}", RouteCommand.START_REJECTED);

    /** a Setlist join holding for its route's runtime says once that it has held a second. */
    @Test
    void aJoinHeldForItsRouteSaysSoOnce() {
        RouteCommand command = command(() -> ComposerAccess.newRuntime(straight()));
        String printed = captureErr(() -> {
            long until = System.nanoTime() + 1_300_000_000L;
            while (System.nanoTime() < until) {
                command.holdAtRestForStart();
                try {
                    Thread.sleep(20);
                } catch (InterruptedException interrupted) {
                    Thread.currentThread().interrupt();
                }
            }
        });
        assertEquals(1, count(printed, RouteCommand.START_HELD), printed);
    }

    /**
     * a route with a start pose and a target a supplier names runs in a Setlist: its route is
     * serialized only once the target is read.
     */
    @Test
    void aStartedRouteWithASuppliedTargetRunsInASetlist() {
        Composer route = Composer.startAt(wpiPose(2, 2, 0)).originAlliance(Alliance.BLUE)
            .to(() -> new edu.wpi.first.math.geometry.Translation2d(6.0, 2.0));
        Setlist setlist = Setlist.named("StartedSupplied").drive(route);
        setlist.command();
        Command root = exported(setlist.rootForTesting(false));
        RouteCommand command = onlyRoute(root);
        harness.place(wpiPose(2, 2, 0));
        root.initialize();
        await(() -> {
            root.execute();
            return command.auto() != null;
        }, "the route never started");
        root.end(true);
    }

    /** the one-time priority line, with the fixture's text. */
    @Test
    void theLoopPriorityLineIsSaidOnceOnARoboRioAtNormalPriority() {
        assertEquals(message("loopNotRealTime")
                + FIXTURE.getAsJsonObject("raiseCalls").get("java").getAsString(),
            LoopPriority.NOT_REAL_TIME);
        boolean[] roboRio = {true};
        boolean[] realTime = {false};
        LoopPriority.seamsForTesting(() -> roboRio[0], () -> realTime[0]);
        assertEquals(0, count(captureErr(LoopPriority::checkOnce), LoopPriority.NOT_REAL_TIME),
            "the line was said before configure armed it");
        LoopPriority.arm();
        String said = captureErr(() -> {
            LoopPriority.checkOnce();
            LoopPriority.checkOnce();
        });
        assertEquals(1, count(said, LoopPriority.NOT_REAL_TIME), said);
        for (boolean[] flip : List.of(new boolean[] {true, true}, new boolean[] {false, false})) {
            LoopPriority.seamsForTesting(() -> flip[0], () -> flip[1]);
            LoopPriority.arm();
            assertEquals(0, count(captureErr(LoopPriority::checkOnce),
                LoopPriority.NOT_REAL_TIME), "said at real-time priority or off a roboRIO");
        }
    }

    private static int count(String text, String line) {
        int found = 0;
        for (int at = text.indexOf(line); at >= 0; at = text.indexOf(line, at + 1)) {
            found++;
        }
        return found;
    }

    /** what {@code body} prints to standard error, the console thread's lines included. */
    private static String captureErr(Runnable body) {
        PrintStream original = System.err;
        ByteArrayOutputStream bytes = new ByteArrayOutputStream();
        System.setErr(new PrintStream(bytes, true, StandardCharsets.UTF_8));
        try {
            body.run();
            TempoConsole.flush();
        } finally {
            System.setErr(original);
        }
        return bytes.toString(StandardCharsets.UTF_8);
    }
}
