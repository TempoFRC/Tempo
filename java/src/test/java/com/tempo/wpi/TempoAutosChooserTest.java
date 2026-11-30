package com.tempo.wpi;

import com.tempo.config.TestConfigs;
import static com.tempo.testcommands.TestCommands.*;

import static com.tempo.TestPoses.wpiPose;





import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.tempo.Alliance;
import com.tempo.Arrival;
import com.tempo.Auto;
import com.tempo.Composer;
import com.tempo.FollowerGains;
import com.tempo.ReplanSettings;
import com.tempo.Tempo;
import com.tempo.TempoAutos;
import com.tempo.TrajectoryConstraints;
import com.tempo.config.RobotFootprint;
import com.tempo.config.TempoConfig;
import com.tempo.internal.AutoRegistry;
import com.tempo.internal.ComposerAccess;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj2.command.Command;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;
import java.util.concurrent.atomic.AtomicReference;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

/**
 * a {@code TempoAutos} chooser is a stock chooser of the registered autos with no default and no
 * "None" option, and the auto picked on it while disabled is pre-planned on the loop that runs
 * autos: {@code Tempo.update()} warms the root {@code start()} runs on a robot without the
 * scheduler, the scheduler's loop the root {@code start()} and {@code schedule()} run on a
 * command-based one. The pick stays pinned, a new pick re-plans, and enabling unpins it
 * without dropping what it warmed.
 */
class TempoAutosChooserTest {
    @TempDir Path scratch;
    private SetlistHarness harness;
    private boolean disabled = true;

    @BeforeEach
    void setUp() throws Exception {
        Path pack = scratch.resolve("pack.toml");
        Files.writeString(pack, """
            [meta]
            name = "Chooser"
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
        AutoRegistry.setDisabledForTesting(() -> disabled);
        // the helpers answer idle, as a robot's do between builds: these loops come back to
        // back, faster than a helper drains the cleanup each run hands it.
        AutoRegistry.setHelpersIdleForTesting(() -> true);
    }

    @AfterEach
    void tearDown() {
        harness.close();
        Tempo.resetForTesting();
    }

    private static Composer twoLegs(double y) {
        return twoLegs(y, null);
    }

    private static Composer twoLegs(double y, String name) {
        Composer route = name == null ? Composer.startAt(wpiPose(2, y, 0))
            : Composer.named(name).startAt(wpiPose(2, y, 0));
        return route.originAlliance(Alliance.BLUE)
            .resetOdometry(true).arrival(Arrival.STOP).to(6.0, y).to(6.0, y + 3.0);
    }

    private static void pick(SendableChooser<Auto> chooser, String name) {
        ChooserPicks.pick(chooser, name);
    }

    /** bind the drivetrain with no subsystem, as a robot without the command scheduler does. */
    private void withoutScheduler() {
        Setlist.configure(() -> harness.pose(),
            reset -> harness.place(reset), harness::command);
    }

    /**
     * have {@code schedule()} schedule on the harness's scheduler, and every root compile Tempo's
     * own groups: this host has no HAL to make the WPILib scheduler with.
     */
    private void scheduleOnTheHarness() {
        Setlist.ownGroupsForTesting(true);
        Setlist.setSchedulerForTesting(body -> harness.scheduler.schedule(exported(body)));
    }

    /** run Tempo.update() until {@code root}'s warm-up has landed. */
    private static void warmDirect(Command root) throws InterruptedException {
        for (int i = 0; i < 500 && !((Warmable) root).warmProgress().ready(); i++) {
            Tempo.update();
            Thread.sleep(2);
        }
    }

    @Test
    void chooserHasNoDefaultAndNoNoneOption() {
        Setlist left = Setlist.named("Left").drive(twoLegs(2));
        SendableChooser<Auto> chooser = TempoAutos.chooser();
        assertNull(chooser.getSelected());
        assertNull(TempoAutos.selected());
        assertEquals(List.of("Left"), AutoRegistry.optionsForTesting(chooser));
        SendableChooser<Auto> withDefault = TempoAutos.chooser(left);
        assertSame(left, withDefault.getSelected());
    }

    @Test
    void routeCommandsAndInternalSetlistsNeverRegister() {
        Composer route = twoLegs(2);
        route.command();
        route.command();
        Setlist.warmupHere(Setlist.named("Real").drive(twoLegs(4)).lifecycle());
        assertEquals(List.of("Real"), TempoAutos.names());
        Composer named = twoLegs(6, "Taxi");
        assertEquals("Taxi", named.command().getName());
        assertEquals(List.of("Real", "Taxi"), TempoAutos.names());
    }

    @Test
    void chooserListsAutosRegisteredAfterIt() {
        SendableChooser<Auto> chooser = TempoAutos.chooser();
        Setlist.named("Later").drive(twoLegs(2));
        assertEquals(List.of("Later"), AutoRegistry.optionsForTesting(chooser));
    }

    @Test
    void pickWhileDisabledPrePlansTheStartedRootAndPinsIt() throws Exception {
        withoutScheduler();
        Setlist left = Setlist.named("Left").drive(twoLegs(2));
        Setlist right = Setlist.named("Right").drive(twoLegs(8));
        SendableChooser<Auto> chooser = TempoAutos.chooser();
        pick(chooser, "Left");
        assertSame(left, TempoAutos.selected());

        Command leftRoot = exported(left.rootForTesting(true));
        warmDirect(leftRoot);
        assertTrue(((Warmable) leftRoot).warmProgress().ready());
        assertTrue(WarmSelection.pinnedForTesting(lifecycle(leftRoot)));
        assertSame(left, AutoRegistry.pinnedForTesting());

        pick(chooser, "Right");
        Command rightRoot = exported(right.rootForTesting(true));
        warmDirect(rightRoot);
        assertTrue(((Warmable) rightRoot).warmProgress().ready());
        assertTrue(WarmSelection.pinnedForTesting(lifecycle(rightRoot)));
        assertFalse(WarmSelection.pinnedForTesting(lifecycle(leftRoot)));

        disabled = false;
        Tempo.update();
        assertNull(AutoRegistry.pinnedForTesting());
        assertFalse(WarmSelection.pinnedForTesting(lifecycle(rightRoot)));
        assertTrue(((Warmable) rightRoot).warmProgress().ready());
    }

    @Test
    void pinnedPickOutlastsTheStaleLimit() throws Exception {
        withoutScheduler();
        Setlist left = Setlist.named("Left").drive(twoLegs(2));
        TempoAutos.prePlan(() -> left);
        Command root = exported(left.rootForTesting(true));
        warmDirect(root);
        Command other = new Setlist("Other", false).drive(twoLegs(8)).command();
        for (long i = 0; i < 2 * WarmSelection.STALE_EPOCHS + 5; i++) {
            ((Warmable) other).warmup();
        }
        assertTrue(((Warmable) root).warmProgress().ready());
    }

    @Test
    void schedulerLoopPrePlansTheScheduledRoot() throws Exception {
        Composer taxi = twoLegs(2, "Taxi");
        AtomicReference<Auto> pick = new AtomicReference<>(taxi);
        TempoAutos.prePlan(pick::get);
        Command root = exported(((Setlist) ComposerAccess.directAuto(taxi)).rootForTesting(false));
        for (int i = 0; i < 500 && !((Warmable) root).warmProgress().ready(); i++) {
            harness.scheduler.beginLoop();
            harness.scheduler.loop();
            Thread.sleep(2);
        }
        assertTrue(((Warmable) root).warmProgress().ready());
        assertTrue(WarmSelection.pinnedForTesting(lifecycle(root)));
        // Tempo.update() leaves a root the scheduler runs alone.
        assertFalse(WarmSelection.pinnedForTesting(
            ((Setlist) ComposerAccess.directAuto(taxi)).rootForTesting(true)));
        Tempo.update();
        assertFalse(((Warmable) ((Setlist) ComposerAccess.directAuto(taxi))
            .rootForTesting(true)).warmProgress().ready());

        pick.set(null);
        harness.scheduler.beginLoop();
        harness.scheduler.loop();
        assertFalse(WarmSelection.pinnedForTesting(lifecycle(root)));
    }

    /** scheduler loops until {@code root}'s pre-planning has landed. */
    private void prePlanned(Command root) throws InterruptedException {
        for (int i = 0; i < 500 && !((Warmable) root).warmProgress().ready(); i++) {
            schedulerLoop();
            Thread.sleep(2);
        }
        assertTrue(((Warmable) root).warmProgress().ready());
    }

    @Test
    void aRouteCommandMadeByRobotCodeStartsOnWhatPrePlanningWarmed() throws Exception {
        Composer taxi = twoLegs(2, "Taxi");
        // a chooser of commands holds the route's command; prePlan names the route itself.
        Command made = taxi.command();
        TempoAutos.prePlan(() -> taxi);
        Command root = exported(((Setlist) ComposerAccess.directAuto(taxi)).rootForTesting(false));
        prePlanned(root);
        com.tempo.TempoAuto warmed =
            Setlist.rootRoutesForTesting(lifecycle(root)).get(0).warmedAutoForTesting();
        assertNotNull(warmed);
        disabled = false;
        harness.scheduler.schedule(made);
        try {
            assertSame(warmed, Setlist.rootRoutesForTesting(lifecycle(made)).get(0).auto());
        } finally {
            harness.scheduler.cancel(made);
        }
    }

    @Test
    void aSetlistCommandMadeByRobotCodeStartsOnWhatPrePlanningWarmed() throws Exception {
        Setlist left = Setlist.named("Left").drive(twoLegs(2));
        Command made = left.command();
        TempoAutos.prePlan(() -> left);
        Command root = exported(left.rootForTesting(false));
        prePlanned(root);
        com.tempo.TempoAuto warmed =
            Setlist.rootRoutesForTesting(lifecycle(root)).get(0).warmedAutoForTesting();
        assertNotNull(warmed);
        disabled = false;
        harness.scheduler.schedule(made);
        try {
            assertSame(warmed, Setlist.rootRoutesForTesting(lifecycle(made)).get(0).auto());
        } finally {
            harness.scheduler.cancel(made);
        }
    }

    @Test
    void aScheduleOnADrivetrainBoundWithoutItsSubsystemStartsOnWhatPrePlanningWarmed()
            throws Exception {
        withoutScheduler();
        scheduleOnTheHarness();
        Setlist left = Setlist.named("Left").drive(twoLegs(2)).drive(twoLegs(8));
        TempoAutos.prePlan(() -> left);
        Command root = exported(left.rootForTesting(true));
        warmDirect(root);
        List<RouteCommand> warmedRoutes = Setlist.rootRoutesForTesting(lifecycle(root));
        com.tempo.TempoAuto first = warmedRoutes.get(0).warmedAutoForTesting();
        com.tempo.TempoAuto second = warmedRoutes.get(1).warmedAutoForTesting();
        assertNotNull(first);
        assertNotNull(second);
        // beside Tempo.update(), the scheduler's loop leaves the root schedule() runs unmade
        schedulerLoop();
        assertFalse(left.rootMadeForTesting(false));
        disabled = false;
        left.schedule();
        try {
            List<RouteCommand> run =
                Setlist.rootRoutesForTesting(lifecycle(left.rootForTesting(false)));
            assertSame(first, run.get(0).auto());
            assertSame(second, run.get(1).warmedAutoForTesting());
        } finally {
            left.cancel();
        }
    }

    /** a chooser of commands on a robot bound without its subsystem holds the route's command */
    @Test
    void aRouteCommandMadeByRobotCodeTakesOverWhatUpdatePrePlanned() throws Exception {
        withoutScheduler();
        scheduleOnTheHarness();
        Composer taxi = twoLegs(2, "Taxi");
        Command made = taxi.command();
        TempoAutos.prePlan(() -> taxi);
        Command root = exported(((Setlist) ComposerAccess.directAuto(taxi)).rootForTesting(true));
        warmDirect(root);
        com.tempo.TempoAuto warmed =
            Setlist.rootRoutesForTesting(lifecycle(root)).get(0).warmedAutoForTesting();
        assertNotNull(warmed);
        disabled = false;
        harness.scheduler.schedule(made);
        try {
            assertSame(warmed, Setlist.rootRoutesForTesting(lifecycle(made)).get(0).auto());
        } finally {
            harness.scheduler.cancel(made);
        }
    }

    @Test
    void aSchedulerLoopPrePlansForARobotThatNeverCallsUpdate() throws Exception {
        withoutScheduler();
        scheduleOnTheHarness();
        Setlist left = Setlist.named("Left").drive(twoLegs(2));
        TempoAutos.prePlan(() -> left);
        for (int i = 0; i < 500 && !(left.rootMadeForTesting(true)
                && ((Warmable) left.rootForTesting(true)).warmProgress().ready()); i++) {
            schedulerLoop();
            Thread.sleep(2);
        }
        assertTrue(left.rootMadeForTesting(true));
        Object root = left.rootForTesting(true);
        assertTrue(((Warmable) root).warmProgress().ready());
        com.tempo.TempoAuto warmed =
            Setlist.rootRoutesForTesting(lifecycle(root)).get(0).warmedAutoForTesting();
        assertNotNull(warmed);
        // an auto of this robot can only be scheduled: the loop makes that root ahead
        schedulerLoop();
        assertTrue(left.rootMadeForTesting(false));
        disabled = false;
        left.schedule();
        try {
            assertSame(warmed, Setlist.rootRoutesForTesting(
                lifecycle(left.rootForTesting(false))).get(0).auto());
        } finally {
            left.cancel();
        }
    }

    @Test
    void aSchedulerLoopBesideUpdateLeavesThePrePlanToUpdate() {
        withoutScheduler();
        Setlist left = Setlist.named("Left").drive(twoLegs(2));
        TempoAutos.prePlan(() -> left);
        for (int i = 0; i < 4; i++) {
            schedulerLoop();
            assertFalse(left.isFrozenForTesting(), "the scheduler's loop readied the pick");
            disabled = false;
            Tempo.update();
            disabled = true;
        }
    }

    @Test
    void applyingTheSameConfigAgainKeepsWhatPrePlanningBuilt() throws Exception {
        withoutScheduler();
        Setlist left = Setlist.named("Left").drive(twoLegs(2));
        TempoAutos.prePlan(() -> left);
        Command root = exported(left.rootForTesting(true));
        warmDirect(root);
        RouteCommand route = Setlist.rootRoutesForTesting(lifecycle(root)).get(0);
        com.tempo.TempoAuto warmed = route.warmedAutoForTesting();
        assertNotNull(warmed);
        com.tempo.GamePack pack = Tempo.pack();
        // the same values and the same pack file, as a config applied from autonomousInit
        Tempo.configureForTesting(TestConfigs.exact(ReplanSettings.defaults(),
            TrajectoryConstraints.defaults(), FollowerGains.defaults(),
            RobotFootprint.circle(0.2)), scratch.resolve("pack.toml"));
        assertSame(pack, Tempo.pack(), "the same pack stays the active one");
        disabled = false;
        left.start();
        try {
            assertSame(warmed, route.auto(), "the start adopts what the pre-plan built");
        } finally {
            Tempo.stop();
        }
    }

    @Test
    void anAutoThatCannotPlanReportsOnceAndKeepsTheLoopRunning() {
        withoutScheduler();
        Setlist empty = new Setlist("Empty", false);
        TempoAutos.prePlan(() -> empty);
        Tempo.update();
        Tempo.update();
        assertSame(empty, AutoRegistry.pinnedForTesting());
    }

    private void schedulerLoop() {
        harness.scheduler.beginLoop();
        harness.scheduler.loop();
    }

    /**
     * hold the urgent helper on a task that waits for the returned latch, so work handed to it
     * meanwhile waits too.
     */
    private static java.util.concurrent.CountDownLatch holdUrgentHelper() {
        java.util.concurrent.CountDownLatch release = new java.util.concurrent.CountDownLatch(1);
        com.tempo.internal.Background.submitUrgent(() -> {
            try {
                release.await();
            } catch (InterruptedException interrupted) {
                Thread.currentThread().interrupt();
            }
            return null;
        });
        return release;
    }

    @Test
    void aRobotLoopFreezesAndCompilesItsFirstPickOffTheLoop() throws Exception {
        com.tempo.internal.Background.loopWaitsForTesting(false);
        withoutScheduler();
        Setlist left = Setlist.named("Left").drive(twoLegs(2));
        TempoAutos.prePlan(() -> left);
        java.util.concurrent.CountDownLatch release = holdUrgentHelper();
        Tempo.update();
        Tempo.update();
        assertFalse(left.isFrozenForTesting(), "the loop froze its pick");
        assertFalse(left.rootMadeForTesting(true), "the loop compiled its pick");
        assertFalse(AutoRegistry.loopTicked(), "a loop ended with its pick still being readied");
        release.countDown();
        for (int i = 0; i < 500 && !left.rootMadeForTesting(true); i++) Thread.sleep(2);
        assertTrue(left.isFrozenForTesting());
        assertTrue(left.rootMadeForTesting(true), "the helper made the root Tempo.update() runs");
        Command root = exported(left.rootForTesting(true));
        warmDirect(root);
        assertTrue(((Warmable) root).warmProgress().ready());
        assertTrue(WarmSelection.pinnedForTesting(lifecycle(root)));
        assertTrue(AutoRegistry.loopTicked());
        for (int i = 0; i < 100 && !left.rootPrebuildsForTesting(true); i++) {
            Tempo.update();
            Thread.sleep(2);
        }
        assertTrue(left.rootPrebuildsForTesting(true),
            "the root the helper made builds its runtimes ahead of every run");
    }

    @Test
    void aSchedulerLoopMakesTheScheduledRootAfterTheFreezeOffTheLoop() throws Exception {
        com.tempo.internal.Background.loopWaitsForTesting(false);
        Composer taxi = twoLegs(2, "Taxi");
        Setlist auto = (Setlist) ComposerAccess.directAuto(taxi);
        TempoAutos.prePlan(() -> taxi);
        java.util.concurrent.CountDownLatch release = holdUrgentHelper();
        schedulerLoop();
        schedulerLoop();
        assertFalse(taxi.isFrozen(), "the loop froze its pick");
        release.countDown();
        for (int i = 0; i < 500 && !taxi.isFrozen(); i++) Thread.sleep(2);
        assertTrue(taxi.isFrozen());
        Thread.sleep(50);
        assertFalse(auto.rootMadeForTesting(false), "a helper made a root of WPILib groups");
        assertFalse(auto.rootMadeForTesting(true), "the helper kept a root no loop runs");
        // the loop after the helper's work makes the root, and the one after warms it
        for (int i = 0; i < 500 && !auto.rootMadeForTesting(false); i++) {
            schedulerLoop();
            Thread.sleep(2);
        }
        Command root = exported(auto.rootForTesting(false));
        assertFalse(WarmSelection.pinnedForTesting(lifecycle(root)));
        prePlanned(root);
        assertTrue(WarmSelection.pinnedForTesting(lifecycle(root)));
        assertTrue(auto.rootPrebuildsForTesting(false));
    }

    @Test
    void aStartWhileItsPickIsReadiedRunsTheRootTheHelperMakes() throws Exception {
        com.tempo.internal.Background.loopWaitsForTesting(false);
        withoutScheduler();
        Setlist left = Setlist.named("Left").drive(twoLegs(2));
        TempoAutos.prePlan(() -> left);
        java.util.concurrent.CountDownLatch release = holdUrgentHelper();
        Tempo.update();
        disabled = false;
        left.start();
        Command started = exported(left.rootForTesting(true));
        release.countDown();
        Thread.sleep(50);
        assertSame(started, exported(left.rootForTesting(true)));
        left.cancel();
        Tempo.update();
    }

    @Test
    void aDisabledLoopTakesOneStepAheadOfAPick() {
        withoutScheduler();
        Setlist left = Setlist.named("Left").drive(twoLegs(2));
        Setlist middle = Setlist.named("Middle").drive(twoLegs(5));
        Composer right = twoLegs(8, "Right");
        TempoAutos.prePlan(() -> left);
        Tempo.update();
        assertTrue(left.isFrozenForTesting());
        assertFalse(middle.isFrozenForTesting() || right.isFrozen(),
            "the loop that first warms a pick takes no step ahead");
        Tempo.update();
        assertTrue(middle.isFrozenForTesting());
        assertFalse(middle.rootMadeForTesting(true), "a freeze alone");
        Tempo.update();
        assertTrue(middle.rootMadeForTesting(true), "its build on the next loop");
        assertFalse(right.isFrozen());
        Tempo.update();
        assertTrue(right.isFrozen());
        Tempo.update();
        assertTrue(((Setlist) ComposerAccess.directAuto(right)).rootMadeForTesting(true));
    }

    @Test
    void aLoopThatWarmsANewPickTakesNoStepAhead() {
        withoutScheduler();
        Setlist left = Setlist.named("Left").drive(twoLegs(2));
        Setlist middle = Setlist.named("Middle").drive(twoLegs(5));
        Setlist right = Setlist.named("Right").drive(twoLegs(8));
        AtomicReference<Auto> pick = new AtomicReference<>(left);
        TempoAutos.prePlan(pick::get);
        Tempo.update();
        pick.set(right);
        Tempo.update();
        assertTrue(right.isFrozenForTesting());
        assertFalse(middle.isFrozenForTesting());
        for (int i = 0; i < 2; i++) Tempo.update();
        assertTrue(middle.isFrozenForTesting());
    }

    @Test
    void aPickPickedAgainAfterNoneWarmsAsNew() {
        withoutScheduler();
        Setlist left = Setlist.named("Left").drive(twoLegs(2));
        Setlist middle = Setlist.named("Middle").drive(twoLegs(5));
        AtomicReference<Auto> pick = new AtomicReference<>(left);
        TempoAutos.prePlan(pick::get);
        Tempo.update();
        pick.set(null);
        Tempo.update();
        pick.set(left);
        Tempo.update();
        assertFalse(middle.isFrozenForTesting(), "a pick warmed again after a change warms as new");
        Tempo.update();
        assertTrue(middle.isFrozenForTesting());
    }

    @Test
    void noStepAheadWhileAHelperHasWork() {
        withoutScheduler();
        Setlist left = Setlist.named("Left").drive(twoLegs(2));
        Setlist middle = Setlist.named("Middle").drive(twoLegs(5));
        boolean[] idle = {false};
        AutoRegistry.setHelpersIdleForTesting(() -> idle[0]);
        TempoAutos.prePlan(() -> left);
        for (int i = 0; i < 5; i++) Tempo.update();
        assertFalse(middle.isFrozenForTesting(), "no step beside another's builds");
        idle[0] = true;
        Tempo.update();
        assertTrue(middle.isFrozenForTesting());
    }

    @Test
    void aSetlistFrozenAheadOfItsPickStaysAuthorable() {
        withoutScheduler();
        Setlist left = Setlist.named("Left").drive(twoLegs(2));
        Setlist middle = Setlist.named("Middle").drive(twoLegs(5));
        AtomicReference<Auto> pick = new AtomicReference<>(left);
        TempoAutos.prePlan(pick::get);
        for (int i = 0; i < 3; i++) Tempo.update();
        assertTrue(middle.isFrozenForTesting() && middle.rootMadeForTesting(true));
        middle.drive(twoLegs(11));
        assertFalse(middle.isFrozenForTesting(), "the step's freeze is dropped");
        assertFalse(middle.rootMadeForTesting(true) || middle.rootMadeForTesting(false));
        pick.set(middle);
        for (int i = 0; i < 2; i++) Tempo.update();
        Setlist twin = Setlist.named("Twin").drive(twoLegs(5)).drive(twoLegs(11));
        assertEquals(twin.fingerprint(), middle.fingerprint(), "its pick runs the new legs");
    }

    @Test
    void aComposerFrozenAheadOfItsPickStaysAuthorable() {
        withoutScheduler();
        Setlist left = Setlist.named("Left").drive(twoLegs(2));
        Composer right = twoLegs(8, "Right");
        TempoAutos.prePlan(() -> left);
        for (int i = 0; i < 3; i++) Tempo.update();
        assertTrue(right.isFrozen());
        right.to(3.0, 11.0);
        assertFalse(right.isFrozen());
        Setlist direct = (Setlist) ComposerAccess.directAuto(right);
        assertFalse(direct.rootMadeForTesting(true), "the root built ahead is dropped");
        Composer twin = twoLegs(8, "Twin").to(3.0, 11.0);
        assertEquals(((Setlist) ComposerAccess.directAuto(twin)).fingerprint(), direct.fingerprint(),
            "its pick runs the new legs");
    }

    @Test
    void aRouteFrozenWithASetlistAheadOfItsPickStaysAuthorable() {
        withoutScheduler();
        Setlist left = Setlist.named("Left").drive(twoLegs(2));
        Composer inner = twoLegs(5);
        Setlist both = Setlist.named("Both").drive(inner).drive(twoLegs(8));
        TempoAutos.prePlan(() -> left);
        for (int i = 0; i < 2; i++) Tempo.update();
        assertTrue(both.isFrozenForTesting() && inner.isFrozen());
        inner.to(3.0, 11.0);
        assertFalse(both.isFrozenForTesting(), "the Setlist frozen around it is dropped with it");
        Setlist twin = Setlist.named("Twin").drive(twoLegs(5).to(3.0, 11.0)).drive(twoLegs(8));
        assertEquals(twin.fingerprint(), both.fingerprint());
    }

    @Test
    void aRouteFrozenAheadWarnsOfItsLimitsOnRobotCodesFirstUse() {
        withoutScheduler();
        Setlist left = Setlist.named("Left").drive(twoLegs(2));
        Composer fast = Composer.named("Fast").startAt(wpiPose(2, 8, 0))
            .originAlliance(Alliance.BLUE).resetOdometry(true).limits(100, 100, 100).to(6.0, 8.0);
        TempoAutos.prePlan(() -> left);
        String step = captureErr(() -> {
            for (int i = 0; i < 3; i++) Tempo.update();
        });
        assertTrue(fast.isFrozen());
        assertFalse(step.contains("asks for more than"), "a step says nothing: " + step);
        String use = captureErr(() -> ((Setlist) ComposerAccess.directAuto(fast)).fingerprint());
        assertEquals(1, use.split("asks for more than", -1).length - 1, use);
    }

    @Test
    void aRouteFrozenAheadKeepsItsOpenLeg() {
        withoutScheduler();
        Setlist left = Setlist.named("Left").drive(twoLegs(2));
        Composer right = twoLegs(8, "Right");
        TempoAutos.prePlan(() -> left);
        for (int i = 0; i < 3; i++) Tempo.update();
        assertTrue(right.isFrozen());
        right.rotationLock(0.4);
        Composer twin = twoLegs(8, "Twin").rotationLock(0.4);
        assertEquals(((Setlist) ComposerAccess.directAuto(twin)).fingerprint(),
            ((Setlist) ComposerAccess.directAuto(right)).fingerprint());
    }

    @Test
    void aHookSetlistFrozenAheadWithItsRouteStaysAuthorable() {
        withoutScheduler();
        Setlist left = Setlist.named("Left").drive(twoLegs(2));
        Setlist hook = new Setlist().wait(1.0);
        Composer right = twoLegs(8, "Right").runBefore(hook);
        TempoAutos.prePlan(() -> left);
        for (int i = 0; i < 3; i++) Tempo.update();
        assertTrue(right.isFrozen() && hook.isFrozenForTesting());
        hook.wait(2.0);
        assertFalse(right.isFrozen(), "the route that runs it is dropped with it");
        ((Setlist) ComposerAccess.directAuto(right)).fingerprint();
        assertEquals(new Setlist().wait(1.0).wait(2.0).fingerprint(), hook.fingerprint());
        assertTrue(right.isFrozen() && hook.isFrozenForTesting());
    }

    @Test
    void usingASetlistAStepFrozeInsideAnotherLeavesTheOtherAuthorable() {
        withoutScheduler();
        Setlist left = Setlist.named("Left").drive(twoLegs(2));
        Setlist child = new Setlist().wait(1.0);
        Setlist parent = Setlist.named("Parent").drive(twoLegs(5)).then(child);
        TempoAutos.prePlan(() -> left);
        for (int i = 0; i < 2; i++) Tempo.update();
        assertTrue(parent.isFrozenForTesting() && child.isFrozenForTesting());
        child.lifecycle();
        parent.wait(2.0);
        org.junit.jupiter.api.Assertions.assertThrows(IllegalStateException.class,
            () -> child.wait(2.0));
    }

    @Test
    void aSetlistFrozenAheadPrintsItsNoticesOnRobotCodesFirstUse() {
        withoutScheduler();
        edu.wpi.first.wpilibj2.command.Subsystem arm =
            new edu.wpi.first.wpilibj2.command.Subsystem() {};
        Command recover = new Command() {};
        recover.setName("Recover");
        recover.addRequirements(arm);
        Command score = new Command() {};
        score.setName("Score");
        score.addRequirements(arm);
        Setlist left = Setlist.named("Left").drive(twoLegs(2));
        Setlist notice = Setlist.named("Notice").drive(twoLegs(5))
            .runOnFailure(recover).runAfter(score);
        TempoAutos.prePlan(() -> left);
        String step = captureErr(() -> {
            for (int i = 0; i < 2; i++) Tempo.update();
        });
        assertTrue(notice.isFrozenForTesting());
        assertFalse(step.contains("the recovery"), "a step says nothing: " + step);
        String use = captureErr(notice::fingerprint);
        assertEquals(1, use.split("the recovery 'Recover'", -1).length - 1, use);
    }

    @Test
    void aStepWhoseFreezeFailsKeepsNothingOfIt() {
        withoutScheduler();
        Setlist left = Setlist.named("Left").drive(twoLegs(2));
        Setlist empty = new Setlist();
        Composer route = twoLegs(5);
        Setlist parent = Setlist.named("Parent").drive(route).then(empty);
        TempoAutos.prePlan(() -> left);
        for (int i = 0; i < 3; i++) Tempo.update();
        assertFalse(parent.isFrozenForTesting() || route.isFrozen());
        assertEquals(0, com.tempo.internal.FreezeAhead.edgesForTesting());
        route.rotationLock(0.4);
        empty.wait(1.0);
        parent.fingerprint();
    }

    @Test
    void anAutoRobotCodeUsedStaysFrozenAfterAStepFrozeIt() {
        withoutScheduler();
        Setlist left = Setlist.named("Left").drive(twoLegs(2));
        Setlist middle = Setlist.named("Middle").drive(twoLegs(5));
        TempoAutos.prePlan(() -> left);
        for (int i = 0; i < 2; i++) Tempo.update();
        assertTrue(middle.isFrozenForTesting());
        middle.fingerprint();
        org.junit.jupiter.api.Assertions.assertThrows(IllegalStateException.class,
            () -> middle.drive(twoLegs(11)));
    }

    private static String captureErr(Runnable body) {
        java.io.PrintStream original = System.err;
        java.io.ByteArrayOutputStream captured = new java.io.ByteArrayOutputStream();
        System.setErr(new java.io.PrintStream(captured, true,
            java.nio.charset.StandardCharsets.UTF_8));
        try {
            body.run();
            com.tempo.internal.TempoConsole.flush();
        } finally {
            System.setErr(original);
        }
        return captured.toString(java.nio.charset.StandardCharsets.UTF_8);
    }

    @Test
    void anAutoRegisteredAfterTheFirstPrePlanningLoopFreezesAsItIsPicked() {
        withoutScheduler();
        Setlist left = Setlist.named("Left").drive(twoLegs(2));
        TempoAutos.prePlan(() -> left);
        Tempo.update();
        Setlist later = Setlist.named("Later").drive(twoLegs(8));
        for (int i = 0; i < 5; i++) Tempo.update();
        assertFalse(later.isFrozenForTesting(), "robot code may still be writing it");
        later.wait(0.5);
    }

    @Test
    void anAutoFrozenInsideAnotherIsBuiltAheadOfItsOwnPick() {
        withoutScheduler();
        Composer right = twoLegs(8, "Right");
        Setlist both = Setlist.named("Both").drive(twoLegs(2)).drive(right);
        TempoAutos.prePlan(() -> both);
        Tempo.update();
        assertTrue(right.isFrozen(), "the pick's freeze froze the route it drives");
        Setlist direct = (Setlist) ComposerAccess.directAuto(right);
        assertFalse(direct.rootMadeForTesting(true));
        Tempo.update();
        assertTrue(direct.rootMadeForTesting(true), "frozen already: built in one step");
    }

    @Test
    void aRouteRegisteredByHandIsBuiltAheadOfItsPick() {
        withoutScheduler();
        Setlist left = Setlist.named("Left").drive(twoLegs(2));
        Composer taxi = twoLegs(5);
        TempoAutos.register("Taxi", taxi);
        TempoAutos.prePlan(() -> left);
        for (int i = 0; i < 3; i++) Tempo.update();
        assertTrue(taxi.isFrozen());
        assertTrue(((Setlist) ComposerAccess.directAuto(taxi)).rootMadeForTesting(true));
    }

    @Test
    void anAutoTempoDidNotBuildNeverHoldsUpTheStepsAhead() {
        withoutScheduler();
        Setlist left = Setlist.named("Left").drive(twoLegs(2));
        TempoAutos.register("Wrapped", new Auto() {
            @Override public void schedule() {}
            @Override public void start() {}
            @Override public boolean isFinished() { return true; }
            @Override public void cancel() {}
            @Override public void warmup() {}
        });
        Setlist later = Setlist.named("Later").drive(twoLegs(8));
        TempoAutos.prePlan(() -> left);
        for (int i = 0; i < 5; i++) Tempo.update();
        assertTrue(later.isFrozenForTesting());
    }

    @Test
    void onlyTheLoopThatRunsThePickFreezesIt() {
        Setlist left = Setlist.named("Left").drive(twoLegs(2));
        Setlist later = Setlist.named("Later").drive(twoLegs(8));
        TempoAutos.prePlan(() -> left);
        for (int i = 0; i < 3; i++) Tempo.update();
        assertFalse(left.isFrozenForTesting() || later.isFrozenForTesting(),
            "Tempo.update() runs no root the scheduler runs, so it freezes none");
        schedulerLoop();
        assertTrue(left.isFrozenForTesting());
        assertFalse(later.isFrozenForTesting());
        schedulerLoop();
        assertTrue(later.isFrozenForTesting());
        schedulerLoop();
        assertTrue(later.rootMadeForTesting(false));
    }

    @Test
    void anAutoThatCannotFreezeAheadIsLeftToItsPick() {
        withoutScheduler();
        Setlist left = Setlist.named("Left").drive(twoLegs(2));
        Setlist empty = Setlist.named("Empty");
        AtomicReference<Auto> pick = new AtomicReference<>(left);
        TempoAutos.prePlan(pick::get);
        for (int i = 0; i < 6; i++) Tempo.update();
        assertFalse(empty.isFrozenForTesting());
        pick.set(empty);
        Tempo.update();
        Tempo.update();
        assertSame(empty, AutoRegistry.pinnedForTesting());
        assertFalse(empty.isFrozenForTesting());
    }

    @Test
    void anAutoRobotCodeWritesIsListedAndPicksWithoutPrePlanning() {
        Auto custom = new Auto() {
            @Override public void schedule() {}
            @Override public void start() {}
            @Override public boolean isFinished() { return true; }
            @Override public void cancel() {}
            @Override public void warmup() {
                throw new AssertionError("Tempo pre-plans only its own autos");
            }
        };
        Setlist.named("Left").drive(twoLegs(2));
        TempoAutos.register("Other: Leave", custom);
        SendableChooser<Auto> setlists = TempoAutos.chooser(only -> only.setlists());
        SendableChooser<Auto> all = TempoAutos.chooser();
        assertEquals(List.of("Left", "Other: Leave"), AutoRegistry.optionsForTesting(all));
        assertEquals(List.of("Left"), AutoRegistry.optionsForTesting(setlists));
        pick(all, "Other: Leave");
        Tempo.update();
        assertSame(custom, AutoRegistry.pinnedForTesting());
    }

    @Test
    void autosMadeAgainUnderOneNameCompareByContentOnceBothFreeze() {
        Setlist first = Setlist.named("Left").drive(twoLegs(2));
        Setlist again = Setlist.named("Left");
        // still being written: the first freezing compares nothing and freezes nothing else.
        first.freezeForTesting();
        assertFalse(again.isFrozenForTesting());
        again.drive(twoLegs(2));
        again.freezeForTesting();
        assertEquals(List.of("Left"), TempoAutos.names());
        assertSame(first, TempoAutos.get("Left"));

        // a freeze reports a clash and leaves it waiting; the next startup read refuses it.
        Setlist other = Setlist.named("Right").drive(twoLegs(2));
        Setlist different = Setlist.named("Right").drive(twoLegs(8));
        other.freezeForTesting();
        different.freezeForTesting();
        IllegalStateException refused =
            org.junit.jupiter.api.Assertions.assertThrows(IllegalStateException.class,
                TempoAutos::names);
        assertEquals(AutoRegistry.DUPLICATE_NAME.formatted("Right"), refused.getMessage());
    }

    @Test
    void autosThatCaptureOrHoldDifferentThingsNeverMatch() {
        for (int i = 0; i < 2; i++) {
            int captured = i;
            Setlist.named("Captured").drive(twoLegs(2)).run(0, 1, () -> System.out.print(captured));
        }
        assertRefused();
        for (int i = 0; i < 2; i++) {
            Setlist.named("Method").drive(twoLegs(2)).runAfter(new StringBuilder()::trimToSize);
        }
        assertRefused();
        for (int i = 0; i < 2; i++) {
            Setlist.named("Command").drive(twoLegs(2))
                .then(edu.wpi.first.wpilibj2.command.Commands.none());
        }
        assertRefused();
        for (int i = 0; i < 2; i++) {
            int captured = i;
            twoLegs(2, "Ends").endWhen(() -> captured > 5);
        }
        assertRefused();
        twoLegs(2, "Reset");
        twoLegs(2, "Reset").resetOdometry(false);
        assertRefused();
    }

    private static void assertRefused() {
        org.junit.jupiter.api.Assertions.assertThrows(IllegalStateException.class,
            TempoAutos::names);
    }

    @Test
    void anEnabledLoopNeverComparesWaitingAutos() {
        withoutScheduler();
        Setlist left = Setlist.named("Left").drive(twoLegs(2));
        TempoAutos.prePlan(() -> left);
        Setlist.named("Left").drive(twoLegs(8));
        disabled = false;
        Tempo.update();
        Tempo.update();
        assertSame(left, TempoAutos.get("Left"), "an enabled robot refuses nothing");
    }

    /**
     * the auto is built for the chooser as the robot starts and again, with a new hook
     * object, as autonomous starts; the disabled loops between autonomous and teleop then
     * compare the two. A route named for a teleop button is built again on every press.
     */
    private void anAutoBuiltAgainWhileEnabledNeverThrowsOnALaterDisabledLoop(Runnable loop) {
        java.util.function.Supplier<Setlist> build = () -> Setlist.named("Left")
            .drive(twoLegs(2)).runAfter(new StringBuilder()::trimToSize);
        Setlist first = build.get();
        TempoAutos.prePlan(() -> first);
        for (int i = 0; i < 5; i++) loop.run();
        // lines an earlier test left queued print before this one listens
        com.tempo.internal.TempoConsole.flush();
        disabled = false;
        loop.run();
        String enabled = captureErr(() -> {
            build.get().freezeForTesting();
            loop.run();
            for (double y : new double[] {3, 4, 5}) twoLegs(y, "Align");
            loop.run();
        });
        assertEquals(List.of("Left", "Align", "Align"), AutoRegistry.pendingForTesting(),
            "an enabled loop compares nothing");
        disabled = true;
        String gap = captureErr(loop);
        assertEquals(List.of(), AutoRegistry.pendingForTesting(),
            "the disabled loop settled every clash");
        String left = AutoRegistry.DUPLICATE_NAME_KEPT.formatted("Left");
        String align = AutoRegistry.DUPLICATE_NAME_KEPT.formatted("Align");
        assertTrue(enabled.contains(left) && !enabled.contains(align), enabled);
        assertTrue(gap.contains(align) && !gap.contains(left), gap);
        assertEquals(gap.indexOf(align), gap.lastIndexOf(align), "said once: " + gap);
        for (int i = 0; i < 4; i++) loop.run();
        assertSame(first, AutoRegistry.pinnedForTesting());
        assertEquals(List.of("Left", "Align"), TempoAutos.names());
        assertSame(first, TempoAutos.get("Left"));
    }

    @Test
    void aReadAfterTheFirstEnableDropsAnAutoThatCannotFreeze() {
        Setlist first = Setlist.named("Left").drive(twoLegs(2));
        disabled = false;
        Setlist.named("Left");
        disabled = true;
        com.tempo.internal.TempoConsole.flush();
        String printed = captureErr(() -> assertSame(first, TempoAutos.get("Left")));
        assertEquals(List.of(), AutoRegistry.pendingForTesting());
        assertEquals(AutoRegistry.DUPLICATE_NAME_KEPT.formatted("Left") + System.lineSeparator(),
            printed);
        assertEquals(List.of("Left"), TempoAutos.names());
    }

    @Test
    void anAutoBuiltAgainWhileEnabledNeverThrowsOnALaterDisabledUpdate() {
        withoutScheduler();
        anAutoBuiltAgainWhileEnabledNeverThrowsOnALaterDisabledLoop(Tempo::update);
    }

    @Test
    void anAutoBuiltAgainWhileEnabledNeverThrowsOnALaterDisabledSchedulerLoop() {
        anAutoBuiltAgainWhileEnabledNeverThrowsOnALaterDisabledLoop(() -> {
            harness.scheduler.beginLoop();
            harness.scheduler.loop();
        });
    }

    /**
     * a robot with its own chooser reads the registry in {@code disabledInit}: no pre-planning
     * loop runs between the auto built again while enabled and the read.
     */
    @Test
    void aReadBetweenAutonomousAndTeleopNeverThrows() {
        Setlist first = Setlist.named("Left").drive(twoLegs(2));
        Setlist.named("Left").drive(twoLegs(5));
        IllegalStateException refused = org.junit.jupiter.api.Assertions.assertThrows(
            IllegalStateException.class, TempoAutos::names,
            "before the first enable a read refuses the clash");
        assertEquals(AutoRegistry.DUPLICATE_NAME.formatted("Left"), refused.getMessage());
        disabled = false;
        Setlist.named("Left").drive(twoLegs(8));
        disabled = true;
        com.tempo.internal.TempoConsole.flush();
        String printed = captureErr(() -> {
            assertSame(first, TempoAutos.get("Left"));
            Setlist.named("Left").drive(twoLegs(11));
            assertEquals(List.of("Left"), TempoAutos.names());
            assertEquals(List.of(first), TempoAutos.all());
            TempoAutos.prePlan(() -> first);
        });
        assertEquals(AutoRegistry.DUPLICATE_NAME_KEPT.formatted("Left") + System.lineSeparator(),
            printed);
    }

    /**
     * a robot with its own chooser, no {@code prePlan} and no {@code Tempo.update()} runs no
     * pre-planning loop: the auto's start alone says the robot was enabled. The driver station
     * stand-in answers disabled throughout.
     */
    @Test
    void anAutoThatRanCountsTheRobotAsEnabledOnce() {
        Setlist first = Setlist.named("Left").drive(twoLegs(2));
        Command made = first.command();
        harness.scheduler.schedule(made);
        harness.scheduler.cancel(made);
        Setlist.named("Left").drive(twoLegs(8));
        assertEquals(List.of("Left"), TempoAutos.names());
        assertSame(first, TempoAutos.get("Left"));
    }

    @Test
    void aLoopDropsAnAutoUnderAHeldNameThatCannotFreeze() {
        withoutScheduler();
        Setlist left = Setlist.named("Left").drive(twoLegs(2));
        TempoAutos.prePlan(() -> left);
        Setlist.named("Left");
        Tempo.update();
        assertSame(left, TempoAutos.get("Left"));
        assertEquals(List.of("Left"), TempoAutos.names());
    }

    @Test
    void theSameHooksMakeTheSameContentAndOtherHooksDoNot() {
        Runnable stow = () -> {};
        java.util.function.Supplier<Setlist> make = () -> Setlist.named("Hooks")
            .drive(twoLegs(2)).run(0, 1, stow).runAfter(() -> {});
        make.get();
        make.get();
        assertEquals(List.of("Hooks"), TempoAutos.names());
        Setlist.named("Hooks").drive(twoLegs(2)).run(0, 1, () -> {}).runAfter(() -> {});
        org.junit.jupiter.api.Assertions.assertThrows(IllegalStateException.class,
            TempoAutos::names);
    }

    @Test
    void thePrePlanLoopComparesWaitingAutos() {
        withoutScheduler();
        Setlist left = Setlist.named("Left").drive(twoLegs(2));
        TempoAutos.prePlan(() -> left);
        Setlist.named("Left").drive(twoLegs(8));
        com.tempo.internal.TempoConsole.flush();
        String printed = captureErr(() -> {
            Tempo.update();
            Tempo.update();
        });
        assertEquals(AutoRegistry.DUPLICATE_NAME_KEPT.formatted("Left") + System.lineSeparator(),
            printed, "a loop prints the clash once and throws nothing");
        assertEquals(List.of("Left"), TempoAutos.names());
        assertSame(left, TempoAutos.get("Left"));
    }

    @Test
    void aFailedPrePlanIsTriedAgainAboutOnceASecond() {
        withoutScheduler();
        double[] now = {10.0};
        AutoRegistry.setClockForTesting(() -> now[0]);
        Setlist empty = new Setlist("Empty", false);
        TempoAutos.prePlan(() -> empty);
        Tempo.update();
        empty.drive(twoLegs(2));
        now[0] += 0.5;
        Tempo.update();
        Command root = exported(empty.rootForTesting(true));
        assertFalse(WarmSelection.pinnedForTesting(lifecycle(root)));
        now[0] += 0.6;
        Tempo.update();
        assertTrue(WarmSelection.pinnedForTesting(lifecycle(root)));
    }

    @Test
    void aComposerPickKeepsOneRouteAuto() {
        Composer taxi = twoLegs(2, "Taxi");
        assertSame(ComposerAccess.directAuto(taxi), ComposerAccess.directAuto(taxi));
    }
}
