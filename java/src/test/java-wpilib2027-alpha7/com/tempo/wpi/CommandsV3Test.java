package com.tempo.wpi;

import com.tempo.config.TestConfigs;
import static org.junit.jupiter.api.Assertions.*;

import com.tempo.Alliance;
import com.tempo.Composer;
import com.tempo.Condition;
import com.tempo.FollowerGains;
import com.tempo.ReplanSettings;
import com.tempo.Tempo;
import com.tempo.TrajectoryConstraints;
import com.tempo.config.RobotFootprint;
import com.tempo.config.TempoConfig;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Set;
import java.util.concurrent.atomic.AtomicInteger;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.HeadlessOpMode;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.system.RobotController;

/** Public API and route behavior on the alpha-7 scheduler with Commands v2 absent. */
class CommandsV3Test {
    @TempDir Path temporary;
    private final Mechanism drive = new Mechanism() {};
    private final Mechanism intake = new Mechanism() {};
    private final List<String> events = new ArrayList<>();
    private Scheduler scheduler;
    private double now;
    private Pose2d pose;
    private ChassisVelocities speeds;
    private int routeWrites;

    @BeforeEach void setup() throws Exception {
        HeadlessOpMode.install();
        now = 100;
        RobotController.setTimeSource(() -> (long) (now * 1_000_000_000L));
        scheduler = Scheduler.getDefault();
        scheduler.cancelAll();
        Setlist.resetForTesting();
        Path pack = temporary.resolve("field.toml");
        Files.writeString(pack, """
            [meta]
            name = "Commands"
            year = 2027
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
            TrajectoryConstraints.defaults(), FollowerGains.defaults(), RobotFootprint.circle(0.2)), pack);
        com.tempo.internal.LiveAlliance.sourceForTesting(() -> Alliance.BLUE);
        pose = new Pose2d(2, 2, Rotation2d.ZERO);
        speeds = new ChassisVelocities();
        Setlist.configure(drive, () -> pose, value -> pose = value, value -> {
            routeWrites++;
            speeds = value;
        }, () -> speeds);
        Setlist.setClockForTesting(() -> now);
        com.tempo.internal.DirectRuns.disabledSourceForTesting(() -> false);
        com.tempo.internal.AutoRegistry.setDisabledForTesting(() -> false);
        com.tempo.internal.AutoRegistry.setClockForTesting(() -> now);
    }

    @AfterEach void cleanup() {
        scheduler.cancelAll();
        Setlist.resetForTesting();
        Tempo.resetForTesting();
    }

    @Test void aNamedComposerExportsAV3CommandWithItsName() {
        Composer route = Composer.named("Taxi").startAt(pose).to(3, 2);
        Command command = route.command();
        assertEquals("Taxi", command.name());
        assertSame(route, com.tempo.TempoAutos.get("Taxi"));
        finish(command);
        assertTrue(routeWrites > 0);
        assertEquals(3, pose.getX(), 0.06);
    }

    @Test void registeredAutosExposeCachedEndpointsOnCommandsV3() {
        Pose2d start = com.tempo.TestPoses.wpiPose(1, 2, 0.25);
        Pose2d end = com.tempo.TestPoses.wpiPose(3, 2, 0.75);
        Composer route = Composer.named("Endpoints route").startAt(start).to(end);
        Setlist list = Setlist.named("Endpoints list").drive(route);
        for (String name : new String[] {"Endpoints route", "Endpoints list"}) {
            com.tempo.Auto auto = com.tempo.TempoAutos.get(name);
            assertEquals(start, auto.getStartPose().orElseThrow());
            assertEquals(end, auto.getEndPose().orElseThrow());
            assertSame(auto.getStartPose(), auto.getStartPose());
            assertSame(auto.getEndPose(), auto.getEndPose());
        }
        assertFalse(route.isFrozen());
        assertFalse(list.isFrozenForTesting());
        com.tempo.internal.LiveAlliance.sourceForTesting(() -> Alliance.RED);
        assertEquals(19, com.tempo.TempoAutos.get("Endpoints route")
            .getStartPose().orElseThrow().getX(), 1e-12);
        assertEquals(17, com.tempo.TempoAutos.get("Endpoints list")
            .getEndPose().orElseThrow().getX(), 1e-12);
    }

    @Test void aMechanismThatIsAlsoABooleanSupplierIsTheDriveSubsystem() {
        final class Both implements Mechanism, java.util.function.BooleanSupplier {
            @Override public boolean getAsBoolean() {
                throw new AssertionError("the drive subsystem was read as an alliance check");
            }
        }
        Both both = new Both();
        Tempo.configure(() -> pose, value -> pose = value, () -> speeds, value -> speeds = value,
            Tempo.config(), both);
        assertSame(both, Setlist.sharedBindings().drive());
        com.tempo.internal.LiveAlliance.sourceForTesting(null);
        assertEquals(Alliance.fromDriverStation(), com.tempo.internal.LiveAlliance.read());
    }

    private Composer route() {
        return Composer.startAt(new Pose2d(2, 2, Rotation2d.ZERO)).resetOdometry(true).to(3, 2);
    }

    private void tick() {
        scheduler.run();
        pose = new Pose2d(pose.getX() + speeds.vx * .02,
            pose.getY() + speeds.vy * .02,
            Rotation2d.fromRadians(pose.getRotation().getRadians() + speeds.omega * .02));
        now += .02;
    }

    private void finish(Command command) {
        assertInstanceOf(Scheduler.ScheduleResult.Success.class, scheduler.schedule(command));
        for (int i = 0; i < 1500 && scheduler.isScheduledOrRunning(command); i++) tick();
        assertFalse(scheduler.isScheduledOrRunning(command), "auto must finish");
    }

    private Command event(String name, int loops, Mechanism... requirements) {
        return Command.requiring(List.of(requirements)).executing(co -> {
            events.add(name + "+");
            for (int i = 0; i < loops; i++) co.yield();
            events.add(name + "-");
        }).whenCanceled(() -> events.add(name + "!" )).named(name);
    }

    @Test void anIndependentSchedulerPollsItsOwnRouteHooks() {
        scheduler = Scheduler.createIndependentScheduler();
        Command parent = Command.noRequirements(co -> co.await(route().runBefore(Tempo.coroutine((Coroutine hook) -> {
            events.add("independent+");
            hook.yield();
            events.add("independent-");
        }, intake)).command())).named("independent parent");
        finish(parent);
        assertEquals(List.of("independent+", "independent-"), events);
        assertEquals(3, pose.getX(), .06);
    }

    @Test void aTeamCoroutineAwaitsRoutesAndSetlistsAndForksRoutes() {
        AtomicInteger cleaned = new AtomicInteger();
        Command parent = Command.noRequirements(co -> {
            assertTrue(co.await(route().finallyDo(cleaned::incrementAndGet).command()).successful());
            assertTrue(co.await(new Setlist().then(Tempo.coroutine((Coroutine inner) -> {
                events.add("step");
                inner.yield();
            })).command()).successful());
            Command child = Tempo.to(4, 2).finallyDo(cleaned::incrementAndGet).command();
            assertTrue(co.fork(child).successful());
            while (co.scheduler().isScheduledOrRunning(child)) co.yield();
        }).named("team parent");
        finish(parent);
        assertEquals(2, cleaned.get());
        assertEquals(List.of("step"), events);
        assertEquals(4, pose.getX(), .08);
    }

    @Test void aTeamCoroutineRacesARouteAndCleansItsHookExactlyOnce() {
        AtomicInteger routeEnds = new AtomicInteger();
        AtomicInteger setlistEnds = new AtomicInteger();
        Command hook = event("hook", 1000, intake);
        Command child = new Setlist().drive(route().runBefore(hook)
            .finallyDo(routeEnds::incrementAndGet)).finallyDo(setlistEnds::incrementAndGet).command();
        finish(Command.noRequirements(co -> {
            assertTrue(co.awaitAny(child, Command.noRequirements(other -> {
                for (int i = 0; i < 5; i++) other.yield();
            }).named("race timer")).successful());
        }).named("race parent"));
        assertEquals(List.of("hook+", "hook!"), events);
        assertEquals(1, routeEnds.get());
        assertEquals(1, setlistEnds.get());
        assertEquals(0, speeds.vx);
    }

    @Test void coroutineShorthandRunsInHookOrderWithDeclaredRequirements() {
        AtomicInteger builds = new AtomicInteger();
        Composer path = route().runBefore(Tempo.coroutine((Coroutine co) -> {
            builds.incrementAndGet();
            events.add("before+");
            co.yield();
            events.add("before-");
        }, intake)).runAfter(Tempo.coroutine((Coroutine co) -> {
            co.await(event("awaited", 2, intake));
        }, intake)).runAfter(Command.requiring(intake).executing(co -> {
            events.add("builder");
            co.yield();
        }).named("builder hook"));
        Command command = path.command();
        assertEquals(0, builds.get(), "freeze must not run a coroutine");
        assertEquals(Set.of(drive, intake), command.requirements());
        finish(command);
        assertEquals(List.of("before+", "before-", "awaited+", "awaited-", "builder"), events);
        assertEquals(1, builds.get());
    }

    @Test void coroutineGroupsAndAnImplicitParameterUseTheV3Adapter() {
        Object first = Tempo.coroutine((Coroutine co) -> { events.add("first"); co.yield(); });
        Object second = Tempo.coroutine((Coroutine co) -> { events.add("second"); co.yield(); });
        Command command = new Setlist().sequence(first, second).parallel(first, second)
            .race(first, second).deadline(first, second).then(Tempo.coroutine(co -> events.add("implicit")))
            .when(() -> true, Tempo.coroutine((Coroutine co) -> events.add("branch")))
            .otherwise(Tempo.coroutine((Coroutine co) -> events.add("wrong branch"))).command();
        finish(command);
        assertEquals(4, java.util.Collections.frequency(events, "first"));
        assertTrue(events.contains("implicit"));
        assertTrue(events.contains("branch"));
        assertFalse(events.contains("wrong branch"));
    }

    @Test void cancelDuringAnInlineCoroutineEndsTheAutoOnce() {
        AtomicInteger routeEnds = new AtomicInteger();
        AtomicInteger setlistEnds = new AtomicInteger();
        Command command = new Setlist().drive(route().runBefore(Tempo.coroutine((Coroutine co) -> {
            co.await(event("nested", 1000, intake));
            events.add("resumed");
        }, intake)).finallyDo(routeEnds::incrementAndGet))
            .finallyDo(setlistEnds::incrementAndGet).command();
        scheduler.schedule(command);
        for (int i = 0; i < 6; i++) tick();
        scheduler.cancel(command);
        scheduler.cancel(command);
        tick();
        assertEquals(List.of("nested+", "nested!"), events);
        assertEquals(1, routeEnds.get());
        assertEquals(1, setlistEnds.get());
        assertEquals(0, speeds.vx);
    }

    @Test void routesAndHooksUseOnePublicApi() {
        Command before = event("before", 2, intake);
        Command after = event("after", 2, intake);
        AtomicInteger finallyCalls = new AtomicInteger();
        Command auto = Setlist.named("hooks").drive(route().runBefore(before).runAfter(after))
            .finallyDo(finallyCalls::incrementAndGet).command();
        assertEquals(Set.of(drive, intake), auto.requirements());
        finish(auto);
        assertEquals(List.of("before+", "before-", "after+", "after-"), events);
        assertEquals(1, finallyCalls.get());
        assertEquals(3, pose.getX(), .06);
        assertTrue(routeWrites > 10);
    }

    @Test void setlistGroupsAndWaitUntilKeepOrder() {
        Command auto = Setlist.named("groups")
            .parallel(event("a", 2), event("b", 4))
            .waitUntil(() -> events.contains("b-"))
            .then(event("c", 1)).finallyDo(() -> events.add("finally")).command();
        finish(auto);
        assertTrue(events.indexOf("c+") > events.indexOf("b-"));
        assertEquals("finally", events.getLast());
    }

    @Test void raceAndDeadlineCancelTheirRemainingChildren() {
        finish(Setlist.named("race").race(event("fast", 1), event("slow", 100)).command());
        assertEquals(1, java.util.Collections.frequency(events, "slow!"));
        events.clear();
        finish(Setlist.named("deadline").deadline(event("deadline", 2), event("follower", 100)).command());
        assertEquals(1, java.util.Collections.frequency(events, "follower!"));
    }

    @Test void cancellationRunsCleanupExactlyOnce() {
        AtomicInteger finallyCalls = new AtomicInteger();
        Command auto = Setlist.named("cancel").then(event("child", 1000, intake))
            .finallyDo(finallyCalls::incrementAndGet).command();
        scheduler.schedule(auto);
        tick(); tick();
        scheduler.cancel(auto);
        scheduler.cancel(auto);
        assertEquals(1, finallyCalls.get());
        assertEquals(1, java.util.Collections.frequency(events, "child!"));
    }

    @Test void cancellationEndsProtectedHooksAndTheSameAutoCanRunAgain() {
        AtomicInteger ended = new AtomicInteger();
        Command auto = Setlist.named("repeated").drive(route().run(0, event("hook", 1000, intake)))
            .finallyDo(ended::incrementAndGet).command();
        for (int run = 0; run < 2; run++) {
            scheduler.schedule(auto);
            for (int i = 0; i < 8; i++) tick();
            scheduler.cancel(auto);
            tick();
        }
        assertEquals(2, ended.get());
        assertEquals(2, java.util.Collections.frequency(events, "hook!"));
    }

    @Test void stepsAndHooksForwardTheExitCallbackOnceWhetherTheyFinishOrAreCanceled() {
        int expected = CommandsV3TestExits.EXITS ? 1 : 0;
        AtomicInteger stepExits = new AtomicInteger();
        finish(Setlist.named("step exit").then(CommandsV3TestExits.looping("step", 2, stepExits::incrementAndGet, intake))
            .command());
        assertEquals(expected, stepExits.get(), "finished step");

        AtomicInteger hookExits = new AtomicInteger();
        finish(Setlist.named("hook exit")
            .drive(route().runBefore(CommandsV3TestExits.looping("hook", 2, hookExits::incrementAndGet, intake))).command());
        assertEquals(expected, hookExits.get(), "finished hook");

        AtomicInteger canceledStep = new AtomicInteger();
        Command stepAuto = Setlist.named("step cancel")
            .then(CommandsV3TestExits.looping("long step", 1000, canceledStep::incrementAndGet, intake)).command();
        scheduler.schedule(stepAuto);
        tick(); tick();
        scheduler.cancel(stepAuto);
        tick();
        assertEquals(expected, canceledStep.get(), "canceled step");

        AtomicInteger canceledHook = new AtomicInteger();
        Command hookAuto = Setlist.named("hook cancel")
            .drive(route().run(0, CommandsV3TestExits.looping("long hook", 1000, canceledHook::incrementAndGet, intake)))
            .command();
        scheduler.schedule(hookAuto);
        for (int i = 0; i < 8; i++) tick();
        scheduler.cancel(hookAuto);
        tick();
        assertEquals(expected, canceledHook.get(), "canceled hook");
    }

    @Test void chooserSelectionSchedulesTheSameAutoApi() {
        Setlist auto = Setlist.named("chosen").then(() -> { events.add("selected"); });
        var chooser = com.tempo.TempoAutos.chooser(auto);
        assertSame(auto, chooser.getSelected());
        chooser.getSelected().schedule();
        for (int i = 0; i < 10; i++) tick();
        assertEquals(List.of("selected"), events);
    }

    @Test void disabledChooserSelectionPreplansWithoutStartingHooks() throws Exception {
        Setlist auto = Setlist.named("preplanned").drive(route().runBefore(event("hook", 1, intake)));
        var chooser = com.tempo.TempoAutos.chooser(auto);
        com.tempo.internal.AutoRegistry.setDisabledForTesting(() -> true);
        Warmable root = (Warmable) auto.rootForTesting(false);
        long deadline = System.nanoTime() + 5_000_000_000L;
        while (!root.warmProgress().ready() && System.nanoTime() < deadline) {
            tick();
            Thread.sleep(1);
        }
        assertTrue(root.warmProgress().ready());
        assertTrue(root.warmProgress().plansLanded() > 0);
        assertTrue(events.isEmpty());
        assertEquals(0, routeWrites);
        com.tempo.internal.AutoRegistry.setDisabledForTesting(() -> false);
        chooser.getSelected().schedule();
        for (int i = 0; i < 500 && !events.contains("hook-"); i++) tick();
        assertTrue(events.contains("hook-"));
    }

    /** the options a two-function populate lists, by name. */
    private java.util.Map<String, Command> populatedOptions() {
        java.util.Map<String, Command> options = new java.util.LinkedHashMap<>();
        com.tempo.TempoAutos.populate(options::put, () -> null);
        return options;
    }

    @Test void aPopulatedOptionFreezesNothingUntilItRunsAndHoldsTheDrivetrain() {
        Composer written = Composer.named("Written later").startAt(new Pose2d(2, 2, Rotation2d.ZERO))
            .resetOdometry(true);
        var options = populatedOptions();
        Command option = options.get("Written later");
        assertEquals("Written later", option.name());
        assertFalse(written.isFrozen());
        written.to(3, 2);
        assertFalse(written.isFrozen());
        assertEquals(Set.of(drive), option.requirements());
        assertTrue(written.isFrozen());
        assertInstanceOf(Scheduler.ScheduleResult.Success.class, scheduler.schedule(option));
        tick();
        assertEquals(List.of(option), scheduler.getRunningCommandsFor(drive));
        for (int i = 0; i < 1500 && scheduler.isScheduledOrRunning(option); i++) tick();
        assertFalse(scheduler.isScheduledOrRunning(option), "the auto finished");
        assertTrue(routeWrites > 0);
        assertEquals(3, pose.getX(), 0.06);
    }

    @Test void aPopulatedOptionRunsInsideACoroutineThatAlsoRequiresTheDrivetrain() {
        Composer.named("Inside").startAt(new Pose2d(2, 2, Rotation2d.ZERO)).resetOdometry(true).to(3, 2);
        Command option = populatedOptions().get("Inside");
        Command group = Command.requiring(List.of(drive)).executing(co -> {
            events.add("group+");
            co.await(option);
            events.add("group-");
        }).named("group");
        finish(group);
        assertEquals(List.of("group+", "group-"), events);
        assertEquals(3, pose.getX(), 0.06);
    }

    @Test void aPopulatedPickPreplansAndTheRunAdoptsIt() throws Exception {
        Setlist auto = Setlist.named("picked").drive(route());
        var chooser = new org.wpilib.tunable.Selectable<Command>();
        var heard = new ArrayList<Object>();
        ChooserPicks.listen(chooser, heard::add);
        com.tempo.TempoAutos.populate(chooser);
        assertFalse(auto.isFrozenForTesting(), "populate froze the auto");
        com.tempo.internal.AutoRegistry.setDisabledForTesting(() -> true);
        ChooserPicks.pick(chooser, "picked");
        assertEquals(1, heard.size(), "the team's listener still fires");
        assertSame(auto, com.tempo.TempoAutos.selected());
        long deadline = System.nanoTime() + 5_000_000_000L;
        while (!(auto.rootMadeForTesting(false)
                && ((Warmable) auto.rootForTesting(false)).warmProgress().ready())
                && System.nanoTime() < deadline) {
            tick();
            Thread.sleep(1);
        }
        var root = auto.rootForTesting(false);
        assertTrue(((Warmable) root).warmProgress().ready());
        assertTrue(((Warmable) chooser.getSelected()).warmProgress().ready());
        var warmed = Setlist.rootRoutesForTesting(root).get(0).warmedAutoForTesting();
        assertNotNull(warmed);
        com.tempo.internal.AutoRegistry.setDisabledForTesting(() -> false);
        Command option = chooser.getSelected();
        scheduler.schedule(option);
        tick();
        assertSame(warmed, Setlist.rootRoutesForTesting(root).get(0).auto());
        scheduler.cancel(option);
        tick();
    }

    @Test void aTeamCommandPickedOnAPopulatedChooserPlansNothing() {
        Setlist auto = Setlist.named("listed").drive(route());
        var chooser = new org.wpilib.tunable.Selectable<Command>();
        com.tempo.TempoAutos.populate(chooser);
        chooser.add("Drive forward", event("team", 1, drive));
        com.tempo.internal.AutoRegistry.setDisabledForTesting(() -> true);
        ChooserPicks.pick(chooser, "Drive forward");
        for (int i = 0; i < 5; i++) tick();
        assertNull(com.tempo.TempoAutos.selected());
        assertNull(com.tempo.internal.AutoRegistry.pinnedForTesting());
        assertFalse(auto.isFrozenForTesting());
    }

    @Test void aPopulatedOptionThatCannotFreezeEndsAndTheNextScheduleTriesAgain() {
        Composer route = Composer.named("Bad").startAt(new Pose2d(2, 2, Rotation2d.ZERO))
            .resetOdometry(true);
        Command option = populatedOptions().get("Bad");
        assertInstanceOf(Scheduler.ScheduleResult.Success.class, scheduler.schedule(option));
        assertDoesNotThrow(this::tick);
        assertDoesNotThrow(this::tick);
        assertFalse(scheduler.isScheduledOrRunning(option), "it finished at once");
        assertEquals(1, routeWrites, "the drivetrain was sent zero");
        assertEquals(0.0, speeds.vx);
        assertEquals(Set.of(), option.requirements());
        route.to(3, 2);
        tick();
        assertEquals(Set.of(drive), option.requirements());
        finish(option);
        assertEquals(3, pose.getX(), 0.06);
    }

    @Test void aRecoveryKeepsAPopulatedOptionRunningWithItsRequirements() {
        Command recovery = event("recovery", 40, intake);
        Composer path = Composer.startAt(new Pose2d(2, 2, Rotation2d.ZERO)).resetOdometry(true);
        path.limits(.15, .5, 1);
        path.to(3, 2).giveUpAfter(org.wpilib.units.Units.Seconds.of(.3)).runOnFailure(recovery);
        Setlist.named("recovering").drive(path);
        Command option = populatedOptions().get("recovering");
        assertInstanceOf(Scheduler.ScheduleResult.Success.class, scheduler.schedule(option));
        for (int i = 0; i < 100 && !events.contains("recovery+"); i++) tick();
        assertTrue(events.contains("recovery+"));
        assertTrue(scheduler.isScheduledOrRunning(option), "the option outlives its steps");
        assertEquals(List.of(option), scheduler.getRunningCommandsFor(drive));
        for (int i = 0; i < 200 && scheduler.isScheduledOrRunning(option); i++) tick();
        assertFalse(scheduler.isScheduledOrRunning(option));
        assertTrue(events.contains("recovery-"), events.toString());
    }

    private Setlist waits(String name) {
        return Setlist.named(name)
            .then(() -> { events.add("first"); })
            .wait(.1)
            .then(() -> { events.add("second"); })
            .wait(.1)
            .then(() -> { events.add("third"); })
            .finallyDo(() -> events.add("finally"));
    }

    private Command awaiting(Command option) {
        return Command.noRequirements(co -> {
            co.await(option);
            events.add("group went on");
        }).named("group");
    }

    @Test void schedulingAnAutoEndsItsOptionsRunInsideACoroutineAndTheCoroutineGoesOn() {
        Setlist auto = waits("Waits");
        Command group = awaiting(populatedOptions().get("Waits"));
        scheduler.schedule(group);
        for (int i = 0; i < 3; i++) tick();
        assertEquals(List.of("first"), events);
        auto.schedule();
        assertEquals(List.of("first", "finally"), events);
        tick();
        assertTrue(events.contains("group went on"), events.toString());
        assertFalse(scheduler.isScheduledOrRunning(group));
        for (int i = 0; i < 50; i++) tick();
        assertEquals(2, java.util.Collections.frequency(events, "first"), events.toString());
        assertEquals(1, java.util.Collections.frequency(events, "third"), events.toString());
        assertEquals(2, java.util.Collections.frequency(events, "finally"), events.toString());
    }

    @Test void aSecondChoosersOptionTakesTheRootFromACoroutineHoldingTheFirst() {
        waits("Waits");
        Command first = populatedOptions().get("Waits");
        Command second = populatedOptions().get("Waits");
        assertNotSame(first, second);
        Command group = awaiting(first);
        scheduler.schedule(group);
        for (int i = 0; i < 3; i++) tick();
        scheduler.schedule(second);
        tick();
        assertTrue(events.contains("group went on"), events.toString());
        assertTrue(scheduler.isScheduledOrRunning(second));
        for (int i = 0; i < 50 && scheduler.isScheduledOrRunning(second); i++) tick();
        assertFalse(scheduler.isScheduledOrRunning(second));
        assertEquals(2, java.util.Collections.frequency(events, "first"), events.toString());
        assertEquals(1, java.util.Collections.frequency(events, "third"), events.toString());
        assertEquals(2, java.util.Collections.frequency(events, "finally"), events.toString());
    }

    /** a calibration on a drivetrain bound with no subsystem: no requirement keeps runs apart. */
    private com.tempo.TempoCalibration.Routine calibrationWithoutAMechanism() {
        Setlist.configure(() -> pose, value -> pose = value, value -> {
            routeWrites++;
            speeds = value;
        });
        return com.tempo.TempoCalibration.translation();
    }

    private int outputsInATick() {
        int before = routeWrites;
        tick();
        return routeWrites - before;
    }

    @Test void schedulingACalibrationEndsTheRunAnOptionHolds() {
        var routine = calibrationWithoutAMechanism();
        Command option = populatedOptions().get(routine.name());
        scheduler.schedule(option);
        tick();
        routine.result();
        tick();
        routine.schedule();
        tick();
        assertNotNull(routine.result(), "the option's run ended and reported");
        tick();
        assertFalse(scheduler.isScheduledOrRunning(option), "the option finished");
        assertEquals(1, outputsInATick(), "one run drives");
    }

    @Test void aSecondChoosersCalibrationOptionEndsTheFirstsRun() {
        var routine = calibrationWithoutAMechanism();
        Command first = populatedOptions().get(routine.name());
        Command second = populatedOptions().get(routine.name());
        scheduler.schedule(first);
        tick();
        routine.result();
        tick();
        scheduler.schedule(second);
        tick();
        assertNotNull(routine.result(), "the first run ended and reported");
        tick();
        assertFalse(scheduler.isScheduledOrRunning(first), "the first option finished");
        assertTrue(scheduler.isScheduledOrRunning(second));
        assertEquals(1, outputsInATick(), "one run drives");
        scheduler.cancel(second);
        tick();
        assertFalse(scheduler.isScheduledOrRunning(second));
    }

    private void oneCalibrationRun(com.tempo.TempoCalibration.Routine routine, Command lost) {
        assertNotNull(routine.result(), "the replaced run ended and reported");
        tick();
        assertFalse(scheduler.isScheduledOrRunning(lost), "nothing stays scheduled");
        assertEquals(1, outputsInATick(), "one run drives");
    }

    @Test void aCalibrationsCommandInACoroutineLosesItsRunToASchedule() {
        var routine = calibrationWithoutAMechanism();
        Command own = routine.command();
        Command group = awaiting(own);
        scheduler.schedule(group);
        tick();
        routine.result();
        tick();
        routine.schedule();
        tick();
        oneCalibrationRun(routine, group);
        assertTrue(events.contains("group went on"), events.toString());
        assertFalse(routine.isFinished());
        routine.cancel();
        tick();
        assertTrue(routine.isFinished());
    }

    @Test void aCalibrationsScheduleLosesItsRunToItsCommandInACoroutine() {
        var routine = calibrationWithoutAMechanism();
        routine.schedule();
        tick();
        routine.result();
        tick();
        Command group = awaiting(routine.command());
        scheduler.schedule(group);
        tick();
        assertNotNull(routine.result(), "the scheduled run ended and reported");
        tick();
        assertTrue(routine.isFinished(), "the scheduled run is over");
        assertEquals(1, outputsInATick(), "one run drives");
        scheduler.cancel(group);
        tick();
    }

    @Test void aCalibrationsCommandLosesItsRunToAStartThenATakesItBack() {
        var routine = calibrationWithoutAMechanism();
        Command own = routine.command();
        scheduler.schedule(own);
        tick();
        routine.result();
        tick();
        routine.start();
        tick();
        assertNotNull(routine.result(), "the command's run ended and reported");
        assertFalse(scheduler.isScheduledOrRunning(own), "the command finished");
        Tempo.update();
        now += .02;
        int before = routeWrites;
        tick();
        Tempo.update();
        assertEquals(1, routeWrites - before, "one run drives");
        Tempo.stop();
    }

    @Test void startingASetlistEndsTheRunItsOptionHoldsOnADriveWithNoMechanism() {
        Setlist.configure(() -> pose, value -> pose = value, value -> {
            routeWrites++;
            speeds = value;
        });
        Setlist auto = Setlist.named("Left").drive(Composer.startAt(new Pose2d(2, 2, Rotation2d.ZERO))
            .resetOdometry(true).to(9, 2));
        Command option = populatedOptions().get("Left");
        scheduler.schedule(option);
        for (int i = 0; i < 3; i++) tick();
        auto.start();
        tick();
        assertFalse(scheduler.isScheduledOrRunning(option), "the option's run ended");
        Tempo.update();
        now += .02;
        int before = routeWrites;
        tick();
        Tempo.update();
        assertEquals(1, routeWrites - before, "one run drives");
        Tempo.stop();
    }

    @Test void anOptionEndsTheRunItsSetlistsStartBeganOnADriveWithNoMechanism() {
        Setlist.configure(() -> pose, value -> pose = value, value -> {
            routeWrites++;
            speeds = value;
        });
        Setlist auto = Setlist.named("Left").drive(Composer.startAt(new Pose2d(2, 2, Rotation2d.ZERO))
            .resetOdometry(true).to(9, 2));
        Command option = populatedOptions().get("Left");
        auto.start();
        for (int i = 0; i < 3; i++) {
            Tempo.update();
            now += .02;
        }
        scheduler.schedule(option);
        tick();
        assertTrue(auto.isFinished(), "the started run ended");
        int before = routeWrites;
        tick();
        Tempo.update();
        assertEquals(1, routeWrites - before, "one run drives");
        scheduler.cancel(option);
        tick();
    }

    @Test void aStepThatStartsItsOwnAutoFromItsCoroutineEndsThatRunOnce() {
        Setlist.configure(() -> pose, value -> pose = value, value -> {
            routeWrites++;
            speeds = value;
        });
        Setlist[] self = new Setlist[1];
        boolean[] fired = {false};
        self[0] = Setlist.named("Self")
            .then(() -> { events.add("one"); })
            .then(() -> {
                events.add("step");
                if (!fired[0]) {
                    fired[0] = true;
                    self[0].start();
                }
            })
            .wait(.1)
            .then(() -> { events.add("two"); })
            .finallyDo(() -> events.add("finally"));
        Command group = awaiting(populatedOptions().get("Self"));
        scheduler.schedule(group);
        for (int i = 0; i < 40; i++) {
            tick();
            Tempo.update();
        }
        assertFalse(scheduler.isScheduledOrRunning(group), "the coroutine went on");
        assertTrue(events.contains("group went on"), events.toString());
        for (String event : List.of("one", "step", "finally")) {
            assertEquals(2, java.util.Collections.frequency(events, event), events.toString());
        }
        assertEquals(1, java.util.Collections.frequency(events, "two"), events.toString());
    }

    private Setlist longDrive(String name, double y) {
        return Setlist.named(name).drive(Composer.startAt(new Pose2d(2, y, Rotation2d.ZERO))
            .resetOdometry(true).to(12, y));
    }

    private void loopBoth() {
        tick();
        Tempo.update();
    }

    private int outputsInBothLoops() {
        int before = routeWrites;
        loopBoth();
        return routeWrites - before;
    }

    /** every ordering of option, schedule() and start() on two autos: the later run drives. */
    @Test void theRunStartedLastKeepsTheDrivetrainAcrossTwoAutosOnV3() {
        Setlist.configure(() -> pose, value -> pose = value, value -> {
            routeWrites++;
            speeds = value;
        });
        Setlist first = longDrive("First", 2);
        Setlist second = longDrive("Second", 8);
        var options = populatedOptions();
        List<String> ways = List.of("option", "schedule", "start");
        for (String earlier : ways) {
            for (String later : ways) {
                String order = earlier + " then " + later;
                beginV3(earlier, first, options.get("First"));
                loopBoth();
                loopBoth();
                beginV3(later, second, options.get("Second"));
                loopBoth();
                loopBoth();
                assertEquals(1, outputsInBothLoops(), order);
                assertEquals(1, outputsInBothLoops(), order);
                assertEquals(8, pose.getY(), .2, order + ": the later auto drives");
                Tempo.stop();
                scheduler.cancelAll();
                tick();
            }
        }
    }

    private void beginV3(String way, Setlist auto, Command option) {
        switch (way) {
            case "start" -> auto.start();
            case "schedule" -> auto.schedule();
            default -> scheduler.schedule(option);
        }
    }

    @Test void anAutoWithNoRouteRunsBesideOneThatDrivesOnV3() {
        Setlist.configure(() -> pose, value -> pose = value, value -> {
            routeWrites++;
            speeds = value;
        });
        Setlist.named("Quiet").then(event("quiet", 1000, intake));
        Setlist driver = longDrive("Driver", 2);
        Command quiet = populatedOptions().get("Quiet");
        scheduler.schedule(quiet);
        tick();
        driver.start();
        loopBoth();
        assertTrue(scheduler.isScheduledOrRunning(quiet), "a start ended an auto with no route");
        assertFalse(driver.isFinished());
        scheduler.cancel(quiet);
        tick();
        scheduler.schedule(quiet);
        loopBoth();
        assertFalse(driver.isFinished(), "an auto with no route ended the one that drives");
        assertTrue(scheduler.isScheduledOrRunning(quiet));
        scheduler.cancel(quiet);
        tick();
        Tempo.stop();
    }

    /** cancelAll ends what runs at once, with nothing left to run on the next loop. */
    private void cancelAllEndsEverything() {
        assertDoesNotThrow(() -> scheduler.cancelAll());
        assertTrue(scheduler.getRunningCommands().isEmpty());
        List<String> ended = List.copyOf(events);
        int writes = routeWrites;
        for (int i = 0; i < 3; i++) tick();
        assertEquals(ended, events, "nothing runs after cancelAll");
        assertEquals(writes, routeWrites, "nothing drives after cancelAll");
    }

    private void once(String event) {
        assertEquals(1, java.util.Collections.frequency(events, event), event + " in " + events);
    }

    private Composer longRoute() {
        return Composer.startAt(new Pose2d(2, 2, Rotation2d.ZERO)).resetOdometry(true).to(12, 2);
    }

    @Test void cancelAllEndsASetlistWithARunningStep() {
        Setlist auto = Setlist.named("Step").then(event("step", 1000, intake))
            .finallyDo(() -> events.add("finally"));
        Command command = auto.command();
        scheduler.schedule(command);
        tick();
        tick();
        assertEquals(List.of("step+"), events);
        cancelAllEndsEverything();
        assertEquals(List.of("step+", "step!", "finally"), events);

        events.clear();
        scheduler.schedule(command);
        tick();
        tick();
        assertEquals(List.of("step+"), events, "the same command runs again");
        scheduler.cancel(command);
    }

    @Test void cancelAllEndsAParallelGroupAndStopsTheDrivetrain() {
        Mechanism lights = new Mechanism() {};
        Setlist auto = Setlist.named("Parallel")
            .parallel(longRoute(), event("intake", 1000, intake), event("lights", 1000, lights))
            .finallyDo(() -> events.add("finally"));
        Command command = auto.command();
        scheduler.schedule(command);
        for (int i = 0; i < 10 && speeds.vx == 0; i++) tick();
        assertTrue(speeds.vx > 0, "the route drives");
        cancelAllEndsEverything();
        once("intake!");
        once("lights!");
        once("finally");
        assertEquals(0.0, speeds.vx, "the drivetrain stopped");
        assertTrue(events.indexOf("intake!") < events.indexOf("finally"), events.toString());
        assertTrue(events.indexOf("lights!") < events.indexOf("finally"), events.toString());
    }

    @Test void cancelAllEndsARouteAndItsHook() {
        Setlist auto = Setlist.named("Hooked")
            .drive(longRoute().run(0, 1, event("hook", 1000, intake)))
            .finallyDo(() -> events.add("finally"));
        Command command = auto.command();
        scheduler.schedule(command);
        for (int i = 0; i < 20 && !events.contains("hook+"); i++) tick();
        assertTrue(events.contains("hook+"));
        cancelAllEndsEverything();
        once("hook!");
        once("finally");
        assertEquals(0.0, speeds.vx, "the drivetrain stopped");
    }

    @Test void cancelAllEndsAHookThatRunsASetlistWithARunningStep() {
        Setlist hook = new Setlist().then(event("inner", 1000, intake))
            .finallyDo(() -> events.add("inner finally"));
        Command inner = hook.command();
        Setlist auto = Setlist.named("Hooked").drive(longRoute().run(0, 1, inner))
            .finallyDo(() -> events.add("finally"));
        Command command = auto.command();
        scheduler.schedule(command);
        for (int i = 0; i < 20 && !events.contains("inner+"); i++) tick();
        assertTrue(events.contains("inner+"));
        cancelAllEndsEverything();
        once("inner!");
        once("inner finally");
        once("finally");
        assertEquals(0.0, speeds.vx, "the drivetrain stopped");
    }

    @Test void cancelAllEndsARecoveryFromAnEarlierRoute() {
        Command auto = new Setlist().drive(route().arriveWith(0, event("arrival", 1000, drive))
            .giveUpAfter(org.wpilib.units.Units.Seconds.of(.2))
            .runOnFailure(event("recovery", 1000, intake)))
            .then(event("next", 1000)).finallyDo(() -> events.add("finally")).command();
        scheduler.schedule(auto);
        for (int i = 0; i < 100 && !(events.contains("next+") && events.contains("recovery+")); i++) {
            tick();
        }
        assertTrue(events.contains("next+") && events.contains("recovery+"), events.toString());
        cancelAllEndsEverything();
        once("recovery!");
        once("next!");
        once("finally");
    }

    @Test void cancelAllEndsAPopulatedOption() {
        Setlist.named("Listed").then(event("step", 1000, intake))
            .finallyDo(() -> events.add("finally"));
        Command option = populatedOptions().get("Listed");
        scheduler.schedule(option);
        tick();
        tick();
        assertEquals(List.of("step+"), events);
        cancelAllEndsEverything();
        assertEquals(List.of("step+", "step!", "finally"), events);
        events.clear();
        scheduler.schedule(option);
        tick();
        tick();
        assertEquals(List.of("step+"), events, "the option runs again");
        scheduler.cancel(option);
    }

    @Test void cancelAllEndsAPopulatedOptionInsideACoroutine() {
        Setlist.named("Listed").then(event("step", 1000, intake))
            .finallyDo(() -> events.add("finally"));
        Command group = awaiting(populatedOptions().get("Listed"));
        scheduler.schedule(group);
        for (int i = 0; i < 5 && !events.contains("step+"); i++) tick();
        cancelAllEndsEverything();
        assertEquals(List.of("step+", "step!", "finally"), events);
    }

    @Test void cancelAllEndsARaceAndADeadline() {
        Mechanism lights = new Mechanism() {};
        Command race = Setlist.named("Race")
            .race(event("racer", 1000, intake), event("rival", 1000, lights))
            .finallyDo(() -> events.add("finally")).command();
        scheduler.schedule(race);
        for (int i = 0; i < 5 && !events.contains("rival+"); i++) tick();
        cancelAllEndsEverything();
        once("racer!");
        once("rival!");
        once("finally");

        events.clear();
        Command deadline = Setlist.named("Deadline")
            .deadline(event("leader", 1000, intake), event("companion", 1000, lights))
            .finallyDo(() -> events.add("finally")).command();
        scheduler.schedule(deadline);
        for (int i = 0; i < 5 && !events.contains("companion+"); i++) tick();
        cancelAllEndsEverything();
        once("leader!");
        once("companion!");
        once("finally");
    }

    @Test void cancelAllEndsWhatATeamStepForkedOnce() {
        Command forked = event("forked", 1000, intake);
        Command step = Command.noRequirements(co -> {
            co.fork(forked);
            co.park();
        }).whenCanceled(() -> events.add("step!")).named("step");
        Command auto = Setlist.named("Forking").then(step)
            .finallyDo(() -> events.add("finally")).command();
        scheduler.schedule(auto);
        for (int i = 0; i < 5 && !events.contains("forked+"); i++) tick();
        assertTrue(events.contains("forked+"));
        cancelAllEndsEverything();
        once("step!");
        once("forked!");
        once("finally");
    }

    @Test void cancelAllEndsACommandBesideAnAuto() {
        Mechanism lights = new Mechanism() {};
        Command beside = event("beside", 1000, lights);
        Command auto = Setlist.named("Step").then(event("step", 1000, intake))
            .finallyDo(() -> events.add("finally")).command();
        scheduler.schedule(beside);
        scheduler.schedule(auto);
        tick();
        tick();
        cancelAllEndsEverything();
        once("beside!");
        once("step!");
        once("finally");
    }

    @Test void aStepThatCallsCancelAllEndsItsOwnAuto() {
        Command auto = Setlist.named("Self").then(() -> {
            events.add("asked");
            scheduler.cancelAll();
        }).then(event("after", 1000, intake)).finallyDo(() -> events.add("finally")).command();
        scheduler.schedule(auto);
        assertDoesNotThrow(this::tick);
        assertDoesNotThrow(this::tick);
        assertFalse(scheduler.isScheduledOrRunning(auto));
        assertEquals(List.of("asked", "finally"), events);
    }

    @Test void cancelOfOneAutoStillEndsItsStepsBeforeItsFinally() {
        Command auto = Setlist.named("Step").then(event("step", 1000, intake))
            .finallyDo(() -> events.add("finally")).command();
        scheduler.schedule(auto);
        tick();
        tick();
        scheduler.cancel(auto);
        assertEquals(List.of("step+", "step!", "finally"), events);
    }

    @Test void aPopulatedDefaultKeepsRegistrationOrder() {
        Setlist.named("first").drive(route());
        Setlist.named("second").drive(route());
        var chooser = new org.wpilib.tunable.Selectable<Command>();
        chooser.setDefault("second");
        com.tempo.TempoAutos.populate(chooser);
        assertEquals(List.of("first", "second"), ChooserPicks.published(chooser));
        assertEquals("second", chooser.getSelected().name());
        com.tempo.TempoAutos.populate(chooser);
        assertEquals(List.of("first", "second"), ChooserPicks.published(chooser));
    }

    @Test void aPopulatedDefaultRegisteredLaterAndARepeatKeepTheSameOptions() {
        Setlist first = Setlist.named("first").drive(route());
        var chooser = new org.wpilib.tunable.Selectable<Command>();
        chooser.setDefault("first");
        com.tempo.TempoAutos.populate(chooser);
        Command selected = chooser.getSelected();
        assertEquals("first", selected.name());
        com.tempo.TempoAutos.populate(chooser);
        assertEquals(List.of("first"), com.tempo.internal.AutoRegistry.optionsForTesting(chooser));
        assertSame(selected, chooser.getSelected());
        Setlist.named("later").drive(route());
        assertEquals(List.of("first", "later"),
            com.tempo.internal.AutoRegistry.optionsForTesting(chooser));
        assertFalse(first.isFrozenForTesting());
    }

    @Test void priorityUsesV3NumericOrdering() {
        var adapter = com.tempo.internal.commands.Frameworks.get();
        var high = com.tempo.internal.commands.Lifecycle.from(new Command() {
            public String name() { return "high"; }
            public void run(org.wpilib.command3.Coroutine co) { co.park(); }
            public Set<Mechanism> requirements() { return Set.of(); }
            public int priority() { return 7; }
        });
        var low = com.tempo.internal.commands.Lifecycle.from(new Command() {
            public String name() { return "low"; }
            public void run(org.wpilib.command3.Coroutine co) { co.park(); }
            public Set<Mechanism> requirements() { return Set.of(); }
            public int priority() { return 3; }
        });
        assertTrue(adapter.blocks(high, low));
        assertFalse(adapter.blocks(low, high));
        assertFalse(adapter.blocks(high, high));
    }

    @Test void aHookDescendantFailureCannotCancelItsRoute() {
        Command bad = Command.requiring(intake).executing(co -> {
            co.await(Command.noRequirements(child -> {
                child.yield();
                throw new IllegalStateException("hook descendant");
            }).named("bad child"));
        }).whenCanceled(() -> events.add("hook canceled")).named("hook");
        AtomicInteger finallyCalls = new AtomicInteger();
        Command auto = Setlist.named("protected hook").drive(route().run(0, bad))
            .finallyDo(finallyCalls::incrementAndGet).command();
        finish(auto);
        assertEquals(3, pose.getX(), .06);
        assertEquals(1, finallyCalls.get());
        assertEquals(List.of("hook canceled"), events);
    }

    @Test void laterStepsOfASetlistHookKeepTheirFailureBoundary() {
        Command bad = Command.requiring(intake).executing(co -> {
            co.yield();
            throw new IllegalStateException("second hook step");
        }).whenCanceled(() -> events.add("second canceled")).named("second");
        var hook = new Setlist().then(event("first", 1, intake)).then(bad)
            .finallyDo(() -> events.add("hook finished"));
        finish(Setlist.named("nested hook").drive(route().run(0, hook)).command());
        assertEquals(3, pose.getX(), .06);
        assertEquals(List.of("first+", "first-", "hook finished"), events);
    }

    @Test void aHookCanContainAnExportedSetlistCommand() {
        Command inner = new Setlist().then(event("inner", 2, intake)).command();
        finish(Setlist.named("exported hook").drive(route().runAfter(inner)).command());
        assertEquals(List.of("inner+", "inner-"), events);
    }

    @Test void arriveWithOwnsDriveWithoutRouteWrites() {
        Command arrival = Command.requiring(drive).executing(co -> {
            int writes = routeWrites;
            for (int i = 0; i < 10; i++) {
                speeds = new ChassisVelocities(.2, 0, 0);
                co.yield();
                assertEquals(writes, routeWrites, "route must yield drivetrain ownership");
            }
            speeds = new ChassisVelocities();
            events.add("arrived");
        }).whenCanceled(() -> speeds = new ChassisVelocities()).named("arrival");
        finish(Setlist.named("arrival").drive(route().arriveWith(.5, arrival)
            .runAfter(() -> { events.add("after"); })).command());
        assertEquals(List.of("arrived", "after"), events);
    }

    @Test void runWhileCancelsAtTheEndOfItsWindow() {
        Command window = event("window", 1000, intake);
        finish(Setlist.named("window").drive(route().runWhile(Condition.when(() -> now >= 100.2 && now < 100.5), window)).command());
        assertEquals(1, java.util.Collections.frequency(events, "window+"));
        assertEquals(1, java.util.Collections.frequency(events, "window!"));
    }

    @Test void wrongCommandsAndDriveHooksFailAtFreeze() {
        var wrong = Setlist.named("wrong").drive(route().runAfter(new Object()));
        IllegalArgumentException error = assertThrows(IllegalArgumentException.class, wrong::command);
        assertTrue(error.getMessage().contains("[Tempo]"));
        assertTrue(error.getMessage().contains("java.lang.Object"));
        var drives = Setlist.named("drive hook").drive(route().runBefore(event("drive", 1, drive)));
        assertThrows(IllegalArgumentException.class, drives::command);
    }

    @Test void factoryRulesAndFactoriesArePreserved() {
        AtomicInteger made = new AtomicInteger();
        var missing = Setlist.named("missing requirements").drive(route().runBefore(() -> {
            made.incrementAndGet();
            return event("made", 1, intake);
        }));
        // a factory with no mechanism declared beside it is read as its hook runs. The command
        // it makes requires one the auto does not hold, so the auto ends there and the made
        // command never runs.
        Command refused = missing.command();
        assertEquals(0, made.get());
        finish(refused);
        assertEquals(1, made.get());
        assertEquals(List.of(), events);
        made.set(0);
        Command auto = Setlist.named("factory").drive(route().runBefore(() -> {
            made.incrementAndGet();
            return event("made", 1, intake);
        }, intake)).command();
        assertEquals(0, made.get());
        finish(auto);
        assertEquals(1, made.get());
        assertEquals(List.of("made+", "made-"), events);
    }

    @Test void giveUpRunsRecoveryAndFinally() {
        Command endlessArrival = event("arrival", 1000, drive);
        Command recovery = event("recovery", 8, intake);
        AtomicInteger calls = new AtomicInteger();
        Command auto = Setlist.named("give up").drive(route().arriveWith(0, endlessArrival)
            .giveUpAfter(org.wpilib.units.Units.Seconds.of(.3)).runOnFailure(recovery))
            .finallyDo(calls::incrementAndGet).command();
        finish(auto);
        assertTrue(events.contains("arrival!"));
        assertTrue(events.contains("recovery-"));
        assertEquals(1, calls.get());
    }

    @Test void aRecoveryKeepsRunningIntoTheNextRouteUntilAHookNeedsItsSubsystem() {
        Command recovery = event("recovery", 1000, intake);
        Composer stuck = route().limits(.15, .5, 1)
            .giveUpAfter(org.wpilib.units.Units.Seconds.of(.4)).runOnFailure(recovery);
        Composer next = Composer.startAt(new Pose2d(3, 2, Rotation2d.ZERO))
            .to(3, 4).runBefore(() -> {
                assertTrue(events.contains("recovery+"));
                assertFalse(events.contains("recovery!"));
                events.add("next");
            }).to(3, 6).run(0, 1, event("grab", 1000, intake));
        finish(new Setlist().drive(stuck).drive(next).command());
        assertTrue(events.indexOf("next") < events.indexOf("recovery!"), events.toString());
        assertTrue(events.indexOf("recovery!") < events.indexOf("grab+"), events.toString());
        assertEquals(1, java.util.Collections.frequency(events, "recovery!"));
    }

    @Test void interruptingTheAutoEndsARecoveryFromAnEarlierRoute() {
        Command auto = new Setlist().drive(route().arriveWith(0, event("arrival", 1000, drive))
            .giveUpAfter(org.wpilib.units.Units.Seconds.of(.2))
            .runOnFailure(event("recovery", 1000, intake)))
            .then(event("next", 1000)).finallyDo(() -> events.add("finally")).command();
        scheduler.schedule(auto);
        for (int i = 0; i < 100 && !(events.contains("next+") && events.contains("recovery+")); i++) tick();
        assertTrue(events.contains("next+"));
        assertTrue(events.contains("recovery+"));
        assertFalse(events.contains("recovery!"));
        scheduler.cancel(auto);
        tick();
        assertEquals(1, java.util.Collections.frequency(events, "recovery!"));
        assertEquals(1, java.util.Collections.frequency(events, "finally"));
    }

    @Test void schedulerFreeUpdatesRunV3StepsHooksAndRecovery() {
        Setlist.configure(() -> pose, value -> pose = value, value -> speeds = value);
        var auto = new Setlist().drive(route().runBefore(event("hook", 2, intake))
            .giveUpAfter(org.wpilib.units.Units.Seconds.of(.2))
            .runOnFailure(event("recovery", 3, intake)))
            .then(event("step", 2)).finallyDo(() -> events.add("finally"));
        auto.start();
        for (int i = 0; i < 500 && !auto.isFinished(); i++) {
            Tempo.update();
            now += .02;
        }
        assertTrue(auto.isFinished());
        assertTrue(events.containsAll(List.of("hook+", "hook-", "step+", "step-", "recovery-", "finally")), events.toString());
    }

    @Test void schedulerFreeStopCancelsV3CommandsAndCleansOnce() {
        Setlist.configure(() -> pose, value -> pose = value, value -> speeds = value);
        var auto = new Setlist().then(event("step", 1000, intake))
            .finallyDo(() -> events.add("finally"));
        auto.start();
        for (int i = 0; i < 6; i++) { Tempo.update(); now += .02; }
        Tempo.stop();
        Tempo.stop();
        assertEquals(List.of("step+", "step!", "finally"), events);
        assertTrue(auto.isFinished());
    }

    @Test void aThrowingHookCompletesWithErrorWithoutOnCancel() {
        Command bad = Command.requiring(intake).executing(co -> {
            co.yield();
            throw new IllegalStateException("hook error");
        }).whenCanceled(() -> events.add("canceled")).named("bad hook");
        finish(new Setlist().drive(route().runBefore(bad).finallyDo(() -> events.add("route end")))
            .finallyDo(() -> events.add("auto end")).command());
        assertEquals(List.of("route end", "auto end"), events);
    }

    @Test void aThrowingStepCompletesWithErrorWithoutOnCancel() {
        Command bad = Command.noRequirements(co -> {
            co.yield();
            throw new IllegalStateException("step error");
        }).whenCanceled(() -> events.add("canceled")).named("bad step");
        Command auto = new Setlist().then(bad).finallyDo(() -> events.add("auto end")).command();
        scheduler.schedule(auto);
        assertThrows(IllegalStateException.class, () -> {
            for (int i = 0; i < 10; i++) tick();
        });
        assertEquals(List.of("auto end"), events);
    }

    @Test void mixedGroupsAcceptACoroutineAfterTwoTeamCommands() {
        for (String kind : List.of("sequence", "parallel", "race", "deadline")) {
            Command first = event("first", 2);
            Command second = event("second", 3);
            Object third = Tempo.coroutine((Coroutine co) -> {
                events.add(kind);
                co.yield();
            }, intake);
            Setlist auto = new Setlist();
            switch (kind) {
                case "sequence" -> auto.sequence(first, second, third);
                case "parallel" -> auto.parallel(first, second, third);
                case "race" -> auto.race(first, second, third);
                case "deadline" -> auto.deadline(first, second, third);
            }
            finish(auto.command());
            assertEquals(1, java.util.Collections.frequency(events, kind));
        }
    }

    /** a v3 command whose every question costs the loop 20 us. */
    private static final class SlowV3 implements Command {
        private final AtomicInteger asks;
        private final Set<String> threads;

        SlowV3(AtomicInteger asks, Set<String> threads) {
            this.asks = asks;
            this.threads = threads;
        }

        private void note() {
            threads.add(Thread.currentThread().getName());
            asks.incrementAndGet();
            long end = System.nanoTime() + 20_000L;
            while (System.nanoTime() < end) Thread.onSpinWait();
        }

        @Override public void run(Coroutine coroutine) { }
        @Override public String name() {
            note();
            return "slow";
        }
        @Override public Set<Mechanism> requirements() {
            note();
            return Set.of();
        }
        @Override public int priority() {
            note();
            return Command.DEFAULT_PRIORITY;
        }
    }

    private static void finishCommandReads() throws InterruptedException {
        while (!com.tempo.internal.commands.Lifecycle.readNewInputsOnLoop()) Thread.sleep(16);
        Thread.sleep(16);
    }

    @Test void aCaptureReadsV3CommandsWithinTheBudgetAndOnce() throws Exception {
        com.tempo.internal.Background.loopWaitsForTesting(false);
        try {
            finishCommandReads();
            AtomicInteger asks = new AtomicInteger();
            var one = com.tempo.internal.commands.Lifecycle.from(
                new SlowV3(asks, java.util.concurrent.ConcurrentHashMap.newKeySet()));
            assertTrue(com.tempo.internal.commands.Lifecycle.readNewInputsOnLoop());
            int perCommand = asks.getAndSet(0);
            assertTrue(perCommand > 0, "a read asks the command");
            Thread.sleep(16);
            // its 1 ms at 20 us a question, one command past it, and a loop straddling two windows
            int mostInALoop = 2 * (50 + perCommand);
            var held = new ArrayList<com.tempo.internal.commands.Lifecycle>();
            for (int i = 0; i < 300; i++) {
                held.add(com.tempo.internal.commands.Lifecycle.from(
                    new SlowV3(asks, java.util.concurrent.ConcurrentHashMap.newKeySet())));
            }
            com.tempo.internal.BuildInputs.capture().release();
            int first = asks.getAndSet(0);
            assertTrue(first > 0 && first <= mostInALoop, "one capture asked " + first);
            int total = first;
            boolean done = false;
            for (int loop = 0; loop < 2000 && !done; loop++) {
                Thread.sleep(16);
                done = com.tempo.internal.commands.Lifecycle.readNewInputsOnLoop();
                int asked = asks.getAndSet(0);
                assertTrue(asked <= mostInALoop, "one loop asked " + asked);
                total += asked;
            }
            assertTrue(done, "the reads finished");
            assertEquals(300 * perCommand, total, "each command was read once");
            assertEquals(300, held.size());
            assertNotNull(one);
        } finally {
            com.tempo.internal.Background.loopWaitsForTesting(null);
        }
    }

    @Test void aStartDoesNotWaitOnTheReadBudgetForV3Commands() throws Exception {
        com.tempo.internal.Background.loopWaitsForTesting(false);
        try {
            finishCommandReads();
            AtomicInteger others = new AtomicInteger();
            var held = new ArrayList<com.tempo.internal.commands.Lifecycle>();
            for (int i = 0; i < 400; i++) {
                held.add(com.tempo.internal.commands.Lifecycle.from(
                    new SlowV3(others, java.util.concurrent.ConcurrentHashMap.newKeySet())));
            }
            AtomicInteger own = new AtomicInteger();
            Set<String> ownThreads = java.util.concurrent.ConcurrentHashMap.newKeySet();
            Composer route = Composer.startAt(pose).to(3, 2);
            for (int i = 0; i < 60; i++) route.run(0.5, new SlowV3(own, ownThreads));
            RouteCommand command = new RouteCommand(drive, () -> pose, value -> { }, value -> { },
                () -> com.tempo.internal.ComposerAccess.newRuntime(route));
            try {
                command.initialize(now);
                for (int loop = 0; loop < 5000 && command.startPendingForTesting(); loop++) {
                    Thread.sleep(1);
                    now += 0.02;
                    command.execute();
                }
                assertFalse(command.startPendingForTesting(), "the start never went ahead");
                assertNotNull(command.auto(), "the route started");
                assertTrue(others.get() < 400 * 3, "the start waited: " + others.get());
                assertTrue(own.get() > 0);
                assertEquals(Set.of(Thread.currentThread().getName()), ownThreads);
                assertEquals(400, held.size());
            } finally {
                command.end(true);
            }
        } finally {
            com.tempo.internal.Background.loopWaitsForTesting(null);
        }
    }

    @Test void aFreezeOnTheHelperAsksAV3CommandNothing() throws Exception {
        Set<String> asked = java.util.concurrent.ConcurrentHashMap.newKeySet();
        Set<String> frozeOn = java.util.concurrent.ConcurrentHashMap.newKeySet();
        final class Team implements Command {
            private void note() { asked.add(Thread.currentThread().getName()); }
            @Override public void run(Coroutine coroutine) { }
            @Override public String name() {
                note();
                return "team";
            }
            @Override public Set<Mechanism> requirements() {
                note();
                return Set.of(intake);
            }
            @Override public int priority() {
                note();
                return Command.DEFAULT_PRIORITY;
            }
        }
        com.tempo.internal.AutoRegistry.setDisabledForTesting(() -> true);
        com.tempo.internal.AutoRegistry.setHelpersIdleForTesting(() -> true);
        com.tempo.internal.Background.loopWaitsForTesting(false);
        Composer route = Composer.startAt(pose).to(3, 2)
            .runBefore(new Team())
            .runBefore(new com.tempo.internal.commands.Lifecycle() {
                @Override public Set<Object> getRequirements() {
                    frozeOn.add(Thread.currentThread().getName());
                    return super.getRequirements();
                }
            });
        Setlist auto = Setlist.named("teamV3").drive(route).then(new Team());
        com.tempo.TempoAutos.prePlan(() -> auto);
        for (int loop = 0; loop < 2000
                && !(route.isFrozen() && com.tempo.internal.Background.idle()); loop++) {
            now += 0.02;
            com.tempo.internal.AutoRegistry.tick(false);
            Thread.sleep(1);
        }
        assertTrue(route.isFrozen());
        assertTrue(frozeOn.contains("TempoUrgent"), "the freeze ran on the helper: " + frozeOn);
        assertEquals(Set.of(Thread.currentThread().getName()), asked);
    }
}
