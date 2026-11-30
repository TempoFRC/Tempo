package com.tempo.wpi;

import com.tempo.config.TestConfigs;
import static com.tempo.testcommands.TestCommands.*;

import static com.tempo.TestPoses.wpiPose;



import edu.wpi.first.math.geometry.Pose2d;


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
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Subsystem;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

/**
 * route hooks run as part of their route: their subsystems belong to the auto, a conflict
 * with a concurrent step fails the freeze, and no hook reaches the scheduler, so none can
 * interrupt the auto that runs it. This module has no HAL, so a hook that touched the
 * CommandScheduler would fail these tests outright.
 */
class SetlistHookTest {
    private static final String PACK = """
        [meta]
        name = "Hooks"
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

    @TempDir Path tempDirectory;
    private SetlistHarness harness;
    private final Intake intake = new Intake();

    static final class Intake implements Subsystem {}

    /** a command that records its lifecycle against the harness clock. */
    final class Probe extends Command {
        final List<String> events = new ArrayList<>();
        double startedAt = Double.NaN;
        int executes;
        int finishAfter;
        boolean cancelIncoming;
        boolean disabled;

        Probe(String name, int finishAfter, Subsystem... requirements) {
            this.finishAfter = finishAfter;
            setName(name);
            addRequirements(requirements);
        }
        @Override public void initialize() {
            events.add("initialize");
            executes = 0;
            startedAt = harness.t;
        }
        @Override public void execute() { executes++; }
        @Override public boolean isFinished() { return finishAfter >= 0 && executes >= finishAfter; }
        @Override public InterruptionBehavior getInterruptionBehavior() {
            return cancelIncoming ? InterruptionBehavior.kCancelIncoming
                : InterruptionBehavior.kCancelSelf;
        }
        @Override public void end(boolean interrupted) {
            events.add(interrupted ? "interrupted" : "finished");
        }
        @Override public boolean runsWhenDisabled() { return disabled; }
    }

    private static Subsystem named(String name) {
        return new Subsystem() { @Override public String getName() { return name; } };
    }

    @BeforeEach
    void setUp() throws IOException {
        Path pack = tempDirectory.resolve("pack.toml");
        Files.writeString(pack, PACK);
        Tempo.configureForTesting(TestConfigs.exact(ReplanSettings.defaults(),
            TrajectoryConstraints.defaults(), FollowerGains.defaults(),
            RobotFootprint.circle(0.2)), pack);
        com.tempo.internal.LiveAlliance.sourceForTesting(() -> Alliance.BLUE);
        harness = new SetlistHarness();
    }

    @AfterEach
    void tearDown() {
        harness.close();
        Tempo.resetForTesting();
    }

    private static Composer route() {
        return Composer.startAt(wpiPose(2, 2, 0)).resetOdometry(true);
    }

    @Test
    void hookSubsystemsBelongToTheRouteAndTheAuto() {
        Probe spin = new Probe("spin", -1, intake);
        Composer path = route();
        path.to(new edu.wpi.first.math.geometry.Translation2d(6, 2)).run(0, 1, spin);
        Setlist auto = Setlist.named("owned").drive(path);
        assertTrue(auto.requirementsForTesting().contains(intake));
        assertTrue(auto.requirementsForTesting().contains(harness.drive));
        RouteCommand command = auto.compiledComposersForTesting().get(0);
        assertTrue(command.getRequirements().contains(intake));
        assertTrue(command.getRequirements().contains(harness.drive));
    }

    @Test
    void aHookThatSharesASubsystemWithAConcurrentStepFailsTheFreezeNamingBoth() {
        Probe spin = new Probe("spin", -1, intake);
        Probe stow = new Probe("stow", 1, intake);
        Composer path = route();
        path.to(new edu.wpi.first.math.geometry.Translation2d(6, 2));
        path.to(new edu.wpi.first.math.geometry.Translation2d(6, 4)).run(0, 1, spin);
        Setlist auto = Setlist.named("conflict").parallel(path, stow);
        IllegalArgumentException error =
            assertThrows(IllegalArgumentException.class, auto::freezeForTesting);
        assertEquals("concurrent Setlist steps share a requirement: run command 'spin'"
            + " on the way to waypoint 2 of the route from (2.00, 2.00) and the command"
            + " 'stow' both require"
            + " Intake", error.getMessage());
        assertFalse(path.isFrozen(), "a failed freeze leaves the route authorable");
    }

    @Test
    void aRecoveryIsCheckedAgainstConcurrentStepsToo() {
        Probe recover = new Probe("recover", 1, intake);
        Composer path = route();
        path.to(new edu.wpi.first.math.geometry.Translation2d(6, 2)).runOnFailure(recover);
        Setlist auto = Setlist.named("recovery conflict")
            .deadline(path, new Probe("hold", -1, intake));
        IllegalArgumentException error =
            assertThrows(IllegalArgumentException.class, auto::freezeForTesting);
        assertTrue(error.getMessage().contains("runOnFailure command 'recover' on the way"
            + " to waypoint 1"),
            error.getMessage());
    }

    @Test
    void aHookThatRequiresTheDrivetrainFailsTheFreeze() {
        Composer path = route();
        path.to(new edu.wpi.first.math.geometry.Translation2d(6, 2))
            .runBefore(new Probe("scoot", 1, harness.drive));
        IllegalArgumentException error = assertThrows(IllegalArgumentException.class,
            () -> Setlist.named("drive hook").drive(path).freezeForTesting());
        assertEquals("[Tempo] runBefore command 'scoot' on the way to waypoint 1 of the"
            + " route from (2.00, 2.00)"
            + " requires the drivetrain, which its route already drives", error.getMessage());
        Composer direct = route();
        direct.to(new edu.wpi.first.math.geometry.Translation2d(6, 2))
            .runAfter(new Probe("scoot", 1, harness.drive));
        List<Command> scheduled = new ArrayList<>();
        Setlist.setSchedulerForTesting(body -> scheduled.add(exported(body)));
        assertThrows(IllegalArgumentException.class, direct::schedule);
        assertTrue(scheduled.isEmpty());
    }

    /**
     * a route whose run hook needs the intake, followed by a step that needs it too: a hook
     * scheduled on its own would cancel the auto that requires the intake, so both have to run
     * inside it.
     */
    @Test
    void aRouteHookAndALaterStepOnTheSameSubsystemBothRun() {
        Probe spin = new Probe("spin", -1, intake);
        Probe stow = new Probe("stow", 3, intake);
        Composer path = route();
        path.to(new edu.wpi.first.math.geometry.Translation2d(5, 2)).run(0, 1, spin);
        Setlist auto = Setlist.named("intake then stow").drive(path).then(stow);
        assertDoesNotThrow(auto::freezeForTesting);
        assertTrue(auto.requirementsForTesting().contains(intake));

        Setlist.CompiledRoutes compiled = harness.runSteps(auto, 20.0);
        assertEquals(2, compiled.steps().size());
        assertEquals(List.of("initialize", "interrupted"), spin.events,
            "the run hook lasts until its route ends");
        assertTrue(spin.executes > 10);
        assertEquals(List.of("initialize", "finished"), stow.events);
        assertTrue(stow.startedAt > spin.startedAt);
    }

    @Test
    void runBeforeAndRunAfterBlockTheRoute() {
        Probe before = new Probe("before", 25, intake);
        Probe after = new Probe("after", 25);
        Composer path = route();
        path.to(new edu.wpi.first.math.geometry.Translation2d(4, 2)).runBefore(before)
            .runAfter(after);
        Command command = Setlist.named("blocking").drive(path).command();
        assertTrue(harness.run(command, 20.0));

        assertEquals(List.of("initialize", "finished"), before.events);
        assertEquals(List.of("initialize", "finished"), after.events);
        double beforeEnds = before.startedAt + 25 * SetlistHarness.DT;
        for (SetlistHarness.Tick tick : harness.ticks) {
            if (tick.t() < beforeEnds - 1e-9) {
                assertEquals(2.0, tick.pose().getX(), 1e-6, "the robot moved during runBefore");
            }
        }
        assertTrue(harness.t >= after.startedAt + 25 * SetlistHarness.DT,
            "the route finished before its runAfter");
    }

    @Test
    void runFiresOnItsTrigger() {
        Probe halfway = new Probe("halfway", 1);
        Composer path = route();
        path.to(new edu.wpi.first.math.geometry.Translation2d(6, 2))
            .run(Condition.progress(0.5), halfway);
        Command command = Setlist.named("progress").drive(path).command();
        double[] xAtFire = {Double.NaN};
        assertTrue(harness.run(command, 0, 20.0, () -> {
            if (Double.isNaN(xAtFire[0]) && !halfway.events.isEmpty()) {
                xAtFire[0] = harness.pose().getX();
            }
        }));
        assertEquals(List.of("initialize", "finished"), halfway.events);
        assertEquals(4.0, xAtFire[0], 0.3);
    }

    /**
     * a trigger at 99.5% of a 4 m leg needs the robot within 2 cm, closer than the 5 cm
     * arrival tolerance. An arrival within the tolerance reaches the end of the path, so the
     * trigger fires on arriving, required or not.
     */
    @Test
    void aProgressTriggerFiresOnAnArrivalWithinTolerance() {
        for (boolean required : new boolean[] {false, true}) {
            double[] run = runToTheEnd(required);
            assertFalse(Double.isNaN(run[0]), "required=" + required + ": the trigger never fired");
            assertTrue(run[0] >= 6 - 0.05 - 1e-6,
                "required=" + required + ": fired at x = " + run[0]);
        }
    }

    /** x where the trigger fired (NaN if it never did) and how long the route ran. */
    private double[] runToTheEnd(boolean required) {
        Probe late = new Probe("late", 1);
        Composer path = route();
        Composer leg = path.to(new edu.wpi.first.math.geometry.Translation2d(6, 2))
            .run(Condition.progress(0.995), late);
        leg.giveUpAfter(edu.wpi.first.units.Units.Seconds.of(10));
        harness.place(wpiPose(2, 2, 0));
        Command command = Setlist.named(required ? "held" : "free").drive(path).command();
        double start = harness.t;
        double[] xAtFire = {Double.NaN};
        assertTrue(harness.run(command, 0, 20.0, () -> {
            if (Double.isNaN(xAtFire[0]) && !late.events.isEmpty()) {
                xAtFire[0] = harness.pose().getX();
            }
        }));
        return new double[] {xAtFire[0], harness.t - start};
    }

    /**
     * the auto's steps finish while a recovery runs: the auto ends, releasing the drivetrain,
     * and a tail holding only the recovery's subsystem carries it on without starting it again.
     */
    @Test
    void aRecoveryOutlivesItsRouteInATailThatReleasesTheDrivetrain() {
        Probe spin = new Probe("spin", -1, intake);
        Probe recover = new Probe("recover", 50, intake);
        Composer path = route();
        path.limits(0.15, 0.5, 1.0);
        path.to(new edu.wpi.first.math.geometry.Translation2d(6, 2)).run(0, 1, spin)
            .giveUpAfter(edu.wpi.first.units.Units.Seconds.of(0.4)).runOnFailure(recover);
        Command command = Setlist.named("recovering").drive(path).command();
        assertTrue(harness.run(command, 20.0));
        double autoEnded = harness.t;

        assertEquals(List.of("initialize", "interrupted"), spin.events,
            "the recovery takes the intake from the run hook");
        assertEquals(List.of("initialize"), recover.events, "the recovery is still running");
        assertEquals(1, harness.scheduler.scheduled.size());
        Command tail = harness.scheduler.scheduled.get(0);
        assertEquals(java.util.Set.of(intake), tail.getRequirements(),
            "the tail holds the recovery's subsystem and not the drivetrain");

        harness.runScheduled(5.0);
        assertEquals(List.of("initialize", "finished"), recover.events,
            "the tail carries the recovery on without starting it again");
        assertTrue(recover.executes >= 50);
        assertTrue(harness.t > autoEnded, "the recovery finished after the auto");
    }

    @Test
    void aRecoveryThatNeverEndsLeavesTheDrivetrainFreeWhenTheStepsFinish() {
        Subsystem leds = named("Leds");
        Probe blink = new Probe("blink", -1, leds);
        Composer path = route();
        path.limits(0.15, 0.5, 1.0);
        path.to(new edu.wpi.first.math.geometry.Translation2d(6, 2))
            .giveUpAfter(edu.wpi.first.units.Units.Seconds.of(0.4)).runOnFailure(blink);
        Command command = Setlist.named("blinking").drive(path).command();
        assertTrue(harness.run(command, 20.0), "the auto finished with its steps");
        Command tail = harness.scheduler.scheduled.get(0);
        assertFalse(tail.getRequirements().contains(harness.drive));
        harness.runScheduled(2.0);
        assertTrue(harness.scheduler.isScheduled(tail), "the recovery still runs");
        assertEquals(List.of("initialize"), blink.events);
        harness.scheduler.cancel(tail);
        assertEquals(List.of("initialize", "interrupted"), blink.events);
    }

    /** a route whose two legs both give up, starting {@code first} and then {@code second}. */
    private static Composer twoRecoveries(Command first, Command second) {
        Composer path = route();
        path.limits(0.15, 0.5, 1.0);
        path.to(new edu.wpi.first.math.geometry.Translation2d(6, 2))
            .giveUpAfter(edu.wpi.first.units.Units.Seconds.of(0.4)).runOnFailure(first);
        path.to(new edu.wpi.first.math.geometry.Translation2d(6, 4))
            .giveUpAfter(edu.wpi.first.units.Units.Seconds.of(0.4)).runOnFailure(second);
        return path;
    }

    /**
     * two recoveries still running when the steps finish go on in a tail each, holding only
     * that recovery's subsystems and answering for its name, its interruption behavior and
     * whether it runs disabled.
     */
    @Test
    void eachRecoveryGoesOnInItsOwnTail() {
        Subsystem leds = named("Leds");
        Probe recover = new Probe("recover", -1, intake);
        Probe blink = new Probe("blink", -1, leds);
        blink.cancelIncoming = true;
        blink.disabled = true;
        Command command = Setlist.named("two recoveries")
            .drive(twoRecoveries(recover, blink)).command();
        assertTrue(harness.run(command, 20.0));

        assertEquals(2, harness.scheduler.scheduled.size());
        Command intakeTail = harness.scheduler.scheduled.get(0);
        Command ledsTail = harness.scheduler.scheduled.get(1);
        assertEquals("recover", intakeTail.getName());
        assertEquals(java.util.Set.of(intake), intakeTail.getRequirements());
        assertEquals(Command.InterruptionBehavior.kCancelSelf,
            intakeTail.getInterruptionBehavior());
        assertFalse(intakeTail.runsWhenDisabled());
        assertEquals("blink", ledsTail.getName());
        assertEquals(java.util.Set.of(leds), ledsTail.getRequirements());
        assertEquals(Command.InterruptionBehavior.kCancelIncoming,
            ledsTail.getInterruptionBehavior());
        assertTrue(ledsTail.runsWhenDisabled());
        assertEquals(List.of("initialize"), recover.events);
        assertEquals(List.of("initialize"), blink.events);
    }

    /**
     * after the auto, a driver command on the intake ends the intake's recovery and leaves
     * the other running; an operator command on the subsystem of a recovery that refuses
     * interruption does not start.
     */
    @Test
    void aDriverCommandEndsOnlyTheRecoveryOnItsSubsystem() {
        Subsystem leds = named("Leds");
        Probe recover = new Probe("recover", -1, intake);
        Probe blink = new Probe("blink", -1, leds);
        blink.cancelIncoming = true;
        Command command = Setlist.named("two recoveries")
            .drive(twoRecoveries(recover, blink)).command();
        assertTrue(harness.run(command, 20.0));
        Command ledsTail = harness.scheduler.scheduled.get(1);

        Probe driver = new Probe("driver", -1, intake);
        harness.scheduler.schedule(driver);
        harness.scheduler.loop();
        assertEquals(List.of("initialize", "interrupted"), recover.events);
        assertEquals(List.of("initialize"), driver.events);
        assertEquals(List.of("initialize"), blink.events);
        assertTrue(harness.scheduler.isScheduled(ledsTail));

        Probe operator = new Probe("operator", -1, leds);
        harness.scheduler.schedule(operator);
        harness.scheduler.loop();
        assertEquals(List.of(operator), harness.scheduler.refused);
        assertTrue(operator.events.isEmpty());
        assertEquals(List.of("initialize"), blink.events);
    }

    @Test
    void theAutoCommandCarriesTheSetlistsName() {
        Composer path = route();
        path.to(new edu.wpi.first.math.geometry.Translation2d(4, 2));
        assertEquals("Left two piece", Setlist.named("Left two piece").drive(path).command()
            .getName());
    }

    @Test
    void anAutoInsideALargerCommandRunsItsRecoveriesToTheEnd() {
        Probe recover = new Probe("recover", 50, intake);
        Composer path = route();
        path.limits(0.15, 0.5, 1.0);
        path.to(new edu.wpi.first.math.geometry.Translation2d(6, 2))
            .giveUpAfter(edu.wpi.first.units.Units.Seconds.of(0.4)).runOnFailure(recover);
        Command command = Setlist.named("inside").drive(path).command();
        assertTrue(harness.run(command, 0, 20.0, null, false));
        assertTrue(harness.scheduler.scheduled.isEmpty(), "nothing was handed to the scheduler");
        assertEquals(List.of("initialize", "finished"), recover.events);
    }

    @Test
    void aRecoveryKeepsRunningIntoTheNextRouteUntilAHookNeedsItsSubsystem() {
        Probe recover = new Probe("recover", -1, intake);
        Probe grab = new Probe("grab", -1, intake);
        Composer stuck = route();
        stuck.limits(0.15, 0.5, 1.0);
        stuck.to(new edu.wpi.first.math.geometry.Translation2d(3, 2))
            .giveUpAfter(edu.wpi.first.units.Units.Seconds.of(0.4)).runOnFailure(recover);
        Composer next = Composer.startAt(wpiPose(3, 2, 0));
        next.to(new edu.wpi.first.math.geometry.Translation2d(3, 4));
        next.to(new edu.wpi.first.math.geometry.Translation2d(3, 6)).run(0, 1, grab);
        Setlist auto = Setlist.named("recovery then grab").drive(stuck).drive(next);

        Setlist.CompiledRoutes compiled = harness.runSteps(auto, 20.0);
        assertEquals(List.of("initialize", "interrupted"), recover.events,
            "the second route's hook takes the intake");
        assertTrue(grab.startedAt > harness.ticks.get(harness.routeStart(1)).t(),
            "the recovery ran on into the second route");
        assertEquals(List.of("initialize", "interrupted"), grab.events);
        assertTrue(compiled.run().idle());
    }

    @Test
    void interruptingTheAutoEndsItsHooksAndRecoveries() {
        Probe spin = new Probe("spin", -1, intake);
        Probe recover = new Probe("recover", -1, new Subsystem() {});
        Composer path = route();
        path.limits(0.15, 0.5, 1.0);
        path.to(new edu.wpi.first.math.geometry.Translation2d(3, 2))
            .giveUpAfter(edu.wpi.first.units.Units.Seconds.of(0.3)).runOnFailure(recover);
        path.to(new edu.wpi.first.math.geometry.Translation2d(3, 4)).run(0, 1, spin);
        Command command = Setlist.named("interrupted").drive(path).command();
        assertFalse(harness.run(command, 1.5));
        assertEquals(List.of("initialize", "interrupted"), recover.events);
        assertEquals(List.of("initialize", "interrupted"), spin.events);
    }

    /** a recovery used again later as a step is taken over, not run twice at once. */
    @Test
    void aRecoveryUsedAgainAsAStepIsTakenOverNotRunTwice() {
        Probe recover = new Probe("recover", 30);
        Composer stuck = route();
        stuck.limits(0.15, 0.5, 1.0);
        stuck.to(new edu.wpi.first.math.geometry.Translation2d(3, 2))
            .giveUpAfter(edu.wpi.first.units.Units.Seconds.of(0.3)).runOnFailure(recover);
        Setlist auto = Setlist.named("recover then again").drive(stuck).then(recover);
        Setlist.CompiledRoutes compiled = harness.runSteps(auto, 20.0);
        assertEquals(List.of("initialize", "interrupted", "initialize", "finished"),
            recover.events);
        assertTrue(compiled.run().idle());
    }

    /** a recovery used again later as a hook is taken over, not run twice at once. */
    @Test
    void aRecoveryUsedAgainAsAHookIsTakenOverNotRunTwice() {
        Probe recover = new Probe("recover", -1);
        Composer stuck = route();
        stuck.limits(0.15, 0.5, 1.0);
        stuck.to(new edu.wpi.first.math.geometry.Translation2d(3, 2))
            .giveUpAfter(edu.wpi.first.units.Units.Seconds.of(0.3)).runOnFailure(recover);
        Composer next = Composer.startAt(wpiPose(3, 2, 0));
        next.to(new edu.wpi.first.math.geometry.Translation2d(3, 4)).run(0, 1, recover);
        Setlist auto = Setlist.named("recover then hook").drive(stuck).drive(next);
        harness.runSteps(auto, 20.0);
        assertEquals(List.of("initialize", "interrupted", "initialize", "interrupted"),
            recover.events);
    }

    @Test
    void aRecoveryThatRefusesInterruptionRefusesALaterStep() {
        Probe hold = new Probe("hold", -1, intake);
        hold.cancelIncoming = true;
        Probe stow = new Probe("stow", 1, intake);
        Composer stuck = route();
        stuck.limits(0.15, 0.5, 1.0);
        stuck.to(new edu.wpi.first.math.geometry.Translation2d(3, 2))
            .giveUpAfter(edu.wpi.first.units.Units.Seconds.of(0.3)).runOnFailure(hold);
        Setlist auto = Setlist.named("held").drive(stuck).then(stow);
        String console = captureErr(() -> harness.runSteps(auto, 20.0));
        assertTrue(stow.events.isEmpty(), "the refused step ran: " + stow.events);
        assertEquals(List.of("initialize"), hold.events);
        assertTrue(console.contains(
            "[Tempo] command 'stow' did not start: 'hold' is running and cannot be interrupted"),
            console);
    }

    @Test
    void aHookThatRefusesInterruptionRefusesALaterHook() {
        Probe hold = new Probe("hold", -1, intake);
        hold.cancelIncoming = true;
        Probe grab = new Probe("grab", -1, intake);
        Composer path = route();
        path.to(new edu.wpi.first.math.geometry.Translation2d(4, 2)).run(0.0, hold);
        path.to(new edu.wpi.first.math.geometry.Translation2d(4, 4)).run(0.0, grab);
        Command command = Setlist.named("hooks").drive(path).command();
        String console = captureErr(() -> assertTrue(harness.run(command, 20.0)));
        assertTrue(grab.events.isEmpty(), "the refused hook ran: " + grab.events);
        assertEquals(List.of("initialize", "interrupted"), hold.events);
        assertTrue(console.contains(
            "[Tempo] command 'grab' did not start: 'hold' is running and cannot be interrupted"),
            console);
    }

    @Test
    void aConflictOnSeveralSubsystemsNamesThemInOrder() {
        Subsystem arm = named("Arm");
        Probe both = new Probe("both", -1, intake, arm);
        Probe other = new Probe("other", 1, arm, intake);
        Composer path = route();
        path.to(new edu.wpi.first.math.geometry.Translation2d(6, 2)).run(0, 1, both);
        IllegalArgumentException error = assertThrows(IllegalArgumentException.class,
            () -> Setlist.named("two shared").parallel(path, other)
                .freezeForTesting());
        assertEquals("concurrent Setlist steps share a requirement: run command 'both'"
            + " on the way to waypoint 1 of the route from (2.00, 2.00) and the command"
            + " 'other' both require"
            + " Arm, Intake", error.getMessage());
    }

    /**
     * a command built through the public constructor cannot see its hooks when it is built,
     * so it requires the drivetrain alone and schedules its hooks on their own; one that
     * needs the drivetrain is skipped.
     */
    @Test
    void aHandBuiltRouteCommandSchedulesItsHooks() {
        Probe spin = new Probe("spin", -1, intake);
        Probe scoot = new Probe("scoot", 1, harness.drive);
        Composer path = route();
        path.to(new edu.wpi.first.math.geometry.Translation2d(4, 2)).runBefore(scoot)
            .run(0, 1, spin);
        RouteCommand command = handBuilt(path);
        assertEquals(java.util.Set.of(harness.drive), command.getRequirements());
        String console = captureErr(() -> assertTrue(harness.run(command, 20.0)));
        assertTrue(harness.scheduler.scheduled.contains(spin), "the hook was not scheduled");
        assertEquals(List.of("initialize", "interrupted"), spin.events,
            "a scheduled hook ends with its route");
        assertTrue(scoot.events.isEmpty());
        assertTrue(console.contains("[Tempo] hook command 'scoot' requires Drive, which its"
            + " route command holds; skipped"), console);
    }

    private RouteCommand handBuilt(Composer path) {
        return new RouteCommand(harness.drive,
            () -> harness.pose(),
            reset -> harness.place(reset), harness::command,
            () -> com.tempo.internal.ComposerAccess.newRuntime(path),
            RouteCommand.ResetPolicy.AUTHORED, () -> harness.t, harness.scheduler.neutral());
    }

    /**
     * a hand-built route command in an auto: a hook on a subsystem the auto holds would
     * interrupt the auto, so it is skipped with a line naming the holder.
     */
    @Test
    void aHandBuiltHookOnASubsystemAnotherCommandHoldsIsSkipped() {
        Probe holder = new Probe("Left two piece", -1, intake);
        harness.scheduler.active.add(holder);
        Probe spin = new Probe("spin", -1, intake);
        Composer path = route();
        path.to(new edu.wpi.first.math.geometry.Translation2d(4, 2)).run(0, 1, spin);
        String console = captureErr(() -> assertTrue(harness.run(handBuilt(path), 20.0)));
        assertTrue(spin.events.isEmpty(), "the hook ran: " + spin.events);
        assertFalse(harness.scheduler.scheduled.contains(spin));
        assertTrue(harness.scheduler.isScheduled(holder), "the holder was interrupted");
        assertTrue(console.contains("[Tempo] hook command 'spin' requires Intake, which"
            + " 'Left two piece' holds; skipped"), console);
    }

    @Test
    void aHandBuiltHookMayDisplaceADefaultCommand() {
        Probe idle = new Probe("idle", -1, intake);
        harness.scheduler.startDefault(idle);
        Probe spin = new Probe("spin", -1, intake);
        Composer path = route();
        path.to(new edu.wpi.first.math.geometry.Translation2d(4, 2)).run(0, 1, spin);
        assertTrue(harness.run(handBuilt(path), 20.0));
        assertEquals(List.of("initialize", "interrupted"), idle.events);
        assertEquals(List.of("initialize", "interrupted"), spin.events);
    }

    /**
     * a leg that ends on the same loop its trigger fires ends the route on that loop. The
     * hooks fired on it still start and end with the route: a one-shot hook's action runs,
     * and a long hook is initialized and then interrupted.
     */
    @Test
    void aHookFiredOnAHandBuiltRoutesLastLoopStartsAndEndsWithIt() {
        Probe spin = new Probe("spin", -1, intake);
        boolean[] ran = {false};
        Command once = edu.wpi.first.wpilibj2.command.Commands.runOnce(() -> ran[0] = true);
        Composer path = route();
        path.to(new edu.wpi.first.math.geometry.Translation2d(5, 2))
            .run(Condition.when(() -> harness.ticks.size() >= 3), spin)
            .run(Condition.when(() -> harness.ticks.size() >= 3), once)
            .endWhen(() -> harness.ticks.size() >= 3);
        assertTrue(harness.run(handBuilt(path), 20.0));
        // the leg ends on the trigger's loop; the route then slows the robot, three loops
        // into its start, to rest within its acceleration limit before it ends
        assertTrue(harness.ticks.size() >= 4 && harness.ticks.size() <= 6,
            "the route did not end on the trigger's loop: " + harness.ticks.size());
        assertTrue(ran[0], "the one-shot hook's action never ran");
        assertEquals(List.of("initialize", "interrupted"), spin.events);
        assertTrue(harness.scheduler.active.isEmpty(), "left running: " + harness.scheduler.active);
    }

    /**
     * a race that ends a hand-built route on the loop its hook fires: the hook starts and ends
     * with the route, and nothing is left scheduled.
     */
    @Test
    void aRaceEndingAHandBuiltRouteOnItsHooksLoopLeavesNothingScheduled() {
        Probe spin = new Probe("spin", -1, intake);
        Composer path = route();
        path.to(new edu.wpi.first.math.geometry.Translation2d(5, 2))
            .run(Condition.when(() -> harness.ticks.size() >= 3), spin);
        assertTrue(harness.race(handBuilt(path), () -> harness.ticks.size() >= 3, 20.0));
        assertEquals(4, harness.ticks.size());
        assertEquals(List.of("initialize", "interrupted"), spin.events);
        assertTrue(harness.scheduler.active.isEmpty(), "left running: " + harness.scheduler.active);
    }

    /** a hand-built route's recovery takes over from its own run hook. */
    @Test
    void aHandBuiltRoutesRecoveryTakesOverFromItsHook() {
        Probe spin = new Probe("spin", -1, intake);
        Probe recover = new Probe("recover", 20, intake);
        Composer path = route();
        path.limits(0.15, 0.5, 1.0);
        path.to(new edu.wpi.first.math.geometry.Translation2d(6, 2)).run(0, 1, spin)
            .giveUpAfter(edu.wpi.first.units.Units.Seconds.of(0.4)).runOnFailure(recover);
        String console = captureErr(() -> assertTrue(harness.run(handBuilt(path), 20.0)));
        harness.runScheduled(2.0);
        assertEquals(List.of("initialize", "interrupted"), spin.events);
        assertEquals(List.of("initialize", "finished"), recover.events);
        assertFalse(console.contains("skipped"), console);
    }

    /** a hand-built route's runBefore takes over from an earlier leg's run hook and blocks. */
    @Test
    void aHandBuiltRoutesBlockingHookTakesOverFromItsRunDuring() {
        Probe spin = new Probe("spin", -1, intake);
        Probe stow = new Probe("stow", 25, intake);
        Composer path = route();
        path.to(new edu.wpi.first.math.geometry.Translation2d(4, 2)).run(0, 1, spin);
        path.to(new edu.wpi.first.math.geometry.Translation2d(4, 4)).runBefore(stow);
        double[] stowEnded = {Double.NaN};
        Pose2d[] atStowStart = {null};
        boolean[] movedDuringStow = {false};
        String console = captureErr(() -> assertTrue(harness.run(handBuilt(path), 0, 20.0, () -> {
            if (!stow.events.isEmpty() && atStowStart[0] == null) {
                atStowStart[0] = harness.pose();
            }
            if (atStowStart[0] != null && Double.isNaN(stowEnded[0])) {
                if (stow.events.size() > 1) {
                    stowEnded[0] = harness.t;
                } else if (Math.hypot(harness.pose().getX() - atStowStart[0].getX(),
                        harness.pose().getY() - atStowStart[0].getY()) > 0.02) {
                    movedDuringStow[0] = true;
                }
            }
        })));
        assertEquals(List.of("initialize", "interrupted"), spin.events);
        assertEquals(List.of("initialize", "finished"), stow.events);
        assertFalse(movedDuringStow[0], "the route drove on while its runBefore ran");
        assertFalse(console.contains("skipped"), console);
    }

    /** the same command as a run and then a runAfter runs once, and the route waits on it. */
    @Test
    void aHandBuiltRoutesRunAfterWaitsOnTheSameRunningHook() {
        Probe hold = new Probe("hold", 60, intake);
        Composer path = route();
        path.to(new edu.wpi.first.math.geometry.Translation2d(3, 2)).run(0.0, hold)
            .runAfter(hold);
        double start = harness.t;
        String console = captureErr(() -> assertTrue(harness.run(handBuilt(path), 20.0)));
        assertEquals(List.of("initialize", "finished"), hold.events);
        assertTrue(harness.t >= start + 60 * SetlistHarness.DT,
            "the route ended before the hook it waited on");
        assertFalse(console.contains("skipped"), console);
    }

    /** a hand-built route's hook takes over from a recovery an earlier hand-built route left. */
    @Test
    void aHandBuiltHookTakesOverFromAnEarlierHandBuiltRoutesRecovery() {
        Probe recover = new Probe("recover", -1, intake);
        Probe spin = new Probe("spin", -1, intake);
        Composer stuck = route();
        stuck.limits(0.15, 0.5, 1.0);
        stuck.to(new edu.wpi.first.math.geometry.Translation2d(6, 2))
            .giveUpAfter(edu.wpi.first.units.Units.Seconds.of(0.4)).runOnFailure(recover);
        Composer next = route();
        next.to(new edu.wpi.first.math.geometry.Translation2d(4, 2)).run(0, 1, spin);
        String console = captureErr(() -> {
            assertTrue(harness.run(handBuilt(stuck), 20.0));
            assertEquals(List.of("initialize"), recover.events);
            assertTrue(harness.run(handBuilt(next), 20.0));
        });
        assertEquals(List.of("initialize", "interrupted"), recover.events);
        assertEquals(List.of("initialize", "interrupted"), spin.events);
        assertFalse(console.contains("skipped"), console);
    }

    /**
     * a hook a hand-built route scheduled gives way to later route hooks only while that
     * schedule runs: once it has ended and an operator runs the same command, a later
     * hand-built hook does not take its subsystem.
     */
    @Test
    void aHookRunAgainByAnOperatorIsHeldLikeAnyOtherCommand() {
        Probe spin = new Probe("spin", 5, intake);
        Probe grab = new Probe("grab", -1, intake);
        Composer first = route();
        first.to(new edu.wpi.first.math.geometry.Translation2d(4, 2)).run(0, 1, spin);
        Composer second = route();
        second.to(new edu.wpi.first.math.geometry.Translation2d(4, 2)).run(0, 1, grab);
        String console = captureErr(() -> {
            assertTrue(harness.run(handBuilt(first), 20.0));
            assertEquals(List.of("initialize", "finished"), spin.events);
            spin.finishAfter = -1;
            harness.scheduler.schedule(spin);
            assertTrue(harness.run(handBuilt(second), 20.0));
        });
        assertTrue(grab.events.isEmpty(), "the hook took the operator's subsystem: " + grab.events);
        assertEquals(List.of("initialize", "finished", "initialize"), spin.events);
        assertTrue(console.contains("[Tempo] hook command 'grab' requires Intake, which 'spin'"
            + " holds; skipped"), console);
    }

    /**
     * a command an operator binding started before the route uses it as a runBefore is
     * running already: the route waits on it rather than skipping it.
     */
    @Test
    void aHandBuiltRouteWaitsOnARunBeforeAnOperatorAlreadyStarted() {
        Probe stow = new Probe("stow", 25, intake);
        harness.scheduler.schedule(stow);
        Composer path = route();
        path.to(new edu.wpi.first.math.geometry.Translation2d(4, 2)).runBefore(stow);
        double start = harness.t;
        boolean[] movedDuringStow = {false};
        String console = captureErr(() -> assertTrue(harness.run(handBuilt(path), 0, 20.0, () -> {
            if (stow.events.size() == 1 && Math.hypot(harness.pose().getX() - 2.0,
                    harness.pose().getY() - 2.0) > 0.02) {
                movedDuringStow[0] = true;
            }
        })));
        assertEquals(List.of("initialize", "finished"), stow.events);
        assertFalse(movedDuringStow[0], "the route drove on while its runBefore ran");
        assertTrue(harness.t >= start + 24 * SetlistHarness.DT,
            "the route ended before the runBefore it waited on");
        assertFalse(console.contains("skipped"), console);
    }

    /**
     * two hooks fired on one loop on the same subsystem, the first refusing interruption: the
     * scheduler starts the first and refuses the second, so only the first counts as the
     * route's, and the second, run later by an operator, is held like any other command.
     */
    @Test
    void aHookTheSchedulerRefusedIsNeverTheRoutes() {
        Probe hold = new Probe("hold", -1, intake);
        hold.cancelIncoming = true;
        Probe spin = new Probe("spin", -1, intake);
        Probe grab = new Probe("grab", -1, intake);
        Composer first = route();
        first.to(new edu.wpi.first.math.geometry.Translation2d(4, 2))
            .run(Condition.when(() -> harness.ticks.size() >= 3), hold)
            .run(Condition.when(() -> harness.ticks.size() >= 3), spin);
        boolean[] holdCounted = {false};
        boolean[] spinCounted = {false};
        String console = captureErr(() -> {
            assertTrue(harness.run(handBuilt(first), 0, 20.0, () -> {
                holdCounted[0] |= RouteCommand.scheduledByRouteForTesting(lifecycle(hold));
                spinCounted[0] |= RouteCommand.scheduledByRouteForTesting(lifecycle(spin));
            }));
            assertTrue(harness.scheduler.refused.contains(spin));
            assertTrue(holdCounted[0], "the started hook never counted as the route's");
            assertFalse(spinCounted[0], "the refused hook counted as the route's");
            harness.scheduler.schedule(spin);
            assertFalse(RouteCommand.scheduledByRouteForTesting(lifecycle(spin)));
            Composer second = route();
            second.to(new edu.wpi.first.math.geometry.Translation2d(4, 2)).run(0, 1, grab);
            assertTrue(harness.run(handBuilt(second), 20.0));
        });
        assertEquals(List.of("initialize", "interrupted"), hold.events);
        assertEquals(List.of("initialize"), spin.events);
        assertTrue(grab.events.isEmpty(), "the hook took the operator's subsystem: " + grab.events);
        assertTrue(console.contains("[Tempo] hook command 'grab' requires Intake, which 'spin'"
            + " holds; skipped"), console);
    }

    /**
     * robot code unregisters every subsystem after the route has scheduled a hook, which drops
     * the loop-start marker: a later schedule registers it again, so a hook the scheduler
     * refuses still never counts as the route's.
     */
    @Test
    void aHookTheSchedulerRefusedAfterSubsystemsWereUnregisteredIsNeverTheRoutes() {
        Probe tap = new Probe("tap", 1);
        Probe hold = new Probe("hold", -1, intake);
        hold.cancelIncoming = true;
        Probe spin = new Probe("spin", -1, intake);
        Probe grab = new Probe("grab", -1, intake);
        Composer first = route();
        first.to(new edu.wpi.first.math.geometry.Translation2d(4, 2))
            .run(Condition.when(() -> harness.ticks.size() >= 1), tap)
            .run(Condition.when(() -> harness.ticks.size() >= 3), hold)
            .run(Condition.when(() -> harness.ticks.size() >= 3), spin);
        String console = captureErr(() -> {
            assertTrue(harness.run(handBuilt(first), 0, 20.0, () -> {
                if (harness.ticks.size() == 2) {
                    harness.scheduler.unregisterAllSubsystems();
                }
            }));
            assertEquals(List.of("initialize", "finished"), tap.events);
            assertTrue(harness.scheduler.refused.contains(spin));
            harness.scheduler.schedule(spin);
            assertFalse(RouteCommand.scheduledByRouteForTesting(lifecycle(spin)));
            Composer second = route();
            second.to(new edu.wpi.first.math.geometry.Translation2d(4, 2)).run(0, 1, grab);
            assertTrue(harness.run(handBuilt(second), 20.0));
        });
        assertTrue(grab.events.isEmpty(), "the hook took the operator's subsystem: " + grab.events);
        assertTrue(console.contains("[Tempo] hook command 'grab' requires Intake, which 'spin'"
            + " holds; skipped"), console);
    }

    /**
     * two hand-built routes run side by side: a hook the first schedules on a loop still counts
     * as a route's although the second route ticks after it on that loop, so the second
     * route's hook takes over from it.
     */
    @Test
    void aParallelHandBuiltRoutesHookCountsAsARoutes() {
        Probe spin = new Probe("spin", -1, intake);
        Probe grab = new Probe("grab", -1, intake);
        Composer first = route();
        first.to(new edu.wpi.first.math.geometry.Translation2d(4, 2)).run(0, 1, spin);
        Composer second = route();
        second.to(new edu.wpi.first.math.geometry.Translation2d(4, 2))
            .run(Condition.when(() -> harness.ticks.size() >= 5), grab);
        SetlistHarness.Drive otherDrive = new SetlistHarness.Drive();
        RouteCommand beside = new RouteCommand(otherDrive,
            () -> wpiPose(2, 2, 0), ignored -> {}, ignored -> {},
            () -> com.tempo.internal.ComposerAccess.newRuntime(second),
            RouteCommand.ResetPolicy.AUTHORED, () -> harness.t, harness.scheduler.neutral());
        String console = captureErr(
            () -> assertTrue(harness.parallel(handBuilt(first), beside, 20.0)));
        assertEquals(List.of("initialize", "interrupted"), spin.events);
        assertEquals(List.of("initialize", "interrupted"), grab.events);
        assertFalse(console.contains("skipped"), console);
    }

    private static String captureErr(Runnable body) {
        java.io.PrintStream original = System.err;
        java.io.ByteArrayOutputStream buffer = new java.io.ByteArrayOutputStream();
        System.setErr(new java.io.PrintStream(buffer, true, java.nio.charset.StandardCharsets.UTF_8));
        try {
            body.run();
            // console lines print from the console thread, after the body returns
            com.tempo.internal.TempoConsole.flush();
        } finally {
            System.setErr(original);
        }
        return buffer.toString(java.nio.charset.StandardCharsets.UTF_8);
    }
}
