package com.tempo.wpi;

import com.tempo.config.ModuleConfigs;
import com.tempo.config.PlanningConfigs;
import com.tempo.config.LimitsConfigs;
import com.tempo.config.TestConfigs;
import static com.tempo.TestPoses.wpiPose;
import static com.tempo.testcommands.TestCommands.*;
import static org.junit.jupiter.api.Assertions.assertDoesNotThrow;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.tempo.Alliance;
import com.tempo.Arrival;
import com.tempo.Auto;
import com.tempo.Composer;
import com.tempo.FollowerGains;
import com.tempo.ReplanSettings;
import com.tempo.Tempo;
import com.tempo.TempoAutos;
import com.tempo.TempoCalibration;
import com.tempo.TrajectoryConstraints;
import com.tempo.config.RobotFootprint;
import com.tempo.config.TempoConfig;
import com.tempo.internal.AutoRegistry;
import com.tempo.internal.TempoConsole;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Subsystem;
import java.io.ByteArrayOutputStream;
import java.io.PrintStream;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.Set;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

/**
 * {@code TempoAutos.populate} lists every named auto on a team's own chooser of commands, beside
 * the team's other commands. Listing freezes nothing, each option runs the root the auto's
 * schedule runs, and the chooser's one {@code onChange} listener stays the team's.
 */
class TempoAutosPopulateTest {
    @TempDir Path scratch;
    private SetlistHarness harness;
    private boolean disabled;

    /** the options a two-function populate added, and the selection it reads. */
    private final Map<String, Object> listed = new LinkedHashMap<>();
    private final List<String> added = new ArrayList<>();
    private Object selection;

    private static final class Intake implements Subsystem {}

    /** a command that records how it ran. */
    private static class Probe extends Command {
        final List<String> events = new ArrayList<>();
        final int finishAfter;
        int executes;

        Probe(String name, int finishAfter, Subsystem... requirements) {
            this.finishAfter = finishAfter;
            setName(name);
            addRequirements(requirements);
        }
        @Override public void initialize() {
            events.add("initialize");
            executes = 0;
        }
        @Override public void execute() { executes++; }
        @Override public boolean isFinished() { return finishAfter >= 0 && executes >= finishAfter; }
        @Override public void end(boolean interrupted) {
            events.add(interrupted ? "interrupted" : "finished");
        }
    }

    /** a larger command that holds {@code inner}'s subsystems and its own, and runs it inside. */
    private static final class Holder extends Command {
        final Command inner;

        Holder(Command inner, Subsystem own) {
            this.inner = inner;
            addRequirements(inner.getRequirements());
            addRequirements(own);
        }
        @Override public void initialize() { inner.initialize(); }
        @Override public void execute() { inner.execute(); }
        @Override public boolean isFinished() { return inner.isFinished(); }
        @Override public void end(boolean interrupted) { inner.end(interrupted); }
    }

    @BeforeEach
    void setUp() throws Exception {
        Path pack = scratch.resolve("pack.toml");
        Files.writeString(pack, """
            [meta]
            name = "Populate"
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
        Setlist.ownGroupsForTesting(true);
        AutoRegistry.setDisabledForTesting(() -> disabled);
        AutoRegistry.setHelpersIdleForTesting(() -> true);
    }

    @AfterEach
    void tearDown() {
        harness.close();
        Tempo.resetForTesting();
    }

    private static Composer twoLegs(double y) {
        return Composer.startAt(wpiPose(2, y, 0)).originAlliance(Alliance.BLUE)
            .resetOdometry(true).arrival(Arrival.STOP).to(6.0, y).to(6.0, y + 3.0);
    }

    private static Composer named(String name, double y) {
        return Composer.named(name).startAt(wpiPose(2, y, 0)).originAlliance(Alliance.BLUE)
            .resetOdometry(true).arrival(Arrival.STOP).to(6.0, y);
    }

    private static Auto notACommand() {
        return new Auto() {
            @Override public void schedule() {}
            @Override public void start() {}
            @Override public boolean isFinished() { return true; }
            @Override public void cancel() {}
            @Override public void warmup() {}
        };
    }

    /** fill {@link #listed} through the two-function form. */
    private void populateListed() {
        TempoAutos.populate(this::addListed, this::selection);
    }

    private void addListed(String name, Object option) {
        added.add(name);
        listed.put(name, option);
    }

    @SuppressWarnings("unchecked")
    private <T> T selection() {
        return (T) selection;
    }

    private Command option(String name) {
        Object listedOption = listed.get(name);
        assertNotNull(listedOption, name);
        return exported(listedOption);
    }

    private static Command selected(SendableChooser<Command> chooser) {
        Object picked = chooser.getSelected();
        return exported(picked);
    }

    private void schedulerLoop() {
        harness.scheduler.beginLoop();
        harness.scheduler.loop();
    }

    private static String stderrOf(Runnable run) {
        // a line an earlier test queued prints before this capture begins
        TempoConsole.flush();
        PrintStream real = System.err;
        ByteArrayOutputStream captured = new ByteArrayOutputStream();
        System.setErr(new PrintStream(captured, true, StandardCharsets.UTF_8));
        try {
            run.run();
            TempoConsole.flush();
        } finally {
            System.setErr(real);
        }
        return captured.toString(StandardCharsets.UTF_8);
    }

    private static long autoEndedLines(String console, String auto) {
        return console.lines()
            .filter(line -> line.startsWith("[Tempo] the auto \"" + auto + "\" ended:")).count();
    }

    @Test
    void optionsAreListedInOrderBesideATeamsOwnCommand() {
        Setlist.named("Left").drive(twoLegs(2));
        named("Taxi", 4);
        TempoCalibration.translation();
        TempoAutos.register("Wrapped", notACommand());
        Setlist.named("Right").drive(twoLegs(8));
        SendableChooser<Command> chooser = new SendableChooser<>();
        TempoAutos.populate(chooser);
        ChooserPicks.add(chooser, "Drive forward", new Probe("Drive forward", 1));
        assertEquals(List.of("Left", "Taxi", "Tempo Calibration: Translation", "Right"),
            AutoRegistry.optionsForTesting(chooser));
        ChooserPicks.pick(chooser, "Taxi");
        assertEquals("Taxi", selected(chooser).getName());
        ChooserPicks.pick(chooser, "Drive forward");
        assertEquals("Drive forward", selected(chooser).getName());
    }

    @Test
    void populateFreezesNothingAndARouteStaysEditable() {
        Composer route = Composer.named("Written later").startAt(wpiPose(2, 2, 0))
            .originAlliance(Alliance.BLUE).resetOdometry(true).arrival(Arrival.STOP);
        Setlist setlist = Setlist.named("Left");
        TempoCalibration.Routine routine = TempoCalibration.translation();
        populateListed();
        assertEquals("Written later", option("Written later").getName());
        assertFalse(route.isFrozen());
        assertFalse(setlist.isFrozenForTesting());
        route.to(6.0, 2.0);
        setlist.drive(twoLegs(4));
        routine.space(2.0);
        assertFalse(route.isFrozen());
        assertFalse(setlist.isFrozenForTesting());
    }

    @Test
    void schedulingAnOptionRunsTheAutoAndHoldsTheDrivetrain() {
        Setlist left = Setlist.named("Left").drive(twoLegs(2));
        populateListed();
        Command option = option("Left");
        assertFalse(left.isFrozenForTesting());
        harness.scheduler.schedule(option);
        assertTrue(left.isFrozenForTesting());
        assertEquals(Set.of(harness.drive), option.getRequirements());
        assertSame(option, harness.scheduler.requiring(harness.drive));
        harness.runScheduled(20.0);
        assertFalse(harness.scheduler.isScheduled(option), "the auto finished");
        assertEquals(6.0, harness.pose().getX(), 0.1);
        assertEquals(5.0, harness.pose().getY(), 0.1);
    }

    @Test
    void anOptionRunsTheRootTheAutosScheduleRuns() {
        Setlist left = Setlist.named("Left").drive(twoLegs(2));
        Composer taxi = named("Taxi", 4);
        populateListed();
        Command leftOption = option("Left");
        harness.scheduler.schedule(leftOption);
        assertTrue(Setlist.rootRoutesForTesting(left.rootForTesting(false)).get(0).auto() != null);
        harness.scheduler.cancel(leftOption);
        Command taxiOption = option("Taxi");
        harness.scheduler.schedule(taxiOption);
        Setlist direct = (Setlist) com.tempo.internal.ComposerAccess.directAuto(taxi);
        assertTrue(Setlist.rootRoutesForTesting(direct.rootForTesting(false)).get(0).auto() != null);
        harness.scheduler.cancel(taxiOption);
    }

    @Test
    void anOptionInAGroupThatAlsoRequiresTheDrivetrainRuns() {
        Setlist.named("Left").drive(twoLegs(2));
        populateListed();
        Holder group = new Holder(option("Left"), harness.drive);
        harness.scheduler.schedule(group);
        assertSame(group, harness.scheduler.requiring(harness.drive));
        harness.runScheduled(20.0);
        assertFalse(harness.scheduler.isScheduled(group));
        assertEquals(List.of(group), harness.scheduler.scheduled, "the auto never took over");
        assertEquals(5.0, harness.pose().getY(), 0.1);
    }

    @Test
    void pickingAnOptionPrePlansItAndTheRunAdoptsTheWarmedPlan() throws Exception {
        Setlist left = Setlist.named("Left").drive(twoLegs(2));
        Setlist.named("Right").drive(twoLegs(8));
        SendableChooser<Command> chooser = new SendableChooser<>();
        TempoAutos.populate(chooser);
        disabled = true;
        ChooserPicks.pick(chooser, "Left");
        assertSame(left, TempoAutos.selected());
        assertFalse(((Warmable) selected(chooser)).warmProgress().ready());
        for (int i = 0; i < 500 && !(left.rootMadeForTesting(false)
                && ((Warmable) left.rootForTesting(false)).warmProgress().ready()); i++) {
            schedulerLoop();
            Thread.sleep(2);
        }
        Object root = left.rootForTesting(false);
        assertTrue(((Warmable) root).warmProgress().ready());
        assertTrue(((Warmable) selected(chooser)).warmProgress().ready(),
            "the option reports what pre-planning warmed");
        assertTrue(WarmSelection.pinnedForTesting(lifecycle(root)));
        assertSame(left, AutoRegistry.pinnedForTesting());
        com.tempo.TempoAuto warmed =
            Setlist.rootRoutesForTesting(lifecycle(root)).get(0).warmedAutoForTesting();
        assertNotNull(warmed);

        disabled = false;
        Command option = selected(chooser);
        harness.scheduler.schedule(option);
        try {
            assertSame(warmed, Setlist.rootRoutesForTesting(lifecycle(root)).get(0).auto());
        } finally {
            harness.scheduler.cancel(option);
        }
    }

    @Test
    void aNonTempoPickPlansNothing() {
        Setlist left = Setlist.named("Left").drive(twoLegs(2));
        SendableChooser<Command> chooser = new SendableChooser<>();
        TempoAutos.populate(chooser);
        ChooserPicks.add(chooser, "Drive forward", new Probe("Drive forward", 1));
        disabled = true;
        ChooserPicks.pick(chooser, "Drive forward");
        for (int i = 0; i < 5; i++) schedulerLoop();
        assertNull(TempoAutos.selected());
        assertNull(AutoRegistry.pinnedForTesting());
        assertFalse(left.isFrozenForTesting());
    }

    @Test
    void aPickFollowsWarmWhileDisabled() throws Exception {
        Setlist left = Setlist.named("Left").drive(twoLegs(2));
        SendableChooser<Command> chooser = new SendableChooser<>();
        TempoAutos.populate(chooser);
        Tempo.configureForTesting(new TempoConfig().withModule(new ModuleConfigs().wheelRadius(0.0508).topSpeed(4.5).cof(1.1).motor(edu.wpi.first.math.system.plant.DCMotor.getKrakenX60Foc(1)).ratio(6.75).statorCurrentLimit(60.0).motorCount(1)).withMass(edu.wpi.first.units.Units.Kilograms.of(55)).withModuleOffsets(new Translation2d(0.3, 0.3), new Translation2d(0.3, -0.3), new Translation2d(-0.3, 0.3), new Translation2d(-0.3, -0.3)).withFootprint(RobotFootprint.circle(0.2)).withLimits(LimitsConfigs.of(TrajectoryConstraints.defaults())).withPlanning(new PlanningConfigs().warmWhileDisabled(false)),
            scratch.resolve("pack.toml"));
        disabled = true;
        ChooserPicks.pick(chooser, "Left");
        for (int i = 0; i < 5; i++) schedulerLoop();
        assertSame(left, TempoAutos.selected());
        assertNull(AutoRegistry.pinnedForTesting());
        assertFalse(left.isFrozenForTesting());
    }

    @Test
    void theTeamsOwnOnChangeListenerStillFires() {
        Setlist.named("Left").drive(twoLegs(2));
        SendableChooser<Command> chooser = new SendableChooser<>();
        List<Object> heard = new ArrayList<>();
        ChooserPicks.listen(chooser, heard::add);
        TempoAutos.populate(chooser);
        ChooserPicks.pick(chooser, "Left");
        assertEquals(1, heard.size(), "populate left the team's listener in place");
        assertEquals("Left", exported(heard.get(0)).getName());
    }

    @Test
    void theChoosersOwnDefaultStaysAndCanNameAnAuto() {
        Setlist left = Setlist.named("Left").drive(twoLegs(2));
        Setlist.named("Right").drive(twoLegs(8));
        SendableChooser<Command> chooser = new SendableChooser<>();
        ChooserPicks.setDefault(chooser, "Left", new Probe("Placeholder", 1));
        TempoAutos.populate(chooser);
        assertEquals("Left", selected(chooser).getName());
        assertSame(left, TempoAutos.selected());
        assertEquals(List.of("Left", "Right"), AutoRegistry.optionsForTesting(chooser));
        assertFalse(left.isFrozenForTesting());

        SendableChooser<Command> own = new SendableChooser<>();
        Command doNothing = new Probe("Do nothing", 1);
        ChooserPicks.setDefault(own, "Do nothing", doNothing);
        TempoAutos.populate(own);
        assertSame(doNothing, selected(own));
        assertEquals(null, TempoAutos.selected());
    }

    @Test
    void populatingTheSameChooserTwiceAddsNothingTwice() {
        Setlist.named("Left").drive(twoLegs(2));
        named("Taxi", 4);
        SendableChooser<Command> chooser = new SendableChooser<>();
        TempoAutos.populate(chooser);
        TempoAutos.populate(chooser);
        assertEquals(List.of("Left", "Taxi"), AutoRegistry.optionsForTesting(chooser));

        java.util.function.BiConsumer<String, Object> add = this::addListed;
        java.util.function.Supplier<Object> read = this::selection;
        populateTwoFunctions(add, read);
        populateTwoFunctions(add, read);
        assertEquals(List.of("Left", "Taxi"), added);
    }

    @SuppressWarnings({"unchecked", "rawtypes"})
    private static void populateTwoFunctions(java.util.function.BiConsumer<String, Object> add,
            java.util.function.Supplier<Object> read) {
        TempoAutos.populate((java.util.function.BiConsumer) add, (java.util.function.Supplier) read);
    }

    @Test
    void anAutoRegisteredLaterJoins() {
        Setlist.named("Left").drive(twoLegs(2));
        SendableChooser<Command> chooser = new SendableChooser<>();
        TempoAutos.populate(chooser);
        Setlist later = Setlist.named("Later").drive(twoLegs(8));
        TempoAutos.register("Wrapped", notACommand());
        assertEquals(List.of("Left", "Later"), AutoRegistry.optionsForTesting(chooser));
        assertFalse(later.isFrozenForTesting());
        ChooserPicks.pick(chooser, "Later");
        assertEquals("Later", selected(chooser).getName());
        assertSame(later, TempoAutos.selected());
    }

    @Test
    void aListedNameCountsForAutoRegisterAndRenames() {
        Setlist left = Setlist.named("Left").drive(twoLegs(2));
        populateListed();
        assertEquals(AutoRegistry.AUTO_REGISTER_AFTER_CHOOSER,
            assertThrows(IllegalStateException.class, () -> TempoAutos.autoRegister(false))
                .getMessage());
        assertEquals(AutoRegistry.RENAMED_AFTER_CHOOSER.formatted("Left"),
            assertThrows(IllegalStateException.class, () -> TempoAutos.register("Other", left))
                .getMessage());
    }

    @Test
    void aBadAutoNeverThrowsAndTheNextScheduleTriesAgain() {
        Composer route = Composer.named("Bad").startAt(wpiPose(2, 2, 0))
            .originAlliance(Alliance.BLUE).resetOdometry(true).arrival(Arrival.STOP);
        populateListed();
        Command option = option("Bad");
        String console = stderrOf(() -> {
            assertDoesNotThrow(() -> harness.scheduler.schedule(option));
            assertEquals(Set.of(), option.getRequirements());
            assertNull(harness.scheduler.requiring(harness.drive));
            harness.runScheduled(1.0);
        });
        assertFalse(harness.scheduler.isScheduled(option), "it finished at once");
        assertEquals(1, autoEndedLines(console, "Bad"), console);
        assertEquals(1, harness.writes.size(), "the drivetrain was sent zero once");
        assertEquals(0.0, harness.writes.get(0).speeds().vxMetersPerSecond);

        String again = stderrOf(() -> {
            harness.scheduler.schedule(option);
            harness.runScheduled(1.0);
        });
        assertEquals(0, autoEndedLines(again, "Bad"), "the same failure prints once");

        route.to(6.0, 2.0);
        harness.advance();
        harness.scheduler.schedule(option);
        assertEquals(Set.of(harness.drive), option.getRequirements());
        assertSame(option, harness.scheduler.requiring(harness.drive));
        harness.runScheduled(20.0);
        assertEquals(6.0, harness.pose().getX(), 0.1);
    }

    /**
     * the v2 scheduler releases a command by reading its requirements once more after its end.
     * A failed run held nothing, so that read must answer nothing even if the auto can freeze by
     * then, or the scheduler would take the drivetrain from whoever holds it.
     */
    @Test
    void theReadThatReleasesAFailedRunAnswersNothing() {
        Composer route = Composer.named("Bad").startAt(wpiPose(2, 2, 0))
            .originAlliance(Alliance.BLUE).resetOdometry(true).arrival(Arrival.STOP);
        populateListed();
        Command option = option("Bad");
        harness.scheduler.schedule(option);
        schedulerLoop();
        assertFalse(harness.scheduler.isScheduled(option));
        route.to(6.0, 2.0);
        assertEquals(Set.of(), option.getRequirements());
        harness.advance();
        assertEquals(Set.of(harness.drive), option.getRequirements());
    }

    @Test
    void aGroupMadeWhileTheAutoCouldNotFreezeNeverDrivesWithoutItsSubsystems() {
        Composer route = Composer.named("Bad").startAt(wpiPose(2, 2, 0))
            .originAlliance(Alliance.BLUE).resetOdometry(true).arrival(Arrival.STOP);
        populateListed();
        Holder group = new Holder(option("Bad"), new Intake());
        assertFalse(group.getRequirements().contains(harness.drive));
        route.to(6.0, 2.0);
        harness.advance();
        String console = stderrOf(() -> {
            harness.scheduler.schedule(group);
            harness.runScheduled(1.0);
        });
        assertFalse(harness.scheduler.isScheduled(group));
        assertEquals(1, autoEndedLines(console, "Bad"), console);
        assertTrue(harness.resets.isEmpty(), "the route never started");
        assertTrue(harness.writes.stream().allMatch(
            write -> write.speeds().vxMetersPerSecond == 0.0), "only zero was sent");
    }

    @Test
    void aCalibrationListedBeforeTheDriveIsBoundHoldsItOnceBound() {
        Setlist.resetForTesting();
        Setlist.setClockForTesting(() -> harness.t);
        Setlist.setSchedulerPortForTesting(harness.scheduler.neutral());
        TempoCalibration.Routine routine = TempoCalibration.translation();
        assertDoesNotThrow(this::populateListed);
        Command option = option(routine.name());
        assertEquals(Set.of(), option.getRequirements());
        assertFalse(harness.scheduler.isScheduled(option));

        harness.advance();
        harness.reportSpeeds(null);
        assertEquals(Set.of(harness.drive), option.getRequirements());
    }

    @Test
    void aRecoveryOutlivesAnOptionInATailThatReleasesTheDrivetrain() {
        Intake intake = new Intake();
        Probe recover = new Probe("recover", 50, intake);
        Composer path = Composer.startAt(wpiPose(2, 2, 0)).originAlliance(Alliance.BLUE)
            .resetOdometry(true);
        path.limits(0.15, 0.5, 1.0);
        path.to(6.0, 2.0).giveUpAfter(edu.wpi.first.units.Units.Seconds.of(0.4))
            .runOnFailure(recover);
        Setlist.named("Recovering").drive(path);
        populateListed();
        Command option = option("Recovering");
        harness.scheduler.schedule(option);
        for (int i = 0; i < 1000 && harness.scheduler.isScheduled(option); i++) {
            schedulerLoop();
            harness.advance();
        }
        assertFalse(harness.scheduler.isScheduled(option), "the auto ended with its steps");
        assertEquals(List.of("initialize"), recover.events, "the recovery is still running");
        assertEquals(2, harness.scheduler.scheduled.size());
        Command tail = harness.scheduler.scheduled.get(1);
        assertEquals(Set.of(intake), tail.getRequirements(),
            "the tail holds the recovery's subsystem and not the drivetrain");
        assertNull(harness.scheduler.requiring(harness.drive));
        harness.runScheduled(5.0);
        assertEquals(List.of("initialize", "finished"), recover.events);
    }

    @Test
    void aRecoveryInsideALargerCommandRunsToItsEndThere() {
        Intake intake = new Intake();
        Probe recover = new Probe("recover", 50, intake);
        Composer path = Composer.startAt(wpiPose(2, 2, 0)).originAlliance(Alliance.BLUE)
            .resetOdometry(true);
        path.limits(0.15, 0.5, 1.0);
        path.to(6.0, 2.0).giveUpAfter(edu.wpi.first.units.Units.Seconds.of(0.4))
            .runOnFailure(recover);
        Setlist.named("Recovering").drive(path);
        populateListed();
        Holder group = new Holder(option("Recovering"), new Intake());
        harness.scheduler.schedule(group);
        harness.runScheduled(20.0);
        assertEquals(List.of("initialize", "finished"), recover.events);
        assertEquals(List.of(group), harness.scheduler.scheduled, "no tail was scheduled");
    }

    @Test
    void aCalibrationOptionRunsThroughTheScheduler() {
        TempoCalibration.Routine routine = TempoCalibration.translation();
        populateListed();
        Command option = option(routine.name());
        harness.scheduler.schedule(option);
        assertEquals(Set.of(harness.drive), option.getRequirements());
        routine.result();
        for (int i = 0; i < 20; i++) {
            schedulerLoop();
            harness.advance();
        }
        assertTrue(harness.scheduler.isScheduled(option));
        assertTrue(harness.writes.stream().anyMatch(
            write -> write.speeds().vxMetersPerSecond != 0.0), "the routine drove");
        harness.scheduler.cancel(option);
        assertNotNull(routine.result());
    }

    @Test
    void aCalibrationWhoseRunThrowsEndsWithoutThrowing() {
        Setlist.configure(harness.drive, () -> harness.pose(), reset -> harness.place(reset),
            speeds -> {
                throw new IllegalStateException("the drive output failed");
            });
        TempoCalibration.Routine routine = TempoCalibration.translation();
        populateListed();
        Command option = option(routine.name());
        String console = stderrOf(() -> {
            assertDoesNotThrow(() -> harness.scheduler.schedule(option));
            for (int i = 0; i < 5; i++) {
                assertDoesNotThrow(this::schedulerLoop);
                harness.advance();
            }
        });
        assertFalse(harness.scheduler.isScheduled(option));
        assertEquals(1, autoEndedLines(console, routine.name()), console);
    }

    @Test
    void aDrivetrainBoundWithoutItsSubsystemStartsAnOptionOnWhatUpdateWarmed() throws Exception {
        Setlist.configure(() -> harness.pose(), reset -> harness.place(reset), harness::command);
        Setlist left = Setlist.named("Left").drive(twoLegs(2));
        SendableChooser<Command> chooser = new SendableChooser<>();
        TempoAutos.populate(chooser);
        disabled = true;
        ChooserPicks.pick(chooser, "Left");
        for (int i = 0; i < 500 && !(left.rootMadeForTesting(true)
                && ((Warmable) left.rootForTesting(true)).warmProgress().ready()); i++) {
            Tempo.update();
            Thread.sleep(2);
        }
        Object warmedRoot = left.rootForTesting(true);
        assertTrue(((Warmable) warmedRoot).warmProgress().ready());
        assertTrue(((Warmable) selected(chooser)).warmProgress().ready());
        com.tempo.TempoAuto warmed =
            Setlist.rootRoutesForTesting(lifecycle(warmedRoot)).get(0).warmedAutoForTesting();
        assertNotNull(warmed);

        disabled = false;
        Command option = selected(chooser);
        harness.scheduler.schedule(option);
        try {
            assertSame(warmed, Setlist.rootRoutesForTesting(
                lifecycle(left.rootForTesting(false))).get(0).auto());
        } finally {
            harness.scheduler.cancel(option);
        }
    }

    @Test
    void readingAnOptionsProgressFreezesNothing() {
        Composer route = Composer.named("Written later").startAt(wpiPose(2, 2, 0))
            .originAlliance(Alliance.BLUE).resetOdometry(true).arrival(Arrival.STOP);
        populateListed();
        assertFalse(((Warmable) option("Written later")).warmProgress().ready());
        assertFalse(route.isFrozen());
        route.to(6.0, 2.0);
    }

    @Test
    void warmingAnAutoThatCannotFreezeThrowsNothing() {
        Composer.named("Bad").startAt(wpiPose(2, 2, 0)).originAlliance(Alliance.BLUE)
            .resetOdometry(true).arrival(Arrival.STOP);
        populateListed();
        assertDoesNotThrow(() -> ((Warmable) option("Bad")).warmup());
    }

    @Test
    void anOptionRunsAsAStepOfAnotherSetlist() {
        Setlist.named("Left").drive(twoLegs(2));
        populateListed();
        Setlist outer = new Setlist().then(listed.get("Left"));
        harness.scheduler.schedule(exported(outer.lifecycle()));
        harness.runScheduled(20.0);
        assertEquals(5.0, harness.pose().getY(), 0.1);
    }

    /** an auto of two waits with no subsystems, so nothing but Tempo keeps one root single. */
    private Setlist waits(String name) {
        return Setlist.named(name)
            .then(() -> { events.add("first"); })
            .wait(0.1)
            .then(() -> { events.add("second"); })
            .wait(0.1)
            .then(() -> { events.add("third"); })
            .finallyDo(() -> events.add("finally"));
    }

    private final List<String> events = new ArrayList<>();

    private void scheduledLoops(int loops) {
        for (int i = 0; i < loops; i++) {
            schedulerLoop();
            harness.advance();
        }
    }

    /** a team's sequence: {@code second} starts inside the scheduler's loop. */
    private static final class Sequence extends Command {
        final Command first;
        final Command second;
        private Command current;

        Sequence(Command first, Command second) {
            this.first = first;
            this.second = second;
        }
        @Override public void initialize() {
            current = first;
            first.initialize();
        }
        @Override public void execute() {
            current.execute();
            if (current == first && first.isFinished()) {
                first.end(false);
                current = second;
                second.initialize();
            }
        }
        @Override public boolean isFinished() {
            return current == second && second.isFinished();
        }
        @Override public void end(boolean interrupted) {
            current.end(interrupted);
        }
    }

    @Test
    void schedulingAnAutoEndsItsOptionsRunInsideAGroupAndTheGroupGoesOn() {
        Setlist auto = waits("Waits");
        Setlist.setSchedulerForTesting(body -> harness.scheduler.schedule(exported(body)));
        populateListed();
        Holder group = new Holder(option("Waits"), new Intake());
        harness.scheduler.schedule(group);
        scheduledLoops(2);
        assertEquals(List.of("first"), events);

        auto.schedule();
        assertEquals(List.of("first", "finally"), events.subList(0, 2),
            "the option's run ended as the auto's own began");
        scheduledLoops(1);
        assertFalse(harness.scheduler.isScheduled(group), "the group went on");
        harness.runScheduled(5.0);
        assertEquals(List.of("first", "finally", "first", "second", "third", "finally"), events);
    }

    @Test
    void aSecondChoosersOptionTakesTheRootFromAGroupHoldingTheFirst() {
        waits("Waits");
        populateListed();
        Map<String, Object> second = new LinkedHashMap<>();
        TempoAutos.populate(second::put, this::selection);
        Command other = exported(second.get("Waits"));
        org.junit.jupiter.api.Assertions.assertNotSame(option("Waits"), other);
        Holder group = new Holder(option("Waits"), new Intake());
        harness.scheduler.schedule(group);
        scheduledLoops(2);

        harness.scheduler.schedule(other);
        assertEquals(List.of("first", "finally"), events.subList(0, 2));
        scheduledLoops(1);
        assertFalse(harness.scheduler.isScheduled(group), "the group went on");
        assertTrue(harness.scheduler.isScheduled(other));
        harness.runScheduled(5.0);
        assertEquals(List.of("first", "finally", "first", "second", "third", "finally"), events);
    }

    @Test
    void anOptionReachedInsideTheLoopStartsAfterTheRootsCancelLands() {
        Setlist auto = waits("Waits");
        Setlist.setSchedulerForTesting(body -> harness.scheduler.schedule(exported(body)));
        populateListed();
        Sequence group = new Sequence(new Probe("before", 3), option("Waits"));
        auto.schedule();
        harness.scheduler.schedule(group);
        scheduledLoops(1);
        assertEquals(List.of("first"), events);
        harness.runScheduled(5.0);
        assertFalse(harness.scheduler.isScheduled(group));
        assertEquals(List.of("first", "finally", "first", "second", "third", "finally"), events);
    }

    /**
     * a group reaches its option inside the loop while the scheduler runs the auto's root, so
     * the option waits for that cancel, which has landed when this returns.
     */
    private Sequence groupWaitingForTheRoot(Setlist auto) {
        Setlist.setSchedulerForTesting(body -> harness.scheduler.schedule(exported(body)));
        Sequence group = new Sequence(new Probe("before", 1), option("Waits"));
        auto.schedule();
        harness.scheduler.schedule(group);
        scheduledLoops(1);
        assertEquals(List.of("first", "finally"), events, "the direct run was cancelled");
        assertTrue(harness.scheduler.isScheduled(group), "the option is waiting");
        return group;
    }

    @Test
    void aPendingOptionLeavesTheRootToANewerOption() {
        Setlist auto = waits("Waits");
        populateListed();
        Map<String, Object> second = new LinkedHashMap<>();
        TempoAutos.populate(second::put, this::selection);
        Command other = exported(second.get("Waits"));
        Sequence group = groupWaitingForTheRoot(auto);

        harness.scheduler.schedule(other);
        scheduledLoops(1);
        assertFalse(harness.scheduler.isScheduled(group), "the waiting option gave up");
        assertTrue(harness.scheduler.isScheduled(other), "the newer run kept the root");
        harness.runScheduled(5.0);
        assertEquals(List.of("first", "finally", "first", "second", "third", "finally"), events);
    }

    @Test
    void aPendingOptionLeavesTheRootToANewerSchedule() {
        Setlist auto = waits("Waits");
        populateListed();
        Sequence group = groupWaitingForTheRoot(auto);

        auto.schedule();
        scheduledLoops(1);
        assertFalse(harness.scheduler.isScheduled(group), "the waiting option gave up");
        harness.runScheduled(5.0);
        assertEquals(List.of("first", "finally", "first", "second", "third", "finally"), events);
    }

    @Test
    void aPendingOptionStartsWhenNothingTookTheRoot() {
        Setlist auto = waits("Waits");
        populateListed();
        Sequence group = groupWaitingForTheRoot(auto);
        harness.runScheduled(5.0);
        assertFalse(harness.scheduler.isScheduled(group));
        assertEquals(List.of("first", "finally", "first", "second", "third", "finally"), events);
    }

    /** a calibration on a drivetrain bound with no subsystem: no requirement keeps runs apart. */
    private TempoCalibration.Routine calibrationWithoutASubsystem() {
        Setlist.configure(() -> harness.pose(), reset -> harness.place(reset), harness::command);
        return TempoCalibration.translation();
    }

    /** one loop of both the scheduler and Tempo.update(); how many outputs it commanded. */
    private int outputsInALoop() {
        int before = harness.writes.size();
        schedulerLoop();
        Tempo.update();
        harness.advance();
        return harness.writes.size() - before;
    }

    @Test
    void aSecondChoosersCalibrationOptionEndsTheFirstsRun() {
        TempoCalibration.Routine routine = calibrationWithoutASubsystem();
        populateListed();
        Map<String, Object> second = new LinkedHashMap<>();
        TempoAutos.populate(second::put, this::selection);
        Command first = option(routine.name());
        Command other = exported(second.get(routine.name()));
        harness.scheduler.schedule(first);
        routine.result();
        scheduledLoops(2);

        harness.scheduler.schedule(other);
        assertNotNull(routine.result(), "the first run ended and reported");
        outputsInALoop();
        assertFalse(harness.scheduler.isScheduled(first));
        assertTrue(harness.scheduler.isScheduled(other));
        assertEquals(1, outputsInALoop(), "one run drives");
        harness.scheduler.cancel(other);
        assertTrue(harness.scheduler.active.isEmpty(), "nothing stays scheduled");
    }

    @Test
    void startingACalibrationEndsTheRunAnOptionHolds() {
        TempoCalibration.Routine routine = calibrationWithoutASubsystem();
        populateListed();
        Command option = option(routine.name());
        harness.scheduler.schedule(option);
        routine.result();
        scheduledLoops(2);

        routine.start();
        assertNotNull(routine.result(), "the option's run ended and reported");
        outputsInALoop();
        assertFalse(harness.scheduler.isScheduled(option), "the option finished");
        assertEquals(1, outputsInALoop(), "one run drives");
        routine.cancel();
        assertTrue(routine.isFinished());
        assertTrue(harness.scheduler.active.isEmpty(), "nothing stays scheduled");
    }

    @Test
    void theRoutinesOwnCommandEndsTheRunAnOptionHolds() {
        TempoCalibration.Routine routine = calibrationWithoutASubsystem();
        populateListed();
        Command option = option(routine.name());
        Command own = exported(ChooserPicks.commandOf(routine));
        harness.scheduler.schedule(option);
        routine.result();
        scheduledLoops(2);

        harness.scheduler.schedule(own);
        assertNotNull(routine.result(), "the option's run ended and reported");
        outputsInALoop();
        assertFalse(harness.scheduler.isScheduled(option), "the option finished");
        assertTrue(harness.scheduler.isScheduled(own));
        assertEquals(1, outputsInALoop(), "one run drives");
        harness.scheduler.cancel(own);
        assertTrue(harness.scheduler.active.isEmpty(), "nothing stays scheduled");
    }

    @Test
    void anOptionEndsTheRunACalibrationsStartBegan() {
        TempoCalibration.Routine routine = calibrationWithoutASubsystem();
        populateListed();
        Command option = option(routine.name());
        routine.start();
        routine.result();
        for (int i = 0; i < 2; i++) outputsInALoop();

        harness.scheduler.schedule(option);
        assertNotNull(routine.result(), "the started run ended and reported");
        outputsInALoop();
        assertTrue(routine.isFinished(), "the started run is over");
        assertTrue(harness.scheduler.isScheduled(option));
        assertEquals(1, outputsInALoop(), "one run drives");
        harness.scheduler.cancel(option);
    }

    /**
     * a calibration on a drivetrain with no subsystem whose output runs {@code onOutput} once,
     * at the first output {@code when} accepts, once {@code armed} is set.
     */
    private TempoCalibration.Routine calibrationCallingBack(boolean[] armed,
            java.util.function.Predicate<edu.wpi.first.math.kinematics.ChassisSpeeds> when,
            java.util.function.Consumer<TempoCalibration.Routine> onOutput) {
        TempoCalibration.Routine[] routine = new TempoCalibration.Routine[1];
        Setlist.configure(() -> harness.pose(), reset -> harness.place(reset), speeds -> {
            harness.command(speeds);
            if (armed[0] && when.test(speeds)) {
                armed[0] = false;
                onOutput.accept(routine[0]);
            }
        });
        routine[0] = TempoCalibration.translation();
        return routine[0];
    }

    /** hold the calibration worker until {@code release} counts down. */
    private static void holdCalibrationWorker(java.util.concurrent.CountDownLatch release)
            throws ReflectiveOperationException {
        java.lang.reflect.Field worker = TempoCalibration.class.getDeclaredField("WORKER");
        worker.setAccessible(true);
        ((java.util.concurrent.Executor) worker.get(null)).execute(() -> {
            try {
                release.await(10, java.util.concurrent.TimeUnit.SECONDS);
            } catch (InterruptedException interrupted) {
                Thread.currentThread().interrupt();
            }
        });
    }

    /**
     * the output starts the routine, which ends the run ticking now and hands its calibration
     * to the worker to stop and free. The worker is held, so that calibration is still valid
     * and still names its routine here: a tick that went on to read it would write that name
     * into the new run, which shows on the new run's result.
     */
    @Test
    void anOutputThatStartsTheRoutineLeavesTheEndedRunsCalibrationAlone() throws Exception {
        java.util.concurrent.CountDownLatch release = new java.util.concurrent.CountDownLatch(1);
        try {
            boolean[] armed = {false};
            TempoCalibration.Routine routine = calibrationCallingBack(armed, speeds -> true,
                TempoCalibration.Routine::start);
            populateListed();
            Command option = option(routine.name());
            harness.scheduler.schedule(option);
            routine.result();
            scheduledLoops(3);

            holdCalibrationWorker(release);
            armed[0] = true;
            schedulerLoop();
            assertFalse(armed[0], "the output called back");
            assertFalse(harness.scheduler.isScheduled(option), "the option lost its run");
            release.countDown();
            routine.cancel();
            assertEquals("", routine.result().routine(),
                "the new run ended before its first tick named a routine");
        } finally {
            release.countDown();
        }
    }

    /**
     * a read a tick makes before it reaches the core starts the routine. The worker is held, so
     * the ended run's calibration is still valid: the only output left is the ended run's zero,
     * and a tick that went on would step that calibration and command what it answered.
     */
    private void aReadThatStartsTheRoutineEndsThatTick(String read) throws Exception {
        java.util.concurrent.CountDownLatch release = new java.util.concurrent.CountDownLatch(1);
        try {
            boolean[] armed = {false};
            TempoCalibration.Routine[] routine = new TempoCalibration.Routine[1];
            java.util.function.Consumer<String> reading = source -> {
                if (armed[0] && source.equals(read)) {
                    armed[0] = false;
                    routine[0].start();
                }
            };
            Setlist.configure(() -> {
                reading.accept("pose");
                return harness.pose();
            }, reset -> harness.place(reset), harness::command, () -> {
                reading.accept("speeds");
                return new edu.wpi.first.math.kinematics.ChassisSpeeds();
            });
            routine[0] = TempoCalibration.translation().wheelDistances(() -> {
                reading.accept("wheels");
                return new double[] {0.0, 0.0, 0.0, 0.0};
            });
            populateListed();
            Command option = option(routine[0].name());
            harness.scheduler.schedule(option);
            routine[0].result();
            scheduledLoops(3);

            holdCalibrationWorker(release);
            armed[0] = true;
            int before = harness.writes.size();
            schedulerLoop();
            assertFalse(armed[0], "the read called back");
            assertEquals(1, harness.writes.size() - before, "only the ended run's zero");
            assertEquals(0.0, harness.writes.get(before).speeds().vxMetersPerSecond);
            release.countDown();
            routine[0].cancel();
        } finally {
            release.countDown();
        }
    }

    @Test
    void aPoseReadThatStartsTheRoutineEndsThatTick() throws Exception {
        aReadThatStartsTheRoutineEndsThatTick("pose");
    }

    @Test
    void aSpeedsReadThatStartsTheRoutineEndsThatTick() throws Exception {
        aReadThatStartsTheRoutineEndsThatTick("speeds");
    }

    @Test
    void aWheelReadThatStartsTheRoutineEndsThatTick() throws Exception {
        aReadThatStartsTheRoutineEndsThatTick("wheels");
    }

    @Test
    void aZeroCommandThatStartsTheRoutineDuringAStartRunsItOnce() {
        boolean[] armed = {false};
        TempoCalibration.Routine routine = calibrationCallingBack(armed,
            speeds -> speeds.vxMetersPerSecond == 0.0, TempoCalibration.Routine::start);
        populateListed();
        Command option = option(routine.name());
        harness.scheduler.schedule(option);
        routine.result();
        scheduledLoops(2);

        armed[0] = true;
        routine.start();
        assertFalse(armed[0], "the zero command called back");
        routine.result();
        outputsInALoop();
        assertFalse(harness.scheduler.isScheduled(option));
        assertEquals(1, outputsInALoop(), "one run drives, once a loop");
        routine.cancel();
        assertTrue(routine.isFinished());
    }

    @Test
    void aZeroCommandThatStartsTheRoutineLeavesThatRunToItsStarter() {
        boolean[] armed = {false};
        TempoCalibration.Routine routine = calibrationCallingBack(armed,
            speeds -> speeds.vxMetersPerSecond == 0.0, TempoCalibration.Routine::start);
        populateListed();
        Map<String, Object> second = new LinkedHashMap<>();
        TempoAutos.populate(second::put, this::selection);
        Command first = option(routine.name());
        Command other = exported(second.get(routine.name()));
        harness.scheduler.schedule(first);
        routine.result();
        scheduledLoops(2);

        armed[0] = true;
        harness.scheduler.schedule(other);
        assertFalse(armed[0], "the zero command called back");
        routine.result();
        outputsInALoop();
        assertFalse(harness.scheduler.isScheduled(first));
        assertFalse(harness.scheduler.isScheduled(other), "the newer start kept the run");
        assertFalse(routine.isFinished(), "the run the zero command started goes on");
        assertEquals(1, outputsInALoop(), "one run drives");
        routine.cancel();
    }

    @Test
    void aZeroCommandThatStartsTheRoutineLeavesTheEndedRunsReportItsOwn() {
        List<com.tempo.TempoCalibrationResult> logged = new ArrayList<>();
        com.tempo.logging.TempoLogging.calibration(logged::add).apply();
        try {
            boolean[] armed = {false};
            TempoCalibration.Routine routine = calibrationCallingBack(armed,
                speeds -> speeds.vxMetersPerSecond == 0.0, TempoCalibration.Routine::start);
            populateListed();
            Command option = option(routine.name());
            harness.scheduler.schedule(option);
            routine.result();
            scheduledLoops(3);

            armed[0] = true;
            harness.scheduler.cancel(option);
            assertFalse(armed[0], "the zero command called back");
            routine.result();
            assertEquals(1, logged.size());
            assertEquals("translation", logged.get(0).routine(),
                "the ended run's result names the routine it was running");
            routine.cancel();
        } finally {
            com.tempo.logging.TempoLogging.off();
        }
    }

    /** a drivetrain bound with no subsystem: no requirement keeps start() from the scheduler. */
    private void withoutASubsystem() {
        Setlist.configure(() -> harness.pose(), reset -> harness.place(reset), harness::command);
        Setlist.setSchedulerForTesting(body -> harness.scheduler.schedule(exported(body)));
    }

    private void oneRunDrives() {
        outputsInALoop();
        assertEquals(1, outputsInALoop(), "one run drives");
        assertEquals(1, outputsInALoop(), "one run drives");
    }

    private void startingEndsTheOptionsRun(Auto auto, String name) {
        populateListed();
        Command option = option(name);
        harness.scheduler.schedule(option);
        scheduledLoops(3);
        auto.start();
        assertFalse(harness.scheduler.isScheduled(option), "the option's run ended");
        oneRunDrives();
        Tempo.stop();
    }

    private void anOptionEndsTheStartedRun(Auto auto, String name) {
        populateListed();
        Command option = option(name);
        auto.start();
        for (int i = 0; i < 3; i++) outputsInALoop();
        harness.scheduler.schedule(option);
        assertTrue(auto.isFinished(), "the started run ended");
        assertTrue(harness.scheduler.isScheduled(option));
        oneRunDrives();
        harness.scheduler.cancel(option);
    }

    @Test
    void startingASetlistEndsTheRunItsOptionHolds() {
        withoutASubsystem();
        startingEndsTheOptionsRun(Setlist.named("Left").drive(twoLegs(2)), "Left");
    }

    @Test
    void startingARouteEndsTheRunItsOptionHolds() {
        withoutASubsystem();
        startingEndsTheOptionsRun(named("Taxi", 4), "Taxi");
    }

    @Test
    void anOptionEndsTheRunItsSetlistsStartBegan() {
        withoutASubsystem();
        anOptionEndsTheStartedRun(Setlist.named("Left").drive(twoLegs(2)), "Left");
    }

    @Test
    void anOptionEndsTheRunItsRoutesStartBegan() {
        withoutASubsystem();
        anOptionEndsTheStartedRun(named("Taxi", 4), "Taxi");
    }

    @Test
    void startingAnAutoWithNoDriveEndsTheRunItsOptionHolds() {
        withoutASubsystem();
        Setlist auto = waits("Waits");
        populateListed();
        Command option = option("Waits");
        harness.scheduler.schedule(option);
        scheduledLoops(2);
        auto.start();
        assertFalse(harness.scheduler.isScheduled(option));
        for (int i = 0; i < 40; i++) outputsInALoop();
        assertEquals(List.of("first", "finally", "first", "second", "third", "finally"), events);
    }

    @Test
    void startingAnAutoFinishesItsOptionInsideAGroup() {
        withoutASubsystem();
        Setlist auto = Setlist.named("Left").drive(twoLegs(2));
        populateListed();
        Holder group = new Holder(option("Left"), new Intake());
        harness.scheduler.schedule(group);
        scheduledLoops(3);
        auto.start();
        oneRunDrives();
        assertFalse(harness.scheduler.isScheduled(group), "the group went on");
        Tempo.stop();
    }

    /** a command made by hand can be a step of another auto or a teleop binding. */
    @Test
    void aStartLeavesACommandMadeByHandRunning() {
        withoutASubsystem();
        Setlist auto = Setlist.named("Left").drive(twoLegs(2));
        Holder group = new Holder(exported(auto.command()), new Intake());
        harness.scheduler.schedule(group);
        scheduledLoops(3);
        auto.start();
        outputsInALoop();
        assertTrue(harness.scheduler.isScheduled(group), "the hand-made command runs on");
        assertFalse(auto.isFinished());
        Tempo.stop();
        harness.scheduler.cancel(group);
    }

    private void begin(String way, Auto auto, String name, Map<String, Object> options) {
        switch (way) {
            case "start" -> auto.start();
            case "schedule" -> auto.schedule();
            default -> harness.scheduler.schedule(exported(options.get(name)));
        }
    }

    private void endEveryRun() {
        Tempo.stop();
        for (Command running : List.copyOf(harness.scheduler.active)) {
            harness.scheduler.cancel(running);
        }
        harness.advance();
    }

    /** every ordering of option, schedule() and start() on two autos: the later run drives. */
    @Test
    void theRunStartedLastKeepsTheDrivetrainAcrossTwoAutos() {
        withoutASubsystem();
        Setlist first = Setlist.named("First").drive(twoLegs(2));
        Composer second = named("Second", 8);
        populateListed();
        List<String> ways = List.of("option", "schedule", "start");
        for (String earlier : ways) {
            for (String later : ways) {
                String order = earlier + " then " + later;
                begin(earlier, first, "First", listed);
                scheduledLoopsBoth(2);
                begin(later, second, "Second", listed);
                outputsInALoop();
                assertEquals(1, outputsInALoop(), order);
                assertEquals(1, outputsInALoop(), order);
                assertEquals(8.0, harness.pose().getY(), 0.2, order + ": the later auto drives");
                endEveryRun();

                begin(earlier, second, "Second", listed);
                scheduledLoopsBoth(2);
                begin(later, first, "First", listed);
                outputsInALoop();
                assertEquals(1, outputsInALoop(), order + ", swapped");
                assertEquals(2.0, harness.pose().getY(), 0.2, order + ": the later auto drives");
                endEveryRun();
            }
        }
    }

    private void scheduledLoopsBoth(int loops) {
        for (int i = 0; i < loops; i++) outputsInALoop();
    }

    /** an auto with no route keeps running beside one that drives, in either order. */
    @Test
    void anAutoWithNoRouteRunsBesideOneThatDrives() {
        withoutASubsystem();
        waits("Waits");
        Setlist driver = Setlist.named("Driver").drive(twoLegs(2));
        populateListed();
        Command quiet = option("Waits");
        for (String way : List.of("option", "schedule", "start")) {
            harness.scheduler.schedule(quiet);
            begin(way, driver, "Driver", listed);
            outputsInALoop();
            assertTrue(harness.scheduler.isScheduled(quiet), way + " ended an auto with no route");
            harness.scheduler.cancel(quiet);
            endEveryRun();

            begin(way, driver, "Driver", listed);
            scheduledLoopsBoth(2);
            harness.scheduler.schedule(quiet);
            assertEquals(1, outputsInALoop(), way + ": the driving run went on");
            assertTrue(harness.scheduler.isScheduled(quiet));
            endEveryRun();
            events.clear();
        }
    }

    @Test
    void aCalibrationCommandInAGroupLeavesADifferentDrivingAuto() {
        TempoCalibration.Routine routine = calibrationWithoutASubsystem();
        Setlist.setSchedulerForTesting(body -> harness.scheduler.schedule(exported(body)));
        Setlist.named("Left").drive(twoLegs(2));
        populateListed();
        Command option = option("Left");
        harness.scheduler.schedule(option);
        scheduledLoops(3);
        Holder group = new Holder(ownCommand(routine), new Intake());
        harness.scheduler.schedule(group);
        routine.result();
        outputsInALoop();
        assertTrue(harness.scheduler.isScheduled(option), "the auto already driving goes on");
        endEveryRun();
    }

    @Test
    void aCalibrationCommandTheSchedulerRunsAloneTakesTheDrivetrain() {
        TempoCalibration.Routine routine = calibrationWithoutASubsystem();
        Setlist.setSchedulerForTesting(body -> harness.scheduler.schedule(exported(body)));
        Setlist.named("Left").drive(twoLegs(2));
        populateListed();
        Command option = option("Left");
        harness.scheduler.schedule(option);
        scheduledLoops(3);
        Command own = ownCommand(routine);
        harness.scheduler.schedule(own);
        routine.result();
        assertFalse(harness.scheduler.isScheduled(option), "the later run keeps the drivetrain");
        oneRunDrives();
        harness.scheduler.cancel(own);
    }

    @Test
    void schedulingAnAutoEndsTheRunItsStartBegan() {
        withoutASubsystem();
        Setlist auto = Setlist.named("Left").drive(twoLegs(2));
        auto.start();
        for (int i = 0; i < 3; i++) outputsInALoop();
        auto.schedule();
        oneRunDrives();
        auto.cancel();
    }

    @Test
    void startingAnAutoEndsTheRunItsScheduleBegan() {
        withoutASubsystem();
        Setlist auto = Setlist.named("Left").drive(twoLegs(2));
        auto.schedule();
        scheduledLoops(3);
        auto.start();
        oneRunDrives();
        assertTrue(harness.scheduler.active.isEmpty(), "nothing stays scheduled");
        Tempo.stop();
    }

    @Test
    void aPendingOptionLeavesTheRootToAStart() {
        Setlist auto = waits("Waits");
        withoutASubsystem();
        populateListed();
        Sequence group = groupWaitingForTheRoot(auto);
        auto.start();
        for (int i = 0; i < 40; i++) outputsInALoop();
        assertFalse(harness.scheduler.isScheduled(group), "the waiting option gave up");
        assertEquals(List.of("first", "finally", "first", "second", "third", "finally"), events);
    }

    @Test
    void startingAnotherAutoEndsAnOptionsRun() {
        withoutASubsystem();
        Setlist.named("Left").drive(twoLegs(2));
        Setlist other = Setlist.named("Right").drive(twoLegs(8));
        populateListed();
        Command option = option("Left");
        harness.scheduler.schedule(option);
        scheduledLoops(3);
        other.start();
        assertFalse(harness.scheduler.isScheduled(option));
        oneRunDrives();
        Tempo.stop();
    }

    @Test
    void anOptionEndsAnotherAutosStartedRun() {
        withoutASubsystem();
        Setlist.named("Left").drive(twoLegs(2));
        Setlist other = Setlist.named("Right").drive(twoLegs(8));
        populateListed();
        other.start();
        for (int i = 0; i < 3; i++) outputsInALoop();
        Command option = option("Left");
        harness.scheduler.schedule(option);
        assertTrue(other.isFinished());
        oneRunDrives();
        harness.scheduler.cancel(option);
    }

    @Test
    void anOptionAsAStepOfAStartedSetlistLeavesThatSetlistRunning() {
        withoutASubsystem();
        Setlist.named("Left").drive(twoLegs(2));
        populateListed();
        Setlist outer = new Setlist().then(listed.get("Left"));
        outer.start();
        for (int i = 0; i < 2000 && !outer.isFinished(); i++) outputsInALoop();
        assertTrue(outer.isFinished());
        assertEquals(5.0, harness.pose().getY(), 0.1, "the step drove the route to its end");
    }

    @Test
    void aCommandThatDoesNotDriveRunsBesideAStartedAuto() {
        withoutASubsystem();
        Setlist auto = Setlist.named("Left").drive(twoLegs(2));
        Setlist piece = waits("Waits");
        populateListed();
        auto.start();
        for (int i = 0; i < 3; i++) outputsInALoop();
        harness.scheduler.schedule(option("Waits"));
        assertFalse(auto.isFinished(), "a command with no drive leaves the auto running");
        for (int i = 0; i < 40; i++) outputsInALoop();
        assertEquals(List.of("first", "second", "third", "finally"), events);
        assertFalse(auto.isFinished());
        Tempo.stop();
    }

    @Test
    void aStepThatStartsItsOwnAutoInsideAGroupEndsThatRunOnce() {
        withoutASubsystem();
        Setlist[] self = new Setlist[1];
        boolean[] fired = {false};
        self[0] = Setlist.named("Self")
            .then(() -> { events.add("one"); })
            .then(new Probe("step", 1) {
                @Override public void execute() {
                    super.execute();
                    TempoAutosPopulateTest.this.events.add("step");
                    if (!fired[0]) {
                        fired[0] = true;
                        self[0].start();
                    }
                }
            })
            .wait(0.1)
            .then(() -> { events.add("two"); })
            .finallyDo(() -> events.add("finally"));
        populateListed();
        Holder group = new Holder(option("Self"), new Intake());
        harness.scheduler.schedule(group);
        for (int i = 0; i < 40; i++) outputsInALoop();
        assertFalse(harness.scheduler.isScheduled(group), "the group went on");
        assertEquals(List.of("one", "step", "finally", "one", "step", "two", "finally"), events);
    }

    @Test
    void aCalibrationStartEndsAnOptionsDrivingRun() {
        TempoCalibration.Routine routine = calibrationWithoutASubsystem();
        Setlist.setSchedulerForTesting(body -> harness.scheduler.schedule(exported(body)));
        Setlist.named("Left").drive(twoLegs(2));
        populateListed();
        Command option = option("Left");
        harness.scheduler.schedule(option);
        scheduledLoops(3);
        routine.start();
        routine.result();
        assertFalse(harness.scheduler.isScheduled(option), "the route's run ended");
        oneRunDrives();
        routine.cancel();
    }

    @Test
    void aCalibrationOptionEndsAStartedRoute() {
        TempoCalibration.Routine routine = calibrationWithoutASubsystem();
        Setlist auto = Setlist.named("Left").drive(twoLegs(2));
        populateListed();
        auto.start();
        for (int i = 0; i < 3; i++) outputsInALoop();
        Command option = option(routine.name());
        harness.scheduler.schedule(option);
        routine.result();
        assertTrue(auto.isFinished(), "the route's run ended");
        oneRunDrives();
        harness.scheduler.cancel(option);
    }

    @Test
    void aRouteOptionEndsARunningCalibration() {
        TempoCalibration.Routine routine = calibrationWithoutASubsystem();
        Setlist.named("Left").drive(twoLegs(2));
        populateListed();
        Command calibrating = option(routine.name());
        harness.scheduler.schedule(calibrating);
        routine.result();
        scheduledLoops(2);
        Command option = option("Left");
        harness.scheduler.schedule(option);
        assertNotNull(routine.result(), "the calibration ended and reported");
        outputsInALoop();
        assertFalse(harness.scheduler.isScheduled(calibrating), "nothing stays scheduled");
        assertEquals(1, outputsInALoop(), "one run drives");
        harness.scheduler.cancel(option);
    }

    @Test
    void aCalibrationAsAStepLeavesTheSetlistAroundItRunning() {
        TempoCalibration.Routine routine = calibrationWithoutASubsystem();
        Setlist outer = new Setlist().then(ChooserPicks.commandOf(routine));
        outer.start();
        routine.result();
        for (int i = 0; i < 5; i++) outputsInALoop();
        assertFalse(outer.isFinished(), "the step's calibration runs inside its Setlist");
        assertEquals(1, outputsInALoop(), "one run drives");
        Tempo.stop();
    }

    private Command ownCommand(TempoCalibration.Routine routine) {
        return exported(ChooserPicks.commandOf(routine));
    }

    /** a run that lost the calibration has ended and reported, and the survivor drives alone. */
    private void calibrationHasOneRun(TempoCalibration.Routine routine, Command lost) {
        assertNotNull(routine.result(), "the replaced run ended and reported");
        outputsInALoop();
        assertFalse(harness.scheduler.isScheduled(lost), "nothing stays scheduled");
        assertEquals(1, outputsInALoop(), "one run drives");
    }

    @Test
    void aCalibrationsCommandInAGroupLosesItsRunToAStart() {
        TempoCalibration.Routine routine = calibrationWithoutASubsystem();
        Holder group = new Holder(ownCommand(routine), new Intake());
        harness.scheduler.schedule(group);
        routine.result();
        scheduledLoops(2);
        routine.start();
        calibrationHasOneRun(routine, group);
        routine.cancel();
        assertTrue(routine.isFinished());
    }

    @Test
    void aCalibrationsStartLosesItsRunToItsCommandInAGroup() {
        TempoCalibration.Routine routine = calibrationWithoutASubsystem();
        routine.start();
        routine.result();
        for (int i = 0; i < 2; i++) outputsInALoop();
        Holder group = new Holder(ownCommand(routine), new Intake());
        harness.scheduler.schedule(group);
        assertNotNull(routine.result(), "the started run ended and reported");
        outputsInALoop();
        assertTrue(routine.isFinished(), "the started run is over");
        assertEquals(1, outputsInALoop(), "one run drives");
        harness.scheduler.cancel(group);
    }

    @Test
    void aCalibrationsCommandInAGroupLosesItsRunToAnOption() {
        TempoCalibration.Routine routine = calibrationWithoutASubsystem();
        populateListed();
        Command option = option(routine.name());
        Holder group = new Holder(ownCommand(routine), new Intake());
        harness.scheduler.schedule(group);
        routine.result();
        scheduledLoops(2);
        harness.scheduler.schedule(option);
        calibrationHasOneRun(routine, group);
        harness.scheduler.cancel(option);
        assertTrue(harness.scheduler.active.isEmpty(), "nothing stays scheduled");
    }

    @Test
    void anOptionLosesItsCalibrationRunToItsCommandInAGroup() {
        TempoCalibration.Routine routine = calibrationWithoutASubsystem();
        populateListed();
        Command option = option(routine.name());
        harness.scheduler.schedule(option);
        routine.result();
        scheduledLoops(2);
        Holder group = new Holder(ownCommand(routine), new Intake());
        harness.scheduler.schedule(group);
        calibrationHasOneRun(routine, option);
        harness.scheduler.cancel(group);
        assertTrue(harness.scheduler.active.isEmpty(), "nothing stays scheduled");
    }

    @Test
    void aCalibrationsCommandLosesItsRunToAStartAndTakesItBack() {
        TempoCalibration.Routine routine = calibrationWithoutASubsystem();
        Command own = ownCommand(routine);
        harness.scheduler.schedule(own);
        routine.result();
        scheduledLoops(2);
        routine.start();
        calibrationHasOneRun(routine, own);
        harness.scheduler.schedule(own);
        routine.result();
        outputsInALoop();
        assertTrue(routine.isFinished(), "the started run is over");
        assertEquals(1, outputsInALoop(), "one run drives");
        harness.scheduler.cancel(own);
    }

    @Test
    void schedulingAnAutoFromInsideTheLoopNeverRunsItsOptionsRootTwice() {
        Setlist auto = waits("Waits");
        Setlist.setSchedulerForTesting(body -> harness.scheduler.schedule(exported(body)));
        populateListed();
        Command option = option("Waits");
        harness.scheduler.schedule(option);
        scheduledLoops(2);
        Command trigger = new Probe("trigger", 1) {
            @Override public void execute() {
                super.execute();
                auto.schedule();
            }
        };
        harness.scheduler.schedule(trigger);
        scheduledLoops(1);
        assertFalse(harness.scheduler.isScheduled(option));
        harness.runScheduled(5.0);
        assertEquals(List.of("first", "finally", "first", "second", "third", "finally"), events);
    }

    @Test
    void aCalibrationWhoseOutputThrowsAsItIsCancelledThrowsNothing() {
        boolean[] failing = {false};
        Setlist.configure(harness.drive, () -> harness.pose(), reset -> harness.place(reset),
            speeds -> {
                if (failing[0]) throw new IllegalStateException("the drive output failed");
            });
        TempoCalibration.Routine routine = TempoCalibration.translation();
        populateListed();
        Command option = option(routine.name());
        harness.scheduler.schedule(option);
        routine.result();
        scheduledLoops(3);
        failing[0] = true;
        String console = stderrOf(
            () -> assertDoesNotThrow(() -> harness.scheduler.cancel(option)));
        assertFalse(harness.scheduler.isScheduled(option));
        assertEquals(1, autoEndedLines(console, routine.name()), console);
        failing[0] = false;
        harness.scheduler.schedule(option);
        assertTrue(harness.scheduler.isScheduled(option), "the routine can run again");
        harness.scheduler.cancel(option);
    }

    @Test
    void aRepeatKeepsTheChoosersDefaultAndDuplicatesNothing() {
        Setlist.named("First").drive(twoLegs(2));
        Setlist.named("Second").drive(twoLegs(8));
        SendableChooser<Command> chooser = new SendableChooser<>();
        ChooserPicks.setDefault(chooser, "Second", new Probe("Placeholder", 1));
        TempoAutos.populate(chooser);
        assertEquals(List.of("First", "Second"), AutoRegistry.optionsForTesting(chooser));
        assertEquals("Second", selected(chooser).getName());
        var published = ChooserPicks.published(chooser);
        TempoAutos.populate(chooser);
        assertEquals(published, ChooserPicks.published(chooser));
        assertEquals(List.of("First", "Second"), AutoRegistry.optionsForTesting(chooser));
        assertEquals("Second", selected(chooser).getName());
    }

    @Test
    void schedulingTheAutoEndsARunThroughItsOption() {
        Setlist left = Setlist.named("Left").drive(twoLegs(2));
        populateListed();
        Command option = option("Left");
        Setlist.setSchedulerForTesting(body -> harness.scheduler.schedule(exported(body)));
        harness.scheduler.schedule(option);
        left.schedule();
        try {
            assertFalse(harness.scheduler.isScheduled(option));
            assertTrue(harness.scheduler.isScheduled(exported(left.rootForTesting(false))));
        } finally {
            left.cancel();
        }
    }
}
