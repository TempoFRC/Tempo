package com.tempo.wpi;

import com.tempo.config.TestConfigs;
import static com.tempo.testcommands.TestCommands.*;

import static com.tempo.TestPoses.wpiPose;

import edu.wpi.first.math.geometry.Rotation2d;

import edu.wpi.first.math.geometry.Pose2d;

import static edu.wpi.first.units.Units.Seconds;
import static org.junit.jupiter.api.Assertions.*;

import com.tempo.Composer;
import com.tempo.FollowerGains;
import com.tempo.internal.Point2d;
import com.tempo.ReplanSettings;
import com.tempo.Tempo;
import com.tempo.TrajectoryConstraints;
import com.tempo.config.RobotFootprint;
import com.tempo.config.TempoConfig;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.Subsystem;
import java.lang.reflect.Field;
import java.util.ArrayList;
import java.util.List;
import java.util.Set;
import java.util.concurrent.atomic.AtomicReference;
import java.util.function.Supplier;
import java.nio.file.Files;
import java.nio.file.Path;
import java.io.IOException;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/** contract for the typed deterministic Setlist grammar. */
class SetlistTest {
    private static final String PACK = """
        [meta]
        name = "SetlistTest"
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
    private final Subsystem drive = new Subsystem() {};

    @BeforeEach
    void setUp() throws IOException {
        configureTempoForTesting();
        Setlist.resetForTesting();
        Setlist.configure(drive, Pose2d::new, p -> {}, s -> {});
    }

    @AfterEach
    void tearDown() {
        Setlist.resetForTesting();
        Tempo.resetForTesting();
    }

    static void configureTempoForTesting() throws IOException {
        Path pack = Files.createTempFile("setlist-test-", ".toml");
        Files.writeString(pack, PACK);
        Tempo.configureForTesting(TestConfigs.exact(ReplanSettings.defaults(),
            TrajectoryConstraints.defaults(), FollowerGains.defaults(),
            RobotFootprint.circle(0.2)), pack);
    }

    @Test
    void blankNamesAreRejected() {
        for (String name : List.of("", "   ", "\t", "\n")) {
            assertThrows(IllegalArgumentException.class, () -> Setlist.named(name));
        }
    }

    /**
     * Composer.command() builds an ordinary Command with no global registration, so
     * repeated calls hand back independent commands with nothing to collide with at
     * robotInit.
     */
    @Test
    void routeCommandsAreRepeatable() {
        Composer route = Composer.startAt(wpiPose(0, 0, 0))
            .to(new edu.wpi.first.math.geometry.Translation2d(1, 0));
        assertNotNull(route.command());
        assertNotNull(route.command());
    }

    @Test
    void failedFreezeLeavesGraphsAuthorable() {
        Composer validChild = Composer.startAt(wpiPose(0, 0, 0))
            .to(new edu.wpi.first.math.geometry.Translation2d(1, 0));
        Setlist valid = Setlist.named("valid-before-invalid").drive(validChild);
        Setlist invalid = Setlist.named("invalid-later");

        assertThrows(IllegalStateException.class, invalid::command);
        assertFalse(validChild.isFrozen());
        assertFalse(valid.isFrozenForTesting());
        assertFalse(invalid.isFrozenForTesting());

        assertDoesNotThrow(() -> validChild.to(new edu.wpi.first.math.geometry.Translation2d(2, 0)));
        assertDoesNotThrow(() -> valid.wait(Seconds.of(0.0)));
        assertDoesNotThrow(() -> invalid.then(new CountingCommand()));
    }

    @Test
    void sequenceWaitAndNativeGroupsUseFreshRoots() {
        List<Command> roots = new ArrayList<>();
        Setlist.setSchedulerForTesting(body -> roots.add(exported(body)));
        CountingCommand first = new CountingCommand();
        CountingCommand second = new CountingCommand();

        Setlist definition = Setlist.named("groups")
            .then(first)
            .wait(Seconds.of(0.0))
            .parallel(new CountingCommand(), new CountingCommand())
            .race(new CountingCommand(), new CountingCommand())
            .deadline(new CountingCommand(), new CountingCommand())
            .then(second);

        // one root, which compiles a fresh tree on every run and keeps what pre-planning warmed.
        definition.schedule();
        definition.schedule();
        assertEquals(2, roots.size());
        assertSame(roots.get(0), roots.get(1));
        assertThrows(IllegalStateException.class, () -> definition.then(new CountingCommand()));
    }

    @Test
    void freshCommandOwnsRequirementsCancellationAndEveryRuntimeRoot() throws Exception {
        LifecycleCommand child = new LifecycleCommand(drive);
        Command occurrence = Setlist.named("fresh-lifecycle").then(child).command();

        assertEquals(Set.of(drive), occurrence.getRequirements());

        occurrence.initialize();
        Command firstRoot = activeRoot(occurrence);
        assertNotNull(firstRoot);
        assertTrue(child.outputActive);
        occurrence.end(true);
        occurrence.end(true);
        assertEquals(List.of(true), child.ends, "cancellation reaches the child exactly once");
        assertFalse(child.outputActive, "normal child end stops output");
        assertNotSame(firstRoot, activeRoot(occurrence),
            "an ended occurrence keeps no root it ran; the next run's is compiled ahead");

        occurrence.initialize();
        Command secondRoot = activeRoot(occurrence);
        assertNotSame(firstRoot, secondRoot);
        child.finished = true;
        assertTrue(occurrence.isFinished());
        occurrence.end(false);
        assertEquals(List.of(true, false), child.ends);
        assertNotSame(secondRoot, activeRoot(occurrence));

        child.finished = false;
        occurrence.initialize();
        assertNotSame(secondRoot, activeRoot(occurrence),
            "the same option remains reusable after normal completion");
        occurrence.end(true);
    }

    @Test
    void deferredDefinitionSamplesLivePoseOnEveryInitialize() {
        AtomicReference<Pose2d> livePose =
            new AtomicReference<>(new Pose2d(
                1, 2, new edu.wpi.first.math.geometry.Rotation2d(0.1)));
        List<Pose2d> sampled = new ArrayList<>();
        Command dynamic = new DirectDeferredCommand(() -> {
            Pose2d start = livePose.get();
            sampled.add(start);
            return Setlist.named("dynamic-" + sampled.size())
                .then(new CountingCommand(drive))
                .command();
        }, Set.of(drive));

        assertEquals(Set.of(drive), dynamic.getRequirements());
        dynamic.initialize();
        dynamic.end(true);
        Pose2d second =
            new Pose2d(
                4, 5, new edu.wpi.first.math.geometry.Rotation2d(0.7));
        livePose.set(second);
        dynamic.initialize();
        dynamic.end(false);

        assertEquals(List.of(
            new Pose2d(
                1, 2, new edu.wpi.first.math.geometry.Rotation2d(0.1)), second), sampled);
    }

    @Test
    void deferredReactiveDefinitionSuppliesFreshMutableStatePerRun() {
        List<ReactiveState> states = new ArrayList<>();
        Command reactive = new DirectDeferredCommand(() -> {
            ReactiveState state = new ReactiveState();
            states.add(state);
            return Setlist.named("reactive-" + states.size())
                .then(new Command() {
                    { addRequirements(drive); }
                    @Override public void initialize() {
                        state.sensorBeforeRun = state.hopperFull;
                        state.hopperFull = true;
                    }
                    @Override public void end(boolean interrupted) { state.hopperFull = false; }
                })
                .command();
        }, Set.of(drive));

        reactive.initialize();
        reactive.end(true);
        reactive.initialize();
        reactive.end(false);

        assertEquals(2, states.size());
        assertNotSame(states.get(0), states.get(1));
        assertFalse(states.get(0).sensorBeforeRun);
        assertFalse(states.get(1).sensorBeforeRun);
        assertFalse(states.get(0).hopperFull);
        assertFalse(states.get(1).hopperFull);
    }

    @Test
    void directAndSetlistComposerOccurrencesBothLowerThroughTempoCommand() {
        List<Command> roots = new ArrayList<>();
        Setlist.setSchedulerForTesting(body -> roots.add(exported(body)));
        Composer direct = Composer.startAt(wpiPose(0, 0, 0)).to(new edu.wpi.first.math.geometry.Translation2d(1, 0));

        // a route schedules as a one-route auto, through the root its pre-planning warms.
        direct.schedule();
        assertSame(((Setlist) com.tempo.internal.ComposerAccess.directAuto(direct))
            .rootForTesting(false), lifecycle(roots.get(0)));

        Composer nested = Composer.startAt(wpiPose(0, 0, 0)).to(new edu.wpi.first.math.geometry.Translation2d(1, 0));
        Setlist setlist = Setlist.named("one-composer-tempo-command").drive(nested);
        // Setlist and Composer.schedule() are the same route through two entry
        // points, so both localize the same way: on the authored reset flag.
        assertEquals(List.of(RouteCommand.ResetPolicy.AUTHORED),
            setlist.composerResetPoliciesForTesting());
        assertTrue(java.util.Arrays.stream(Setlist.class.getDeclaredMethods())
            .map(java.lang.reflect.Method::getName)
            .noneMatch(name -> name.toLowerCase().contains("stall")
                || name.toLowerCase().contains("failurewatchdog")));
    }

    @Test
    void repeatedSequentialIdentityIsAllowedButConcurrentIdentityAndRequirementsAreRejected() {
        CountingCommand repeated = new CountingCommand();
        assertDoesNotThrow(() -> Setlist.named("repeat").then(repeated).then(repeated).freezeForTesting());
        assertThrows(IllegalArgumentException.class,
            () -> Setlist.named("identity").parallel(repeated, repeated).freezeForTesting());

        Subsystem shared = new Subsystem() {};
        CountingCommand left = new CountingCommand(shared);
        CountingCommand right = new CountingCommand(shared);
        assertThrows(IllegalArgumentException.class,
            () -> Setlist.named("requirements").race(left, right).freezeForTesting());
    }

    @Test
    void leafWrapperDelegatesLifecycleAndCopiesContracts() {
        Subsystem requirement = new Subsystem() {};
        CountingCommand delegate = new CountingCommand(requirement) {
            @Override public boolean runsWhenDisabled() { return true; }
            @Override public InterruptionBehavior getInterruptionBehavior() {
                return InterruptionBehavior.kCancelIncoming;
            }
        };
        Command root = exported(Setlist.freshLeafForTesting(lifecycle(delegate)));
        assertTrue(root.getRequirements().contains(requirement));
        assertTrue(root.runsWhenDisabled());
        assertEquals(Command.InterruptionBehavior.kCancelIncoming, root.getInterruptionBehavior());
        root.initialize();
        root.execute();
        root.end(true);
        assertEquals(1, delegate.initializes);
        assertEquals(1, delegate.executes);
        assertEquals(List.of(true), delegate.ends);
    }

    @Test
    void waitRejectsNegativeAndNonFiniteDurationsAndNoReactiveDslLeaksIn() {
        Setlist setlist = Setlist.named("waits");
        assertThrows(IllegalArgumentException.class, () -> setlist.wait(Seconds.of(-0.01)));
        assertThrows(IllegalArgumentException.class, () -> setlist.wait(Seconds.of(Double.NaN)));
        assertThrows(IllegalArgumentException.class,
            () -> setlist.wait(Seconds.of(Double.POSITIVE_INFINITY)));
        // one branch, and no other reactive grammar: no loops, repeats, conditions, states
        // or transitions.
        Set<String> names = new java.util.HashSet<>();
        for (java.lang.reflect.Method method : Setlist.class.getMethods()) {
            names.add(method.getName());
        }
        assertTrue(names.containsAll(List.of("when", "otherwise")));
        assertTrue(java.util.Collections.disjoint(names, List.of("condition", "transition",
            "loop", "repeat", "repeatedly", "until", "state", "states")));
        Set<String> groups = Set.of("sequence", "parallel", "race", "deadline", "when", "otherwise");
        Set<String> foundGroups = new java.util.HashSet<>();
        for (var method : Setlist.class.getDeclaredMethods()) {
            if (!java.lang.reflect.Modifier.isPublic(method.getModifiers())
                    || java.lang.reflect.Modifier.isStatic(method.getModifiers())) continue;
            var parameters = java.util.List.of(method.getParameterTypes());
            if (!parameters.contains(Object.class) && !parameters.contains(Object[].class)) continue;
            if (groups.contains(method.getName())) {
                foundGroups.add(method.getName());
            } else if (parameters.contains(java.util.function.Supplier.class)) {
                assertEquals(Object[].class, parameters.get(parameters.size() - 1), "factory requirements");
                assertFalse(parameters.contains(Object.class), method.toString());
            } else {
                assertTrue(Set.of("then", "run", "runBefore", "runAfter", "runOnFailure", "runWhile")
                    .contains(method.getName()), method.toString());
                assertEquals(Object.class, parameters.get(parameters.size() - 1), "command payload");
                assertEquals(1, java.util.Collections.frequency(parameters, Object.class));
                assertFalse(parameters.contains(Object[].class), "only groups accept arbitrary extra members");
            }
        }
        assertEquals(groups, foundGroups);
    }

    @Test
    void stepsAreThenWaitAndAtAndTheOldSpellingsAreGone() throws NoSuchMethodException {
        assertEquals(Setlist.class, Setlist.class.getMethod("then", Object.class).getReturnType());
        assertEquals(Setlist.class, Setlist.class.getMethod("then", Setlist.class).getReturnType());
        assertEquals(Setlist.class, Setlist.class.getMethod("then", Runnable.class).getReturnType());
        assertEquals(Setlist.class, Setlist.class.getMethod(
            "wait", edu.wpi.first.units.measure.Time.class).getReturnType());
        assertEquals(Setlist.class, Setlist.class.getMethod("wait", int.class).getReturnType());
        assertEquals(Setlist.class, Setlist.class.getMethod("wait", double.class).getReturnType());
        // an int or a decimal literal reaches Tempo, not Object.wait(long), and chains.
        Setlist chained = Setlist.named("plain waits").wait(1).wait(0.5).wait(0);
        assertEquals("sequence(wait, wait, wait)", chained.shapeForTesting());
        assertEquals(Setlist.class, Setlist.class.getMethod("at", int.class).getReturnType());
        assertEquals(DriveStep.class, DriveStep.class.getMethod("at", int.class).getReturnType());
        Set<String> names = new java.util.HashSet<>();
        for (java.lang.reflect.Method method : Setlist.class.getMethods()) {
            if (method.getDeclaringClass() == Setlist.class) names.add(method.getName());
        }
        for (java.lang.reflect.Method method : DriveStep.class.getMethods()) {
            names.add(method.getName());
        }
        assertTrue(java.util.Collections.disjoint(names, List.of("waitSeconds", "leg")),
            names.toString());
        // run attaches a command to the drive above; a step is then(...).
        assertThrows(NoSuchMethodException.class, () -> Setlist.class.getMethod("run", Command.class));
    }

    @Test
    void aThenFactoryDeclaresItsRequirementsAtTheFreeze() {
        Subsystem intake = new Subsystem() { };
        Command root = Setlist.named("factory step")
            .then(() -> Commands.runOnce(() -> { }, intake), intake)
            .command();
        assertTrue(root.getRequirements().contains(intake), root.getRequirements().toString());
    }

    @Test
    void lateNestedFailureLeavesEveryDefinitionAuthorable() {
        Composer child = Composer.startAt(wpiPose(0, 0, 0)).to(new edu.wpi.first.math.geometry.Translation2d(1, 0));
        Setlist nested = Setlist.named("late-empty-nested");
        Setlist parent = Setlist.named("late-invalid-parent").drive(child).then(nested);

        assertThrows(IllegalStateException.class, parent::freezeForTesting);
        assertFalse(child.isFrozen());
        assertFalse(nested.isFrozenForTesting());
        assertFalse(parent.isFrozenForTesting());

        assertDoesNotThrow(() -> child.to(new edu.wpi.first.math.geometry.Translation2d(2, 0)));
        assertDoesNotThrow(() -> nested.then(new CountingCommand()));
        assertDoesNotThrow(() -> parent.wait(Seconds.of(0.0)));
    }

    @Test
    void nestedFailureIsZeroOrAllAndSharedSuccessStaysFresh() {
        Composer first = Composer.startAt(wpiPose(0, 0, 0)).to(new edu.wpi.first.math.geometry.Translation2d(1, 0));
        Composer second = Composer.startAt(wpiPose(1, 0, 0)).to(new edu.wpi.first.math.geometry.Translation2d(2, 0));
        Setlist invalid = Setlist.named("zero-or-all-invalid");
        Setlist nested = Setlist.named("zero-or-all-nested")
            .drive(first).drive(second).then(invalid);
        Setlist outer = Setlist.named("zero-or-all-outer").then(nested);

        assertThrows(IllegalStateException.class, outer::freezeForTesting);
        assertFalse(first.isFrozen());
        assertFalse(second.isFrozen());
        assertFalse(nested.isFrozenForTesting());
        assertFalse(outer.isFrozenForTesting());

        invalid.then(new CountingCommand());
        Composer shared = Composer.startAt(wpiPose(2, 0, 0)).to(new edu.wpi.first.math.geometry.Translation2d(2, 0));
        Setlist sharedNested = Setlist.named("shared-nested").drive(shared);
        Setlist success = Setlist.named("all-success")
            .then(nested).then(sharedNested).then(sharedNested);
        assertDoesNotThrow(success::freezeForTesting);
        assertTrue(first.isFrozen());
        assertTrue(second.isFrozen());
        assertTrue(invalid.isFrozenForTesting());
        assertTrue(nested.isFrozenForTesting());
        assertTrue(shared.isFrozen());
        assertTrue(sharedNested.isFrozenForTesting());
        assertTrue(success.isFrozenForTesting());
        assertNotSame(exported(success.freshCommandForTesting()), exported(success.freshCommandForTesting()));
    }

    @Test
    void cyclicNestingRejectsWithoutPublishingEitherDefinition() {
        Setlist first = Setlist.named("cycle-first");
        Setlist second = Setlist.named("cycle-second");
        first.then(second);
        second.then(first);

        IllegalStateException error = assertThrows(IllegalStateException.class,
            first::freezeForTesting);
        assertTrue(error.getMessage().contains("cyclic"));
        assertFalse(first.isFrozenForTesting());
        assertFalse(second.isFrozenForTesting());
        assertDoesNotThrow(() -> first.wait(Seconds.of(0.0)));
        assertDoesNotThrow(() -> second.wait(Seconds.of(0.0)));
    }

    static class CountingCommand extends Command {
        int initializes;
        int executes;
        final List<Boolean> ends = new ArrayList<>();

        CountingCommand(Subsystem... requirements) { addRequirements(requirements); }
        @Override public void initialize() { initializes++; }
        @Override public void execute() { executes++; }
        @Override public void end(boolean interrupted) { ends.add(interrupted); }
        @Override public boolean isFinished() { return true; }
    }

    private static Command activeRoot(Command occurrence) throws Exception {
        var body = lifecycle(occurrence);
        Field current = body.getClass().getDeclaredField("current");
        current.setAccessible(true);
        return exported(current.get(body));
    }

    private static final class LifecycleCommand extends CountingCommand {
        boolean outputActive;
        boolean finished;

        LifecycleCommand(Subsystem... requirements) { super(requirements); }
        @Override public void initialize() {
            super.initialize();
            outputActive = true;
        }
        @Override public void end(boolean interrupted) {
            super.end(interrupted);
            outputActive = false;
        }
        @Override public boolean isFinished() { return finished; }
    }

    private static final class ReactiveState {
        boolean hopperFull;
        boolean sensorBeforeRun;
    }

    /** Host-test equivalent of WPILib DeferredCommand without its HAL-backed scheduler registry. */
    private static final class DirectDeferredCommand extends Command {
        private final Supplier<Command> supplier;
        private Command current;

        DirectDeferredCommand(Supplier<Command> supplier, Set<Subsystem> requirements) {
            this.supplier = supplier;
            addRequirements(requirements);
        }

        @Override public void initialize() {
            current = supplier.get();
            current.initialize();
        }
        @Override public void execute() { current.execute(); }
        @Override public boolean isFinished() { return current.isFinished(); }
        @Override public void end(boolean interrupted) {
            current.end(interrupted);
            current = null;
        }
    }
}
