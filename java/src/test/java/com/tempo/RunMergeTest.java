package com.tempo;

import com.tempo.config.TestConfigs;
import static com.tempo.testcommands.TestCommands.*;

import static com.tempo.TestPoses.wpiPose;

import com.tempo.internal.CorePose;
import edu.wpi.first.math.geometry.Pose2d;

import static org.junit.jupiter.api.Assertions.*;

import com.tempo.config.RobotFootprint;
import com.tempo.config.TempoConfig;
import com.tempo.internal.ComposerAccess;
import com.tempo.internal.FreezeTransaction;
import com.tempo.internal.Recoveries;
import com.tempo.wpi.Setlist;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.Subsystem;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.function.BooleanSupplier;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/**
 * the legs one occurrence of a route drives when a Setlist run adds commands to them: each
 * run's commands join the path's own on their leg, for that occurrence alone.
 */
class RunMergeTest {
    private static final String PACK = """
        [meta]
        name = "RunMerge"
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
        Path pack = Files.createTempFile("run-merge-", ".toml");
        Files.writeString(pack, PACK);
        Tempo.configureForTesting(TestConfigs.exact(ReplanSettings.defaults(),
            TrajectoryConstraints.defaults(), FollowerGains.defaults(),
            RobotFootprint.circle(0.2)), pack);
        Setlist.resetForTesting();
        Setlist.configure(drive, Pose2d::new, p -> {}, s -> {});
    }

    @AfterEach
    void tearDown() {
        Setlist.resetForTesting();
        Tempo.resetForTesting();
    }

    private static List<Composer.SegmentSpec> occurrence(Composer path,
            List<ComposerAccess.LegHooks> legs, ComposerAccess.RunEffects effects) {
        ComposerAccess.Occurrence occurrence = ComposerAccess.prepare(
            path, new FreezeTransaction(), legs, effects).occurrence();
        try (TempoAuto runtime = occurrence.runtimeFactory().apply(null)) {
            return runtime.segmentsView();
        }
    }

    private static ComposerAccess.LegHooks leg(int leg, List<Command> before,
            List<Command> after, List<ComposerAccess.RunTrigger> triggers,
            BooleanSupplier endWhen, Double giveUpS, Command onFailure) {
        return new ComposerAccess.LegHooks(leg, lifecycles(before), lifecycles(after), triggers, endWhen,
            giveUpS, lifecycle(onFailure));
    }

    private static Object field(Object owner, String name) throws ReflectiveOperationException {
        var field = owner.getClass().getDeclaredField(name);
        field.setAccessible(true);
        return field.get(owner);
    }

    @Test
    void frozenLayoutsAreSharedAndTickAnswersBelongToEachRuntime() throws Exception {
        AtomicBoolean answer = new AtomicBoolean(true);
        int[] reads = {0};
        BooleanSupplier check = () -> { reads[0]++; return answer.get(); };
        Composer path = Composer.startAt(wpiPose(1, 2, 0)).to(3, 2)
            .runWhile(Condition.when(check), Commands.none())
            .run(Condition.when(check), Commands.none())
            .aimTarget(Condition.when(check), new Translation2d(4, 3))
            .endWhen(check).to(5, 2);
        try (TempoAuto first = path.newRuntimeForTesting();
                TempoAuto second = path.newRuntimeForTesting();
                TempoAuto extended = first.withExtension(RobotExtension.front(0.1))) {
            Object layout = field(first, "treeLayout");
            assertSame(layout, field(second, "treeLayout"));
            assertSame(layout, field(extended, "treeLayout"));
            first.warm();
            second.warm();
            TreeSlots a = (TreeSlots) field(field(first, "nativeRt"), "treeSlots");
            TreeSlots b = (TreeSlots) field(field(second, "nativeRt"), "treeSlots");
            assertSame(layout, field(a, "layout"));
            assertSame(layout, field(b, "layout"));
            assertEquals(0, reads[0], "freeze and warm-up never sample predicates");
            a.ask(0);
            assertEquals(1, reads[0]);
            assertEquals(Long.MIN_VALUE | 2L, a.whenBits());
            assertEquals(1, a.aimBits());
            assertTrue(a.until());
            assertEquals(0, b.whenBits());
            assertFalse(b.until());
            answer.set(false);
            b.ask(0);
            assertEquals(2, reads[0]);
            assertEquals(0, b.whenBits());
            assertEquals(Long.MIN_VALUE | 2L, a.whenBits());
            assertTrue(a.until());
            answer.set(true);
            b.ask(1);
            assertEquals(Long.MIN_VALUE, b.whenBits());
            assertEquals(0, b.aimBits());
            assertFalse(b.until());
        }
    }

    @Test
    void mergedOccurrencesKeepTheirOwnLayoutForEveryRun() throws Exception {
        Composer path = Composer.startAt(wpiPose(1, 2, 0)).to(3, 2);
        ComposerAccess.Occurrence merged = ComposerAccess.prepare(path, new FreezeTransaction(),
            List.of(leg(0, List.of(), List.of(), List.of(), () -> true, null, null)),
            ComposerAccess.RunEffects.NONE).occurrence();
        try (TempoAuto own = path.newRuntimeForTesting();
                TempoAuto first = merged.runtimeFactory().apply(null);
                TempoAuto second = merged.runtimeFactory().apply(null)) {
            Object layout = field(first, "treeLayout");
            assertNotSame(field(own, "treeLayout"), layout);
            assertSame(layout, field(second, "treeLayout"));
            TreeSlots slots = new TreeSlots((TreeSlots.Layout) layout);
            slots.ask(0);
            assertTrue(slots.until());
        }
    }

    @Test
    void aRunsLegCommandsFollowThePathsOwnOnTheirLegAlone() {
        Command pathBefore = Commands.none();
        Command pathTrigger = Commands.none();
        Command runBefore = Commands.none();
        Command runWindow = Commands.none();
        Command runAfter = Commands.none();
        Command runTrigger = Commands.none();
        Composer path = Composer.startAt(wpiPose(1, 2, 0))
            .to(new Translation2d(3, 2))
            .to(new Translation2d(5, 2)).runBefore(pathBefore)
            .run(Condition.progress(0.2), pathTrigger)
            .to(new Translation2d(5, 4));

        List<Composer.SegmentSpec> merged = occurrence(path, List.of(leg(1,
            List.of(runBefore), List.of(runAfter),
            List.of(new ComposerAccess.RunTrigger(Condition.progress(0.0), lifecycle(runWindow), 1.0),
                new ComposerAccess.RunTrigger(Condition.progress(0.75), lifecycle(runTrigger), null)),
            null, null, null)), ComposerAccess.RunEffects.NONE);

        Composer.SegmentSpec second = merged.get(1);
        assertEquals(List.of(pathBefore, runBefore), commands(second.runBefore()));
        assertTrue(second.runDuring().isEmpty());
        assertEquals(List.of(runAfter), commands(second.runAfter()));
        assertEquals(3, second.timedTriggers().size());
        TimedTrigger window = second.timedTriggers().get(1);
        assertSame(runWindow, window.command());
        assertEquals(2, window.declarationId(), "numbered after the path's own trigger");
        assertEquals(1.0, window.endFraction());
        TimedTrigger added = second.timedTriggers().get(2);
        assertSame(runTrigger, added.command());
        assertEquals(TimedTrigger.TimingMode.PATH_PROGRESS, added.mode());
        assertEquals(3, added.declarationId(), "numbered in declaration order");
        assertNull(added.endFraction());
        assertEquals(0.75, added.value());
        assertTrue(merged.get(0).runBefore().isEmpty());
        assertTrue(merged.get(2).runAfter().isEmpty());

        List<Composer.SegmentSpec> own = path.segments();
        assertEquals(List.of(pathBefore), commands(own.get(1).runBefore()), "the path itself changed");
        assertEquals(1, own.get(1).timedTriggers().size());
        assertEquals(own, occurrence(path, List.of(), ComposerAccess.RunEffects.NONE));
    }

    @Test
    void endWhenEitherEndsTheLegAndTheShorterGiveUpWins() {
        AtomicBoolean pathCheck = new AtomicBoolean();
        AtomicBoolean runCheck = new AtomicBoolean();
        Composer path = Composer.startAt(wpiPose(1, 2, 0))
            .to(new Translation2d(5, 2)).endWhen(pathCheck::get)
            .giveUpAfter(edu.wpi.first.units.Units.Seconds.of(4));
        Composer.SegmentSpec legs = occurrence(path, List.of(leg(0, List.of(),
            List.of(), List.of(), runCheck::get, 2.0, null)), ComposerAccess.RunEffects.NONE)
            .get(0);
        assertEquals(2.0, legs.timeoutS());
        assertFalse(legs.until().getAsBoolean());
        runCheck.set(true);
        assertTrue(legs.until().getAsBoolean());
        runCheck.set(false);
        pathCheck.set(true);
        assertTrue(legs.until().getAsBoolean());
    }

    @Test
    void aRunsRecoveryJoinsThePathsOrStandsAloneWithTheLegsDeadline() {
        Command pathRecovery = Commands.none();
        Command runRecovery = Commands.none();
        Composer alone = Composer.startAt(wpiPose(1, 2, 0)).to(new Translation2d(5, 2))
            .giveUpAfter(edu.wpi.first.units.Units.Seconds.of(3));
        Composer.SegmentSpec single = occurrence(alone, List.of(leg(0, List.of(),
            List.of(), List.of(), null, null, runRecovery)), ComposerAccess.RunEffects.NONE)
            .get(0);
        assertSame(runRecovery, exported(single.failCaseFallback()));
        assertEquals(3.0, single.failCaseTimeoutS());

        Composer both = Composer.startAt(wpiPose(1, 2, 0)).to(new Translation2d(5, 2))
            .runOnFailure(pathRecovery);
        Composer.SegmentSpec paired = occurrence(both, List.of(leg(0, List.of(),
            List.of(), List.of(), null, null, runRecovery)), ComposerAccess.RunEffects.NONE)
            .get(0);
        Recoveries pair = assertInstanceOf(Recoveries.class, paired.failCaseFallback());
        assertEquals(List.of(pathRecovery, runRecovery), commands(pair.members()));
    }

    @Test
    void aRunsCommandsCountTowardTheFootprintItPlansWith() {
        Command deploy = Commands.none();
        Command spin = Commands.none();
        Tempo.extensions().define("Front", RobotExtension.front(0.3));
        Tempo.commands()
            .bind("deploy", lifecycle(deploy), CommandEffect.whileRunning("Front"))
            .bind("spin", spin, CommandEffect.whileRunning("Front"));
        Composer path = Composer.startAt(wpiPose(1, 2, 0))
            .to(new Translation2d(3, 2)).to(new Translation2d(5, 2));
        List<Composer.SegmentSpec> plain = occurrence(path, List.of(),
            ComposerAccess.RunEffects.NONE);
        assertTrue(plain.get(0).extension().isNone());

        List<Composer.SegmentSpec> legTwo = occurrence(path, List.of(leg(1, List.of(), List.of(),
            List.of(new ComposerAccess.RunTrigger(Condition.progress(0.0), lifecycle(deploy), 1.0)),
            null, null, null)),
            ComposerAccess.RunEffects.NONE);
        assertTrue(legTwo.get(0).extension().isNone());
        assertEquals(RobotExtension.front(0.3), legTwo.get(1).extension());

        List<Composer.SegmentSpec> whole = occurrence(path, List.of(),
            new ComposerAccess.RunEffects(List.of(), lifecycles(List.of(spin)), List.of()));
        assertEquals(RobotExtension.front(0.3), whole.get(0).extension());
        assertEquals(RobotExtension.front(0.3), whole.get(1).extension());
        assertTrue(path.segments().get(1).extension().isNone(), "the path itself changed");
    }
}
