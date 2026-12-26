package com.tempo.wpi;

import com.tempo.config.TestConfigs;
import static com.tempo.TestPoses.wpiPose;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.Seconds;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.google.gson.JsonArray;
import com.google.gson.JsonElement;
import com.google.gson.JsonObject;
import com.google.gson.JsonParser;
import com.tempo.Alliance;
import com.tempo.Composer;
import com.tempo.Condition;
import com.tempo.FollowerGains;
import com.tempo.ReplanSettings;
import com.tempo.Tempo;
import com.tempo.TempoAutos;
import com.tempo.TrajectoryConstraints;
import com.tempo.config.RobotFootprint;
import com.tempo.config.TempoConfig;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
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
 * timed, gated and state-based actions on routes and Setlists, run from a plain robot loop
 * with no command scheduler: hooks after one waypoint run in written order, a wait gives up on
 * its timeout, a runWhile starts and ends its command with its state, finallyDo runs however a
 * Setlist ends, a Setlist runs as a hook when it does not drive, and an unnamed Setlist stays
 * off the chooser. The decisions are {@code tests/fixtures/api/commandWorkflow.json}, which
 * every binding reads.
 */
class CommandWorkflowTest {
    private static final Path TABLE = Path.of("../tests/fixtures/api/commandWorkflow.json");
    private static final String PACK = """
        [meta]
        name = "Workflow"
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
    private static final int MAX_LOOPS = 2000;

    @TempDir Path tempDirectory;
    private SetlistHarness harness;
    private final List<String> log = new ArrayList<>();
    private int loop;
    private Alliance alliance = Alliance.BLUE;

    private static JsonObject table() throws IOException {
        return JsonParser.parseString(Files.readString(TABLE)).getAsJsonObject();
    }

    private static String message(String key) throws IOException {
        return table().getAsJsonObject("messages").get(key).getAsString();
    }

    @BeforeEach
    void setUp() throws IOException {
        Path pack = tempDirectory.resolve("pack.toml");
        Files.writeString(pack, PACK);
        Tempo.configureForTesting(TestConfigs.exact(ReplanSettings.defaults(),
            TrajectoryConstraints.defaults(), FollowerGains.defaults(),
            RobotFootprint.circle(0.2)), pack);
        com.tempo.internal.LiveAlliance.sourceForTesting(() -> alliance);
        harness = new SetlistHarness();
        Setlist.configure(() -> harness.pose(),
            reset -> {
                harness.resets.add(reset);
                harness.place(reset);
            },
            harness::command);
        harness.place(wpiPose(2, 2, 0));
    }

    @AfterEach
    void tearDown() {
        Tempo.stop();
        harness.close();
        Tempo.resetForTesting();
    }

    private void note(String what) {
        log.add(what + "@" + loop);
    }

    private List<String> names() {
        List<String> names = new ArrayList<>();
        for (String entry : log) names.add(entry.substring(0, entry.indexOf('@')));
        return names;
    }

    private int loopOf(String what) {
        for (String entry : log) {
            if (entry.startsWith(what + "@")) return Integer.parseInt(entry.substring(what.length() + 1));
        }
        return -1;
    }

    /** start {@code auto} and run robot loops until it ends. */
    private void runToEnd(com.tempo.Auto auto) {
        auto.start();
        for (loop = 0; loop < MAX_LOOPS && !auto.isFinished(); loop++) {
            Tempo.update();
            harness.advance();
        }
        assertTrue(auto.isFinished(), "the auto finished");
    }

    /** the orderedHooks cases of the shared table: actions and checks after one waypoint. */
    @Test
    void theSharedOrderedHookCasesRunInWrittenOrder() throws IOException {
        for (JsonElement element : table().getAsJsonObject("orderedHooks").getAsJsonArray("cases")) {
            JsonObject entry = element.getAsJsonObject();
            log.clear();
            harness.place(wpiPose(2, 2, 0));
            int[] readyAt = {-1};
            Composer route = Composer.startAt(wpiPose(2, 2, 0)).resetOdometry(true).to(4, 2);
            for (JsonElement hook : entry.getAsJsonArray("hooks")) {
                String name = hook.getAsString();
                if (name.startsWith("check:")) {
                    route.waitUntil(() -> {
                        boolean ready = !log.isEmpty() && loop >= loopOf(names().get(0)) + 10;
                        if (ready && readyAt[0] < 0) readyAt[0] = loop;
                        return ready;
                    });
                } else {
                    route.runAfter(() -> note(name));
                }
            }
            runToEnd(route);
            List<String> expected = new ArrayList<>();
            entry.getAsJsonArray("order").forEach(e -> expected.add(e.getAsString()));
            assertEquals(expected, names(), entry.get("name").getAsString());
            if (entry.get("idleAfterReady").getAsBoolean()) {
                assertTrue(loopOf(expected.get(expected.size() - 1)) >= readyAt[0]);
            }
        }
    }

    @Test
    void hooksAfterOneWaypointRunInWrittenOrderWithACheckBetween() {
        int[] readyAt = {-1};
        Composer route = Composer.startAt(wpiPose(2, 2, 0)).resetOdometry(true).to(4, 2)
            .runAfter(() -> note("shoot"))
            .waitUntil(() -> {
                boolean ready = log.size() > 0 && loop >= loopOf("shoot") + 10;
                if (ready && readyAt[0] < 0) readyAt[0] = loop;
                return ready;
            })
            .runAfter(() -> note("idle"));
        runToEnd(route);
        assertEquals(List.of("shoot", "idle"), names());
        assertTrue(readyAt[0] >= 0, "the check came true");
        assertTrue(loopOf("idle") >= readyAt[0], "idle runs once the check is true, not before");
    }

    @Test
    void theDocsShootThenFeedExampleWaitsBeforeFeeding() {
        boolean[] atGoal = {false};
        Composer route = Composer.startAt(wpiPose(2, 2, 0)).resetOdometry(true).to(4, 2)
            .runAfter(() -> note("spinUp"))
            .runAfter(() -> atGoal[0])
            .runAfter(() -> note("feed"));
        route.start();
        for (loop = 0; loop < MAX_LOOPS && !route.isFinished(); loop++) {
            if (loopOf("spinUp") >= 0 && loop == loopOf("spinUp") + 20) atGoal[0] = true;
            Tempo.update();
            harness.advance();
        }
        assertEquals(List.of("spinUp", "feed"), names());
        assertTrue(loopOf("feed") >= loopOf("spinUp") + 20);
    }

    @Test
    void aWaitThatTimesOutLetsTheRouteGoOn() {
        Composer route = Composer.startAt(wpiPose(2, 2, 0)).resetOdometry(true).to(4, 2)
            .runAfter(() -> note("arrived"))
            .waitUntil(() -> false, Seconds.of(0.5))
            .runAfter(() -> note("after"))
            .to(4, 3);
        runToEnd(route);
        assertEquals(List.of("arrived", "after"), names());
        int waited = loopOf("after") - loopOf("arrived");
        // 0.5 s is 25 loops; the wait starts one loop after the action before it.
        assertTrue(waited >= 25 && waited <= 28, "waited " + waited + " loops");
        assertEquals(3.0, harness.pose().getY(), 0.1, "the route went on to its last waypoint");
    }

    @Test
    void aSetlistWaitUntilTimesOutAndTheNextStepRuns() {
        Setlist auto = Setlist.named("timeout")
            .then(() -> note("start"))
            .waitUntil(() -> false, Seconds.of(0.3))
            .then(() -> note("next"));
        runToEnd(auto);
        assertEquals(List.of("start", "next"), names());
        int waited = loopOf("next") - loopOf("start");
        assertTrue(waited >= 15 && waited <= 18, "waited " + waited + " loops");
    }

    @Test
    void aCheckWrittenAsAStepIsRefusedAtTheFreeze() throws IOException {
        String expected = message("checkStep");
        java.util.function.BooleanSupplier ready = () -> true;
        Runnable other = () -> { };
        for (JsonElement verb : table().getAsJsonObject("checkSteps").getAsJsonArray("verbs")) {
            Setlist auto = Setlist.named("check " + verb.getAsString()).then(() -> note("start"));
            switch (verb.getAsString()) {
                case "then" -> auto.then(ready);
                case "sequence" -> auto.sequence(ready, other);
                case "parallel" -> auto.parallel(ready, other);
                case "race" -> auto.race(ready, other);
                case "deadline" -> auto.deadline(other, ready);
                case "when" -> auto.when(() -> true, ready);
                case "otherwise" -> auto.when(() -> true, other).otherwise(ready);
                default -> throw new AssertionError("no verb " + verb);
            }
            assertEquals(expected,
                assertThrows(IllegalArgumentException.class, auto::command).getMessage(),
                verb.getAsString());
        }
    }

    /** the finallyDo cases of the shared table, on a Composer route and on a Setlist. */
    @Test
    void finallyDoRunsHoweverTheAutoEnds() throws IOException {
        for (JsonElement element : table().getAsJsonObject("finallyDo").getAsJsonArray("cases")) {
            JsonObject entry = element.getAsJsonObject();
            String end = entry.get("end").getAsString();
            log.clear();
            harness.place(wpiPose(2, 2, 0));
            com.tempo.Auto auto;
            if (end.equals("recovering")) {
                int[] loops = {0};
                Command recovery = new Command() {
                    @Override public void initialize() { loops[0] = 0; }
                    @Override public void execute() { loops[0]++; }
                    @Override public boolean isFinished() { return loops[0] >= 10; }
                    @Override public void end(boolean interrupted) { note("recoverEnd"); }
                };
                auto = Setlist.named("finally recovering")
                    .drive(Composer.startAt(wpiPose(2, 2, 0)).resetOdometry(true).to(6, 2))
                        .giveUpAfter(Seconds.of(0.2)).runOnFailure(recovery)
                    .finallyDo(() -> note("finally"));
            } else if (entry.get("owner").getAsString().equals("composer")) {
                Composer route = Composer.startAt(wpiPose(2, 2, 0)).resetOdometry(true).to(6, 2)
                    .runAfter(() -> note("after")).finallyDo(() -> note("finally"));
                if (end.equals("giveUp")) {
                    route.giveUpAfter(Seconds.of(0.2)).runOnFailure(() -> note("recover"));
                }
                auto = route;
            } else {
                auto = Setlist.named("finally " + end).then(() -> note("step"))
                    .drive(Composer.startAt(wpiPose(2, 2, 0)).resetOdometry(true).to(6, 2))
                    .finallyDo(() -> note("finally"));
            }
            auto.start();
            for (loop = 0; loop < MAX_LOOPS && !auto.isFinished(); loop++) {
                if (end.equals("interrupted") && loop == 10) {
                    auto.cancel();
                    break;
                }
                Tempo.update();
                harness.advance();
            }
            List<String> expected = new ArrayList<>();
            entry.getAsJsonArray("events").forEach(event -> expected.add(event.getAsString()));
            assertEquals(expected, names(), entry.get("owner") + " " + end);
        }
    }

    @Test
    void finallyDoRunsOnceWhenAHookThrows() throws IOException {
        int[] ran = {0};
        Composer route = Composer.startAt(wpiPose(2, 2, 0)).resetOdometry(true).to(4, 2)
            .runAfter((Runnable) () -> { throw new IllegalStateException("arm jammed"); })
            .finallyDo(() -> ran[0]++);
        // the failure ends the auto and stays out of the robot loop.
        runToEnd(route);
        assertEquals(table().getAsJsonObject("finallyDo").getAsJsonObject("hookThrows")
            .get("finallyRuns").getAsInt(), ran[0]);
    }

    @Test
    void aFactoryIsNeverCalledBeforeItsHookRuns() {
        Shooter shooter = new Shooter();
        // with nothing declared, declared, or as a Setlist step, it is read as it runs.
        Composer route = Composer.startAt(wpiPose(2, 2, 0)).resetOdometry(true).to(4, 2)
            .run(0.8, shooter::shootCommand);
        route.warmup();
        Composer declared = Composer.startAt(wpiPose(2, 2, 0)).resetOdometry(true).to(4, 2)
            .run(0.8, shooter::shootCommand, shooter);
        Setlist.named("declared").drive(declared).then(shooter::shootCommand).command();
        assertEquals(0, shooter.made);
    }

    @Test
    void aRouteThatReadsTooManyChecksIsRefusedAtTheFreeze() throws IOException {
        Composer route = Composer.startAt(wpiPose(2, 2, 0)).resetOdometry(true).to(6, 2);
        java.util.function.BooleanSupplier shared = () -> false;
        for (int i = 0; i < 60; i++) {
            // a check object read again takes no new slot.
            route.run(Condition.near(new Translation2d(9, 9), Meters.of(1)).and(shared),
                () -> { });
        }
        route.start();
        Tempo.stop();
        Composer many = Composer.startAt(wpiPose(2, 2, 0)).resetOdometry(true).to(6, 2);
        for (int i = 0; i < 40; i++) {
            int n = i;
            // each lambda captures its own n, so each is a check of its own.
            many.runWhile(Condition.when(() -> n < 0).or(() -> n > 100), () -> { });
        }
        IllegalArgumentException thrown =
            assertThrows(IllegalArgumentException.class, many::start);
        assertEquals(message("conditionBudget").replace("{checks}", "80")
            .replace("{triggers}", "40"), thrown.getMessage());
    }

    /** a later leg's watch is tested with its checks read, never with answers nobody asked. */
    @Test
    void aWatchOnALaterLegIsTestedWithItsChecksRead() {
        int[] starts = {0};
        Composer route = Composer.startAt(wpiPose(2, 2, 0)).resetOdometry(true)
            .to(4, 2)
            .to(6, 2)
                .runWhile(Condition.when(() -> true).not(), () -> starts[0]++);
        runToEnd(route);
        assertEquals(0, starts[0], "a check that is always true never lets not() hold");
    }

    @Test
    void distinctChecksThatCompareEqualEachAnswerTheirOwnTreeSlot() {
        record Ready(boolean value) implements java.util.function.BooleanSupplier {
            @Override public boolean getAsBoolean() { return value; }
        }
        Ready first = new Ready(true);
        Ready second = new Ready(true);
        Composer route = Composer.startAt(wpiPose(2, 2, 0)).resetOdometry(true).to(6, 2)
            .run(Condition.when(first).and(second), () -> note("both ready"));
        runToEnd(route);
        assertEquals(List.of("both ready"), names());
    }

    /** one check object read by a tree, a when trigger and endWhen is asked once a loop. */
    @Test
    void aSharedCheckIsAskedOnceALoop() {
        int[] asked = {0};
        java.util.function.BooleanSupplier ready = () -> {
            asked[0]++;
            return false;
        };
        Composer route = Composer.startAt(wpiPose(2, 2, 0)).resetOdometry(true).to(6, 2)
            .run(Condition.when(ready), () -> { })
            .runWhile(Condition.when(ready).or(Condition.near(new Translation2d(9, 9),
                Meters.of(0.5))), () -> { })
            .endWhen(ready);
        route.start();
        int loops = 0;
        for (loop = 0; loop < MAX_LOOPS && !route.isFinished(); loop++) {
            Tempo.update();
            harness.advance();
            loops++;
        }
        assertTrue(asked[0] <= loops + 2, "asked " + asked[0] + " times in " + loops + " loops");
    }

    /** a Setlist hook whose first step throws as it starts still ends, running its finallyDo. */
    @Test
    void aSetlistHookThatThrowsAsItStartsStillRunsItsFinallyDo() {
        Setlist piece = new Setlist()
            .then((Runnable) () -> { throw new IllegalStateException("arm jammed"); })
            .finallyDo(() -> note("finally"));
        Composer route = Composer.startAt(wpiPose(2, 2, 0)).resetOdometry(true).to(4, 2)
            .runAfter(piece);
        runToEnd(route);
        assertEquals(List.of("finally"), names());
    }

    /** a group whose member throws as it ends still ends its other members. */
    @Test
    void aGroupEndsEveryMemberWhenOneThrows() {
        Command throwing = new Command() {
            @Override public void end(boolean interrupted) {
                throw new IllegalStateException("stuck");
            }
        };
        Command other = new Command() {
            @Override public void end(boolean interrupted) { note("otherEnded"); }
        };
        Setlist auto = Setlist.named("group end").parallel(throwing, other);
        auto.start();
        Tempo.update();
        auto.cancel();
        assertTrue(auto.isFinished());
        assertEquals(List.of("otherEnded"), names());
    }

    @Test
    void namedFactoryRegistersAndDefaultConstructorMakesAnUnnamedPiece() throws IOException {
        new Setlist().then(() -> { });
        assertEquals(List.of(), TempoAutos.names());
        Setlist named = Setlist.named("Named piece").then(() -> { });
        assertEquals(List.of("Named piece"), TempoAutos.names());
        assertSame(named, TempoAutos.get("Named piece"));
        assertEquals("Named piece", named.command().getName());
        for (JsonElement refused : table().getAsJsonObject("names").getAsJsonArray("refused")) {
            String name = refused.isJsonNull() ? null : refused.getAsString();
            assertThrows(IllegalArgumentException.class, () -> Setlist.named(name));
        }
    }

    /** a run's own runWhile is watched from its connecting drive on and runs across into the route. */
    @Test
    void aRunsStatesAreWatchedFromItsConnectingDrive() throws IOException {
        JsonObject expected = table().getAsJsonObject("connectingDrive");
        int[] starts = {0};
        int[] ends = {0};
        int[] startedAt = {-1};
        harness.place(wpiPose(2, 2, 0));
        Setlist auto = Setlist.named("connects")
            .then(() -> note("first"))
            .drive(Composer.startAt(wpiPose(4, 3, 0)).to(6, 3))
                .runWhile(Condition.when(() -> true), () -> {
                    starts[0]++;
                    startedAt[0] = loop;
                }, () -> ends[0]++)
                .run(Condition.when(() -> true).and(() -> true), () -> note("state"));
        auto.start();
        for (loop = 0; loop < MAX_LOOPS && !auto.isFinished(); loop++) {
            Tempo.update();
            harness.advance();
        }
        assertTrue(auto.isFinished());
        assertEquals(expected.get("starts").getAsInt(), starts[0]);
        assertEquals(expected.get("ends").getAsInt(), ends[0]);
        assertEquals(List.of("first", "state"), names());
        // the robot reaches the route's start, (4, 3), well after the watch began.
        assertTrue(startedAt[0] >= 0 && startedAt[0] < 10, "started on the connecting drive");
    }

    /**
     * a root compiled while another runs, as a pre-plan helper's throwaway root is, leaves the
     * running root's runWhile watch alone. The near state holds from the first loop; the
     * connecting drive hands over at (4, 3), 3.08 m from its point, inside the 3.15 m a held
     * near keeps holding to but outside the 3 m it starts holding at, and the route then drives
     * back toward the point. The command started on the connecting drive runs on to the
     * route's end, once.
     */
    @Test
    void aRootCompiledMidRunLeavesTheRunningWatchAlone() {
        int[] starts = {0};
        int[] ends = {0};
        harness.place(wpiPose(2, 2, 0));
        Setlist auto = Setlist.named("watched")
            .drive(Composer.startAt(wpiPose(1, 2, 0)).resetOdometry(true).to(2, 2))
            .drive(Composer.startAt(wpiPose(4, 3, 0)).to(2, 3))
                .runWhile(Condition.near(new Translation2d(0.92, 3), Meters.of(3)),
                    () -> starts[0]++, () -> ends[0]++);
        auto.start();
        boolean compiled = false;
        for (loop = 0; loop < MAX_LOOPS && !auto.isFinished(); loop++) {
            Tempo.update();
            harness.advance();
            if (!compiled && starts[0] == 1) {
                // the other root's tree is compiled after the watch began, before the route
                // takes it over.
                auto.rootForTesting(false);
                compiled = true;
            }
        }
        assertTrue(compiled && auto.isFinished());
        assertEquals(1, starts[0], "the command started again on the route");
        assertEquals(1, ends[0]);
    }

    @Test
    void aWaitTimeoutMustBePositive() throws IOException {
        IllegalArgumentException thrown = assertThrows(IllegalArgumentException.class,
            () -> Setlist.named("bad").waitUntil(() -> true, Seconds.of(-1)));
        assertEquals(message("waitTimeout").replace("{value}", "-1.0"), thrown.getMessage());
    }

    /** the runWhile sequences of the shared table, its state driven loop by loop. */
    @Test
    void runWhileStartsAndEndsItsCommandWithItsState() throws IOException {
        for (JsonElement element : table().getAsJsonObject("runWhile").getAsJsonArray("cases")) {
            JsonObject entry = element.getAsJsonObject();
            JsonArray holds = entry.getAsJsonArray("holds");
            List<String> events = new ArrayList<>();
            int[] tested = {-1};
            boolean[] state = {false};
            int[] driveStart = {-1};
            // the state follows the table from the loop the drive starts; the route ends after
            // its last entry, when an endWhen check holds it no further.
            Composer route = Composer.startAt(wpiPose(2, 2, 0)).resetOdometry(true).to(12, 2)
                .runWhile(Condition.when(() -> {
                    if (driveStart[0] < 0) driveStart[0] = loop;
                    int i = loop - driveStart[0];
                    tested[0] = i;
                    state[0] = i < holds.size() && holds.get(i).getAsBoolean();
                    return state[0];
                }), () -> events.add((loop - driveStart[0]) + " start"),
                    // an end on or after the table's last loop is the route's own end.
                    () -> events.add(Math.min(loop - driveStart[0], holds.size()) + " end"))
                .endWhen(() -> driveStart[0] >= 0 && loop - driveStart[0] >= holds.size());
            runToEnd(route);
            List<String> expected = new ArrayList<>();
            for (JsonElement event : entry.getAsJsonArray("events")) {
                JsonArray pair = event.getAsJsonArray();
                expected.add(pair.get(0).getAsInt() + " " + pair.get(1).getAsString());
            }
            assertEquals(expected, events, entry.get("name").getAsString());
            log.clear();
        }
    }

    @Test
    void aRunWhileCommandEndsWithItsRouteAndStartsAgain() {
        boolean[] near = {false};
        int[] starts = {0};
        int[] ends = {0};
        Composer route = Composer.startAt(wpiPose(2, 2, 0)).resetOdometry(true)
            .to(6, 2)
                .runWhile(Condition.when(() -> near[0]), () -> starts[0]++, () -> ends[0]++)
            .to(6, 4);
        route.start();
        for (loop = 0; loop < MAX_LOOPS && !route.isFinished(); loop++) {
            near[0] = (loop / 10) % 2 == 1;
            Tempo.update();
            harness.advance();
        }
        assertTrue(starts[0] >= 2, "it started again after its state came back");
        assertEquals(starts[0], ends[0], "every start has its end, the last at the route's end");
    }

    /** a Setlist run's own runWhile and near trigger ride on its route and the core decides them. */
    @Test
    void aSetlistRunWatchesItsStatesThroughTheRoute() {
        boolean[] flag = {false};
        int[] starts = {0};
        int[] ends = {0};
        Setlist auto = Setlist.named("whole run")
            .drive(Composer.startAt(wpiPose(2, 2, 0)).resetOdometry(true).to(6, 2).to(6, 4))
                .runWhile(Condition.when(() -> flag[0]), () -> starts[0]++, () -> ends[0]++)
                .run(Condition.near(new Translation2d(6, 2), Meters.of(0.3)), () -> note("near"));
        auto.start();
        for (loop = 0; loop < MAX_LOOPS && !auto.isFinished(); loop++) {
            flag[0] = (loop / 10) % 2 == 1;
            Tempo.update();
            harness.advance();
        }
        assertTrue(auto.isFinished());
        assertTrue(starts[0] >= 2);
        assertEquals(starts[0], ends[0]);
        assertEquals(List.of("near"), names());
    }

    @Test
    void aRunWhileRefusesAMomentCondition() throws IOException {
        Composer route = Composer.startAt(wpiPose(2, 2, 0)).to(4, 2);
        IllegalArgumentException thrown = assertThrows(IllegalArgumentException.class,
            () -> route.runWhile(Condition.progress(0.5), () -> { }));
        assertEquals(message("runWhileState").replace("{kind}", "a progress"),
            thrown.getMessage());
    }

    @Test
    void nearIsMirroredWithTheRouteOnRed() {
        alliance = Alliance.RED;
        // authored for blue toward (8, 2); on red the robot drives to (12, 18).
        harness.place(wpiPose(18, 18, Math.PI));
        Composer route = Composer.startAt(wpiPose(2, 2, 0)).resetOdometry(true)
            .originAlliance(Alliance.BLUE)
            .to(8, 2)
                .run(Condition.near(new Translation2d(8, 2), Meters.of(1)), () -> note("near"))
                .runWhile(Condition.near(new Pose2d(8, 2, new Rotation2d()), Meters.of(1)),
                    () -> note("whileNear"));
        runToEnd(route);
        assertEquals(12.0, harness.pose().getX(), 0.1, "the route ran mirrored");
        assertTrue(names().contains("near"), "near fired at the mirrored point");
        assertTrue(names().contains("whileNear"));
    }

    @Test
    void aCancelledStartedAutoLogsItsStateCancelled() {
        List<com.tempo.logging.TempoState> states = new ArrayList<>();
        com.tempo.logging.TempoLogging.state(states::add).apply();
        try {
            Setlist auto = Setlist.named("cancelled")
                .drive(Composer.startAt(wpiPose(2, 2, 0)).resetOdometry(true).to(12, 2));
            auto.start();
            for (loop = 0; loop < 20; loop++) {
                Tempo.update();
                harness.advance();
            }
            assertEquals(com.tempo.TempoAuto.Phase.DRIVING, states.get(states.size() - 1).phase());
            auto.cancel();
            assertEquals(new com.tempo.logging.TempoState("cancelled", 0, 0,
                com.tempo.TempoAuto.Phase.CANCELLED), states.get(states.size() - 1));
        } finally {
            com.tempo.logging.TempoLogging.off();
        }
    }

    @Test
    void aRunEndedEarlyByItsSetlistLogsItsStateDone() {
        for (boolean giveUp : new boolean[] {false, true}) {
            List<com.tempo.logging.TempoState> states = new ArrayList<>();
            com.tempo.logging.TempoLogging.state(states::add).apply();
            try {
                harness.place(wpiPose(2, 2, 0));
                Setlist auto = Setlist.named(giveUp ? "gave up" : "ended")
                    .drive(Composer.startAt(wpiPose(2, 2, 0)).resetOdometry(true).to(12, 2));
                if (giveUp) {
                    auto.giveUpAfter(Seconds.of(0.4));
                } else {
                    auto.endWhen(() -> loop >= 20);
                }
                auto.then(() -> note("next"));
                runToEnd(auto);
                for (com.tempo.logging.TempoState state : states) {
                    assertFalse(state.phase() == com.tempo.TempoAuto.Phase.CANCELLED,
                        states.toString());
                }
                assertEquals(com.tempo.TempoAuto.Phase.DONE, states.get(states.size() - 1).phase(),
                    states.toString());
            } finally {
                com.tempo.logging.TempoLogging.off();
            }
        }
    }

    /**
     * with no command scheduler, a run whose connecting drive fails starts its runOnFailure,
     * does not drive its route, skips its runAfter, and the Setlist goes on to its next step.
     */
    @Test
    void aFailedConnectingDriveFailsItsRunWithoutTheScheduler() {
        harness.place(wpiPose(2, 2, 0));
        // the second route's own avoid region covers its start, so the drive there has no
        // route
        Composer second = Composer.startAt(wpiPose(8, 2, 0))
            .avoid(com.tempo.Region.rectangle(7.5, 1.5, 8.5, 2.5)).to(10, 2);
        Setlist auto = Setlist.named("failed join")
            .drive(Composer.startAt(wpiPose(2, 2, 0)).resetOdometry(true).to(4, 2))
            .drive(second).runOnFailure(() -> note("recover")).runAfter(() -> note("after"))
            .then(() -> note("next"));
        runToEnd(auto);
        assertEquals(List.of("recover", "next"), names());
        assertTrue(harness.pose().getX() < 5.0, "the route drove: " + harness.pose());
    }

    @Test
    void aRunEndedEarlyOnItsConnectingDriveLogsItsStateDone() {
        for (boolean giveUp : new boolean[] {false, true}) {
            List<com.tempo.logging.TempoState> states = new ArrayList<>();
            com.tempo.logging.TempoLogging.state(states::add).apply();
            try {
                harness.place(wpiPose(2, 2, 0));
                Setlist auto = Setlist.named(giveUp ? "gave up" : "ended")
                    .drive(Composer.startAt(wpiPose(2, 2, 0)).resetOdometry(true).to(4, 2))
                    .drive(Composer.startAt(wpiPose(4, 6, 0)).to(6, 6));
                if (giveUp) {
                    auto.giveUpAfter(Seconds.of(0.3));
                } else {
                    // only the connecting drive from (4, 2) to (4, 6) crosses y = 3.
                    auto.endWhen(() -> harness.pose().getY() > 3.0);
                }
                runToEnd(auto);
                assertTrue(harness.pose().getY() < 5.5, "the run ended on its connecting drive");
                for (com.tempo.logging.TempoState state : states) {
                    assertFalse(state.phase() == com.tempo.TempoAuto.Phase.CANCELLED,
                        states.toString());
                }
                assertEquals(com.tempo.TempoAuto.Phase.DONE, states.get(states.size() - 1).phase(),
                    states.toString());
            } finally {
                com.tempo.logging.TempoLogging.off();
            }
        }
    }

    @Test
    void finallyDoRunsWhenTheSetlistIsInterrupted() {
        Setlist auto = Setlist.named("finally")
            .then(() -> note("start"))
            .wait(Seconds.of(10))
            .finallyDo(() -> note("cleanup"));
        auto.start();
        for (loop = 0; loop < 20; loop++) {
            Tempo.update();
            harness.advance();
        }
        assertEquals(List.of("start"), names());
        auto.cancel();
        assertEquals(List.of("start", "cleanup"), names());
    }

    @Test
    void finallyDoRunsWhenTheSetlistFinishes() {
        Setlist auto = Setlist.named("finished")
            .then(() -> note("a"))
            .finallyDo(() -> note("cleanup"))
            .finallyDo(() -> note("second"));
        runToEnd(auto);
        assertEquals(List.of("a", "cleanup", "second"), names());
    }

    @Test
    void aSetlistRunsAsAHookAfterAWaypointAndAtAFraction() {
        boolean[] shooting = {false};
        Setlist shot = new Setlist()
            .then(() -> {
                note("shoot");
                shooting[0] = true;
            })
            .waitUntil(() -> shooting[0])
            .wait(Seconds.of(0.2))
            .then(() -> note("idle"))
            .finallyDo(() -> note("finally"));
        Composer route = Composer.startAt(wpiPose(2, 2, 0)).resetOdometry(true)
            .to(4, 2).runAfter(shot).runAfter(() -> note("leave"))
            .to(6, 2);
        runToEnd(route);
        assertEquals(List.of("shoot", "idle", "finally", "leave"), names());
        assertTrue(loopOf("idle") - loopOf("shoot") >= 10, "the wait inside the hook held it");
    }

    @Test
    void aSetlistThatDrivesIsRefusedAsAHook() throws IOException {
        Setlist drives = new Setlist().drive(Composer.startAt(wpiPose(4, 2, 0)).to(5, 2));
        Composer route = Composer.startAt(wpiPose(2, 2, 0)).resetOdometry(true)
            .to(4, 2).runAfter(drives);
        IllegalArgumentException thrown =
            assertThrows(IllegalArgumentException.class, route::start);
        assertEquals(message("hookDrives").replace("{hook}", "runAfter")
            .replace("{what}", "a drive of the route from (4.00, 2.00)"), thrown.getMessage());
    }

    @Test
    void anUnnamedSetlistStaysOffTheChooser() {
        Setlist piece = new Setlist().then(() -> { });
        Setlist auto = Setlist.named("Named auto").then(piece);
        assertTrue(TempoAutos.names().contains("Named auto"));
        assertFalse(TempoAutos.names().contains("Setlist"), "a piece never registers");
        assertEquals(List.of("Named auto"), TempoAutos.names());
        runToEnd(auto);
    }

    @Test
    void aWindowTakesAStartActionAlone() {
        Composer route = Composer.startAt(wpiPose(2, 2, 0)).resetOdometry(true).to(6, 2)
            .run(0.2, 0.6, () -> note("deploy"), null);
        runToEnd(route);
        assertEquals(List.of("deploy"), names());
    }

    /** a subsystem that counts how many commands its factory made. */
    private static final class Shooter implements Subsystem {
        int made;

        Command shootCommand() {
            made++;
            return edu.wpi.first.wpilibj2.command.Commands.runOnce(() -> { }, this);
        }

        @Override public String getName() { return "Shooter"; }
    }

    @Test
    void combiningAMomentIsRefused() throws IOException {
        JsonArray refusals = table().getAsJsonObject("refusals").getAsJsonArray("combine");
        for (JsonElement element : refusals) {
            JsonObject entry = element.getAsJsonObject();
            Condition moment = switch (entry.get("kind").getAsString()) {
                case "progress" -> Condition.progress(0.5);
                case "remaining" -> Condition.remaining(Meters.of(1));
                case "passed" -> Condition.passed("x");
                case "entered" -> Condition.entered("x");
                case "exited" -> Condition.exited("x");
                default -> Condition.always();
            };
            String expected = message("notAState")
                .replace("{kind}", entry.get("words").getAsString());
            IllegalArgumentException thrown = assertThrows(IllegalArgumentException.class,
                () -> Condition.when(() -> true).and(moment));
            assertEquals(expected, thrown.getMessage());
            assertThrows(IllegalArgumentException.class, moment::not);
        }
    }
}
