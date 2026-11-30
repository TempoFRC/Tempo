package com.tempo.wpi;

import static com.tempo.TestPoses.wpiPose;


import edu.wpi.first.math.geometry.Pose2d;

import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.Seconds;
import static org.junit.jupiter.api.Assertions.*;

import com.google.gson.JsonArray;
import com.google.gson.JsonElement;
import com.google.gson.JsonObject;
import com.google.gson.JsonParser;
import com.tempo.Composer;
import com.tempo.Condition;
import com.tempo.Tempo;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.Subsystem;
import java.io.ByteArrayOutputStream;
import java.io.IOException;
import java.io.PrintStream;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.Map;
import java.util.function.BooleanSupplier;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.function.Executable;

/**
 * the refusals a Setlist's authoring verbs and its freeze give, and the freeze's console
 * notices, read from the table the Python and C++ bindings are tested against as well: all
 * three say the same thing and throw the class the table's error kind names.
 */
class SetlistMessagesTest {
    private static final Path TABLE = Path.of("../tests/fixtures/api/setlistMessages.json");
    private static final Map<String, Class<? extends RuntimeException>> KINDS = Map.of(
        "argument", IllegalArgumentException.class,
        "state", IllegalStateException.class,
        "type", IllegalArgumentException.class,
        "missing", NullPointerException.class);
    private static JsonObject table;
    private static JsonObject callTime;
    private final Subsystem drive = new Subsystem() {};

    @BeforeEach
    void setUp() throws IOException {
        SetlistTest.configureTempoForTesting();
        Setlist.resetForTesting();
        Setlist.configure(drive, Pose2d::new, p -> {}, s -> {});
        table = JsonParser.parseString(Files.readString(TABLE)).getAsJsonObject();
        callTime = table.getAsJsonObject("callTime");
        // these tests make several Setlists under one name; none is meant as a chooser entry.
        com.tempo.TempoAutos.autoRegister(false);
    }

    @AfterEach
    void tearDown() {
        Setlist.resetForTesting();
        Tempo.resetForTesting();
    }

    /** the table's kinds map to the classes this binding throws. */
    @Test
    void theErrorKindsNameJavasClasses() {
        JsonObject kinds = table.getAsJsonObject("errorKinds");
        assertEquals(KINDS.keySet(), kinds.keySet());
        for (Map.Entry<String, Class<? extends RuntimeException>> kind : KINDS.entrySet()) {
            assertEquals(kind.getValue().getSimpleName(),
                kinds.getAsJsonObject(kind.getKey()).get("java").getAsString());
        }
    }

    private static void refuses(JsonObject entry, Executable call) {
        refuses(entry, entry.get("message").getAsString(), call);
    }

    /** {@code call} throws exactly the class of {@code entry}'s kind, with {@code message}. */
    private static void refuses(JsonObject entry, String message, Executable call) {
        Throwable error = assertThrows(Throwable.class, call);
        assertEquals(KINDS.get(entry.get("error").getAsString()), error.getClass(),
            "for " + message);
        assertEquals(message, error.getMessage());
    }

    private static JsonObject entry(String key) {
        return callTime.getAsJsonObject(key);
    }

    private static Composer route() {
        return Composer.startAt(wpiPose(1, 2, 0)).to(new Translation2d(3, 2));
    }

    /**
     * a Setlist or a one-route auto run before {@code Setlist.configure(...)} bound a
     * drivetrain names the missing call in this binding's spelling.
     */
    @Test
    void aRunBeforeConfigureNamesTheMissingCall() {
        JsonObject entry = table.getAsJsonObject("use").getAsJsonObject("unconfigured");
        String message = entry.getAsJsonObject("message").get("java").getAsString();
        Setlist.resetForTesting();
        com.tempo.TempoAutos.autoRegister(false);
        refuses(entry, message, () -> Setlist.named("Unbound").drive(route()).command());
        refuses(entry, message, () -> route().schedule());
    }

    @Test
    void aRunsCommandsFollowADrive() {
        Command command = Commands.none();
        Setlist auto = Setlist.named("no drive");
        refuses(entry("noDrive"), () -> auto.run(0, 1, command));
        refuses(entry("noDrive"), () -> auto.at(1));
        refuses(entry("noDrive"), () -> auto.then(command).runAfter(command));
        refuses(entry("noDrive"),
            () -> Setlist.named("after wait").wait(Seconds.of(1)).run(0.5, command));
    }

    /** a verb's missing argument is named only once its Setlist has a drive to add it to. */
    @Test
    void aRunsCommandWithNoDriveNamesTheDriveFirst() {
        refuses(entry("noDrive"), () -> Setlist.named("no drive").giveUpAfter(null));
        refuses(entry("noDrive"), () -> Setlist.named("no drive").run(0, 1, (Command) null));
        refuses(entry("noDrive"), () -> Setlist.named("no drive").endWhen(null));
    }

    @Test
    void aFrozenSetlistTakesNoMoreSteps() {
        Command command = Commands.none();
        Setlist frozen = Setlist.named("frozen").then(command);
        frozen.freezeForTesting();
        refuses(entry("frozen"), () -> frozen.then(command));
        refuses(entry("frozen"), () -> frozen.drive(route()));
        refuses(entry("frozen"), () -> frozen.wait(Seconds.of(1)));
        refuses(entry("frozen"), () -> frozen.parallel(command, Commands.none()));
    }

    @Test
    void aWaitIsFiniteAndNotNegative() {
        refuses(entry("waitDuration"), () -> Setlist.named("w").wait(Seconds.of(-0.01)));
        refuses(entry("waitDuration"), () -> Setlist.named("w").wait(Seconds.of(Double.NaN)));
        refuses(entry("waitDuration"),
            () -> Setlist.named("w").wait(Seconds.of(Double.POSITIVE_INFINITY)));
        refuses(entry("waitMissing"), () -> Setlist.named("w").wait(null));
        // a plain number is seconds, and is checked the same way.
        refuses(entry("waitDuration"), () -> Setlist.named("w").wait(-1));
        refuses(entry("waitDuration"), () -> Setlist.named("w").wait(-0.01));
        refuses(entry("waitDuration"), () -> Setlist.named("w").wait(Double.NaN));
        refuses(entry("waitDuration"), () -> Setlist.named("w").wait(Double.POSITIVE_INFINITY));
    }

    @Test
    void waypointsCountFromOne() {
        refuses(entry("atFromOne"), () -> Setlist.named("at").drive(route()).at(0));
        refuses(entry("atFromOne"), () -> Step.drive(route()).at(0));
    }

    @Test
    void aConditionOnOneLegNeedsALeg() {
        Command command = Commands.none();
        Map<String, Condition> conditions = Map.of(
            "remaining", Condition.remaining(Meters.of(1)),
            "passed", Condition.passed("x"),
            "entered", Condition.entered("x"),
            "exited", Condition.exited("x"));
        JsonObject expected = callTime.getAsJsonObject("legOnlyCondition");
        assertEquals(conditions.keySet(), expected.keySet());
        for (Map.Entry<String, JsonElement> item : expected.entrySet()) {
            Condition condition = conditions.get(item.getKey());
            JsonObject entry = item.getValue().getAsJsonObject();
            refuses(entry, () -> Setlist.named("whole").drive(route()).run(condition, command));
            refuses(entry, () -> Step.drive(route()).run(condition, command));
        }
        refuses(entry("always"),
            () -> Setlist.named("always").drive(route()).run(Condition.always(), command));
        refuses(entry("always"),
            () -> Setlist.named("always leg").drive(route()).at(1).run(Condition.always(), command));
        // progress on the whole run is a fraction of the whole drive's path distance.
        assertDoesNotThrow(
            () -> Setlist.named("whole").drive(route()).run(Condition.progress(0.5), command));
        assertDoesNotThrow(() -> Step.drive(route()).run(Condition.progress(0.5), command));
    }

    @Test
    void otherwiseFollowsWhen() {
        Command command = Commands.none();
        refuses(entry("otherwiseAfterWhen"), () -> Setlist.named("o").otherwise(command));
        refuses(entry("otherwiseAfterWhen"),
            () -> Setlist.named("o").when(() -> true, command).then(command).otherwise(command));
        refuses(entry("otherwiseAfterWhen"),
            () -> Setlist.named("o").when(() -> true, command).otherwise(command).otherwise(command));
    }

    @Test
    void whenTakesAMatchTimeOrAWhenCondition() {
        Command command = Commands.none();
        Map<String, Condition> conditions = Map.of(
            "progress", Condition.progress(0.5),
            "remaining", Condition.remaining(Meters.of(1)),
            "passed", Condition.passed("x"),
            "entered", Condition.entered("x"),
            "exited", Condition.exited("x"),
            "inside", Condition.inside("x"),
            "near", Condition.near(new Translation2d(1.0, 1.0), Meters.of(2))
                .and(() -> true),
            "always", Condition.always());
        JsonObject expected = callTime.getAsJsonObject("whenCondition");
        assertEquals(conditions.keySet(), expected.keySet());
        for (Map.Entry<String, JsonElement> item : expected.entrySet()) {
            Condition condition = conditions.get(item.getKey());
            refuses(item.getValue().getAsJsonObject(),
                () -> Setlist.named("w").when(condition, command));
        }
    }

    /** a condition error comes before the frozen check, as every binding orders them. */
    @Test
    void aFrozenSetlistStillNamesABadCondition() {
        Command command = Commands.none();
        Setlist frozen = Setlist.named("frozen").then(command);
        frozen.freezeForTesting();
        refuses(callTime.getAsJsonObject("whenCondition").getAsJsonObject("progress"),
            () -> frozen.when(Condition.progress(0.5), command));
        refuses(entry("whenMissingCheck"), () -> frozen.when((BooleanSupplier) null, command));
    }

    @Test
    void aCheckAndAPredicateMustBeGiven() {
        Command command = Commands.none();
        refuses(entry("whenMissingCheck"),
            () -> Setlist.named("m").when((BooleanSupplier) null, command));
        refuses(entry("whenMissingCheck"), () -> Setlist.named("m").when((Condition) null, command));
        refuses(entry("conditionMissingPredicate"), () -> Condition.when(null));
    }

    @Test
    void aStepIsAPathACommandASetlistOrAStepDrive() {
        JsonObject prefix = entry("stepTypePrefix");
        refuses(prefix, prefix.get("message").getAsString() + "java.lang.Integer",
            () -> Setlist.named("t").parallel(route(), 3));
    }

    @Test
    void aGiveUpTimeIsPositive() {
        refuses(entry("giveUp"), () -> Setlist.named("g").drive(route()).giveUpAfter(Seconds.of(0)));
        refuses(entry("giveUp"),
            () -> Step.drive(route()).at(1).giveUpAfter(Seconds.of(Double.NaN)));
    }

    @Test
    void aStepOnceInAnAutoTakesNoMoreCommands() {
        Command command = Commands.none();
        DriveStep step = Step.drive(route()).run(0, 1, command);
        Setlist.named("first").parallel(step, Commands.none());
        refuses(entry("stepLocked"), () -> step.runAfter(command));
        refuses(entry("stepLocked"), () -> step.at(1));
        assertDoesNotThrow(() -> Setlist.named("again").race(step, Commands.none()));
        DriveStep branched = Step.drive(route());
        Setlist.named("branch").when(() -> true, branched);
        refuses(entry("stepLocked"), () -> branched.run(0.5, command));
    }

    /** a pass the verb refuses leaves the step as it was: it can still take commands. */
    @Test
    void aRefusedPassLeavesTheStepEditable() {
        Command command = Commands.none();
        Setlist frozen = Setlist.named("frozen").then(command);
        frozen.freezeForTesting();
        DriveStep step = Step.drive(route());
        assertThrows(IllegalStateException.class, () -> frozen.parallel(step, Commands.none()));
        assertThrows(IllegalArgumentException.class,
            () -> Setlist.named("x").parallel(step, "nope"));
        assertThrows(IllegalStateException.class, () -> frozen.when(() -> true, step));
        assertDoesNotThrow(() -> step.run(0, 1, command));
        Setlist.named("taken").parallel(step, Commands.none());
        refuses(entry("stepLocked"), () -> step.runAfter(command));
    }

    /** a missing argument is refused in the same words by every binding that can take one. */
    @Test
    void aMissingArgumentIsNamed() {
        Command command = Commands.none();
        refuses(entry("blankName"), () -> Setlist.named(null));
        refuses(entry("blankName"), () -> Setlist.named(" "));
        refuses(entry("pathMissing"), () -> Setlist.named("p").drive(null));
        refuses(entry("pathMissing"), () -> Step.drive(null));
        Setlist driving = Setlist.named("c").drive(route());
        refuses(entry("commandMissing"), () -> driving.runBefore((Command) null));
        refuses(entry("commandMissing"), () -> driving.run(0, 1, (Command) null));
        refuses(entry("commandMissing"), () -> driving.runAfter((Command) null));
        refuses(entry("commandMissing"), () -> driving.runOnFailure((Command) null));
        refuses(entry("commandMissing"),
            () -> driving.run(Condition.matchTime(Seconds.of(1)), (Command) null));
        refuses(entry("commandMissing"), () -> Step.drive(route()).run(0, 1, (Command) null));
        refuses(entry("conditionMissing"), () -> driving.run(null, command));
        refuses(entry("conditionMissing"), () -> Step.drive(route()).run(null, command));
        refuses(entry("checkMissing"), () -> driving.endWhen(null));
        refuses(entry("checkMissing"), () -> Step.drive(route()).endWhen(null));
        refuses(entry("giveUpMissing"), () -> driving.giveUpAfter(null));
        refuses(entry("giveUpMissing"), () -> Step.drive(route()).giveUpAfter(null));
        refuses(entry("runMissing"), () -> Setlist.named("r").then((Command) null));
        refuses(entry("runMissing"), () -> Setlist.named("r").then((Setlist) null));
        JsonObject prefix = entry("stepTypePrefix");
        refuses(prefix, prefix.get("message").getAsString() + "null",
            () -> Setlist.named("m").parallel(route(), null));
    }

    @Test
    void aWaypointThePathDoesNotHaveFailsTheFreezeNamingThePathAndItsWaypoints() {
        for (JsonElement element : table.getAsJsonObject("freeze").getAsJsonArray("atOutOfRange")) {
            JsonObject item = element.getAsJsonObject();
            Composer path = path(item);
            int leg = item.get("at").getAsInt();
            Setlist auto = Setlist.named("legs").drive(path).at(leg).run(0, 1, Commands.none());
            refuses(item, auto::freezeForTesting);
            assertFalse(path.isFrozen(), "a refused freeze froze the path");
            Setlist grouped = Setlist.named("grouped")
                .parallel(Step.drive(path).at(leg).runAfter(Commands.none()), Commands.none());
            refuses(item, grouped::freezeForTesting);
        }
    }

    /** the console line a scope's recovery and runAfter sharing a subsystem print at freeze. */
    @Test
    void aRecoveryAndARunAfterSharingASubsystemAreNamedAtFreeze() {
        JsonArray cases = table.getAsJsonObject("freezeNotices").getAsJsonArray("recoveryAfterShared");
        for (JsonElement element : cases) {
            JsonObject item = element.getAsJsonObject();
            Subsystem[] subsystems = new Subsystem[item.getAsJsonArray("subsystems").size()];
            for (int i = 0; i < subsystems.length; i++) {
                subsystems[i] = named(item.getAsJsonArray("subsystems").get(i).getAsString());
            }
            Command recovery = requiring(item.get("recovery").getAsString(), subsystems);
            Command after = requiring(item.get("after").getAsString(), subsystems);
            Setlist auto = Setlist.named("notice").drive(path(item));
            if (item.get("scope").getAsString().equals("leg")) {
                auto.at(item.get("leg").getAsInt());
            }
            auto.runOnFailure(recovery).runAfter(after);
            String console = captureErr(auto::freezeForTesting);
            assertEquals(item.get("message").getAsString() + System.lineSeparator(), console);
        }
    }

    private static Composer path(JsonObject item) {
        JsonArray start = item.getAsJsonArray("start");
        Composer path = Composer.startAt(
            wpiPose(start.get(0).getAsDouble(), start.get(1).getAsDouble(), 0));
        for (JsonElement target : item.getAsJsonArray("targets")) {
            JsonArray xy = target.getAsJsonArray();
            path.to(new Translation2d(xy.get(0).getAsDouble(), xy.get(1).getAsDouble()));
        }
        return path;
    }

    private static Subsystem named(String name) {
        return new Subsystem() { @Override public String getName() { return name; } };
    }

    private static Command requiring(String name, Subsystem... subsystems) {
        Command command = new Command() {};
        command.setName(name);
        command.addRequirements(subsystems);
        return command;
    }

    private static String captureErr(Runnable body) {
        PrintStream original = System.err;
        ByteArrayOutputStream buffer = new ByteArrayOutputStream();
        System.setErr(new PrintStream(buffer, true, StandardCharsets.UTF_8));
        try {
            body.run();
            // console lines print from the console thread, after the body returns
            com.tempo.internal.TempoConsole.flush();
        } finally {
            System.setErr(original);
        }
        return buffer.toString(StandardCharsets.UTF_8);
    }
}
