package com.tempo;

import com.tempo.config.TestConfigs;
import static com.tempo.testcommands.TestCommands.*;

import static com.tempo.TestPoses.wpiPose;

import com.tempo.internal.CorePose;
import edu.wpi.first.math.geometry.Pose2d;

import static org.junit.jupiter.api.Assertions.*;

import com.google.gson.JsonArray;
import com.google.gson.JsonElement;
import com.google.gson.JsonObject;
import com.google.gson.JsonParser;
import com.tempo.config.RobotFootprint;
import com.tempo.config.TempoConfig;
import com.tempo.internal.ComposerAccess;
import com.tempo.internal.FreezeTransaction;
import com.tempo.wpi.Setlist;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.units.Units;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.Subsystem;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.function.BooleanSupplier;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

/**
 * the planning input of a route occurrence that carries a Setlist run's own commands, pinned
 * by the fixture the Python and C++ bindings check as well: each merged leg's hooks, triggers,
 * end and give-up settings, failure deadline and inferred footprint as the core receives them,
 * and the footprint of the run's connecting drive.
 */
class MergedOccurrenceConformanceTest {
    private static final Path FIXTURE = Path.of("../tests/fixtures/planning/mergedOccurrences.json");
    private final Subsystem drive = new Subsystem() {};
    private final Map<String, Command> commands = new HashMap<>();

    @TempDir Path temp;

    @AfterEach
    void tearDown() {
        Setlist.resetForTesting();
        Tempo.resetForTesting();
    }

    @Test
    void mergedOccurrencesLowerToThePinnedPlanningInput() throws IOException {
        JsonObject fixture = JsonParser.parseString(Files.readString(FIXTURE)).getAsJsonObject();
        assertEquals("tempo.merged-occurrence/v1", fixture.get("schema").getAsString());
        Path pack = temp.resolve("pack.toml");
        Files.writeString(pack, fixture.get("packToml").getAsString());
        Tempo.configureForTesting(TestConfigs.exact(ReplanSettings.defaults(),
            TrajectoryConstraints.defaults(), FollowerGains.defaults(),
            RobotFootprint.circle(fixture.get("robotRadiusM").getAsDouble())), pack);
        Setlist.resetForTesting();
        Setlist.configure(drive, Pose2d::new, p -> {}, s -> {});
        for (Map.Entry<String, JsonElement> extension
                : fixture.getAsJsonObject("extensions").entrySet()) {
            JsonArray sides = extension.getValue().getAsJsonArray();
            Tempo.extensions().define(extension.getKey(), RobotExtension.rect(
                sides.get(0).getAsDouble(), sides.get(1).getAsDouble(),
                sides.get(2).getAsDouble(), sides.get(3).getAsDouble()));
        }
        for (Map.Entry<String, JsonElement> command
                : fixture.getAsJsonObject("commands").entrySet()) {
            Command made = Commands.none();
            commands.put(command.getKey(), made);
            if (command.getValue().isJsonObject()) {
                JsonObject effect = command.getValue().getAsJsonObject();
                Tempo.commands().bind(command.getKey(), made, effect.has("set")
                    ? CommandEffect.set(effect.get("set").getAsString())
                    : CommandEffect.whileRunning(effect.get("whileRunning").getAsString()));
            }
        }
        JsonArray from = fixture.getAsJsonArray("connectorFrom");
        CorePose connectorFrom = new CorePose(from.get(0).getAsDouble(), from.get(1).getAsDouble(),
            from.get(2).getAsDouble());

        for (JsonElement element : fixture.getAsJsonArray("cases")) {
            JsonObject item = element.getAsJsonObject();
            String name = item.get("name").getAsString();
            Composer path = path(item);
            JsonObject run = item.has("run") ? item.getAsJsonObject("run") : new JsonObject();
            ComposerAccess.Occurrence occurrence = ComposerAccess.prepare(path,
                new FreezeTransaction(), legHooks(run), effects(run)).occurrence();
            JsonObject expected = item.getAsJsonObject("expected");
            JsonArray segments = serializedSegments(occurrence);
            JsonArray wanted = expected.getAsJsonArray("segments");
            assertEquals(wanted.size(), segments.size(), name);
            for (int i = 0; i < wanted.size(); i++) {
                assertSegment(name + " leg " + (i + 1), wanted.get(i).getAsJsonObject(),
                    segments.get(i).getAsJsonObject());
            }
            JsonObject connector = serializedSegments(occurrence.connector(connectorFrom))
                .get(0).getAsJsonObject();
            assertEquals(expected.get("connectorExtension"), extension(connector),
                name + " connecting drive");
        }
    }

    private Composer path(JsonObject item) {
        JsonArray start = item.getAsJsonArray("start");
        Composer path = Composer.startAt(wpiPose(start.get(0).getAsDouble(),
            start.get(1).getAsDouble(), start.get(2).getAsDouble()));
        for (JsonElement element : item.getAsJsonArray("legs")) {
            JsonObject leg = element.getAsJsonObject();
            JsonArray target = leg.getAsJsonArray("target");
            path.to(new Translation2d(target.get(0).getAsDouble(), target.get(1).getAsDouble()));
            for (Command command : named(leg, "runBefore")) path.runBefore(command);
            for (ComposerAccess.RunTrigger trigger : triggers(leg)) {
                if (trigger.endFraction() != null) {
                    path.run(trigger.condition().progressFraction(), trigger.endFraction(),
                        trigger.command());
                } else {
                    path.run(trigger.condition(), trigger.command());
                }
            }
            for (Command command : named(leg, "runAfter")) path.runAfter(command);
            if (leg.has("endWhen")) path.endWhen(() -> false);
            if (leg.has("giveUpAfterS")) {
                path.giveUpAfter(Units.Seconds.of(leg.get("giveUpAfterS").getAsDouble()));
            }
            if (leg.has("runOnFailure")) {
                path.runOnFailure(commands.get(leg.get("runOnFailure").getAsString()));
            }
        }
        return path;
    }

    private List<ComposerAccess.LegHooks> legHooks(JsonObject run) {
        List<ComposerAccess.LegHooks> legs = new ArrayList<>();
        if (!run.has("legs")) return legs;
        BooleanSupplier never = () -> false;
        for (Map.Entry<String, JsonElement> entry : run.getAsJsonObject("legs").entrySet()) {
            JsonObject leg = entry.getValue().getAsJsonObject();
            legs.add(new ComposerAccess.LegHooks(Integer.parseInt(entry.getKey()) - 1,
                lifecycles(named(leg, "runBefore")), lifecycles(named(leg, "runAfter")),
                triggers(leg), leg.has("endWhen") ? never : null,
                leg.has("giveUpAfterS") ? leg.get("giveUpAfterS").getAsDouble() : null,
                leg.has("runOnFailure") ? lifecycle(commands.get(leg.get("runOnFailure").getAsString()))
                    : null));
        }
        return legs;
    }

    /** the whole-run commands as footprint inference reads them, as a Setlist run passes them. */
    private ComposerAccess.RunEffects effects(JsonObject run) {
        if (!run.has("whole")) return ComposerAccess.RunEffects.NONE;
        JsonObject whole = run.getAsJsonObject("whole");
        List<Command> during = new ArrayList<>();
        List<ComposerAccess.RunTrigger> driveTriggers = new ArrayList<>();
        for (ComposerAccess.RunTrigger trigger : triggers(whole)) {
            during.add(exported(trigger.command()));
            if (trigger.condition().kind() == Condition.Kind.PROGRESS) driveTriggers.add(trigger);
        }
        return new ComposerAccess.RunEffects(lifecycles(named(whole, "runBefore")), lifecycles(during),
            lifecycles(named(whole, "runAfter")), driveTriggers);
    }

    private List<Command> named(JsonObject scope, String key) {
        List<Command> named = new ArrayList<>();
        if (!scope.has(key)) return named;
        for (JsonElement name : scope.getAsJsonArray(key)) {
            named.add(commands.get(name.getAsString()));
        }
        return named;
    }

    private List<ComposerAccess.RunTrigger> triggers(JsonObject scope) {
        List<ComposerAccess.RunTrigger> triggers = new ArrayList<>();
        if (!scope.has("run")) return triggers;
        for (JsonElement element : scope.getAsJsonArray("run")) {
            JsonObject trigger = element.getAsJsonObject();
            Condition condition = trigger.has("from")
                ? Condition.progress(trigger.get("from").getAsDouble())
                : trigger.has("progress")
                ? Condition.progress(trigger.get("progress").getAsDouble())
                : Condition.matchTime(Units.Seconds.of(trigger.get("matchTime").getAsDouble()));
            triggers.add(new ComposerAccess.RunTrigger(condition,
                lifecycle(commands.get(trigger.get("command").getAsString())),
                trigger.has("to") ? trigger.get("to").getAsDouble() : null));
        }
        return triggers;
    }

    /** the segments of the route document a runtime of {@code occurrence} hands the core. */
    private static JsonArray serializedSegments(ComposerAccess.Occurrence occurrence) {
        try (TempoAuto runtime = occurrence.runtimeFactory().apply(null)) {
            String json = RouteSerializer.serialize(runtime.coordination().authoredStartPose(), runtime.alliance(),
                runtime.segmentsView(), Tempo.pack().defaultAvoidMask(), List.of(),
                runtime.preplanAhead());
            return JsonParser.parseString(json).getAsJsonObject().getAsJsonArray("segments");
        }
    }

    private static void assertSegment(String where, JsonObject wanted, JsonObject segment) {
        assertEquals(wanted.get("target"), segment.get("target"), where + " target");
        for (String list : List.of("runBefore", "runDuring", "runAfter")) {
            assertEquals(wanted.get(list).getAsInt(), segment.getAsJsonArray(list).size(),
                where + " " + list);
        }
        JsonArray wantedTriggers = wanted.getAsJsonArray("triggers");
        JsonArray triggers = segment.getAsJsonArray("triggers");
        assertEquals(wantedTriggers.size(), triggers.size(), where + " triggers");
        for (int i = 0; i < triggers.size(); i++) {
            JsonObject want = wantedTriggers.get(i).getAsJsonObject();
            JsonObject have = triggers.get(i).getAsJsonObject();
            for (String field : List.of("value", "mode", "declarationId", "endFraction")) {
                assertEquals(want.get(field), have.get(field), where + " trigger " + i + " " + field);
            }
        }
        assertEquals(wanted.get("hasUntil").getAsBoolean(), segment.get("hasUntil").getAsBoolean(),
            where + " hasUntil");
        for (String field : List.of("timeoutS", "failCaseTimeoutS")) {
            JsonElement want = wanted.get(field);
            assertEquals(want.isJsonNull() ? null : want.getAsDouble(),
                segment.has(field) ? segment.get(field).getAsDouble() : null, where + " " + field);
        }
        assertEquals(wanted.get("failCase").getAsBoolean(), segment.has("failCaseLabel"),
            where + " failCase");
        assertEquals(wanted.get("extension"), extension(segment), where + " extension");
    }

    /** a segment's extension as the fixture writes it: four sides, or null for none. */
    private static JsonElement extension(JsonObject segment) {
        return segment.has("extension") ? segment.get("extension")
            : com.google.gson.JsonNull.INSTANCE;
    }
}
