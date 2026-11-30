package com.tempo;

import static edu.wpi.first.units.Units.Meters;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;

import com.google.gson.JsonArray;
import com.google.gson.JsonElement;
import com.google.gson.JsonObject;
import com.google.gson.JsonParser;
import edu.wpi.first.math.geometry.Translation2d;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.Map;
import org.junit.jupiter.api.Test;

/**
 * {@link Condition#near} and the and, or and not combinations reach the core as the trees of
 * {@code conditions} in {@code tests/fixtures/api/commandWorkflow.json}, which the core's own
 * test replays to decide each case.
 */
class ConditionStateTest {
    private static final Path TABLE = Path.of("../tests/fixtures/api/commandWorkflow.json");

    private static final java.util.Map<String, java.util.function.BooleanSupplier> CHECKS =
        new java.util.HashMap<>();

    private static JsonObject table() throws IOException {
        return JsonParser.parseString(Files.readString(TABLE)).getAsJsonObject();
    }

    /** the condition a case's tree writes, its when leaves answering from {@code predicates}. */
    private static Condition build(JsonObject tree, JsonObject predicates) {
        if (tree.has("near")) {
            JsonArray at = tree.getAsJsonArray("near");
            return Condition.near(new Translation2d(at.get(0).getAsDouble(), at.get(1).getAsDouble()),
                Meters.of(tree.get("distanceM").getAsDouble()));
        }
        if (tree.has("inside")) return Condition.inside(tree.get("inside").getAsString());
        if (tree.has("matchTime")) {
            return Condition.matchTime(edu.wpi.first.units.Units.Seconds.of(
                tree.get("matchTime").getAsDouble()));
        }
        if (tree.has("when")) {
            // one name is one check object, read wherever the tree names it.
            String name = tree.get("when").getAsString();
            return Condition.when(CHECKS.computeIfAbsent(predicates.toString() + name,
                key -> () -> predicates.get(name).getAsBoolean()));
        }
        if (tree.has("not")) return build(tree.getAsJsonObject("not"), predicates).not();
        String op = tree.has("and") ? "and" : "or";
        JsonArray parts = tree.getAsJsonArray(op);
        Condition all = build(parts.get(0).getAsJsonObject(), predicates);
        for (int i = 1; i < parts.size(); i++) {
            Condition next = build(parts.get(i).getAsJsonObject(), predicates);
            all = op.equals("and") ? all.and(next) : all.or(next);
        }
        return all;
    }

    /** the table's tree with its named when leaves numbered in the order they first appear. */
    private static JsonElement slotted(JsonElement tree, java.util.List<String> names) {
        if (tree.isJsonObject()) {
            JsonObject node = tree.getAsJsonObject();
            if (node.has("when")) {
                String name = node.get("when").getAsString();
                if (!names.contains(name)) names.add(name);
                JsonObject slot = new JsonObject();
                slot.addProperty("when", names.indexOf(name));
                return slot;
            }
            JsonObject copy = new JsonObject();
            for (Map.Entry<String, JsonElement> entry : node.entrySet()) {
                copy.add(entry.getKey(), slotted(entry.getValue(), names));
            }
            return copy;
        }
        if (tree.isJsonArray()) {
            JsonArray copy = new JsonArray();
            for (JsonElement item : tree.getAsJsonArray()) copy.add(slotted(item, names));
            return copy;
        }
        return tree;
    }

    /**
     * every case of the shared table goes to the core as the tree the table writes, with its
     * when leaves in slots in written order; the core's own test of the same table decides
     * whether each holds.
     */
    @Test
    void theSharedCasesGoToTheCoreAsWritten() throws IOException {
        JsonObject conditions = table().getAsJsonObject("conditions");
        for (JsonElement element : conditions.getAsJsonArray("cases")) {
            JsonObject entry = element.getAsJsonObject();
            JsonObject predicates = entry.getAsJsonObject("predicates");
            Condition condition = build(entry.getAsJsonObject("condition"), predicates);
            java.util.List<java.util.function.BooleanSupplier> slots = new java.util.ArrayList<>();
            JsonObject tree = condition.tree(slots);
            java.util.List<String> names = new java.util.ArrayList<>();
            JsonElement expected = slotted(entry.getAsJsonObject("condition"), names);
            String name = entry.get("name").getAsString();
            assertEquals(JsonParser.parseString(expected.toString()),
                JsonParser.parseString(tree.toString()), name);
            assertEquals(names.size(), slots.size(), name);
            for (int i = 0; i < names.size(); i++) {
                assertEquals(predicates.get(names.get(i)).getAsBoolean(),
                    slots.get(i).getAsBoolean(), name + " slot " + i);
            }
        }
    }

    @Test
    void aCombinationGoesToTheCoreAsATree() {
        Condition near = Condition.near(new Translation2d(1, 1), Meters.of(1));
        assertEquals("TREE", near.wireKind());
        assertEquals("TREE", near.and(Condition.inside("z")).wireKind());
        assertEquals("INSIDE", Condition.inside("z").wireKind());
    }

    @Test
    void aNearDistanceMustBePositive() throws IOException {
        String template = table().getAsJsonObject("messages").get("nearDistance").getAsString();
        for (Map.Entry<Double, String> bad : Map.of(0.0, "0.0", -1.0, "-1.0").entrySet()) {
            IllegalArgumentException thrown = assertThrows(IllegalArgumentException.class,
                () -> Condition.near(new Translation2d(1, 1), Meters.of(bad.getKey())));
            assertEquals(template.replace("{value}", bad.getValue()), thrown.getMessage());
        }
    }
}
