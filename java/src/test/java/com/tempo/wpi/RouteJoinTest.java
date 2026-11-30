package com.tempo.wpi;

import com.tempo.internal.CorePose;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;

import com.google.gson.JsonArray;
import com.google.gson.JsonElement;
import com.google.gson.JsonObject;
import com.google.gson.JsonParser;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import org.junit.jupiter.api.Test;

/**
 * the join test a later route runs as it starts. The cases are shared with the Python and C++
 * bindings, so the three decide every join the same way.
 */
class RouteJoinTest {
    private static final Path CASES = Path.of("../tests/fixtures/sequencing/routeJoins.json");

    @Test
    void everySharedCaseDecidesAsRecorded() throws IOException {
        JsonObject fixture = JsonParser.parseString(Files.readString(CASES)).getAsJsonObject();
        JsonArray defaults = fixture.getAsJsonArray("defaultTolerance");
        JsonArray cases = fixture.getAsJsonArray("cases");
        assertFalse(cases.isEmpty());
        for (JsonElement element : cases) {
            JsonObject c = element.getAsJsonObject();
            // no route before the join: the default arrival tolerance applies.
            JsonArray tolerance = c.get("previous").isJsonNull()
                ? defaults : c.getAsJsonArray("previous");
            double[] flow = null;
            if (c.has("flow")) {
                JsonObject flowing = c.getAsJsonObject("flow");
                JsonArray travel = flowing.getAsJsonArray("travel");
                flow = new double[] {component(travel.get(0)), component(travel.get(1)), 0.0,
                    flowing.get("reachM").getAsDouble()};
            }
            assertEquals(c.get("connect").getAsBoolean(),
                RouteJoin.needsConnector(pose(c.getAsJsonArray("live")),
                    pose(c.getAsJsonArray("start")), c.get("compareHeading").getAsBoolean(),
                    c.get("differential").getAsBoolean(),
                    tolerance.get(0).getAsDouble(), tolerance.get(1).getAsDouble(), flow),
                c.get("name").getAsString());
        }
    }

    @Test
    void everySharedHeadingCaseDecidesAsRecorded() throws IOException {
        JsonObject fixture = JsonParser.parseString(Files.readString(CASES)).getAsJsonObject();
        JsonArray cases = fixture.getAsJsonArray("headingCompared");
        assertFalse(cases.isEmpty());
        for (JsonElement element : cases) {
            JsonObject c = element.getAsJsonObject();
            String previous = c.get("previousEnd").getAsString();
            String next = c.get("nextStart").getAsString();
            assertEquals(c.get("compareHeading").getAsBoolean(),
                RouteJoin.comparesHeading(!previous.equals("dynamic"), next.equals("free")),
                previous + " -> " + next);
        }
    }

    private static CorePose pose(JsonArray values) {
        return new CorePose(component(values.get(0)), component(values.get(1)),
            component(values.get(2)));
    }

    /** a pose component: a number, or "inf", "-inf" or "nan", which JSON cannot spell. */
    private static double component(JsonElement value) {
        if (value.getAsJsonPrimitive().isString()) {
            return switch (value.getAsString()) {
                case "inf" -> Double.POSITIVE_INFINITY;
                case "-inf" -> Double.NEGATIVE_INFINITY;
                default -> Double.NaN;
            };
        }
        return value.getAsDouble();
    }
}
