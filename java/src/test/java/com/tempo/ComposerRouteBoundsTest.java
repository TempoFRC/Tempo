package com.tempo;

import com.tempo.config.TestConfigs;
import static com.tempo.TestPoses.wpiPose;

import com.tempo.internal.CorePose;

import static org.junit.jupiter.api.Assertions.assertDoesNotThrow;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.google.gson.JsonArray;
import com.google.gson.JsonElement;
import com.google.gson.JsonObject;
import com.google.gson.JsonParser;
import com.tempo.config.RobotFootprint;
import com.tempo.config.TempoConfig;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

/**
 * route coordinates are bounded by the pack's own coordinate bounds, which depend on its
 * origin: a {@code fieldCenter} pack's field runs from {@code -L/2} to {@code L/2}. The
 * cases are tests/fixtures/api/routeBounds.json, which the Python and C++ suites read too.
 */
class ComposerRouteBoundsTest {
    private static final Path FIXTURE = Path.of("../tests/fixtures/api/routeBounds.json");

    @TempDir Path tempDirectory;

    @AfterEach
    void tearDown() {
        Tempo.resetForTesting();
    }

    private void usePack(JsonObject fixture, String name) throws IOException {
        StringBuilder toml = new StringBuilder();
        for (JsonElement line : fixture.getAsJsonObject("packs").getAsJsonArray(name)) {
            toml.append(line.getAsString()).append('\n');
        }
        Path pack = tempDirectory.resolve(name + ".toml");
        Files.writeString(pack, toml.toString());
        Tempo.resetForTesting();
        com.tempo.internal.LiveAlliance.sourceForTesting(() -> Alliance.BLUE);
        Tempo.configureForTesting(TestConfigs.exact(
            ReplanSettings.defaults(),
            TrajectoryConstraints.defaults(),
            FollowerGains.defaults(),
            RobotFootprint.circle(fixture.get("robotRadiusM").getAsDouble())), pack);
    }

    private static double[] point(JsonObject row, String key) {
        JsonArray values = row.getAsJsonArray(key);
        return new double[] {values.get(0).getAsDouble(), values.get(1).getAsDouble()};
    }

    @Test
    void everySharedCaseIsDecidedAsRecorded() throws IOException {
        JsonObject fixture = JsonParser.parseString(Files.readString(FIXTURE)).getAsJsonObject();
        String centerPhrase = fixture.getAsJsonObject("messages").get("fieldCenter").getAsString();
        JsonArray cases = fixture.getAsJsonArray("cases");
        assertFalse(cases.isEmpty());
        for (JsonElement element : cases) {
            JsonObject row = element.getAsJsonObject();
            String name = row.get("name").getAsString();
            String packName = row.get("pack").getAsString();
            usePack(fixture, packName);
            double[] start = point(row, "start");
            double[] target = row.has("target") ? point(row, "target") : null;
            Runnable author = () -> {
                Composer route = Composer.startAt(wpiPose(start[0], start[1], 0.0));
                if (target != null) {
                    route.to(target[0], target[1]);
                }
            };
            if (row.get("refused").isJsonNull()) {
                assertDoesNotThrow(author::run, name);
                continue;
            }
            String refused = row.get("refused").getAsString();
            IllegalArgumentException error =
                assertThrows(IllegalArgumentException.class, author::run, name);
            String message = error.getMessage();
            assertTrue(message.contains("route " + refused + " = "), name + ": " + message);
            assertTrue(message.contains("off the field"), name + ": " + message);
            assertEquals(packName.equals("fieldCenter"), message.contains(centerPhrase),
                name + ": " + message);
        }
    }
}
