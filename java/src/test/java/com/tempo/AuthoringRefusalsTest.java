package com.tempo;

import com.tempo.config.TestConfigs;
import static org.junit.jupiter.api.Assertions.*;

import com.google.gson.JsonObject;
import com.google.gson.JsonParser;
import com.tempo.internal.AuthoringQuery;
import java.nio.file.Files;
import java.nio.file.Path;
import org.junit.jupiter.api.Test;

class AuthoringRefusalsTest {
    private static JsonObject fixture() throws Exception {
        return JsonParser.parseString(Files.readString(
            Path.of("../tests/fixtures/api/authoringRefusals.json"))).getAsJsonObject();
    }

    @Test void sharedRefusalTypesAndMessages() throws Exception {
        var fixture = fixture();
        var text = new StringBuilder();
        for (var line : fixture.getAsJsonArray("pack")) text.append(line.getAsString()).append('\n');
        try (var pack = GamePack.fromToml(text.toString())) {
            for (var item : fixture.getAsJsonArray("cases")) {
                var row = item.getAsJsonObject();
                var request = row.getAsJsonObject("request").deepCopy();
                if (request.has("point")) {
                    var point = request.getAsJsonArray("point");
                    for (int i = 0; i < point.size(); i++) {
                        var value = point.get(i);
                        if (value.isJsonPrimitive() && value.getAsJsonPrimitive().isString()) {
                            double number = switch (value.getAsString()) {
                                case "inf" -> Double.POSITIVE_INFINITY;
                                case "-inf" -> Double.NEGATIVE_INFINITY;
                                case "nan" -> Double.NaN;
                                default -> Double.parseDouble(value.getAsString());
                            };
                            point.set(i, AuthoringQuery.numbers(number).get(0));
                        } else {
                            point.set(i, AuthoringQuery.numbers(value.getAsDouble()).get(0));
                        }
                    }
                }
                var failure = assertThrows(RuntimeException.class,
                    () -> AuthoringQuery.call(request, pack.handle()), row.toString());
                var code = row.getAsJsonArray("codes").get(0).getAsString();
                assertEquals(fixture.getAsJsonObject("types").getAsJsonObject(code)
                    .get("java").getAsString(), failure.getClass().getSimpleName(), row.toString());
                assertEquals(row.getAsJsonObject("messages").get("java").getAsString(),
                    failure.getMessage(), row.toString());
            }
        }
    }
    @Test void freezeChecksCoordinatesAuthoredBeforeAPack() throws Exception {
        var config = TestConfigs.exact(ReplanSettings.defaults(),
            TrajectoryConstraints.defaults(), FollowerGains.defaults(),
            com.tempo.config.RobotFootprint.circle(0.5));
        var configField = Tempo.class.getDeclaredField("activeConfig");
        configField.setAccessible(true);
        Path file = Files.createTempFile("authoring-refusals-", ".toml");
        var text = new StringBuilder();
        for (var line : fixture().getAsJsonArray("pack")) text.append(line.getAsString()).append('\n');
        Files.writeString(file, text);
        try {
            for (boolean badStart : new boolean[]{true, false}) {
                Tempo.resetForTesting();
                configField.set(null, config);
                var route = new Composer();
                var setStart = Composer.class.getDeclaredMethod("setStart", com.tempo.internal.CorePose.class);
                setStart.setAccessible(true);
                setStart.invoke(route, new com.tempo.internal.CorePose(badStart ? 25 : 1, 1, 0));
                route.to(25, 2);
                Tempo.configureForTesting(config, file);
                var failure = assertThrows(IllegalArgumentException.class, route::build);
                assertTrue(failure.getMessage().startsWith("route "
                    + (badStart ? "start pose" : "target") + " x = 25.0 m"));
                assertFalse(route.isFrozen());
            }
        } finally {
            Tempo.resetForTesting();
            Files.deleteIfExists(file);
        }
    }

}
