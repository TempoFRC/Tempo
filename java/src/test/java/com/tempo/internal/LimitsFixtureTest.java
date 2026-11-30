package com.tempo.internal;

import com.tempo.config.TestConfigs;
import static org.junit.jupiter.api.Assertions.assertEquals;

import com.google.gson.JsonArray;
import com.google.gson.JsonElement;
import com.google.gson.JsonObject;
import com.google.gson.JsonParser;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.Test;

/**
 * the freeze-time line for limits above {@code Speed.FULL} and the default angular limits,
 * against the tables Python and C++ replay too: {@code limitsAboveFull.json} and
 * {@code defaultAngularLimits.json}.
 */
class LimitsFixtureTest {
    private static final Path FIXTURES = Path.of("../tests/fixtures/api");

    private static JsonObject table(String name) throws IOException {
        return JsonParser.parseString(Files.readString(FIXTURES.resolve(name))).getAsJsonObject();
    }

    private static double[] triple(JsonElement element) {
        JsonArray array = element.getAsJsonArray();
        return new double[] {
            array.get(0).getAsDouble(), array.get(1).getAsDouble(), array.get(2).getAsDouble()};
    }

    private static List<double[]> points(JsonElement element) {
        if (element == null || element.isJsonNull()) {
            return null;
        }
        List<double[]> out = new ArrayList<>();
        for (JsonElement point : element.getAsJsonArray()) {
            JsonArray xy = point.getAsJsonArray();
            out.add(new double[] {xy.get(0).getAsDouble(), xy.get(1).getAsDouble()});
        }
        return out;
    }

    private static double number(JsonElement element) {
        if (element.isJsonPrimitive() && element.getAsJsonPrimitive().isString()) {
            return Double.parseDouble(element.getAsString().replace("inf", "Infinity"));
        }
        return element.getAsDouble();
    }

    private static void assertClose(double expected, double actual, String what) {
        assertEquals(expected, actual, Math.abs(expected) * 1e-12, what);
    }

    @Test
    void theLineForLimitsAboveFullMatchesTheTable() throws IOException {
        for (JsonElement element : table("limitsAboveFull.json").getAsJsonArray("cases")) {
            JsonObject c = element.getAsJsonObject();
            List<double[]> legs = new ArrayList<>();
            for (JsonElement leg : c.getAsJsonArray("legs")) {
                legs.add(triple(leg));
            }
            String route = c.get("route").isJsonNull() ? null : c.get("route").getAsString();
            String expected = c.get("expected").isJsonNull() ? null : c.get("expected").getAsString();
            assertEquals(expected, LimitsCheck.line(route, triple(c.get("full")), legs),
                c.get("name").getAsString());
        }
    }

    @Test
    void theDriveRadiusMatchesTheTable() throws IOException {
        for (JsonElement element : table("defaultAngularLimits.json").getAsJsonArray("radius")) {
            JsonObject c = element.getAsJsonObject();
            String name = c.get("name").getAsString();
            double robot = c.get("robotRadius").getAsDouble();
            double radius = switch (c.get("kind").getAsString()) {
                case "differential" -> 0.0;
                case "mecanum" -> AngularDefaults.mecanumRadiusM(
                    c.get("mecanumTurnRadius").isJsonNull()
                        ? null : c.get("mecanumTurnRadius").getAsDouble(),
                    points(c.get("vertices")), robot);
                default -> AngularDefaults.swerveRadiusM(points(c.get("moduleOffsets")), robot);
            };
            assertClose(c.get("expected").getAsDouble(), radius, name);
        }
    }

    @Test
    void theDefaultAngularAccelerationMatchesTheTable() throws IOException {
        for (JsonElement element
                : table("defaultAngularLimits.json").getAsJsonArray("acceleration")) {
            JsonObject c = element.getAsJsonObject();
            String name = c.get("name").getAsString();
            double[] frame = null;
            if (!c.get("frame").isJsonNull()) {
                JsonArray f = c.getAsJsonArray("frame");
                if (c.get("bumpers").isJsonNull()) {
                    frame = new double[] {f.get(0).getAsDouble(), f.get(1).getAsDouble()};
                } else {
                    JsonArray b = c.getAsJsonArray("bumpers");
                    frame = new double[] {f.get(0).getAsDouble(), f.get(1).getAsDouble(),
                        b.get(0).getAsDouble(), b.get(1).getAsDouble(), b.get(2).getAsDouble(),
                        b.get(3).getAsDouble()};
                }
            }
            double result = AngularDefaults.accelerationRadps2(c.get("kind").getAsString(),
                points(c.get("moduleOffsets")), points(c.get("vertices")), frame,
                c.get("mecanumTurnRadius").isJsonNull()
                    ? null : c.get("mecanumTurnRadius").getAsDouble(),
                c.get("robotRadius").getAsDouble(), c.get("acceleration").getAsDouble());
            assertClose(c.get("expected").getAsDouble(), result, name);
        }
    }

    @Test
    void theDefaultAngularLimitsMatchTheTable() throws IOException {
        for (JsonElement element : table("defaultAngularLimits.json").getAsJsonArray("limits")) {
            JsonObject c = element.getAsJsonObject();
            String name = c.get("name").getAsString();
            double velocity = AngularDefaults.caps(c.get("radius").getAsDouble(),
                c.get("velocity").getAsDouble(), 0.0)[0];
            JsonArray stated = c.getAsJsonArray("stated");
            JsonArray expected = c.getAsJsonArray("expected");
            assertClose(expected.get(0).getAsDouble(),
                AngularDefaults.effective(number(stated.get(0)), velocity), name + " velocity");
            assertClose(expected.get(1).getAsDouble(),
                AngularDefaults.effective(number(stated.get(1)),
                    c.get("derivedAcceleration").getAsDouble()), name + " acceleration");
        }
    }

    @Test
    void aRobotConfigRunsUnderTheTablesAngularLimits() throws IOException {
        for (JsonElement element : table("defaultAngularLimits.json").getAsJsonArray("configs")) {
            JsonObject c = element.getAsJsonObject();
            String name = c.get("name").getAsString();
            List<edu.wpi.first.math.geometry.Translation2d> offsets = new ArrayList<>();
            for (double[] p : points(c.get("moduleOffsets"))) {
                offsets.add(new edu.wpi.first.math.geometry.Translation2d(p[0], p[1]));
            }
            JsonArray frame = c.getAsJsonArray("frameWidthLength");
            com.tempo.config.TempoConfig config = new com.tempo.config.TempoConfig()
                .withModule(com.tempo.config.SwerveModules.SDS.MK4i(
                                com.tempo.config.SwerveModules.SdsMk4iGear.L2,
                                com.tempo.PinnedMotors.krakenX60Foc(1),
                                edu.wpi.first.units.Units.Amps.of(c.get("currentLimitA").getAsDouble()))).withMass(edu.wpi.first.units.Units.Kilograms.of(c.get("massKg").getAsDouble())).withModuleOffsets(offsets.toArray(new edu.wpi.first.math.geometry.Translation2d[0]))
                .withFrame(frame.get(0).getAsDouble(), frame.get(1).getAsDouble())
                .withBumpers(new com.tempo.config.BumperConfigs()
                    .thickness(c.get("bumpersM").getAsDouble()));
            JsonArray expected = c.getAsJsonArray("expected");
            assertClose(expected.get(0).getAsDouble(), AngularDefaults.velocityRadps(config),
                name + " velocity");
            assertClose(expected.get(1).getAsDouble(), AngularDefaults.accelerationRadps2(config),
                name + " acceleration");
        }
    }
}
