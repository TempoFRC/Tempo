package com.tempo;

import com.tempo.config.MecanumConfigs;
import com.tempo.config.LimitsConfigs;
import com.tempo.config.TankConfigs;
import com.tempo.config.TankSideConfigs;
import com.tempo.config.TestConfigs;
import static com.tempo.TestPoses.wpiPose;

import com.tempo.internal.CorePose;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.google.gson.JsonArray;
import com.google.gson.JsonElement;
import com.google.gson.JsonObject;
import com.google.gson.JsonParser;
import com.tempo.config.RobotFootprint;
import com.tempo.config.TempoConfig;
import edu.wpi.first.math.geometry.Translation2d;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Map;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

/**
 * {@link MecanumConfigs} against the shared table {@code mecanumConfig.json}: the refusals
 * and their text, and the {@code config.mecanum} object a mecanum robot's route carries.
 */
class MecanumConfigTest {
    private static final Path TABLE = Path.of("../tests/fixtures/api/mecanumConfig.json");
    private static final String PACK = """
        [meta]
        name = "Mecanum"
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

    @TempDir Path tempDirectory;

    @AfterEach
    void tearDown() {
        Tempo.resetForTesting();
    }

    private static JsonObject table() throws IOException {
        return JsonParser.parseString(Files.readString(TABLE)).getAsJsonObject();
    }

    private static double number(JsonElement element) {
        if (element.getAsJsonPrimitive().isString()) {
            return switch (element.getAsString()) {
                case "NaN" -> Double.NaN;
                case "Infinity" -> Double.POSITIVE_INFINITY;
                case "-Infinity" -> Double.NEGATIVE_INFINITY;
                default -> throw new IllegalArgumentException(element.getAsString());
            };
        }
        return element.getAsDouble();
    }

    private static Translation2d[] offsets(JsonArray rows) {
        Translation2d[] out = new Translation2d[rows.size()];
        for (int i = 0; i < rows.size(); i++) {
            JsonArray row = rows.get(i).getAsJsonArray();
            out[i] = new Translation2d(number(row.get(0)), number(row.get(1)));
        }
        return out;
    }

    private static String message(JsonObject table, String key, Map<String, String> fill) {
        String text = table.getAsJsonObject("messages").get(key).getAsString();
        for (Map.Entry<String, String> entry : fill.entrySet()) {
            text = text.replace("{" + entry.getKey() + "}", entry.getValue());
        }
        return text;
    }

    private JsonObject routeConfig(TempoConfig drivetrain) throws IOException {
        Path pack = tempDirectory.resolve("pack.toml");
        Files.writeString(pack, PACK);
        Tempo.configureForTesting(drivetrain.withFootprint(RobotFootprint.circle(0.3))
            .withLimits(LimitsConfigs.of(TrajectoryConstraints.defaults())), pack);
        com.tempo.wpi.Setlist.configure(() -> null, pose -> { }, speeds -> { });
        List<Composer.SegmentSpec> segments =
            Composer.startAt(wpiPose(2, 2, 0)).to(6, 2).build().segmentsView();
        String json = RouteSerializer.serialize(
            new CorePose(2, 2, 0), Alliance.BLUE, segments, 0L, List.of(), 2);
        assertNotNull(json);
        // the planning keys go where config closes, past the nested mecanum object.
        String replaying = RouteSerializer.replaying(json);
        JsonObject config = JsonParser.parseString(json).getAsJsonObject().getAsJsonObject("config");
        JsonObject replayConfig =
            JsonParser.parseString(replaying).getAsJsonObject().getAsJsonObject("config");
        assertEquals("replay", replayConfig.get("planningMode").getAsString());
        assertEquals(config.get("mecanum"), replayConfig.get("mecanum"));
        return config;
    }

    @Test
    void everyEfficiencyRefusalRaisesTheSharedText() throws IOException {
        JsonObject table = table();
        for (JsonElement element : table.getAsJsonArray("efficiencyRefusals")) {
            JsonObject refusal = element.getAsJsonObject();
            String name = refusal.get("name").getAsString();
            double efficiency = number(refusal.get("strafeEfficiency"));
            IllegalArgumentException error = assertThrows(IllegalArgumentException.class,
                () -> new MecanumConfigs().strafeEfficiency(efficiency), name);
            if (refusal.has("value")) {
                assertEquals(message(table, "strafeEfficiency",
                    Map.of("value", refusal.get("value").getAsString())), error.getMessage(), name);
            } else {
                String text = table.getAsJsonObject("messages").get("strafeEfficiency").getAsString();
                assertTrue(error.getMessage().startsWith(text.substring(0, text.indexOf("{value}"))),
                    name + ": " + error.getMessage());
            }
            assertThrows(IllegalArgumentException.class,
                () -> new TempoConfig.Mecanum(efficiency, null), name + ": the record");
        }
    }

    @Test
    void everyOffsetRefusalRaisesTheSharedText() throws IOException {
        JsonObject table = table();
        JsonArray wheels = table.getAsJsonArray("wheels");
        for (JsonElement element : table.getAsJsonArray("offsetRefusals")) {
            JsonObject refusal = element.getAsJsonObject();
            String name = refusal.get("name").getAsString();
            Translation2d[] given = offsets(refusal.getAsJsonArray("wheelOffsets"));
            IllegalArgumentException error = assertThrows(IllegalArgumentException.class,
                () -> new MecanumConfigs().wheelOffsets(given[0], given[1], given[2], given[3]),
                name);
            assertEquals(message(table, "wheelOffsetFinite",
                Map.of("wheel", refusal.get("wheel").getAsString())), error.getMessage(), name);
        }
        Translation2d[] square = offsets(table.getAsJsonArray("cases").get(3).getAsJsonObject()
            .getAsJsonArray("wheelOffsets"));
        for (JsonElement element : table.getAsJsonArray("missingRefusals")) {
            JsonObject refusal = element.getAsJsonObject();
            String name = refusal.get("name").getAsString();
            Translation2d[] given = square.clone();
            given[refusal.get("missing").getAsInt()] = null;
            NullPointerException error = assertThrows(NullPointerException.class,
                () -> new MecanumConfigs().wheelOffsets(given[0], given[1], given[2], given[3]),
                name);
            assertEquals(wheels.get(refusal.get("missing").getAsInt()).getAsString(),
                refusal.get("wheel").getAsString(), name);
            assertEquals(message(table, "wheelOffsetMissing",
                Map.of("wheel", refusal.get("wheel").getAsString())), error.getMessage(), name);
        }
        for (JsonElement element : table.getAsJsonArray("countRefusals")) {
            JsonObject refusal = element.getAsJsonObject();
            int count = refusal.get("count").getAsInt();
            List<Translation2d> given = new ArrayList<>();
            for (int i = 0; i < count; i++) {
                given.add(square[i % 4]);
            }
            IllegalArgumentException error = assertThrows(IllegalArgumentException.class,
                () -> new TempoConfig.Mecanum(0.8, given), refusal.get("name").getAsString());
            assertEquals(message(table, "wheelOffsetCount", Map.of("count", Integer.toString(count))),
                error.getMessage());
        }
    }

    @Test
    void aMecanumRouteCarriesItsSettings() throws IOException {
        JsonObject table = table();
        for (JsonElement element : table.getAsJsonArray("cases")) {
            JsonObject entry = element.getAsJsonObject();
            String name = entry.get("name").getAsString();
            MecanumConfigs mecanum = new MecanumConfigs();
            if (entry.has("mecanumMargin")) mecanum.margin(entry.get("mecanumMargin").getAsDouble());
            if (entry.has("strafeEfficiency")) {
                mecanum.strafeEfficiency(entry.get("strafeEfficiency").getAsDouble());
            }
            Translation2d[] given = entry.has("wheelOffsets")
                ? offsets(entry.getAsJsonArray("wheelOffsets")) : null;
            if (given != null) {
                mecanum.wheelOffsets(given[0], given[1], given[2], given[3]);
            }
            JsonObject actual = routeConfig(new TempoConfig().withMecanum(mecanum))
                .getAsJsonObject("mecanum");
            JsonObject expected = entry.getAsJsonObject("mecanum");
            assertNotNull(actual, name);
            assertEquals(expected.keySet(), actual.keySet(), name);
            for (String key : expected.keySet()) {
                assertEquals(expected.get(key).getAsDouble(), actual.get(key).getAsDouble(), 1e-12,
                    name + ": " + key);
            }

            TempoConfig.Mecanum settings = Tempo.config().mecanum();
            assertEquals(TempoConfig.DrivetrainType.MECANUM, Tempo.config().drivetrainType());
            assertEquals(expected.get("strafeEfficiency").getAsDouble(),
                settings.strafeEfficiency(), name);
            if (given == null) {
                assertNull(settings.wheelOffsets(), name);
                assertNull(settings.turnRadiusM(), name);
            } else {
                assertEquals(Arrays.asList(given), settings.wheelOffsets(), name);
                assertEquals(expected.get("turnRadiusM").getAsDouble(), settings.turnRadiusM(),
                    1e-12, name);
            }
            Tempo.resetForTesting();
        }
    }

    @Test
    void theDefaultEfficiencyIsTheTables() throws IOException {
        assertEquals(table().get("defaultStrafeEfficiency").getAsDouble(),
            MecanumConfigs.DEFAULT_STRAFE_EFFICIENCY);
    }

    @Test
    void swerveAndTankRoutesCarryNoMecanumKey() throws IOException {
        JsonObject swerve = routeConfig(new TempoConfig().withModule(
            com.tempo.config.SwerveModules.SDS.MK4i(
                com.tempo.config.SwerveModules.SdsMk4iGear.L2,
                edu.wpi.first.math.system.plant.DCMotor.getKrakenX60Foc(1),
                edu.wpi.first.units.Units.Amps.of(60)))
            .withMass(edu.wpi.first.units.Units.Kilograms.of(55))
            .withModuleOffsets(new Translation2d(0.3, 0.3), new Translation2d(0.3, -0.3),
                new Translation2d(-0.3, 0.3), new Translation2d(-0.3, -0.3)));
        assertFalse(swerve.has("mecanum"));
        assertNull(Tempo.config().mecanum());
        Tempo.resetForTesting();

        TankSideConfigs side = new TankSideConfigs().motor(edu.wpi.first.math.system.plant.DCMotor.getKrakenX60Foc(1)).ratio(8.45).motorCount(2).wheelRadius(0.0762).statorCurrentLimit(60.0);
        JsonObject tank = routeConfig(new TempoConfig().withTank(
                new TankConfigs().left(side).right(side).topSpeed(5.5).trackWidth(0.6))
            .withMass(edu.wpi.first.units.Units.Kilograms.of(55)));
        assertFalse(tank.has("mecanum"));
        assertNull(Tempo.config().mecanum());
    }
    @Test
    void marginRefusalsShareTheMessage() throws IOException {
        JsonObject fixture = table();
        for (JsonElement value : fixture.getAsJsonArray("marginRefusals")) {
            var error = assertThrows(IllegalArgumentException.class,
                () -> new MecanumConfigs().margin(number(value)));
            assertEquals(fixture.getAsJsonObject("messages").get("mecanumMargin").getAsString(), error.getMessage());
        }
    }

}
