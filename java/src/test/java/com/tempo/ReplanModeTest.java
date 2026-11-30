package com.tempo;

import com.tempo.config.ModuleConfigs;
import com.tempo.config.ReplanningConfigs;
import com.tempo.config.TestConfigs;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.google.gson.JsonElement;
import com.google.gson.JsonObject;
import com.google.gson.JsonParser;
import com.tempo.config.RobotFootprint;
import com.tempo.config.Sensitivity;
import com.tempo.config.TempoConfig;
import com.tempo.internal.ConfigHandle;
import com.tempo.internal.CorePose;
import com.tempo.internal.Point2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.units.Units;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/**
 * {@link ReplanSettings#mode()} as {@code tests/fixtures/api/replanMode.json} gives it for
 * every binding: the default, each mode's native code and route JSON spelling, and the mode
 * carried through every copy and through a leg's own replanning config.
 */
class ReplanModeTest {

    private static final String PACK = """
        [meta]
        name = "ReplanMode"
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

    private static final double ROBOT_RADIUS_M = 0.9;
    private static final CorePose START = new CorePose(2.0, 10.0, 0.0);

    private Path packPath;

    private static JsonObject fixture() throws IOException {
        return JsonParser.parseString(Files.readString(
            Path.of("../tests/fixtures/api/replanMode.json"))).getAsJsonObject();
    }

    private static TempoConfig robotConfig(ReplanningConfigs replanning) {
        TestConfigs.Part swerve = c -> c.withModule(new ModuleConfigs().wheelRadius(0.0508).topSpeed(4.5).cof(1.1).motor(edu.wpi.first.math.system.plant.DCMotor.getKrakenX60Foc(1)).ratio(6.75).statorCurrentLimit(60.0).motorCount(1)).withMass(Units.Kilograms.of(55)).withModuleOffsets(new Translation2d(0.3, 0.3), new Translation2d(0.3, -0.3), new Translation2d(-0.3, 0.3), new Translation2d(-0.3, -0.3));
        return TestConfigs.assemble(swerve, c -> c.withFootprint(RobotFootprint.circle(ROBOT_RADIUS_M)),
            c -> c.withReplanning(replanning));
    }

    @BeforeEach
    void setUp() throws IOException {
        packPath = Files.createTempFile("tempo-replan-mode-", ".toml");
        Files.writeString(packPath, PACK);
        Tempo.configureForTesting(robotConfig(new ReplanningConfigs()), packPath);
    }

    @AfterEach
    void tearDown() throws IOException {
        Tempo.resetForTesting();
        Files.deleteIfExists(packPath);
    }

    @Test
    void theDefaultModeMatchesTheFixture() throws IOException {
        ReplanMode expected = ReplanMode.valueOf(fixture().get("default").getAsString());
        assertEquals(expected, ReplanSettings.defaults().mode());
        assertEquals(expected, new ReplanningConfigs().mode());
        assertEquals(expected, ReplanningConfigs.off().mode());
        assertEquals(expected, Tempo.config().replanSettings().mode());
    }

    @Test
    void eachModeHasTheFixturesCodeAndSpelling() throws IOException {
        var modes = fixture().getAsJsonArray("modes");
        assertEquals(ReplanMode.values().length, modes.size());
        for (JsonElement element : modes) {
            JsonObject entry = element.getAsJsonObject();
            ReplanMode mode = ReplanMode.valueOf(entry.get("java").getAsString());
            assertEquals(entry.get("code").getAsInt(), mode.code(), mode.name());
            JsonObject replan = ConfigHandle.replanJson(ReplanSettings.defaults().mode(mode));
            if (entry.get("json").isJsonNull()) {
                assertFalse(replan.has("mode"), replan.toString());
            } else {
                assertEquals(entry.get("json").getAsString(), replan.get("mode").getAsString());
            }
        }
    }

    /** reads the JNA layout the native {@code CReplanSettings} must match. */
    private static final class Layout extends com.tempo.internal.CReplanSettings {
        int offset(String field) {
            return fieldOffset(field);
        }
    }

    @Test
    void theNativeStructCarriesTheModeAfterAsyncReplan() {
        Layout layout = new Layout();
        assertEquals(40, layout.size());
        assertEquals(32, layout.offset("async_replan"));
        assertEquals(33, layout.offset("mode"));
    }

    @Test
    void everyCopyKeepsTheMode() {
        ReplanSettings fresh = ReplanSettings.defaults().mode(ReplanMode.NEW_PATH);
        assertEquals(ReplanMode.NEW_PATH, fresh.asyncReplan(true).mode());
        assertEquals(ReplanMode.NEW_PATH, fresh.disabled().mode());
        ReplanningConfigs config = new ReplanningConfigs()
            .mode(ReplanMode.NEW_PATH)
            .drift(Units.Meters.of(0.4))
            .drift(Sensitivity.HIGH)
            .rate(Units.Hertz.of(8))
            .blend(Units.Seconds.of(0.3))
            .openingFirst(true);
        assertEquals(ReplanMode.NEW_PATH, config.mode());
        assertEquals(ReplanMode.NEW_PATH, config.settings().mode());
        assertThrows(NullPointerException.class, () -> fresh.mode(null));
        assertThrows(NullPointerException.class,
            () -> new ReplanningConfigs().mode(null));
    }

    @Test
    void theRobotsModeKeepsItsDerivedThreshold() {
        TempoConfig fresh = robotConfig(
            new ReplanningConfigs().mode(ReplanMode.NEW_PATH));
        assertEquals(ReplanMode.NEW_PATH, fresh.replanSettings().mode());
        assertEquals(Tempo.config().replanSettings().trackingErrorThresholdM(),
            fresh.replanSettings().trackingErrorThresholdM(), 1e-12);
    }

    @Test
    void aLegsModeCrossesToTheCoreAndAnUnnamedOneIsTheRobots() {
        Tempo.resetForTesting();
        Tempo.configureForTesting(
            robotConfig(new ReplanningConfigs().mode(ReplanMode.NEW_PATH)), packPath);
        try (TempoAuto auto = Composer.startAt(START)
                .originAlliance(Alliance.NEUTRAL)
                .to(new Point2d(8.0, 10.0)).replanning(new ReplanningConfigs())
                .to(new Point2d(16.0, 10.0)).replanning(
                    new ReplanningConfigs().mode(ReplanMode.REJOIN_PATH))
                .build()) {
            var segments = JsonParser.parseString(RouteSerializer.serialize(
                    START, Alliance.NEUTRAL, auto.segmentsView(), 0L, java.util.List.of(),
                    auto.preplanAhead()))
                .getAsJsonObject().getAsJsonArray("segments");
            JsonObject first = segments.get(0).getAsJsonObject().getAsJsonObject("replan");
            JsonObject second = segments.get(1).getAsJsonObject().getAsJsonObject("replan");
            assertEquals("NEW_PATH", first.get("mode").getAsString());
            assertTrue(!second.has("mode"), second.toString());
        }
    }
}
