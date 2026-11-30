package com.tempo;

import com.tempo.config.TestConfigs;
import static com.tempo.TestPoses.wpiPose;

import edu.wpi.first.math.geometry.Rotation2d;

import com.tempo.internal.CorePose;

import com.google.gson.JsonArray;
import com.google.gson.JsonElement;
import com.google.gson.JsonObject;
import com.google.gson.JsonParser;
import com.tempo.config.RobotFootprint;
import com.tempo.config.TempoConfig;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;

import static org.junit.jupiter.api.Assertions.*;

/** Rotation Lock and Key authoring, read from {@code tests/fixtures/api/rotationLocks.json}. */
class RotationLocksTest {

    private static final String PACK = """
        [meta]
        name = "RotationLocksTest"
        year = 2026
        schemaVersion = 1
        tempoVersion = "^1.0"

        [field]
        lengthM = 16.0
        widthM = 8.0
        origin = "alwaysBlue"

        [mirroring.alliance]
        strategy = "centerRotate"
        fieldCenterM = [8.0, 4.0]

        [mirroring.naming]
        allianceSwaps = []
        symmetrySwaps = []
        """;

    @BeforeEach
    void setUp() throws IOException {
        Path tmp = Files.createTempFile("rotation-locks-", ".toml");
        Files.writeString(tmp, PACK);
        Tempo.configureForTesting(TestConfigs.exact(
            ReplanSettings.defaults(),
            TrajectoryConstraints.defaults(),
            FollowerGains.defaults(),
            RobotFootprint.circle(0.46)), tmp);
    }

    @AfterEach
    void cleanup() {
        Tempo.resetForTesting();
    }

    private static JsonObject fixture() throws IOException {
        return JsonParser.parseString(Files.readString(
            Path.of("../tests/fixtures/api/rotationLocks.json"))).getAsJsonObject();
    }

    @Test
    void aWaypointThatNamesNoHeadingSerializesFreeHeadingOnlyThere() {
        CorePose pose = new CorePose(2, 4, 0);
        Composer composer = Composer.startAt(pose)
            .to(5, 4)
            .to(new edu.wpi.first.math.geometry.Translation2d(8, 4))
            .to(10, 4, edu.wpi.first.math.geometry.Rotation2d.fromDegrees(90));
        var segments = composer.build().segmentsView();
        JsonArray encoded = JsonParser.parseString(RouteSerializer.serialize(
            pose, Alliance.BLUE, segments, 0L, java.util.List.of(), 2)).getAsJsonObject()
            .getAsJsonArray("segments");
        for (int i = 0; i < 2; i++) {
            JsonObject rotation = encoded.get(i).getAsJsonObject().getAsJsonObject("rotation");
            assertTrue(rotation.get("freeHeading").getAsBoolean());
        }
        assertFalse(encoded.get(2).getAsJsonObject().getAsJsonObject("rotation")
            .has("freeHeading"));
        var rotation = segments.get(0).rotation();
        assertTrue(rotation.flipped(Math.PI, a -> a + Math.PI).freeHeading);
    }

    @Test
    void markersSerializePerLegInAuthoredOrderAndSurviveMirroring() throws IOException {
        JsonObject route = fixture().getAsJsonObject("route");
        JsonArray start = route.getAsJsonArray("startPose");
        CorePose pose = new CorePose(start.get(0).getAsDouble(), start.get(1).getAsDouble(),
            start.get(2).getAsDouble());
        Composer composer = Composer.startAt(pose);
        for (JsonElement element : route.getAsJsonArray("legs")) {
            JsonObject leg = element.getAsJsonObject();
            JsonArray target = leg.getAsJsonArray("target");
            composer.to(target.get(0).getAsDouble(), target.get(1).getAsDouble());
            for (JsonElement marker : leg.getAsJsonArray("markers")) {
                JsonArray entry = marker.getAsJsonArray();
                double at = entry.get(1).getAsDouble();
                if (entry.get(0).getAsString().equals("lock")) {
                    composer.rotationLock(at);
                } else {
                    composer.rotationKey(at);
                }
            }
        }
        var segments = composer.build().segmentsView();
        JsonObject json = JsonParser.parseString(RouteSerializer.serialize(
            pose, Alliance.BLUE, segments, 0L, java.util.List.of(), 2)).getAsJsonObject();
        JsonArray expected = route.getAsJsonArray("rotationLocks");
        for (int i = 0; i < expected.size(); i++) {
            JsonObject encoded = json.getAsJsonArray("segments").get(i).getAsJsonObject();
            if (expected.get(i).isJsonNull()) {
                assertFalse(encoded.has("rotationLocks"));
            } else {
                assertEquals(expected.get(i), encoded.get("rotationLocks"));
            }
            var rotation = segments.get(i).rotation();
            assertEquals(rotation.rotationLocks,
                rotation.flipped(Math.PI, a -> a + Math.PI).rotationLocks);
        }
    }

    @Test
    void positionsOutsideTheLegAndMarkersBeforeALegAreRefused() throws IOException {
        JsonObject fixture = fixture();
        String template = fixture.getAsJsonObject("errors").get("position").getAsString();
        CorePose pose = new CorePose(2, 4, 0);
        for (JsonElement element : fixture.getAsJsonArray("badPositions")) {
            JsonObject bad = element.getAsJsonObject();
            var raw = bad.getAsJsonPrimitive("value");
            double value = raw.isString() ? Double.parseDouble(raw.getAsString()) : raw.getAsDouble();
            String expected = template.replace("{value}", bad.get("text").getAsString());
            var lock = assertThrows(IllegalArgumentException.class,
                () -> Composer.startAt(pose).to(5, 4).rotationLock(value));
            assertEquals(expected, lock.getMessage());
            var key = assertThrows(IllegalArgumentException.class,
                () -> Composer.startAt(pose).to(5, 4).rotationKey(value));
            assertEquals(expected, key.getMessage());
        }
        String noLeg = fixture.getAsJsonObject("errors").get("noLeg").getAsString();
        var before = assertThrows(IllegalStateException.class,
            () -> Composer.startAt(pose).rotationLock(0.5));
        assertEquals(noLeg, before.getMessage());
        assertThrows(IllegalStateException.class, () -> Composer.startAt(pose).rotationKey(0.5));
    }

    @Test
    void exitHeadingsFollowTheCoresLockResolution() throws IOException {
        for (JsonElement element : fixture().getAsJsonArray("exitHeadings")) {
            JsonObject exitCase = element.getAsJsonObject();
            Composer composer = Composer.startAt(wpiPose(2, 4, 0));
            for (JsonElement legElement : exitCase.getAsJsonArray("legs")) {
                JsonObject leg = legElement.getAsJsonObject();
                JsonArray to = leg.getAsJsonArray("to");
                if (leg.has("heading")) {
                    composer.to(wpiPose(to.get(0).getAsDouble(), to.get(1).getAsDouble(), leg.get("heading").getAsDouble()));
                } else {
                    composer.to(to.get(0).getAsDouble(), to.get(1).getAsDouble());
                }
                if (leg.has("targets")) {
                    for (JsonElement target : leg.getAsJsonArray("targets")) {
                        JsonArray entry = target.getAsJsonArray();
                        composer.rotationTarget(entry.get(0).getAsDouble(), entry.get(1).getAsDouble());
                    }
                }
                if (leg.has("aim")) {
                    JsonObject aim = leg.getAsJsonObject("aim");
                    JsonArray at = aim.getAsJsonArray("at");
                    composer.aimTarget(aim.get("from").getAsDouble(),
                        new edu.wpi.first.math.geometry.Translation2d(
                            at.get(0).getAsDouble(), at.get(1).getAsDouble()));
                }
                if (leg.has("markers")) {
                    for (JsonElement marker : leg.getAsJsonArray("markers")) {
                        JsonArray entry = marker.getAsJsonArray();
                        if (entry.get(0).getAsString().equals("lock")) {
                            composer.rotationLock(entry.get(1).getAsDouble());
                        } else {
                            composer.rotationKey(entry.get(1).getAsDouble());
                        }
                    }
                }
                if (leg.has("facingTravel") && leg.get("facingTravel").getAsBoolean()) {
                    composer.facingTravel();
                }
            }
            var exit = Composer.staticExitHeading(composer.build().segmentsView());
            String name = exitCase.get("name").getAsString();
            if (exitCase.get("exit").isJsonNull()) {
                assertTrue(exit.isEmpty(), name);
            } else {
                assertEquals(exitCase.get("exit").getAsDouble(), exit.getAsDouble(), 1e-12, name);
            }
        }
    }

    @Test
    void aLegWithoutMarkersWritesNoField() {
        CorePose pose = new CorePose(2, 4, 0);
        var segments = Composer.startAt(pose).to(5, 4).rotationLock(0.0).rotationKey(1.0)
            .to(8, 4).build().segmentsView();
        JsonObject json = JsonParser.parseString(RouteSerializer.serialize(
            pose, Alliance.BLUE, segments, 0L, java.util.List.of(), 2)).getAsJsonObject();
        assertTrue(json.getAsJsonArray("segments").get(0).getAsJsonObject().has("rotationLocks"));
        assertFalse(json.getAsJsonArray("segments").get(1).getAsJsonObject().has("rotationLocks"));
    }
}
