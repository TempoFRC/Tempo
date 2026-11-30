package com.tempo;

import com.tempo.config.TestConfigs;
import static com.tempo.TestPoses.wpiPose;

import com.tempo.internal.CorePose;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.google.gson.JsonObject;
import com.google.gson.JsonParser;
import com.tempo.config.RobotFootprint;
import com.tempo.config.TempoConfig;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;
import org.junit.jupiter.api.Test;

/**
 * a replay runtime names the core's replay planning mode in the route it hands over
 * ({@code config.planningMode}), and changes nothing else; a robot route names no mode and
 * runs the core's robot mode. The keys go into the serialized text where {@code config}
 * closes, so the route is never parsed again.
 */
class ReplayPlanningTest {

    private static final String ROUTE = "{\"schema\":\"tempo.sequencing-route/v1\","
        + "\"route\":\"runtime\",\"startPose\":[1.5,6.5,0.1],\"originAlliance\":\"BLUE\","
        + "\"config\":{\"robotRadiusM\":0.46,\"gains\":[3.0,0.0,0.1,4.0,0.0,0.1],"
        + "\"replan\":{\"enabled\":true,\"minIntervalS\":0.1},"
        + "\"rotationTolRad\":0.05235987755982989},\"avoidZoneMask\":\"0\","
        + "\"segments\":[{\"triggers\":[{\"conditionName\":\"},\\\"avoidZoneMask\\\":\"}]}]}";

    private static final String PACK = """
        [meta]
        name = "ReplayPlanning"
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

    @Test
    void aReplayRouteNamesTheReplayModeAndKeepsEveryNumber() {
        String replayed = RouteSerializer.replaying(ROUTE);
        JsonObject route = JsonParser.parseString(replayed).getAsJsonObject();
        assertEquals("replay", route.getAsJsonObject("config").get("planningMode").getAsString());
        assertTrue(replayed.contains("0.05235987755982989"), replayed);
        route.getAsJsonObject("config").remove("planningMode");
        assertEquals(JsonParser.parseString(ROUTE), route);
        assertFalse(ROUTE.contains("planningMode"));
    }

    /**
     * the planning keys of a route the serializer wrote land in its config, and every other
     * byte of the route stays where it was, a later string that spells the config's closing
     * text included
     */
    @Test
    void aRobotRouteGainsItsKeysInPlaceOfAParse() throws IOException {
        Path pack = Files.createTempFile("tempo-replay-planning-", ".toml");
        try {
            Files.writeString(pack, PACK);
            Tempo.configureForTesting(
                TestConfigs.exact(ReplanSettings.defaults(), TrajectoryConstraints.defaults(),
                    FollowerGains.defaults(), RobotFootprint.circle(0.4))
                    .withObstacleMargin(edu.wpi.first.units.Units.Meters.of(0.12)),
                pack);
            Composer route = Composer.startAt(wpiPose(2.0, 10.0, 0.0))
                .originAlliance(Alliance.BLUE);
            route.to(10.0, 10.0);
            route.to(14.0, 6.0);
            String json = RouteSerializer.serialize(
                new CorePose(2.0, 10.0, 0.0), Alliance.BLUE, route.build().segmentsView(), 0L,
                List.of(new AvoidZone.Circle(6.0, 10.0, 0.5),
                    new AvoidZone.Rectangle(11.0, 7.0, 12.0, 8.0)),
                2);
            assertEquals(0.12, JsonParser.parseString(json).getAsJsonObject()
                .getAsJsonObject("config").get("obstacleMarginM").getAsDouble());
            for (double wait : new double[] {Double.NaN, 0.001, 0.0}) {
                String planned = RouteSerializer.planning(json, "robot", wait);
                JsonObject tree = JsonParser.parseString(json).getAsJsonObject();
                JsonObject config = tree.getAsJsonObject("config");
                config.addProperty("planningMode", "robot");
                if (!Double.isNaN(wait)) {
                    config.addProperty("planWaitS", wait);
                }
                assertEquals(tree, JsonParser.parseString(planned), "wait " + wait);
                // the core writes a route's members in name order, so its config opens
                // after avoidZoneMask, and the keys go first in it
                String open = "\"config\":{";
                int at = planned.indexOf(open) + open.length();
                String keys = planned.substring(at, planned.indexOf(",\"", planned.indexOf(
                    Double.isNaN(wait) ? "\"planningMode\"" : "\"planWaitS\"", at)) + 1);
                assertEquals(json, planned.replace(keys, ""), "wait " + wait);
            }
            String later = RouteSerializer.planning(ROUTE, "robot", Double.NaN);
            assertTrue(later.endsWith(ROUTE.substring(ROUTE.indexOf("},\"avoidZoneMask\""))),
                later);
            JsonObject warm = JsonParser.parseString(
                RouteSerializer.planning(json, null, Double.NaN, true)).getAsJsonObject();
            assertTrue(warm.getAsJsonObject("config").get("warmup").getAsBoolean());
            assertFalse(warm.getAsJsonObject("config").has("planningMode"));
            assertThrows(IllegalArgumentException.class,
                () -> RouteSerializer.planning("{\"schema\":99}", "robot", Double.NaN));
        } finally {
            Tempo.resetForTesting();
            Files.deleteIfExists(pack);
        }
    }
}
