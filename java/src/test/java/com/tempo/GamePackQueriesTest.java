package com.tempo;

import com.tempo.internal.Point2d;

import static org.junit.jupiter.api.Assertions.*;

import org.junit.jupiter.api.Test;

/** Spatial queries on {@link GamePack}: field dims, point-in-obstacle/zone. */
class GamePackQueriesTest {

    private static final String PACK = """
        [meta]
        name = "Queries"
        year = 2026
        schemaVersion = 1
        tempoVersion = "^1.0"

        [field]
        lengthM = 16.54
        widthM = 8.07
        origin = "alwaysBlue"

        [[field.obstacles]]
        id = "hubBlue"
        type = "rectangle"
        minM = [2.0, 3.0]
        maxM = [2.6, 5.07]
        alliance = "blue"

        [[field.obstacles]]
        id = "pole"
        type = "circle"
        centerM = [8.27, 4.035]
        radiusM = 0.2
        alliance = "neutral"

        [[field.zones]]
        id = "allianceZoneBlue"
        type = "rectangle"
        minM = [0.0, 0.0]
        maxM = [4.0, 8.07]

        [mirroring.alliance]
        strategy = "centerRotate"
        fieldCenterM = [8.27, 4.035]

        [mirroring.naming]
        allianceSwaps = []
        symmetrySwaps = []
        """;

    @Test
    void fieldDimensions() {
        try (GamePack pack = GamePack.fromToml(PACK)) {
            assertEquals(16.54, pack.fieldLengthM(), 1e-9);
            assertEquals(8.07, pack.fieldWidthM(), 1e-9);
        }
    }

    @Test
    void pointInObstacle() {
        try (GamePack pack = GamePack.fromToml(PACK)) {
            // Inside the blue hub rectangle, on blue.
            assertTrue(pack.pointInObstacle(new Point2d(2.3, 4.0), Alliance.BLUE));
            // physical structures are always active (§5.1): the planner routes
            // every alliance around the blue hub, and this query agrees. An
            // alliance filter here would answer differently from the planner
            // for the same pack.
            assertTrue(pack.pointInObstacle(new Point2d(2.3, 4.0), Alliance.RED));
            // the neutral pole is active for either alliance.
            assertTrue(pack.pointInObstacle(new Point2d(8.27, 4.035), Alliance.RED));
            // open space is clear.
            assertFalse(pack.pointInObstacle(new Point2d(12.0, 1.0), Alliance.BLUE));
        }
    }

    @Test
    void pointInZone() {
        try (GamePack pack = GamePack.fromToml(PACK)) {
            assertTrue(pack.pointInZone(new Point2d(1.0, 4.0), "allianceZoneBlue"));
            assertFalse(pack.pointInZone(new Point2d(10.0, 4.0), "allianceZoneBlue"));
            assertFalse(pack.pointInZone(new Point2d(1.0, 4.0), "noSuchZone"));
        }
    }

}
