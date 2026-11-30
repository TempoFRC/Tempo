package com.tempo;

import com.tempo.config.TestConfigs;
import com.tempo.internal.CorePose;

import com.tempo.internal.Point2d;

import com.tempo.config.RobotFootprint;
import com.tempo.config.TempoConfig;
import com.tempo.internal.sim.TempoSimulator;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;

import static org.junit.jupiter.api.Assertions.*;

/**
 * End-to-end tests against the archived REBUILT 2026 game pack. These plan auto
 * paths around the pack's obstacles, simulate the robot following them,
 * and export the run as a CSV.
 *
 * <p>the shared fixture is {@code tests/fixtures/planning/fields/rebuilt2026Legacy.toml}
 * at the repository root. Tests resolve it from the {@code java/} project directory.
 */
class RebuiltPackSimulationTest {

    private static final Path PACK_PATH = Path.of("../tests/fixtures/planning/fields/rebuilt2026Legacy.toml");

    private static TempoConfig makeTestConfig() {
        return TestConfigs.exact(
            ReplanSettings.defaults(),
            TrajectoryConstraints.defaults(),
            FollowerGains.defaults(),
            RobotFootprint.circle(0.46));
    }

    @BeforeEach
    void configureTempo() {
        Tempo.configureForTesting(makeTestConfig(), PACK_PATH);
    }

    @AfterEach
    void cleanup() {
        Tempo.resetForTesting();
    }

    @Test
    void planBlueDsToHubScoringPose() {
        // Drive from blue alliance starting position to the near approach
        // of the blue hub. This is the shortest leg in a typical blue auto.
        // start position: blue starting line, field center Y
        // end: hubBlueApproachNear (3.3m, 4.03m), right in front of the hub
        CorePose start = new CorePose(1.5, 4.0346, 0.0);
        Point2d end = new Point2d(3.3000, 4.0346);

        TempoSimulator sim = new TempoSimulator(start, end, Alliance.BLUE);
        sim.run();

        // Path is short and open; should complete quickly
        assertTrue(sim.durationS() > 0.5,
            "Duration should exceed 0.5s for a 1.8m path, got " + sim.durationS());
        assertTrue(sim.durationS() < 3.0,
            "Duration should be under 3s, got " + sim.durationS());

        // Simulated robot should arrive near the target
        CorePose finalPose = sim.finalPose();
        double finalDistance = Math.hypot(
            finalPose.xM() - end.xM(),
            finalPose.yM() - end.yM());
        assertTrue(finalDistance < 0.1,
            "Final position should be within 10cm of target, got " + finalDistance + "m");

        // tracking error should stay reasonable throughout
        assertTrue(sim.maxTrackingErrorM() < 0.5,
            "Max tracking error was " + sim.maxTrackingErrorM() + "m");
    }

    @Test
    void planAcrossFieldBetweenHubs() {
        // Cross-field path: from the blue starting line all the way to the red
        // approach. The route has to clear the hub and both bumps; alliance
        // filtering does not apply to physical structures, which GamePackQueriesTest
        // pins through pointInObstacle.
        CorePose start = new CorePose(1.5, 4.0346, 0.0);
        Point2d end = new Point2d(10.0, 4.0346);

        TempoSimulator sim = new TempoSimulator(start, end, Alliance.BLUE);
        sim.run();

        assertTrue(sim.durationS() > 2.0, "should take >2s to cross the field");
        assertTrue(sim.durationS() < 15.0, "should finish within 15s");

        CorePose finalPose = sim.finalPose();
        double finalDistance = Math.hypot(
            finalPose.xM() - end.xM(),
            finalPose.yM() - end.yM());
        assertTrue(finalDistance < 0.15,
            "Final position within 15cm, got " + finalDistance);
    }

    @Test
    void pathActuallyAvoidsObstacles() {
        // start and end in the upper half of the field (y > hub), both past
        // the hub's X range. Direct line from (3.0, 4.8) to (6.5, 4.8)
        // grazes the top of the hub (which extends to y=4.73). Tempo needs
        // to route slightly higher to avoid it.
        //
        // the gap is tight: the upper bump starts at y=4.64 and the hub reaches
        // y=4.73, and both are blue-alliance, so routing between them depends on
        // the inflation radius. The config below uses a 0.25 m radius, which
        // leaves room.
        Tempo.resetForTesting();
        Tempo.configureForTesting(TestConfigs.exact(
            ReplanSettings.defaults(),
            TrajectoryConstraints.defaults(),
            FollowerGains.defaults(),
            RobotFootprint.circle(0.25)), PACK_PATH);

        CorePose start = new CorePose(3.0, 4.8, 0.0);
        Point2d end = new Point2d(6.5, 4.8);

        TempoSimulator sim = new TempoSimulator(start, end, Alliance.BLUE);
        sim.run();

        // blue hub at (4.6256, 4.0346), apothem ~0.6m. Top of hub at
        // y=4.73. The robot should never go below y=4.73 in the hub's
        // x range (where the hub is present).
        double hubX = 4.6256;
        double hubTop = 4.73;
        double hubApothemX = 0.61;

        for (TempoSimulator.Frame f : sim.frames()) {
            double x = f.actualPose().xM();
            double y = f.actualPose().yM();

            // in the hub's X range the robot stays above the hub (y > hubTop),
            // since the leg starts and ends above it.
            if (Math.abs(x - hubX) < hubApothemX) {
                assertTrue(y > hubTop - 0.05,
                    String.format(
                        "robot entered hub obstacle at t=%.2f, pose=(%.3f, %.3f)",
                        f.timeS(), x, y));
            }
        }

        // the leg arrives at the target.
        double finalDist = Math.hypot(
            sim.finalPose().xM() - end.xM(),
            sim.finalPose().yM() - end.yM());
        assertTrue(finalDist < 0.2,
            "should arrive near target, got " + finalDist + "m off");
    }

    @Test
    void neutralOriginAutoIsNotFlipped() {
        // a NEUTRAL origin auto stays unflipped for any runtime alliance.
        CorePose start = new CorePose(1.5, 4.0346, 0.0);
        Point2d end = new Point2d(3.3000, 4.0346);

        TempoAuto auto = Composer.startAt(start)
            .originAlliance(Alliance.NEUTRAL)
            .to(end)
            .build();
        auto.tick(start, 0.0);
        assertFalse(auto.isFlipped(), "NEUTRAL origin auto should not be flipped");

        TempoSimulator sim = new TempoSimulator(start, end, Alliance.BLUE);
        sim.run();
        double dist = Math.hypot(sim.finalPose().xM() - end.xM(), sim.finalPose().yM() - end.yM());
        assertTrue(dist < 0.1, "should arrive within 10cm, got " + dist);
    }

    /** the CSV a team plots the run from: a header, then one row per recorded frame. */
    @Test
    void theCsvExportCarriesEveryFrame() throws IOException {
        CorePose start = new CorePose(1.5, 4.0346, 0.0);
        Point2d end = new Point2d(6.0, 6.5);   // blue start -> far +Y side

        TempoSimulator sim = new TempoSimulator(start, end, Alliance.BLUE);
        sim.run();

        Path csvOut = Files.createTempFile("tempo-sim-", ".csv");
        try {
            sim.writeCsv(csvOut);

            List<String> lines = Files.readAllLines(csvOut);
            assertEquals(sim.frames().size() + 1, lines.size(),
                "one header and one row per frame");
            assertTrue(lines.get(0).startsWith("time_s,"), "header row: " + lines.get(0));
            assertEquals(lines.get(0).split(",").length, lines.get(1).split(",").length,
                "row: " + lines.get(1));
        } finally {
            Files.deleteIfExists(csvOut);
        }
    }
}
