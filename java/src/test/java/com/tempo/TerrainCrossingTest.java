package com.tempo;

import com.tempo.config.ModuleConfigs;
import com.tempo.config.TerrainConfigs;
import com.tempo.config.TestConfigs;
import static com.tempo.TestPoses.wpiPose;

import edu.wpi.first.math.geometry.Pose2d;

import com.tempo.internal.CorePose;

import com.tempo.internal.Point2d;

import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;

import com.tempo.config.RobotFootprint;
import com.tempo.config.TempoConfig;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
import com.tempo.internal.HeadingSpec;

/**
 * End-to-end terrain crossing through the FFI: a v2 pack with a terrain block
 * straddling the path. By default the terrain is a hard obstacle (routed around);
 * a segment that opts in with {@code .cross("block")} routes straight through it.
 */
class TerrainCrossingTest {
    // a terrain block [7,9]x[2,6]; start (1,4) -> end (15,4) goes straight through
    // when crossed, and must route around otherwise. Terrain carries no incline or
    // speed fields; it is a named zone, and extra fields parse leniently.
    private static final String PACK =
            "[meta]\nname=\"T\"\nyear=2026\nversion=1\n\n"
                    + "[field]\nlengthM=16.0\nwidthM=8.0\norigin=\"alwaysBlue\"\nsymmetry=\"none\"\n\n"
                    + "[[terrain]]\nid=\"block\"\nshape=\"rectangle\"\nminM=[7.0,2.0]\nmaxM=[9.0,6.0]\n"
                    + "alliance=\"neutral\"\n"
                    + "[[terrain]]\nid=\"small\"\nshape=\"rectangle\"\nminM=[3.0,0.5]\nmaxM=[4.0,1.5]\n"
                    + "alliance=\"neutral\"\n";

    private static TempoConfig config() {
        return TestConfigs.exact(
                ReplanSettings.defaults(),
                TrajectoryConstraints.defaults(),
                FollowerGains.defaults(),
                RobotFootprint.circle(0.1));
    }

    @BeforeEach
    void setUp(@TempDir Path dir) throws IOException {
        Path pack = dir.resolve("terrain.toml");
        Files.writeString(pack, PACK);
        Tempo.configureForTesting(config(), pack);
    }

    @AfterEach
    void tearDown() {
        Tempo.resetForTesting();
    }

    private static boolean pathCrossesBlock(
            java.util.List<Composer.Crossing> crossings, double[] crossSpeed) {
        Replanner r =
                Replanner.build(
                        Tempo.pack(),
                        Tempo.config(),
                        Alliance.BLUE,
                        HeadingSpec.hold(0.0),
                        new CorePose(1.0, 4.0, 0.0),
                        new Point2d(15.0, 4.0),
                        0.0,
                        Tempo.pack().defaultAvoidMask(),
                        java.util.List.of(),
                        java.util.List.of(),
                        crossings,
                        crossSpeed);
        try {
            for (CorePose p : r.corePlannedPoses(80)) {
                if (p.xM() >= 7.0 && p.xM() <= 9.0 && p.yM() >= 2.0 && p.yM() <= 6.0) {
                    return true;
                }
            }
            return false;
        } finally {
            r.close();
        }
    }

    @Test
    void crossRoutesOverTerrain() {
        // .cross(Terrain.named("block")) makes the block passable on this leg.
        assertTrue(
                pathCrossesBlock(
                        java.util.List.of(new Composer.Crossing("block", 0.0)), null),
                "crossing should drive over the block");
    }

    @Test
    void defaultRoutesAroundTerrain() {
        // no crossings -> terrain is a hard obstacle, routed around.
        assertFalse(pathCrossesBlock(java.util.List.of(), null), "default should route around the block");
    }

    @Test
    void crossWithSpeedCapStillRoutesOver() {
        // a cross-speed cap doesn't change routing, only the speed inside the zone.
        double[] caps = {2.0};
        assertTrue(
                pathCrossesBlock(
                        java.util.List.of(new Composer.Crossing("block", 0.0)), caps),
                "crossing with a speed cap should still drive over the block");
    }

    @Test
    void crossingDepthPreservesTheNativeAllowanceWithoutAddingATarget() {
        Composer composer = Composer.startAt(wpiPose(1, 4, 0.2))
                .to(15, 4).cross(Terrain.named("block").crossingDepth(1.0));
        try (TempoAuto auto = composer.build()) {
            var crossing = auto.segmentsView().get(0).crossings().get(0);
            assertEquals(2.0, crossing.allowanceM());
            assertNull(crossing.target());
            String json = RouteSerializer.serialize(new CorePose(1, 4, 0.2), Alliance.BLUE,
                    auto.segmentsView(), 0, java.util.List.of(), 0);
            var serialized = com.google.gson.JsonParser.parseString(json).getAsJsonObject()
                    .getAsJsonArray("segments").get(0).getAsJsonObject()
                    .getAsJsonArray("crossings").get(0).getAsJsonObject();
            assertEquals(2.0, serialized.get("allowanceM").getAsDouble());
            assertFalse(serialized.has("target"));
        }
    }

    @Test
    void crossingTargetJsonPreservesPoseHeadingAndOverrides() {
        Terrain terrain = Terrain.named("block");
        var pose = com.tempo.wpi.Pose.at(8, 5).heading(1.7);
        Terrain[] crossings = {terrain.target(8, 5), terrain.target(pose),
                terrain.target(pose, 0.4), terrain.target(pose, 0.0)};
        Double[] headings = {null, 1.7, 0.4, 0.0};
        for (int i = 0; i < crossings.length; i++) {
            Composer composer = Composer.startAt(wpiPose(1, 4, 0.2))
                    .to(15, 4).cross(crossings[i]);
            String json;
            try (TempoAuto auto = composer.build()) {
                json = RouteSerializer.serialize(new CorePose(1, 4, 0.2), Alliance.BLUE,
                        auto.segmentsView(), 0, java.util.List.of(), 0);
            }
            var target = com.google.gson.JsonParser.parseString(json).getAsJsonObject()
                    .getAsJsonArray("segments").get(0).getAsJsonObject()
                    .getAsJsonArray("crossings").get(0).getAsJsonObject().getAsJsonObject("target");
            assertEquals(8, target.get("xM").getAsDouble());
            assertEquals(5, target.get("yM").getAsDouble());
            assertEquals(headings[i] != null, target.has("headingRad"));
            if (headings[i] != null) assertEquals(headings[i], target.get("headingRad").getAsDouble());
        }
    }

    @Test
    void directReplannerKeepsTheTargetAndHeading() throws ReflectiveOperationException {
        var handleField = Replanner.class.getDeclaredField("handle");
        handleField.setAccessible(true);
        for (Double heading : new Double[] {null, 0.4}) {
            for (int viaMode : new int[] {0, 1, 2}) {
                try (Replanner replanner = Replanner.build(
                        Tempo.pack(), Tempo.config(), Alliance.BLUE, HeadingSpec.hold(0.2),
                        new CorePose(1, 4, 0.2), new Point2d(15, 4), 0, 0,
                        java.util.List.of(), java.util.List.of(),
                        java.util.List.of(new Composer.Crossing("block", 0, new Point2d(8, 5), heading)), null,
                        Control.standard(), CurveStyle.SMOOTH,
                        viaMode == 0 ? java.util.List.of() : java.util.List.of(new Point2d(12, 4)),
                        java.util.List.of(), null, RobotExtension.none(), viaMode == 2 ? new double[] {0.8} : null)) {
                    CorePose[] poses = replanner.corePlannedPoses(1000);
                    double[] headings = replanner.sampledRotationHeadings(1000);
                    double nearest = java.util.Arrays.stream(poses)
                            .mapToDouble(p -> Math.hypot(p.xM() - 8, p.yM() - 5)).min().orElseThrow();
                    assertTrue(nearest < 0.04, "the route must pass through the target");
                    int insideCount = 0;
                    for (int i = 0; i < poses.length; i++) {
                        if (poses[i].xM() > 7.2 && poses[i].xM() < 8.8) {
                            insideCount++;
                            assertEquals(heading == null ? 0.2 : heading, headings[i], 1e-6);
                        }
                    }
                    assertTrue(insideCount > 0);
                    // Terrain [7,9], body radius .1, and .02 clearance set the crossing endpoints.
                    for (double x : new double[] {6.88, 9.12, 12}) {
                        if (x == 12 && viaMode != 2) continue;
                        double lower = 0, upper = 30;
                        for (int i = 0; i < 40; i++) {
                            double middle = (lower + upper) / 2;
                            if (replanner.targetPose(middle).getX() < x) lower = middle;
                            else upper = middle;
                        }
                        var target = new com.tempo.internal.CTargetState();
                        assertTrue(com.tempo.internal.TempoNative.INSTANCE.tempo_replanner_target_state(
                                (com.sun.jna.Pointer) handleField.get(replanner), upper, target.getPointer()) != 0);
                        target.read();
                        assertTrue(Math.hypot(target.vx_mps, target.vy_mps) > 0.1);
                        if (x == 12) assertTrue(Math.hypot(target.vx_mps, target.vy_mps) <= 0.8 + 1e-6);
                        else assertEquals(0, target.vy_mps, 1e-6);
                    }
                }
            }
        }
    }

    @Test
    void composerRuntimeKeepsPoseHeadingAndOverrideThroughTheTarget() {
        for (double heading : new double[] {1.7, 0.0}) {
            Terrain terrain = Terrain.named("block");
            Pose2d pose = wpiPose(8, 5, 1.7);
            Terrain crossing = heading == 1.7 ? terrain.target(pose) : terrain.target(pose, heading);
            Composer composer = Composer.startAt(wpiPose(1, 4, 0.2)).originAlliance(Alliance.BLUE)
                    .to(15, 4).cross(crossing);
            try (TempoAuto auto = com.tempo.internal.ComposerAccess.newRuntime(composer)) {
                auto.tick(new CorePose(1, 4, 0.2), 0);
                double nearest = java.util.Arrays.stream(auto.plannedPath())
                        .mapToDouble(p -> Math.hypot(p.getX() - 8, p.getY() - 5)).min().orElseThrow();
                assertTrue(nearest < 0.15, "the serialized crossing target must reach the native auto");
                int contacts = 0;
                for (int i = 0; i <= 1000; i++) {
                    CorePose expected = auto.coreExpectedPose(i * 0.02);
                    if (expected != null && expected.xM() > 7.2 && expected.xM() < 8.8) {
                        contacts++;
                        assertEquals(heading, expected.headingRad(), 1e-6);
                    }
                }
                assertTrue(contacts > 0);
            }
        }
    }

    @Test
    void nonfinitePoseHeadingIsRejectedAtAuthoring() {
        Composer composer = Composer.startAt(wpiPose(1, 4, 0)).to(15, 4);
        assertThrows(IllegalArgumentException.class,
                () -> composer.cross(Terrain.named("block").target(wpiPose(8, 5, Double.NaN))));
    }

    @Test
    void directReplannerRejectsTargetOutsideNamedTerrain() {
        assertThrows(TempoException.class, () -> Replanner.build(
                Tempo.pack(), Tempo.config(), Alliance.BLUE, HeadingSpec.hold(0.2),
                new CorePose(1, 4, 0.2), new Point2d(15, 4), 0, 0,
                java.util.List.of(), java.util.List.of(),
                java.util.List.of(new Composer.Crossing("block", 0, new Point2d(6, 5), null)), null));
    }

    @Test
    void directTargetMetadataUsesCrossingOrderNotTerrainIndex() {
        try (Replanner replanner = Replanner.build(
                Tempo.pack(), Tempo.config(), Alliance.BLUE, HeadingSpec.hold(0.2),
                new CorePose(1, 1, 0.2), new Point2d(6, 1), 0, 0,
                java.util.List.of(), java.util.List.of(),
                java.util.List.of(new Composer.Crossing("small", 0, new Point2d(3.5, 1), null)), null)) {
            double nearest = java.util.Arrays.stream(replanner.plannedPoses(1000))
                    .mapToDouble(p -> Math.hypot(p.getX() - 3.5, p.getY() - 1)).min().orElseThrow();
            assertTrue(nearest < 0.02);
        }
    }

    @Test
    void composerRunsTargetedCrossingsOnAnyLeg() {
        for (boolean laterLeg : new boolean[] {false, true}) {
            Composer route = Composer.startAt(wpiPose(1, 4, 0.2)).originAlliance(Alliance.BLUE);
            if (laterLeg) route.to(3, 4);
            route.to(15, 4).cross(Terrain.named("block").target(8, 5));
            com.tempo.sim.SimRun run = com.tempo.sim.SimRun.of(route).go();
            double nearest = run.frames().stream()
                    .mapToDouble(f -> Math.hypot(f.pose().getX() - 8, f.pose().getY() - 5))
                    .min().orElseThrow();
            assertTrue(nearest < 0.08, "missed terrain target: " + nearest);
            Pose2d end = run.finalPose();
            assertTrue(Math.hypot(end.getX() - 15, end.getY() - 4) < 0.06,
                    "ended short of the goal: " + end);
        }
    }
    /**
     * A crossing whose terrain lies off the leg's straight line is planned through the edge
     * point nearest that line: the leg from (2, 7) to (8, 6.5) passes about 0.65 m above the
     * pad at [4, 6] x [4, 6], so it crosses at the corner (6, 6), and the robot's center passes
     * the corner without standing inside. The leg ends on arrival instead of waiting out the
     * settle watchdog, which ended it 1 s after its last centimetre of progress. A krakenX60
     * swerve's derived limits and lag keep the robot off the corner. Mirrors the Rust
     * {@code crossing_at_an_edge} and Python cases.
     */
    @Test
    void aCrossingAtTheTerrainEdgeEndsOnArrival(@TempDir Path dir) throws IOException {
        Path pack = dir.resolve("edge.toml");
        Files.writeString(pack,
                "[meta]\nname=\"edge\"\nyear=2026\nversion=1\n\n"
                        + "[field]\nlengthM=16.0\nwidthM=8.0\norigin=\"alwaysBlue\"\n\n"
                        + "[[terrain]]\nid=\"pad\"\nshape=\"rectangle\"\nminM=[4.0,4.0]\nmaxM=[6.0,6.0]\n");
        com.tempo.config.TestConfigs.Part swerve = c -> c.withModule(new ModuleConfigs().wheelRadius(0.0508).topSpeed(4.8).cof(1.2).motor(edu.wpi.first.math.system.plant.DCMotor.getKrakenX60(1)).ratio(6.027).statorCurrentLimit(60.0).motorCount(1)).withMass(edu.wpi.first.units.Units.Kilograms.of(55)).withModuleOffsets(new edu.wpi.first.math.geometry.Translation2d(0.28, 0.28), new edu.wpi.first.math.geometry.Translation2d(0.28, -0.28), new edu.wpi.first.math.geometry.Translation2d(-0.28, 0.28), new edu.wpi.first.math.geometry.Translation2d(-0.28, -0.28));
        Tempo.resetForTesting();
        Tempo.configureForTesting(TestConfigs.assemble(swerve), pack);
        Composer route = Composer.startAt(wpiPose(2, 7, 0)).originAlliance(Alliance.BLUE)
                .to(8, 6.5).cross(Terrain.named("pad"));
        com.tempo.sim.SimRun run = com.tempo.sim.SimRun.of(route).go();
        assertFalse(run.frames().stream().anyMatch(f -> f.pose().getX() >= 4.0
                        && f.pose().getX() <= 6.0 && f.pose().getY() >= 4.0
                        && f.pose().getY() <= 6.0),
                "the case needs a robot whose center never stands on the pad");
        double arrived = run.frames().stream()
                .filter(f -> Math.hypot(f.pose().getX() - 8, f.pose().getY() - 6.5) <= 0.05)
                .mapToDouble(com.tempo.sim.SimRun.Frame::timeS)
                .min().orElseThrow();
        assertTrue(run.duration() - arrived <= 0.3,
                "completed at " + run.duration() + " s, arrived at " + arrived + " s");
    }
}
