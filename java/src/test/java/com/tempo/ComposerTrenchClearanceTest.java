package com.tempo;

import com.tempo.config.ModuleConfigs;
import com.tempo.config.BumperConfigs;
import com.tempo.config.Corner;
import com.tempo.config.TestConfigs;
import com.tempo.internal.CoreSpeeds;

import com.tempo.internal.CorePose;

import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.Kilograms;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.tempo.config.TempoConfig;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.system.plant.DCMotor;
import java.nio.file.Path;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Test;

class ComposerTrenchClearanceTest {
    private static final double LENGTH_M = 16.541;
    private static final double WIDTH_M = 8.0693;
    private static final double HALF_BUMPER_M = 0.46355;

    @AfterEach
    void cleanup() {
        Tempo.resetForTesting();
    }

    private static void configure(boolean chamfered) {
        configure(chamfered, 30);
    }

    private static void configure(boolean chamfered, double frameInches) {
        Tempo.resetForTesting();
        BumperConfigs bumpers = new BumperConfigs().thickness(Inches.of(3.25));
        if (chamfered) {
            bumpers.chamferCorner(Corner.FRONT_LEFT, 0.0508)
                .chamferCorner(Corner.FRONT_RIGHT, 0.0508);
        }
        TestConfigs.Part footprint =
            c -> c.withFrame(Inches.of(frameInches), Inches.of(frameInches)).withBumpers(bumpers);
        TestConfigs.Part swerve = c -> c.withModule(new ModuleConfigs().wheelRadius(0.0508).topSpeed(4.5).cof(1.1).motor(DCMotor.getKrakenX60Foc(1)).ratio(6.75).statorCurrentLimit(60).motorCount(1)).withMass(Kilograms.of(55)).withModuleOffsets(new Translation2d(0.3, 0.3), new Translation2d(0.3, -0.3), new Translation2d(-0.3, 0.3), new Translation2d(-0.3, -0.3));
        Tempo.configureForTesting(TestConfigs.assemble(swerve, footprint),
            Path.of("../assets/fields/rebuilt-2026.toml"));
    }

    @Test
    void rightTrenchUsesTheNearbyExitOnBothAlliances() {
        verifyRoutes(false);
    }

    @Test
    void rightTrenchToRightTrenchDoesNotZigzag() {
        verifyRoutes(true);
    }

    @Test
    void extendedMultiLegRouteCanDetourToAnAuthoredTerrainTarget() {
        for (boolean chamfered : new boolean[] {false, true}) {
            configure(chamfered, 26);
            com.tempo.internal.LiveAlliance.sourceForTesting(() -> Alliance.BLUE);
            CorePose start = new CorePose(6.483, 6.243, 0.028);
            Composer path = Composer.startAt(start)
                .resetOdometry(true)
                .originAlliance(Alliance.BLUE)
                .limits(new TrajectoryConstraints(5.45, 8.847, 11.772, 0, 5))
                .to(8.774, 2.301, new Rotation2d(-0.847))
                    .extension(RobotExtension.rect(0.1, 0, 0, 0))
                .limits(new TrajectoryConstraints(5.45, 8.847, 11.772, 0, 0))
                .to(1.167, 2.039, new Rotation2d(-2.157))
                .to(2.693, 6.8, new Rotation2d(-3.139))
                    .rotationTarget(0.788, 1.571)
                .to(9.421, 7.25)
                .to(14.698, 2.922)
                    .cross(Terrain.named("bumpLeft").target(4.626, 5.559));
            try (TempoAuto auto = path.build()) {
                CorePose pose = start;
                double crossingDistance = Double.POSITIVE_INFINITY;
                int highestSegment = -1;
                double now = 0;
                for (int i = 0; i < 6000; i++) {
                    now = i * 0.01;
                    CoreSpeeds command = auto.tick(pose, now);
                    highestSegment = Math.max(highestSegment, auto.currentSegment());
                    if (auto.currentSegment() == 4) {
                        crossingDistance = Math.min(crossingDistance,
                            Math.hypot(pose.xM() - 4.626, pose.yM() - 5.559));
                    }
                    assertTrue(Double.isFinite(command.vxMps()) && Double.isFinite(command.vyMps())
                        && Double.isFinite(command.omegaRadPs()));
                    if (auto.isComplete(now)) break;
                    double sin = Math.sin(pose.headingRad()), cos = Math.cos(pose.headingRad());
                    pose = new CorePose(
                        pose.xM() + (command.vxMps() * cos - command.vyMps() * sin) * 0.01,
                        pose.yM() + (command.vxMps() * sin + command.vyMps() * cos) * 0.01,
                        pose.headingRad() + command.omegaRadPs() * 0.01);
                }
                assertTrue(auto.isComplete(now), "Route did not complete");
                assertEquals(4, highestSegment);
                assertEquals(0, auto.skippedSegments());
                assertEquals(0, auto.missedSegments());
                assertTrue(crossingDistance < 0.08, "Crossing target miss: " + crossingDistance);
                assertTrue(Math.hypot(pose.xM() - 14.698, pose.yM() - 2.922) < 0.08);
            }
        }
    }

    @Test
    void targetedBumpCrossingDoesNotInsertStops() {
        for (boolean chamfered : new boolean[] {false, true}) {
            for (Alliance alliance : new Alliance[] {Alliance.BLUE, Alliance.RED}) {
                configure(chamfered);
                com.tempo.internal.LiveAlliance.sourceForTesting(() -> alliance);
                CorePose start = new CorePose(15.477, 2.053, 0);
                CorePose goal = new CorePose(8.721, 3.801, 0);
                CorePose target = new CorePose(11.901, 2.519, 0);
                if (alliance == Alliance.RED) {
                    start = mirror(start);
                    goal = mirror(goal);
                    target = mirror(target);
                }
                Composer path = Composer
                    .startAt(start)
                    .resetOdometry(true)
                    .originAlliance(alliance)
                    .speed(Speed.FULL)
                    .to(goal.xM(), goal.yM())
                        .cross(Terrain.named("bumpLeft").target(target.xM(), target.yM()))
                        .replanning(ReplanSettings.defaults().disabled());
                try (TempoAuto auto = path.build()) {
                    CorePose pose = start;
                    double nearest = Double.POSITIVE_INFINITY;
                    for (int i = 0; i < 2000; i++) {
                        double now = i * 0.01;
                        nearest = Math.min(nearest, Math.hypot(pose.xM() - target.xM(), pose.yM() - target.yM()));
                        CoreSpeeds command = auto.tick(pose, now);
                        if (auto.isComplete(now)) break;
                        if (Math.hypot(pose.xM() - start.xM(), pose.yM() - start.yM()) > 0.3
                            && Math.hypot(pose.xM() - goal.xM(), pose.yM() - goal.yM()) > 0.3) {
                            assertTrue(command.linearSpeed() > 0.1, "Automatic crossing stop at " + pose);
                        }
                        double sin = Math.sin(pose.headingRad()), cos = Math.cos(pose.headingRad());
                        pose = new CorePose(
                            pose.xM() + (command.vxMps() * cos - command.vyMps() * sin) * 0.01,
                            pose.yM() + (command.vxMps() * sin + command.vyMps() * cos) * 0.01,
                            pose.headingRad() + command.omegaRadPs() * 0.01);
                    }
                    assertTrue(auto.isComplete(20));
                    assertEquals(0, auto.skippedSegments());
                    assertEquals(0, auto.missedSegments());
                    assertTrue(nearest < 0.05, "Crossing target miss: " + nearest);
                }
            }
        }
    }

    private static void verifyRoutes(boolean across) {
        for (boolean chamfered : new boolean[] {false, true}) {
            for (Alliance alliance : new Alliance[] {Alliance.BLUE, Alliance.RED}) {
                configure(chamfered);
                com.tempo.internal.LiveAlliance.sourceForTesting(() -> alliance);
                // center the start between the field wall and the current trench cap.
                double trenchCenterY = Tempo.pack().elementBounds("trenchRight")[1] * 0.5;
                CorePose start = new CorePose(4.522, trenchCenterY, 0);
                CorePose goal = across ? mirror(start) : new CorePose(6.125, 2.682, 0);
                if (alliance == Alliance.RED) {
                    start = mirror(start);
                    goal = mirror(goal);
                }
                Composer path = Composer
                    .startAt(start)
                    .resetOdometry(true)
                    .originAlliance(alliance)
                    .to(goal.xM(), goal.yM());
                try (TempoAuto auto = path.build()) {
                    auto.tick(start, 0);
                    CorePose[] poses = auto.coordination().plannedPoses(1000);
                    assertEquals(0, auto.skippedSegments());
                    assertEquals(1000, poses.length);
                    assertEquals(start.xM(), poses[0].xM(), 1e-9);
                    assertEquals(start.yM(), poses[0].yM(), 1e-9);
                    double margin = Tempo.config().obstacleMarginM();
                    double distance = 0;
                    CorePose previous = start;
                    // planned poses expose the path tangent; this robot holds its authored heading.
                    for (CorePose pose : poses) {
                        distance += Math.hypot(pose.xM() - previous.xM(), pose.yM() - previous.yM());
                        previous = pose;
                        assertTrue(pose.xM() >= HALF_BUMPER_M + margin - 1e-7 && pose.xM() <= LENGTH_M - HALF_BUMPER_M - margin + 1e-7);
                        assertTrue(pose.yM() >= HALF_BUMPER_M + margin - 1e-7 && pose.yM() <= WIDTH_M - HALF_BUMPER_M - margin + 1e-7);
                        assertTrue(pose.yM() >= Math.min(start.yM(), goal.yM()) - Math.max(0.02, margin)
                            && pose.yM() <= Math.max(start.yM(), goal.yM()) + Math.max(0.02, margin),
                            "Automatic trench corner bows toward the field wall");
                    }
                    assertEquals(goal.xM(), previous.xM(), 1e-9);
                    assertEquals(goal.yM(), previous.yM(), 1e-9);
                    assertTrue(distance < (across ? 12 : 4), "Trench route is " + distance + " m");
                }
            }
        }
    }

    private static CorePose mirror(CorePose pose) {
        return new CorePose(LENGTH_M - pose.xM(), WIDTH_M - pose.yM(), pose.headingRad());
    }
}
