package com.tempo.config;

import static edu.wpi.first.units.Units.Hertz;
import static edu.wpi.first.units.Units.Kilograms;
import static edu.wpi.first.units.Units.Meters;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.tempo.TrajectoryConstraints;
import org.junit.jupiter.api.Test;

/**
 * {@code TempoConfig#withTerrain} installs or replaces terrain caps, and leaves every other
 * setting of the config as it was.
 */
class TempoConfigWithTerrainTest {

    private static TestConfigs.Part swerve() {
        return c -> c.withModule(new ModuleConfigs().wheelRadius(0.0508).topSpeed(4.5).cof(1.1).motor(edu.wpi.first.math.system.plant.DCMotor.getKrakenX60Foc(1)).ratio(6.75).statorCurrentLimit(60.0).motorCount(1)).withMass(Kilograms.of(55)).withModuleOffsets(new edu.wpi.first.math.geometry.Translation2d(0.3, 0.3), new edu.wpi.first.math.geometry.Translation2d(0.3, -0.3), new edu.wpi.first.math.geometry.Translation2d(-0.3, 0.3), new edu.wpi.first.math.geometry.Translation2d(-0.3, -0.3));
    }

    private static TempoConfig configured() {
        return TestConfigs.assemble(swerve(), c -> c.withFrame(0.7, 0.7).withBumpers(new BumperConfigs().thickness(0.09)), c -> c.withLimits(LimitsConfigs.of(new TrajectoryConstraints(4.0, 3.0, 5.0, 0, 0))), c -> c.withReplanning(new ReplanningConfigs().drift(Meters.of(0.4)).rate(Hertz.of(8))), c -> c.withPID(3.0, 4.0));
    }

    /** an unconfigured robot reads Infinity, the sentinel for "uncapped". */
    @Test
    void anUnconfiguredRobotIsUncapped() {
        TempoConfig config = configured();
        assertTrue(config.terrain().perIdCapMps().isEmpty());
        assertEquals(Double.POSITIVE_INFINITY, config.terrain().defaultCapMps(), 0.0);
        assertEquals(Double.POSITIVE_INFINITY, config.terrain().capFor("bumpLeft"), 0.0);
    }

    /**
     * Caps can be installed and changed after configuration, and the copy carries every other
     * field unchanged.
     */
    @Test
    void withTerrainInstallsCapsAndPreservesEverythingElse() {
        TempoConfig before = configured();
        TempoConfig after = configured().withTerrain(new TerrainConfigs()
            .defaultCap(2.5)
            .cap("bumpLeft", 1.0));

        assertEquals(2.5, after.terrain().defaultCapMps(), 1e-12);
        assertEquals(1.0, after.terrain().capFor("bumpLeft"), 1e-12);
        assertEquals(2.5, after.terrain().capFor("bumpRight"), 1e-12);

        // every other value, field for field.
        assertEquals(before.constraints().maxVelocityMps(), after.constraints().maxVelocityMps(),
            1e-12);
        assertEquals(before.constraints().maxAccelerationMps2(),
            after.constraints().maxAccelerationMps2(), 1e-12);
        assertEquals(before.gains().kpXy(), after.gains().kpXy(), 1e-12);
        assertEquals(before.gains().kpTheta(), after.gains().kpTheta(), 1e-12);
        assertEquals(before.replanSettings().trackingErrorThresholdM(),
            after.replanSettings().trackingErrorThresholdM(), 1e-12);
        assertEquals(before.replanSettings().minIntervalS(),
            after.replanSettings().minIntervalS(), 1e-12);
        assertEquals(before.replanSettings().blendDurationS(),
            after.replanSettings().blendDurationS(), 1e-12);
        assertEquals(before.replanSettings().enabled(), after.replanSettings().enabled());
        assertEquals(before.replanSettings().asyncReplan(), after.replanSettings().asyncReplan());
        assertEquals(before.robotRadiusM(), after.robotRadiusM(), 1e-12);
        assertEquals(before.footprint().vertices().size(), after.footprint().vertices().size());
        assertEquals(before.defaultTranslationToleranceM(), after.defaultTranslationToleranceM(),
            1e-12);
        assertEquals(before.defaultRotationToleranceRad(), after.defaultRotationToleranceRad(),
            1e-12);
        assertEquals(before.drivetrainType(), after.drivetrainType());
        assertEquals(before.trackWidthM(), after.trackWidthM(), 1e-12);
        assertEquals(before.maxAngularVelocityRadps(), after.maxAngularVelocityRadps(), 1e-12);
        assertEquals(before.followerLatencyS(), after.followerLatencyS(), 1e-12);
        assertTrue(after.hasModulePhysics(), "the swerve module physics must survive");
        assertEquals(before.moduleConfig().wheelRadiusM(), after.moduleConfig().wheelRadiusM());
        assertEquals(before.moduleConfig().maxDriveSpeedMps(),
            after.moduleConfig().maxDriveSpeedMps());
        assertEquals(before.robotMassKg(), after.robotMassKg(), 1e-12);
        assertEquals(4, after.moduleOffsets().length);
        assertEquals(before.preplanAhead(), after.preplanAhead());
        assertTrue(before.terrain().perIdCapMps().isEmpty());
    }

    @Test
    void terrainSettersChangeTheGroupAndReturnIt() {
        TerrainConfigs terrain = new TerrainConfigs();
        assertSame(terrain, terrain.cap("bump", 2.0));
        assertSame(terrain, terrain.defaultCap(1.5).cap("ramp", 1.0));
        assertEquals(Double.POSITIVE_INFINITY, new TerrainConfigs().capFor("bump"));
        assertEquals(2.0, terrain.capFor("bump"));
        assertEquals(1.0, terrain.capFor("ramp"));
        assertEquals(1.5, terrain.capFor("other"));
    }

    @Test
    void withTerrainRefusesNull() {
        assertThrows(NullPointerException.class, () -> configured().withTerrain(null));
    }
}
