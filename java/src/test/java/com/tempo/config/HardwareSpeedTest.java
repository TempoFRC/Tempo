package com.tempo.config;

import com.tempo.Speed;
import com.tempo.TrajectoryConstraints;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.system.plant.DCMotor;
import org.junit.jupiter.api.Test;
import static org.junit.jupiter.api.Assertions.*;

class HardwareSpeedTest {
    @Test void resolvedLevelsFollowConfigurationReplacement() {
        var original = swerve(55, 80, 6.75, 1.1);
        var changed = TestConfigs.withConstraints(original, new TrajectoryConstraints(1, 1, 1, 0, 0));
        for (Speed level : Speed.values()) {
            var before = level.of(original);
            var after = level.of(changed);
            assertNotEquals(before, after);
            assertEquals(before, level.of(original));
            assertEquals(after, level.of(changed));
        }
    }

    @Test void mk5iR2CurrentAndGripMatchTheEditorModel() {
        var motor = DCMotor.getKrakenX60(1).withReduction(6.03);
        var full = new ModuleConfigs().wheelRadius(0.0508).topSpeed(5.0).cof(1.1).motor(motor).ratio(1.0).statorCurrentLimit(80).motorCount(1);
        var limited = new ModuleConfigs().wheelRadius(0.0508).topSpeed(5.0).cof(1.1).motor(motor).ratio(1.0).statorCurrentLimit(40).motorCount(1);
        // a launch from rest pays the static 15% of the loss at the measured speed
        double staticLoss = 0.15 * motor.getCurrent(5.0 / 0.0508, 12.0);
        assertEquals(Math.min(motor.getTorque(80 - staticLoss) * 4 / 0.0508 / 55, 1.1 * 9.81),
            full.deriveConstraints(55, 4).maxAccelerationMps2(), 1e-9);
        assertEquals(motor.getTorque(40 - staticLoss) * 4 / 0.0508 / 55,
            limited.deriveConstraints(55, 4).maxAccelerationMps2(), 1e-9);
        assertEquals(motor.getTorque(80 - staticLoss) * 4 / 0.0508 / 110,
            full.deriveConstraints(110, 4).maxAccelerationMps2(), 1e-9);
    }

    private TempoConfig swerve(double mass, double current, double gearing, double cof) {
        return new TempoConfig()
            .withModule(new ModuleConfigs().wheelRadius(0.0508).topSpeed(5.5 * 6.75 / gearing).cof(cof).motor(DCMotor.getKrakenX60Foc(1)).ratio(gearing).statorCurrentLimit(current).motorCount(1))
            .withMass(edu.wpi.first.units.Units.Kilograms.of(mass))
            .withModuleOffsets(new Translation2d(0.3, 0.3), new Translation2d(0.3, -0.3),
                new Translation2d(-0.3, 0.3), new Translation2d(-0.3, -0.3));
    }

    @Test void gripLimitedPresetsUseConfiguredTractionBudgets() {
        var config = swerve(55, 80, 6.75, 1.1);
        var full = Speed.FULL.of(config);
        var careful = Speed.CAREFUL.of(config);
        assertEquals(config.constraints(), full);
        assertEquals(5.225, careful.maxVelocityMps(), 1e-9);
        assertEquals(9.7119, careful.maxAccelerationMps2(), 1e-9);
        assertEquals(9.7119, careful.maxCentripetalMps2(), 1e-9);
        assertShareOfFull(0.50, full, Speed.HALF.of(config));
        assertShareOfFull(0.25, full, Speed.CRAWL.of(config));
    }

    private static void assertShareOfFull(double share, TrajectoryConstraints full, TrajectoryConstraints level) {
        assertEquals(full.maxVelocityMps() * share, level.maxVelocityMps(), 1e-12);
        assertEquals(full.maxAccelerationMps2() * share, level.maxAccelerationMps2(), 1e-12);
        assertEquals(full.maxCentripetalMps2() * share, level.maxCentripetalMps2(), 1e-12);
        assertEquals(full.startVelocityMps(), level.startVelocityMps(), 0);
        assertEquals(full.endVelocityMps(), level.endVelocityMps(), 0);
        assertEquals(full.maxSteerRateRadps(), level.maxSteerRateRadps(), 0);
        assertEquals(full.maxAngularVelocityRadS() * share, level.maxAngularVelocityRadS(), 1e-12);
        assertEquals(full.maxAngularAccelerationRadS2() * share, level.maxAngularAccelerationRadS2(), 1e-12);
    }

    @Test void shareLevelsScaleTheInheritedRobotAngularCaps() {
        var config = new TempoConfig().withModule(new ModuleConfigs().wheelRadius(0.0508).topSpeed(5.5).cof(1.1).motor(DCMotor.getKrakenX60Foc(1)).ratio(6.75).statorCurrentLimit(80).motorCount(1)).withMass(edu.wpi.first.units.Units.Kilograms.of(55)).withModuleOffsets(new Translation2d(0.3, 0.3), new Translation2d(0.3, -0.3), new Translation2d(-0.3, 0.3), new Translation2d(-0.3, -0.3)).withLimits(new LimitsConfigs().maxAngularVelocity(edu.wpi.first.units.Units.RadiansPerSecond.of(6)).maxAngularAcceleration(edu.wpi.first.units.Units.RadiansPerSecondPerSecond.of(20)));
        var full = Speed.FULL.of(config);
        assertEquals(0.0, full.maxAngularVelocityRadS(), 0, "FULL inherits the robot caps");
        assertEquals(3.0, Speed.HALF.of(config).maxAngularVelocityRadS(), 1e-12);
        assertEquals(10.0, Speed.HALF.of(config).maxAngularAccelerationRadS2(), 1e-12);
        assertEquals(1.5, Speed.CRAWL.of(config).maxAngularVelocityRadS(), 1e-12);
        assertEquals(5.0, Speed.CRAWL.of(config).maxAngularAccelerationRadS2(), 1e-12);
        var leg = TestConfigs.withConstraints(config, new TrajectoryConstraints(4, 3, 2, 0, 0, 0, 2.0, 8.0));
        assertEquals(1.0, Speed.HALF.of(leg).maxAngularVelocityRadS(), 1e-12);
        assertEquals(4.0, Speed.HALF.of(leg).maxAngularAccelerationRadS2(), 1e-12);
    }

    @Test void motorForceRespondsToCurrentGearingAndMass() {
        var weak = swerve(55, 10, 6.75, 1.1);
        double acceleration = Speed.CAREFUL.of(weak).maxAccelerationMps2();
        assertEquals(weak.constraints().maxAccelerationMps2() * 0.85, acceleration, 1e-9);
        assertEquals(acceleration * 2, Speed.CAREFUL.of(swerve(55, 20, 6.75, 1.1)).maxAccelerationMps2(), 1e-9);
        assertEquals(acceleration / 2, Speed.CAREFUL.of(swerve(110, 10, 6.75, 1.1)).maxAccelerationMps2(), 1e-9);
        assertEquals(acceleration / 2, Speed.CAREFUL.of(swerve(55, 10, 3.375, 1.1)).maxAccelerationMps2(), 1e-9);
        assertTrue(Speed.CAREFUL.of(swerve(55, 80, 6.75, 0.5)).maxAccelerationMps2()
            < Speed.CAREFUL.of(swerve(55, 80, 6.75, 1.1)).maxAccelerationMps2());
    }

    @Test void configurationCopiesRetainPhysicsAndExplicitCaps() {
        var config = swerve(55, 80, 6.75, 1.1);
        var cap = new TrajectoryConstraints(2, 3, 4, 0.4, 0.5, 7);
        var copy = TestConfigs.withReplanSettings(TestConfigs.withGains(TestConfigs.withConstraints(config, cap), config.gains()), config.replanSettings()).withTerrain(config.terrain());
        assertTrue(copy.hasModulePhysics());
        assertEquals(cap, Speed.FULL.of(copy));
        assertEquals(cap, Speed.CAREFUL.of(copy));
        assertShareOfFull(0.50, cap, Speed.HALF.of(copy));
        assertShareOfFull(0.25, cap, Speed.CRAWL.of(copy));
    }

    @Test void tankPresetsRetainAndUseBothGearboxes() {
        var side = new TankSideConfigs().motor(DCMotor.getKrakenX60Foc(1)).ratio(8.45).motorCount(2).wheelRadius(0.0762).statorCurrentLimit(20);
        var drive = new TankConfigs().left(side).right(side).topSpeed(5.6).trackWidth(0.6).cof(1.1);
        var config = new TempoConfig().withTank(drive).withMass(55)
            .withFootprint(RobotFootprint.square(0.8));
        assertEquals(drive.maxDriveSpeedMps(), config.differentialConfig().maxDriveSpeedMps());
        assertEquals(drive.trackWidthM(), config.differentialConfig().trackWidthM());
        var careful = Speed.CAREFUL.of(config);
        assertEquals(5.32, careful.maxVelocityMps(), 1e-9);
        assertEquals(config.constraints().maxAccelerationMps2() * 0.85, careful.maxAccelerationMps2(), 1e-9);
        assertEquals(careful, Speed.CAREFUL.of(TestConfigs.withGains(config, config.gains())));
        assertShareOfFull(0.50, Speed.FULL.of(config), Speed.HALF.of(config));
        assertShareOfFull(0.25, Speed.FULL.of(config), Speed.CRAWL.of(config));
    }
}
