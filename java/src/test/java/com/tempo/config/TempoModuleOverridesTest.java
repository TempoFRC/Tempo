package com.tempo.config;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.MetersPerSecond;
import static org.junit.jupiter.api.Assertions.*;

import com.tempo.TrajectoryConstraints;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.LinearVelocity;
import org.junit.jupiter.api.Test;

class TempoModuleOverridesTest {

    private static ModuleConfigs preset() {
        return SwerveModules.SDS.MK5n(
            SwerveModules.SdsMk5Gear.R2, DCMotor.getKrakenX60Foc(1), Amps.of(60));
    }

    private static void assertSameMotor(DCMotor expected, DCMotor actual) {
        assertEquals(expected.getCurrent(0, 12.0), actual.getCurrent(0, 12.0), 1e-12);
        assertEquals(expected.stallTorqueNewtonMeters, actual.stallTorqueNewtonMeters, 1e-12);
        assertEquals(expected.stallCurrentAmps, actual.stallCurrentAmps, 1e-12);
        assertEquals(expected.freeCurrentAmps, actual.freeCurrentAmps, 1e-12);
        assertEquals(expected.freeSpeedRadPerSec, actual.freeSpeedRadPerSec, 1e-12);
    }

    @Test
    void overridesChangeTheModuleAndReturnIt() {
        ModuleConfigs module = preset();
        DCMotor replacement = DCMotor.getNEO(1);

        ModuleConfigs changed = module.tread(WheelTread.VEX_GRIP_V2)
            .wheelRadius(0.045).ratio(5.0).motor(replacement).statorCurrentLimit(45).motorCount(2);

        assertSame(module, changed);
        assertEquals(0.045, changed.wheelRadiusM(), 1e-12);
        assertEquals(1.916, changed.wheelCof(), 1e-12);
        assertEquals(45, changed.driveCurrentLimitA(), 1e-12);
        assertEquals(2, changed.driveMotorCount());
        assertSameMotor(replacement.withReduction(5.0), changed.driveMotor());
        assertEquals(replacement.freeSpeedRadPerSec / 5.0 * 0.045,
            changed.maxDriveSpeedMps(), 1e-12);
    }

    @Test
    void eachPresetCallReturnsItsOwnModule() {
        ModuleConfigs first = preset();
        ModuleConfigs second = preset();
        assertNotSame(first, second);
        first.wheelRadius(0.045).cof(1.9);
        assertEquals(0.0508, second.wheelRadiusM(), 1e-12);
        assertEquals(1.6, second.wheelCof(), 1e-12);
    }

    @Test
    void ratioOverridesAreAbsoluteAndRepeatable() {
        DCMotor base = DCMotor.getKrakenX60Foc(1);
        ModuleConfigs changed = preset().ratio(5.0).ratio(7.0);

        assertSameMotor(base.withReduction(7.0), changed.driveMotor());
        assertEquals(base.freeSpeedRadPerSec / 7.0 * 0.0508, changed.maxDriveSpeedMps(), 1e-12);
        assertSameMotor(changed.driveMotor(), changed.ratio(7.0).driveMotor());
        assertEquals(changed.maxDriveSpeedMps(), changed.ratio(7.0).maxDriveSpeedMps(), 1e-12);
    }

    @Test
    void hardwareOverrideOrderDoesNotChangeEstimatedSpeedOrGearing() {
        DCMotor motor = DCMotor.getNEO(1);
        ModuleConfigs first = preset().wheelRadius(0.04).ratio(7.0).motor(motor);
        ModuleConfigs second = preset().motor(motor).ratio(7.0).wheelRadius(0.04);

        assertSameMotor(motor.withReduction(7.0), first.driveMotor());
        assertSameMotor(first.driveMotor(), second.driveMotor());
        assertEquals(motor.freeSpeedRadPerSec / 7.0 * 0.04, first.maxDriveSpeedMps(), 1e-12);
        assertEquals(first.maxDriveSpeedMps(), second.maxDriveSpeedMps(), 1e-12);
    }

    @Test
    void measuredSpeedSurvivesHardwareOverridesInEitherOrder() {
        DCMotor motor = DCMotor.getNEO(1);
        ModuleConfigs first = preset().topSpeed(3.5).wheelRadius(0.04).ratio(7.0).motor(motor);
        ModuleConfigs second = preset().motor(motor).ratio(7.0).wheelRadius(0.04).topSpeed(3.5);

        assertEquals(3.5, first.maxDriveSpeedMps(), 1e-12);
        assertEquals(3.5, second.maxDriveSpeedMps(), 1e-12);
        assertSameMotor(first.driveMotor(), second.driveMotor());
    }

    @Test
    void explicitSpeedEqualToEstimateStillStopsAutomaticRecalculation() {
        double speed = preset().maxDriveSpeedMps();

        assertEquals(speed, preset().topSpeed(speed).wheelRadius(0.04).ratio(7).maxDriveSpeedMps(), 1e-12);
        assertNotEquals(speed, preset().wheelRadius(0.04).ratio(7).maxDriveSpeedMps(), 1e-12);
    }

    @Test
    void fromGearingPreservesMeasuredSpeedAndAbsoluteRatioMetadata() {
        DCMotor base = DCMotor.getKrakenX60Foc(1);
        ModuleConfigs original = new ModuleConfigs().wheelRadius(0.0508).topSpeed(4.3).cof(1.2).motor(base).ratio(6.75).statorCurrentLimit(65).motorCount(2);
        assertSameMotor(base.withReduction(6.75), original.driveMotor());
        assertEquals(4.3, original.maxDriveSpeedMps(), 1e-12);

        ModuleConfigs changed = original.ratio(5).ratio(7).wheelRadius(0.04).motor(DCMotor.getNEO(1));
        assertEquals(4.3, changed.maxDriveSpeedMps(), 1e-12);
        assertSameMotor(DCMotor.getNEO(1).withReduction(7), changed.driveMotor());
        assertEquals(1.2, changed.wheelCof(), 1e-12);
        assertEquals(65, changed.driveCurrentLimitA(), 1e-12);
        assertEquals(2, changed.driveMotorCount());
    }

    @Test
    void typedOverridesConvertUnitsAndKeepMeasuredSpeed() {
        ModuleConfigs config = preset().topSpeed(MetersPerSecond.of(4.0))
            .wheelRadius(Inches.of(1.75)).statorCurrentLimit(Amps.of(50));

        assertEquals(0.04445, config.wheelRadiusM(), 1e-12);
        assertEquals(4.0, config.maxDriveSpeedMps(), 1e-12);
        assertEquals(50, config.driveCurrentLimitA(), 1e-12);
    }

    @Test
    void treadAndCofOverridesUseTheLastExplicitGripValue() {
        assertEquals(1.3, preset().tread(WheelTread.SPIKE_GRIP).cof(1.3).wheelCof(), 1e-12);
        assertEquals(1.916, preset().cof(1.3).tread(WheelTread.VEX_GRIP_V2).wheelCof(), 1e-12);
    }

    @Test
    void mk5PresetsDefaultToSpikeGripForEveryRatio() {
        DCMotor motor = DCMotor.getKrakenX60Foc(1);
        for (SwerveModules.SdsMk5Gear gear : SwerveModules.SdsMk5Gear.values()) {
            ModuleConfigs[] modules = {
                SwerveModules.SDS.MK5i(gear, motor, Amps.of(60)),
                SwerveModules.SDS.MK5n(gear, motor, Amps.of(60)),
            };
            for (ModuleConfigs module : modules) {
                assertEquals(WheelTread.SPIKE_GRIP.cof(), module.wheelCof(), 1e-12);
                assertEquals(0.0508, module.wheelRadiusM(), 1e-12);
                assertSameMotor(motor.withReduction(gear.driveRatio()), module.driveMotor());
                assertEquals(motor.freeSpeedRadPerSec / gear.driveRatio() * 0.0508,
                    module.maxDriveSpeedMps(), 1e-12);

                TrajectoryConstraints light = module.deriveConstraints(10, 4);
                TrajectoryConstraints heavy = module.deriveConstraints(300, 4);
                assertEquals(1.6 * 9.81, light.maxAccelerationMps2(), 1e-12);
                assertEquals(1.6 * 9.81, light.maxCentripetalMps2(), 1e-12);
                double heavyMotorLimit = module.driveMotor().getTorque(60 - 0.15 * motor.freeCurrentAmps)
                    / 0.0508 * 4 / 300;
                assertEquals(heavyMotorLimit, heavy.maxAccelerationMps2(), 1e-12);
                assertEquals(1.6 * 9.81, heavy.maxCentripetalMps2(), 1e-12);
            }
        }
    }

    @Test
    void mk4FamilyPresetsDefaultToTheColsonGrip() {
        DCMotor motor = DCMotor.getKrakenX60Foc(1);
        Current current = Amps.of(60);
        ModuleConfigs[] modules = {
            SwerveModules.SDS.MK4(SwerveModules.SdsMk4Gear.L2, motor, current),
            SwerveModules.SDS.MK4i(SwerveModules.SdsMk4iGear.L2, motor, current),
            SwerveModules.SDS.MK4c(SwerveModules.SdsMk4cGear.L2_PLUS, motor, current),
            SwerveModules.SDS.MK4n(SwerveModules.SdsMk4nGear.L2_PLUS, motor, current),
        };
        for (ModuleConfigs module : modules) {
            assertEquals(WheelTread.COLSON.cof(), module.wheelCof(), 1e-12);
            assertEquals(0.899 * 9.81, module.deriveConstraints(10, 4).maxAccelerationMps2(), 1e-12);
        }
    }

    @Test
    void presetsWithNoMeasuredTreadAssumeACofOfOne() {
        DCMotor motor = DCMotor.getKrakenX60Foc(1);
        Current current = Amps.of(60);
        ModuleConfigs[] modules = {
            SwerveModules.WCP.SwerveX(SwerveModules.WcpSwerveXGear.X1_10T, motor, current),
            SwerveModules.WCP.SwerveXFlipped(SwerveModules.WcpSwerveXFlippedGear.X3_12T, motor, current),
            SwerveModules.WCP.SwerveXFlippedBelt(
                SwerveModules.WcpSwerveXFlippedBeltGear.RATIO_6_55, motor, current),
            SwerveModules.WCP.SwerveX2(SwerveModules.WcpSwerveX2Gear.X2_11T, motor, current),
            SwerveModules.WCP.SwerveX2s(SwerveModules.WcpSwerveX2sGear.X2_18T, motor, current),
            SwerveModules.WCP.SwerveXs(SwerveModules.WcpSwerveXsGear.X1_13T, motor, current),
            SwerveModules.REV.MaxSwerve(SwerveModules.RevMaxSwerveGear.EXTRA_HIGH_1, motor, current),
            SwerveModules.TTB.ThriftySwerve(SwerveModules.ThriftySwerveGear.T13_16, motor, current),
        };
        for (ModuleConfigs module : modules) assertEquals(1.0, module.wheelCof(), 1e-12);
    }

    @Test
    void unrelatedOverridesPreserveEstimatedSpeedMetadata() {
        ModuleConfigs config = preset().tread(WheelTread.BLACK_NITRILE).cof(1.4)
            .statorCurrentLimit(40).motorCount(2).ratio(8).wheelRadius(0.04);

        assertEquals(DCMotor.getKrakenX60Foc(1).freeSpeedRadPerSec / 8 * 0.04,
            config.maxDriveSpeedMps(), 1e-12);
        assertEquals(1.4, config.wheelCof(), 1e-12);
    }

    @Test
    void aGearedMotorAtRatioOneKeepsItsModel() {
        DCMotor geared = DCMotor.getKrakenX60Foc(1).withReduction(6.75);
        ModuleConfigs changed = new ModuleConfigs().wheelRadius(0.0508).topSpeed(4.5).cof(1.1)
            .motor(geared).ratio(1.0).statorCurrentLimit(60)
            .tread(WheelTread.VEX_GRIP_V2).wheelRadius(0.04).statorCurrentLimit(50).motorCount(2);

        assertSameMotor(geared, changed.driveMotor());
        assertEquals(4.5, changed.maxDriveSpeedMps(), 1e-12);
        assertEquals(0.04, changed.wheelRadiusM(), 1e-12);
        assertEquals(50, changed.driveCurrentLimitA(), 1e-12);
        assertEquals(2, changed.driveMotorCount());
        assertEquals(3.8, changed.topSpeed(3.8).maxDriveSpeedMps(), 1e-12);
    }

    @Test
    void aModuleBuiltFromNothingTakesRatioAndMotorOverrides() {
        ModuleConfigs module = new ModuleConfigs().wheelRadius(0.045).topSpeed(4.0).cof(1.2)
            .motor(DCMotor.getKrakenX60Foc(1)).ratio(6.75).statorCurrentLimit(60);

        module.ratio(5).motor(DCMotor.getNEO(1));
        assertSameMotor(DCMotor.getNEO(1).withReduction(5), module.driveMotor());
        assertEquals(4.0, module.maxDriveSpeedMps(), 1e-12);
    }

    @Test
    void treadCoefficientsProduceTheirGripCapsWithoutChangingHardware() {
        WheelTread[] treads = WheelTread.values();
        double[] coefficients = {1.6, 1.916, 1.542, 0.978, 0.899};
        ModuleConfigs original = preset();
        double heavyRobotAcceleration = original.deriveConstraints(300, 4).maxAccelerationMps2();

        for (int i = 0; i < treads.length; i++) {
            ModuleConfigs config = preset().tread(treads[i]);
            TrajectoryConstraints light = config.deriveConstraints(10, 4);
            TrajectoryConstraints heavy = config.deriveConstraints(300, 4);
            assertEquals(coefficients[i], treads[i].cof(), 1e-12);
            assertEquals(coefficients[i], config.wheelCof(), 1e-12);
            assertEquals(coefficients[i] * 9.81, light.maxAccelerationMps2(), 1e-12);
            assertEquals(coefficients[i] * 9.81, light.maxCentripetalMps2(), 1e-12);
            assertEquals(heavyRobotAcceleration, heavy.maxAccelerationMps2(), 1e-12);
            assertEquals(coefficients[i] * 9.81, heavy.maxCentripetalMps2(), 1e-12);
            assertEquals(original.maxDriveSpeedMps(), config.maxDriveSpeedMps(), 1e-12);
            assertSameMotor(original.driveMotor(), config.driveMotor());
        }
    }

    @Test
    void currentAndMotorCountOverridesAffectTorqueWithoutChangingMotorModel() {
        ModuleConfigs original = preset();
        ModuleConfigs two = preset().statorCurrentLimit(30).motorCount(2);

        assertEquals(original.driveWheelTorqueNm(), two.driveWheelTorqueNm(), 1e-12);
        assertSameMotor(original.driveMotor(), two.driveMotor());
        assertEquals(original.maxDriveSpeedMps(), two.maxDriveSpeedMps(), 1e-12);
    }

    @Test
    void rejectsInvalidOverrideAndGearingValues() {
        ModuleConfigs config = preset();
        for (double invalid : new double[] {0, -1, Double.NaN, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY}) {
            assertThrows(IllegalArgumentException.class, () -> config.cof(invalid));
            assertThrows(IllegalArgumentException.class, () -> config.wheelRadius(invalid));
            assertThrows(IllegalArgumentException.class, () -> config.topSpeed(invalid));
            assertThrows(IllegalArgumentException.class, () -> config.statorCurrentLimit(invalid));
            assertThrows(IllegalArgumentException.class, () -> config.ratio(invalid));
            assertThrows(IllegalArgumentException.class, () -> new ModuleConfigs().wheelRadius(0.0508).topSpeed(4.5).cof(1.1).motor(DCMotor.getNEO(1)).ratio(invalid).statorCurrentLimit(60).motorCount(1));
        }
        assertThrows(IllegalArgumentException.class, () -> config.motorCount(0));
        assertThrows(IllegalArgumentException.class, () -> config.motorCount(-1));
    }

    @Test
    void rejectsNullTreadMotorAndMeasurements() {
        ModuleConfigs config = preset();
        assertThrows(NullPointerException.class, () -> config.tread(null));
        assertThrows(NullPointerException.class, () -> config.motor(null));
        assertThrows(NullPointerException.class, () -> config.wheelRadius((Distance) null));
        assertThrows(NullPointerException.class, () -> config.topSpeed((LinearVelocity) null));
        assertThrows(NullPointerException.class, () -> config.statorCurrentLimit((Current) null));
        assertThrows(NullPointerException.class, () -> new ModuleConfigs().wheelRadius(0.0508).topSpeed(4.5).cof(1.1).motor(null).ratio(6.75).statorCurrentLimit(60).motorCount(1));
    }
}
