package com.tempo.config;

import com.tempo.TrajectoryConstraints;
import edu.wpi.first.math.system.plant.DCMotor;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;

class ModuleConfigsTest {

    // a Kraken X60 FOC geared 6.75:1 (SDS MK4i L2). withReduction bakes the gear
    // reduction into the motor, so getTorque() returns wheel-side torque directly.
    private static DCMotor krakenL2() {
        return DCMotor.getKrakenX60Foc(1).withReduction(6.75);
    }

    private static ModuleConfigs krakenConfig() {
        return new ModuleConfigs().wheelRadius(0.0508).topSpeed(// 2-inch wheel radius
            5.5).cof(// max drive speed at wheel (m/s)
            1.1).motor(// Colson on carpet
            krakenL2()).ratio(1.0).statorCurrentLimit(// geared drive motor
            60.0).motorCount(1);
    }

    // Constructor validation

    @Test
    void rejectsZeroWheelRadius() {
        assertThrows(IllegalArgumentException.class, () ->
            new ModuleConfigs().wheelRadius(0.0).topSpeed(5.5).cof(1.1).motor(krakenL2()).ratio(1.0).statorCurrentLimit(60.0).motorCount(1));
    }

    @Test
    void rejectsNegativeWheelRadius() {
        assertThrows(IllegalArgumentException.class, () ->
            new ModuleConfigs().wheelRadius(-0.05).topSpeed(5.5).cof(1.1).motor(krakenL2()).ratio(1.0).statorCurrentLimit(60.0).motorCount(1));
    }

    @Test
    void rejectsZeroMaxDriveSpeed() {
        assertThrows(IllegalArgumentException.class, () ->
            new ModuleConfigs().wheelRadius(0.0508).topSpeed(0.0).cof(1.1).motor(krakenL2()).ratio(1.0).statorCurrentLimit(60.0).motorCount(1));
    }

    @Test
    void rejectsZeroWheelCof() {
        assertThrows(IllegalArgumentException.class, () ->
            new ModuleConfigs().wheelRadius(0.0508).topSpeed(5.5).cof(0.0).motor(krakenL2()).ratio(1.0).statorCurrentLimit(60.0).motorCount(1));
    }

    @Test
    void rejectsZeroDriveCurrentLimit() {
        assertThrows(IllegalArgumentException.class, () ->
            new ModuleConfigs().wheelRadius(0.0508).topSpeed(5.5).cof(1.1).motor(krakenL2()).ratio(1.0).statorCurrentLimit(0.0).motorCount(1));
    }

    @Test
    void rejectsZeroDriveMotorCount() {
        assertThrows(IllegalArgumentException.class, () ->
            new ModuleConfigs().wheelRadius(0.0508).topSpeed(5.5).cof(1.1).motor(krakenL2()).ratio(1.0).statorCurrentLimit(60.0).motorCount(0));
    }

    @Test
    void rejectsNegativeDriveMotorCount() {
        assertThrows(IllegalArgumentException.class, () ->
            new ModuleConfigs().wheelRadius(0.0508).topSpeed(5.5).cof(1.1).motor(krakenL2()).ratio(1.0).statorCurrentLimit(60.0).motorCount(-1));
    }

    @Test
    void rejectsNullDriveMotor() {
        assertThrows(NullPointerException.class, () ->
            new ModuleConfigs().wheelRadius(0.0508).topSpeed(5.5).cof(1.1).motor(null).ratio(1.0).statorCurrentLimit(60.0).motorCount(1));
    }

    // Accessors

    @Test
    void storedFieldsAreAccessible() {
        DCMotor motor = krakenL2();
        ModuleConfigs config =
            new ModuleConfigs().wheelRadius(0.0508).topSpeed(5.5).cof(1.1).motor(motor).ratio(1.0).statorCurrentLimit(60.0).motorCount(1);

        assertEquals(0.0508, config.wheelRadiusM(), 1e-12);
        assertEquals(5.5, config.maxDriveSpeedMps(), 1e-12);
        assertEquals(1.1, config.wheelCof(), 1e-12);
        assertEquals(motor.stallTorqueNewtonMeters, config.driveMotor().stallTorqueNewtonMeters);
        assertEquals(motor.freeSpeedRadPerSec, config.driveMotor().freeSpeedRadPerSec);
        assertEquals(motor.stallCurrentAmps, config.driveMotor().stallCurrentAmps);
        assertEquals(motor.freeCurrentAmps, config.driveMotor().freeCurrentAmps);
        assertEquals(60.0, config.driveCurrentLimitA(), 1e-12);
        assertEquals(1, config.driveMotorCount());
    }

    // driveWheelTorqueNm

    @Test
    void torqueIsPositiveForKrakenAtLimit() {
        assertTrue(krakenConfig().driveWheelTorqueNm() > 0.0);
    }

    @Test
    void torqueIsWheelSideFromGearedMotor() {
        // the geared motor's getTorque() already includes the reduction; torque
        // scales by motor count only.
        ModuleConfigs config = krakenConfig();
        double expected = krakenL2().getTorque(60.0) * 1;
        assertEquals(expected, config.driveWheelTorqueNm(), 1e-9);
    }

    @Test
    void torqueScalesWithMotorCount() {
        ModuleConfigs one =
            new ModuleConfigs().wheelRadius(0.0508).topSpeed(5.5).cof(1.1).motor(krakenL2()).ratio(1.0).statorCurrentLimit(60.0).motorCount(1);
        ModuleConfigs two =
            new ModuleConfigs().wheelRadius(0.0508).topSpeed(5.5).cof(1.1).motor(krakenL2()).ratio(1.0).statorCurrentLimit(60.0).motorCount(2);
        assertEquals(one.driveWheelTorqueNm() * 2, two.driveWheelTorqueNm(), 1e-9);
    }

    // deriveConstraints

    @Test
    void derivedVelocityEqualsMaxDriveSpeed() {
        TrajectoryConstraints c = krakenConfig().deriveConstraints(55.0, 4);
        assertEquals(5.5, c.maxVelocityMps(), 1e-9);
    }

    @Test
    void derivedAccelIsPositive() {
        TrajectoryConstraints c = krakenConfig().deriveConstraints(55.0, 4);
        assertTrue(c.maxAccelerationMps2() > 0.0);
    }

    @Test
    void derivedCentripetalIsPositive() {
        TrajectoryConstraints c = krakenConfig().deriveConstraints(55.0, 4);
        assertTrue(c.maxCentripetalMps2() > 0.0);
    }

    @Test
    void derivedAccelIsLessThanOrEqualFrictionLimit() {
        // the traction ceiling applies even when motor force is higher.
        ModuleConfigs config = krakenConfig();
        TrajectoryConstraints c = config.deriveConstraints(55.0, 4);
        double frictionCeiling = config.wheelCof() * 9.81;
        assertTrue(c.maxAccelerationMps2() <= frictionCeiling + 1e-9);
    }

    @Test
    void heavierRobotProducesLowerTorqueAccel() {
        ModuleConfigs config = krakenConfig();
        double lightAccel = config.deriveConstraints(40.0, 4).maxAccelerationMps2();
        double heavyAccel = config.deriveConstraints(80.0, 4).maxAccelerationMps2();
        assertTrue(lightAccel > heavyAccel,
            "Lighter robot should have higher acceleration; light=" + lightAccel
                + " heavy=" + heavyAccel);
    }

    @Test
    void higherCofProducesHigherFrictionAccel() {
        // use a light robot (20 kg) so friction is the limiting factor for both COF values.
        ModuleConfigs lowCof =
            new ModuleConfigs().wheelRadius(0.0508).topSpeed(5.5).cof(0.8).motor(krakenL2()).ratio(1.0).statorCurrentLimit(60.0).motorCount(1);
        ModuleConfigs highCof =
            new ModuleConfigs().wheelRadius(0.0508).topSpeed(5.5).cof(1.4).motor(krakenL2()).ratio(1.0).statorCurrentLimit(60.0).motorCount(1);
        double lowAccel = lowCof.deriveConstraints(20.0, 4).maxAccelerationMps2();
        double highAccel = highCof.deriveConstraints(20.0, 4).maxAccelerationMps2();
        assertTrue(highAccel > lowAccel,
            "Higher COF should yield higher friction accel; low=" + lowAccel
                + " high=" + highAccel);
    }

    // deriveFeedforwardLatency

    @Test
    void derivedFeedforwardLatencyIsConservativeAndPositive() {
        // a Kraken swerve gets a small physics-seeded lead of a few tens of ms, above zero
        // and within the 50 ms cap.
        double lead = krakenConfig().deriveFeedforwardLatency(55.0, 4);
        assertTrue(lead > 0.0 && lead <= 0.05,
            "feedforward lead should be in (0, 50ms]; got " + lead);
    }

    @Test
    void heavierRobotGetsMoreLead() {
        // more inertia per module -> slower velocity loop -> larger lead (until clamped).
        ModuleConfigs config = krakenConfig();
        assertTrue(config.deriveFeedforwardLatency(70.0, 4)
            >= config.deriveFeedforwardLatency(40.0, 4));
    }

    @Test
    void moduleBuiltConfigDerivesFollowerLatency_explicitOverrides() {
        var offsets = new edu.wpi.first.math.geometry.Translation2d[] {
            new edu.wpi.first.math.geometry.Translation2d(0.3, 0.3),
            new edu.wpi.first.math.geometry.Translation2d(0.3, -0.3),
            new edu.wpi.first.math.geometry.Translation2d(-0.3, 0.3),
            new edu.wpi.first.math.geometry.Translation2d(-0.3, -0.3),
        };
        TempoConfig derived = new TempoConfig()
            .withModule(krakenConfig()).withMass(edu.wpi.first.units.Units.Kilograms.of(55.0)).withModuleOffsets(offsets)
            .withFootprint(RobotFootprint.square(0.8));
        // no explicit followerLatency -> it's derived from the module (non-zero).
        assertEquals(krakenConfig().deriveFeedforwardLatency(55.0, 4),
            derived.followerLatencyS(), 1e-9);

        TempoConfig explicit = new TempoConfig()
            .withModule(krakenConfig()).withMass(edu.wpi.first.units.Units.Kilograms.of(55.0)).withModuleOffsets(offsets)
            .withFootprint(RobotFootprint.square(0.8))
            .withLag(edu.wpi.first.units.Units.Milliseconds.of(12));
        assertEquals(0.012, explicit.followerLatencyS(), 1e-9); // explicit wins

        // only the derived latency is an estimate a route replaces with the lag it measures:
        // a stated one and a calibrated lag are kept
        assertTrue(derived.followerLatencyEstimated());
        assertFalse(explicit.followerLatencyEstimated());
        TestConfigs.Part swerve = c -> c.withModule(krakenConfig()).withMass(edu.wpi.first.units.Units.Kilograms.of(55.0)).withModuleOffsets(offsets);
        TestConfigs.Part footprint = c -> c.withFootprint(RobotFootprint.square(0.8));
        TempoConfig calibrated =
            TestConfigs.assemble(swerve, footprint, c -> c.withMeasured(new MeasuredConfigs().lag(0.045)));
        assertEquals(0.045, calibrated.followerLatencyS(), 1e-12);
        assertFalse(calibrated.followerLatencyEstimated());
        TempoConfig noLag =
            TestConfigs.assemble(swerve, footprint, c -> c.withMeasured(new MeasuredConfigs().maxVelocity(4.0)));
        assertTrue(noLag.followerLatencyEstimated());
        assertTrue(TestConfigs.withGains(noLag, noLag.gains()).followerLatencyEstimated());

        // a runtime warmed under the estimate is not the one a config stating the same number
        // builds: only the first is led by the lag its route measures
        TempoConfig sameNumber = TestConfigs.assemble(c -> c.withModule(krakenConfig()).withMass(edu.wpi.first.units.Units.Kilograms.of(55.0)).withModuleOffsets(offsets).withLag(edu.wpi.first.units.Units.Seconds.of(derived.followerLatencyS())), footprint);
        TempoConfig again = TestConfigs.assemble(swerve, footprint);
        assertEquals(again.followerLatencyS(), sameNumber.followerLatencyS());
        assertFalse(com.tempo.internal.LiveConfig.sameRouteInputs(again, sameNumber));
        assertTrue(com.tempo.internal.LiveConfig.sameRouteInputs(again,
            TestConfigs.assemble(swerve, footprint)));

        var block = com.tempo.internal.ConfigHandle.settingsBlock(derived);
        assertTrue(block.get("followerLatencyEstimated").getAsBoolean());
        assertFalse(com.tempo.internal.ConfigHandle.settingsBlock(explicit)
            .has("followerLatencyEstimated"));
        assertFalse(com.tempo.internal.ConfigHandle.settingsBlock(calibrated)
            .has("followerLatencyEstimated"));

        // only a latency taken from the measured lag is calibrated, which is what leads a
        // swerve's direction by the measured steering lag. A stated latency is not, even one
        // equal to the calibrated lag
        assertTrue(calibrated.followerLatencyCalibrated());
        assertTrue(TestConfigs.withGains(calibrated, calibrated.gains()).followerLatencyCalibrated());
        assertFalse(derived.followerLatencyCalibrated());
        assertFalse(explicit.followerLatencyCalibrated());
        assertFalse(noLag.followerLatencyCalibrated());
        MeasuredConfigs twoLags = new MeasuredConfigs().lag(0.045).steeringLag(0.030);
        TempoConfig statedAlike = TestConfigs.assemble(c -> c.withModule(krakenConfig()).withMass(edu.wpi.first.units.Units.Kilograms.of(55.0)).withModuleOffsets(offsets).withLag(edu.wpi.first.units.Units.Seconds.of(0.045)), footprint, c -> c.withMeasured(twoLags));
        TempoConfig calibratedTwo = TestConfigs.assemble(swerve, footprint, c -> c.withMeasured(twoLags));
        assertEquals(calibratedTwo.followerLatencyS(), statedAlike.followerLatencyS());
        assertFalse(statedAlike.followerLatencyCalibrated());
        assertTrue(calibratedTwo.followerLatencyCalibrated());
        assertFalse(com.tempo.internal.LiveConfig.sameRouteInputs(calibratedTwo, statedAlike));
        assertTrue(com.tempo.internal.ConfigHandle.settingsBlock(calibratedTwo)
            .get("followerLatencyCalibrated").getAsBoolean());
        assertFalse(com.tempo.internal.ConfigHandle.settingsBlock(statedAlike)
            .has("followerLatencyCalibrated"));
        assertFalse(com.tempo.internal.ConfigHandle.settingsBlock(derived)
            .has("followerLatencyCalibrated"));
    }

    @Test
    void krakenConfigReachesTheConfiguredTractionCeiling() {
        TrajectoryConstraints c = krakenConfig().deriveConstraints(55.0, 4);

        assertTrue(c.maxVelocityMps() > 4.0 && c.maxVelocityMps() <= 6.0,
            "velocity should be 4-6 m/s for Kraken swerve; got " + c.maxVelocityMps());
        assertEquals(10.791, c.maxAccelerationMps2(), 1e-9);
        assertTrue(c.maxCentripetalMps2() > 3.0 && c.maxCentripetalMps2() < 12.0,
            "centripetal should be 3-12 m/s^2 for Kraken swerve; got " + c.maxCentripetalMps2());
    }
}
