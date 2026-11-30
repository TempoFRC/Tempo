package com.tempo.config;

import com.tempo.Speed;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.units.Units;
import org.junit.jupiter.api.Test;
import static org.junit.jupiter.api.Assertions.*;

class DrivetrainLimitMathTest {
    @Test void equalPeaksAreGripLimitedAndLowerCurrentOnlyReducesLongitudinalAcceleration() {
        var motor = com.tempo.PinnedMotors.krakenX60Foc(1).withReduction(5.27);
        var full = new ModuleConfigs().wheelRadius(0.0508).topSpeed(5.86).cof(1.2).motor(motor).ratio(1.0).statorCurrentLimit(120).motorCount(1);
        var low = new ModuleConfigs().wheelRadius(0.0508).topSpeed(5.86).cof(1.2).motor(motor).ratio(1.0).statorCurrentLimit(20).motorCount(1);
        var fullLimits = full.deriveConstraints(61.23496995, 4);
        var lowLimits = low.deriveConstraints(61.23496995, 4);
        assertEquals(11.772, fullLimits.maxAccelerationMps2(), 1e-10);
        assertEquals(11.772, fullLimits.maxCentripetalMps2(), 1e-10);
        assertEquals(4 * (9.37 / 483) * (20 - 0.15 * motor.getCurrent(5.86 / 0.0508, 12))
            * 5.27 / 0.0508 / 61.23496995,
            lowLimits.maxAccelerationMps2(), 1e-10);
        assertEquals(fullLimits.maxCentripetalMps2(), lowLimits.maxCentripetalMps2());
    }

    @Test void availableWheelTorqueCannotExceedNominalVoltageStallTorque() {
        var motor = DCMotor.getNEO(1).withReduction(6);
        var module = new ModuleConfigs().wheelRadius(0.05).topSpeed(4).cof(1.2).motor(motor).ratio(1.0).statorCurrentLimit(200).motorCount(2);
        var side = new TankSideConfigs().motor(motor).ratio(1.0).motorCount(2).wheelRadius(0.05).statorCurrentLimit(200);
        assertEquals(2 * 2.6 * 6, module.driveWheelTorqueNm(), 1e-10);
        assertEquals(2 * 2.6 * 6 / 0.05, side.tractiveForceN(), 1e-10);
    }

    @Test void everyPresetBudgetsPerMotorCurrentBeforeClampingItToStall() {
        double[] currents = {10, 80, 105, 120, 200, 400};
        // FULL and CAREFUL budget current and grip; HALF and CRAWL take shares of FULL.
        double[] fractions = {1, 0.85, 1, 1};
        double[] gripFractions = {1, 0.90, 1, 1};
        double[] shares = {1, 1, 0.50, 0.25};
        for (double current : currents) {
            var motor = DCMotor.getNEO(1).withReduction(6);
            double ratedSpeed = motor.freeSpeedRadPerSec * 0.05;
            var module = new ModuleConfigs().wheelRadius(0.05).topSpeed(ratedSpeed).cof(1.2).motor(motor).ratio(1.0).statorCurrentLimit(current).motorCount(1);
            var swerve = new TempoConfig().withModule(module).withMass(Units.Kilograms.of(200))
                .withModuleOffsets(new Translation2d(0.3, 0.3), new Translation2d(0.3, -0.3),
                    new Translation2d(-0.3, 0.3), new Translation2d(-0.3, -0.3));
            var side = new TankSideConfigs().motor(motor).ratio(1.0).motorCount(2).wheelRadius(0.05).statorCurrentLimit(current);
            var tank = new TempoConfig()
                .withTank(new TankConfigs().left(side).right(side).topSpeed(ratedSpeed).trackWidth(0.6).cof(1.2))
                .withMass(200)
                .withFootprint(RobotFootprint.square(0.8));
            for (var speed : Speed.values()) {
                int i = speed.ordinal();
                double force = 4 * (2.6 / 105) * (Math.min(current * fractions[i], 105) - 0.15 * 1.8) * 6 / 0.05;
                double lateral = 1.2 * 9.81 * gripFractions[i] * shares[i];
                double acceleration = Math.min(force / 200, 1.2 * 9.81 * gripFractions[i]) * shares[i];
                for (var config : new TempoConfig[] {swerve, tank}) {
                    var limits = speed.of(config);
                    assertEquals(acceleration, limits.maxAccelerationMps2(), 1e-10,
                        speed + " at " + current + " A");
                    assertEquals(lateral, limits.maxCentripetalMps2(), 1e-10);
                }
            }
        }
    }

    @Test void invalidHardwareAndDerivationInputsAreRejected() {
        var motor = DCMotor.getNEO(1).withReduction(6);
        var module = new ModuleConfigs().wheelRadius(0.05).topSpeed(4).cof(1.2).motor(motor).ratio(1.0).statorCurrentLimit(40).motorCount(1);
        for (double invalid : new double[] {0, -1, Double.NaN, Double.POSITIVE_INFINITY}) {
            assertThrows(IllegalArgumentException.class,
                () -> new ModuleConfigs().wheelRadius(invalid).topSpeed(4).cof(1.2).motor(motor).ratio(1.0).statorCurrentLimit(40).motorCount(1));
            assertThrows(IllegalArgumentException.class,
                () -> new ModuleConfigs().wheelRadius(0.05).topSpeed(invalid).cof(1.2).motor(motor).ratio(1.0).statorCurrentLimit(40).motorCount(1));
            assertThrows(IllegalArgumentException.class,
                () -> new ModuleConfigs().wheelRadius(0.05).topSpeed(4).cof(invalid).motor(motor).ratio(1.0).statorCurrentLimit(40).motorCount(1));
            assertThrows(IllegalArgumentException.class,
                () -> new ModuleConfigs().wheelRadius(0.05).topSpeed(4).cof(1.2).motor(motor).ratio(1.0).statorCurrentLimit(invalid).motorCount(1));
            assertThrows(IllegalArgumentException.class, () -> module.deriveConstraints(invalid, 4));
        }
        assertThrows(IllegalArgumentException.class, () -> module.deriveConstraints(55, 0));
        assertThrows(IllegalArgumentException.class, () -> module.deriveConstraints(55, -1));
    }
}
