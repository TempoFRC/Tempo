package com.tempo.config;

import com.tempo.Speed;
import com.tempo.internal.DrivePhysics;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.system.plant.DCMotor;
import java.io.ByteArrayOutputStream;
import java.io.PrintStream;
import java.nio.charset.StandardCharsets;
import org.junit.jupiter.api.Test;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.Kilograms;
import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.MetersPerSecondPerSecond;
import static org.junit.jupiter.api.Assertions.*;

class DrivetrainLossCalibrationTest {
    @Test void sharedDriveModelFixture() throws Exception {
        var fixture = com.google.gson.JsonParser.parseString(java.nio.file.Files.readString(
            java.nio.file.Path.of("../tests/fixtures/api/driveModel.json"))).getAsJsonObject();
        var m = fixture.getAsJsonObject("motor");
        var motor = new DCMotor(m.get("nominalVoltage").getAsDouble(), m.get("stallTorque").getAsDouble(),
            m.get("stallCurrent").getAsDouble(), m.get("freeCurrent").getAsDouble(),
            m.get("freeSpeed").getAsDouble(), 1);
        for (var value : fixture.getAsJsonArray("cases")) {
            var c = value.getAsJsonObject();
            double torque = DrivePhysics.netWheelTorqueNm(motor, c.get("current").getAsDouble(),
                c.get("count").getAsInt(), c.get("speed").getAsDouble(), c.get("radius").getAsDouble(),
                c.get("fraction").getAsDouble());
            assertEquals(c.get("netTorque").getAsDouble(), torque, 1e-12, c.toString());
            String warning = DrivePhysics.calibrationWarning("drive", motor, c.get("current").getAsDouble(),
                c.get("speed").getAsDouble(), c.get("radius").getAsDouble());
            int code = warning == null ? 0 : warning.contains("at or above") ? 1 : 2;
            assertEquals(c.get("warningCode").getAsInt(), code, c.toString());
        }
    }

    @Test void currentAtSpeedUsesTheSameRoundedOperationsAsTheCore() {
        var motor = com.tempo.PinnedMotors.krakenX60Foc(1).withReduction(5.9);
        double stall = Math.max(0, motor.getCurrent(0, 12));
        double loss = Math.max(0, Math.min(40, motor.getCurrent(5.0 / 0.0508, 12)));
        double torque = Math.max(0, motor.getTorque(Math.min(40, stall) - 0.15 * loss));
        assertEquals(Double.doubleToLongBits(torque), Double.doubleToLongBits(
            DrivePhysics.netWheelTorqueNm(motor, 40, 1, 5, 0.0508, 1)));
    }

    private static ModuleConfigs module(double speed, double current, int count) {
        return new ModuleConfigs().wheelRadius(0.048).topSpeed(speed).cof(1.2).motor(com.tempo.PinnedMotors.krakenX60(1)).ratio(5.143).statorCurrentLimit(current).motorCount(count);
    }

    private static TestConfigs.Part swerve(ModuleConfigs module) {
        return c -> c.withModule(module).withMass(Kilograms.of(100)).withModuleOffsets(new Translation2d(0.3, 0.3), new Translation2d(0.3, -0.3), new Translation2d(-0.3, 0.3), new Translation2d(-0.3, -0.3));
    }

    // 2.76 N m of loss at 5.45 m/s, of which a launch from rest pays the static 15%
    private static final double FULL_ACCELERATION =
        (11.955367213114753 - 0.15 * 2.760371914875326) * 4 / 0.048 / 100;

    @Test void measuredTopSpeedCalibratesNetAcceleration() {
        var module = module(5.45, 120, 1);
        var limits = module.deriveConstraints(100, 4);
        assertEquals(11.955367213114753, module.driveWheelTorqueNm(), 1e-12);
        assertEquals(FULL_ACCELERATION, limits.maxAccelerationMps2(), 1e-10);
        assertEquals(11.772, limits.maxCentripetalMps2(), 1e-12);
        assertTrue(module(5.0, 120, 1).deriveConstraints(100, 4).maxAccelerationMps2()
            < limits.maxAccelerationMps2());
    }

    @Test void presetsSubtractTheSamePhysicalLossBeforeApplyingGripCaps() {
        var config = TestConfigs.assemble(swerve(module(5.45, 120, 1)));
        double staticLossTorque = 0.15 * 2.760371914875326;
        assertEquals(FULL_ACCELERATION, Speed.FULL.of(config).maxAccelerationMps2(), 1e-10);
        assertEquals((11.955367213114753 * 0.85 - staticLossTorque) * 4 / 0.048 / 100,
            Speed.CAREFUL.of(config).maxAccelerationMps2(), 1e-10);
        assertEquals(FULL_ACCELERATION * 0.50, Speed.HALF.of(config).maxAccelerationMps2(), 1e-10);
        assertEquals(FULL_ACCELERATION * 0.25, Speed.CRAWL.of(config).maxAccelerationMps2(), 1e-10);
        // 27.71 A of inferred loss: 34 A of CAREFUL's 85% budget clears it, 27.2 A of a
        // 32 A limit does not. HALF and CRAWL share FULL's budget and still resolve.
        var weak = TestConfigs.assemble(swerve(module(5.45, 40, 1)));
        assertTrue(Speed.CRAWL.of(weak).maxAccelerationMps2() > 0);
        assertEquals(0, DrivePhysics.netWheelTorqueNm(weak.moduleConfig().driveMotor(),
            40, 1, 5.45, 0.048, 0.5), 0);
        var weaker = TestConfigs.assemble(swerve(module(5.45, 32, 1)));
        assertTrue(Speed.CRAWL.of(weaker).maxAccelerationMps2() > 0);
        assertThrows(IllegalArgumentException.class, () -> Speed.CAREFUL.of(weaker));
        assertThrows(IllegalArgumentException.class, () -> module(5.45, 10, 1).deriveConstraints(100, 4));
    }

    @Test void pathVelocityCapDoesNotRecalibrateTheDrivetrain() {
        var physical = swerve(module(5.45, 120, 1));
        var limits = new LimitsConfigs().maxVelocity(MetersPerSecond.of(3))
            .maxAcceleration(MetersPerSecondPerSecond.of(20))
            .maxCentripetal(MetersPerSecondPerSecond.of(20));
        var capped = TestConfigs.assemble(physical, c -> c.withLimits(limits));
        var full = Speed.FULL.of(capped);
        assertEquals(3, full.maxVelocityMps(), 0);
        // a stated acceleration above the estimate rises to the simple-physics ceiling, the
        // current limit's force with no loss, and no further
        assertEquals(module(5.45, 120, 1).driveWheelTorqueNm() / 0.048 * 4 / 100,
            full.maxAccelerationMps2(), 1e-10);
        assertEquals(5.45, capped.moduleConfig().maxDriveSpeedMps(), 0);
    }

    @Test void motorCountScalesNetTorqueAndTankUsesBothSides() {
        assertEquals(FULL_ACCELERATION,
            module(5.45, 120, 2).deriveConstraints(100, 2).maxAccelerationMps2(), 1e-10);
        var motor = com.tempo.PinnedMotors.krakenX60(1).withReduction(5.143);
        var side = new TankSideConfigs().motor(motor).ratio(1.0).motorCount(2).wheelRadius(0.048).statorCurrentLimit(120);
        var drive = new TankConfigs().left(side).right(side).topSpeed(5.45).trackWidth(0.6).cof(1.2);
        assertEquals(FULL_ACCELERATION, drive.deriveConstraints(100).maxAccelerationMps2(), 1e-10);
        var tank = new TempoConfig().withTank(drive).withMass(100)
            .withFootprint(RobotFootprint.square(0.8));
        var swerve = TestConfigs.assemble(swerve(module(5.45, 120, 1)));
        for (var level : Speed.values()) {
            assertEquals(level.of(swerve), level.of(tank));
        }
    }

    @Test void everyMotorFamilyUsesElectricalCurrentAtTheMeasuredSpeed() {
        var motors = new DCMotor[] {com.tempo.PinnedMotors.krakenX60(1), com.tempo.PinnedMotors.krakenX60Foc(1),
            DCMotor.getFalcon500(1), DCMotor.getFalcon500Foc(1), DCMotor.getNEO(1),
            DCMotor.getNeoVortex(1), DCMotor.getCIM(1), DCMotor.getMiniCIM(1)};
        for (var base : motors) {
            var motor = base.withReduction(5.143);
            double speed = motor.freeSpeedRadPerSec * 0.048;
            double current = motor.stallCurrentAmps * 0.4;
            double expected = motor.getTorque(current - 0.15 * motor.freeCurrentAmps);
            assertEquals(expected, DrivePhysics.netWheelTorqueNm(motor, current, 1,
                speed, 0.048, 1.0), 1e-10);
            assertEquals(motor.getTorque(current), DrivePhysics.netWheelTorqueNm(motor, current,
                1, speed * 1.1, 0.048, 1.0), 1e-10);
        }
    }

    // Kraken X60 behind the SDS MK4i L2 reduction on a 2.25-inch wheel: a 5.31976 m/s
    // model free speed, so 4.5 m/s is a 15.4% deficit no gearbox efficiency explains.
    private static DCMotor mk4iL2() {
        return com.tempo.PinnedMotors.krakenX60(1).withReduction(6.75);
    }

    private static ModuleConfigs mk4iModule(double speed, double currentA) {
        return new ModuleConfigs().wheelRadius(0.05715).topSpeed(speed).cof(1.1).motor(mk4iL2()).ratio(1.0).statorCurrentLimit(currentA).motorCount(1);
    }

    private static final String CEILING_WARNING =
        "[Tempo] WARNING: drive module: the supplied 12 V drive speed 4.500 m/s infers 58.09 A of"
            + " drivetrain loss from the 80.00 A drive current budget, 72.6% of it, and leaves"
            + " 21.91 A to accelerate with near that speed. A measured 12 V speed leaves the loss"
            + " below 70% of the"
            + " budget; a larger share is an operating speed cap supplied where a measurement"
            + " belongs. Measure the wheel surface speed at 12 V, and cap path speed with the"
            + " trajectory velocity limit instead.";

    private static final String FREE_SPEED_WARNING =
        "[Tempo] WARNING: drive module: the supplied 12 V drive speed 5.500 m/s is at or above the"
            + " motor model's free speed 5.320 m/s, so the calibrated drivetrain loss falls to"
            + " 0.00 A and the derived acceleration is optimistic. Check the motor type, gearing"
            + " and wheel radius.";

    private static String captureErr(Runnable body) {
        PrintStream real = System.err;
        ByteArrayOutputStream captured = new ByteArrayOutputStream();
        System.setErr(new PrintStream(captured, true, StandardCharsets.UTF_8));
        try {
            body.run();
        } finally {
            System.setErr(real);
        }
        return captured.toString(StandardCharsets.UTF_8);
    }

    @Test void anOperatingCeilingSuppliedAsAMeasurementNamesSpeedBudgetAndLoss() {
        assertEquals(CEILING_WARNING,
            DrivePhysics.calibrationWarning("drive module", mk4iL2(), 80, 4.5, 0.05715));
        // warning severity: the arithmetic is unchanged and the constraints still derive.
        assertTrue(mk4iModule(4.5, 80).deriveConstraints(56.7, 4).maxAccelerationMps2() > 0);
        assertTrue(captureErr(() -> mk4iModule(4.5, 80).deriveConstraints(56.7, 4))
            .contains(CEILING_WARNING));
    }

    @Test void aMeasuredSpeedLeavesTheLossUnderSeventyPercentOfTheBudget() {
        var motor = com.tempo.PinnedMotors.krakenX60(1).withReduction(5.143);
        // 5.45 m/s is 7.1% under this gearbox's 5.86414 m/s free speed: 27.71 A of loss,
        // 69.3% of a 40 A budget and 23.1% of a 120 A budget.
        assertNull(DrivePhysics.calibrationWarning("drive module", motor, 40, 5.45, 0.048));
        assertNull(DrivePhysics.calibrationWarning("drive module", motor, 120, 5.45, 0.048));
        assertEquals("", captureErr(() -> module(5.45, 120, 1).deriveConstraints(75, 4)));
    }

    @Test void aSpeedAboveTheModelFreeSpeedWarnsWithoutThrowing() {
        assertEquals(FREE_SPEED_WARNING,
            DrivePhysics.calibrationWarning("drive module", mk4iL2(), 80, 5.5, 0.05715));
        // Generated source rounds the model's free-speed estimate. The warning allows
        // that rounding error but reports a supplied speed that exceeds the model's limit.
        double freeSpeedMps = mk4iL2().freeSpeedRadPerSec * 0.05715;
        assertNull(
            DrivePhysics.calibrationWarning("drive module", mk4iL2(), 80, freeSpeedMps, 0.05715));
        assertNull(DrivePhysics.calibrationWarning(
            "drive module", mk4iL2(), 80, Math.nextUp(freeSpeedMps), 0.05715));
        assertNotNull(DrivePhysics.calibrationWarning(
            "drive module", mk4iL2(), 80, freeSpeedMps * 1.001, 0.05715));
        assertEquals(5.5, mk4iModule(5.5, 80).deriveConstraints(56.7, 4).maxVelocityMps(), 0);
    }

    @Test void aPresetSpeedEstimateCarriesNoSuppliedClaimToReport() {
        var preset = SwerveModules.SDS.MK4i(
            SwerveModules.SdsMk4iGear.L2, com.tempo.PinnedMotors.krakenX60(1), Amps.of(80));
        assertEquals(preset.driveMotor().freeSpeedRadPerSec * preset.wheelRadiusM(),
            preset.maxDriveSpeedMps(), 1e-12);
        assertEquals("", captureErr(() -> preset.deriveConstraints(56.7, 4)));
        assertNull(DrivePhysics.calibrationWarning("drive module", preset.driveMotor(),
            preset.driveCurrentLimitA(), preset.maxDriveSpeedMps(), preset.wheelRadiusM()));
    }

    @Test void aLossTakingTheWholeBudgetWarnsAndStillThrows() {
        var motor = com.tempo.PinnedMotors.krakenX60(1).withReduction(5.143);
        assertNotNull(DrivePhysics.calibrationWarning("drive module", motor, 10, 5.45, 0.048));
        assertThrows(IllegalArgumentException.class,
            () -> module(5.45, 10, 1).deriveConstraints(75, 4));
    }

    @Test void eachDifferentialGearboxReportsUnderItsOwnName() {
        var side = new TankSideConfigs().motor(mk4iL2()).ratio(1.0).motorCount(1).wheelRadius(0.05715).statorCurrentLimit(80);
        String reported = captureErr(
            () -> new TankConfigs().left(side).right(side).topSpeed(4.5).trackWidth(0.6).cof(1.1).deriveConstraints(56.7));
        assertTrue(reported.contains(CEILING_WARNING.replace("drive module", "left gearbox")));
        assertTrue(reported.contains(CEILING_WARNING.replace("drive module", "right gearbox")));
    }

    @Test void calibratedTorqueUsesTwelveVoltsForCustomNominalVoltages() {
        var motor = new DCMotor(24, 2, 100, 1, 600, 1);
        double noLoadSpeedAt12V = 600.0 / (24.0 - 0.24) * 12 * 0.05;
        assertEquals(1.6, DrivePhysics.wheelTorqueNm(motor, 80, 1), 1e-12);
        assertEquals(1.0, DrivePhysics.netWheelTorqueNm(motor, 80, 1,
            noLoadSpeedAt12V, 0.05, 1.0), 1e-12);
        assertEquals(0.8, DrivePhysics.netWheelTorqueNm(motor, 80, 1,
            noLoadSpeedAt12V, 0.05, 0.5), 1e-12);
    }
}
