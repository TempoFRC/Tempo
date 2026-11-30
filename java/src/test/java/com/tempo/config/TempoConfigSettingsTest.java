package com.tempo.config;

import com.tempo.FollowerGains;
import com.tempo.PIDConstants;
import com.tempo.ReplanSettings;
import com.tempo.TrajectoryConstraints;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.system.plant.DCMotor;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;

class TempoConfigSettingsTest {

    private static Translation2d[] squareModules(double halfSide) {
        return new Translation2d[]{
            new Translation2d(halfSide, halfSide),
            new Translation2d(-halfSide, halfSide),
            new Translation2d(halfSide, -halfSide),
            new Translation2d(-halfSide, -halfSide),
        };
    }

    private static TempoConfig limited() {
        return new TempoConfig().withMecanum(new MecanumConfigs())
            .withFootprint(RobotFootprint.circle(0.46))
            .withLimits(LimitsConfigs.of(TrajectoryConstraints.defaults()));
    }

    private static ModuleConfigs module() {
        return new ModuleConfigs().wheelRadius(0.0508).topSpeed(5.5).cof(1.1)
            .motor(DCMotor.getKrakenX60Foc(1)).ratio(6.75).statorCurrentLimit(60.0);
    }

    @Test
    void obstacleMarginDefaultsOverridesAndSurvivesCopies() {
        assertEquals(0.10, limited().obstacleMarginM());
        for (double margin : new double[]{0.0, 0.12}) {
            TempoConfig config =
                limited().withObstacleMargin(edu.wpi.first.units.Units.Meters.of(margin));
            assertEquals(margin, config.obstacleMarginM());
            assertEquals(margin, limited().withObstacleMargin(margin).obstacleMarginM());
            assertEquals(margin, TestConfigs.withConstraints(config,
                TrajectoryConstraints.defaults()).obstacleMarginM());
        }
        for (double margin : new double[]{-0.1, Double.NaN, Double.POSITIVE_INFINITY}) {
            assertThrows(IllegalArgumentException.class,
                () -> limited().withObstacleMargin(edu.wpi.first.units.Units.Meters.of(margin)));
            assertThrows(IllegalArgumentException.class,
                () -> limited().withObstacleMargin(margin));
        }
    }

    @Test
    void explicitConstraintsAndFootprint() {
        TempoConfig config = new TempoConfig().withMecanum(new MecanumConfigs())
            .withLimits(LimitsConfigs.of(new TrajectoryConstraints(5.0, 6.0, 7.0, 0.0, 0.0)))
            .withFootprint(RobotFootprint.circle(0.46));

        assertEquals(5.0, config.constraints().maxVelocityMps());
        assertEquals(0.46, config.robotRadiusM());
    }

    @Test
    void defaultsGainsReplanningAndTolerances() {
        TempoConfig config = limited();

        assertEquals(FollowerGains.defaults(), config.gains());
        assertEquals(0.05, config.defaultTranslationToleranceM());
        assertEquals(Math.toRadians(3.0), config.defaultRotationToleranceRad(), 1e-9);

        // replanning keeps its non-tunable values; only the threshold is derived, from the
        // arrival tolerance and the footprint.
        assertTrue(config.replanSettings().enabled());
        assertEquals(ReplanSettings.defaults().minIntervalS(),
            config.replanSettings().minIntervalS());
        assertEquals(ReplanSettings.defaults().blendDurationS(),
            config.replanSettings().blendDurationS());
        assertFalse(config.replanSettings().asyncReplan());
    }

    @Test
    void replanThresholdIsDerivedFromToleranceAndFootprint() {
        // The drift threshold is derived from the arrival tolerance and robot footprint.
        // A larger footprint allows more drift before replanning.
        TempoConfig small = limited().withFootprint(RobotFootprint.circle(0.30));
        TempoConfig big = limited().withFootprint(RobotFootprint.circle(0.90));

        assertTrue(big.replanSettings().trackingErrorThresholdM()
            > small.replanSettings().trackingErrorThresholdM(),
            "a bigger robot should tolerate more drift before rerouting");

        assertEquals(Math.max(3.0 * 0.05, 0.4 * 0.90),
            big.replanSettings().trackingErrorThresholdM(), 1e-9);
    }

    @Test
    void replanSettingsScaleTheDerivedThresholdAndOffDisables() {
        java.util.function.Function<ReplanningConfigs, ReplanSettings> build = group -> limited()
            .withFootprint(RobotFootprint.circle(0.90)).withReplanning(group).replanSettings();

        double normal = build.apply(new ReplanningConfigs()).trackingErrorThresholdM();
        double eager = build.apply(new ReplanningConfigs().drift(Sensitivity.HIGH))
            .trackingErrorThresholdM();
        double patient = build.apply(new ReplanningConfigs().drift(Sensitivity.LOW))
            .trackingErrorThresholdM();

        assertEquals(normal * 0.5, eager, 1e-9);
        assertEquals(normal * 2.0, patient, 1e-9);

        assertEquals(0.254, build.apply(new ReplanningConfigs()
            .drift(edu.wpi.first.units.Units.Inches.of(10))).trackingErrorThresholdM(), 1e-6);

        assertTrue(build.apply(new ReplanningConfigs().openingFirst(true)).asyncReplan());
        assertFalse(build.apply(ReplanningConfigs.off()).enabled());
    }

    @Test
    void derivesConstraintsAndRadiusFromHardware() {
        TempoConfig config = new TempoConfig()
            .withModule(module())
            .withMass(edu.wpi.first.units.Units.Kilograms.of(55.0))
            .withModuleOffsets(squareModules(0.3));

        assertTrue(config.constraints().maxVelocityMps() > 0);
        // no outline given -> radius derived as max module norm + 0.08.
        assertEquals(Math.hypot(0.3, 0.3) + 0.08, config.robotRadiusM(), 1e-9);
    }

    @Test
    void explicitFootprintWinsOverDerivedRadius() {
        TempoConfig config = new TempoConfig()
            .withModule(module())
            .withMass(edu.wpi.first.units.Units.Kilograms.of(55.0))
            .withModuleOffsets(squareModules(0.3))
            .withFootprint(RobotFootprint.rectangle(0.78, 0.78));

        assertEquals(RobotFootprint.rectangle(0.78, 0.78).circumradiusM(), config.robotRadiusM(), 1e-9);
    }

    @Test
    void gainsFromPidConstantsOverload() {
        TempoConfig config = limited()
            .withPID(new PIDConstants(3.0, 0.0, 0.1), new PIDConstants(4.0, 0.0, 0.1));

        assertEquals(3.0, config.gains().kpXy());
        assertEquals(0.1, config.gains().kdXy());
        assertEquals(4.0, config.gains().kpTheta());
    }

    @Test
    void missingConstraintsAndHardwareThrows() {
        IllegalStateException ex = assertThrows(IllegalStateException.class,
            () -> new TempoConfig().withModule(module())
                .withFootprint(RobotFootprint.circle(0.46)).constraints());
        assertTrue(ex.getMessage().startsWith("TempoConfig needs limits to plan with"),
            ex.getMessage());
    }

    @Test
    void missingFootprintThrows() {
        IllegalStateException ex = assertThrows(IllegalStateException.class,
            () -> new TempoConfig().withMecanum(new MecanumConfigs())
                .withLimits(LimitsConfigs.of(TrajectoryConstraints.defaults())).constraints());
        assertTrue(ex.getMessage().startsWith("TempoConfig needs the robot's outline"),
            ex.getMessage());
    }

    @Test
    void gearedMotorTorqueMatchesWithReduction() {
        // withReduction applies the MK4i L2 gear reduction to the DCMotor.
        // The module's wheel torque is the geared motor's torque at the current limit.
        double gearing = 6.75;
        ModuleConfigs module = new ModuleConfigs().wheelRadius(0.0508).topSpeed(5.5).cof(1.1).motor(DCMotor.getKrakenX60Foc(1)).ratio(gearing).statorCurrentLimit(60.0).motorCount(1);

        double expectedTorque = DCMotor.getKrakenX60Foc(1).withReduction(gearing).getTorque(60.0);
        assertEquals(expectedTorque, module.driveWheelTorqueNm(), 1e-9);
    }

    @Test
    void theDrivetrainCallSetsTheDrivetrainType() {
        assertEquals(TempoConfig.DrivetrainType.SWERVE, new TempoConfig().withModule(module())
            .withLimits(LimitsConfigs.of(TrajectoryConstraints.defaults()))
            .withFootprint(RobotFootprint.circle(0.46)).drivetrainType());

        assertEquals(TempoConfig.DrivetrainType.MECANUM, limited().drivetrainType());
    }

    @Test
    void mecanumIsHolonomicAndNotDifferential() {
        TempoConfig config = limited();

        // heading is free and there is no track width; strafing runs at the default efficiency.
        assertTrue(config.drivetrainType().isHolonomic());
        assertFalse(config.isDifferential());
        assertEquals(0.0, config.trackWidthM());
        assertEquals(MecanumConfigs.DEFAULT_STRAFE_EFFICIENCY,
            config.mecanum().strafeEfficiency());
        assertNull(config.mecanum().wheelOffsets());
    }

    @Test
    void settersChangeTheConfigAndReResolveDerivedValues() {
        TempoConfig config = limited().withFootprint(RobotFootprint.circle(0.10));
        assertEquals(0.05, config.defaultTranslationToleranceM());
        // the derived replan threshold, max(3 x tolerance, 0.4 x radius), follows the tolerance.
        assertEquals(3.0 * 0.05, config.replanSettings().trackingErrorThresholdM(), 1e-9);

        assertSame(config, config.withTolerance(0.2, 0.1));
        assertEquals(0.2, config.defaultTranslationToleranceM());
        assertEquals(3.0 * 0.2, config.replanSettings().trackingErrorThresholdM(), 1e-9);

        assertSame(config, config.withPID(new PIDConstants(9.0), new PIDConstants(7.0)));
        assertEquals(9.0, config.gains().kpXy());
        assertEquals(0.2, config.defaultTranslationToleranceM(), "earlier setters carry over");
    }

    @Test
    void aWithCallOnAResolvedConfigReturnsAChangedCopy() {
        TempoConfig base = TestConfigs.exact(ReplanSettings.defaults(),
            TrajectoryConstraints.defaults(), FollowerGains.defaults(), RobotFootprint.circle(0.4));
        TempoConfig copy = base.withTolerance(0.2, 0.1)
            .withPID(new PIDConstants(9.0), new PIDConstants(7.0))
            .withObstacleMargin(edu.wpi.first.units.Units.Meters.of(0.3));
        assertNotSame(base, copy);
        assertEquals(0.2, copy.defaultTranslationToleranceM());
        assertEquals(0.1, copy.defaultRotationToleranceRad());
        assertEquals(9.0, copy.gains().kpXy());
        assertEquals(0.3, copy.obstacleMarginM());
        assertEquals(base.replanSettings(), copy.replanSettings());
        assertEquals(0.05, base.defaultTranslationToleranceM());
        assertThrows(IllegalArgumentException.class, () -> base.withTolerance(-1.0, 0.1));
    }

    @Test
    void swerveIsHolonomicAndDifferentialIsNot() {
        assertTrue(TempoConfig.DrivetrainType.SWERVE.isHolonomic());
        assertFalse(TempoConfig.DrivetrainType.DIFFERENTIAL.isHolonomic());
    }
}
