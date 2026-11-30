package com.tempo.config;

import static edu.wpi.first.units.Units.Hertz;
import static edu.wpi.first.units.Units.Kilograms;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.MetersPerSecondPerSecond;
import static edu.wpi.first.units.Units.RadiansPerSecond;
import static edu.wpi.first.units.Units.RadiansPerSecondPerSecond;
import static edu.wpi.first.units.Units.DegreesPerSecondPerSecond;
import static edu.wpi.first.units.Units.Seconds;
import static com.tempo.config.ConfigRefusals.refusal;
import static org.junit.jupiter.api.Assertions.*;

import com.tempo.TrajectoryConstraints;
import org.junit.jupiter.api.Test;

/** The with calls in any order, with one drivetrain required. */
class TempoConfigPartsTest {

    private static TempoConfig swerve() {
        return new TempoConfig()
            .withModule(new ModuleConfigs().wheelRadius(0.0508).topSpeed(4.5).cof(1.1)
                .motor(edu.wpi.first.math.system.plant.DCMotor.getKrakenX60Foc(1)).ratio(6.75)
                .statorCurrentLimit(60.0))
            .withMass(Kilograms.of(55))
            .withModuleOffsets(new edu.wpi.first.math.geometry.Translation2d(0.3, 0.3),
                new edu.wpi.first.math.geometry.Translation2d(0.3, -0.3),
                new edu.wpi.first.math.geometry.Translation2d(-0.3, 0.3),
                new edu.wpi.first.math.geometry.Translation2d(-0.3, -0.3));
    }

    private static TempoConfig framed(TempoConfig config) {
        return config.withFrame(0.7, 0.7).withBumpers(new BumperConfigs().thickness(0.09));
    }

    @Test
    void settingsApplyInAnyOrder() {
        LimitsConfigs limits = LimitsConfigs.of(new TrajectoryConstraints(4.0, 3.0, 5.0, 0, 0));
        ReplanningConfigs replanning = new ReplanningConfigs()
            .drift(Meters.of(0.4)).rate(Hertz.of(8)).blend(Seconds.of(0.3))
            .openingFirst(true);

        TempoConfig config = framed(new TempoConfig()
            .withReplanning(replanning)
            .withPID(3.0, 4.0)
            .withLimits(limits)
            .withModuleOffsets(swerve().moduleOffsets())
            .withMass(55)
            .withModule(swerve().moduleConfig()));
        assertEquals(4.0, config.constraints().maxVelocityMps(), 1e-12);
        assertEquals(0.4, config.replanSettings().trackingErrorThresholdM(), 1e-12);
        assertEquals(0.125, config.replanSettings().minIntervalS(), 1e-12);
        assertEquals(0.3, config.replanSettings().blendDurationS(), 1e-12);
        assertTrue(config.replanSettings().asyncReplan());
        assertEquals(3.0, config.gains().kpXy(), 1e-12);
        assertTrue(config.hasModulePhysics());
    }

    @Test
    void sensitivityScalesTheDerivedThreshold() {
        RobotFootprint outline = RobotFootprint.circle(0.9);
        double standard = swerve().withFootprint(outline)
            .withReplanning(new ReplanningConfigs()).replanSettings().trackingErrorThresholdM();
        double high = swerve().withFootprint(outline)
            .withReplanning(new ReplanningConfigs().drift(Sensitivity.HIGH))
            .replanSettings().trackingErrorThresholdM();
        double low = swerve().withFootprint(outline)
            .withReplanning(new ReplanningConfigs().drift(Sensitivity.LOW))
            .replanSettings().trackingErrorThresholdM();
        assertEquals(standard * 0.5, high, 1e-9);
        assertEquals(standard * 2.0, low, 1e-9);
    }

    @Test
    void trajectoryPartOfKeepsTheFullConstraintSet() {
        TrajectoryConstraints authored = new TrajectoryConstraints(4.0, 3.0, 5.0, 1.0, 0.5, 6.0);
        TempoConfig config = swerve().withFootprint(RobotFootprint.circle(0.4))
            .withLimits(LimitsConfigs.of(authored));
        assertEquals(authored, config.constraints(),
            "of(constraints) is the full set: start/end velocities and the"
                + " steer cap must survive verbatim");
    }

    @Test
    void aSetterOnTheResultChangesOnlyThatValue() {
        TrajectoryConstraints authored =
            new TrajectoryConstraints(4.0, 3.0, 5.0, 1.0, 0.5, 6.0, 2.0, 7.0);
        TempoConfig config = new TempoConfig().withMecanum(new MecanumConfigs())
            .withFootprint(RobotFootprint.circle(0.4))
            .withLimits(LimitsConfigs.of(authored).maxVelocity(3.0));
        assertEquals(new TrajectoryConstraints(3.0, 3.0, 5.0, 1.0, 0.5, 6.0, 2.0, 7.0),
            config.constraints());
    }

    @Test
    void angularValuesInsideConstraintsStayThereUntilASetterReplacesThem() {
        TrajectoryConstraints authored =
            new TrajectoryConstraints(4.0, 3.0, 5.0, 0.0, 0.0, 0.0, 2.0, 7.0);
        TempoConfig kept = swerve().withFootprint(RobotFootprint.circle(0.4))
            .withLimits(LimitsConfigs.of(authored));
        assertEquals(authored, kept.constraints());
        assertEquals(0.0, kept.maxAngularVelocityRadps());
        assertEquals(0.0, kept.maxAngularAccelerationRadps2());

        TempoConfig swerve = swerve().withFootprint(RobotFootprint.circle(0.4))
            .withLimits(LimitsConfigs.of(authored).maxAngularVelocity(1.5));
        assertEquals(0.0, swerve.constraints().maxAngularVelocityRadS());
        assertEquals(7.0, swerve.constraints().maxAngularAccelerationRadS2());
        assertEquals(1.5, swerve.maxAngularVelocityRadps());
        assertEquals(0.0, swerve.maxAngularAccelerationRadps2());

        TempoConfig mecanum = new TempoConfig().withMecanum(new MecanumConfigs())
            .withFootprint(RobotFootprint.circle(0.4))
            .withLimits(LimitsConfigs.of(authored).maxAngularVelocity(1.5));
        assertEquals(1.5, mecanum.constraints().maxAngularVelocityRadS());
        assertEquals(7.0, mecanum.constraints().maxAngularAccelerationRadS2());
        assertEquals(0.0, mecanum.maxAngularVelocityRadps());
    }

    @Test
    void turnLimitsAreRobotWideOnSwerveAndTrajectoryLimitsElsewhere() {
        LimitsConfigs limits = new LimitsConfigs().maxVelocity(3.5).maxAcceleration(4.0)
            .maxAngularVelocity(2.5).maxAngularAcceleration(7.0);
        TempoConfig swerve = swerve().withFootprint(RobotFootprint.circle(0.4)).withLimits(limits);
        assertEquals(2.5, swerve.maxAngularVelocityRadps());
        assertEquals(7.0, swerve.maxAngularAccelerationRadps2());
        assertEquals(0.0, swerve.constraints().maxAngularVelocityRadS());
        assertEquals(0.0, swerve.constraints().maxAngularAccelerationRadS2());

        for (TempoConfig other : new TempoConfig[] {
                tank().withFootprint(RobotFootprint.circle(0.4)).withLimits(limits),
                new TempoConfig().withMecanum(new MecanumConfigs())
                    .withFootprint(RobotFootprint.circle(0.4)).withLimits(limits)}) {
            assertEquals(0.0, other.maxAngularVelocityRadps());
            assertEquals(0.0, other.maxAngularAccelerationRadps2());
            assertEquals(2.5, other.constraints().maxAngularVelocityRadS());
            assertEquals(7.0, other.constraints().maxAngularAccelerationRadS2());
        }
    }

    @Test
    void anInfiniteTurnLimitIsOnlyASwerveCap() {
        LimitsConfigs limits = new LimitsConfigs().maxVelocity(3.5).maxAcceleration(4.0)
            .maxAngularVelocity(Double.POSITIVE_INFINITY);
        assertEquals(Double.POSITIVE_INFINITY, swerve().withFootprint(RobotFootprint.circle(0.4))
            .withLimits(limits).maxAngularVelocityRadps());
        TempoConfig mecanum = new TempoConfig().withMecanum(new MecanumConfigs())
            .withFootprint(RobotFootprint.circle(0.4)).withLimits(limits);
        assertEquals("Angular limit must be finite and non-negative",
            assertThrows(IllegalArgumentException.class, mecanum::constraints).getMessage());
    }

    private static TankConfigs tankGroup() {
        TankSideConfigs side = new TankSideConfigs()
            .motor(edu.wpi.first.math.system.plant.DCMotor.getKrakenX60Foc(1)).ratio(8.45)
            .motorCount(2).wheelRadius(0.0762).statorCurrentLimit(60.0);
        return new TankConfigs().left(side).right(side).topSpeed(5.5).trackWidth(0.6);
    }

    private static TempoConfig tank() {
        return new TempoConfig().withTank(tankGroup()).withMass(Kilograms.of(55));
    }

    @Test
    void moreThanOneDrivetrainIsRefusedWhenResolved() throws Exception {
        RobotFootprint outline = RobotFootprint.circle(0.4);
        TankConfigs tankGroup = tankGroup();
        assertEquals(refusal("twoDrivetrains", "first", "withModule", "second", "withTank"),
            assertThrows(IllegalArgumentException.class,
                swerve().withTank(tankGroup).withFootprint(outline)::constraints).getMessage());
        assertEquals(refusal("twoDrivetrains", "first", "withModule", "second", "withTank"),
            assertThrows(IllegalArgumentException.class, new TempoConfig().withTank(tankGroup)
                .withModule(swerve().moduleConfig()).withFootprint(outline)::constraints)
                .getMessage());
        assertEquals(refusal("twoDrivetrains", "first", "withModule", "second", "withMecanum"),
            assertThrows(IllegalArgumentException.class, new TempoConfig()
                .withMecanum(new MecanumConfigs()).withFootprint(outline)
                .withModule(swerve().moduleConfig())::constraints).getMessage());
        assertEquals(refusal("twoDrivetrains", "first", "withTank", "second", "withMecanum"),
            assertThrows(IllegalArgumentException.class, tank()
                .withMecanum(new MecanumConfigs()).withFootprint(outline)::constraints)
                .getMessage());
        assertEquals(refusal("noDrivetrain"),
            assertThrows(IllegalArgumentException.class,
                new TempoConfig().withFootprint(outline)::constraints).getMessage());
    }

    @Test
    void callingADrivetrainSetterTwiceKeepsTheLast() {
        ModuleConfigs first = swerve().moduleConfig();
        ModuleConfigs last = swerve().moduleConfig().cof(1.5);
        TempoConfig config = swerve().withFootprint(RobotFootprint.circle(0.4))
            .withModule(first).withModule(last);
        assertEquals(1.5, config.moduleConfig().wheelCof());
    }

    @Test
    void aConfigWithNoOutlineOrNoLimitsIsRefused() throws Exception {
        LimitsConfigs limits = LimitsConfigs.of(new TrajectoryConstraints(4.0, 3.0, 5.0, 0, 0));
        assertEquals(refusal("noOutline"),
            assertThrows(IllegalStateException.class, new TempoConfig()
                .withMecanum(new MecanumConfigs()).withLimits(limits)::constraints).getMessage());
        assertEquals(refusal("noOutline"),
            assertThrows(IllegalStateException.class, tank()::constraints).getMessage());
        assertEquals(refusal("noLimits"),
            assertThrows(IllegalStateException.class, new TempoConfig()
                .withMecanum(new MecanumConfigs())
                .withFootprint(RobotFootprint.circle(0.4))::constraints).getMessage());
    }

    @Test
    void aTankNeedsItsMass() {
        TempoConfig config = new TempoConfig().withTank(tankGroup())
            .withFootprint(RobotFootprint.circle(0.4));
        assertEquals(refusal("tankNoMass"),
            assertThrows(IllegalArgumentException.class, config::constraints).getMessage());
    }

    @Test
    void settersRejectValuesThatCannotBeAToleranceRateOrLatency() {
        double nan = Double.NaN;
        double inf = Double.POSITIVE_INFINITY;
        double[][] tolerances = {
            {nan, 0.05}, {-0.05, 0.05}, {0.0, 0.05},
            {0.05, nan}, {0.05, -0.05}, {0.05, 0.0},
            {inf, 0.05}, {0.05, inf},
        };
        for (double[] pair : tolerances) {
            assertThrows(IllegalArgumentException.class,
                () -> new TempoConfig().withTolerance(pair[0], pair[1]),
                java.util.Arrays.toString(pair));
        }

        assertThrows(IllegalArgumentException.class,
            () -> new LimitsConfigs().maxAngularVelocity(RadiansPerSecond.of(nan)));
        assertThrows(IllegalArgumentException.class,
            () -> new LimitsConfigs().maxAngularVelocity(RadiansPerSecond.of(-1.0)));
        // 0 leaves the cap unset and an infinite rate is the core's no-cap sentinel.
        assertDoesNotThrow(() -> new LimitsConfigs().maxAngularVelocity(RadiansPerSecond.of(0.0)));
        assertDoesNotThrow(() -> new LimitsConfigs().maxAngularVelocity(RadiansPerSecond.of(inf)));

        for (double value : new double[] {nan, -1.0, Double.NEGATIVE_INFINITY}) {
            assertThrows(IllegalArgumentException.class,
                () -> new LimitsConfigs().maxAngularAcceleration(RadiansPerSecondPerSecond.of(value)));
        }
        assertDoesNotThrow(
            () -> new LimitsConfigs().maxAngularAcceleration(RadiansPerSecondPerSecond.of(0.0)));
        assertDoesNotThrow(
            () -> new LimitsConfigs().maxAngularAcceleration(RadiansPerSecondPerSecond.of(inf)));

        assertThrows(IllegalArgumentException.class,
            () -> new TempoConfig().withLag(Seconds.of(nan)));
        assertThrows(IllegalArgumentException.class,
            () -> new TempoConfig().withLag(Seconds.of(inf)));
        assertThrows(IllegalArgumentException.class,
            () -> new TempoConfig().withLag(Seconds.of(-0.01)));
        assertDoesNotThrow(() -> new TempoConfig().withLag(Seconds.of(0.0)));
    }

    @Test
    void angularAccelerationKeepsUnitsAndSurvivesConfigCopies() {
        RobotFootprint outline = RobotFootprint.circle(0.4);
        assertEquals(0.0, swerve().withFootprint(outline).maxAngularAccelerationRadps2());
        TempoConfig configured = swerve().withFootprint(outline).withLimits(
            new LimitsConfigs().maxAngularAcceleration(DegreesPerSecondPerSecond.of(180)));
        for (TempoConfig copy : new TempoConfig[] {
                configured,
                TestConfigs.withConstraints(configured, TrajectoryConstraints.defaults()),
                TestConfigs.withGains(configured, com.tempo.FollowerGains.defaults()),
                TestConfigs.withReplanSettings(configured, com.tempo.ReplanSettings.defaults()),
                configured.withTerrain(new TerrainConfigs())}) {
            assertEquals(Math.PI, copy.maxAngularAccelerationRadps2(), 1e-12);
        }
    }

    @Test
    void aSpeedCeilingAloneKeepsTheDrivetrainsAcceleration() {
        TrajectoryConstraints derived = framed(swerve()).constraints();
        TrajectoryConstraints capped = framed(swerve())
            .withLimits(new LimitsConfigs().maxVelocity(MetersPerSecond.of(2.0))).constraints();

        assertEquals(2.0, capped.maxVelocityMps(), 1e-9);
        assertEquals(derived.maxAccelerationMps2(), capped.maxAccelerationMps2(), 1e-9);
        assertEquals(derived.maxCentripetalMps2(), capped.maxCentripetalMps2(), 1e-9);
        assertEquals(derived.startVelocityMps(), capped.startVelocityMps(), 1e-9);
        assertEquals(derived.endVelocityMps(), capped.endVelocityMps(), 1e-9);
        assertEquals(derived.maxSteerRateRadps(), capped.maxSteerRateRadps(), 1e-9);
    }

    @Test
    void aCorneringCapBesideTheCeilingIsStillTheAuthorsChoice() {
        TrajectoryConstraints derived = framed(swerve()).constraints();
        assertNotEquals(3.0, derived.maxCentripetalMps2(), 1e-9);

        TrajectoryConstraints capped = framed(swerve())
            .withLimits(new LimitsConfigs().maxVelocity(MetersPerSecond.of(2.0))
                .maxCentripetal(MetersPerSecondPerSecond.of(3.0))).constraints();

        assertEquals(3.0, capped.maxCentripetalMps2(), 1e-9);
        assertEquals(derived.maxAccelerationMps2(), capped.maxAccelerationMps2(), 1e-9);
    }

    @Test
    void aSpeedCeilingWithNoDrivetrainStillNeedsAnAcceleration() {
        TempoConfig config = framed(new TempoConfig().withMecanum(new MecanumConfigs()))
            .withLimits(new LimitsConfigs().maxVelocity(MetersPerSecond.of(2.0)));
        IllegalStateException thrown = assertThrows(IllegalStateException.class, config::constraints);
        assertEquals(
            "LimitsConfigs needs .maxAcceleration(...) beside .maxVelocity(...), "
            + "or a drivetrain to take the acceleration from",
            thrown.getMessage());
    }

    @Test
    void anExplicitConstraintSetStaysVerbatimBesideADrivetrain() {
        TrajectoryConstraints authored = new TrajectoryConstraints(2.0, 1.0, 0.5, 0.0, 0.0);
        TrajectoryConstraints resolved =
            framed(swerve()).withLimits(LimitsConfigs.of(authored)).constraints();

        assertEquals(2.0, resolved.maxVelocityMps(), 1e-9);
        assertEquals(1.0, resolved.maxAccelerationMps2(), 1e-9);
        assertEquals(0.5, resolved.maxCentripetalMps2(), 1e-9);
    }
}
