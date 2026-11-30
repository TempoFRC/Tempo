package com.tempo.config;

import com.tempo.FollowerGains;
import com.tempo.ReplanSettings;
import com.tempo.TrajectoryConstraints;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.system.plant.DCMotor;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;

class TempoConfigTest {

    private static TempoConfig makeConfig(RobotFootprint bumpers) {
        return TestConfigs.exact(
            ReplanSettings.defaults(),
            TrajectoryConstraints.defaults(),
            FollowerGains.defaults(),
            bumpers);
    }

    @Test
    void constructorStoresAllFields() {
        TempoConfig config = TestConfigs.exact(
            ReplanSettings.defaults(),
            new TrajectoryConstraints(5.0, 6.0, 7.0, 0.0, 0.0),
            new FollowerGains(3.0, 0.0, 0.1, 4.0, 0.0, 0.1),
            RobotFootprint.circle(0.46));

        assertEquals(0.46, config.robotRadiusM());
        assertEquals(5.0, config.constraints().maxVelocityMps());
        assertEquals(3.0, config.gains().kpXy());
    }

    @Test
    void rectangleBumperRadiusIsCornerDistance() {
        TempoConfig config = makeConfig(RobotFootprint.rectangle(0.8, 0.6));
        double expected = Math.hypot(0.4, 0.3);
        assertEquals(expected, config.robotRadiusM(), 1e-9);
    }

    @Test
    void squareBumperRadiusIsCornerDistance() {
        TempoConfig config = makeConfig(RobotFootprint.square(0.78));
        double expected = Math.hypot(0.39, 0.39);
        assertEquals(expected, config.robotRadiusM(), 1e-9);
    }

    @Test
    void circleBumperRadiusIsExact() {
        TempoConfig config = makeConfig(RobotFootprint.circle(0.55));
        assertEquals(0.55, config.robotRadiusM());
    }

    @Test
    void hexagonBumperRadiusIsCircumradius() {
        double inradius = 0.35;
        TempoConfig config = makeConfig(RobotFootprint.hexagon(inradius));
        double expected = inradius / Math.cos(Math.PI / 6.0);
        assertEquals(expected, config.robotRadiusM(), 1e-9);
    }

    @Test
    void nonPositiveDimensionThrows() {
        assertThrows(IllegalArgumentException.class,
            () -> RobotFootprint.circle(0.0));
        assertThrows(IllegalArgumentException.class,
            () -> RobotFootprint.rectangle(0.0, 0.5));
        assertThrows(IllegalArgumentException.class,
            () -> RobotFootprint.square(-1.0));
        assertThrows(IllegalArgumentException.class,
            () -> RobotFootprint.hexagon(0.0));
    }

    @Test
    void withConstraintsReplacesOnlyConstraints() {
        TempoConfig base = TestConfigs.exact(
            ReplanSettings.defaults(),
            new TrajectoryConstraints(5.0, 6.0, 7.0, 0.0, 0.0),
            FollowerGains.defaults(),
            RobotFootprint.circle(0.46));

        TrajectoryConstraints slow = new TrajectoryConstraints(2.0, 3.0, 4.0, 0.0, 0.0);
        TempoConfig derived = TestConfigs.withConstraints(base, slow);

        assertEquals(2.0, derived.constraints().maxVelocityMps());
        assertEquals(base.robotRadiusM(), derived.robotRadiusM(), "radius should be unchanged");
        assertEquals(base.gains().kpXy(), derived.gains().kpXy(), "gains should be unchanged");
    }

    @Test
    void replanSettingsDefaultsApplied() {
        TempoConfig config = makeConfig(RobotFootprint.circle(0.46));
        assertEquals(ReplanSettings.defaults(), config.replanSettings());
    }

    @Test
    void defaultTolerancesAreSet() {
        TempoConfig config = makeConfig(RobotFootprint.circle(0.46));
        assertEquals(0.05, config.defaultTranslationToleranceM());
        assertEquals(Math.toRadians(3.0), config.defaultRotationToleranceRad(), 1e-9);
    }

    @Test
    void customTolerancesAreStored() {
        TempoConfig config = TestConfigs.exact(
            ReplanSettings.defaults(),
            TrajectoryConstraints.defaults(),
            FollowerGains.defaults(),
            RobotFootprint.circle(0.46),
            0.02, Math.toRadians(1.0));

        assertEquals(0.02, config.defaultTranslationToleranceM());
        assertEquals(Math.toRadians(1.0), config.defaultRotationToleranceRad(), 1e-9);
    }

    // Physics-derived constructor

    private static Translation2d[] squareModules(double halfSide) {
        return new Translation2d[]{
            new Translation2d(halfSide, halfSide),
            new Translation2d(-halfSide, halfSide),
            new Translation2d(halfSide, -halfSide),
            new Translation2d(-halfSide, -halfSide),
        };
    }

    @Test
    void moduleConfigConstructorDerivesRadius() {
        // 4 modules at ±0.3 m from center -> norm = 0.3*√2 ≈ 0.4243 m -> radius ≈ 0.5043 m
        Translation2d[] positions = squareModules(0.3);
        ModuleConfigs module =
            new ModuleConfigs().wheelRadius(0.0508).topSpeed(5.5).cof(1.1).motor(DCMotor.getKrakenX60Foc(1)).ratio(6.75).statorCurrentLimit(60.0).motorCount(1);
        TempoConfig config = TestConfigs.exact(
            module, 55.0, positions,
            ReplanSettings.defaults(), FollowerGains.defaults());

        double expectedRadius = Math.hypot(0.3, 0.3) + 0.08;
        assertEquals(expectedRadius, config.robotRadiusM(), 1e-9);
    }

    @Test
    void moduleConfigWithBumperUsesProvidedRadius() {
        Translation2d[] positions = squareModules(0.3);
        ModuleConfigs module =
            new ModuleConfigs().wheelRadius(0.0508).topSpeed(5.5).cof(1.1).motor(DCMotor.getKrakenX60Foc(1)).ratio(6.75).statorCurrentLimit(60.0).motorCount(1);
        RobotFootprint bumpers = RobotFootprint.rectangle(0.78, 0.78);
        TempoConfig config = TestConfigs.exact(
            module, 55.0, positions,
            ReplanSettings.defaults(), FollowerGains.defaults(), bumpers);

        assertEquals(bumpers.circumradiusM(), config.robotRadiusM(), 1e-9);
    }

    @Test
    void moduleConfigConstructorDerivesPositiveConstraints() {
        Translation2d[] positions = squareModules(0.3);
        ModuleConfigs module =
            new ModuleConfigs().wheelRadius(0.0508).topSpeed(5.5).cof(1.1).motor(DCMotor.getKrakenX60Foc(1)).ratio(6.75).statorCurrentLimit(60.0).motorCount(1);
        TempoConfig config = TestConfigs.exact(
            module, 55.0, positions,
            ReplanSettings.defaults(), FollowerGains.defaults());

        assertTrue(config.constraints().maxVelocityMps() > 0);
        assertTrue(config.constraints().maxAccelerationMps2() > 0);
        assertTrue(config.constraints().maxCentripetalMps2() > 0);
    }

    @Test
    void moduleConfigConstructorNullPositionsThrows() {
        ModuleConfigs module =
            new ModuleConfigs().wheelRadius(0.0508).topSpeed(5.5).cof(1.1).motor(DCMotor.getKrakenX60Foc(1)).ratio(6.75).statorCurrentLimit(60.0).motorCount(1);
        assertThrows(IllegalArgumentException.class, () ->
            TestConfigs.exact(module, 55.0, null,
                ReplanSettings.defaults(), FollowerGains.defaults()));
    }

    private static TankSideConfigs tankSide(int motorCount) {
        return new TankSideConfigs().motor(DCMotor.getKrakenX60Foc(1)).ratio(8.0).motorCount(motorCount).wheelRadius(0.0762).statorCurrentLimit(60.0);
    }

    @Test
    void differentialBuilderSetsTypeTrackAndConstraints() {
        TankSideConfigs side = tankSide(2);
        TankConfigs tank = new TankConfigs().left(side).right(side).topSpeed(5.5).trackWidth(0.62);

        TempoConfig config = new TempoConfig()
            .withTank(tank)
            .withMass(54.0)
            .withFootprint(RobotFootprint.square(0.78));

        assertTrue(config.isDifferential());
        assertEquals(0.62, config.trackWidthM(), 1e-9);
        assertEquals(5.5, config.constraints().maxVelocityMps(), 1e-9);
    }

    @Test
    void differentialConfigRejectsNonFiniteScalars() {
        TankSideConfigs side = tankSide(2);
        assertThrows(IllegalArgumentException.class,
            () -> new TankSideConfigs().motor(DCMotor.getKrakenX60Foc(1)).ratio(1.0).motorCount(1).wheelRadius(Double.NaN).statorCurrentLimit(60.0));
        assertThrows(IllegalArgumentException.class,
            () -> new TankSideConfigs().motor(DCMotor.getKrakenX60Foc(1)).ratio(1.0).motorCount(1).wheelRadius(0.0762).statorCurrentLimit(Double.POSITIVE_INFINITY));
        assertThrows(IllegalArgumentException.class,
            () -> new TankConfigs().left(side).right(side).topSpeed(Double.NaN).trackWidth(0.62));
        assertThrows(IllegalArgumentException.class,
            () -> new TankConfigs().left(side).right(side).topSpeed(4.3).trackWidth(Double.POSITIVE_INFINITY));
        assertThrows(IllegalArgumentException.class,
            () -> new TankConfigs().left(side).right(side).topSpeed(4.3).trackWidth(0.62).deriveConstraints(0.0));
    }
}
