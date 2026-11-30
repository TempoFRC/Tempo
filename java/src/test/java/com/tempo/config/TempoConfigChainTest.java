package com.tempo.config;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.DegreesPerSecond;
import static edu.wpi.first.units.Units.DegreesPerSecondPerSecond;
import static edu.wpi.first.units.Units.FeetPerSecond;
import static edu.wpi.first.units.Units.Hertz;
import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.Kilograms;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.MetersPerSecondPerSecond;
import static edu.wpi.first.units.Units.Milliseconds;
import static edu.wpi.first.units.Units.Pounds;
import static edu.wpi.first.units.Units.RadiansPerSecond;
import static edu.wpi.first.units.Units.RadiansPerSecondPerSecond;
import static com.tempo.config.ConfigRefusals.refusal;
import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotEquals;
import static org.junit.jupiter.api.Assertions.assertNotSame;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.tempo.FollowerGains;
import com.tempo.GamePack;
import com.tempo.GamePacks;
import com.tempo.PIDConstants;
import com.tempo.ReplanMode;
import com.tempo.ReplanSettings;
import com.tempo.Tempo;
import com.tempo.TempoException;
import com.tempo.TrajectoryConstraints;
import com.tempo.internal.ConfigHandle;
import com.tempo.internal.LiveConfig;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.networktables.DoubleEntry;
import java.lang.reflect.Method;
import java.lang.reflect.Modifier;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.function.UnaryOperator;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Test;

/** the rules every {@code with} chain follows, whatever the setting. */
class TempoConfigChainTest {
    private static final Path PACK =
        Path.of("../tests/fixtures/planning/fields/rebuilt2026Legacy.toml");
    private static final DCMotor KRAKEN = DCMotor.getKrakenX60Foc(1);
    private static final Translation2d FL = new Translation2d(0.279, 0.279);
    private static final Translation2d FR = new Translation2d(0.279, -0.279);
    private static final Translation2d BL = new Translation2d(-0.279, 0.279);
    private static final Translation2d BR = new Translation2d(-0.279, -0.279);

    @AfterEach
    void tearDown() {
        Tempo.resetForTesting();
    }

    private static ModuleConfigs mk4i() {
        return SwerveModules.SDS.MK4i(SwerveModules.SdsMk4iGear.L3, KRAKEN, 60);
    }

    private static TempoConfig robot() {
        return new TempoConfig().withModule(mk4i()).withModuleOffsets(FL, FR, BL, BR)
            .withMass(54).withFrame(0.66, 0.66)
            .withBumpers(new BumperConfigs().thickness(0.083));
    }

    private static TankSideConfigs side() {
        return new TankSideConfigs().motor(KRAKEN).motorCount(2).ratio(8.45).wheelRadius(0.0762)
            .statorCurrentLimit(60);
    }

    private static TankConfigs tank() {
        return new TankConfigs().left(side()).right(side()).topSpeed(5.3).trackWidth(0.6);
    }

    private static String core(TempoConfig config) {
        return ConfigHandle.blob(config);
    }

    @Test
    void everyCallChangesTheConfigAndReturnsIt() {
        TempoConfig config = new TempoConfig();
        List<UnaryOperator<TempoConfig>> calls = List.of(
            c -> c.withModule(mk4i()),
            c -> c.withModuleOffsets(FL, FR, BL, BR),
            c -> c.withModuleOffsets(new Translation2d[] {FL, FR, BL, BR}),
            c -> c.withTank(tank()),
            c -> c.withMecanum(new MecanumConfigs()),
            c -> c.withMass(54),
            c -> c.withMass(Pounds.of(120)),
            c -> c.withFrame(0.66, 0.66),
            c -> c.withFrame(Inches.of(26), Inches.of(26)),
            c -> c.withBumpers(new BumperConfigs()),
            c -> c.withFootprint(RobotFootprint.circle(0.4)),
            c -> c.withPID(1, 2),
            c -> c.withPID(new PIDConstants(1), new PIDConstants(2)),
            c -> c.withPID(() -> 1.0, () -> 2.0),
            c -> c.withTunablePID(() -> new PIDConstants(1), () -> new PIDConstants(2)),
            c -> c.withTolerance(0.05, 0.05),
            c -> c.withTolerance(Meters.of(0.05), Degrees.of(3)),
            c -> c.withTolerance(0.05, Degrees.of(3)),
            c -> c.withTolerance(() -> 0.05, () -> 0.05),
            c -> c.withLag(0.02),
            c -> c.withLag(Milliseconds.of(20)),
            c -> c.withLimits(new LimitsConfigs()),
            c -> c.withMeasured(new MeasuredConfigs()),
            c -> c.withObstacleMargin(0.1),
            c -> c.withObstacleMargin(Meters.of(0.1)),
            c -> c.withObstacleMargin(() -> 0.1),
            c -> c.withPlanning(new PlanningConfigs()),
            c -> c.withReplanning(new ReplanningConfigs()),
            c -> c.withTerrain(new TerrainConfigs()),
            c -> c.withGamePack(GamePacks.REBUILT_2026));
        for (UnaryOperator<TempoConfig> call : calls) {
            assertSame(config, call.apply(config));
        }
    }

    @Test
    void aCallOnItsOwnLineCounts() {
        TempoConfig config = robot();
        config.withMass(60);
        assertEquals(60.0, config.robotMassKg());
    }

    @Test
    void theOrderOfTheCallsNeverMatters() {
        List<UnaryOperator<TempoConfig>> calls = new ArrayList<>(List.of(
            c -> c.withModule(SwerveModules.SDS.MK5n(SwerveModules.SdsMk5Gear.R2, KRAKEN, 80, 60)
                .wheelRadius(0.0495).cof(1.45).topSpeed(4.62)),
            c -> c.withModuleOffsets(FL, FR, BL, BR),
            c -> c.withMass(56.7),
            c -> c.withFrame(0.711, 0.711),
            c -> c.withBumpers(new BumperConfigs().thickness(0.083).frontThickness(0.089)
                .roundCorners(0.025)),
            c -> c.withLimits(new LimitsConfigs().maxVelocity(4.5).maxAcceleration(8.5)
                .maxCentripetal(7).maxAngularVelocity(9)),
            c -> c.withMeasured(new MeasuredConfigs().maxVelocity(4.6).maxDeceleration(10)
                .accelerationAt(1.0, 8.1).accelerationAt(2.2, 5.9).lag(0.04)),
            c -> c.withPID(new PIDConstants(9, 0, 0.1), new PIDConstants(7, 0, 0.05)),
            c -> c.withTolerance(0.03, Degrees.of(2)),
            c -> c.withObstacleMargin(0.06),
            c -> c.withReplanning(new ReplanningConfigs().drift(Sensitivity.HIGH).rate(20)
                .blend(0.2).openingFirst(true)),
            c -> c.withTerrain(new TerrainConfigs().defaultCap(2.5).cap("bumpLeft", 2.0)),
            c -> c.withPlanning(new PlanningConfigs().preplanAhead(3))));
        TempoConfig written = new TempoConfig();
        for (UnaryOperator<TempoConfig> call : calls) call.apply(written);
        String expected = core(written);

        Collections.reverse(calls);
        TempoConfig reversed = new TempoConfig();
        for (UnaryOperator<TempoConfig> call : calls) call.apply(reversed);
        assertEquals(expected, core(reversed));

        for (long seed = 1; seed <= 8; seed++) {
            Collections.shuffle(calls, new java.util.Random(seed));
            TempoConfig shuffled = new TempoConfig();
            for (UnaryOperator<TempoConfig> call : calls) call.apply(shuffled);
            assertEquals(expected, core(shuffled), "seed " + seed);
        }
    }

    @Test
    void theOrderInsideAGroupNeverMatters() {
        assertEquals(core(robot().withModule(mk4i().wheelRadius(0.05).ratio(5.9).motorCount(2)
                .motor(DCMotor.getNEO(1)).cof(1.2))),
            core(robot().withModule(mk4i().cof(1.2).motor(DCMotor.getNEO(1)).motorCount(2)
                .ratio(5.9).wheelRadius(0.05))));
        assertEquals(core(robot().withModule(new ModuleConfigs().wheelRadius(0.05).motor(KRAKEN)
                .ratio(6.12).statorCurrentLimit(60).topSpeed(4.4))),
            core(robot().withModule(new ModuleConfigs().topSpeed(4.4).statorCurrentLimit(60)
                .ratio(6.12).motor(KRAKEN).wheelRadius(0.05))));
        assertEquals(core(robot().withReplanning(
                new ReplanningConfigs().drift(0.4).rate(5).blend(0.1).mode(ReplanMode.NEW_PATH))),
            core(robot().withReplanning(
                new ReplanningConfigs().mode(ReplanMode.NEW_PATH).blend(0.1).rate(5).drift(0.4))));
    }

    @Test
    void theSameSetterTwiceKeepsTheLastValue() {
        assertEquals(60.0, robot().withMass(50).withMass(60).robotMassKg());
        assertEquals(0.2, robot().withObstacleMargin(0.1).withObstacleMargin(0.2).obstacleMarginM());
        assertEquals(0.02, robot().withLag(0.01).withLag(0.02).followerLatencyS());
        assertEquals(3.0, robot().withLimits(new LimitsConfigs().maxVelocity(2).maxVelocity(3))
            .constraints().maxVelocityMps());
        assertEquals(robot().withReplanning(new ReplanningConfigs().drift(Sensitivity.HIGH))
                .replanSettings(),
            robot().withReplanning(new ReplanningConfigs().drift(0.4).drift(Sensitivity.HIGH))
                .replanSettings());
        assertEquals(0.4, robot().withReplanning(
                new ReplanningConfigs().drift(Sensitivity.HIGH).drift(0.4))
            .replanSettings().trackingErrorThresholdM());
    }

    @Test
    void aLegsDriftKeepsTheLastValueToo() {
        TempoConfig global = robot();
        double derived = global.replanSettings().trackingErrorThresholdM();
        assertEquals(derived * 0.5, new ReplanningConfigs().drift(0.4).drift(Sensitivity.HIGH)
            .resolveAgainst(global).trackingErrorThresholdM(), 1e-12);
        assertEquals(0.4, new ReplanningConfigs().drift(Sensitivity.HIGH).drift(0.4)
            .resolveAgainst(global).trackingErrorThresholdM(), 1e-12);
    }

    private static double driftOf(ReplanningConfigs replanning) {
        return robot().withReplanning(replanning).replanSettings().trackingErrorThresholdM();
    }

    @Test
    void aDriftOfExactlyTheDefaultValueStandsOnTheRobot() {
        double derived = robot().replanSettings().trackingErrorThresholdM();
        assertNotEquals(0.25, derived, 1e-3, "this robot derives some other threshold");

        assertEquals(0.25, driftOf(new ReplanningConfigs().drift(0.25)));
        assertEquals(0.25, driftOf(new ReplanningConfigs().drift(Meters.of(0.25))));
        assertEquals(0.25, driftOf(new ReplanningConfigs().drift(0.25).mode(ReplanMode.NEW_PATH)));
        assertEquals(0.25, driftOf(new ReplanningConfigs().drift(Sensitivity.HIGH).drift(0.25)));
        assertEquals(0.25, com.google.gson.JsonParser.parseString(
                core(robot().withReplanning(new ReplanningConfigs().drift(0.25))))
            .getAsJsonObject().getAsJsonObject("route").getAsJsonObject("replan")
            .get("trackingErrorThresholdM").getAsDouble(), "the core is handed the stated drift");
    }

    @Test
    void withNoStatedDriftTheThresholdIsDerivedAndScaled() {
        double derived = robot().replanSettings().trackingErrorThresholdM();
        assertEquals(derived, driftOf(new ReplanningConfigs()));
        assertEquals(derived, driftOf(new ReplanningConfigs().mode(ReplanMode.NEW_PATH)));
        assertEquals(derived * 0.5, driftOf(new ReplanningConfigs().drift(Sensitivity.HIGH)), 1e-12);
        assertEquals(derived * 2.0, driftOf(new ReplanningConfigs().drift(Sensitivity.LOW)), 1e-12);
        assertEquals(derived * 0.5,
            driftOf(new ReplanningConfigs().drift(0.25).drift(Sensitivity.HIGH)), 1e-12);
    }

    @Test
    void pointsAndCapsAddUp() {
        MeasuredConfigs measured = new MeasuredConfigs()
            .accelerationAt(1.0, 8.0).accelerationAt(2.0, 6.0)
            .turningAt(0.5, 9.0, 30.0).turningAt(1.5, 6.0, 20.0);
        assertEquals(2, measured.acceleration().length);
        assertEquals(2, measured.turning().length);
        TerrainConfigs terrain = new TerrainConfigs().cap("a", 1.0).cap("b", 2.0).cap("a", 3.0);
        assertEquals(2, terrain.perIdCapMps().size());
        assertEquals(3.0, terrain.capFor("a"));
        assertEquals(2.0, terrain.capFor("b"));
    }

    @Test
    void withCopiesEachGroup() {
        ModuleConfigs module = mk4i();
        BumperConfigs bumpers = new BumperConfigs().thickness(0.083);
        LimitsConfigs limits = new LimitsConfigs().maxVelocity(3.0);
        MeasuredConfigs measured = new MeasuredConfigs().maxVelocity(3.5);
        PlanningConfigs planning = new PlanningConfigs().preplanAhead(3);
        ReplanningConfigs replanning = new ReplanningConfigs().rate(5);
        TerrainConfigs terrain = new TerrainConfigs().cap("bump", 1.5);
        Translation2d[] offsets = {FL, FR, BL, BR};
        TempoConfig config = new TempoConfig().withModule(module).withModuleOffsets(offsets)
            .withMass(54).withFrame(0.66, 0.66).withBumpers(bumpers).withLimits(limits)
            .withMeasured(measured).withPlanning(planning).withReplanning(replanning)
            .withTerrain(terrain);
        String before = core(config);

        module.cof(1.9).wheelRadius(0.04);
        bumpers.thickness(0.2);
        limits.maxVelocity(1.0);
        measured.maxVelocity(1.5);
        planning.preplanAhead(9);
        replanning.rate(1);
        terrain.cap("bump", 0.5);
        offsets[0] = new Translation2d(1, 1);

        assertEquals(before, core(config));
        assertEquals(3, config.preplanAhead());
    }

    @Test
    void withCopiesTheDrivetrainGroups() {
        TankSideConfigs left = side();
        TankConfigs drive = new TankConfigs().left(left).right(side()).topSpeed(5.3).trackWidth(0.6);
        TempoConfig tankConfig = new TempoConfig().withTank(drive).withMass(54)
            .withFootprint(RobotFootprint.square(0.78));
        String tankBefore = core(tankConfig);
        left.statorCurrentLimit(10);
        assertEquals(tankBefore, core(tankConfig), "a side is copied into its tank group");
        drive.topSpeed(4.0).cof(0.9).right(side().statorCurrentLimit(10));
        assertEquals(tankBefore, core(tankConfig));

        MecanumConfigs mecanum = new MecanumConfigs().strafeEfficiency(0.7);
        TempoConfig mecanumConfig = new TempoConfig().withMecanum(mecanum)
            .withFootprint(RobotFootprint.square(0.78))
            .withLimits(LimitsConfigs.of(TrajectoryConstraints.defaults()));
        String mecanumBefore = core(mecanumConfig);
        mecanum.strafeEfficiency(0.5).margin(0.2);
        assertEquals(mecanumBefore, core(mecanumConfig));
    }

    @Test
    void whatAConfigHandsBackCannotChangeIt() {
        TempoConfig config = robot()
            .withMeasured(new MeasuredConfigs().maxVelocity(3.5).accelerationAt(1.0, 8.0))
            .withTerrain(new TerrainConfigs().cap("bump", 1.5));
        String before = core(config);
        config.moduleConfig().cof(1.9);
        config.measuredLimits().maxVelocity(1.0).accelerationAt(2.0, 1.0);
        config.terrain().cap("bump", 0.5).defaultCap(1.0);
        config.moduleOffsets()[0] = new Translation2d(1, 1);
        assertEquals(before, core(config));

        TempoConfig tankConfig = new TempoConfig().withTank(tank()).withMass(54)
            .withFootprint(RobotFootprint.square(0.78));
        String tankBefore = core(tankConfig);
        tankConfig.differentialConfig().topSpeed(4.0);
        tankConfig.differentialConfig().left().statorCurrentLimit(10);
        assertEquals(tankBefore, core(tankConfig));
    }

    @Test
    void configureCopiesTheConfig() {
        TempoConfig config = robot();
        Tempo.configureForTesting(config, PACK);
        TempoConfig installed = Tempo.config();
        assertNotSame(config, installed);
        String before = core(installed);

        config.withMass(90).withObstacleMargin(0.3).withPID(1, 1);
        assertSame(installed, Tempo.config());
        assertEquals(before, core(Tempo.config()));

        Tempo.configureForTesting(config, PACK);
        assertEquals(90.0, Tempo.config().robotMassKg());
        assertEquals(0.3, Tempo.config().obstacleMarginM());
    }

    @Test
    void aWithCallOnTheInstalledConfigReturnsAChangedCopyToConfigure() {
        Tempo.configureForTesting(robot(), PACK);
        TempoConfig installed = Tempo.config();
        String before = core(installed);

        TempoConfig changed = installed.withTerrain(new TerrainConfigs().cap("bump", 1.5));
        assertNotSame(installed, changed);
        assertEquals(before, core(Tempo.config()));
        assertEquals(1.5, changed.terrain().capFor("bump"));

        Tempo.configureForTesting(changed, PACK);
        assertEquals(1.5, Tempo.config().terrain().capFor("bump"));
    }

    @Test
    void aConstantConfiguredTwiceWorks() {
        TempoConfig constant = robot().withGamePack(GamePacks.values()[0]);
        Tempo.configure(constant);
        TempoConfig first = Tempo.config();
        GamePack pack = Tempo.pack();
        Tempo.configure(constant);
        assertSame(first, Tempo.config(), "an unchanged config resolves once");
        assertSame(pack, Tempo.pack());
    }

    @Test
    void aConstantWithALoadedPackConfiguredTwiceKeepsThePack() throws Exception {
        GamePack loaded = GamePack.load(PACK);
        TempoConfig constant = robot().withGamePack(loaded);
        Tempo.configure(constant);
        Tempo.configure(constant);
        assertSame(loaded, Tempo.pack());
        assertEquals(loaded.fieldWidthM(), Tempo.pack().fieldWidthM());
    }

    @Test
    void aConstantWhoseLoadedPackWasReplacedIsRefused() throws Exception {
        GamePack loaded = GamePack.load(PACK);
        TempoConfig constant = robot().withGamePack(loaded);
        Tempo.configure(constant);
        Tempo.configure(robot().withGamePack(GamePacks.values()[1]));
        TempoConfig active = Tempo.config();
        assertEquals("[Tempo] this game pack was closed when another pack replaced it; load it"
            + " again",
            assertThrows(TempoException.class, () -> Tempo.configure(constant)).getMessage());
        assertSame(active, Tempo.config());
    }

    @Test
    void aLiveConstantReadsItsSuppliersAtEachConfigure() {
        double[] kp = {5.0};
        TempoConfig constant = robot().withPID(() -> kp[0], () -> 3.0);
        Tempo.configureForTesting(constant, PACK);
        assertEquals(5.0, Tempo.config().gains().kpXy());
        kp[0] = 7.0;
        assertTrue(LiveConfig.pollNow());
        assertEquals(7.0, Tempo.config().gains().kpXy());

        kp[0] = 9.0;
        Tempo.configureForTesting(constant, PACK);
        assertEquals(9.0, Tempo.config().gains().kpXy());
        assertTrue(LiveConfig.isLive(Tempo.config()));
        assertFalse(LiveConfig.pollNow(), "the new config sampled what it was built from");
    }

    @Test
    void aChangedConfigResolvesAgain() {
        TempoConfig config = robot();
        double before = config.constraints().maxAccelerationMps2();
        config.withMass(120);
        assertTrue(config.constraints().maxAccelerationMps2() < before);
    }

    @Test
    void aGroupsDefaultsAreTheConfigsDefaults() {
        assertEquals(core(robot()), core(robot().withReplanning(new ReplanningConfigs())
            .withPlanning(new PlanningConfigs()).withTerrain(new TerrainConfigs())));
        assertEquals(ReplanSettings.defaults(), new ReplanningConfigs().settings());
        assertEquals(ReplanMode.REJOIN_PATH, new ReplanningConfigs().mode());
        assertFalse(new ReplanningConfigs().openingFirst());
        assertFalse(ReplanningConfigs.off().settings().enabled());
        assertEquals(Double.POSITIVE_INFINITY, new TerrainConfigs().defaultCapMps());
        assertTrue(new TerrainConfigs().perIdCapMps().isEmpty());
        TempoConfig planned = robot().withPlanning(new PlanningConfigs());
        assertEquals(2, planned.preplanAhead());
        assertTrue(planned.warmWhileDisabled());
        assertTrue(planned.backgroundPlanning().isEmpty());
        assertEquals(0.8, new TempoConfig().withMecanum(new MecanumConfigs())
            .withFootprint(RobotFootprint.circle(0.4))
            .withLimits(LimitsConfigs.of(TrajectoryConstraints.defaults()))
            .mecanum().strafeEfficiency());
    }

    @Test
    void aModuleNeedsItsFourSettingsWhenResolved() {
        TempoConfig missing = robot().withModule(new ModuleConfigs().wheelRadius(0.05).motor(KRAKEN));
        assertEquals(refusal("moduleIncomplete", "missing", "ratio, statorCurrentLimit"),
            assertThrows(IllegalStateException.class, missing::constraints).getMessage());
        assertEquals(refusal("moduleIncomplete",
                "missing", "wheelRadius, motor, ratio, statorCurrentLimit"),
            assertThrows(IllegalStateException.class,
                robot().withModule(new ModuleConfigs())::constraints).getMessage());
    }

    @Test
    void anUnsetModuleSettingTakesThePresetsDefault() {
        ModuleConfigs module = new ModuleConfigs().wheelRadius(0.0508).motor(KRAKEN).ratio(6.12)
            .statorCurrentLimit(60);
        assertEquals(1, module.driveMotorCount());
        assertEquals(1.0, module.wheelCof());
        assertEquals(KRAKEN.withReduction(6.12).freeSpeedRadPerSec * 0.0508,
            module.maxDriveSpeedMps());
        assertEquals(core(robot().withModule(mk4i().cof(1.0))), core(robot().withModule(module)));
    }

    @Test
    void anEstimatedTopSpeedFollowsTheHardwareAndAStatedOneStays() {
        ModuleConfigs estimated = mk4i();
        double base = estimated.maxDriveSpeedMps();
        assertEquals(base * 0.04 / 0.0508, estimated.wheelRadius(0.04).maxDriveSpeedMps(), 1e-9);
        ModuleConfigs stated = mk4i().topSpeed(4.0).wheelRadius(0.04).ratio(8).motor(DCMotor.getNEO(1));
        assertEquals(4.0, stated.maxDriveSpeedMps());
    }

    @Test
    void aTankSideAndATankNeedTheirSettingsWhenResolved() {
        TempoConfig noSides = new TempoConfig().withTank(new TankConfigs().topSpeed(5.0))
            .withMass(54).withFootprint(RobotFootprint.square(0.78));
        assertEquals(refusal("tankIncomplete", "missing", "left, right, trackWidth"),
            assertThrows(IllegalStateException.class, noSides::constraints).getMessage());
        TempoConfig badSide = new TempoConfig().withTank(new TankConfigs()
                .left(new TankSideConfigs().motor(KRAKEN)).right(side())
                .topSpeed(5.0).trackWidth(0.6))
            .withMass(54).withFootprint(RobotFootprint.square(0.78));
        assertEquals(refusal("tankSideIncomplete", "side", "the left side",
                "missing", "ratio, wheelRadius, statorCurrentLimit"),
            assertThrows(IllegalStateException.class, badSide::constraints).getMessage());
        TempoConfig badRight = new TempoConfig().withTank(new TankConfigs()
                .left(side()).right(new TankSideConfigs().motor(KRAKEN))
                .topSpeed(5.0).trackWidth(0.6))
            .withMass(54).withFootprint(RobotFootprint.square(0.78));
        assertEquals(refusal("tankSideIncomplete", "side", "the right side",
                "missing", "ratio, wheelRadius, statorCurrentLimit"),
            assertThrows(IllegalStateException.class, badRight::constraints).getMessage());
        assertEquals(refusal("tankSideIncomplete", "side", "this side",
                "missing", "motor, ratio, wheelRadius, statorCurrentLimit"),
            assertThrows(IllegalStateException.class,
                new TankSideConfigs()::driveMotor).getMessage());
        assertEquals(1.1, tank().wheelCof());
        assertEquals(1, new TankSideConfigs().motorCount());
    }

    @Test
    void aTankPastTheMotorCapIsRefusedWhenResolved() {
        TankSideConfigs three = side().motorCount(3);
        TempoConfig config = new TempoConfig()
            .withTank(new TankConfigs().left(three).right(side()).topSpeed(5.3).trackWidth(0.6))
            .withMass(54).withFootprint(RobotFootprint.square(0.78));
        assertEquals("differential drive has 5 propulsion motors; FRC R502 allows at most 4",
            assertThrows(IllegalArgumentException.class, config::constraints).getMessage());
    }

    @Test
    void aBadSingleValueThrowsOnItsOwnCall() {
        assertEquals("wheelRadiusM must be finite and positive; got -1.0", assertThrows(
            IllegalArgumentException.class, () -> new ModuleConfigs().wheelRadius(-1)).getMessage());
        assertEquals("maxDriveSpeedMps must be finite and positive; got 0.0", assertThrows(
            IllegalArgumentException.class, () -> new ModuleConfigs().topSpeed(0)).getMessage());
        assertEquals("wheelCof must be finite and positive; got 0.0", assertThrows(
            IllegalArgumentException.class, () -> new ModuleConfigs().cof(0)).getMessage());
        assertEquals("[Tempo] driveRatio must be finite and positive; got 0.0", assertThrows(
            IllegalArgumentException.class, () -> new ModuleConfigs().ratio(0)).getMessage());
        assertEquals("driveCurrentLimitA must be finite and positive; got 0.0", assertThrows(
            IllegalArgumentException.class,
            () -> new ModuleConfigs().statorCurrentLimit(0)).getMessage());
        assertEquals("supplyCurrentLimitA must be finite and positive; got 0.0", assertThrows(
            IllegalArgumentException.class,
            () -> new ModuleConfigs().supplyCurrentLimit(0)).getMessage());
        assertEquals("driveMotorCount must be >= 1; got 0", assertThrows(
            IllegalArgumentException.class, () -> new ModuleConfigs().motorCount(0)).getMessage());
        assertEquals("robotMassKg must be finite and positive; got -1.0", assertThrows(
            IllegalArgumentException.class, () -> new TempoConfig().withMass(-1)).getMessage());
        assertEquals("maxVelocityMps must be positive; got 0.0", assertThrows(
            IllegalArgumentException.class, () -> new LimitsConfigs().maxVelocity(0)).getMessage());
        assertEquals("maxAccelerationMps2 must be positive; got -1.0", assertThrows(
            IllegalArgumentException.class,
            () -> new LimitsConfigs().maxAcceleration(-1)).getMessage());
        assertEquals("maxCentripetalMps2 must be positive; got 0.0", assertThrows(
            IllegalArgumentException.class,
            () -> new LimitsConfigs().maxCentripetal(0)).getMessage());
        assertEquals("drift threshold must be positive; got 0.0", assertThrows(
            IllegalArgumentException.class, () -> new ReplanningConfigs().drift(0.0)).getMessage());
        assertEquals("replan rate must be positive; got 0.0 Hz", assertThrows(
            IllegalArgumentException.class, () -> new ReplanningConfigs().rate(0.0)).getMessage());
        assertEquals("blend duration must be >= 0; got -1.0", assertThrows(
            IllegalArgumentException.class, () -> new ReplanningConfigs().blend(-1.0)).getMessage());
        assertThrows(IllegalArgumentException.class,
            () -> new TempoConfig().withPID(Double.NaN, 1.0));
    }

    @Test
    void measuredLimitsHaveNoWheelRadiusSetterAndKeepTheJsonKey() {
        for (Method method : MeasuredConfigs.class.getMethods()) {
            if (method.getName().equals("wheelRadius")) {
                throw new AssertionError("a public wheel radius setter: " + method);
            }
        }
        MeasuredConfigs read = MeasuredConfigs.fromJson("{\"wheelRadiusM\":0.0501}");
        assertEquals(0.0501, read.wheelRadiusM());
        assertEquals(0.0501, read.toJson().get("wheelRadiusM").getAsDouble());
    }

    @Test
    void everyPresetTakesItsLimitsInEveryForm() throws Exception {
        int presets = 0;
        for (Class<?> vendor : SwerveModules.class.getClasses()) {
            if (vendor.isEnum()) continue;
            for (Method amps : vendor.getMethods()) {
                if (!Modifier.isStatic(amps.getModifiers()) || amps.getParameterCount() != 3
                        || amps.getParameterTypes()[2] != double.class) {
                    continue;
                }
                Class<?> gearType = amps.getParameterTypes()[0];
                Object gear = gearType.getEnumConstants()[0];
                Method unit = vendor.getMethod(amps.getName(), gearType, DCMotor.class,
                    edu.wpi.first.units.measure.Current.class);
                Method ampsBoth = vendor.getMethod(amps.getName(), gearType, DCMotor.class,
                    double.class, double.class);
                Method unitBoth = vendor.getMethod(amps.getName(), gearType, DCMotor.class,
                    edu.wpi.first.units.measure.Current.class,
                    edu.wpi.first.units.measure.Current.class);
                ModuleConfigs plain = (ModuleConfigs) amps.invoke(null, gear, KRAKEN, 80.0);
                ModuleConfigs typed = (ModuleConfigs) unit.invoke(null, gear, KRAKEN, Amps.of(80));
                ModuleConfigs both =
                    (ModuleConfigs) ampsBoth.invoke(null, gear, KRAKEN, 80.0, 60.0);
                ModuleConfigs typedBoth = (ModuleConfigs) unitBoth.invoke(null, gear, KRAKEN,
                    Amps.of(80), Amps.of(60));
                assertTrue(plain.supplyCurrentLimitA().isEmpty());
                assertEquals(core(robot().withModule(plain)), core(robot().withModule(typed)));
                String withSupply = core(robot().withModule(plain.copy().supplyCurrentLimit(60)));
                assertEquals(withSupply, core(robot().withModule(both)));
                assertEquals(withSupply, core(robot().withModule(typedBoth)));
                presets++;
            }
        }
        assertEquals(14, presets);
    }

    @Test
    void everySettingWithAUnitMatchesItsPlainNumber() {
        assertEquals(core(robot().withMass(Pounds.of(120).in(Kilograms))),
            core(robot().withMass(Pounds.of(120))));
        assertEquals(core(robot().withFrame(Inches.of(26).in(Meters), Inches.of(28).in(Meters))),
            core(robot().withFrame(Inches.of(26), Inches.of(28))));
        assertEquals(core(robot().withObstacleMargin(Inches.of(2).in(Meters))),
            core(robot().withObstacleMargin(Inches.of(2))));
        assertEquals(core(robot().withTolerance(Inches.of(2).in(Meters), Math.toRadians(2))),
            core(robot().withTolerance(Inches.of(2), Degrees.of(2))));
        assertEquals(core(robot().withTolerance(0.03, Math.toRadians(2))),
            core(robot().withTolerance(0.03, Degrees.of(2))));
        assertEquals(core(robot().withLag(0.04)), core(robot().withLag(Milliseconds.of(40))));
        assertEquals(
            core(robot().withModule(mk4i().wheelRadius(Inches.of(1.95).in(Meters))
                .topSpeed(FeetPerSecond.of(15).in(MetersPerSecond)).statorCurrentLimit(70)
                .supplyCurrentLimit(50))),
            core(robot().withModule(mk4i().wheelRadius(Inches.of(1.95))
                .topSpeed(FeetPerSecond.of(15)).statorCurrentLimit(Amps.of(70))
                .supplyCurrentLimit(Amps.of(50)))));
        assertEquals(
            core(robot().withLimits(new LimitsConfigs()
                .maxVelocity(FeetPerSecond.of(14).in(MetersPerSecond)).maxAcceleration(7.5)
                .maxCentripetal(6.5)
                .maxAngularVelocity(DegreesPerSecond.of(450).in(RadiansPerSecond))
                .maxAngularAcceleration(
                    DegreesPerSecondPerSecond.of(900).in(RadiansPerSecondPerSecond)))),
            core(robot().withLimits(new LimitsConfigs()
                .maxVelocity(FeetPerSecond.of(14))
                .maxAcceleration(MetersPerSecondPerSecond.of(7.5))
                .maxCentripetal(MetersPerSecondPerSecond.of(6.5))
                .maxAngularVelocity(DegreesPerSecond.of(450))
                .maxAngularAcceleration(DegreesPerSecondPerSecond.of(900)))));
        assertEquals(
            new MeasuredConfigs().maxVelocity(4.5).maxAcceleration(7.5).maxDeceleration(8.0)
                .maxAngularVelocity(9.0).maxAngularAcceleration(30.0).lag(0.04).steeringLag(0.03)
                .accelerationAt(1.0, 7.0).turningAt(1.0, 8.0, 20.0).toJson(),
            new MeasuredConfigs().maxVelocity(MetersPerSecond.of(4.5))
                .maxAcceleration(MetersPerSecondPerSecond.of(7.5))
                .maxDeceleration(MetersPerSecondPerSecond.of(8.0))
                .maxAngularVelocity(RadiansPerSecond.of(9.0))
                .maxAngularAcceleration(RadiansPerSecondPerSecond.of(30.0))
                .lag(Milliseconds.of(40)).steeringLag(Milliseconds.of(30))
                .accelerationAt(MetersPerSecond.of(1.0), MetersPerSecondPerSecond.of(7.0))
                .turningAt(MetersPerSecond.of(1.0), RadiansPerSecond.of(8.0),
                    RadiansPerSecondPerSecond.of(20.0)).toJson());
        assertEquals(new ReplanningConfigs().drift(0.254).rate(20).blend(0.2).settings(),
            new ReplanningConfigs().drift(Inches.of(10)).rate(Hertz.of(20))
                .blend(Milliseconds.of(200)).settings());
        TerrainConfigs typed = new TerrainConfigs().defaultCap(MetersPerSecond.of(2.5))
            .cap("bump", MetersPerSecond.of(2.0));
        assertEquals(2.5, typed.defaultCapMps());
        assertEquals(2.0, typed.capFor("bump"));
        TankSideConfigs typedSide = new TankSideConfigs().wheelRadius(Inches.of(3))
            .statorCurrentLimit(Amps.of(60));
        assertEquals(Inches.of(3).in(Meters), typedSide.wheelRadiusM());
        assertEquals(60.0, typedSide.driveCurrentLimitA());
        TankConfigs typedTank = new TankConfigs().topSpeed(FeetPerSecond.of(15))
            .trackWidth(Inches.of(24));
        assertEquals(FeetPerSecond.of(15).in(MetersPerSecond), typedTank.maxDriveSpeedMps());
        assertEquals(Inches.of(24).in(Meters), typedTank.trackWidthM());
    }

    private static final class Tunable {
        private final double value;

        Tunable(double value) {
            this.value = value;
        }

        double get() {
            return value;
        }
    }

    private static final class TunableValue<T> {
        private final T value;

        TunableValue(T value) {
            this.value = value;
        }

        T get() {
            return value;
        }
    }

    private static final class PidTunable {
        PIDConstants get() {
            return new PIDConstants(6.0, 0.0, 0.2);
        }
    }

    @Test
    void methodReferencesPickTheirOverload() {
        Tunable kp = new Tunable(6.0);
        Tunable tolerance = new Tunable(0.08);
        PidTunable pid = new PidTunable();

        TempoConfig numbers = robot().withPID(kp::get, kp::get);
        assertEquals(new FollowerGains(6.0, 0.0, 0.0, 6.0, 0.0, 0.0), numbers.gains());
        assertTrue(LiveConfig.isLive(numbers));

        TempoConfig constants = robot().withTunablePID(pid::get, pid::get);
        assertEquals(new FollowerGains(6.0, 0.0, 0.2, 6.0, 0.0, 0.2), constants.gains());
        assertTrue(LiveConfig.isLive(constants));

        TempoConfig tolerances = robot().withTolerance(tolerance::get, tolerance::get);
        assertEquals(0.08, tolerances.defaultTranslationToleranceM());
        assertEquals(0.08, tolerances.defaultRotationToleranceRad());

        assertEquals(0.2, robot().withObstacleMargin(new Tunable(0.2)::get).obstacleMarginM());

        TempoConfig limits = robot().withLimits(new LimitsConfigs()
            .maxVelocity(new Tunable(3.0)::get)
            .maxAcceleration(new Tunable(4.0)::get)
            .maxCentripetal(new Tunable(4.0)::get)
            .maxAngularVelocity(new Tunable(5.0)::get)
            .maxAngularAcceleration(new Tunable(11.0)::get));
        assertEquals(3.0, limits.constraints().maxVelocityMps());
        assertEquals(4.0, limits.constraints().maxAccelerationMps2());
        assertEquals(4.0, limits.constraints().maxCentripetalMps2());
        assertEquals(5.0, limits.maxAngularVelocityRadps());
        assertEquals(11.0, limits.maxAngularAccelerationRadps2());
        assertTrue(LiveConfig.isLive(limits));
    }

    @Test
    void genericTunablesPickTheirOverload() {
        TunableValue<PIDConstants> translation = new TunableValue<>(new PIDConstants(4.0));
        TunableValue<PIDConstants> rotation = new TunableValue<>(new PIDConstants(3.0));
        TunableValue<Double> margin = new TunableValue<>(0.15);
        TunableValue<Double> speed = new TunableValue<>(2.5);
        TempoConfig config = robot().withTunablePID(translation::get, rotation::get)
            .withObstacleMargin(margin::get)
            .withLimits(new LimitsConfigs().maxVelocity(speed::get));
        assertEquals(4.0, config.gains().kpXy());
        assertEquals(3.0, config.gains().kpTheta());
        assertEquals(0.15, config.obstacleMarginM());
        assertEquals(2.5, config.constraints().maxVelocityMps());
    }

    @Test
    void lambdasPickTheirOverload() {
        double[] kp = {6.0};
        TempoConfig numbers = robot().withPID(() -> kp[0], () -> kp[0] + 1);
        assertEquals(6.0, numbers.gains().kpXy());
        assertEquals(7.0, numbers.gains().kpTheta());
        TempoConfig constants = robot().withTunablePID(
            () -> new PIDConstants(kp[0], 0.0, 0.1), () -> new PIDConstants(kp[0] + 2));
        assertEquals(0.1, constants.gains().kdXy());
        assertEquals(8.0, constants.gains().kpTheta());
        assertEquals(0.09, robot().withTolerance(() -> 0.09, () -> 0.1)
            .defaultTranslationToleranceM());
        assertEquals(0.25, robot().withObstacleMargin(() -> 0.25).obstacleMarginM());
        assertEquals(2.0, robot().withLimits(new LimitsConfigs()
            .maxVelocity(() -> 2.0)).constraints().maxVelocityMps());
    }

    /** a real WPILib entry answering {@code value}, with no NetworkTables instance behind it. */
    private static DoubleEntry doubleEntry(double value) {
        return (DoubleEntry) java.lang.reflect.Proxy.newProxyInstance(
            DoubleEntry.class.getClassLoader(), new Class<?>[] {DoubleEntry.class},
            (proxy, method, args) -> {
                if (method.getName().equals("get") && (args == null || args.length == 0)) {
                    return value;
                }
                throw new UnsupportedOperationException(method.getName());
            });
    }

    @Test
    void anOverloadedEntryGetASingleGetAndALambdaEachCompileForLiveGains() {
        DoubleEntry translationEntry = doubleEntry(6.0);
        DoubleEntry rotationEntry = doubleEntry(4.0);
        TempoConfig entries = robot().withPID(translationEntry::get, rotationEntry::get);
        assertEquals(new FollowerGains(6.0, 0.0, 0.0, 4.0, 0.0, 0.0), entries.gains());
        assertTrue(LiveConfig.isLive(entries));

        Tunable single = new Tunable(5.0);
        TempoConfig singles = robot().withPID(single::get, single::get);
        assertEquals(new FollowerGains(5.0, 0.0, 0.0, 5.0, 0.0, 0.0), singles.gains());
        assertTrue(LiveConfig.isLive(singles));

        TempoConfig lambdas = robot().withPID(() -> 3.0, () -> 2.0);
        assertEquals(new FollowerGains(3.0, 0.0, 0.0, 2.0, 0.0, 0.0), lambdas.gains());
        assertTrue(LiveConfig.isLive(lambdas));

        TempoConfig pid = robot().withTunablePID(
            () -> new PIDConstants(3.0, 0.1, 0.2), () -> new PIDConstants(2.0, 0.0, 0.3));
        assertEquals(new FollowerGains(3.0, 0.1, 0.2, 2.0, 0.0, 0.3), pid.gains());
        assertTrue(LiveConfig.isLive(pid));
    }

    @Test
    void plainNumbersPickTheirOverload() {
        assertEquals(8.0, robot().withPID(8, 6).gains().kpXy());
        assertEquals(60.0, robot().withMass(60).robotMassKg());
        Translation2d frontLeft = robot().withBumpers(new BumperConfigs()).withFrame(0.7, 0.8)
            .footprint().vertices().get(1);
        assertArrayEquals(new double[] {0.8, 0.7},
            new double[] {frontLeft.getX() * 2, frontLeft.getY() * 2}, 1e-12);
        LimitsConfigs limits = new LimitsConfigs().maxVelocity(4).maxAngularVelocity(9);
        TempoConfig limited = robot().withLimits(limits);
        assertEquals(4.0, limited.constraints().maxVelocityMps());
        assertEquals(9.0, limited.maxAngularVelocityRadps());
    }
}
