import { describe, expect, it } from "vitest";
import { DEFAULT_ROBOT, migrateRobot, type RobotConfig } from "../robotStore";
import { robotSetupCode } from "./robotSetupCode";
import { pathLimitsForCode } from "../defaultLimits";
import { quantizeDocument } from "../../../units/documentPrecision";

const robot = (): RobotConfig => structuredClone(DEFAULT_ROBOT);
const calculated = { maxV: 0, maxA: 0, maxC: 0, autoPathLimits: true };

/** the fully tuned robot of the config reference. */
function tuned(): RobotConfig {
  const config = robot();
  config.swervePreset = { label: "SDS MK5n", ratio: "R2" };
  config.wheelTread = "spikeGrip";
  config.autoCof = false;
  config.cof = "1.45";
  config.slip = "80";
  config.supplyCurrentLimit = "60";
  config.driveSpeedAt12V = "4.62 m/s";
  config.mass = "56.7 kg";
  config.drivetrain = { width: "0.711 m", length: "0.711 m" };
  config.modules = config.modules.map((module) => ({ ...module, gearing: "6.03", wheel: "0.0495 m" }));
  config.bumper = { ...config.bumper, front: "0.089 m", back: "0.083 m", left: "0.083 m", right: "0.083 m", style: "round", radius: "0.025 m" };
  config.obstacleMarginM = 0.06;
  config.maxAngularVelocityRadS = 0;
  config.tuning = {
    measured: { maxVelocity: 4.6, maxDeceleration: 10, maxAngularVelocity: 9.5, maxAngularAcceleration: 30,
      acceleration: [{ speed: 1, acceleration: 8.1 }, { speed: 2.2, acceleration: 5.9 }, { speed: 3.3, acceleration: 4.1 }],
      turning: [{ speed: 0.6, rate: 9.1, acceleration: 34 }, { speed: 1.9, rate: 5.7, acceleration: 17 }], lag: 0.04, steeringLag: 0.03 },
    pid: { translation: { p: 9, i: 0, d: 0.1 }, rotation: { p: 7, i: 0, d: 0.05 } },
    toleranceM: 0.03, toleranceRad: 2 * Math.PI / 180,
    replanning: { drift: 0.25, rate: 20, blend: 0.2, openingFirst: true },
    terrain: { defaultCap: 2.5, caps: [{ id: "bumpLeft", mps: 2 }] },
    gamePack: "rebuilt-2026",
  };
  return config;
}
const tunedLimits = { maxV: 4.5, maxA: 8.5, maxC: 7 };

describe("the generated config constant", () => {
  it("writes a default robot as the short Java chain", () => {
    expect(robotSetupCode(robot(), "java", "2026", pathLimitsForCode(calculated, robot())).config).toBe(`public static final TempoConfig CONFIG = new TempoConfig()
    .withModule(SDS.MK4i(L3, DCMotor.getKrakenX60Foc(1), 60))
    .withModuleOffsets(
        new Translation2d(0.279, 0.279),
        new Translation2d(0.279, -0.279),
        new Translation2d(-0.279, 0.279),
        new Translation2d(-0.279, -0.279))
    .withMass(54)
    .withFrame(0.66, 0.66)
    .withBumpers(new BumperConfigs().thickness(0.083));`);
  });

  it("writes a default robot as the short Python chain", () => {
    expect(robotSetupCode(robot(), "python", "2026", pathLimitsForCode(calculated, robot())).config).toBe(`CONFIG = (TempoConfig()
    .with_module(SwerveModules.SDS.MK4i(SwerveModules.SdsMk4iGear.L3, DCMotor.krakenX60FOC(1), 60))
    .with_module_offsets((0.279, 0.279), (0.279, -0.279), (-0.279, 0.279), (-0.279, -0.279))
    .with_mass(54)
    .with_frame(0.66, 0.66)
    .with_bumpers(BumperConfigs().thickness(0.083)))`);
  });

  it("writes a default robot as the short C++ chain", () => {
    expect(robotSetupCode(robot(), "cpp", "2026", pathLimitsForCode(calculated, robot())).config).toBe(`inline const tempo::TempoConfig kConfig = tempo::TempoConfig{}
    .with_module(tempo::SwerveModules::SDS::MK4i(
        tempo::SwerveModules::SdsMk4iGear::L3, tempo::DcMotor::kraken_x60_foc(), 60.0))
    .with_module_offsets({{0.279, 0.279}, {0.279, -0.279}, {-0.279, 0.279}, {-0.279, -0.279}})
    .with_mass(54)
    .with_frame(0.66, 0.66)
    .with_bumpers(tempo::BumperConfigs{}.thickness(0.083));`);
  });

  it("writes a fully tuned robot in Java", () => {
    const code = robotSetupCode(tuned(), "java", "2026", tunedLimits).config;
    expect(code.replace(/\.withModuleOffsets\([\s\S]*?\)\)\n/, ".withModuleOffsets(getModuleTranslations())\n")).toBe(`public static final TempoConfig CONFIG = new TempoConfig()
    .withModule(SDS.MK5n(R2, DCMotor.getKrakenX60Foc(1), 80, 60)
        .wheelRadius(0.0495).cof(1.45).topSpeed(4.62))
    .withModuleOffsets(getModuleTranslations())
    .withMass(56.7)
    .withFrame(0.711, 0.711)
    .withBumpers(new BumperConfigs()
        .thickness(0.083).frontThickness(0.089)
        .roundCorners(0.025))
    .withLimits(new LimitsConfigs().maxVelocity(4.5).maxAcceleration(8.5).maxCentripetal(7))
    .withMeasured(new MeasuredConfigs()
        .maxVelocity(4.6).maxDeceleration(10).maxAngularVelocity(9.5).maxAngularAcceleration(30)
        .accelerationAt(1.0, 8.1).accelerationAt(2.2, 5.9).accelerationAt(3.3, 4.1)
        .turningAt(0.6, 9.1, 34).turningAt(1.9, 5.7, 17)
        .lag(0.04).steeringLag(0.03))
    .withPID(new PIDConstants(9, 0, 0.1), new PIDConstants(7, 0, 0.05))
    .withTolerance(0.03, Degrees.of(2))
    .withObstacleMargin(0.06)
    .withReplanning(new ReplanningConfigs().drift(0.25).rate(20).blend(0.2).openingFirst(true))
    .withTerrain(new TerrainConfigs().defaultCap(2.5).cap("bumpLeft", 2.0))
    .withGamePack(GamePacks.REBUILT_2026);`);
  });

  it("writes a fully tuned robot in Python", () => {
    const code = robotSetupCode(tuned(), "python", "2026", tunedLimits).config;
    expect(code.replace(/\.with_module_offsets\(.*\)\n/, ".with_module_offsets(*MODULE_TRANSLATIONS)\n")).toBe(`CONFIG = (TempoConfig()
    .with_module(SwerveModules.SDS.MK5n(SwerveModules.SdsMk5Gear.R2, DCMotor.krakenX60FOC(1), 80, 60)
        .wheel_radius(0.0495).cof(1.45).top_speed(4.62))
    .with_module_offsets(*MODULE_TRANSLATIONS)
    .with_mass(56.7)
    .with_frame(0.711, 0.711)
    .with_bumpers(BumperConfigs()
        .thickness(0.083).front_thickness(0.089)
        .round_corners(0.025))
    .with_limits(LimitsConfigs().max_velocity(4.5).max_acceleration(8.5).max_centripetal(7))
    .with_measured(MeasuredConfigs()
        .max_velocity(4.6).max_deceleration(10).max_angular_velocity(9.5).max_angular_acceleration(30)
        .acceleration_at(1.0, 8.1).acceleration_at(2.2, 5.9).acceleration_at(3.3, 4.1)
        .turning_at(0.6, 9.1, 34).turning_at(1.9, 5.7, 17)
        .lag(0.04).steering_lag(0.03))
    .with_pid(PIDConstants(9, 0, 0.1), PIDConstants(7, 0, 0.05))
    .with_tolerance(0.03, math.radians(2))
    .with_obstacle_margin(0.06)
    .with_replanning(ReplanningConfigs().drift(0.25).rate(20).blend(0.2).opening_first(True))
    .with_terrain(TerrainConfigs().default_cap(2.5).cap("bumpLeft", 2.0))
    .with_game_pack(GamePacks.REBUILT_2026))`);
  });

  it("writes a fully tuned robot in C++", () => {
    const code = robotSetupCode(tuned(), "cpp", "2026", tunedLimits).config;
    expect(code.replace(/\.with_module_offsets\(.*\)\n/, ".with_module_offsets(kModuleOffsets)\n")).toBe(`inline const tempo::TempoConfig kConfig = tempo::TempoConfig{}
    .with_module(tempo::SwerveModules::SDS::MK5n(
            tempo::SwerveModules::SdsMk5Gear::R2, tempo::DcMotor::kraken_x60_foc(), 80.0, 60.0)
        .wheel_radius(0.0495).cof(1.45).top_speed(4.62))
    .with_module_offsets(kModuleOffsets)
    .with_mass(56.7)
    .with_frame(0.711, 0.711)
    .with_bumpers(tempo::BumperConfigs{}
        .thickness(0.083).front_thickness(0.089)
        .round_corners(0.025))
    .with_limits(tempo::LimitsConfigs{}.max_velocity(4.5).max_acceleration(8.5).max_centripetal(7))
    .with_measured(tempo::MeasuredConfigs{}
        .max_velocity(4.6).max_deceleration(10).max_angular_velocity(9.5).max_angular_acceleration(30)
        .acceleration_at(1.0, 8.1).acceleration_at(2.2, 5.9).acceleration_at(3.3, 4.1)
        .turning_at(0.6, 9.1, 34).turning_at(1.9, 5.7, 17)
        .lag(0.04).steering_lag(0.03))
    .with_pid(tempo::PidConstants{9, 0, 0.1}, tempo::PidConstants{7, 0, 0.05})
    .with_tolerance(0.03, 2.0 * std::numbers::pi / 180.0)
    .with_obstacle_margin(0.06)
    .with_replanning(tempo::ReplanningConfigs{}.drift(0.25).rate(20).blend(0.2).opening_first(true))
    .with_terrain(tempo::TerrainConfigs{}.default_cap(2.5).cap("bumpLeft", 2.0))
    .with_game_pack(tempo::GamePacks::kRebuilt2026);`);
  });

  it("leaves the stock wheel radius out and keeps a real override to a tenth of a millimeter", () => {
    expect(robotSetupCode(robot(), "java", "2026").config).not.toMatch(/wheelRadius/);
    const { wheelPlaces: _places, ...earlier } = robot();
    const saved = migrateRobot({ ...earlier, modules: earlier.modules.map((module) => ({ ...module, wheel: "0.051 m" })) });
    expect(robotSetupCode(saved, "java", "2026").config).not.toMatch(/wheelRadius/);
    // a record from this version keeps a radius of exactly 0.051 m, and an older one any other radius.
    const stated = migrateRobot({ ...robot(), modules: robot().modules.map((module) => ({ ...module, wheel: "0.051 m" })) });
    expect(robotSetupCode(stated, "java", "2026").config).toContain(".wheelRadius(0.051)");
    const measured = migrateRobot({ ...earlier, modules: earlier.modules.map((module) => ({ ...module, wheel: "0.0506 m" })) });
    expect(robotSetupCode(measured, "java", "2026").config).toContain(".wheelRadius(0.0506)");
    const worn = quantizeDocument({ ...robot(), modules: robot().modules.map((module) => ({ ...module, wheel: "0.0495 m" })) });
    expect(robotSetupCode(worn, "java", "2026").config).toContain(".wheelRadius(0.0495)");
  });

  it("writes only the limits the team set", () => {
    const config = robot();
    expect(robotSetupCode(config, "java", "2026", pathLimitsForCode({ maxV: 3.5, maxA: 4, maxC: 5, autoPathLimits: { maxV: false, maxA: true, maxC: true } }, config)).config)
      .toContain(".withLimits(new LimitsConfigs().maxVelocity(3.5))");
    expect(robotSetupCode({ ...config, maxAngularVelocityRadS: 6, autoAngularLimits: { velocity: false, acceleration: true } }, "java", "2026",
      pathLimitsForCode(calculated, config)).config).toContain(".withLimits(new LimitsConfigs().maxAngularVelocity(6))");
  });
});
