import { describe, expect, it } from "vitest";
import { DEFAULT_ROBOT, type RobotConfig } from "../robot/robotStore";
import { importedPathLimits, pathLimitsForCode, type DefaultPathLimits } from "../robot/defaultLimits";
import { robotSetupCode } from "../robot/code/robotSetupCode";
import type { Placement } from "../robotCode/where";
import { setupFileSource } from "../robotCode/projectFiles";
import { parseLengthInput, parseMass } from "../../units/measurements";
import { discoverRobotConfig, type DiscoveredRobotConfig } from "./configSource";

type Language = "java" | "python" | "cpp";
const place: Placement = { file: "TempoSetup", path: "TempoSetup", spot: "file", className: "TempoSetup", packageName: "frc.robot" };
const base: DefaultPathLimits = { maxV: 4, maxA: 3, maxC: 5, autoPathLimits: true };
const robot = (): RobotConfig => structuredClone(DEFAULT_ROBOT);

/** a team's config with every setting that has a unit written in one. */
const JAVA = `public static final TempoConfig CONFIG = new TempoConfig()
    .withModule(SDS.MK5n(R2, DCMotor.getKrakenX60Foc(1), Amps.of(80), Amps.of(60)).wheelRadius(Inches.of(1.95)).topSpeed(FeetPerSecond.of(15.5)))
    .withModuleOffsets(new Translation2d(Inches.of(11), Inches.of(11)), new Translation2d(Inches.of(11), Inches.of(-11)), new Translation2d(Inches.of(-11), Inches.of(11)), new Translation2d(Inches.of(-11), Inches.of(-11)))
    .withMass(Pounds.of(121))
    .withFrame(Inches.of(28), Inches.of(26))
    .withBumpers(new BumperConfigs().thickness(Inches.of(3.25)).frontThickness(Inches.of(3.5)).roundCorners(Inches.of(1)))
    .withLimits(new LimitsConfigs().maxVelocity(FeetPerSecond.of(14)).maxAcceleration(FeetPerSecondPerSecond.of(25)).maxAngularVelocity(DegreesPerSecond.of(540)))
    .withMeasured(new MeasuredConfigs().maxVelocity(FeetPerSecond.of(15)).lag(Milliseconds.of(40)).accelerationAt(FeetPerSecond.of(3), FeetPerSecondPerSecond.of(25)))
    .withTolerance(Inches.of(1), Degrees.of(2))
    .withLag(Milliseconds.of(20))
    .withObstacleMargin(Inches.of(3))
    .withReplanning(new ReplanningConfigs().drift(Centimeters.of(30)).rate(Hertz.of(20)).blend(Milliseconds.of(200)))
    .withTerrain(new TerrainConfigs().defaultCap(FeetPerSecond.of(8)).cap("bumpLeft", FeetPerSecond.of(6)));
`;
const PYTHON = `CONFIG = (TempoConfig()
    .with_module(SwerveModules.SDS.MK5n(SwerveModules.SdsMk5Gear.R2, DCMotor.krakenX60FOC(1), 80, 60).wheel_radius(units.inchesToMeters(1.95)).top_speed(units.feetToMeters(15.5)))
    .with_module_offsets((units.inchesToMeters(11), units.inchesToMeters(11)), (units.inchesToMeters(11), -units.inchesToMeters(11)), (-units.inchesToMeters(11), units.inchesToMeters(11)), (-units.inchesToMeters(11), -units.inchesToMeters(11)))
    .with_mass(units.lbsToKilograms(121))
    .with_frame(units.inchesToMeters(28), units.inchesToMeters(26))
    .with_bumpers(BumperConfigs().thickness(units.inchesToMeters(3.25)).front_thickness(units.inchesToMeters(3.5)).round_corners(units.inchesToMeters(1)))
    .with_limits(LimitsConfigs().max_velocity(units.feetToMeters(14)).max_acceleration(units.feetToMeters(25)).max_angular_velocity(units.degreesToRadians(540)))
    .with_measured(MeasuredConfigs().max_velocity(units.feetToMeters(15)).lag(units.millisecondsToSeconds(40)).acceleration_at(units.feetToMeters(3), units.feetToMeters(25)))
    .with_tolerance(units.inchesToMeters(1), units.degreesToRadians(2))
    .with_lag(units.millisecondsToSeconds(20))
    .with_obstacle_margin(units.inchesToMeters(3))
    .with_replanning(ReplanningConfigs().drift(units.inchesToMeters(12)).rate(20).blend(units.millisecondsToSeconds(200)))
    .with_terrain(TerrainConfigs().default_cap(units.feetToMeters(8)).cap("bumpLeft", units.feetToMeters(6))))
`;
const CPP = `inline const tempo::TempoConfig kConfig = tempo::TempoConfig{}
    .with_module(tempo::SwerveModules::SDS::MK5n(tempo::SwerveModules::SdsMk5Gear::R2, tempo::DcMotor::kraken_x60_foc(), 80_A, 60_A).wheel_radius(1.95_in).top_speed(15.5_fps))
    .with_module_offsets(frc::Translation2d{11_in, 11_in}, frc::Translation2d{11_in, -11_in}, frc::Translation2d{-11_in, 11_in}, frc::Translation2d{-11_in, -11_in})
    .with_mass(121_lb)
    .with_frame(28_in, 26_in)
    .with_bumpers(tempo::BumperConfigs{}.thickness(3.25_in).front_thickness(3.5_in).round_corners(1_in))
    .with_limits(tempo::LimitsConfigs{}.max_velocity(14_fps).max_acceleration(25_fps_sq).max_angular_velocity(540_deg_per_s))
    .with_measured(tempo::MeasuredConfigs{}.max_velocity(15_fps).lag(40_ms).acceleration_at(3_fps, 25_fps_sq))
    .with_tolerance(1_in, 2_deg)
    .with_lag(20_ms)
    .with_obstacle_margin(3_in)
    .with_replanning(tempo::ReplanningConfigs{}.drift(30_cm).rate(20_Hz).blend(200_ms))
    .with_terrain(tempo::TerrainConfigs{}.default_cap(8_fps).cap("bumpLeft", 6_fps));
`;
const SOURCES: Record<Language, string> = { java: JAVA, python: PYTHON, cpp: CPP };

/** every value of the team's file, as written. */
const VALUES: Record<Language, RegExp> = {
  java: /(?:Amps|Inches|FeetPerSecond|FeetPerSecondPerSecond|Pounds|DegreesPerSecond|Milliseconds|Degrees|Centimeters|Hertz)\.of\(-?[\d.]+\)/g,
  python: /-?units\.\w+\([\d.]+\)/g,
  cpp: /-?[\d.]+_(?:A|in|fps_sq|fps|lb|deg_per_s|deg|ms|cm|Hz)\b/g,
};

interface Edit {
  name: string;
  /** the value's text before and after, in each language. */
  from: Record<Language, string>;
  to: Record<Language, string>;
  apply: (config: RobotConfig, limits: DefaultPathLimits) => [RobotConfig, DefaultPathLimits];
  check: (config: RobotConfig, limits: DefaultPathLimits) => number;
  expected: number;
}
const tune = (config: RobotConfig, patch: NonNullable<RobotConfig["tuning"]>): RobotConfig => ({ ...config, tuning: { ...config.tuning, ...patch } });
const EDITS: Edit[] = [
  { name: "mass", from: { java: "Pounds.of(121)", python: "units.lbsToKilograms(121)", cpp: "121_lb" }, to: { java: "Pounds.of(125)", python: "units.lbsToKilograms(125)", cpp: "125_lb" },
    apply: (c, l) => [{ ...c, mass: "125 lb" }, l], check: (c) => parseMass(c.mass), expected: 56.699 },
  { name: "mass in kilograms", from: { java: "Pounds.of(121)", python: "units.lbsToKilograms(121)", cpp: "121_lb" }, to: { java: "Pounds.of(132.277)", python: "units.lbsToKilograms(132.277)", cpp: "132.277_lb" },
    apply: (c, l) => [{ ...c, mass: "60 kg" }, l], check: (c) => parseMass(c.mass), expected: 60 },
  { name: "frame width, one of two values", from: { java: "Inches.of(28)", python: "units.inchesToMeters(28)", cpp: "28_in" }, to: { java: "Inches.of(30)", python: "units.inchesToMeters(30)", cpp: "30_in" },
    apply: (c, l) => [{ ...c, drivetrain: { ...c.drivetrain, width: "30 in" } }, l], check: (c) => parseLengthInput(c.drivetrain.width, "m")!, expected: 0.762 },
  { name: "wheel radius", from: { java: "Inches.of(1.95)", python: "units.inchesToMeters(1.95)", cpp: "1.95_in" }, to: { java: "Inches.of(2.05)", python: "units.inchesToMeters(2.05)", cpp: "2.05_in" },
    apply: (c, l) => [{ ...c, modules: c.modules.map((m) => ({ ...m, wheel: "2.05 in" })) }, l], check: (c) => parseLengthInput(c.modules[0].wheel, "m")!, expected: 0.0521 },
  { name: "a bumper side", from: { java: "Inches.of(3.5)", python: "units.inchesToMeters(3.5)", cpp: "3.5_in" }, to: { java: "Inches.of(4)", python: "units.inchesToMeters(4)", cpp: "4_in" },
    apply: (c, l) => [{ ...c, bumper: { ...c.bumper, front: "4 in" } }, l], check: (c) => parseLengthInput(c.bumper.front, "m")!, expected: 0.102 },
  { name: "a path limit", from: { java: "FeetPerSecond.of(14)", python: "units.feetToMeters(14)", cpp: "14_fps" }, to: { java: "FeetPerSecond.of(13)", python: "units.feetToMeters(13)", cpp: "13_fps" },
    apply: (c, l) => [c, { ...l, maxV: 3.962 }], check: (_c, l) => l.maxV, expected: 3.962 },
  { name: "lag", from: { java: "Milliseconds.of(20)", python: "units.millisecondsToSeconds(20)", cpp: "20_ms" }, to: { java: "Milliseconds.of(25)", python: "units.millisecondsToSeconds(25)", cpp: "25_ms" },
    apply: (c, l) => [tune(c, { lagS: 0.025 }), l], check: (c) => c.tuning!.lagS!, expected: 0.025 },
  { name: "heading tolerance, one of two values", from: { java: "Degrees.of(2)", python: "units.degreesToRadians(2)", cpp: "2_deg" }, to: { java: "Degrees.of(3)", python: "units.degreesToRadians(3)", cpp: "3_deg" },
    apply: (c, l) => [tune(c, { toleranceRad: 3 * Math.PI / 180 }), l], check: (c) => c.tuning!.toleranceRad!, expected: 3 * Math.PI / 180 },
  { name: "obstacle margin", from: { java: "Inches.of(3))", python: "units.inchesToMeters(3))", cpp: "3_in)" }, to: { java: "Inches.of(4))", python: "units.inchesToMeters(4))", cpp: "4_in)" },
    apply: (c, l) => [{ ...c, obstacleMarginM: 0.102 }, l], check: (c) => c.obstacleMarginM!, expected: 0.102 },
  { name: "a terrain cap", from: { java: "FeetPerSecond.of(6)", python: "units.feetToMeters(6)", cpp: "6_fps" }, to: { java: "FeetPerSecond.of(5)", python: "units.feetToMeters(5)", cpp: "5_fps" },
    apply: (c, l) => [tune(c, { terrain: { ...c.tuning!.terrain, caps: [{ id: "bumpLeft", mps: 1.524 }] } }), l], check: (c) => c.tuning!.terrain!.caps![0].mps, expected: 1.524 },
];

const file = (config: RobotConfig, language: Language, limits: DefaultPathLimits) => setupFileSource(config, language, "2026", place, pathLimitsForCode(limits, config)).text;
const adopted = (found: DiscoveredRobotConfig, limits: DefaultPathLimits) => importedPathLimits(found.defaults, limits, found.config, found.heldLimits);
const count = (text: string, part: string) => text.split(part).length - 1;

describe.each(["java", "python", "cpp"] as const)("a %s config written in the team's units", (language) => {
  const start = () => {
    const found = discoverRobotConfig(SOURCES[language], language, robot())!;
    return { found, limits: adopted(found, base) };
  };

  it("reads every value and writes the file back the same", () => {
    const { found, limits } = start();
    expect(found.config.keptCode).toBeUndefined();
    const written = file(found.config, language, limits);
    for (const value of SOURCES[language].match(VALUES[language])!) expect(written, value).toContain(value);
  });

  it.each(EDITS)("changes only $name through edit, save and edit", (edit) => {
    const { found, limits } = start();
    const [config, nextLimits] = edit.apply(found.config, limits);
    const written = file(config, language, nextLimits);
    expect(written).toContain(edit.to[language]);
    // every other value of the team's file is still there, byte for byte.
    const before = SOURCES[language].match(VALUES[language])!;
    for (const value of new Set(before)) {
      const expected = count(SOURCES[language], value) - (value === edit.from[language].replace(/\)$/, "") || value === edit.from[language] ? 1 : 0);
      expect(count(written, value), `${edit.name}: ${value}`).toBeGreaterThanOrEqual(expected);
    }
    // the file reads back as what the GUI holds, and a second edit keeps it.
    const again = discoverRobotConfig(written, language, config)!;
    expect(again.config.keptCode).toBeUndefined();
    const readLimits = adopted(again, nextLimits);
    expect(edit.check(again.config, readLimits)).toBeCloseTo(edit.expected, 3);
    const third = file({ ...again.config, slip: "75" }, language, readLimits);
    expect(third).toContain(edit.to[language]);
  });
});

describe("C++ positions in unit literals", () => {
  it("stay in the team's Translation2d when one moves", () => {
    const found = discoverRobotConfig(CPP, "cpp", robot())!;
    const limits = adopted(found, base);
    const modules = found.config.modules.map((module) => module.id === "FR" ? { ...module, y: "-12 in" } : module);
    const written = file({ ...found.config, modules }, "cpp", limits);
    expect(written).toContain("frc::Translation2d{11_in, -12_in}");
    expect(written).toContain("frc::Translation2d{-11_in, -11_in}");
    expect(written).not.toContain("{{");
  });

  it("stay in braces when written as plain numbers", () => {
    const found = discoverRobotConfig(file(robot(), "cpp", base), "cpp", robot())!;
    const modules = found.config.modules.map((module) => module.id === "FR" ? { ...module, y: "-0.3 m" } : module);
    expect(file({ ...found.config, modules }, "cpp", base)).toContain("{{0.279, 0.279}, {0.279, -0.3}, {-0.279, 0.279}, {-0.279, -0.279}}");
  });
});

describe("a Python config on each RobotPy", () => {
  const code = (config: RobotConfig, year: "2026" | "2027", limits: DefaultPathLimits) => robotSetupCode(config, "python", year, pathLimitsForCode(limits, config), { respell: true }).config;
  const snake = PYTHON.replace(/units\.(\w+)\(/g, (_m, name: string) => `units.${name.replace(/[A-Z]/g, (letter) => `_${letter.toLowerCase()}`)}(`);

  it("reads the 2027 spelling as the same values", () => {
    const camel = discoverRobotConfig(PYTHON, "python", robot())!, snaked = discoverRobotConfig(snake, "python", robot())!;
    expect(snaked.config.keptCode).toBeUndefined();
    expect(snaked.config.mass).toBe(camel.config.mass);
    expect(snaked.config.drivetrain).toEqual(camel.config.drivetrain);
    expect(snaked.config.tuning).toEqual(camel.config.tuning);
    expect(snaked.defaults).toEqual(camel.defaults);
  });

  it.each([["inchesToMeters", "lbsToKilograms"], ["inches_to_meters", "lbs_to_kilograms"]])("reads converters imported by name: %s", (inches, pounds) => {
    const text = `from wpimath.units import ${inches}, ${pounds}\n${file(robot(), "python", base)
      .replace(".with_mass(54)", `.with_mass(${pounds}(121))`).replace(".with_frame(0.66, 0.66)", `.with_frame(${inches}(28), ${inches}(26))`)}`;
    const found = discoverRobotConfig(text, "python", robot())!;
    expect(found.config.keptCode).toBeUndefined();
    expect(parseMass(found.config.mass)).toBeCloseTo(54.885, 3);
    const written = file({ ...found.config, mass: "125 lb" }, "python", base);
    // with no change of year recorded, the names stay as the file spells them.
    expect(written).toContain(`.with_mass(${pounds}(125))`);
    expect(written).toContain(`.with_frame(${inches}(28), ${inches}(26))`);
    expect(written).toContain(`from wpimath.units import ${inches}, ${pounds}`);
  });

  it("writes the file in the spelling of each year", () => {
    const found = discoverRobotConfig(`from wpimath import units\n${snake}`, "python", robot())!;
    const limits = adopted(found, base);
    const edited = { ...found.config, mass: "125 lb" };
    const on2027 = code(edited, "2027", limits), on2026 = code(edited, "2026", limits);
    expect(on2027).toContain("units.lbs_to_kilograms(125)");
    expect(on2026).toContain("units.lbsToKilograms(125)");
    expect(on2027).toContain("units.inches_to_meters(28)");
    expect(on2026).toContain("units.inchesToMeters(28)");
  });
});
