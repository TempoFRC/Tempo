import { describe, expect, it } from "vitest";
import { DEFAULT_ROBOT, type RobotConfig } from "../robot/robotStore";
import { robotSetupCode } from "../robot/code/robotSetupCode";
import { SWERVE_PRESETS } from "../robot/swervePresets";
import { WHEEL_TREADS } from "../robot/wheelTreads";
import { bindRobotConstant } from "../robot/constantBindings";
import { importedPathLimits, pathLimitsForCode } from "../robot/defaultLimits";
import type { RobotPathLimits } from "../robot/code/robotCodegen";
import { discoverRobotConfig, evaluateConfigNumber, type DiscoveredRobotConfig } from "./configSource";
import { drivetrainPlanInputs } from "../robot/mecanum";
import { parseLen } from "../../units/measurements";
import type { Placement } from "../robotCode/where";
import { setupFileSource } from "../robotCode/projectFiles";
import { catalogConstantsFile, mergeCatalogs, sourceConstantScope } from "../robot/constantStore";

const cfg = (): RobotConfig => structuredClone(DEFAULT_ROBOT);
const defaults = { maxV: 3, maxA: 4, maxC: 5 };
/** a whole setup file that declares TempoSetup in frc.robot. */
const setupFile: Placement = { file: "TempoSetup", path: "TempoSetup", spot: "file", className: "TempoSetup", packageName: "frc.robot" };

/** the setup file Tempo writes for a config. */
function dialectSource(config: RobotConfig, language: "java" | "python" | "cpp"): string {
  return setupFileSource(config, language, "2026", setupFile, defaults).text;
}
const source = (config = cfg()) => dialectSource(config, "java");
const generatedConfig = (config: RobotConfig, language: "java" | "python" | "cpp", limits: RobotPathLimits | undefined = defaults) =>
  robotSetupCode(config, language, "2026", limits).config;
/** the limits a read config writes back: those it states, the rest calculated. */
const readLimits = (found: DiscoveredRobotConfig) =>
  pathLimitsForCode(importedPathLimits(found.defaults, { ...defaults, autoPathLimits: true }, found.config), found.config);
/** the lines of a language's chain the reader kept as written. */
const keptLines = (found: DiscoveredRobotConfig, language: "java" | "python" | "cpp" = "java") =>
  found.config.keptCode?.[language]?.calls.map((call) => call.text) ?? [];

describe("existing robot configuration discovery", () => {
  it.each(["java", "python", "cpp"] as const)("adopts settings from the %s setup file and owns only the config's lines", (language) => {
    const original = cfg();
    original.mass = "61.3 kg";
    original.bumper.front = "0.1 m";
    original.bumper.perCorner = true;
    original.bumper.corners.fl = "round";
    original.bumper.corners.br = "chamfer";
    const current = cfg();
    current.extensions = [{ id: "intake", name: "Intake", extension: { frontM: 1, backM: 0, leftM: 0, rightM: 0 } }];
    const text = dialectSource(original, language), result = discoverRobotConfig(text, language, current)!;
    expect(result.config.mass).toBe("61.3 kg");
    expect(result.defaults).toEqual(defaults);
    expect(result.config.extensions).toEqual(current.extensions);
    expect(result.config.bumper.front).toBe("0.1 m");
    expect(result.config.bumper.corners).toEqual(original.bumper.corners);
    expect(current.mass).toEqual(DEFAULT_ROBOT.mass);
    const owned = text.slice(result.range.start, result.range.end);
    expect(owned.split("\n").map((line) => line.trim()).join("\n").trim())
      .toBe(generatedConfig(original, language).split("\n").map((line) => line.trim()).join("\n"));
    const retained = text.slice(0, result.range.start) + text.slice(result.range.end);
    expect(retained).toContain(language === "java" ? "public final class TempoSetup {" : language === "python" ? "from tempo import (" : "namespace frc::robot::TempoSetup {");
    expect(retained).not.toMatch(/\bTempoConfig\s*[({]/);
    expect(generatedConfig(result.config, language, readLimits(result))).toBe(generatedConfig(original, language));
  });

  it("reads no drivetrain wiring: the setup file holds no call that configures Tempo", () => {
    for (const language of ["java", "python", "cpp"] as const) {
      expect(dialectSource(cfg(), language)).not.toMatch(/(?:Tempo\.|wpi::)configure\(|\bthis\s*(?:::|\)|->)|\bself\b/);
      expect(discoverRobotConfig(dialectSource(cfg(), language), language, cfg())).not.toBeNull();
    }
  });

  it.each(["java", "python", "cpp"] as const)("imports every available %s module and ratio", (language) => {
    for (const preset of SWERVE_PRESETS) {
      for (const ratio of preset.ratios) {
        const original = cfg();
        original.swervePreset = { label: preset.label, ratio: ratio.name };
        original.modules = original.modules.map((module) => ({ ...module, gearing: String(ratio.reduction), wheel: `${preset.wheelDiameterIn * 0.0254 / 2} m` }));
        const result = discoverRobotConfig(dialectSource(original, language), language, cfg())!;
        expect(result.config.swervePreset).toEqual(original.swervePreset);
        expect(generatedConfig(result.config, language, readLimits(result)))
          .toBe(generatedConfig(original, language, defaults));
      }
    }
  });

  it("keeps a gear or module the presets do not list exactly as written", () => {
    const original = cfg();
    original.swervePreset = { label: "SDS MK4i", ratio: "L3" };
    const text = source(original);
    expect(text).toContain("SDS.MK4i(L3,");
    const current = { ...cfg(), swervePreset: { label: "SDS MK4i", ratio: "L2" } }, snapshot = structuredClone(current);
    for (const [head, line] of [
      ["SDS.MK4i(L4,", ".withModule(SDS.MK4i(L4, DCMotor.getKrakenX60Foc(1), 60))"],
      ["TTB.ThriftySwerve4In(ThriftySwerve4InGear.T12_18,", ".withModule(TTB.ThriftySwerve4In(ThriftySwerve4InGear.T12_18, DCMotor.getKrakenX60Foc(1), 60))"],
    ]) {
      const result = discoverRobotConfig(text.replace("SDS.MK4i(L3,", head), "java", current)!;
      expect(keptLines(result)).toEqual([line]);
      expect(result.config.swervePreset).toEqual(current.swervePreset);
      expect(generatedConfig(result.config, "java", readLimits(result))).toContain(line);
      expect(current).toEqual(snapshot);
    }
  });

  it.each(["java", "python", "cpp"] as const)("reads every wheel tread back from the %s setup file, on raw hardware and on a preset", (language) => {
    for (const tread of WHEEL_TREADS) {
      for (const swervePreset of [null, { label: "SDS MK4i", ratio: "L3" }, { label: "REV MAXSwerve", ratio: SWERVE_PRESETS.find((preset) => preset.label === "REV MAXSwerve")!.ratios[0].name }]) {
        const original = { ...cfg(), swervePreset, wheelTread: tread.id, autoCof: true };
        const result = discoverRobotConfig(dialectSource(original, language), language, cfg())!;
        expect(result.config.swervePreset, `${tread.id} ${swervePreset?.label}`).toEqual(swervePreset);
        expect(result.config.wheelTread, `${tread.id} ${swervePreset?.label}`).toBe(tread.id);
        expect(generatedConfig(result.config, language)).toBe(generatedConfig(original, language));
      }
    }
  });

  it("preserves raw module hardware, tread coefficients, and measured speed", () => {
    const original = cfg();
    original.swervePreset = null;
    original.wheelTread = "spikeGrip";
    original.autoCof = true;
    original.driveSpeedAt12V = "5.2 m/s";
    const result = discoverRobotConfig(source(original), "java", cfg())!;
    expect(result.config.swervePreset).toBeNull();
    expect(result.config.wheelTread).toBe("spikeGrip");
    expect(result.config.driveSpeedAt12V).toBe("5.2 m/s");
    expect(generatedConfig(result.config, "java", defaults)).toBe(generatedConfig(original, "java", defaults));
  });

  it("imports differential gearboxes", () => {
    const original = cfg();
    original.drivetrainType = "differential";
    original.differential.left.count = 2;
    original.differential.right.count = 2;
    original.differential.right.motor = "NEO";
    const result = discoverRobotConfig(source(original), "java", cfg())!;
    expect(result.config.drivetrainType).toBe("differential");
    expect(result.config.differential.right.motor).toBe("NEO");
    expect(generatedConfig(result.config, "java", defaults)).toBe(generatedConfig(original, "java", defaults));
  });

  it("converts unit literals without treating policy speed as motor speed", () => {
    const text = source().replace(".withMass(54)", ".withMass(Pounds.of(120))");
    const result = discoverRobotConfig(text, "java", cfg())!;
    expect(result.config.mass).toBe("54.431 kg");
    expect(result.config.driveSpeedAt12V).toBe("");
    expect(result.defaults!.maxV).toBe(3);
  });

  it("resolves selected constant expressions without executing source", () => {
    const text = source().replace(".withMass(54)", ".withMass(Kilograms.of(DriveConstants.mass + 2 * (3 - 1)))")
      .replace(/\.withFrame\([^,]+,/, ".withFrame(Units.inchesToMeters(DriveConstants.width),");
    expect(text).toContain("Units.inchesToMeters(DriveConstants.width)");
    const result = discoverRobotConfig(text, "java", cfg(), { "DriveConstants.mass": 51, "DriveConstants.width": 27 })!;
    expect(keptLines(result)).toEqual([]);
    expect(result.config.mass).toBe("55 kg");
    expect(result.config.drivetrain.width).toBe("0.686 m");
  });

  it("detaches a binding when source replaces its reference with the same numeric literal", () => {
    const current = bindRobotConstant(cfg(), "mass", { expression: "frc.robot.Constants.mass", value: 54 });
    const text = source(current).replace(".withMass(frc.robot.Constants.mass)", ".withMass(54)")
      .replace("private TempoSetup() {}", "private TempoSetup() {}\n    private static final double other = frc.robot.Constants.mass;");
    const result = discoverRobotConfig(text, "java", current, { "frc.robot.Constants.mass": 54 })!;
    expect(result.config.mass).toBe("54 kg");
    expect(result.config.constantBindings).toBeUndefined();
    expect(current.constantBindings!.mass.expression).toBe("frc.robot.Constants.mass");
  });

  it("retains a binding in its source field and refreshes its resolved value", () => {
    const current = bindRobotConstant(cfg(), "mass", { expression: "frc.robot.Constants.mass", value: 54 });
    const result = discoverRobotConfig(source(current), "java", current, { "frc.robot.Constants.mass": 60 })!;
    expect(result.config.mass).toBe("60 kg");
    expect(result.config.constantBindings!.mass).toEqual({ expression: "frc.robot.Constants.mass", value: 60 });
  });

  it.each(["Units", "Math"])("retains same-package %s quantity bindings", (owner) => {
    const expression = `${owner}.mass.in(edu.wpi.first.units.Units.Kilograms)`;
    const current = bindRobotConstant(cfg(), "mass", { expression, value: 54 });
    const text = `package frc.robot;\n${source(current)}`;
    const result = discoverRobotConfig(text, "java", current, { [expression]: 54 })!;
    expect(result.config.constantBindings?.mass).toEqual({ expression, value: 54 });
    expect(generatedConfig(result.config, "java", readLimits(result)))
      .toContain(`.withMass(${expression})`);
  });

  it("adopts fresh numeric references and qualifies them for later generation", () => {
    const text = source().replace(".withMass(54)", ".withMass(Kilograms.of(Constants.mass))");
    const result = discoverRobotConfig(text, "java", cfg(), { "Constants.mass": 60, "frc.robot.Constants.mass": 60 })!;
    expect(result.config.constantBindings!.mass).toEqual({ expression: "frc.robot.Constants.mass", value: 60 });
    expect(generatedConfig({ ...result.config, slip: "85" }, "java", defaults))
      .toContain(".withMass(Kilograms.of(Constants.mass))");
  });

  it("adopts a shared bumper reference only for sides without literal overrides", () => {
    const text = source().replace(".thickness(0.083)", ".thickness(Constants.bumper).frontThickness(0.08255)");
    const result = discoverRobotConfig(text, "java", cfg(), { "Constants.bumper": 0.08255, "frc.robot.Constants.bumper": 0.08255 })!;
    expect(result.config.constantBindings!.bumperFront).toBeUndefined();
    for (const side of ["bumperBack", "bumperLeft", "bumperRight"]) {
      expect(result.config.constantBindings![side].expression).toBe("frc.robot.Constants.bumper");
    }
  });

  it("preserves unit-conversion bindings when only source formatting changes", () => {
    const current = bindRobotConstant(cfg(), "mass", { expression: "(frc.robot.Constants.pounds * 0.45359237)", value: 54.4310844 });
    const text = source(current).replace("(frc.robot.Constants.pounds * 0.45359237)", "( frc.robot.Constants.pounds  *  0.45359237 )");
    const result = discoverRobotConfig(text, "java", current, { "frc.robot.Constants.pounds": 120 })!;
    expect(result.config.constantBindings!.mass).toEqual(current.constantBindings!.mass);
  });

  it("normalizes invalid stale bindings while retaining GUI-only inertia bindings", () => {
    const current = bindRobotConstant(cfg(), "momentOfInertiaKgM2", { expression: "frc.robot.Constants.moi", value: 6 });
    current.constantBindings!.mass = { expression: "frc.robot.Constants.mass", value: 999 };
    const result = discoverRobotConfig(source(current), "java", current)!;
    expect(result.config.constantBindings).toEqual({ momentOfInertiaKgM2: current.constantBindings!.momentOfInertiaKgM2 });
  });

  it.each(["", "final ", "static ", "private ", "private static final ", "@Deprecated ", "@Deprecated\n  ",
    "@Deprecated /* field */ final /* module */ ", "private /* field */ @Deprecated static\n  final ",
    '@SuppressWarnings("deprecation")\n  private static final ', "@Deprecated\n  @SuppressWarnings(\"deprecation\")\n  ",
    "private // field\n  static /* shared */ final "])
    ("keeps a module helper with prefix %j outside the config and its call as written", (prefix) => {
    const original = cfg();
    original.swervePreset = null;
    const text = source(original);
    const start = text.indexOf("new ModuleConfigs()"), end = text.indexOf("\n        .withModuleOffsets", start);
    const moduleEnd = text.lastIndexOf(")", end - 1);
    const module = text.slice(start, moduleEnd);
    const helper = `  ${prefix}ModuleConfigs hardwareModule = ${module};\n`;
    const withHelper = text.slice(0, start) + "hardwareModule" + text.slice(moduleEnd);
    const assembled = withHelper.replace("public final class TempoSetup {\n", `public final class TempoSetup {\n${helper}`);
    const result = discoverRobotConfig(assembled, "java", cfg())!;
    expect(assembled.slice(result.range.start, result.range.end)).not.toContain("ModuleConfigs hardwareModule");
    expect(result.config.swervePreset).toEqual(cfg().swervePreset);
    expect(keptLines(result)).toEqual([".withModule(hardwareModule)"]);
    expect(generatedConfig(result.config, "java", readLimits(result)))
      .toBe(generatedConfig(original, "java", defaults).replace(/\.withModule\(new ModuleConfigs\(\)[\s\S]*?\)\)\n(?= *\.withModuleOffsets)/, ".withModule(hardwareModule)\n"));
  });

  it("imports resolved module translation arrays and keeps the call that names them", () => {
    const line = ".withModuleOffsets(DriveConstants.moduleTranslations)";
    const text = source().replace(/\.withModuleOffsets\([\s\S]*?\)\)/, line);
    const constants: Record<string, number> = { "DriveConstants.moduleTranslations.length": 4 };
    for (let index = 0; index < 4; index++) {
      constants[`DriveConstants.moduleTranslations[${index}].getX()`] = index < 2 ? 0.3 : -0.3;
      constants[`DriveConstants.moduleTranslations[${index}].getY()`] = index % 2 === 0 ? 0.25 : -0.25;
    }
    const result = discoverRobotConfig(text, "java", cfg(), constants)!;
    expect(result.config.modules.map(({ x, y }) => [x, y])).toEqual([["0.3 m", "0.25 m"], ["0.3 m", "-0.25 m"], ["-0.3 m", "0.25 m"], ["-0.3 m", "-0.25 m"]]);
    expect(keptLines(result)).toEqual([line]);
    const unresolved = discoverRobotConfig(text, "java", cfg())!;
    expect(unresolved.config.modules.map(({ x, y }) => [x, y])).toEqual(cfg().modules.map(({ x, y }) => [x, y]));
    expect(keptLines(unresolved)).toEqual([line]);
  });

  it("imports hardware-derived limits without claiming numeric helper declarations", () => {
    const text = `public final class TempoSetup {
  private static final double angularAcceleration = calculateAcceleration();
  public static final TempoConfig CONFIG = new TempoConfig()
      .withModule(new ModuleConfigs()
          .wheelRadius(Constants.radius()).motor(DCMotor.getKrakenX60(1)).ratio(Constants.ratio)
          .statorCurrentLimit(Constants.current).cof(Constants.cof).topSpeed(Constants.speed.in(MetersPerSecond)))
      .withMass(Kilograms.of(Constants.mass))
      .withModuleOffsets(Constants.translations)
      .withLimits(new LimitsConfigs()
          .maxAngularVelocity(RadiansPerSecond.of(Constants.omega))
          .maxAngularAcceleration(RadiansPerSecondPerSecond.of(angularAcceleration)))
      .withFrame(Constants.width, Constants.length)
      .withBumpers(new BumperConfigs()
          .frontThickness((Constants.outerLength - Constants.length) / 2.0)
          .backThickness((Constants.outerLength - Constants.length) / 2.0)
          .leftThickness((Constants.outerWidth - Constants.width) / 2.0)
          .rightThickness((Constants.outerWidth - Constants.width) / 2.0));
}`;
    const constants: Record<string, number> = { "Constants.radius()": 0.0508, "Constants.speed.in(MetersPerSecond)": 6,
      "Constants.cof": 2.255, "Constants.ratio": 5.27, "Constants.current": 120, "Constants.mass": 54,
      "Constants.omega": 15, angularAcceleration: 95, "Constants.width": 0.55, "Constants.length": 0.65,
      "Constants.outerWidth": 0.71, "Constants.outerLength": 0.81, "Constants.translations.length": 4 };
    for (let index = 0; index < 4; index++) {
      constants[`Constants.translations[${index}].getX()`] = index < 2 ? 0.28 : -0.28;
      constants[`Constants.translations[${index}].getY()`] = index % 2 === 0 ? 0.28 : -0.28;
    }
    const result = discoverRobotConfig(text, "java", cfg(), constants)!;
    expect(result.defaults).toBeUndefined();
    expect(result.config.maxAngularAccelerationRadS2).toBe(95);
    expect(Number.parseFloat(result.config.bumper.front)).toBeCloseTo(0.08);
    expect(keptLines(result)).toEqual([".withModuleOffsets(Constants.translations)"]);
    expect(text.slice(result.range.start, result.range.end)).toMatch(/^  public static final TempoConfig CONFIG/);
    expect(text.slice(result.range.start, result.range.end).trimEnd()).toMatch(/\.rightThickness\(\(Constants\.outerWidth - Constants\.width\) \/ 2\.0\)\);$/);
    expect(text.slice(0, result.range.start)).toContain("calculateAcceleration()");
  });

  it("keeps CRLF ownership boundaries and trailing unrelated bytes", () => {
    const text = source().replaceAll("\n", "\r\n");
    const result = discoverRobotConfig(text, "java", cfg())!;
    expect(text.slice(result.range.start, result.range.end).endsWith(";\r\n")).toBe(true);
    expect(text.slice(result.range.end)).toBe("}\r\n");
  });

  it.each([
    ["an unresolved mass", ".withMass(54)", ".withMass(Pounds.of(DriveConstants.robotMassKg))", ".withMass(Pounds.of(DriveConstants.robotMassKg))", (config: RobotConfig) => config.mass],
    ["an incomplete dimension", ".withFrame(0.66, 0.66)", ".withFrame(Units.p, 0.66)", ".withFrame(Units.p, 0.66)", (config: RobotConfig) => config.drivetrain],
    ["an unknown setting", ".withMass(54)", ".customSetting(10).withMass(54)", ".customSetting(10)", (config: RobotConfig) => config.swervePreset],
    ["a negative mass", ".withMass(54)", ".withMass(-1)", ".withMass(-1)", (config: RobotConfig) => config.mass],
  ] as const)("keeps %s exactly as written, without throwing or changing the current value", (_name, from, to, line, value) => {
    const current = { ...cfg(), mass: "61 kg", drivetrain: { width: "0.7 m", length: "0.71 m" } }, snapshot = structuredClone(current);
    const text = source();
    expect(text).toContain(from);
    const result = discoverRobotConfig(text.replace(from, to), "java", current)!;
    expect(keptLines(result)).toEqual([line]);
    expect(value(result.config)).toEqual(value(current));
    expect(generatedConfig(result.config, "java", readLimits(result))).toContain(line);
    expect(current).toEqual(snapshot);
  });

  it("keeps the call that names a builder other code also uses", () => {
    const module = ".withModule(SDS.MK4i(L3, DCMotor.getKrakenX60Foc(1), 60))";
    const text = source().replace(module, ".withModule(sharedModule)").replace("private TempoSetup() {}",
      "private TempoSetup() {}\n    static final ModuleConfigs sharedModule = SDS.MK4i(L3, DCMotor.getKrakenX60Foc(1), 60);\n    static void other() { inspect(sharedModule); }");
    const current = { ...cfg(), swervePreset: { label: "SDS MK4i", ratio: "L2" } }, snapshot = structuredClone(current);
    const result = discoverRobotConfig(text, "java", current)!;
    expect(keptLines(result)).toEqual([".withModule(sharedModule)"]);
    expect(result.config.swervePreset).toEqual(current.swervePreset);
    expect(text.slice(0, result.range.start)).toContain("inspect(sharedModule)");
    expect(current).toEqual(snapshot);
  });

  it.each([
    ["a chain neither declared nor returned", (text: string) => text.replace("public static final TempoConfig CONFIG = new TempoConfig()", "static { install(new TempoConfig()").replace(/;\n\}\n$/, "); }\n}\n"), /must be declared or returned/],
    ["two chains", (text: string) => text.replace("private TempoSetup() {}", "private TempoSetup() {}\n    static final Object other = new TempoConfig();"), /exactly one TempoConfig chain/],
    ["code in the config's statement after a call", (text: string) => text.replace(".withMass(54)", ".withMass(54) + log()"), /statement is incomplete/],
  ] as const)("rejects %s without mutating the current configuration", (_name, transform, error) => {
    const current = cfg(), snapshot = structuredClone(current);
    expect(transform(source())).not.toBe(source());
    expect(() => discoverRobotConfig(transform(source()), "java", current)).toThrow(error);
    expect(current).toEqual(snapshot);
  });

  it("ignores commented configurations and imports", () => {
    expect(discoverRobotConfig("import com.tempo.config.ModuleConfigs;\nclass Setup { // static TempoConfig c = new TempoConfig();\n}", "java", cfg())).toBeNull();
    expect(discoverRobotConfig('class Setup { String sample = "static TempoConfig c = new TempoConfig();"; }', "java", cfg())).toBeNull();
  });

  it("rejects foreign same-named configuration fields", () => {
    const text = `import robot.other.ModuleConfigs;\n${source()}`.replace("private TempoSetup() {}",
      "private TempoSetup() {}\n  ModuleConfigs unrelated = new ModuleConfigs();");
    expect(() => discoverRobotConfig(text, "java", cfg())).toThrow(/conflicts with the supported/);
  });

  it.each(["TempoConfig", "DCMotor", "Translation2d", "Kilograms"])("rejects a foreign explicit %s import", (name) => {
    const text = `import other.library.${name};\n${source().replace(".withMass(54)", ".withMass(Kilograms.of(54))")}`;
    expect(() => discoverRobotConfig(text, "java", cfg())).toThrow(/conflicts with the supported/);
  });

  it("rejects locally shadowed configuration types", () => {
    expect(() => discoverRobotConfig(source().replace("private TempoSetup() {}", "private TempoSetup() {}\n  class TempoConfig {}"), "java", cfg())).toThrow(/shadows/);
  });

  it("reads no config from a foreign qualified TempoConfig", () => {
    const text = source().replace("new TempoConfig()", "new other.library.TempoConfig()");
    expect(text).toContain("new other.library.TempoConfig()");
    expect(discoverRobotConfig(text, "java", cfg())).toBeNull();
  });

  it.each([
    ["DCMotor", ".withModule(SDS.MK4i(L3, DCMotor.getKrakenX60Foc(1), 60))", ".withModule(SDS.MK4i(L3, other.library.DCMotor.getKrakenX60Foc(1), 60))"],
    ["Kilograms", ".withMass(54)", ".withMass(other.library.Kilograms.of(54))"],
  ])("keeps a foreign qualified %s factory as written", (_name, from, line) => {
    const text = source();
    expect(text).toContain(from);
    const result = discoverRobotConfig(text.replace(from, line), "java", cfg())!;
    expect(keptLines(result)).toEqual([line]);
    expect(generatedConfig(result.config, "java", readLimits(result))).toContain(line);
  });

  const mecanumRobot = (strafeEfficiency: string): RobotConfig => {
    const config = cfg();
    config.drivetrainType = "mecanum";
    config.strafeEfficiency = strafeEfficiency;
    config.mecanumWheelOffsets = true;
    config.modules = config.modules.map((wheel, index) => ({ ...wheel, x: `${[0.25, 0.25, -0.22, -0.22][index]} m`, y: `${[0.27, -0.27, 0.27, -0.27][index]} m` }));
    return config;
  };

  it.each(["java", "python", "cpp"] as const)("round-trips a %s mecanum configuration", (language) => {
    for (const efficiency of ["0.7", "0.8"]) {
      const original = { ...mecanumRobot(efficiency), mecanumMargin: "0.17" };
      const result = discoverRobotConfig(dialectSource(original, language), language, cfg())!;
      expect(result.config).toMatchObject({ drivetrainType: "mecanum", strafeEfficiency: efficiency, mecanumMargin: "0.17", mass: original.mass });
      expect(result.config.modules.map(({ id, x, y }) => ({ id, x, y }))).toEqual(original.modules.map(({ id, x, y }) => ({ id, x, y })));
      expect(result.config.modules.map(({ motor, gearing, wheel }) => ({ motor, gearing, wheel })))
        .toEqual(original.modules.map(({ motor, gearing, wheel }) => ({ motor, gearing, wheel })));
      expect(result.defaults).toEqual(defaults);
      expect(generatedConfig(result.config, language, readLimits(result)))
        .toBe(generatedConfig(original, language, defaults));
    }
  });

  const withoutWheelOffsets = (text: string, language: "java" | "python" | "cpp") => language === "cpp"
    ? text.replace(/\n\s*\.wheel_offsets\(\{[\s\S]*?\}\)/, "")
    : text.replace(/\n\s*\.wheel_?[oO]ffsets\([\s\S]*?\)\)/, "");

  it.each(["java", "python", "cpp"] as const)("keeps %s mecanum wheel offsets unset when the source sets none", (language) => {
    const text = withoutWheelOffsets(dialectSource(mecanumRobot("0.7"), language), language);
    expect(text).not.toMatch(/wheel_?[oO]ffsets/);
    const current = cfg();
    current.modules = current.modules.map((module) => ({ ...module, motor: "NEO", gearing: "10.71" }));
    const result = discoverRobotConfig(text, language, current)!;
    expect(result.config.drivetrainType).toBe("mecanum");
    expect(result.config.mecanumWheelOffsets).toBe(false);
    // the module table keeps its positions and the drive hardware the editor holds.
    expect(result.config.modules.map(({ x, y, motor, gearing }) => [x, y, motor, gearing]))
      .toEqual(current.modules.map(({ x, y }) => [x, y, "NEO", "10.71"]));
    // square bumper corners: k is half the footprint length plus half its width, as the core derives it.
    const { drivetrain, bumper } = result.config;
    const footprint = [drivetrain.length, bumper.front, bumper.back, drivetrain.width, bumper.left, bumper.right]
      .reduce((total, value) => total + parseLen(value), 0) / 2;
    expect(footprint).toBeGreaterThan(0.6);
    expect(drivetrainPlanInputs(result.config).mecanum!.turnRadiusM).toBeCloseTo(footprint, 12);
    expect(generatedConfig(result.config, language, readLimits(result))).not.toMatch(/wheel_?[oO]ffsets/);
  });

  it("sets mecanum wheel offsets when the source states them", () => {
    const original = mecanumRobot("0.7");
    const current = cfg();
    const result = discoverRobotConfig(source(original), "java", current)!;
    expect(result.config.mecanumWheelOffsets).toBe(true);
    expect(drivetrainPlanInputs(result.config).mecanum!.turnRadiusM).toBeCloseTo(0.52, 12);
  });

  it.each(["java", "python", "cpp"] as const)("round-trips a %s drive supply current limit", (language) => {
    for (const swervePreset of [null, { label: "SDS MK4i", ratio: "L3" }]) {
      const original = { ...cfg(), swervePreset, supplyCurrentLimit: "50" };
      const text = dialectSource(original, language);
      expect(text).toContain(swervePreset ? (language === "cpp" ? "60.0, 50.0)" : "60, 50)")
        : language === "java" ? ".supplyCurrentLimit(50)" : ".supply_current_limit(50)");
      const result = discoverRobotConfig(text, language, cfg())!;
      expect(result.config.supplyCurrentLimit).toBe("50");
      expect(result.config.slip).toBe(original.slip);
      expect(generatedConfig(result.config, language, readLimits(result)))
        .toBe(generatedConfig(original, language, defaults));
    }
  });

  it.each(["java", "python", "cpp"] as const)("clears the supply limit when %s source states none", (language) => {
    const result = discoverRobotConfig(dialectSource(cfg(), language), language, { ...cfg(), supplyCurrentLimit: "40" })!;
    expect(result.config.supplyCurrentLimit).toBe("");
  });

  it("reads a repeated supply limit on a preset module as the last one stated", () => {
    const text = source({ ...cfg(), swervePreset: { label: "SDS MK4i", ratio: "L3" }, supplyCurrentLimit: "50" })
      .replace("60, 50)", "60, 50)\n.supplyCurrentLimit(40)");
    expect(text).toContain(".supplyCurrentLimit(40)");
    const result = discoverRobotConfig(text, "java", cfg())!;
    expect(result.config.supplyCurrentLimit).toBe("40");
    expect(keptLines(result)).toEqual([]);
    expect(generatedConfig(result.config, "java", readLimits(result))).toContain(".supplyCurrentLimit(40)");
    // the last call is the one that counts, so a change edits it and the earlier value stays as written.
    const edited = generatedConfig({ ...result.config, supplyCurrentLimit: "45" }, "java", readLimits(result));
    expect(edited).toContain(".supplyCurrentLimit(45)");
    expect(edited).toContain("60, 50)");
  });

  it("retains a supply limit constant binding", () => {
    const current = bindRobotConstant({ ...cfg(), supplyCurrentLimit: "50" }, "supplyCurrentLimit",
      { expression: "frc.robot.Constants.supply", value: 50 });
    const text = source(current);
    expect(text).toContain("60, frc.robot.Constants.supply)");
    const result = discoverRobotConfig(text, "java", current, { "frc.robot.Constants.supply": 45 })!;
    expect(result.config.supplyCurrentLimit).toBe("45");
    expect(result.config.constantBindings!.supplyCurrentLimit).toEqual({ expression: "frc.robot.Constants.supply", value: 45 });
  });

  it("reads turn limits stated with the path limits", () => {
    const text = source().replace(".maxCentripetal(5)", ".maxCentripetal(5).maxAngularVelocity(RadiansPerSecond.of(4))");
    expect(text).toContain(".maxAngularVelocity(RadiansPerSecond.of(4))");
    const result = discoverRobotConfig(text, "java", cfg())!;
    expect(keptLines(result)).toEqual([]);
    expect(result.config.maxAngularVelocityRadS).toBe(4);
    expect(result.config.autoAngularLimits).toEqual({ velocity: false, acceleration: true });
  });

  it("imports a C++ assembly named by a using-declaration", () => {
    const text = "using tempo::TempoConfig;\n" + dialectSource(cfg(), "cpp").replace("tempo::TempoConfig{}", "TempoConfig{}");
    const result = discoverRobotConfig(text, "cpp", cfg())!;
    expect(result.defaults).toEqual(defaults);
    expect(generatedConfig(result.config, "cpp", readLimits(result)))
      .toBe(generatedConfig(cfg(), "cpp").replace("= tempo::TempoConfig{}", "= TempoConfig{}"));
  });

  it("imports Java declarations with a newline before the import semicolon", () => {
    const text = source().replace(/^(import[^;]+);/gm, "$1\n;");
    const result = discoverRobotConfig(text, "java", cfg())!;
    expect(result.defaults).toEqual(defaults);
    expect(generatedConfig(result.config, "java", readLimits(result)))
      .toBe(generatedConfig(cfg(), "java"));
  });

  it.each(["java", "python", "cpp"] as const)("round-trips %s margin chains and default through configuration import", (language) => {
    for (const margin of [0, 0.12, 0.10, undefined]) {
      for (const drivetrain of ["swerve", "differential"] as const) {
        const original = cfg();
        original.drivetrainType = drivetrain;
        original.obstacleMarginM = margin;
        original.bumper.front = "0.11 m";
        original.bumper.perCorner = true;
        original.bumper.corners.fl = "round";
        original.bumper.corners.br = "chamfer";
        const current = cfg();
        current.obstacleMarginM = 0.42;
        const text = dialectSource(original, language);
        const result = discoverRobotConfig(text, language, current)!;
        expect(result.config.obstacleMarginM).toBe(margin ?? 0.10);
        expect(result.defaults).toEqual(defaults);
        expect(generatedConfig(result.config, language, readLimits(result)))
          .toBe(generatedConfig(original, language, defaults));
        const retained = text.slice(0, result.range.start) + text.slice(result.range.end);
        expect(retained).not.toMatch(/[oO]bstacle_?[mM]argin\(/);
        expect(current.obstacleMarginM).toBe(0.42);
      }
    }
  });

  it.each(["const auto", "auto const", "static const auto", "constexpr auto", "static constexpr auto", "volatile const auto", "static const auto&", "static const auto*"])
  ("imports a C++ config declared %s and owns the complete declaration", (qualifiers) => {
    const original = cfg();
    original.obstacleMarginM = 0.12;
    const declaration = "inline const tempo::TempoConfig kConfig =";
    expect(dialectSource(original, "cpp")).toContain(declaration);
    const text = dialectSource(original, "cpp").replace(declaration, `${qualifiers} kConfig =`);
    const result = discoverRobotConfig(text, "cpp", cfg())!;
    expect(result.config.obstacleMarginM).toBe(0.12);
    expect(result.defaults).toEqual(defaults);
    expect(text.slice(result.range.start, result.range.end).trimStart().startsWith(`${qualifiers} kConfig =`)).toBe(true);
    expect(text.slice(result.range.start, result.range.end)).not.toContain("namespace");
  });

  const marginCall = (language: "java" | "python" | "cpp", value: string) => `${language === "java" ? ".withObstacleMargin" : ".with_obstacle_margin"}(${value})`;
  const UNREADABLE_MARGINS = ["-0.12", "1e999", "unresolved()", "0.12, 0.2"];

  it.each(["java", "python", "cpp"] as const)("keeps %s margin calls it can't read as written, without throwing", (language) => {
    const original = cfg();
    original.obstacleMarginM = 0.12;
    const call = marginCall(language, "0.12");
    const text = dialectSource(original, language);
    expect(text).toContain(call);
    for (const value of UNREADABLE_MARGINS) {
      const current = { ...cfg(), obstacleMarginM: 0.25 }, snapshot = structuredClone(current);
      const line = marginCall(language, value);
      const result = discoverRobotConfig(text.replace(call, line), language, current)!;
      expect(keptLines(result, language)).toEqual([line]);
      expect(generatedConfig(result.config, language, readLimits(result))).toContain(line);
      expect(current).toEqual(snapshot);
    }
  });

  it.each(["java", "python", "cpp"] as const)("leaves the current margin in place when a %s margin call can't be read", (language) => {
    const original = cfg();
    original.obstacleMarginM = 0.12;
    const text = dialectSource(original, language);
    for (const value of UNREADABLE_MARGINS) {
      const current = { ...cfg(), obstacleMarginM: 0.25 };
      const result = discoverRobotConfig(text.replace(marginCall(language, "0.12"), marginCall(language, value)), language, current)!;
      expect(result.config.obstacleMarginM, value).toBe(0.25);
    }
  });

  it.each(["java", "python", "cpp"] as const)("reads a repeated %s margin as the last one, and keeps a call after it", (language) => {
    const original = cfg();
    original.obstacleMarginM = 0.12;
    const call = marginCall(language, "0.12");
    const text = dialectSource(original, language);
    const repeated = discoverRobotConfig(text.replace(call, `${marginCall(language, "0.2")}${call}`), language, cfg())!;
    expect(repeated.config.obstacleMarginM).toBe(0.12);
    expect(keptLines(repeated, language)).toEqual([]);
    const followed = discoverRobotConfig(text.replace(call, `${call}.unknown()`), language, cfg())!;
    expect(followed.config.obstacleMarginM).toBe(0.12);
    expect(keptLines(followed, language)).toEqual([".unknown()"]);
  });

  it.each(["python", "cpp"] as const)("imports %s raw module hardware", (language) => {
    const original = cfg();
    original.swervePreset = null;
    original.wheelTread = "spikeGrip";
    original.autoCof = true;
    original.driveSpeedAt12V = "5.2 m/s";
    original.obstacleMarginM = 0;
    const result = discoverRobotConfig(dialectSource(original, language), language, cfg())!;
    expect(generatedConfig(result.config, language, readLimits(result)))
      .toBe(generatedConfig(original, language, defaults));
  });

});

describe("safe configuration numeric evaluation", () => {
  it.each([
    ["2 + 3 * 4", 14], ["(2 + 3) * 4", 20], ["12 / 2 / 3", 2], ["3 - 2 - 1", 0],
    ["-2 * -(3 + 4)", 14], ["1e-3 + .002", 0.003], ["Units.inchesToMeters(26)", 0.6604],
    ["UnitConversions.inchesToMeters(26)", 0.6604], ["org.wpilib.math.util.UnitConversions.inchesToMeters(26)", 0.6604],
    ["5 / 2", 2], ["5 / 2.0", 2.5], ["-5 / 2", -2],
    ["Pounds.of(120)", 54.4310844], ["Math.sqrt(3 * 3 + 4 * 4)", 5], ["Math.abs(-1)", 1],
  ])("evaluates %s", (expression, expected) => expect(evaluateConfigNumber(expression as string)).toBeCloseTo(expected as number, 10));

  it("resolves exact constant accessor spellings supplied by the project reader", () => {
    expect(evaluateConfigNumber("DriveConstants.frontLeft.wheelRadiusMeters() * 2", { "DriveConstants.frontLeft.wheelRadiusMeters()": 0.05 })).toBe(0.1);
    expect(evaluateConfigNumber("DriveConstants.moduleTranslations[0].getX()", { "DriveConstants.moduleTranslations[0].getX()": 0.3 })).toBe(0.3);
  });

  it.each(["Runtime.getRuntime().exec(1)", "process.exit()", "Constants.unknown", "1 / 0", "Math.sqrt(-1)", "2 ** 3", "1; run()", '"3"'])
    ("rejects unsupported numeric expression %s", (expression) => expect(() => evaluateConfigNumber(expression)).toThrow(/cannot be imported/));
});

describe("the config and the alliance check", () => {
  for (const language of ["java", "python", "cpp"] as const) {
    it(`writes no check into the ${language} config, and a read keeps the one in the workspace`, () => {
      const code = language === "python" ? "lambda: True" : language === "java" ? "() -> true" : "[] { return true; }";
      const config = { ...cfg(), isRedAlliance: code, isRedAllianceImports: ["import frc.robot.Flip;"] };
      const text = dialectSource(config, language);
      expect(text).not.toContain(code);
      expect(text).not.toContain("Flip");
      const read = discoverRobotConfig(text, language, config)!;
      expect(read.config.isRedAlliance).toBe(code);
      expect(read.config.isRedAllianceImports).toEqual(["import frc.robot.Flip;"]);
    });

    it(`reads a config edit in ${language} while the check is withheld`, () => {
      const withheld = { ...cfg(), isRedAllianceWithheld: true };
      const read = discoverRobotConfig(dialectSource({ ...cfg(), mass: "57.5 kg" }, language), language, withheld)!;
      expect(read.config.mass).toBe("57.5 kg");
      expect(read.config.isRedAllianceWithheld).toBe(true);
    });
  }

  it("generates a ready config whatever the check holds", () => {
    expect(robotSetupCode({ ...cfg(), isRedAlliance: "isRed(" }, "java", "2026", defaults).ready).toBe(true);
    expect(robotSetupCode({ ...cfg(), isRedAllianceWithheld: true }, "java", "2026", defaults).ready).toBe(true);
  });
});

describe("a Python or C++ setting written as a constant of a connected constants file", () => {
  /** the setup file read in the scope of real constants files, as read-back reads it. */
  const read = (text: string, language: "python" | "cpp", current: RobotConfig, files: Record<string, string>) => {
    const scope = sourceConstantScope(text, mergeCatalogs(Object.entries(files).map(([path, contents]) => catalogConstantsFile(path, contents))), language);
    return discoverRobotConfig(text, language, current, scope.values, text, text, scope)!;
  };
  const PYTHON = { "constants.py": "import wpimath.units as units\n\nROBOT_MASS = 45\nMASS_LBS = 100\nFRAME: units.inches = 27.5\n\n\nclass Drive:\n    WIDTH = 0.7\n" };
  const CPP = { "include/Constants.h": "#pragma once\n#include <units/length.h>\n#include <units/mass.h>\n\nnamespace constants {\nstatic const double kRobotMass = 45;\n"
    + "inline constexpr units::pound_t kMassPounds = 100_lb;\nstruct Drive {\n  static constexpr double kWidth = 0.7;\n  static constexpr units::inch_t kFrame = 27.5_in;\n};\n}\n" };
  /** the setup file in `language` with `mass` and the frame `width` and `length` written as given. */
  function setup(language: "python" | "cpp", lines: string, mass: string, width: string, length: string) {
    const text = dialectSource(cfg(), language).replace(/\.with_mass\([^)]*\)/, `.with_mass(${mass})`)
      .replace(/\.with_frame\([^)]*\)/, `.with_frame(${width}, ${length})`);
    return language === "python" ? text.replace("from tempo import", `${lines}\nfrom tempo import`) : text.replace("#include <tempo/TempoConfig.h>", `${lines}\n#include <tempo/TempoConfig.h>`);
  }

  it.each([
    ["a module imported whole", "import constants\nfrom wpimath import units", "constants.ROBOT_MASS", "constants.Drive.WIDTH", "units.inchesToMeters(constants.FRAME)"],
    ["a module under an alias", "import constants as C\nfrom wpimath import units", "C.ROBOT_MASS", "C.Drive.WIDTH", "units.inchesToMeters(C.FRAME)"],
    ["names imported from the module", "from constants import ROBOT_MASS, Drive, FRAME as FRAME_IN\nfrom wpimath import units", "ROBOT_MASS", "Drive.WIDTH", "units.inchesToMeters(FRAME_IN)"],
  ])("reads and binds Python constants through %s", (_name, lines, mass, width, length) => {
    const text = setup("python", lines, mass, width, length);
    const found = read(text, "python", cfg(), PYTHON);
    expect(keptLines(found, "python")).toEqual([]);
    expect(found.config.mass).toBe("45 kg");
    // FRAME is 27.5 in code, which its inches hint only annotates; the setup converts it once.
    expect(found.config.drivetrain).toEqual({ width: "0.7 m", length: "0.699 m" });
    expect(found.config.constantBindings).toMatchObject({ mass: { expression: "constants.ROBOT_MASS" }, frameWidth: { expression: "constants.Drive.WIDTH" },
      frameLength: { expression: "((constants.FRAME / 0.0254) * 0.0254)" } });
  });

  it("reads a Python constant a unit hint annotates as the number the module holds", () => {
    const text = setup("python", "import constants", "constants.ROBOT_MASS", "constants.FRAME / 40", "constants.Drive.WIDTH");
    const found = read(text, "python", cfg(), PYTHON);
    expect(found.config.drivetrain.width).toBe("0.688 m");
    expect(found.config.constantBindings?.frameWidth?.expression).toBe("((constants.FRAME / 0.0254) / 40.0)");
  });

  it("binds a Python constant in a source unit and an expression of one", () => {
    const text = setup("python", "import constants\nfrom wpimath import units", "units.lbsToKilograms(constants.MASS_LBS)", "constants.Drive.WIDTH * 2", "0.66");
    const found = read(text, "python", cfg(), PYTHON);
    expect(found.config.mass).toBe("45.359 kg");
    expect(found.config.constantBindings?.mass?.expression).toBe("(constants.MASS_LBS * 0.45359237)");
    expect(found.config.drivetrain.width).toBe("1.4 m");
    expect(found.config.constantBindings?.frameWidth?.expression).toBe("(constants.Drive.WIDTH * 2)");
  });

  it.each([
    ["their namespace", "", "constants::kRobotMass", "constants::Drive::kWidth", "constants::Drive::kFrame"],
    ["a namespace the file uses", "using namespace constants;", "kRobotMass", "Drive::kWidth", "Drive::kFrame"],
  ])("reads and binds C++ constexpr and static const constants through %s", (_name, using, mass, width, length) => {
    const text = setup("cpp", `#include "Constants.h"\n${using}`, mass, width, length);
    const found = read(text, "cpp", cfg(), CPP);
    expect(keptLines(found, "cpp")).toEqual([]);
    expect(found.config.mass).toBe("45 kg");
    expect(found.config.drivetrain).toEqual({ width: "0.7 m", length: "0.699 m" });
    expect(found.config.constantBindings).toMatchObject({ mass: { expression: "constants.kRobotMass" }, frameWidth: { expression: "constants.Drive.kWidth" },
      frameLength: { expression: "constants.Drive.kFrame" } });
  });

  it("reads a C++ constant declared in a unit as its SI value", () => {
    const text = setup("cpp", "#include \"Constants.h\"", "constants::kMassPounds", "0.66", "0.66");
    const found = read(text, "cpp", cfg(), CPP);
    expect(found.config.mass).toBe("45.359 kg");
    expect(found.config.constantBindings?.mass?.expression).toBe("constants.kMassPounds");
  });

  it.each(["python", "cpp"] as const)("keeps a %s name the connected files don't declare as written, as Java does", (language) => {
    const text = setup(language, "", language === "python" ? "other.ROBOT_MASS" : "other::kRobotMass", "0.66", "0.66");
    const found = read(text, language, { ...cfg(), mass: "61 kg" }, language === "python" ? PYTHON : CPP);
    expect(found.config.mass).toBe("61 kg");
    expect(keptLines(found, language)).toEqual([language === "python" ? ".with_mass(other.ROBOT_MASS)" : ".with_mass(other::kRobotMass)"]);
    expect(found.config.constantBindings).toBeUndefined();
  });

  it.each(["python", "cpp"] as const)("writes a %s constant's name back while the setting stays bound to it, whatever its value", (language) => {
    const text = setup(language, language === "python" ? "import constants" : "#include \"Constants.h\"",
      language === "python" ? "constants.ROBOT_MASS" : "constants::kRobotMass", "0.66", "0.66");
    const found = read(text, language, cfg(), language === "python" ? PYTHON : CPP);
    const name = language === "python" ? ".with_mass(constants.ROBOT_MASS)" : ".with_mass(constants::kRobotMass)";
    const followed = bindRobotConstant(found.config, "mass", { ...found.config.constantBindings!.mass, value: 50 });
    expect(generatedConfig(followed, language, readLimits(found))).toContain(name);
    // a mass entered on the Robot screen ends the binding, and the number is written.
    const entered = { ...found.config, mass: "52 kg", constantBindings: undefined };
    expect(generatedConfig(entered, language, readLimits(found))).toContain(".with_mass(52)");
  });
});
