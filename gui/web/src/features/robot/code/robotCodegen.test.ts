import { quantizeDocument } from "../../../units/documentPrecision";
import { quantize } from "../../../units/precision";
import { describe, it, expect, vi } from "vitest";
import { robotConfigCode, footprintConfigCode, runtimeDriveSpeedAt12V } from "./robotCodegen";
import { robotSetupCode } from "./robotSetupCode";
import type { RobotConfig } from "../robotStore";
import { deriveConstraints, MOTORS, projectDriveMotor, setProjectWpilib, statedFreeSpeedRadPerSec } from "../deriveConstraints";
import { bindRobotConstant } from "../constantBindings";
import { SWERVE_PRESETS, presetPatch } from "../swervePresets";

// the first line of the generated config constant
const CONSTANT = /^(?:public static final TempoConfig CONFIG = new TempoConfig\(\)|CONFIG = \(TempoConfig\(\)|inline const tempo::TempoConfig kConfig = tempo::TempoConfig\{\})$/m;

// shared fixture

const base: RobotConfig = quantizeDocument({
  drivetrainType: "swerve", trackWidth: "24 in",
  differential: { left: { motor: "Kraken X60 (FOC)", count: 2, gearing: "8.45", wheel: "3 in" }, right: { motor: "Kraken X60 (FOC)", count: 2, gearing: "8.45", wheel: "3 in" } },
  drivetrain: { length: "26 in", width: "26 in" },
  modules: [
    { id: "FL", x: "11 in",  y: "11 in",  motor: "Kraken X60 (FOC)", gearing: "6.12", wheel: "2 in" },
    { id: "FR", x: "11 in",  y: "-11 in", motor: "Kraken X60 (FOC)", gearing: "6.12", wheel: "2 in" },
    { id: "BL", x: "-11 in", y: "11 in",  motor: "Kraken X60 (FOC)", gearing: "6.12", wheel: "2 in" },
    { id: "BR", x: "-11 in", y: "-11 in", motor: "Kraken X60 (FOC)", gearing: "6.12", wheel: "2 in" },
  ],
  bumper: {
    front: "3.25 in", back: "3.25 in", left: "3.25 in", right: "3.25 in",
    style: "round", radius: "1 in", chamfer: "1 in", perCorner: false,
    corners: { fl: "round", fr: "round", bl: "square", br: "chamfer" },
  },
  mass: "54 kg",
  maxV: "4.5 m/s",
  cof: "1.1",
  slip: "80",
});

describe("Java robot constant bindings", () => {
  it("emits SI references for mass, geometry, module hardware and explicit angular limits", () => {
    let config = structuredClone(base);
    for (const [key, value] of [
      ["mass", 56.69904625], ["frameWidth", 0.7], ["frameLength", 0.8],
      ["bumperFront", 0.09], ["gearing", 6.75], ["wheelRadius", 0.05715],
      ["slip", 80], ["cof", 2], ["driveSpeedAt12V", 4.5],
      ["module.FL.x", 0.34925], ["module.FL.y", 0.34925],
      ["maxAngularVelocityRadS", 8], ["maxAngularAccelerationRadS2", 35],
    ] as const) config = bindRobotConstant(config, key, { expression: `frc.robot.DriveConstants.${key.replaceAll(".", "_")}`, value });
    const code = robotConfigCode(config, "java");
    expect(code).not.toContain("Configuration unavailable");
    expect(code).toContain("Math.abs((double) (frc.robot.DriveConstants.mass)) * 1000");
    expect(code).toContain(".withFrame(frc.robot.DriveConstants.frameWidth, frc.robot.DriveConstants.frameLength)");
    expect(code).toContain(".frontThickness(frc.robot.DriveConstants.bumperFront)");
    expect(code).toContain(".ratio(frc.robot.DriveConstants.gearing)");
    expect(code).toContain("Math.abs((double) (frc.robot.DriveConstants.module_FL_x)) * 1000");
    expect(code).toContain(".maxAngularVelocity(frc.robot.DriveConstants.maxAngularVelocityRadS)");
    expect(code).toContain(".maxAngularAcceleration(frc.robot.DriveConstants.maxAngularAccelerationRadS2)");
    expect(robotSetupCode(config, "java", "2026").config).toContain("frc.robot.DriveConstants.mass");
    for (const language of ["cpp", "python"] as const) expect(robotConfigCode(config, language)).not.toContain("frc.robot");
  });

  it("keeps preset-matching values as explicit reference overrides", () => {
    let config = { ...base, swervePreset: { label: "SDS MK4i", ratio: "L3" } };
    for (const [key, value] of [["gearing", 6.12], ["wheelRadius", 0.0508], ["cof", 1.1], ["driveSpeedAt12V", 4.5]] as const) {
      config = bindRobotConstant(config, key, { expression: `frc.robot.C.${key}`, value }) as typeof config;
    }
    const code = robotConfigCode(config, "java");
    expect(code).toContain("SDS.MK4i(");
    expect(code).toContain(".ratio(frc.robot.C.gearing)");
    expect(code).toContain(".wheelRadius(frc.robot.C.wheelRadius)");
    expect(code).toContain(".cof(frc.robot.C.cof)");
    expect(code).toContain(".topSpeed(frc.robot.C.driveSpeedAt12V)");
  });

  it("preserves distinct bumper references even when current values match", () => {
    let config = structuredClone(base);
    for (const key of ["bumperFront", "bumperBack", "bumperLeft", "bumperRight"]) {
      config = bindRobotConstant(config, key, { expression: `frc.robot.C.${key}`, value: 0.08 });
    }
    const code = robotConfigCode(config, "java");
    for (const key of ["bumperFront", "bumperBack", "bumperLeft", "bumperRight"]) expect(code).toContain(`frc.robot.C.${key}`);
  });

  it("rejects stale and executable bindings at the export boundary", () => {
    const config = { ...base, constantBindings: {
      mass: { expression: "System.exit(0)", value: 54 },
      slip: { expression: "frc.robot.C.slip", value: 120 },
    } };
    expect(robotConfigCode(config, "java")).toBe(robotConfigCode(base, "java"));
  });

  it("exports zero angular constants and limits MOI to its calculation input", () => {
    const config = bindRobotConstant(bindRobotConstant(base, "momentOfInertiaKgM2", { expression: "frc.robot.C.moi", value: 6.883 }),
      "maxAngularVelocityRadS", { expression: "frc.robot.C.omega", value: 0 });
    const code = robotConfigCode(config, "java");
    expect(code).toContain(".maxAngularVelocity(frc.robot.C.omega)");
    expect(code).not.toContain("frc.robot.C.moi");
  });

  it.each(["2026", "2027"] as const)("exports typed measure bindings for WPILib %s", (year) => {
    const config = bindRobotConstant(base, "mass", {
      expression: "frc.robot.DriveConstants.robotMass.in(edu.wpi.first.units.Units.Kilograms)", value: 54,
    });
    const setup = robotSetupCode(config, "java", year);
    const units = year === "2027" ? "org.wpilib" : "edu.wpi.first";
    expect(setup.config).toContain(`.withMass(frc.robot.DriveConstants.robotMass.in(${units}.units.Units.Kilograms))`);
  });
});

// fixture with all-identical modules (no "modules differ" comment)
const sameModules: RobotConfig = {
  ...base,
  bumper: { ...base.bumper, style: "square", perCorner: false },
};

// fixture with modules that differ
const differModules: RobotConfig = {
  ...base,
  modules: [
    { id: "FL", x: "11 in", y: "11 in",  motor: "Kraken X60 (FOC)", gearing: "6.12", wheel: "2 in" },
    { id: "FR", x: "11 in", y: "-11 in", motor: "Kraken X60",       gearing: "6.75", wheel: "2 in" },
    { id: "BL", x: "-11 in", y: "11 in",  motor: "Kraken X60 (FOC)", gearing: "6.12", wheel: "2 in" },
    { id: "BR", x: "-11 in", y: "-11 in", motor: "Kraken X60 (FOC)", gearing: "6.12", wheel: "2 in" },
  ],
};

// fixture with per-corner bumpers
const perCornerCfg: RobotConfig = {
  ...base,
  bumper: {
    ...base.bumper,
    perCorner: true,
    corners: { fl: "round", fr: "square", bl: "chamfer", br: "square" },
  },
};

// CIM-powered config (common on tank/differential drivetrains)
const cimCfg: RobotConfig = {
  ...base,
  modules: base.modules.map((m) => ({ ...m, motor: "CIM" })),
};

// robotConfigCode

describe.each(["java", "python", "cpp"] as const)("%s robot-wide angular limits", (lang) => {
  const velocityCall = lang === "java" ? ".maxAngularVelocity(3.2)" : ".max_angular_velocity(3.2)";
  const accelerationCall = lang === "java" ? ".maxAngularAcceleration(7.5)" : ".max_angular_acceleration(7.5)";

  it("omits explicitly unlimited custom limits", () => {
    const config = { ...base, autoAngularLimits: { velocity: false, acceleration: false } };
    const code = robotConfigCode(config, lang);
    expect(code).not.toMatch(/maxAngular|max_angular/);
    expect(robotConfigCode({ ...config, maxAngularVelocityRadS: 0, maxAngularAccelerationRadS2: 0 }, lang)).toBe(code);
  });

  it("leaves calculated angular limits out", () => {
    expect(robotConfigCode(base, lang)).not.toMatch(/maxAngular|max_angular/);
  });

  it("states the angular acceleration a set inertia gives and follows inertia changes", () => {
    const cfg = { ...base, momentOfInertiaKgM2: 6.883 };
    const expected = deriveConstraints(cfg);
    const format = (value: number) => String(quantize(value, 4));
    const code = robotConfigCode(cfg, lang);
    expect(code).toContain(lang === "java" ? `.maxAngularAcceleration(${format(expected.maxAngularAccelerationRadS2)})`
      : `.max_angular_acceleration(${format(expected.maxAngularAccelerationRadS2)})`);
    expect(robotConfigCode({ ...cfg, momentOfInertiaKgM2: 10 }, lang)).not.toBe(code);
  });

  it("exports resolved preset grip even when an inactive custom value is stored", () => {
    const cfg = { ...base, wheelTread: "spikeGrip" as const, autoCof: true, cof: "1.4" };
    expect(robotConfigCode(cfg, lang)).toBe(robotConfigCode({ ...cfg, cof: "1.6" }, lang));
  });

  it.each([null, { label: "SDS MK4i", ratio: "L3" }])("adds positive limits to the existing swerve chain for preset %s", (swervePreset) => {
    const cfg: RobotConfig = { ...base, swervePreset, maxAngularVelocityRadS: 3.2, maxAngularAccelerationRadS2: 7.5 };
    const before = structuredClone(cfg);
    const code = robotConfigCode(cfg, lang);
    const limitsCall = code.slice(code.indexOf(lang === "java" ? ".withLimits(" : ".with_limits("));
    expect(limitsCall).toContain(velocityCall);
    expect(limitsCall).toContain(accelerationCall);
    expect(code).not.toMatch(/\/\/|\/\*|#/);
    expect(cfg).toEqual(before);
  });

  it("sets either limit independently", () => {
    const velocity = robotConfigCode({ ...base, maxAngularVelocityRadS: 3.2 }, lang);
    expect(velocity).toContain(velocityCall);
    expect(velocity).not.toContain(accelerationCall);
    const acceleration = robotConfigCode({ ...base, maxAngularAccelerationRadS2: 7.5 }, lang);
    expect(acceleration).toContain(accelerationCall);
    expect(acceleration).not.toContain(velocityCall);
  });

  it("preserves positive angular values without exporting them for tank", () => {
    const cfg: RobotConfig = { ...base, drivetrainType: "differential", maxAngularVelocityRadS: 3.2, maxAngularAccelerationRadS2: 7.5 };
    expect(robotConfigCode(cfg, lang)).toBe(robotConfigCode({ ...base, drivetrainType: "differential" }, lang));
    expect(cfg.maxAngularVelocityRadS).toBe(3.2);
    expect(cfg.maxAngularAccelerationRadS2).toBe(7.5);
  });

  it.each(["2026", "2027"] as const)("includes angular limits in %s setup exports", (year) => {
    const cfg: RobotConfig = { ...base, maxAngularVelocityRadS: 3.2, maxAngularAccelerationRadS2: 7.5 };
    const setup = robotSetupCode(cfg, lang, year);
    expect(setup.configurationError).toBeNull();
    expect(setup.config).toContain(velocityCall);
    expect(setup.config).toContain(accelerationCall);
    if (lang === "java") {
      expect(setup.imports).toContain("import com.tempo.config.LimitsConfigs;");
      expect(setup.imports).not.toContain("RadiansPerSecond");
    }
  });

  it("rejects invalid angular limits in the config expression and setup", () => {
    for (const value of [-1, NaN, Infinity]) {
      const cfg = { ...base, maxAngularAccelerationRadS2: value };
      expect(robotConfigCode(cfg, lang)).toContain("Configuration unavailable: Angular acceleration");
      const setup = robotSetupCode(cfg, lang, "2026");
      expect(setup.ready).toBe(false);
      expect(setup.configurationError).toContain("Angular acceleration");
      expect(setup.config).toContain("Configuration unavailable: Angular acceleration");
      expect(setup.config).not.toMatch(CONSTANT);
    }
  });
});

describe.each(["swerve", "differential"] as const)("%s robot configuration mass units", (drivetrainType) => {
  it.each(["java", "python", "cpp"] as const)("exports pounds as kilograms in %s", (lang) => {
    const cfg = { ...base, drivetrainType, mass: "135 lbs" };
    const code = robotConfigCode(cfg, lang);
    expect(code).toContain(lang === "java" ? ".withMass(61.235)" : ".with_mass(61.235)");
    expect(code).toBe(robotConfigCode({ ...cfg, mass: "61.23496995 kg" }, lang));
    expect(cfg.mass).toBe("135 lbs");
  });
});

describe.each(["java", "python", "cpp"] as const)("%s hardware precision", (lang) => {
  it.each([["KrakenX60", "Kraken X60"], ["KrakenX60Foc", "Kraken X60 (FOC)"],
    ["Falcon500", "Falcon 500"], ["Falcon500Foc", "Falcon 500 (FOC)"], ["NEOVortex", "NEO Vortex"]])(
    "resolves saved motor key %s identically in calculations and code", (alias, display) => {
      const cfg = { ...base, driveSpeedAt12V: "5.45", mass: "75 kg", slip: "120", cof: "1.2",
        modules: base.modules.map((m, i) => ({ ...m, motor: i ? display : alias, gearing: "5.143", wheel: "0.048 m" })) };
      const canonical = { ...cfg, modules: cfg.modules.map((m) => ({ ...m, motor: display })) };
      expect(deriveConstraints(cfg)).toEqual(deriveConstraints(canonical));
      expect(robotConfigCode(cfg, lang)).toBe(robotConfigCode(canonical, lang));
      expect(robotConfigCode(cfg, lang)).not.toContain("modules differ");
    });
  const radiusMethod = lang === "java" ? "wheelRadius" : "wheel_radius";
  const speedMethod = lang === "java" ? "topSpeed" : "top_speed";
  it("preserves inch-based wheel radii in the generated motor-force model", () => {
    const swerve = robotConfigCode(base, lang);
    expect(swerve).toContain(`.${radiusMethod}(0.0508)`);
    expect(swerve).toContain(".cof(1.1)");
    expect(swerve).not.toContain(`.${speedMethod}(`);
    expect(robotConfigCode({ ...base, drivetrainType: "differential" }, lang))
      .toMatch(/\.motor_?[cC]ount\(2\)\s*\.ratio\(8\.45\)\.wheel_?[rR]adius\(0\.0762\)\.stator_?[cC]urrent_?[lL]imit\(80\)/);
  });
  it("exports measured speed as hardware and chosen speed as a separate trajectory ceiling", () => {
    const cfg = { ...base, mass: "100 kg", slip: "120", cof: "1.2", maxV: "3", driveSpeedAt12V: "5.45",
      modules: base.modules.map((m) => ({ ...m, motor: "Kraken X60", gearing: "5.143", wheel: "0.048 m" })) };
    const derived = deriveConstraints(cfg);
    const defaults = { maxV: 3, maxA: derived.maxAccelerationMps2, maxC: derived.maxCentripetalMps2 };
    const code = robotConfigCode(cfg, lang, defaults);
    expect(code).toContain(`.${radiusMethod}(0.048)`);
    expect(code).toContain(`.${speedMethod}(5.45)`);
    expect(code).toContain(".cof(1.2)");
    expect(code).toContain(lang === "java" ? ".maxVelocity(3)" : ".max_velocity(3)");
    expect(code).toContain(lang === "java" ? ".maxAcceleration(9.618)" : ".max_acceleration(9.618)");
    const faster = robotConfigCode(cfg, lang, { ...defaults, maxV: 4 });
    expect(faster).toContain("9.618");
    expect(faster).toContain(`.${radiusMethod}(0.048)`);
    expect(faster).toContain(`.${speedMethod}(5.45)`);
  });
  it("does not emit runnable configuration for invalid calibration or zero starting effort", () => {
    for (const driveSpeedAt12V of ["invalid", "Infinity", "0", "-1", "0.1"]) {
      const code = robotConfigCode({ ...base, driveSpeedAt12V }, lang);
      expect(code).toContain("Configuration unavailable:");
      expect(code).not.toMatch(CONSTANT);
      expect(code.startsWith(lang === "python" ? "#" : "//")).toBe(true);
    }
  });
});

describe("robotConfigCode: CIM motor maps to each language's real factory", () => {
  it("Java uses DCMotor.getCIM(1)", () => {
    expect(robotConfigCode(cimCfg, "java")).toContain("DCMotor.getCIM(1)");
  });
  it("Python uses DCMotor.CIM(1)", () => {
    expect(robotConfigCode(cimCfg, "python")).toContain("DCMotor.CIM(1)");
  });
  it("C++ uses tempo::DcMotor::cim()", () => {
    expect(robotConfigCode(cimCfg, "cpp")).toContain("tempo::DcMotor::cim()");
  });
});

describe("robotConfigCode: Java", () => {
  it("emits one TempoConfig constant with no separate parts", () => {
    const code = robotConfigCode(base, "java");
    expect(code.startsWith("public static final TempoConfig CONFIG = new TempoConfig()\n")).toBe(true);
    expect(code.match(/;/g)).toHaveLength(1);
    expect(code).not.toMatch(/TempoSwerveConfig|TempoFootprintConfig|TempoTrajectoryConfig|TempoConfig\.of|\breturn\b/);
  });

  it("contains new ModuleConfigs()", () => {
    expect(robotConfigCode(base, "java")).toContain(".withModule(new ModuleConfigs()");
  });

  it("contains DCMotor.getKrakenX60Foc(1)", () => {
    expect(robotConfigCode(base, "java")).toContain("DCMotor.getKrakenX60Foc(1)");
  });

  it("contains .ratio(6.12)", () => {
    expect(robotConfigCode(base, "java")).toContain(".ratio(6.12)");
  });

  it("contains .withMass(", () => {
    expect(robotConfigCode(base, "java")).toContain(".withMass(54)");
  });

  it("contains .withModuleOffsets( with Translation2d entries", () => {
    const code = robotConfigCode(base, "java");
    expect(code).toContain(".withModuleOffsets(");
    expect(code).toContain("new Translation2d(");
  });

  it("puts frame dimensions directly on the config", () => {
    const code = robotConfigCode(base, "java");
    expect(code).toContain(".withFrame(0.66, 0.66)");
    expect(code).not.toContain(".rect(");
  });

  it("emits the frame and one BumperConfigs with its thickness", () => {
    expect(robotConfigCode(base, "java")).toContain(".withFrame(0.66, 0.66)\n    .withBumpers(new BumperConfigs()\n        .thickness(0.083)");
  });

  it.each([["java", "public static final TempoConfig CONFIG = new TempoConfig()", ";"], ["python", "CONFIG = (TempoConfig()", ")"],
    ["cpp", "inline const tempo::TempoConfig kConfig = tempo::TempoConfig{}", ";"]] as const)("writes %s as the constant alone", (language, head, close) => {
    const code = robotConfigCode(base, language);
    expect(code.startsWith(`${head}\n`)).toBe(true);
    expect(code.endsWith(close)).toBe(true);
    expect(code).not.toMatch(/\breturn\b|\bconfigure\(|\bthis\b|\bself\b/);
  });

  it.each(["java", "python", "cpp"] as const)("emits %s configuration without comments", (language) => {
    expect(robotConfigCode(base, language)).not.toMatch(/\/\/|\/\*|#/);
  });

  it("emits the wheel radius, and the velocity only when it is stated", () => {
    const code = robotConfigCode(base, "java");
    expect(code).toContain(".wheelRadius(0.0508)");
    expect(code).not.toContain("maxVelocity");
    const derived = deriveConstraints(base);
    expect(derived.velocityLimitMps).toBeCloseTo(MOTORS["Kraken X60 (FOC)"].freeSpeedRadPerSec / 6.12 * 0.0508, 9);
    expect(robotConfigCode(base, "java", { maxV: derived.velocityLimitMps, maxA: derived.maxAccelerationMps2, maxC: derived.maxCentripetalMps2 }))
      .toContain(".maxVelocity(5.042)");
  });

  it("uses the SDS factory for a saved SDS MK4i preset", () => {
    const cfg: RobotConfig = {
      ...base,
      swervePreset: { label: "SDS MK4i", ratio: "L2" },
      modules: base.modules.map((m) => ({ ...m, gearing: "6.75", wheel: "2 in" })),
    };
    cfg.maxV = String(deriveConstraints(cfg).maxVelocityMps);
    const code = robotConfigCode(cfg, "java");
    expect(code).toMatch(/\.withModule\(SDS\.MK4i\(L2,/);
    expect(code).not.toContain("new ModuleConfigs(");
  });

  it("uses the vendor factories for added WCP, MK5, REV, and Thrifty presets", () => {
    const cases: Array<[RobotConfig["swervePreset"], RegExp]> = [
      [{ label: "WCP Swerve X", ratio: "X2 (11t)" }, /\.withModule\(WCP\.SwerveX\(X2_11T,/],
      [{ label: "SDS MK5n", ratio: "R2" }, /\.withModule\(SDS\.MK5n\(R2,/],
      [{ label: "REV MAXSwerve", ratio: "14T (High)" }, /\.withModule\(REV\.MaxSwerve\(HIGH,/],
      [{ label: "REV MAXSwerve", ratio: "Extra High 2" }, /\.withModule\(REV\.MaxSwerve\(EXTRA_HIGH_2,/],
      [{ label: "Thrifty Swerve", ratio: "13T / 16T" }, /\.withModule\(TTB\.ThriftySwerve\(T13_16,/],
      [{ label: "WCP Swerve X (flipped, gears)", ratio: "X3 (10t)" }, /\.withModule\(WCP\.SwerveXFlipped\(X3_10T,/],
      [{ label: "WCP Swerve X (flipped, belt)", ratio: "6.55:1" }, /\.withModule\(WCP\.SwerveXFlippedBelt\(RATIO_6_55,/],
      [{ label: "SDS MK4i", ratio: "L2+" }, /\.withModule\(SDS\.MK4i\(L2_PLUS,/],
    ];
    for (const [swervePreset, expected] of cases) {
      const hardware = SWERVE_PRESETS.find((p) => p.label === swervePreset!.label)!;
      const ratio = hardware.ratios.find((r) => r.name === swervePreset!.ratio)!;
      const cfg = { ...base, swervePreset, cof: swervePreset!.label === "SDS MK5n" ? "1.1" : "1",
        modules: base.modules.map((m) => ({ ...m, ...presetPatch(hardware, ratio) })) };
      cfg.maxV = String(deriveConstraints(cfg).maxVelocityMps);
      const code = robotConfigCode(cfg, "java");
      expect(code).toMatch(expected);
      expect(code).not.toContain("new ModuleConfigs(");
    }
  });

  it("reaches a module factory from every preset ratio the picker offers", () => {
    for (const hardware of SWERVE_PRESETS) {
      for (const ratio of hardware.ratios) {
        const cfg: RobotConfig = { ...base, swervePreset: { label: hardware.label, ratio: ratio.name },
          cof: ["SDS MK4", "SDS MK4i", "SDS MK4c", "SDS MK5n"].includes(hardware.label) ? "1.1" : "1",
          modules: base.modules.map((module) => ({ ...module, ...presetPatch(hardware, ratio) })) };
        cfg.maxV = String(deriveConstraints(cfg).maxVelocityMps);
        const where = `${hardware.label} ${ratio.name}`;
        const code = robotConfigCode(cfg, "java");
        expect(code, where).toContain(`.withModule(${hardware.factory}(${ratio.member},`);
        expect(code, where).not.toContain("new ModuleConfigs(");
      }
    }
  });

  it("preserves configured velocity and grip overrides instead of substituting factory limits", () => {
    const cfg = { ...base, swervePreset: { label: "SDS MK4i", ratio: "L3" }, maxV: "3 m/s", cof: "0.9" };
    const derived = deriveConstraints(cfg);
    for (const language of ["java", "python", "cpp"] as const) {
      const code = robotConfigCode(cfg, language, { maxV: 3, maxA: derived.maxAccelerationMps2, maxC: derived.maxCentripetalMps2 });
      expect(code).toContain(language === "cpp" ? "tempo::SwerveModules::SDS::MK4i(" : language === "python" ? "SwerveModules.SDS.MK4i(" : "SDS.MK4i(");
      expect(code).toContain(".cof(0.9)");
      expect(code).toContain(language === "java" ? ".maxVelocity(3)" : ".max_velocity(3)");
    }
  });

  it("exports hardware overrides on the tenth-of-a-millimeter and speed grids", () => {
    const cfg: RobotConfig = { ...base, swervePreset: { label: "SDS MK4i", ratio: "L2" },
      modules: base.modules.map((m) => ({ ...m, gearing: "6.75" })) };
    cfg.driveSpeedAt12V = String(deriveConstraints(cfg).maxVelocityMps - 0.001);
    expect(robotConfigCode(cfg, "java")).toContain(`.topSpeed(${quantize(Number(cfg.driveSpeedAt12V))})`);
    const smallWheelChange = { ...cfg, modules: cfg.modules.map((m) => ({ ...m, wheel: "0.0508005 m" })) };
    smallWheelChange.maxV = String(deriveConstraints(smallWheelChange).maxVelocityMps);
    expect(robotConfigCode(smallWheelChange, "java")).not.toContain(".wheelRadius(");
    const wornWheel = { ...cfg, modules: cfg.modules.map((m) => ({ ...m, wheel: "0.0513 m" })) };
    expect(robotConfigCode(wornWheel, "java")).toContain(".wheelRadius(0.0513)");
  });
});

describe.each(["java", "python", "cpp"] as const)("%s module preset overrides", (lang) => {
  const factoryPrefix = lang === "java" ? "" : lang === "python" ? "SwerveModules." : "tempo::SwerveModules::";
  const factoryOf = (factory: string) => `${factoryPrefix}${lang === "cpp" ? factory.replace(".", "::") : factory}(`;
  const speedMethod = lang === "java" ? "topSpeed" : "top_speed";
  const radiusMethod = lang === "java" ? "wheelRadius" : "wheel_radius";

  it("uses the selected factory for every supported module and ratio", () => {
    for (const preset of SWERVE_PRESETS) {
      for (const ratio of preset.ratios) {
        const cfg: RobotConfig = { ...base,
          swervePreset: { label: preset.label, ratio: ratio.name },
          modules: base.modules.map((m) => ({ ...m, ...presetPatch(preset, ratio) })),
        };
        const code = robotConfigCode(cfg, lang);
        expect(code, `${preset.label} ${ratio.name}`).toContain(factoryOf(preset.factory));
        expect(code).not.toMatch(/ModuleConfigs[({]/);
        if (Number(cfg.modules[0].gearing) === quantize(Number(cfg.modules[0].gearing), 4)) expect(code).not.toContain(".ratio(");
        else expect(code).toContain(`.ratio(${quantize(Number(cfg.modules[0].gearing), 4)})`);
        expect(code).not.toContain(`.${radiusMethod}(`);
        expect(code).not.toContain(`.${speedMethod}(`);
      }
    }
  });

  it.each([
    ["spikeGrip", "SPIKE_GRIP", "SpikeGrip", "1.6"],
    ["vexGripV2", "VEX_GRIP_V2", "VexGripV2", "1.916"],
    ["blackNitrile", "BLACK_NITRILE", "BlackNitrile", "1.542"],
  ] as const)("exports named %s tread without a redundant grip override", (wheelTread, javaName, cppName, cof) => {
    const cfg: RobotConfig = { ...base, swervePreset: { label: "SDS MK4i", ratio: "L3" }, wheelTread, cof };
    const before = structuredClone(cfg);
    const code = robotConfigCode(cfg, lang);
    expect(code).toContain(`.tread(${lang === "cpp" ? `tempo::WheelTread::${cppName}` : `WheelTread.${javaName}`})`);
    expect(code).not.toContain(".cof(");
    expect(code).not.toContain(`.${radiusMethod}(`);
    expect(cfg).toEqual(before);
  });

  it("retains tread identity and explicit overrides together", () => {
    const cfg: RobotConfig = { ...base,
      swervePreset: { label: "SDS MK5n", ratio: "R2" },
      wheelTread: "vexGripV2", cof: "1.83", driveSpeedAt12V: "5.45", slip: "120",
      modules: base.modules.map((m) => ({ ...m, motor: "Kraken X60", gearing: "5.143", wheel: "0.048 m" })),
    };
    const code = robotConfigCode(cfg, lang);
    expect(code).toContain(factoryOf("SDS.MK5n"));
    expect(code).toContain(".ratio(5.143)");
    expect(code).toContain(`.${radiusMethod}(0.048)`);
    expect(code).toContain(".tread(");
    expect(code).toContain(".cof(1.83)");
    expect(code).toContain(`.${speedMethod}(5.45)`);
    expect(code.indexOf(".cof(")).toBeGreaterThan(code.indexOf(".tread("));
    expect(code.indexOf(`.${speedMethod}(`)).toBeGreaterThan(code.indexOf(`.${radiusMethod}(`));
  });

  describe.each(["SDS MK5i", "SDS MK5n"])("%s default tread", (label) => {
    const cfg: RobotConfig = { ...base, cof: "1.6", swervePreset: { label, ratio: "R2" },
      modules: base.modules.map((m) => ({ ...m, gearing: "6.03" })) };

    it.each([undefined, "spikeGrip"] as const)("omits redundant tread and grip with selection %s", (wheelTread) => {
      const code = robotConfigCode({ ...cfg, wheelTread }, lang);
      expect(code).toContain(`${factoryPrefix}SDS${lang === "cpp" ? "::" : "."}${label.split(" ")[1]}(`);
      expect(code).not.toContain(".tread(");
      expect(code).not.toContain(".cof(");
    });

    it.each([undefined, "spikeGrip"] as const)("retains a custom grip with selection %s", (wheelTread) => {
      const code = robotConfigCode({ ...cfg, wheelTread, cof: "1.42" }, lang);
      expect(code).not.toContain(".tread(");
      expect(code).toContain(".cof(1.42)");
    });

    it.each([
      ["vexGripV2", "VEX_GRIP_V2", "VexGripV2", "1.916"],
      ["blackNitrile", "BLACK_NITRILE", "BlackNitrile", "1.542"],
    ] as const)("retains the nondefault %s tread and custom grip", (wheelTread, javaName, cppName, cof) => {
      const tread = `.tread(${lang === "cpp" ? `tempo::WheelTread::${cppName}` : `WheelTread.${javaName}`})`;
      const code = robotConfigCode({ ...cfg, wheelTread, cof }, lang);
      expect(code).toContain(tread);
      expect(code).not.toContain(".cof(");
      const customGrip = robotConfigCode({ ...cfg, wheelTread, cof: "1.42" }, lang);
      expect(customGrip).toContain(tread);
      expect(customGrip).toContain(".cof(1.42)");
      expect(customGrip.indexOf(".cof(")).toBeGreaterThan(customGrip.indexOf(tread));
    });
  });

  it.each(["Unknown module", "toString", "constructor", "__proto__"])("keeps numeric hardware for unknown preset %s", (name) => {
    const expected = robotConfigCode({ ...base, swervePreset: null }, lang);
    expect(robotConfigCode({ ...base, swervePreset: { label: name, ratio: "L3" } }, lang)).toBe(expected);
    expect(robotConfigCode({ ...base, swervePreset: { label: "SDS MK4i", ratio: name } }, lang)).toBe(expected);
  });

  it("keeps an explicitly entered speed even when it equals the estimate", () => {
    const cfg: RobotConfig = { ...base, swervePreset: { label: "SDS MK4i", ratio: "L3" } };
    cfg.driveSpeedAt12V = String(deriveConstraints(cfg).maxVelocityMps);
    expect(robotConfigCode(cfg, lang)).toContain(`.${speedMethod}(`);
  });

  it.each(["swerve", "differential"] as const)("exports the named coefficient for custom %s hardware", (drivetrainType) => {
    const cfg: RobotConfig = { ...base, drivetrainType, swervePreset: null, wheelTread: "vexGripV2", cof: "1.916" };
    const tread = lang === "cpp" ? "tempo::WheelTread::VexGripV2" : "WheelTread.VEX_GRIP_V2";
    const named = lang === "cpp" ? `.cof(tempo::wheel_tread_cof(${tread}))` : `.cof(${tread}.cof())`;
    const code = robotConfigCode(cfg, lang);
    if (drivetrainType === "swerve") {
      expect(code).toContain(`.tread(${tread})`);
      expect(code).not.toContain(".cof(");
    } else {
      expect(code).toContain(named);
    }
    const customGrip = robotConfigCode({ ...cfg, cof: "1.6" }, lang);
    expect(customGrip).toContain(".cof(1.6)");
    expect(customGrip).not.toContain(named);
  });
});

describe("robotConfigCode: Python", () => {
  it.each([true, false])("uses the RobotPy NEO factory with preset=%s", (withPreset) => {
    const cfg: RobotConfig = { ...base,
      swervePreset: withPreset ? { label: "SDS MK4i", ratio: "L3" } : null,
      modules: base.modules.map((module) => ({ ...module, motor: "NEO" })),
    };
    const code = robotConfigCode(cfg, "python");
    expect(code).toContain("DCMotor.NEO(1)");
    expect(code).not.toContain("DCMotor.neo(1)");
  });

  it("emits one TempoConfig constant with no separate parts", () => {
    const code = robotConfigCode(base, "python");
    expect(code.startsWith("CONFIG = (TempoConfig()\n")).toBe(true);
    expect(code).not.toMatch(/TempoSwerveConfig|TempoFootprintConfig|TempoTrajectoryConfig|TempoConfig\.of|\breturn\b/);
  });

  it("contains ModuleConfigs()", () => {
    expect(robotConfigCode(base, "python")).toContain(".with_module(ModuleConfigs()");
  });

  it("contains DCMotor.krakenX60FOC(1) (real RobotPy API)", () => {
    // real RobotPy API is krakenX60FOC, not kraken_x60_foc
    expect(robotConfigCode(base, "python")).toContain("DCMotor.krakenX60FOC(1)");
  });

  it("contains .ratio( on the module", () => {
    expect(robotConfigCode(base, "python")).toContain(".ratio(6.12)");
  });

  it("does not reduce the motor itself with .withReduction( or .with_reduction(", () => {
    expect(robotConfigCode(base, "python")).not.toMatch(/\.with_?[rR]eduction\(/);
  });

  it("does not contain .mass_kg( (no such builder method in config.py)", () => {
    // mass is passed as the second positional arg to .module(), not as a separate .mass_kg() call
    expect(robotConfigCode(base, "python")).not.toContain(".mass_kg(");
  });

  it("emits .with_mass( as its own call", () => {
    const code = robotConfigCode(base, "python");
    expect(code).toContain(".with_mass(54)");
  });

  it("contains .with_module_offsets( varargs (the call takes four positions, not a list)", () => {
    const code = robotConfigCode(base, "python");
    expect(code).toContain(".with_module_offsets(");
    expect(code).not.toContain(".with_module_offsets([");
  });

  it("emits plain tuple offsets (not Translation2d objects)", () => {
    // with_module_offsets accepts plain tuples
    const code = robotConfigCode(base, "python");
    expect(code).not.toContain("Translation2d(");
    // tuples are emitted as (x, y) pairs
    expect(code).toMatch(/\(\s*[\d.]+,\s*[\d.]+\)/);
  });

  it("puts frame dimensions directly on the config", () => {
    const code = robotConfigCode(base, "python");
    expect(code).toContain(".with_frame(0.66, 0.66)");
    expect(code).not.toContain(".rect(");
  });

  it("emits the wheel radius, and the velocity only when it is stated", () => {
    const code = robotConfigCode(base, "python");
    expect(code).toContain(".wheel_radius(0.0508)");
    expect(code).not.toContain("max_velocity");
    const derived = deriveConstraints(base);
    expect(robotConfigCode(base, "python", { maxV: derived.velocityLimitMps, maxA: derived.maxAccelerationMps2, maxC: derived.maxCentripetalMps2 }))
      .toContain(".max_velocity(5.042)");
  });

  it("matches the Python config chain", () => {
    const code = robotConfigCode(base, "python");
    expect(code).toMatch(/\.with_module\(ModuleConfigs\(\)\n\s*\.motor\(DCMotor\.krakenX60FOC\(1\)\)\.ratio\(6\.12\)\n\s*\.wheel_radius\(0\.0508\)/);
    expect(code).toContain(".with_frame(0.66, 0.66)\n    .with_bumpers(BumperConfigs()");
    expect(code).not.toContain("mass_kg");
    expect(code).toMatch(CONSTANT);
  });
});

describe("robotConfigCode: C++", () => {
  it("emits one TempoConfig constant with no separate parts", () => {
    const code = robotConfigCode(base, "cpp");
    expect(code.startsWith("inline const tempo::TempoConfig kConfig = tempo::TempoConfig{}\n")).toBe(true);
    expect(code.match(/;/g)).toHaveLength(1);
    expect(code).not.toMatch(/TempoSwerveConfig|TempoFootprintConfig|TempoTrajectoryConfig|TempoConfig::of|\breturn\b/);
  });

  it("contains tempo::ModuleConfigs{}", () => {
    expect(robotConfigCode(base, "cpp")).toContain("tempo::ModuleConfigs{}");
  });

  it("contains tempo::DcMotor::kraken_x60_foc() (real C++ API)", () => {
    // real C++ API is tempo::DcMotor::kraken_x60_foc(), not DCMotor::GetKrakenX60Foc
    expect(robotConfigCode(base, "cpp")).toContain("tempo::DcMotor::kraken_x60_foc()");
  });

  it("contains .ratio(", () => {
    const code = robotConfigCode(base, "cpp");
    expect(code).toContain(".ratio(6.12)");
    expect(code).not.toContain(".with_reduction(");
  });

  it("contains .with_module( and .with_mass( calls", () => {
    const code = robotConfigCode(base, "cpp");
    expect(code).toMatch(/\.with_module\(tempo::ModuleConfigs\{\}/);
    expect(code).toContain(".with_mass(54)");
  });

  it("emits the frame and one BumperConfigs with its thickness", () => {
    expect(robotConfigCode(base, "cpp")).toContain(".with_frame(0.66, 0.66)\n    .with_bumpers(tempo::BumperConfigs{}\n        .thickness(0.083)");
  });

  it("puts frame dimensions directly on the config", () => {
    const code = robotConfigCode(base, "cpp");
    expect(code).toContain(".with_frame(0.66, 0.66)");
    expect(code).not.toContain("::Rect(");
  });

  it("emits a concrete correct line", () => {
    // wheel radius: 2 in = 0.0508 m.
    const code = robotConfigCode(base, "cpp");
    expect(code).toContain(".wheel_radius(0.0508)");
  });
});

describe("robotConfigCode shared module hardware", () => {
  it.each(["java", "python", "cpp"] as const)("blocks mismatched hardware in %s", (lang) => {
    const before = structuredClone(differModules);
    const code = robotConfigCode(differModules, lang);
    expect(code).toContain("Configuration unavailable: Module hardware differs");
    expect(code).not.toMatch(CONSTANT);
    expect(differModules).toEqual(before);
    expect(robotConfigCode(sameModules, lang)).toMatch(CONSTANT);
  });
});

// footprintConfigCode

describe("footprintConfigCode: Java uniform (not per-corner)", () => {
  it("writes the frame and bumper calls", () => {
    expect(footprintConfigCode(sameModules, "java")).toBe(".withFrame(0.66, 0.66)\n.withBumpers(new BumperConfigs().thickness(0.083))");
  });

  it("sets uniform thickness in one call", () => {
    const code = footprintConfigCode(sameModules, "java");
    expect(code).toContain(".thickness(0.083)");
    expect(code).not.toMatch(/\.(?:front|back|left|right)Thickness\(/);
  });

  it("square style: no corner calls (defaults are already square)", () => {
    const code = footprintConfigCode(sameModules, "java");
    expect(code).not.toContain("Corner.FRONT_LEFT");
    expect(code).not.toMatch(/Corners?\(/);
  });

  it("sets uniform rounded corners in one call", () => {
    const uniformRound: RobotConfig = {
      ...sameModules,
      bumper: { ...sameModules.bumper, style: "round", radius: "1 in", perCorner: false },
    };
    const code = footprintConfigCode(uniformRound, "java");
    expect(code).toContain(".roundCorners(0.025)");
    expect(code).not.toContain(".roundCorner(");
  });

  it("ends on its last call without a build step", () => {
    const code = footprintConfigCode(sameModules, "java");
    expect(code.endsWith(")")).toBe(true);
    expect(code).not.toContain(".build()");
  });
});

describe("footprintConfigCode: Java per-corner", () => {
  it("contains Corner.FRONT_LEFT (real API, not Corner.FL)", () => {
    const code = footprintConfigCode(perCornerCfg, "java");
    expect(code).toContain("Corner.FRONT_LEFT");
    expect(code).not.toContain("Corner.FL");
  });

  it("leaves square front-right and back-right corners at their default", () => {
    expect(footprintConfigCode(perCornerCfg, "java")).not.toMatch(/Corner\.(FRONT_RIGHT|BACK_RIGHT)/);
  });

  it("contains Corner.BACK_LEFT", () => {
    expect(footprintConfigCode(perCornerCfg, "java")).toContain("Corner.BACK_LEFT");
  });

  it("states each corner's style and size", () => {
    // perCornerCfg: fl=round(1 in=0.0254m), fr=square, bl=chamfer, br=square
    const code = footprintConfigCode(perCornerCfg, "java");
    expect(code).toContain(".roundCorner(Corner.FRONT_LEFT, 0.025)");
    expect(code).toContain(".chamferCorner(Corner.BACK_LEFT, 0.025)");
    expect(code).not.toContain(".squareCorner(");
  });

  it("sets individual bumper corners directly", () => {
    const code = footprintConfigCode(perCornerCfg, "java");
    expect(code).toContain(".roundCorner(");
    expect(code).not.toContain(".roundCorners(");
  });

  it("ends the mixed-corner calls without a build step", () => {
    const code = footprintConfigCode(perCornerCfg, "java");
    expect(code.endsWith(")")).toBe(true);
    expect(code).not.toContain(".build()");
  });
});

describe("footprintConfigCode: Python", () => {
  it("writes the frame and bumper calls", () => {
    expect(footprintConfigCode(base, "python")).toContain(".with_frame(0.66, 0.66)\n.with_bumpers(BumperConfigs()");
  });

  it("per-corner: contains Corner.FRONT_LEFT (real Python API)", () => {
    const code = footprintConfigCode(perCornerCfg, "python");
    expect(code).toContain("Corner.FRONT_LEFT");
    expect(code).not.toContain("Corner.FL");
  });

  it("per-corner: states each corner's style and size", () => {
    const code = footprintConfigCode(perCornerCfg, "python");
    expect(code).toContain(".round_corner(Corner.FRONT_LEFT, 0.025)");
    expect(code).toContain(".chamfer_corner(Corner.BACK_LEFT, 0.025)");
  });

  it("uniform square: no corner calls (defaults are already square)", () => {
    const code = footprintConfigCode(sameModules, "python");
    expect(code).not.toContain("Corner.FRONT_LEFT");
    expect(code).not.toMatch(/corners?\(/);
  });
});

describe("footprintConfigCode: C++", () => {
  it("writes the frame and bumper calls", () => {
    expect(footprintConfigCode(base, "cpp")).toContain(".with_frame(0.66, 0.66)\n.with_bumpers(tempo::BumperConfigs{}");
  });

  it("per-corner: contains tempo::Corner::FrontLeft (real C++ API)", () => {
    const code = footprintConfigCode(perCornerCfg, "cpp");
    expect(code).toContain("tempo::Corner::FrontLeft");
    expect(code).not.toContain("tempo::Corner::FL");
  });

  it("per-corner: states each corner's style and size", () => {
    const code = footprintConfigCode(perCornerCfg, "cpp");
    expect(code).toContain(".round_corner(tempo::Corner::FrontLeft, 0.025)");
    expect(code).toContain(".chamfer_corner(tempo::Corner::BackLeft, 0.025)");
  });

  it("uniform square: no corner calls (defaults are already square)", () => {
    const code = footprintConfigCode(sameModules, "cpp");
    expect(code).not.toContain("tempo::Corner::FrontLeft");
    expect(code).not.toMatch(/corners?\(/);
  });

  it("ends on its last call without a build step", () => {
    const code = footprintConfigCode(sameModules, "cpp");
    expect(code.endsWith(")")).toBe(true);
    expect(code).not.toContain(".build()");
  });
});

describe("robotConfigCode: differential drivetrain", () => {
  const tank: RobotConfig = { ...base, drivetrainType: "differential" };

  it("Java emits a TankConfigs chain with .withMass, not a module config", () => {
    const code = robotConfigCode(tank, "java");
    expect(code).toContain(".withTank(new TankConfigs()\n");
    expect(code).toMatch(/\.left\(new TankSideConfigs\(\)\s*\.motor\(DCMotor\.getKrakenX60Foc\(1\)\)\.motorCount\(2\)\s*\.ratio\(8\.45\)/);
    expect(code).toMatch(/\.right\(new TankSideConfigs\(\)\s*\.motor\(DCMotor\.getKrakenX60Foc\(1\)\)\.motorCount\(2\)\s*\.ratio\(8\.45\)/);
    expect(code).toContain(".withMass(54)");
    expect(code).not.toContain("ModuleConfigs");
    expect(code).toMatch(CONSTANT);
  });

  it("Python emits TankConfigs with TankSideConfigs and the RobotPy DCMotor factory", () => {
    const code = robotConfigCode(tank, "python");
    expect(code).toContain(".with_tank(TankConfigs()\n");
    expect(code).toMatch(/\.left\(TankSideConfigs\(\)\s*\.motor\(DCMotor\.krakenX60FOC\(1\)\)\.motor_count\(2\)\s*\.ratio\(8\.45\)/);
    expect(code).toMatch(CONSTANT);
  });

  it("C++ emits tempo::TankConfigs with brace-initialized sides", () => {
    const code = robotConfigCode(tank, "cpp");
    expect(code).toContain(".with_tank(tempo::TankConfigs{}\n");
    expect(code).toMatch(/\.left\(tempo::TankSideConfigs\{\}\s*\.motor\(tempo::DcMotor::kraken_x60_foc\(\)\)\.motor_count\(2\)\s*\.ratio\(8\.45\)/);
    expect(code).toMatch(CONSTANT);
  });
});

describe("generation cost", () => {
  it("derives the drivetrain constraints once per configuration", async () => {
    const derive = await import("../deriveConstraints");
    const spy = vi.spyOn(derive, "deriveConstraints");
    for (const language of ["java", "python", "cpp"] as const) {
      spy.mockClear();
      robotConfigCode(base, language);
      expect(spy.mock.calls.length, language).toBe(1);
    }
    const hardware = SWERVE_PRESETS[0];
    const ratio = hardware.ratios[0];
    const preset = { ...base, swervePreset: { label: hardware.label, ratio: ratio.name }, cof: "1",
      modules: base.modules.map((m) => ({ ...m, ...presetPatch(hardware, ratio) })) };
    preset.maxV = String(deriveConstraints(preset).maxVelocityMps);
    spy.mockClear();
    robotConfigCode(preset, "java");
    expect(spy.mock.calls.length, "java preset").toBe(1);
    spy.mockRestore();
  });
});

describe.each(["java", "python", "cpp"] as const)("%s generated code formatting", (lang) => {
  const preset: RobotConfig = {
    ...perCornerCfg,
    swervePreset: { label: "SDS MK5n", ratio: "R2" },
    wheelTread: "vexGripV2", cof: "1.83", driveSpeedAt12V: "5.45", slip: "120",
    modules: base.modules.map((module) => ({
      ...module, motor: "Kraken X60", gearing: "5.143", wheel: "0.048 m",
    })),
  };
  const cases: Array<[string, RobotConfig]> = [
    ["preset", preset],
    ["custom", { ...perCornerCfg, swervePreset: null }],
    ["differential", { ...perCornerCfg, drivetrainType: "differential" }],
  ];

  it.each(cases)("formats %s hardware with four-space indentation and attached closers", (_name, cfg) => {
    const code = robotConfigCode(cfg, lang);
    expect(code).toMatch(CONSTANT);
    expect(code).not.toMatch(/\t|[ \t]+$/m);
    expect(code).not.toMatch(/^\s*\)+;?[ \t]*$/m);
    expect(code).not.toMatch(/^\s*(?:(?:final\s+)?(?:ModuleConfigs|auto)\s+)?module\s*=/m);
    expect(code).not.toMatch(/with_?[mM]odule\(\s*module\s*\)/);
    for (const line of code.split("\n")) {
      expect(line.length, line).toBeLessThanOrEqual(100);
      expect(line.match(/^ */)![0].length % 4, line).toBe(0);
    }
  });

  it("keeps the preset factory and ordered overrides inline in the module builder", () => {
    const code = robotConfigCode(preset, lang);
    const head = lang === "java" ? ".withModule(SDS.MK5n(R2, DCMotor.getKrakenX60(1), 120)"
      : lang === "python" ? ".with_module(SwerveModules.SDS.MK5n(SwerveModules.SdsMk5Gear.R2, DCMotor.krakenX60(1), 120)"
        : ".with_module(tempo::SwerveModules::SDS::MK5n(\n            tempo::SwerveModules::SdsMk5Gear::R2, tempo::DcMotor::kraken_x60(), 120.0)";
    const tread = lang === "cpp" ? "tempo::WheelTread::VexGripV2" : "WheelTread.VEX_GRIP_V2";
    const radius = lang === "java" ? "wheelRadius" : "wheel_radius";
    const speed = lang === "java" ? "topSpeed" : "top_speed";
    // a row past the line width wraps between its calls.
    expect(code.replace(/\)\n +\./g, ").")).toContain(`${head.replace(/\)$/, ")")}.ratio(5.143).${radius}(0.048).tread(${tread}).cof(1.83).${speed}(5.45))`);
    expect(code).toContain(`${head}\n        .ratio(5.143).${radius}(0.048).tread(${tread}).cof(1.83)`);
  });

  it("nests the custom module builder under its call", () => {
    const code = robotConfigCode({ ...base, swervePreset: null }, lang);
    const head = lang === "java" ? ".withModule(new ModuleConfigs()"
      : lang === "python" ? ".with_module(ModuleConfigs()" : ".with_module(tempo::ModuleConfigs{}";
    const radius = lang === "java" ? "wheelRadius" : "wheel_radius";
    expect(code).toContain(`${head}\n        .motor(`);
    expect(code).toContain(`).ratio(6.12)\n        .${radius}(0.0508)`);
  });

  it("nests both differential sides and their motor arguments inside the tank builder", () => {
    const code = robotConfigCode({ ...base, drivetrainType: "differential" }, lang);
    const builder = lang === "java" ? ".withTank(new TankConfigs()"
      : lang === "python" ? ".with_tank(TankConfigs()" : ".with_tank(tempo::TankConfigs{}";
    const sideType = lang === "java" ? "new TankSideConfigs()"
      : lang === "python" ? "TankSideConfigs()" : "tempo::TankSideConfigs{}";
    const motor = lang === "java" ? "DCMotor.getKrakenX60Foc(1)"
      : lang === "python" ? "DCMotor.krakenX60FOC(1)" : "tempo::DcMotor::kraken_x60_foc()";
    const side = lang === "java" ? `${sideType}\n            .motor(${motor}).motorCount(2)\n            .ratio(8.45).wheelRadius(0.0762).statorCurrentLimit(80)`
      : `${sideType}\n            .motor(${motor}).motor_count(2)\n            .ratio(8.45).wheel_radius(0.0762).stator_current_limit(80)`;
    expect(code).toContain(`${builder}\n        .left(${side})\n        .right(${side})\n`);
  });
});

describe("robotConfigCode: mecanum", () => {
  const mecanum = (patch: Partial<RobotConfig> = {}): RobotConfig => ({ ...structuredClone(base), drivetrainType: "mecanum", mecanumWheelOffsets: true, ...patch });
  const defaults = { maxV: 3, maxA: 4, maxC: 5 };

  it("leaves wheel offsets out until they are set, so the core takes k from the footprint", () => {
    for (const lang of ["java", "python", "cpp"] as const) {
      const code = robotConfigCode(mecanum({ strafeEfficiency: "0.7", mecanumWheelOffsets: false }), lang, defaults);
      expect(code).toMatch(/MecanumConfigs(?:\(\)|\{\})\n\s*\.strafe_?[eE]fficiency\(0\.7\)|MecanumConfigs(?:\(\)|\{\})\.strafe_?[eE]fficiency\(0\.7\)/);
      expect(code).not.toMatch(/wheel_?[oO]ffsets/);
      expect(robotConfigCode(mecanum({ mecanumWheelOffsets: undefined }), lang, defaults)).not.toMatch(/wheel_?[oO]ffsets/);
    }
    expect(robotSetupCode(mecanum({ mecanumWheelOffsets: false }), "java", "2026", defaults).imports).not.toContain("Translation2d");
  });

  it("emits the Java mecanum call with wheel offsets and keeps every limit in its limits", () => {
    const code = robotConfigCode(mecanum({ strafeEfficiency: "0.7" }), "java", defaults);
    expect(code).toContain([
      ".withMecanum(new MecanumConfigs()",
      "        .strafeEfficiency(0.7)",
      "        .wheelOffsets(",
      "            new Translation2d(0.279, 0.279),",
      "            new Translation2d(0.279, -0.279),",
      "            new Translation2d(-0.279, 0.279),",
      "            new Translation2d(-0.279, -0.279)))",
    ].join("\n"));
    expect(code).toMatch(CONSTANT);
    expect(code).toMatch(/\.withLimits\(new LimitsConfigs\(\)\n {8}\.maxVelocity\(3\)\.maxAcceleration\(4\)\.maxCentripetal\(5\)\n {8}\.maxAngularVelocity\([\d.]+\)\.maxAngularAcceleration\([\d.]+\)\);/);
    expect(code).not.toMatch(/ModuleConfigs|DCMotor|withMass/);
  });

  it("omits the library default strafe efficiency", () => {
    for (const lang of ["java", "python", "cpp"] as const) {
      const code = robotConfigCode(mecanum({ strafeEfficiency: "0.8" }), lang, defaults);
      expect(code).not.toMatch(/strafe_?[eE]fficiency/);
      expect(code).toMatch(/wheel_?[oO]ffsets/);
    }
  });

  it("emits Python and C++ spellings", () => {
    const python = robotConfigCode(mecanum({ strafeEfficiency: "0.75" }), "python", defaults);
    expect(python).toContain(".with_mecanum(MecanumConfigs()\n        .strafe_efficiency(0.75)\n        .wheel_offsets((0.279, 0.279),");
    expect(python).toMatch(/\.max_centripetal\(5\)\n {8}\.max_angular_velocity\([\d.]+\)/);
    const cpp = robotConfigCode(mecanum({ strafeEfficiency: "0.75" }), "cpp", defaults);
    expect(cpp).toContain(".with_mecanum(tempo::MecanumConfigs{}\n        .strafe_efficiency(0.75)\n        .wheel_offsets({{0.279, 0.279},");
    expect(cpp).toMatch(/\.max_centripetal\(5\)\n {8}\.max_angular_velocity\([\d.]+\)/);
    expect(robotSetupCode(mecanum(), "cpp", "2026", defaults).imports).toContain("#include <tempo/TempoConfig.h>");
    expect(robotSetupCode(mecanum(), "python", "2026", defaults).imports).toContain("    MecanumConfigs,");
  });

  it("derives trajectory limits from the wheel hardware when no path defaults are set", () => {
    const config = mecanum();
    const derived = deriveConstraints(config);
    const code = robotConfigCode(config, "java");
    expect(code).toContain(`.maxVelocity(${quantize(derived.velocityLimitMps, 3)})`);
    expect(derived.velocityLimitMps).toBe(deriveConstraints(base).velocityLimitMps);
  });

  it("reports an out-of-range strafe efficiency instead of generating code", () => {
    for (const strafeEfficiency of ["0", "1.2", "fast"]) {
      expect(robotConfigCode(mecanum({ strafeEfficiency }), "java", defaults)).toBe(
        "// Configuration unavailable: Strafe efficiency must be greater than 0 and at most 1.");
    }
  });
});

describe.each(["java", "python", "cpp"] as const)("%s drive supply current limit", (lang) => {
  const wither = lang === "java" ? ".supplyCurrentLimit(50)" : ".supply_current_limit(50)";
  const preset = (): RobotConfig => ({ ...base, swervePreset: { label: "SDS MK4i", ratio: "L3" } });

  it("chains the supply limit onto a constructed module", () => {
    const code = robotConfigCode({ ...base, supplyCurrentLimit: "50" }, lang);
    expect(code).not.toContain("Configuration unavailable");
    expect(code).toContain(`.cof(1.1)${wither})`);
  });

  it("writes the supply limit as a preset factory's fourth argument", () => {
    const code = robotConfigCode({ ...preset(), supplyCurrentLimit: "50" }, lang);
    expect(code).toContain(lang === "java" ? "SDS.MK4i(L3, DCMotor.getKrakenX60Foc(1), 80, 50)"
      : lang === "python" ? "SwerveModules.SDS.MK4i(SwerveModules.SdsMk4iGear.L3, DCMotor.krakenX60FOC(1), 80, 50)"
        : "tempo::SwerveModules::SdsMk4iGear::L3, tempo::DcMotor::kraken_x60_foc(), 80.0, 50.0)");
    expect(code).not.toContain(wither);
  });

  it("generates unchanged code when the supply limit is blank or absent", () => {
    for (const config of [base, preset()]) {
      const expected = robotConfigCode(config, lang);
      for (const supplyCurrentLimit of ["", "  "]) {
        expect(robotConfigCode({ ...config, supplyCurrentLimit }, lang)).toBe(expected);
      }
      expect(expected).not.toMatch(/supply/);
    }
  });

  it("leaves derived scalar limits unchanged", () => {
    expect(deriveConstraints({ ...base, supplyCurrentLimit: "40" })).toEqual(deriveConstraints(base));
  });

  it("states no supply limit for mecanum or tank drives", () => {
    for (const drivetrainType of ["mecanum", "differential"] as const) {
      const config = { ...base, drivetrainType, supplyCurrentLimit: "50" };
      expect(robotConfigCode(config, lang)).toBe(robotConfigCode({ ...config, supplyCurrentLimit: undefined }, lang));
    }
  });

  it("reports an invalid supply limit instead of generating code", () => {
    for (const supplyCurrentLimit of ["0", "-5", "lots"]) {
      expect(robotConfigCode({ ...base, supplyCurrentLimit }, lang)).toContain(
        "Configuration unavailable: Supply current limit must be blank or a positive finite number in amps.");
    }
  });
});

describe("Java drive supply current binding", () => {
  it("emits the bound reference on the module", () => {
    const config = bindRobotConstant({ ...base, supplyCurrentLimit: "50" }, "supplyCurrentLimit",
      { expression: "frc.robot.DriveConstants.supplyLimit", value: 50 });
    expect(robotConfigCode(config, "java")).toContain(".supplyCurrentLimit(frc.robot.DriveConstants.supplyLimit)");
    expect(robotSetupCode(config, "java", "2026").imports).not.toContain("Amps");
    for (const language of ["cpp", "python"] as const) expect(robotConfigCode(config, language)).toContain(".supply_current_limit(50)");
  });
});

describe("the 12 V speed of a module or tank with no measured speed", () => {
  // the motor model's free speed at the wheel for what the code states: the bindings warn
  // that a supplied 12 V speed above it makes the derived acceleration optimistic.
  const freeSpeed = (motor: string, gearing: number, radius: number) => MOTORS[motor].freeSpeedRadPerSec / gearing * radius;
  // a tank states its speed, and with no connected project it comes from the slowest model a supported release has
  const statedFreeSpeed = (motor: string, gearing: number, radius: number) => statedFreeSpeedRadPerSec(motor) / gearing * radius;
  const custom = (motor: string, wheel: string): RobotConfig => ({ ...base, swervePreset: null,
    modules: base.modules.map((module) => ({ ...module, motor, gearing: "5.9", wheel })) });
  const tank = (motor: string): RobotConfig => ({ ...base, drivetrainType: "differential", trackWidth: "22 in",
    differential: { left: { motor, count: 2, gearing: "8.45", wheel: "3 in" }, right: { motor, count: 1, gearing: "10.71", wheel: "2 in" } } });
  const statedSpeed = (code: string) => Number(/\.top_?[sS]peed\(([\d.]+)\)/.exec(code)![1]);

  it.each(Object.keys(MOTORS))("is at most the free speed of %s for the stated gearing and radius", (motor) => {
    for (const wheel of ["1.9 in", "2 in", "1.95 in", "0.0508 m", "3.87 in"]) {
      const config = quantizeDocument(custom(motor, wheel));
      const code = robotConfigCode(config, "python");
      expect(code, `${motor} ${wheel}`).not.toContain(".top_speed(");
      const radius = Number(/\.wheel_radius\(([\d.]+)\)/.exec(code)![1]);
      expect(runtimeDriveSpeedAt12V(config), `${motor} ${wheel}`).toBeCloseTo(freeSpeed(motor, 5.9, radius), 9);
    }
    const code = robotConfigCode(tank(motor), "python");
    const sides = [...code.matchAll(/\.ratio\(([\d.]+)\)\.wheel_radius\(([\d.]+)\)/g)]
      .map((side) => statedFreeSpeed(motor, Number(side[1]), Number(side[2])));
    const speed = statedSpeed(code);
    expect(sides).toHaveLength(2);
    expect(speed).toBeLessThanOrEqual(Math.min(...sides));
    expect(speed).toBeGreaterThan(Math.min(...sides) - 0.001);
  });

  it("states a default tank's speed under the Kraken X60 (FOC) free speed of every supported WPILib release", () => {
    // WPILib 2027.0.0-alpha-8 has the motor at 5785 rpm, 5.463 m/s behind 8.45:1 on 3 in wheels. The
    // library warns at every start about a stated speed above that, as the 2026 model's 5.477 m/s is.
    const config: RobotConfig = { ...base, drivetrainType: "differential" };
    for (const language of ["java", "python", "cpp"] as const) {
      const speed = statedSpeed(robotConfigCode(config, language));
      expect(speed).toBe(5.462);
      expect(speed).toBeLessThanOrEqual(5785 * Math.PI / 30 / 8.45 * 0.0762);
    }
    expect(runtimeDriveSpeedAt12V(config)).toBe(5.462);
    setProjectWpilib("2026.2.1");
    try {
      expect(statedSpeed(robotConfigCode(config, "java"))).toBe(5.477);
    } finally {
      setProjectWpilib(null);
    }
  });

  it.each(["2027.0.0-alpha-8", "2027.0.0a8"])("follows the Kraken X60 models of a connected project on %s", (release) => {
    // WPILib 2027.0.0-alpha-8 lowered the X60 FOC free speed and raised the X60's.
    const stated = (motor: string) => statedSpeed(robotConfigCode(tank(motor), "python"));
    setProjectWpilib("2026.2.1");
    const before = { foc: stated("Kraken X60 (FOC)"), plain: stated("Kraken X60"), neo: stated("NEO") };
    setProjectWpilib(release);
    try {
      for (const motor of ["Kraken X60 (FOC)", "Kraken X60"]) {
        const free = projectDriveMotor(motor).freeSpeedRadPerSec;
        const limit = Math.min(free / 8.45 * 0.0762, free / 10.71 * 0.0508);
        expect(stated(motor), motor).toBeLessThanOrEqual(limit);
        expect(stated(motor), motor).toBeGreaterThan(limit - 0.001);
        expect(runtimeDriveSpeedAt12V(tank(motor))).toBe(stated(motor));
      }
      expect(stated("Kraken X60 (FOC)")).toBeLessThan(before.foc);
      expect(stated("Kraken X60")).toBeGreaterThan(before.plain);
      expect(stated("NEO")).toBe(before.neo);
    } finally {
      setProjectWpilib(null);
    }
  });

  it.each(["2027.0.0-alpha-8", "2027.0.0a8"])("plans a custom swerve module with the Kraken X60 models of a connected project on %s", (release) => {
    setProjectWpilib(release);
    try {
      for (const motor of ["Kraken X60 (FOC)", "Kraken X60"]) {
        const limit = projectDriveMotor(motor).freeSpeedRadPerSec / 5.9 * 0.0508;
        expect(runtimeDriveSpeedAt12V(custom(motor, "2 in")), motor).toBeLessThanOrEqual(limit);
        expect(runtimeDriveSpeedAt12V(custom(motor, "2 in")), motor).toBeGreaterThan(limit - 0.001);
      }
    } finally {
      setProjectWpilib(null);
    }
  });

  it("is the same number in every language, and the one the preview plans with", () => {
    const config = tank("Kraken X60");
    const speed = statedSpeed(robotConfigCode(config, "python"));
    expect(statedSpeed(robotConfigCode(config, "java"))).toBe(speed);
    expect(statedSpeed(robotConfigCode(config, "cpp"))).toBe(speed);
    expect(runtimeDriveSpeedAt12V(config)).toBe(speed);
  });

  it("keeps a measured speed as entered", () => {
    const config = { ...custom("Kraken X60 (FOC)", "2 in"), driveSpeedAt12V: "4.8 m/s" };
    const code = robotConfigCode(config, "python");
    expect(code).toContain(".wheel_radius(0.0508)");
    expect(code).toContain(".top_speed(4.8)");
    expect(robotConfigCode({ ...tank("NEO"), driveSpeedAt12V: "2.5 m/s" }, "java")).toContain(".topSpeed(2.5).trackWidth(0.559)");
  });
});
