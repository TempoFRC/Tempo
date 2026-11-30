import { describe, expect, it } from "vitest";
import { DEFAULT_ROBOT, type RobotConfig } from "../robot/robotStore";
import { robotSetupCode } from "../robot/code/robotSetupCode";
import { importedPathLimits, pathLimitsForCode } from "../robot/defaultLimits";
import type { Placement } from "../robotCode/where";
import { setupFileSource } from "../robotCode/projectFiles";
import { discoverRobotConfig } from "./configSource";

type Language = "java" | "python" | "cpp";
const LANGUAGES: Language[] = ["java", "python", "cpp"];
const robot = (): RobotConfig => structuredClone(DEFAULT_ROBOT);
const place: Placement = { file: "TempoSetup", path: "TempoSetup", spot: "file", className: "TempoSetup", packageName: "frc.robot" };
const calculated = { maxV: 4, maxA: 3, maxC: 5, autoPathLimits: true };
const file = (config: RobotConfig, language: Language) => setupFileSource(config, language, "2026", place, pathLimitsForCode(calculated, config)).text;
const chain = (config: RobotConfig, language: Language) => robotSetupCode(config, language, "2026", pathLimitsForCode(calculated, config)).config;
const read = (text: string, language: Language, current = robot()) => discoverRobotConfig(text, language, current)!;

/** the source with `line` added as its own chain line after the call that sets the frame. */
function withLine(text: string, language: Language, line: string): string {
  const frame = language === "java" ? /^( *)\.withFrame\(.*$/m : /^( *)\.with_frame\(.*$/m;
  return text.replace(frame, (found, indent: string) => `${found}\n${indent}${line}`);
}

const LIVE: Record<Language, string> = {
  java: ".withPID(kP::get, kRotationP::get)",
  python: ".with_pid(k_p.get, k_rotation_p.get)",
  cpp: ".with_pid([&] { return kP.Get(); }, [&] { return kRotationP.Get(); })",
};
const UNKNOWN: Record<Language, string> = {
  java: ".withTelemetry(Telemetry.verbose())",
  python: ".with_telemetry(Telemetry.verbose())",
  cpp: ".with_telemetry(Telemetry::Verbose())",
};
const mass = (language: Language, value: number) => language === "java" ? `.withMass(${value})` : `.with_mass(${value})`;

describe("reading a config chain", () => {
  it.each(LANGUAGES)("reads every setting of a tuned %s robot and writes it back the same", (language) => {
    const config = robot();
    config.swervePreset = { label: "SDS MK5n", ratio: "R2" };
    config.wheelTread = "spikeGrip";
    Object.assign(config, { autoCof: false, cof: "1.45", slip: "80", supplyCurrentLimit: "60", driveSpeedAt12V: "4.62 m/s", mass: "56.7 kg", obstacleMarginM: 0.06 });
    config.modules = config.modules.map((module) => ({ ...module, gearing: "6.03", wheel: "0.0495 m" }));
    config.bumper = { ...config.bumper, front: "0.089 m", back: "0.083 m", left: "0.083 m", right: "0.083 m", style: "round", radius: "0.025 m" };
    config.tuning = {
      pid: { translation: { p: 9, i: 0, d: 0.1 }, rotation: { p: 7, i: 0, d: 0.05 } },
      toleranceM: 0.03, toleranceRad: 2 * Math.PI / 180, lagS: 0.02,
      measured: { maxVelocity: 4.6, maxAcceleration: 9, maxDeceleration: 10, maxAngularVelocity: 9.5, maxAngularAcceleration: 30,
        acceleration: [{ speed: 1, acceleration: 8.1 }, { speed: 2.2, acceleration: 5.9 }],
        turning: [{ speed: 0.6, rate: 9.1, acceleration: 34 }], lag: 0.04, steeringLag: 0.03 },
      planning: { preplanAhead: 3, inBackground: false, warmWhileDisabled: false },
      replanning: { drift: 0.25, rate: 20, blend: 0.2, openingFirst: true, mode: "new" },
      terrain: { defaultCap: 2.5, caps: [{ id: "bumpLeft", mps: 2 }, { id: "trench", mps: 1.5 }] },
      gamePack: "rebuilt-2026",
    };
    const found = read(file(config, language), language);
    expect(found.config.tuning).toEqual(config.tuning);
    expect(found.config.keptCode).toBeUndefined();
    expect(found.config.supplyCurrentLimit).toBe("60");
    expect(found.config.slip).toBe("80");
    expect(chain(found.config, language)).toBe(chain(config, language));
  });

  it.each(LANGUAGES)("reads %s calls in any order", (language) => {
    const config = robot();
    config.tuning = { lagS: 0.03, gamePack: "rebuilt-2026" };
    const text = chain(config, language);
    const lines = text.split("\n");
    const calls: string[] = [];
    for (const line of lines.slice(1)) {
      if (/^    \./.test(line)) calls.push(line); else calls[calls.length - 1] += `\n${line}`;
    }
    const close = language === "python" ? ")" : ";";
    calls[calls.length - 1] = calls.at(-1)!.slice(0, -1);
    const reversed = [...calls].reverse().join("\n");
    const found = read(`${lines[0]}\n${reversed}${close}\n`, language);
    expect(found.config.keptCode).toBeUndefined();
    expect(found.config.tuning).toEqual(config.tuning);
    // the team's order stays.
    expect(chain(found.config, language)).toBe(`${lines[0]}\n${reversed}${close}`);
  });

  it("reads Java units", () => {
    const text = `public static final TempoConfig CONFIG = new TempoConfig()
    .withModule(SDS.MK4i(L3, DCMotor.getKrakenX60Foc(1), Amps.of(70), Amps.of(45)).wheelRadius(Inches.of(1.95)).topSpeed(FeetPerSecond.of(15)))
    .withModuleOffsets(new Translation2d(Inches.of(11), Inches.of(11)), new Translation2d(Inches.of(11), Inches.of(-11)), new Translation2d(Inches.of(-11), Inches.of(11)), new Translation2d(Inches.of(-11), Inches.of(-11)))
    .withMass(Pounds.of(120))
    .withFrame(Inches.of(26), Inches.of(28))
    .withBumpers(new BumperConfigs().thickness(Inches.of(3)).roundCorners(Centimeters.of(2.5)))
    .withLimits(new LimitsConfigs().maxVelocity(FeetPerSecond.of(12)).maxAngularVelocity(DegreesPerSecond.of(360)))
    .withTolerance(Centimeters.of(2), Degrees.of(4))
    .withLag(Milliseconds.of(40))
    .withObstacleMargin(Inches.of(2))
    .withReplanning(new ReplanningConfigs().drift(Centimeters.of(30)).rate(Hertz.of(25)).blend(Milliseconds.of(150)))
    .withTerrain(new TerrainConfigs().defaultCap(FeetPerSecond.of(8)));
`;
    const { config, defaults } = read(text, "java");
    expect(config.keptCode).toBeUndefined();
    expect(config.slip).toBe("70");
    expect(config.supplyCurrentLimit).toBe("45");
    expect(Number.parseFloat(config.modules[0].wheel)).toBeCloseTo(0.0495, 4);
    expect(Number.parseFloat(config.driveSpeedAt12V!)).toBeCloseTo(4.572, 3);
    expect(Number.parseFloat(config.mass)).toBeCloseTo(54.431, 3);
    expect(Number.parseFloat(config.drivetrain.length)).toBeCloseTo(0.711, 3);
    expect(Number.parseFloat(config.bumper.front)).toBeCloseTo(0.076, 3);
    expect(Number.parseFloat(config.bumper.radius)).toBeCloseTo(0.025, 3);
    expect(defaults).toEqual({ maxV: 3.658 });
    expect(config.maxAngularVelocityRadS).toBeCloseTo(2 * Math.PI, 3);
    expect(config.tuning!.toleranceM).toBeCloseTo(0.02, 6);
    expect(config.tuning!.toleranceRad).toBeCloseTo(4 * Math.PI / 180, 6);
    expect(config.tuning!.lagS).toBeCloseTo(0.04, 6);
    expect(config.obstacleMarginM).toBeCloseTo(0.051, 3);
    expect(config.tuning!.replanning).toEqual({ drift: expect.closeTo(0.3, 6), rate: 25, blend: expect.closeTo(0.15, 6) });
    expect(config.tuning!.terrain!.defaultCap).toBeCloseTo(2.4384, 4);
  });

  it("reads C++ unit literals", () => {
    const text = `inline const tempo::TempoConfig kConfig = tempo::TempoConfig{}
    .with_module(tempo::SwerveModules::SDS::MK4i(tempo::SwerveModules::SdsMk4iGear::L3, tempo::DcMotor::kraken_x60_foc(), 70_A, 45_A).wheel_radius(1.95_in))
    .with_module_offsets({{11_in, 11_in}, {11_in, -11_in}, {-11_in, 11_in}, {-11_in, -11_in}})
    .with_mass(120_lb)
    .with_frame(26_in, 28_in)
    .with_bumpers(tempo::BumperConfigs{}.thickness(3_in))
    .with_limits(tempo::LimitsConfigs{}.max_velocity(3.5_mps).max_acceleration(8.5_mps_sq).max_angular_velocity(9.5_rad_per_s))
    .with_tolerance(2_cm, 4_deg)
    .with_lag(40_ms)
    .with_replanning(tempo::ReplanningConfigs{}.rate(25_Hz));
`;
    const { config, defaults } = read(text, "cpp");
    expect(config.keptCode).toBeUndefined();
    expect(config.slip).toBe("70");
    expect(config.supplyCurrentLimit).toBe("45");
    expect(Number.parseFloat(config.mass)).toBeCloseTo(54.431, 3);
    expect(Number.parseFloat(config.drivetrain.length)).toBeCloseTo(0.711, 3);
    expect(Number.parseFloat(config.modules[1].y)).toBeCloseTo(-0.279, 3);
    expect(defaults).toEqual({ maxV: 3.5, maxA: 8.5 });
    expect(config.maxAngularVelocityRadS).toBe(9.5);
    expect(config.tuning!.toleranceRad).toBeCloseTo(4 * Math.PI / 180, 6);
    expect(config.tuning!.lagS).toBeCloseTo(0.04, 6);
    expect(config.tuning!.replanning).toEqual({ rate: 25 });
  });

  it("reads Python unit converters", () => {
    const text = `CONFIG = (TempoConfig()
    .with_module(SwerveModules.SDS.MK4i(SwerveModules.SdsMk4iGear.L3, DCMotor.krakenX60FOC(1), 70, 45).wheel_radius(units.inchesToMeters(1.95)))
    .with_module_offsets((units.inchesToMeters(11), units.inchesToMeters(11)), (units.inchesToMeters(11), -units.inchesToMeters(11)), (-units.inchesToMeters(11), units.inchesToMeters(11)), (-units.inchesToMeters(11), -units.inchesToMeters(11)))
    .with_mass(units.lbsToKilograms(120))
    .with_frame(units.inchesToMeters(26), units.feetToMeters(2))
    .with_bumpers(BumperConfigs().thickness(units.inchesToMeters(3)))
    .with_tolerance(0.02, math.radians(4)))
`;
    const { config } = read(text, "python");
    expect(config.keptCode).toBeUndefined();
    expect(Number.parseFloat(config.mass)).toBeCloseTo(54.431, 3);
    expect(Number.parseFloat(config.drivetrain.length)).toBeCloseTo(0.61, 2);
    expect(Number.parseFloat(config.modules[3].x)).toBeCloseTo(-0.279, 3);
    expect(config.tuning!.toleranceRad).toBeCloseTo(4 * Math.PI / 180, 6);
  });

  it.each(LANGUAGES)("reads a %s supply limit from the fourth argument or the wither, and writes the fourth argument", (language) => {
    const preset = { ...robot(), supplyCurrentLimit: "50" };
    const text = file(preset, language);
    expect(text).toContain(language === "cpp" ? "60.0, 50.0)" : "60, 50)");
    expect(read(text, language).config.supplyCurrentLimit).toBe("50");
    const withWither = file(robot(), language).replace(language === "cpp" ? "60.0)" : "60)", `${language === "cpp" ? "60.0)" : "60)"}${language === "java" ? ".supplyCurrentLimit(40)" : ".supply_current_limit(40)"}`);
    const found = read(withWither, language);
    expect(found.config.supplyCurrentLimit).toBe("40");
    expect(found.config.keptCode).toBeUndefined();
    // the team's call keeps its place, and a change edits the value in it.
    expect(chain(found.config, language)).toContain(language === "java" ? ".supplyCurrentLimit(40)" : ".supply_current_limit(40)");
    const moved = language === "java" ? ".supplyCurrentLimit(45)" : language === "cpp" ? ".supply_current_limit(45.0)" : ".supply_current_limit(45)";
    expect(chain({ ...found.config, supplyCurrentLimit: "45" }, language)).toContain(moved);
  });

  it("leaves a calculated limit calculated when only some are stated", () => {
    const text = file(robot(), "java").replace(/\.withFrame\(.*\)/, (frame) => `${frame}\n        .withLimits(new LimitsConfigs().maxAcceleration(6))`);
    const found = read(text, "java");
    expect(found.defaults).toEqual({ maxA: 6 });
    expect(importedPathLimits(found.defaults, calculated, found.config).autoPathLimits).toEqual({ maxV: true, maxA: false, maxC: true });
  });
});

describe("hand-added chain lines", () => {
  for (const language of LANGUAGES) {
    it(`keeps a live supplier in ${language} through edit, save and edit`, () => {
      // the team adds a live supplier and a call Tempo has no setting for.
      const first = withLine(withLine(file(robot(), language), language, LIVE[language]), language, UNKNOWN[language]);
      const adopted = read(first, language);
      expect(adopted.config.tuning?.pid).toBeUndefined();
      expect(adopted.config.keptCode![language]!.calls.map((call) => call.text)).toEqual([UNKNOWN[language], LIVE[language]]);
      // a GUI edit writes the file again with both lines.
      const edited = { ...adopted.config, mass: "60 kg" };
      const second = file(edited, language);
      expect(second).toContain(LIVE[language]);
      expect(second).toContain(UNKNOWN[language]);
      expect(second).toContain(mass(language, 60));
      // the team edits a value by hand; the lines stay, and the value is read.
      const third = second.replace(mass(language, 60), mass(language, 61));
      const again = read(third, language, edited);
      expect(again.config.mass).toBe("61 kg");
      expect(again.config.keptCode![language]!.calls.map((call) => call.text).sort()).toEqual([LIVE[language], UNKNOWN[language]].sort());
      // another GUI edit, then a read of what it wrote, changes nothing.
      const fourth = file({ ...again.config, slip: "75" }, language);
      expect(fourth).toContain(LIVE[language]);
      expect(fourth).toContain(UNKNOWN[language]);
      const settled = read(fourth, language, { ...again.config, slip: "75" });
      expect(chain(settled.config, language)).toBe(chain({ ...again.config, slip: "75" }, language));
    });

    it(`keeps comments and unread builder members in ${language}`, () => {
      const limit = language === "cpp" ? ".max_velocity([&] { return kMax.Get(); })" : language === "python" ? ".max_velocity(k_max.get)" : ".maxVelocity(kMax::get)";
      const accel = language === "java" ? ".maxAcceleration(7)" : ".max_acceleration(7)";
      const head = language === "java" ? "new LimitsConfigs()" : language === "python" ? "LimitsConfigs()" : "tempo::LimitsConfigs{}";
      const call = `${language === "java" ? ".withLimits" : ".with_limits"}(${head}${limit}${accel})`;
      const mark = language === "python" ? "#" : "//";
      const text = withLine(withLine(file(robot(), language), language, call), language, `${mark} tuned at the shop`);
      const found = read(text, language);
      expect(found.defaults).toEqual({ maxA: 7 });
      const limits = importedPathLimits(found.defaults, calculated, found.config);
      const written = setupFileSource({ ...found.config, mass: "55 kg" }, language, "2026", place, pathLimitsForCode(limits, found.config)).text;
      expect(written).toContain(limit);
      expect(written).toContain(accel);
      expect(written).toContain(`${mark} tuned at the shop`);
      expect(read(written, language).defaults).toEqual({ maxA: 7 });
    });

    it(`keeps a trailing comment on its line in ${language}`, () => {
      const mark = language === "python" ? "#" : "//";
      const frame = language === "java" ? /(\.withFrame\([^\n]*\))/ : /(\.with_frame\([^\n]*\))/;
      const text = file(robot(), language).replace(frame, `$1 ${mark} measured`);
      const written = file({ ...read(text, language).config, slip: "65" }, language);
      expect(written).toMatch(new RegExp(`\\.with_?[fF]rame\\([^\\n]*\\) ${mark} measured\\n`));
      expect(read(written, language).config.keptCode![language]!.calls).toHaveLength(1);
    });

    it(`keeps a line that ends the ${language} chain in a comment compilable`, () => {
      const mark = language === "python" ? "#" : "//";
      const adopted = read(withLine(file(robot(), language), language, `${mark} last`), language);
      const moved = { ...adopted.config, keptCode: { [language]: { imports: [], calls: [{ group: null, name: "", text: `${mark} last`, after: "withGamePack" }] } } };
      const code = chain(moved, language);
      expect(code.split("\n").at(-2)!.trim()).toBe(`${mark} last`);
      expect(code.split("\n").at(-1)).toBe(language === "python" ? ")" : ";");
    });

    it(`does not block on a value it can't use in ${language}`, () => {
      const text = file(robot(), language).replace(mass(language, 54), mass(language, -1));
      const found = read(text, language);
      expect(found.config.mass).toBe(DEFAULT_ROBOT.mass);
      expect(chain(found.config, language)).toContain(mass(language, -1));
    });
  }

  it("keeps imports the kept lines use", () => {
    const java = `import frc.robot.util.Tunable;\nimport frc.robot.Unused;\n${withLine(file(robot(), "java"), "java", ".withPID(Tunable.kP::get, Tunable.kR::get)")}`;
    const found = read(java, "java");
    expect(found.config.keptCode!.java!.imports).toEqual(["import frc.robot.util.Tunable;"]);
    expect(robotSetupCode(found.config, "java", "2026").imports).toContain("import frc.robot.util.Tunable;");
    const python = `from robot.tunables import k_p, k_r\n${withLine(file(robot(), "python"), "python", ".with_pid(k_p.get, k_r.get)")}`;
    expect(read(python, "python").config.keptCode!.python!.imports).toEqual(["from robot.tunables import k_p, k_r"]);
  });

  it("keeps each language's lines apart", () => {
    const java = read(withLine(file(robot(), "java"), "java", LIVE.java), "java");
    expect(chain(java.config, "python")).not.toContain("kP");
    const python = read(withLine(file(java.config, "python"), "python", LIVE.python), "python", java.config);
    expect(python.config.keptCode!.java!.calls[0].text).toBe(LIVE.java);
    expect(python.config.keptCode!.python!.calls[0].text).toBe(LIVE.python);
  });

  it("holds a custom outline in place of the frame and bumpers", () => {
    const text = file(robot(), "java").replace(/\.withFrame\(.*\)\n\s*\.withBumpers\(.*\)/, ".withFootprint(RobotFootprint.circle(0.45))");
    const found = read(text, "java");
    const code = chain(found.config, "java");
    expect(code).toContain(".withFootprint(RobotFootprint.circle(0.45))");
    expect(code).not.toMatch(/withFrame|withBumpers/);
  });

  it("keeps a multi-line call's own layout", () => {
    const call = ".withPID(\n    kTranslation::get,\n    kRotation::get)";
    const text = withLine(file(robot(), "java"), "java", call.replaceAll("\n", "\n        "));
    const found = read(text, "java");
    expect(found.config.keptCode!.java!.calls[0].text).toBe(call);
    expect(file(found.config, "java")).toContain(".withPID(\n            kTranslation::get,\n            kRotation::get)");
  });
});

describe("the team's units", () => {
  const set = (language: Language, name: string) => language === "java" ? name : name.replace(/[A-Z]/g, (letter) => `_${letter.toLowerCase()}`);
  /** a source with the frame and mass in the team's units. */
  const UNITS: Record<Language, { frame: (w: string, l: string) => string; mass: (v: string) => string; inches: (v: number) => string; pounds: (v: number) => string; head: string }> = {
    java: { frame: (w, l) => `.withFrame(${w}, ${l})`, mass: (v) => `.withMass(${v})`, inches: (v) => `Inches.of(${v})`, pounds: (v) => `Pounds.of(${v})`, head: "import static edu.wpi.first.units.Units.Inches;\nimport static edu.wpi.first.units.Units.Pounds;\n" },
    python: { frame: (w, l) => `.with_frame(${w}, ${l})`, mass: (v) => `.with_mass(${v})`, inches: (v) => `units.inchesToMeters(${v})`, pounds: (v) => `units.lbsToKilograms(${v})`, head: "from wpimath import units\n" },
    cpp: { frame: (w, l) => `.with_frame(${w}, ${l})`, mass: (v) => `.with_mass(${v})`, inches: (v) => `${v}_in`, pounds: (v) => `${v}_lb`, head: "#include <units/length.h>\n#include <units/mass.h>\n" },
  };
  const teamFile = (language: Language) => {
    const u = UNITS[language];
    return u.head + file(robot(), language)
      .replace(mass(language, 54), u.mass(u.pounds(120)))
      .replace(language === "java" ? ".withFrame(0.66, 0.66)" : ".with_frame(0.66, 0.66)", u.frame(u.inches(28), u.inches(26)));
  };

  for (const language of LANGUAGES) {
    const u = UNITS[language];
    it(`leaves ${language} values the GUI did not change byte for byte`, () => {
      const found = read(teamFile(language), language);
      expect(found.config.keptCode).toBeUndefined();
      expect(Number.parseFloat(found.config.mass)).toBeCloseTo(54.431, 3);
      const written = file({ ...found.config, slip: "75" }, language);
      expect(written).toContain(u.mass(u.pounds(120)));
      expect(written).toContain(u.frame(u.inches(28), u.inches(26)));
    });

    it(`keeps the unit of a changed ${language} value`, () => {
      const found = read(teamFile(language), language);
      const written = file({ ...found.config, mass: "125 lb" }, language);
      expect(written).toContain(u.mass(u.pounds(125)));
      expect(written).toContain(u.frame(u.inches(28), u.inches(26)));
      const again = read(written, language, { ...found.config, mass: "125 lb" });
      expect(Number.parseFloat(again.config.mass)).toBeCloseTo(56.699, 3);
    });

    it(`changes one value of a ${language} line with several`, () => {
      const found = read(teamFile(language), language);
      const edited = { ...found.config, drivetrain: { ...found.config.drivetrain, width: "30 in" } };
      const written = file(edited, language);
      expect(written).toContain(u.frame(u.inches(30), u.inches(26)));
      expect(written).toContain(u.mass(u.pounds(120)));
      // the team edits the other value by hand, then the GUI changes something else.
      const byHand = written.replace(u.inches(26), u.inches(27));
      const second = read(byHand, language, edited);
      expect(Number.parseFloat(second.config.drivetrain.length)).toBeCloseTo(0.686, 3);
      const third = file({ ...second.config, slip: "70" }, language);
      expect(third).toContain(u.frame(u.inches(30), u.inches(27)));
      expect(third).toContain(u.mass(u.pounds(120)));
    });

    it(`goes back to the team's text when a ${language} value returns`, () => {
      const found = read(teamFile(language), language);
      const moved = file({ ...found.config, mass: "60 kg" }, language);
      expect(moved).not.toContain(u.pounds(120));
      expect(file({ ...found.config }, language)).toContain(u.mass(u.pounds(120)));
    });

    it(`keeps a changed ${language} negative offset in the team's unit`, () => {
      const source = file(robot(), language);
      const y = language === "java" ? "new Translation2d(0.279, -0.279)" : language === "python" ? "(0.279, -0.279)" : "{0.279, -0.279}";
      const inches = language === "java" ? `new Translation2d(${u.inches(11)}, ${u.inches(-11)})`
        : language === "python" ? `(${u.inches(11)}, -${u.inches(11)})` : `{${u.inches(11)}, -${u.inches(11)}}`;
      const found = read(u.head + source.replace(y, inches), language);
      const modules = found.config.modules.map((module) => module.id === "FR" ? { ...module, y: "-12 in" } : module);
      const written = file({ ...found.config, modules }, language);
      expect(written).toContain(language === "java" ? u.inches(-12) : language === "python" ? `-${u.inches(12)}` : "-12_in");
      expect(written).toContain(u.inches(11));
    });

    it(`keeps the imports a ${language} unit uses`, () => {
      const found = read(teamFile(language), language);
      const imports = robotSetupCode({ ...found.config, slip: "75" }, language, "2026").imports;
      for (const line of u.head.trim().split("\n")) expect(imports).toContain(line);
    });
  }

  it("writes SI for a unit expression it can't convert, without losing the value", () => {
    const source = file(robot(), "java").replace(".withMass(54)", ".withMass(Pounds.of(100) )").replace(".withFrame(0.66, 0.66)", ".withFrame(Units.inchesToMeters(13) * 2, 0.66)");
    const found = read(source, "java");
    expect(file({ ...found.config, slip: "75" }, "java")).toContain("Units.inchesToMeters(13) * 2");
    const edited = { ...found.config, drivetrain: { ...found.config.drivetrain, width: "0.7 m" } };
    expect(file(edited, "java")).toContain(".withFrame(0.7, 0.66)");
    expect(set("java", "withMass")).toBe("withMass");
  });

  it("keeps every spelling of a number that did not move, across languages' forms", () => {
    const java = file(robot(), "java").replace(".withMass(54)", ".withMass(54.0)");
    expect(file(read(java, "java").config, "java")).toContain(".withMass(54.0)");
    const pid = withLine(file(robot(), "java"), "java", ".withPID(new PIDConstants(5.0), new PIDConstants(3.0, 0.1))");
    const found = read(pid, "java");
    expect(found.config.tuning!.pid).toEqual({ translation: { p: 5, i: 0, d: 0 }, rotation: { p: 3, i: 0, d: 0.1 } });
    expect(file({ ...found.config, slip: "75" }, "java")).toContain(".withPID(new PIDConstants(5.0), new PIDConstants(3.0, 0.1))");
  });
});

describe("RobotPy's unit spellings", () => {
  const setup = (config: RobotConfig, year: "2026" | "2027") => robotSetupCode(config, "python", year, pathLimitsForCode(calculated, config), { respell: true }).config;
  const source = (write: (value: number) => string) => `from wpimath import units\n${file(robot(), "python").replace(".with_frame(0.66, 0.66)", `.with_frame(${write(28)}, ${write(26)})`)}`;

  it.each([
    ["inchesToMeters", "inches_to_meters", 0.711],
    ["feetToMeters", "feet_to_meters", 8.534],
  ])("reads %s and %s as the same length", (camelName, snakeName, meters) => {
    for (const name of [camelName, snakeName]) {
      const found = read(source((value) => `units.${name}(${value})`), "python");
      expect(found.config.keptCode).toBeUndefined();
      expect(Number.parseFloat(found.config.drivetrain.width)).toBeCloseTo(meters, 3);
    }
  });

  it("reads the mass and angle converters in both spellings", () => {
    for (const [lbs, degrees] of [["lbsToKilograms", "degreesToRadians"], ["lbs_to_kilograms", "degrees_to_radians"]]) {
      const text = withLine(file(robot(), "python").replace(".with_mass(54)", `.with_mass(units.${lbs}(120))`), "python", `.with_tolerance(0.02, units.${degrees}(4))`);
      const found = read(`from wpimath import units\n${text}`, "python");
      expect(found.config.keptCode).toBeUndefined();
      expect(Number.parseFloat(found.config.mass)).toBeCloseTo(54.431, 3);
      expect(found.config.tuning!.toleranceRad).toBeCloseTo(4 * Math.PI / 180, 6);
    }
  });

  it("writes the whole line in the spelling of the project's year", () => {
    const found = read(source((value) => `units.inchesToMeters(${value})`), "python");
    const edited = { ...found.config, drivetrain: { ...found.config.drivetrain, width: "30 in" } };
    expect(setup(edited, "2026")).toContain(".with_frame(units.inchesToMeters(30), units.inchesToMeters(26))");
    expect(setup(edited, "2027")).toContain(".with_frame(units.inches_to_meters(30), units.inches_to_meters(26))");
    const snake = read(source((value) => `units.inches_to_meters(${value})`), "python");
    const moved = { ...snake.config, drivetrain: { ...snake.config.drivetrain, width: "30 in" } };
    expect(setup(moved, "2027")).toContain(".with_frame(units.inches_to_meters(30), units.inches_to_meters(26))");
    expect(setup(moved, "2026")).toContain(".with_frame(units.inchesToMeters(30), units.inchesToMeters(26))");
    expect(setup({ ...snake.config, slip: "70" }, "2027")).toContain(".with_frame(units.inches_to_meters(28), units.inches_to_meters(26))");
  });
});

describe("tunable gains", () => {
  const TUNABLE_GAINS: Record<Language, string> = {
    java: ".withTunablePID(() -> new PIDConstants(kP.get(), 0, 0), () -> new PIDConstants(kR.get(), 0, 0))",
    python: ".with_tunable_pid(lambda: PIDConstants(k_p.get(), 0, 0), lambda: PIDConstants(k_r.get(), 0, 0))",
    cpp: ".with_tunable_pid([&] { return tempo::PidConstants{kP.Get(), 0, 0}; }, [&] { return tempo::PidConstants{kR.Get(), 0, 0}; })",
  };
  const plain = (language: Language) => language === "java" ? ".withPID(new PIDConstants(9, 0, 0), new PIDConstants(7, 0, 0))"
    : language === "python" ? ".with_pid(PIDConstants(9, 0, 0), PIDConstants(7, 0, 0))" : ".with_pid(tempo::PidConstants{9, 0, 0}, tempo::PidConstants{7, 0, 0})";

  it.each(LANGUAGES)("keeps a %s withTunablePID line through edit, save and edit", (language) => {
    const tuned = { ...robot(), tuning: { pid: { translation: { p: 8, i: 0, d: 0.1 }, rotation: { p: 6, i: 0, d: 0 } } } };
    const found = read(withLine(file(robot(), language), language, TUNABLE_GAINS[language]), language, tuned);
    expect(found.config.keptCode![language]!.calls.map((call) => call.text)).toEqual([TUNABLE_GAINS[language]]);
    expect(found.config.tuning?.pid).toEqual(tuned.tuning.pid);
    const written = file({ ...found.config, mass: "60 kg" }, language);
    expect(written).toContain(TUNABLE_GAINS[language]);
    expect(written).not.toMatch(/\.with_?[pP][iI][dD]\(/);
    const again = read(written.replace(mass(language, 60), mass(language, 61)), language, { ...found.config, mass: "60 kg" });
    expect(again.config.mass).toBe("61 kg");
    expect(file(again.config, language)).toContain(TUNABLE_GAINS[language]);
  });

  it.each(LANGUAGES)("keeps a %s withPID that sits beside withTunablePID", (language) => {
    const text = withLine(withLine(file(robot(), language), language, TUNABLE_GAINS[language]), language, plain(language));
    const found = read(text, language);
    const written = file({ ...found.config, slip: "70" }, language);
    expect(written).toContain(plain(language));
    expect(written).toContain(TUNABLE_GAINS[language]);
  });
});
