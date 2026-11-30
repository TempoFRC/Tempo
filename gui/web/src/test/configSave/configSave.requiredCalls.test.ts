import { describe, expect, it, vi } from "vitest";
vi.mock("../../features/robot/constantStore", async (original) => ({ ...(await original<typeof import("../../features/robot/constantStore")>()),
  readConnectedConstants: vi.fn(async () => null), sourceConstantValues: vi.fn(() => ({})) }));
import { javaName, parseStatement, withStatement } from "../../features/robot/code/chainSyntax";
import { robotSetupCode } from "../../features/robot/code/robotSetupCode";
import { respellForYear } from "../../features/robot/code/yearSpelling";
import { pathLimitsForCode } from "../../features/robot/defaultLimits";
import { checkConfigSave, ConfigSaveError } from "../../features/robotCode/configGuard";
import { withConfigBlock } from "../../features/robotCode/setupBlock";
import { changeWpilibYear } from "../../features/robotCode/writtenFiles";
import { checkReadBack, disk, installFlow, pathOf, robot, setHome, setupFile, useRobotStore, useSettingsStore, writeCodeFileNow, writeRobotProject } from "./flowHarness";
import { edit, file, frame, M, mass, O, read, type L } from "./harness";

const LANGUAGES: L[] = ["java", "python", "cpp"];
const REQUIRED = ["withModule", "withModuleOffsets", "withMass", "withFrame"];

/** the statement with one call taken out. */
function without(statement: string, lang: L, name: string): string {
  const call = parseStatement(statement, lang)!.calls.find((entry) => javaName(entry.name) === name)!;
  let start = call.start;
  while (start > 0 && /\s/.test(statement[start - 1])) start--;
  return statement.slice(0, start) + statement.slice(call.end);
}

describe.each(LANGUAGES)("%s: a write missing a required call", (lang) => {
  const s = read(file(lang, [M[lang], O[lang], mass(lang, 54), frame(lang)]), lang);
  const limits = pathLimitsForCode({ ...s.limits, autoPathLimits: true }, s.cfg);
  const made = robotSetupCode(s.cfg, lang, "2026", limits);
  const note = lang === "python" ? "# team file\n" : "// team file\n";
  const holder = lang === "python" ? "OTHER = 1\n" : "class Holder {\n  int x = 1;\n};\n";
  const check = (before: string | null, after: string, extra: { block?: boolean; replaces?: boolean } = {}) =>
    () => checkConfigSave({ file: "Setup", lang, year: "2026", config: s.cfg, limits, before, after, block: false, edit: null, ...extra });

  it("passes with every call there, on each write path", () => {
    expect(check(null, made.config)).not.toThrow();
    expect(check(made.config, made.config, { replaces: true })).not.toThrow();
    expect(check(note, note + made.config)).not.toThrow();
    expect(check(holder, withConfigBlock(holder, lang, made.imports, made.config), { block: true })).not.toThrow();
  });

  it.each(REQUIRED)("refuses a text without %s, on each write path", (name) => {
    const dropped = without(made.config, lang, name);
    expect(check(null, dropped)).toThrow(ConfigSaveError);
    expect(check(made.config, dropped, { replaces: true })).toThrow(ConfigSaveError);
    expect(check(note, note + dropped)).toThrow(ConfigSaveError);
    expect(check(holder, withConfigBlock(holder, lang, made.imports, dropped), { block: true })).toThrow(ConfigSaveError);
    expect(check(null, dropped)).toThrow(name === "withMass" ? (lang === "java" ? ".withMass" : ".with_mass") : /Change \./);
  });

  it("refuses a text without a path limit a set inertia states", () => {
    const heavy = edit(s, { momentOfInertiaKgM2: 7 } as never);
    const heavyLimits = pathLimitsForCode({ ...heavy.limits, autoPathLimits: true }, heavy.cfg);
    const text = robotSetupCode({ ...heavy.cfg, writtenCode: undefined }, lang, "2026", heavyLimits).config;
    const member = lang === "java" ? /\.maxAngularAcceleration\([^)]*\)/ : /\.max_angular_acceleration\([^)]*\)/;
    expect(text).toMatch(member);
    const config = { ...heavy.cfg, writtenCode: undefined };
    const run = (after: string) => () => checkConfigSave({ file: "Setup", lang, year: "2026", config, limits: heavyLimits, before: null, after, block: false, edit: null });
    expect(run(text)).not.toThrow();
    expect(run(text.replace(member, ""))).toThrow(ConfigSaveError);
  });

  it("still lets a team's statement leave out a setting the GUI hasn't changed", () => {
    const source = file(lang, [M[lang], O[lang], frame(lang)]);
    const team = edit(read(source, lang), { obstacleMarginM: 0.2 });
    const teamLimits = pathLimitsForCode({ ...team.limits, autoPathLimits: true }, team.cfg);
    const saved = robotSetupCode(team.cfg, lang, "2026", teamLimits);
    expect(saved.config).not.toMatch(/\.with_?[Mm]ass\(/);
    expect(() => checkConfigSave({ file: "Setup", lang, year: "2026", config: team.cfg, limits: teamLimits, before: source, after: withStatement(source, lang, saved.config)!, block: false, edit: saved.edit })).not.toThrow();
  });

  it("refuses when the GUI changed a setting the text still leaves out", () => {
    const source = file(lang, [M[lang], O[lang], frame(lang)]);
    const team = edit(read(source, lang), { mass: "61 kg" });
    const teamLimits = pathLimitsForCode({ ...team.limits, autoPathLimits: true }, team.cfg);
    expect(() => checkConfigSave({ file: "Setup", lang, year: "2026", config: team.cfg, limits: teamLimits, before: source, after: source, block: false, edit: null })).toThrow(ConfigSaveError);
  });
});

describe("an aliased Python unit import across a change of year", () => {
  installFlow();
  const CASES = [["2026", "2027", "inchesToMeters", "inches_to_meters"], ["2027", "2026", "inches_to_meters", "inchesToMeters"]] as const;

  it.each(CASES)("%s -> %s translates the name and keeps the alias", (_from, to, name, next) => {
    expect(respellForYear(`from wpimath.units import ${name} as inches\n`, "python", to)).toBe(`from wpimath.units import ${next} as inches\n`);
    expect(respellForYear(`from wpimath.units import (\n    ${name} as inches,  # frame\n    lbsToKilograms as pounds,\n)\n`, "python", to))
      .toBe(`from wpimath.units import (\n    ${next} as inches,  # frame\n    ${to === "2027" ? "lbs_to_kilograms" : "lbsToKilograms"} as pounds,\n)\n`);
  });

  it("keeps an alias that is spelled like a converter", () => {
    expect(respellForYear("from wpimath.units import inchesToMeters as feetToMeters\n", "python", "2027")).toBe("from wpimath.units import inches_to_meters as feetToMeters\n");
  });

  async function project(from: "2026" | "2027", line: string, frameCall = ".with_frame(inches(26), inches(26))") {
    useSettingsStore.getState().update({ defaultLang: "python", wpilibYear: from });
    const path = pathOf("python");
    await writeRobotProject([setupFile()]);
    disk.set(path, disk.get(path)!.replace(/^from tempo import \($/m, (found) => `${line}\n${found}`).replace(".with_frame(0.66, 0.66)", frameCall));
    await checkReadBack(["config"]);
    return path;
  }

  it.each(CASES)("%s -> %s through a real save", async (from, to, name, next) => {
    const path = await project(from, `from wpimath.units import ${name} as inches`);
    changeWpilibYear(to);
    useRobotStore.getState().setRobot({ mass: "70 kg" });
    await writeCodeFileNow(setupFile());
    const saved = disk.get(path)!;
    expect(saved).toContain(`from wpimath.units import ${next} as inches`);
    expect(saved).not.toContain(`import ${name} as`);
    expect(saved).toContain(".with_frame(inches(26), inches(26))");
    expect(saved).toContain(".with_mass(70)");
  });

  it.each(CASES)("%s -> %s changes nothing with no recorded change", async (from, to, name) => {
    const path = await project(from, `from wpimath.units import ${name} as inches`);
    useSettingsStore.setState({ wpilibYear: to });
    await checkReadBack(["config"]);
    const before = disk.get(path)!;
    useRobotStore.getState().setRobot({ mass: "70 kg" });
    await writeCodeFileNow(setupFile());
    expect(disk.get(path)).toBe(before.replace(/\.with_mass\([^)]*\)/, ".with_mass(70)"));
  });

  it.each([["2026", "2027", "from wpimath import applyDeadband as deadband"], ["2027", "2026", "from wpimath import TwoDeadWheelOdometry as odometry"]] as const)("%s -> %s refuses and names an import it can't translate", async (from, to, line) => {
    const path = await project(from, line);
    const before = disk.get(path)!;
    changeWpilibYear(to);
    useRobotStore.getState().setRobot({ mass: "70 kg" });
    await expect(writeCodeFileNow(setupFile())).rejects.toThrow(`Change ${line} in the file by hand`);
    expect(disk.get(path)).toBe(before);
    expect(robot().mass).toBe("70 kg");
  });
});

describe("a change of year in a team's file with a config block", () => {
  installFlow();
  const TEAM: Record<L, { path: string; head: Record<"2026" | "2027", string>; other: string; frame: string; file: string }> = {
    java: { path: "frc/robot/Drive.java", head: { 2026: "import static edu.wpi.first.units.Units.Inches;", 2027: "import static org.wpilib.units.Units.Inches;" }, other: "import edu.wpi.first.wpilibj.Timer;",
      frame: ".withFrame(Inches.of(26), Inches.of(26))", file: "package frc.robot;\n\nHEAD\nOTHER\n\npublic class Drive {\n    private int x = 1;\n\n    private int z = 3;\n}\n" },
    python: { path: "drive.py", head: { 2026: "from wpimath.units import inchesToMeters as inches", 2027: "from wpimath.units import inches_to_meters as inches" }, other: "from wpimath.controller import PIDController",
      frame: ".with_frame(inches(26), inches(26))", file: "HEAD\nOTHER\n\nOTHER_VALUE = 1\n" },
    cpp: { path: "Drive.h", head: { 2026: "#include <units/length.h>", 2027: "#include <wpi/units/length.hpp>" }, other: "#include <frc/Timer.h>",
      frame: ".with_frame(26_in, 26_in)", file: "#pragma once\n\nHEAD\nOTHER\n\nclass Drive {\n public:\n  int x = 1;\n};\n" },
  };
  it.each(LANGUAGES)("%s translates the import the config uses and leaves the team's other import", async (lang) => {
    const team = TEAM[lang];
    useSettingsStore.getState().update({ defaultLang: lang, wpilibYear: "2026" });
    disk.set(team.path, team.file.replace("HEAD", team.head[2026]).replace("OTHER", team.other));
    setHome("setup", { path: team.path, kind: "block" });
    await writeRobotProject([setupFile()]);
    disk.set(team.path, disk.get(team.path)!.replace(lang === "java" ? ".withFrame(0.66, 0.66)" : ".with_frame(0.66, 0.66)", team.frame));
    await checkReadBack(["config"]);
    changeWpilibYear("2027");
    useRobotStore.getState().setRobot({ mass: "70 kg" });
    await writeCodeFileNow(setupFile());
    const saved = disk.get(team.path)!;
    expect(saved).toContain(team.head[2027]);
    expect(saved).not.toContain(team.head[2026]);
    expect(saved).toContain(team.other);
    expect(saved).toContain(team.frame);
  });
});

describe("a change of year with an old-year import left behind", () => {
  const OLD: Record<L, Record<"2026" | "2027", string>> = {
    java: { 2026: "import org.wpilib.system.Timer;", 2027: "import edu.wpi.first.wpilibj.Timer;" },
    python: { 2026: "from wpimath.units import inches_to_meters as inches", 2027: "from wpimath.units import inchesToMeters as inches" },
    cpp: { 2026: "#include <wpi/system/Timer.hpp>", 2027: "#include <frc/Timer.h>" },
  };
  describe.each(LANGUAGES)("%s", (lang) => {
    it.each(["2026", "2027"] as const)("is refused on a change to %s", (year) => {
      const body = file(lang, [M[lang], O[lang], mass(lang, 54), frame(lang)]);
      const s = read(body, lang);
      const limits = pathLimitsForCode({ ...s.limits, autoPathLimits: true }, s.cfg);
      const text = `${OLD[lang][year]}\n${body}`;
      expect(() => checkConfigSave({ file: "Setup", lang, year, config: s.cfg, limits, before: text, after: text, block: false, edit: null, respelled: true }))
        .toThrow(OLD[lang][year]);
      expect(() => checkConfigSave({ file: "Setup", lang, year, config: s.cfg, limits, before: text, after: text, block: false, edit: null })).not.toThrow();
    });
  });
});
