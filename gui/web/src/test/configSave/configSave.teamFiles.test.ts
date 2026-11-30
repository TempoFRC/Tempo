import { describe, expect, it, vi } from "vitest";
vi.mock("../../features/robot/constantStore", async (original) => ({ ...(await original<typeof import("../../features/robot/constantStore")>()),
  readConnectedConstants: vi.fn(async () => null), sourceConstantValues: vi.fn(() => ({})) }));
import type { RobotConfig } from "../../features/robot/robotStore";
import { WHEEL_TREADS, wheelTreadPatch } from "../../features/robot/wheelTreads";
import { addToFile, fileSpots, removeHome, type TeamFile } from "../../features/robotCode/homes";
import { blockSpots } from "../../features/robotCode/setupBlock";
import { moveMarkedBlock } from "../../features/robotCode/placeActions";
import { previewRobotProject } from "../../features/robotCode/projectSync";
import { read } from "./harness";
import { checkReadBack, disk, installFlow, pathOf, robot, setHome, setupFile, useRobotStore, useSettingsStore, writeCodeFileNow, writeRobotProject } from "./flowHarness";
import { withoutKept } from "./keptHelper";
import { cpp, java, python, save } from "./saveFlow";

const TEAM = "frc/robot/subsystems/Drive.java", OTHER = "frc/robot/subsystems/Other.java";
const CLASS = (name: string, field = "private int x = 1;") => `package frc.robot.subsystems;\n\npublic class ${name} {\n    ${field}\n\n    private int z = 3;\n}\n`;
const team = (path: string): TeamFile => ({ path, name: path.split("/").at(-1)!, source: disk.get(path)! });
const end = (file: TeamFile) => fileSpots("setup", "java", file).at(-1)!.key;
const tuned = (c: RobotConfig, tuning: NonNullable<RobotConfig["tuning"]>) => ({ ...c, tuning: { ...c.tuning, ...tuning } });
const wheel = (c: RobotConfig) => ({ ...c, modules: c.modules.map((m) => ({ ...m, wheel: "0.06 m" })) });
const TELEMETRY = ".withMass(62)\n        .withTelemetry(Telemetry.verbose())";
const HELPER = "import frc.robot.util.Helper;";
const withTeamImport = (text: string) => text.replace("// tempo:begin config-imports\n", `// tempo:begin config-imports\n${HELPER}\n`);

/** What the library's grip ends up as: `tread(x)` is `cof(x.cof())`, so the last of the two calls counts. */
function libraryGrip(text: string): number {
  const calls = [...text.matchAll(/\.(cof|tread)\(([^()]+)\)/g)];
  const last = calls.at(-1)!;
  if (last[1] === "cof") return Number(last[2]);
  return WHEEL_TREADS.find((tread) => tread.member === last[2].split(".").at(-1))!.cof;
}

describe("Python names that look like unit converters", () => {
  const imported = "from tempo import TempoConfig\nfrom team_units import inches_to_meters\n\nCONFIG = (TempoConfig()\n    .with_module(k_module)\n    .with_mass(54)\n    .with_frame(inches_to_meters(26), inches_to_meters(26)))\n";
  const local = "from tempo import TempoConfig\n\ndef inches_to_meters(x):\n    return x * 0.0254\n\nCONFIG = (TempoConfig()\n    .with_module(k_module)\n    .with_mass(54)\n    .with_frame(inches_to_meters(26), inches_to_meters(26)))\n";
  it("keeps an imported helper's name on a save with no year change", () => {
    const { after, refused } = save(imported, "python", { mass: "60 kg" });
    expect(refused).toBeNull();
    expect(after).toBe(imported.replace(".with_mass(54)", ".with_mass(60)"));
  });
  it("keeps the call to a helper the file defines", () => {
    const { after } = save(local, "python", { mass: "60 kg" });
    expect(after).toBe(local.replace(".with_mass(54)", ".with_mass(60)"));
  });
  it("keeps a team module's camelCase helper on a change to 2027", () => {
    const text = "from tempo import TempoConfig\nfrom team_units import kilogramsToLbs\n\nCONFIG = (TempoConfig()\n    .with_module(k_module)\n    .with_mass(kilogramsToLbs(54))\n    .with_frame(0.66, 0.66))\n";
    const { after } = save(text, "python", { obstacleMarginM: 0.2 }, { year: "2027" });
    expect(after).toContain("from team_units import kilogramsToLbs");
  });
});

describe("a config moved to another file", () => {
  installFlow();
  it("does not delete an unresolved edit from the old block", async () => {
    useSettingsStore.getState().update({ defaultLang: "java" });
    disk.set(TEAM, CLASS("Drive"));
    setHome("setup", { path: TEAM, kind: "block" });
    await writeRobotProject([setupFile()]);
    useRobotStore.getState().setRobot({ mass: "70 kg" });
    disk.set(TEAM, disk.get(TEAM)!.replace(".withMass(62)", ".withMass(65)\n        .withTelemetry(Telemetry.verbose())"));
    await checkReadBack(["config"]);
    disk.set(OTHER, CLASS("Other"));
    // an open conflict refuses the move and says so.
    await expect(addToFile("setup", team(OTHER), end(team(OTHER)))).rejects.toThrow(/has edits Tempo hasn't taken/);
    await writeCodeFileNow(setupFile()).catch(() => undefined);
    expect(disk.get(TEAM)!.includes("withTelemetry") || disk.get(OTHER)!.includes("withTelemetry")).toBe(true);
  });
  it("leaves the old class an import its own code uses", async () => {
    useSettingsStore.getState().update({ defaultLang: "java" });
    disk.set(TEAM, CLASS("Drive", "private final Helper h = new Helper();"));
    setHome("setup", { path: TEAM, kind: "block" });
    await writeRobotProject([setupFile()]);
    disk.set(TEAM, withTeamImport(disk.get(TEAM)!));
    await checkReadBack(["config"]);
    disk.set(OTHER, CLASS("Other"));
    await addToFile("setup", team(OTHER), end(team(OTHER)));
    await writeCodeFileNow(setupFile());
    expect(disk.get(TEAM)).toContain(HELPER);
  });
});

describe("Add to a file", () => {
  installFlow();
  it("refuses what the guard refuses", async () => {
    useSettingsStore.getState().update({ defaultLang: "java" });
    const path = pathOf("java");
    await writeRobotProject([setupFile()]);
    disk.set(path, disk.get(path)!.replace(/\.withModule\(.*\)\n/, ".withModule(kModule)\n"));
    await checkReadBack(["config"]);
    useRobotStore.getState().setRobot({ drivetrainType: "differential" });
    const [preview] = await previewRobotProject([setupFile()]);
    expect(preview.error).toMatch(/couldn't save/);
    disk.set(TEAM, CLASS("Drive"));
    await expect(addToFile("setup", team(TEAM), end(team(TEAM)))).rejects.toThrow();
  });
  it("does not write a limit the GUI cleared", async () => {
    useSettingsStore.getState().update({ defaultLang: "java" });
    const path = pathOf("java");
    await writeRobotProject([setupFile()]);
    disk.set(path, disk.get(path)!.replace(".withMass(62)", ".withMass(62)\n        .withLimits(new LimitsConfigs().maxVelocity(1).maxVelocity(kV).maxAcceleration(3))"));
    await checkReadBack(["config"]);
    useRobotStore.getState().setRobot((c) => withoutKept(c, "java", c.keptCode!.java!.calls.find((x) => x.name === "maxVelocity")!));
    await removeHome("setup");
    disk.set(TEAM, CLASS("Drive"));
    await addToFile("setup", team(TEAM), end(team(TEAM))).catch(() => undefined);
    expect(disk.get(TEAM)).not.toContain(".maxVelocity(1)");
  });
  it("does not lose kept lines a reopened workspace withheld", async () => {
    useSettingsStore.getState().update({ defaultLang: "java" });
    disk.set(TEAM, CLASS("Drive"));
    setHome("setup", { path: TEAM, kind: "block" });
    await writeRobotProject([setupFile()]);
    disk.set(TEAM, disk.get(TEAM)!.replace(".withMass(62)", TELEMETRY));
    await checkReadBack(["config"]);
    useRobotStore.getState().setRobot(({ keptCode: _k, writtenCode: _w, ...config }) => ({ ...config, keptCodeWithheld: true }));
    disk.set(OTHER, CLASS("Other"));
    await addToFile("setup", team(OTHER), end(team(OTHER))).catch(() => undefined);
    await checkReadBack(["config"]);
    await writeCodeFileNow(setupFile()).catch(() => undefined);
    expect(disk.get(TEAM)!.includes("withTelemetry") || disk.get(OTHER)!.includes("withTelemetry")).toBe(true);
  });
});

describe.each([
  ["java", java([".withTank(kTank)", ".withMass(54)", ".withFrame(0.66, 0.66)"]), ".withModule("],
  ["python", python([".with_tank(k_tank)", ".with_mass(54)", ".with_frame(0.66, 0.66)"]), ".with_module("],
  ["cpp", `#pragma once\n\n#include <tempo/TempoConfig.h>\n\nnamespace robot {\ninline const tempo::TempoConfig kConfig = tempo::TempoConfig{}\n    .with_tank(kTank)\n    .with_mass(54)\n    .with_frame(0.66, 0.66);\n}\n`, ".with_module("],
] as const)("an unreadable tank in %s", (lang, source, added) => {
  it("reads as tank", () => expect(read(source, lang).cfg.drivetrainType).toBe("differential"));
  it("never gains a second drivetrain", () => {
    const { after, refused } = save(source, lang, wheel);
    expect(refused !== null || !after!.includes(added)).toBe(true);
  });
});

describe("tread and grip", () => {
  const source = java([".withModule(SDS.MK4i(L3, DCMotor.getKrakenX60Foc(1), 60).cof(1.2))", ".withModuleOffsets(kOffsets)", ".withMass(54)", ".withFrame(0.66, 0.66)"]);
  it("a tread added beside a stated grip leaves the grip the GUI holds", () => {
    const { after, refused, s } = save(source, "java", (c) => ({ ...c, ...wheelTreadPatch("blackNitrile"), cof: "1.3", autoCof: false }));
    expect(s.cfg.cof).toBe("1.3");
    expect(refused !== null || libraryGrip(after!) === 1.3).toBe(true);
  });
  it("a module turned custom keeps its grip", () => {
    const { after, refused } = save(source, "java", { swervePreset: null } as Partial<RobotConfig>);
    expect(refused !== null || libraryGrip(after!) === 1.2).toBe(true);
  });
  it("reads a tread after a grip as the library does", () => {
    const text = java([".withModule(SDS.MK4i(L3, DCMotor.getKrakenX60Foc(1), 60).cof(1.2).tread(WheelTread.COLSON))", ".withModuleOffsets(kOffsets)", ".withMass(54)", ".withFrame(0.66, 0.66)"]);
    expect(Number(read(text, "java").cfg.cof)).toBe(0.899);
  });
});

it("clearing withPID does not bring an earlier withTunablePID back", () => {
  const source = java([".withModule(kModule)", ".withMass(54)", ".withFrame(0.66, 0.66)", ".withTunablePID(kT, kR)", ".withPID(new PIDConstants(9, 0, 0), new PIDConstants(7, 0, 0))"]);
  const { after, refused } = save(source, "java", (c) => { const t = { ...c.tuning }; delete t.pid; return { ...c, tuning: t }; });
  expect(refused !== null || !after!.includes("withTunablePID")).toBe(true);
});

describe("a team import in Tempo's imports block", () => {
  installFlow();
  it("survives the first save after Add to a file", async () => {
    useSettingsStore.getState().update({ defaultLang: "java" });
    disk.set(TEAM, CLASS("Drive", "private final Helper h = new Helper();"));
    await addToFile("setup", team(TEAM), end(team(TEAM)));
    disk.set(TEAM, withTeamImport(disk.get(TEAM)!));
    await checkReadBack(["config"]);
    useRobotStore.getState().setRobot({ mass: "70 kg" });
    await writeCodeFileNow(setupFile());
    expect(disk.get(TEAM)).toContain(HELPER);
  });
  it("survives a move in Place", async () => {
    useSettingsStore.getState().update({ defaultLang: "java" });
    disk.set(TEAM, CLASS("Drive", "private final Helper h = new Helper();"));
    setHome("setup", { path: TEAM, kind: "block" });
    await writeRobotProject([setupFile()]);
    disk.set(TEAM, withTeamImport(disk.get(TEAM)!));
    await checkReadBack(["config"]);
    const shown = disk.get(TEAM)!;
    const spots = blockSpots(shown, "java", "config")!;
    await moveMarkedBlock(setupFile(), spots.slots.find((_slot, index) => index !== spots.own)!, shown);
    expect(disk.get(TEAM)).toContain(HELPER);
  });
});

describe("a config moved to a file without what it names", () => {
  installFlow();
  it("is refused, and nothing moves", async () => {
    useSettingsStore.getState().update({ defaultLang: "java" });
    disk.set(TEAM, CLASS("Drive", "private static final double kMass = 60;"));
    setHome("setup", { path: TEAM, kind: "block" });
    await writeRobotProject([setupFile()]);
    disk.set(TEAM, disk.get(TEAM)!.replace(".withMass(62)", ".withMass(kMass)"));
    await checkReadBack(["config"]);
    disk.set(OTHER, CLASS("Other"));
    const [drive, other] = [disk.get(TEAM)!, disk.get(OTHER)!];
    await expect(addToFile("setup", team(OTHER), end(team(OTHER)))).rejects.toThrow(/uses kMass, which Drive\.java has and Other\.java doesn't/);
    expect([disk.get(TEAM), disk.get(OTHER)]).toEqual([drive, other]);
    expect(useSettingsStore.getState().robotCode.java.homes.setup?.path).toBe(TEAM);
  });
  it("is refused for a name only the old file imports", async () => {
    useSettingsStore.getState().update({ defaultLang: "java" });
    disk.set(TEAM, CLASS("Drive").replace("public class", "import static frc.robot.Constants.kMass;\n\npublic class"));
    setHome("setup", { path: TEAM, kind: "block" });
    await writeRobotProject([setupFile()]);
    disk.set(TEAM, disk.get(TEAM)!.replace(".withMass(62)", ".withMass(kMass)"));
    await checkReadBack(["config"]);
    disk.set(OTHER, CLASS("Other"));
    const [drive, other] = [disk.get(TEAM)!, disk.get(OTHER)!];
    await expect(addToFile("setup", team(OTHER), end(team(OTHER)))).rejects.toThrow(/uses kMass/);
    expect([disk.get(TEAM), disk.get(OTHER)]).toEqual([drive, other]);
  });
  it("goes ahead when the new file declares the name too", async () => {
    useSettingsStore.getState().update({ defaultLang: "java" });
    disk.set(TEAM, CLASS("Drive", "private static final double kMass = 60;"));
    setHome("setup", { path: TEAM, kind: "block" });
    await writeRobotProject([setupFile()]);
    disk.set(TEAM, disk.get(TEAM)!.replace(".withMass(62)", ".withMass(kMass)"));
    await checkReadBack(["config"]);
    disk.set(OTHER, CLASS("Other", "private static final double kMass = 60;"));
    await addToFile("setup", team(OTHER), end(team(OTHER)));
    expect(disk.get(OTHER)).toContain(".withMass(kMass)");
  });
});

describe("a config block with no imports block", () => {
  installFlow();
  it("still imports what a new call names", async () => {
    useSettingsStore.getState().update({ defaultLang: "java" });
    disk.set(TEAM, CLASS("Drive"));
    setHome("setup", { path: TEAM, kind: "block" });
    await writeRobotProject([setupFile()]);
    disk.set(TEAM, disk.get(TEAM)!.replace(/\/\/ tempo:(begin|end) config-imports\n/g, ""));
    await checkReadBack(["config"]);
    useRobotStore.getState().setRobot((c) => tuned(c, { replanning: { drift: 0.3 } }));
    await writeCodeFileNow(setupFile()).catch(() => undefined);
    const out = disk.get(TEAM)!;
    expect(!out.includes("new ReplanningConfigs") || /import .*ReplanningConfigs;/.test(out)).toBe(true);
  });
});

it("a new include does not land inside an #ifdef", () => {
  const source = "#pragma once\n#include <tempo/TempoConfig.h>\n#ifdef SIM\n#include \"sim_only.h\"\n#endif\n\nnamespace robot {\ninline const tempo::TempoConfig kConfig = tempo::TempoConfig{}\n    .with_module(kModule)\n    .with_mass(54)\n    .with_frame(0.66, 0.66);\n}\n";
  const { after } = save(source, "cpp", (c) => tuned(c, { toleranceM: 0.03, toleranceRad: 2 * Math.PI / 180 }));
  expect(after!.indexOf("#include <numbers>")).toBeLessThan(after!.indexOf("#ifdef SIM"));
});

it("a C++ header with no namespace takes an edit that needs an include", () => {
  const source = cpp([".with_module(kModule)", ".with_mass(54)", ".with_frame(0.66, 0.66)"], "#pragma once\n\n#include <tempo/TempoConfig.h>\n\n");
  expect(save(source, "cpp", (c) => tuned(c, { toleranceM: 0.03, toleranceRad: 2 * Math.PI / 180 })).refused).toBeNull();
});

describe("removing a kept call over an earlier one of its setting", () => {
  it("in a builder", () => {
    const source = java([".withModule(kModule)", ".withMass(54)", ".withFrame(0.66, 0.66)", ".withLimits(new LimitsConfigs().maxVelocity(1).maxVelocity(kV).maxAcceleration(3))"]);
    const { after, refused } = save(source, "java", (c) => withoutKept(c, "java", c.keptCode!.java!.calls.find((x) => x.name === "maxVelocity")!));
    expect(refused).toBeNull();
    expect(after).not.toContain(".maxVelocity(");
  });
  it("withTunablePID over withPID", () => {
    const source = java([".withModule(kModule)", ".withMass(54)", ".withFrame(0.66, 0.66)", ".withPID(new PIDConstants(9, 0, 0), new PIDConstants(7, 0, 0))", ".withTunablePID(kT, kR)"]);
    const { refused } = save(source, "java", (c) => withoutKept(c, "java", c.keptCode!.java!.calls.find((x) => x.name === "withTunablePID")!));
    expect(refused).toBeNull();
  });
});

it("a Python file with an import below the config takes a new import", () => {
  const source = "from tempo import TempoConfig\n\nCONFIG = (TempoConfig()\n    .with_module(k_module)\n    .with_mass(54)\n    .with_frame(0.66, 0.66))\n\nfrom robot_helpers import helper\n";
  expect(save(source, "python", (c) => tuned(c, { replanning: { drift: 0.3 } })).refused).toBeNull();
});

it("a comment on a split wpimath import stays", () => {
  const source = "from tempo import TempoConfig\nfrom wpimath import Translation2d, DCMotor  # used by drive\n\nCONFIG = (TempoConfig()\n    .with_module(k_module)\n    .with_mass(54)\n    .with_frame(0.66, 0.66))\n";
  expect(save(source, "python", { mass: "60 kg" }, { year: "2026" }).after).toContain("# used by drive");
});

void robot;
