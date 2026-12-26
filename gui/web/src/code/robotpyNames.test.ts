// generated Python for a WPILib 2027 project, checked against the names each
// supported RobotPy 2027 release exports (test/robotpy2027Names.json, read from
// the installed wheels). RobotPy 2027 keeps every wpimath class at the top of
// `wpimath`, and from 2027.0.0a7 spells methods in snake_case.
import { afterEach, describe, expect, it } from "vitest";
import recorded from "../test/robotpy2027Names.json";
import { DEFAULT_ROBOT, type RobotConfig } from "../features/robot/robotStore";
import { robotSetupCode } from "../features/robot/code/robotSetupCode";
import { poseConstants } from "../features/poses/PoseCodeMode";
import { discoverRobotConfig } from "../features/sync/configSource";
import { setupFileSource } from "../features/robotCode/projectFiles";
import type { NamedPose } from "../features/poses/poseStore";
import { MOTORS } from "../features/robot/deriveConstraints";
import { generateAutoCode } from "./codegen";
import { parsePathCode } from "./lowerComposer";
import { AUTOS, COMMANDS, PATHS } from "./testFixtures";
import { PYTHON_MEMBERS, robotpyNames, setProjectRobotpy, type WpilibYear } from "./wpilibNames";

type Release = keyof typeof recorded.releases;
const RELEASES = Object.keys(recorded.releases) as Release[];
const CLASSES = ["Pose2d", "Rotation2d", "Translation2d", "DCMotor", "ChassisVelocities"] as const;

/** every wpimath, wpilib or commands2 import and every member of a recorded class `source` uses that `release` lacks. */
function unknownNames(source: string, release: Release): string[] {
  const names = recorded.releases[release];
  const unknown: string[] = [];
  for (const [, module, imported] of source.matchAll(/^\s*from\s+((?:wpimath|wpilib|commands2)[\w.]*)\s+import\s+(.+)$/gm)) {
    if (!names.modules.includes(module)) unknown.push(module);
    else if (module === "wpimath") unknown.push(...imported.split(",").map((name) => name.trim()).filter((name) => !names.wpimath.includes(name)));
  }
  for (const [, module] of source.matchAll(/^\s*import\s+((?:wpimath|wpilib|commands2)[\w.]*)/gm)) {
    if (!names.modules.includes(module)) unknown.push(module);
  }
  for (const owner of CLASSES) {
    const members: readonly string[] = names.members[owner];
    // a member called on the class, and one chained on what a factory of the class returns.
    for (const [, member, chained] of source.matchAll(new RegExp(String.raw`\b${owner}\.(\w+)\([^()]*\)(?:\.(\w+)\()?`, "g"))) {
      for (const name of [member, chained]) if (name && !members.includes(name)) unknown.push(`${owner}.${name}`);
    }
  }
  return [...new Set(unknown)];
}

const base = (): RobotConfig => structuredClone(DEFAULT_ROBOT);

/** a preset, a custom module and a tank drive on every motor the robot page offers. */
function robots(): RobotConfig[] {
  return Object.keys(MOTORS).flatMap((motor) => {
    const robot = base();
    return [
      { ...robot, modules: robot.modules.map((module) => ({ ...module, motor })) },
      { ...robot, swervePreset: null, modules: robot.modules.map((module) => ({ ...module, motor, gearing: "5.9", wheel: "1.9 in" })) },
      { ...robot, drivetrainType: "differential" as const, trackWidth: "22 in", differential: {
        left: { motor, count: 2, gearing: "8.45", wheel: "3 in" }, right: { motor, count: 1, gearing: "10.71", wheel: "2 in" } } },
    ];
  });
}

const POSES: NamedPose[] = [
  { id: "a", name: "Depot", kind: "waypoint", x: 0.6, y: 1.2, headingRad: Math.PI / 2, createdAt: 1, updatedAt: 1 },
  { id: "c", name: "Hub", kind: "landmark", x: 4.6, y: 4, createdAt: 3, updatedAt: 3 },
] as NamedPose[];

const lookup = { composer: (id: string) => PATHS[id], setlist: (id: string) => AUTOS[id], namedCommands: COMMANDS };

/** every Python file the editor writes for a robot project, in degrees and in radians. */
function generated(year: WpilibYear): string[] {
  const sources: string[] = [];
  for (const robot of robots()) {
    const setup = robotSetupCode(robot, "python", year);
    expect(setup.configurationError).toBeNull();
    sources.push(`${setup.imports}\n${setup.config}`);
  }
  for (const angleUnit of ["deg", "rad"] as const) {
    sources.push(poseConstants(POSES, "python", year, { angleUnit, className: "FieldPoses" }));
    for (const auto of Object.values(AUTOS).filter((auto) => auto.id !== "empty")) {
      const source = generateAutoCode(auto, "python", lookup, year, { angleUnit });
      if (!source.ok) throw new Error(JSON.stringify(source.issues));
      sources.push(source.value.source);
    }
  }
  return sources;
}

afterEach(() => setProjectRobotpy(null));

describe("generated Python for a WPILib 2027 project", () => {
  it("records the RobotPy 2027 releases Tempo supports", () => {
    expect(RELEASES).toEqual(["2027.0.0a6.post1", "2027.0.0a7", "2027.0.0a8", "2027.1.0b1"]);
    for (const release of RELEASES) {
      expect(recorded.releases[release].modules).toEqual(["wpimath", "wpilib", "commands2"]);
      expect(recorded.releases[release].wpimath).toEqual(expect.arrayContaining([...CLASSES]));
      expect(recorded.releases[release].wpimath).not.toContain("ChassisSpeeds");
    }
  });

  it.each(RELEASES)("imports and calls only names RobotPy %s has", (release) => {
    // the connected project's pyproject.toml names its release; without one the newest spelling is written.
    setProjectRobotpy(release);
    const sources = generated("2027");
    expect(sources.join("\n")).toContain("DCMotor");
    expect(sources.join("\n")).toMatch(/Rotation2d\.\w+\(/);
    for (const source of sources) expect(unknownNames(source, release), source).toEqual([]);
  });

  it("writes snake_case from 2027.0.0a7 and for a project that names no release, camelCase before", () => {
    expect(robotpyNames("2027", null)).toBe("2027");
    expect(robotpyNames("2027", "2027.1.0b1")).toBe("2027");
    expect(robotpyNames("2027", "2027.0.0a8")).toBe("2027");
    expect(robotpyNames("2027", "2027.0.0a7")).toBe("2027");
    expect(robotpyNames("2027", "2027.0.0a6.post1")).toBe("2027a6");
    expect(robotpyNames("2026", "2027.0.0a8")).toBe("2026");
    for (const release of ["2027.0.0a7", "2027.0.0a8", "2027.1.0b1"] as const) {
      const members = Object.values(recorded.releases[release].members).flat();
      for (const [camel, snake] of Object.entries(PYTHON_MEMBERS)) {
        expect(members, `${snake} in ${release}`).toContain(snake);
        expect(recorded.releases["2027.0.0a6.post1"].members.DCMotor.concat(recorded.releases["2027.0.0a6.post1"].members.Rotation2d)).toContain(camel);
      }
    }
    const custom = robots()[1];
    expect(robotSetupCode(custom, "python", "2027").config).toContain(".motor(DCMotor.kraken_x60_foc(1)).ratio(5.9)");
    expect(robotSetupCode(custom, "python", "2027").imports).toContain("from wpimath import DCMotor");
    setProjectRobotpy("2027.0.0a6.post1");
    expect(robotSetupCode(custom, "python", "2027").config).toContain(".motor(DCMotor.krakenX60FOC(1)).ratio(5.9)");
    expect(robotSetupCode(custom, "python", "2027").imports).toContain("from wpimath import DCMotor");
  });

  it("leaves 2026 Python as RobotPy 2026 spells it, which no 2027 release imports", () => {
    setProjectRobotpy("2027.0.0a8");
    const sources = generated("2026");
    const text = sources.join("\n");
    expect(text).toContain("from wpimath.system.plant import DCMotor");
    expect(text).toContain("from wpimath.geometry import Pose2d, Rotation2d");
    expect(text).toContain(".motor(DCMotor.krakenX60FOC(1)).ratio(5.9)");
    expect(text).toContain("Rotation2d.fromDegrees(");
    for (const release of RELEASES) {
      expect(sources.flatMap((source) => unknownNames(source, release))).toEqual(expect.arrayContaining(["wpimath.geometry", "wpimath.system.plant"]));
    }
  });

  it.each([null, "2027.0.0a6.post1"])("reads a 2027 setup file back, for a project on RobotPy %s", (release) => {
    setProjectRobotpy(release);
    const custom = robots()[1];
    const setup = setupFileSource(custom, "python", "2027", { file: "tempo_setup.py", path: "tempo_setup.py", spot: "file", className: "tempo_setup", packageName: "" });
    expect(setup.text).toContain(release ? ".motor(DCMotor.krakenX60FOC(1)).ratio(5.9)" : ".motor(DCMotor.kraken_x60_foc(1)).ratio(5.9)");
    const read = discoverRobotConfig(setup.text, "python", base());
    expect(read?.config.swervePreset ?? null).toBeNull();
    expect(read?.config.modules.map((module) => [module.motor, module.gearing])).toEqual(custom.modules.map((module) => [module.motor, module.gearing]));
  });

  it("reads a 2027 heading back", () => {
    const path = PATHS["depot-run"];
    const source = generateAutoCode(AUTOS["depot-sweep"] ?? Object.values(AUTOS)[0], "python", lookup, "2027", { angleUnit: "deg" });
    if (!source.ok) throw new Error(JSON.stringify(source.issues));
    const statement = /^\w+ = \(Composer[^]*?\)\n\n/m.exec(source.value.source)?.[0].trim();
    expect(statement).toContain("Rotation2d.from_degrees(");
    const parsed = parsePathCode(statement!, "python", { current: path, effects: new Map() });
    expect(parsed.ok, JSON.stringify(parsed)).toBe(true);
  });
});
