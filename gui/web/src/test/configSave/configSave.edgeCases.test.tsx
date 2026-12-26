import { beforeEach, describe, expect, it, vi } from "vitest";
import { cleanup, fireEvent, render, screen } from "@testing-library/react";
vi.mock("../../features/robot/constantStore", async (original) => ({ ...(await original<typeof import("../../features/robot/constantStore")>()),
  readConnectedConstants: vi.fn(async () => null), sourceConstantValues: vi.fn(() => ({})) }));
import { checkReadBack, disk, installFlow, pathOf, robot, setHome, setupFile, useRobotStore, useSettingsStore, writeCodeFileNow, writeRobotProject, type Lang } from "./flowHarness";
import { edit, file, frame, M, mass, O, read, swerve, write, type L } from "./harness";
import { RobotConfig } from "../../features/robot/RobotConfig";
import { DEFAULT_ROBOT } from "../../features/robot/robotStore";
import { discoverRobotConfig } from "../../features/sync/configSource";
import { importedPathLimits, pathLimitsForCode } from "../../features/robot/defaultLimits";
import { robotSetupCode } from "../../features/robot/code/robotSetupCode";
import { heldSettings } from "../../features/robot/tuning";
import { withStatement } from "../../features/robot/code/chainSyntax";
import { respellForYear } from "../../features/robot/code/yearSpelling";
import { changeWpilibYear } from "../../features/robotCode/writtenFiles";

installFlow();
beforeEach(() => cleanup());

const JAVA_HEAD = `import com.tempo.*;\nimport com.tempo.config.*;\nimport com.tempo.config.SwerveModules.SDS;\nimport static com.tempo.config.SwerveModules.SdsMk4iGear.L3;\nimport edu.wpi.first.math.geometry.Translation2d;\nimport edu.wpi.first.math.system.plant.DCMotor;\n`;
const javaFile = (cls: string, calls: string[], fields = "") => `${JAVA_HEAD}\npublic final class ${cls} {\n${fields}    public static final TempoConfig CONFIG = new TempoConfig()\n${calls.map((c) => `        ${c}`).join("\n")};\n}\n`;
const open = (source: string, lang: L = "java") => {
  const initial = useSettingsStore.getInitialState();
  const found = discoverRobotConfig(source, lang, structuredClone(DEFAULT_ROBOT))!;
  useSettingsStore.setState({ ...initial, defaultLang: lang, units: "m", ...importedPathLimits(found.defaults, initial, found.config, found.heldLimits) }, true);
  useRobotStore.setState({ config: found.config });
  render(<RobotConfig />);
};
const current = (lang: L = "java") => { const { config } = useRobotStore.getState(); return robotSetupCode(config, lang, "2026", pathLimitsForCode(useSettingsStore.getState(), config)).config; };
const hand = (t: string) => t.replace(".withFrame(0.66, 0.66)", ".withFrame(0.66,  0.66)").replace(".with_frame(0.66, 0.66)", ".with_frame(0.66,  0.66)");
const bumpers = (c: any) => ({ ...c, bumper: { ...c.bumper, front: "0.08 m", back: "0.08 m", left: "0.08 m", right: "0.08 m" } });

describe("overlapping edits", () => {
  it("removing the only kept member of a group leaves the next call intact", () => {
    const source = javaFile("F01", [M.java, O.java, mass("java", 54), ".withFrame(0.66,  0.66)", ".withLimits(new LimitsConfigs().maxVelocity(kV))", ".withLag(0.02)", ".withObstacleMargin(0.3)"], "    static final double kV = 4;\n");
    open(source);
    fireEvent.click(screen.getByRole("button", { name: "Remove .maxVelocity(kV)" }));
    const text = current();
    expect(text).toContain(".withLag(0.02)");
  });
  it("C++: removing both kept members of a group keeps what follows", () => {
    const s = read(file("cpp", swerve("cpp", '.with_terrain(tempo::TerrainConfigs{}.cap("a", kA).default_cap(kD))', ".with_lag(0.02)")), "cpp");
    const text = write(edit(s, (c: any) => { const { cpp: _cpp, ...rest } = c.keptCode; return { ...c, keptCode: Object.keys(rest).length ? rest : undefined }; })).config;
    expect(text).toContain(".with_lag(0.02);");
  });
  it("a limit stated after its kept line is removed stays balanced", () => {
    const s0 = read(file("java", swerve("java", ".withLimits(new LimitsConfigs().maxVelocity(kV).maxAcceleration(3))", ".withLag(0.02)")), "java");
    const s = { ...s0, limits: { ...s0.limits, maxV: 3.5, autoPathLimits: { maxV: false, maxA: false, maxC: true } } };
    const text = write(edit(s, (c: any) => { const { java: _java, ...rest } = c.keptCode; return { ...c, keptCode: Object.keys(rest).length ? rest : undefined }; })).config;
    expect(text).toContain(".withLimits(new LimitsConfigs().maxVelocity(3.5).maxAcceleration(3))");
  });
});

describe("edits to a drivetrain beside a kept drivetrain call", () => {
  it.each(["java", "python", "cpp"] as L[])("%s: module edits with named offsets reach the file", (lang) => {
    const offsets = lang === "java" ? ".withModuleOffsets(kOffsets)" : lang === "python" ? ".with_module_offsets(K_OFFSETS)" : ".with_module_offsets(kOffsets)";
    const s = read(hand(file(lang, [M[lang], offsets, mass(lang, 54), frame(lang)])), lang);
    expect(heldSettings(s.cfg.keptCode, s.cfg.writtenCode, lang).has("slip")).toBe(false);
    expect(write(edit(s, { slip: "80" })).config).toMatch(/\b80(\.0)?\)\)/);
  });
  it("offset edits with a named module reach the file", () => {
    const s = read(hand(file("java", [".withModule(kModule)", O.java, mass("java", 54), frame("java")])), "java");
    expect(heldSettings(s.cfg.keptCode, s.cfg.writtenCode, "java").has("module.FL.x")).toBe(false);
    const text = write(edit(s, (c) => ({ ...c, modules: c.modules.map((m) => m.id === "FL" ? { ...m, x: "0.3 m" } : m) }))).config;
    expect(text).toContain("new Translation2d(0.3, 0.279)");
  });
  it("through the Robot screen, a wheel radius typed beside named offsets is saved", () => {
    open(hand(file("java", [M.java, ".withModuleOffsets(kOffsets)", mass("java", 54), frame("java")])));
    const box = screen.getByRole("textbox", { name: /wheel radius/i });
    fireEvent.focus(box); fireEvent.change(box, { target: { value: "0.047" } }); fireEvent.blur(box);
    expect(robot().modules[0].wheel).toContain("0.047");
    expect(current()).toContain("0.047");
  });
});

describe("a kept side thickness", () => {
  it.each(["java", "python", "cpp"] as L[])("%s: editing another side does not throw", (lang) => {
    const head = lang === "java" ? "new BumperConfigs()" : lang === "python" ? "BumperConfigs()" : "tempo::BumperConfigs{}";
    const line = lang === "java" ? `.withBumpers(${head}.thickness(0.08).frontThickness(kFront))` : `.with_bumpers(${head}.thickness(0.08).front_thickness(k_front))`;
    const s = read(file(lang, swerve(lang, line)), lang);
    expect(() => write(edit(s, (c: any) => ({ ...c, bumper: { ...c.bumper, back: "0.1 m" } })))).not.toThrow();
  });
  it("the Robot screen survives typing a back thickness", () => {
    open(file("java", swerve("java", ".withBumpers(new BumperConfigs().thickness(0.08).frontThickness(kFront))")));
    const spy = vi.spyOn(console, "error").mockImplementation(() => {});
    const box = screen.getByRole("textbox", { name: "Back" });
    let thrown: unknown = null;
    try { fireEvent.focus(box); fireEvent.change(box, { target: { value: "0.1" } }); fireEvent.blur(box); } catch (error) { thrown = error; }
    spy.mockRestore();
    expect(thrown).toBeNull();
  });
});

describe("removing a kept comment", () => {
  it("removes that comment and not the start of a longer one", () => {
    const source = javaFile("F04", [M.java, O.java, "// tuned on carpet", mass("java", 54), "// tuned", ".withFrame(0.66,  0.66)"]);
    open(source);
    fireEvent.click(screen.getByRole("button", { name: "Remove // tuned" }));
    const text = current();
    expect(text).toContain("// tuned on carpet");
  });
});

describe("Python chains outside parentheses", () => {
  const PY = "from tempo import TempoConfig, SwerveModules\nfrom wpimath.system.plant import DCMotor\n\n";
  const chain = (extra: string[] = []) => `${PY}CONFIG = TempoConfig() \\\n    ${[...swerve("python"), ...extra].join(" \\\n    ")}\n`;
  it("adding a setting keeps the continuation", () => {
    const source = chain();
    const out = withStatement(source, "python", write(edit(read(source, "python"), { obstacleMarginM: 0.2 })).config)!;
    expect(out).toMatch(/\\\n\s+\.with_obstacle_margin/);
  });
  it("removing the last setting leaves no dangling backslash", () => {
    const source = chain([".with_lag(0.02)"]);
    const out = withStatement(source, "python", write(edit(read(source, "python"), (c: any) => ({ ...c, tuning: { ...c.tuning, lagS: undefined } }))).config)!;
    expect(out.trimEnd().endsWith("\\")).toBe(false);
  });
  it("a bare constant takes its first call inside valid Python", () => {
    const source = `${PY}CONFIG = TempoConfig()\n`;
    const out = withStatement(source, "python", write(edit(read(source, "python"), { mass: "60 kg" })).config)!;
    expect(out).not.toMatch(/^CONFIG = TempoConfig\(\)\n\s+\.with_mass/m);
  });
});

describe("a call added after a trailing block comment", () => {
  it("is not written inside a multi-line comment", () => {
    const source = javaFile("F06", [M.java, O.java, ".withMass(54)", ".withFrame(0.66, 0.66) /* measured\n           with calipers */", ".withLag(0.02)"]);
    const out = withStatement(source, "java", write(edit(read(source, "java"), bumpers)).config)!;
    const back = discoverRobotConfig(out, "java", structuredClone(DEFAULT_ROBOT))!;
    expect(back.config.bumper.back).toBe("0.08 m");
  });
  it("is not written after the semicolon", () => {
    const source = javaFile("F06", [M.java, O.java, ".withMass(54)", ".withFrame(0.66, 0.66) /* measured */ .withLag(0.02)"]);
    const out = withStatement(source, "java", write(edit(read(source, "java"), bumpers)).config)!;
    expect(out).not.toMatch(/;\n\s+\.withBumpers/);
  });
});

async function block(lang: Lang, teamFile: string, teamPath: string, mutate: (t: string) => string, change: () => void) {
  useSettingsStore.getState().update({ defaultLang: lang });
  disk.set(teamPath, teamFile);
  setHome("setup", { path: teamPath, kind: "block" });
  await writeRobotProject([setupFile()]);
  disk.set(teamPath, mutate(disk.get(teamPath)!));
  await checkReadBack(["config"]);
  change();
  await writeCodeFileNow(setupFile());
  return disk.get(teamPath)!;
}
const JAVA_TEAM = "package frc.robot.subsystems;\n\npublic class Drive {\n  private int x = 1;\n}\n";

describe("a name added to Tempo's Python import in a marked block", () => {
  it("leaves the import block valid Python", async () => {
    const after = await block("python", "x = 1\n", "robot/drive.py", (t) => t.replace("    SwerveModules)", "    SwerveModules,\n    Distances)").replace(".with_frame(0.66, 0.66)", ".with_frame(Distances.inches(26), Distances.inches(26))"),
      () => useRobotStore.getState().setRobot({ mass: "70 kg" }));
    expect(after).not.toMatch(/^from wpimath\.system\.plant import DCMotor\n    SwerveModules,/m);
  });
});

describe("a year change and the team's own import", () => {
  it("translates it in a whole setup file", async () => {
    useSettingsStore.getState().update({ defaultLang: "java" });
    const path = pathOf("java");
    await writeRobotProject([setupFile()]);
    disk.set(path, disk.get(path)!.replace("import com.tempo.config.TempoConfig;", "import static edu.wpi.first.units.Units.Inches;\nimport com.tempo.config.TempoConfig;").replace(".withFrame(0.66, 0.66)", ".withFrame(Inches.of(26), Inches.of(26))"));
    await checkReadBack(["config"]);
    changeWpilibYear("2027");
    useRobotStore.getState().setRobot({ mass: "70 kg" });
    await writeCodeFileNow(setupFile());
    expect(disk.get(path)).not.toContain("edu.wpi.first");
  });
  it("translates it in a marked block", async () => {
    const after = await block("java", JAVA_TEAM, "frc/robot/subsystems/Drive.java", (t) => t.replace("import com.tempo.config.TempoConfig;", "import static edu.wpi.first.units.Units.Inches;\nimport com.tempo.config.TempoConfig;").replace(".withFrame(0.66, 0.66)", ".withFrame(Inches.of(26), Inches.of(26))"),
      () => { changeWpilibYear("2027"); useRobotStore.getState().setRobot({ mass: "70 kg" }); });
    expect(after).not.toContain("edu.wpi.first");
  });
});

describe("a module kind change", () => {
  it("keeps a kept module line going from preset to custom", () => {
    const s = read(file("java", [".withModule(SDS.MK4i(L3, DCMotor.getKrakenX60Foc(1), 60).cof(kCof))", O.java, mass("java", 54), frame("java")]), "java");
    expect(write(edit(s, { swervePreset: null })).config).toContain(".cof(kCof)");
  });
  it("keeps a kept module line going from custom to preset", () => {
    const s = read(file("java", [".withModule(new ModuleConfigs().motor(DCMotor.getKrakenX60Foc(1)).ratio(6.12).wheelRadius(0.05).statorCurrentLimit(60).cof(kCof))", O.java, mass("java", 54), frame("java")]), "java");
    expect(write(edit(s, { swervePreset: { label: "SDS MK4i", ratio: "L3" } })).config).toContain(".cof(kCof)");
  });
});

describe("clearing a setting written twice", () => {
  it("does not bring back the earlier call", () => {
    const s = read(file("java", swerve("java", ".withLag(0.02)", ".withLag(0.03)")), "java");
    expect(write(edit(s, (c: any) => ({ ...c, tuning: { ...c.tuning, lagS: undefined } }))).config).not.toContain(".withLag(");
  });
  it("does not bring back a preset's fourth argument", () => {
    const s = read(file("java", [".withModule(SDS.MK4i(L3, DCMotor.getKrakenX60Foc(1), 60, 40).supplyCurrentLimit(30))", O.java, mass("java", 54), frame("java")]), "java");
    expect(s.cfg.supplyCurrentLimit).toBe("30");
    const text = write(edit(s, { supplyCurrentLimit: "" })).config;
    expect(discoverRobotConfig(text, "java", s.cfg)!.config.supplyCurrentLimit).toBe("");
  });
});

describe("a terrain id capped twice", () => {
  const source = file("java", swerve("java", '.withTerrain(new TerrainConfigs().cap("a", 1).cap("a", 2))'));
  it("edits the call the library keeps", () => {
    const s = read(source, "java");
    const text = write(edit(s, (c: any) => ({ ...c, tuning: { ...c.tuning, terrain: { caps: [{ id: "a", mps: 1 }, { id: "a", mps: 3 }] } } }))).config;
    expect(text).toContain('.cap("a", 3');
  });
  it("removes the row the user removed", () => {
    const s = read(source, "java");
    const text = write(edit(s, (c: any) => ({ ...c, tuning: { ...c.tuning, terrain: { caps: [{ id: "a", mps: 1 }] } } }))).config;
    expect(text).not.toContain('.cap("a", 2)');
  });
});

describe("bytes around the edit", () => {
  const body = [M.java, O.java, ".withMass(54)"];
  const noop = (source: string) => withStatement(source, "java", write(read(source, "java")).config);
  it("a commented-out line at column 0", () => {
    const source = `public final class T {\n    public static final TempoConfig CONFIG = new TempoConfig()\n${body.map((c) => `        ${c}`).join("\n")}\n//        .withLag(0.02)\n        .withFrame(0.66, 0.66);\n}\n`;
    expect(noop(source)).toBe(source);
  });
  it("a tab-indented declaration with space-indented calls", () => {
    const source = `public final class T {\n\tpublic static final TempoConfig CONFIG = new TempoConfig()\n${body.map((c) => `        ${c}`).join("\n")}\n        .withFrame(0.66, 0.66);\n}\n`;
    expect(noop(source)).toBe(source);
  });
  it("calls indented less than the declaration", () => {
    const source = `public final class T {\n        public static final TempoConfig CONFIG = new TempoConfig()\n${body.map((c) => `    ${c}`).join("\n")}\n    .withFrame(0.66, 0.66);\n}\n`;
    expect(noop(source)).toBe(source);
  });
  it("a whitespace-only line", () => {
    const source = `public final class T {\n    public static final TempoConfig CONFIG = new TempoConfig()\n${body.map((c) => `        ${c}`).join("\n")}\n    \n        .withFrame(0.66, 0.66);\n}\n`;
    expect(noop(source)).toBe(source);
  });
  it("a CRLF statement in a file whose first line ends in LF", () => {
    const source = `// header\n${`public final class T {\n    public static final TempoConfig CONFIG = new TempoConfig()\n${body.map((c) => `        ${c}`).join("\n")}\n        .withFrame(0.66, 0.66);\n}\n`.replace(/\n/g, "\r\n")}`;
    expect(noop(source)).toBe(source);
  });
});

describe("a config moved out of the team's class", () => {
  it("is reachable as the setup constant", async () => {
    useSettingsStore.getState().update({ defaultLang: "java" });
    const team = "frc/robot/subsystems/Drive.java";
    disk.set(team, JAVA_TEAM);
    setHome("setup", { path: team, kind: "block" });
    await writeRobotProject([setupFile()]);
    disk.set(team, disk.get(team)!.replace("public static final TempoConfig CONFIG", "private static final TempoConfig kDriveConfig"));
    await checkReadBack(["config"]);
    setHome("setup", { path: "frc/robot/TempoSetup.java", kind: "file", scope: "frc.robot" } as never);
    expect(setupFile().text).toContain("public static final TempoConfig CONFIG");
  });
});

describe("a Python year change", () => {
  it("leaves a team helper on a module named units alone", () => {
    expect(respellForYear(".with_lag(constants.units.myHelper(3))", "python", "2027")).toContain("myHelper");
  });
});

describe("a statement in full names", () => {
  it("adds no imports on an unrelated save", async () => {
    useSettingsStore.getState().update({ defaultLang: "java" });
    const path = pathOf("java");
    await writeRobotProject([setupFile()]);
    const team = disk.get(path)!.replace(/^import .*\n/gm, "").replace("new TempoConfig()", "new com.tempo.config.TempoConfig()").replace("public static final TempoConfig CONFIG", "public static final com.tempo.config.TempoConfig CONFIG")
      .replace("SDS.MK4i(L3,", "com.tempo.config.SwerveModules.SDS.MK4i(com.tempo.config.SwerveModules.SdsMk4iGear.L3,").replace("DCMotor.get", "edu.wpi.first.math.system.plant.DCMotor.get").replace(/new Translation2d/g, "new edu.wpi.first.math.geometry.Translation2d").replace("new BumperConfigs", "new com.tempo.config.BumperConfigs");
    disk.set(path, team);
    await checkReadBack(["config"]);
    useRobotStore.getState().setRobot({ mass: "70 kg" });
    await writeCodeFileNow(setupFile());
    expect(disk.get(path)).toBe(team.replace(".withMass(62)", ".withMass(70)"));
  });
});
