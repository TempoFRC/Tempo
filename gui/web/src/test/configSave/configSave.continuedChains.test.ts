import { execFileSync } from "node:child_process";
import { describe, expect, it } from "vitest";
import { withStatement } from "../../features/robot/code/chainSyntax";
import { discoverRobotConfig } from "../../features/sync/configSource";
import type { RobotConfig } from "../../features/robot/robotStore";
import { PYTHON } from "../stubToolchains";
import { checkReadBack, disk, installFlow, pathOf, robot, setupFile, useRobotStore, useSettingsStore, writeCodeFileNow, writeRobotProject, type Lang } from "./flowHarness";
import { edit, file, frame, M, mass, O, read, swerve, write, type L } from "./harness";

const LANGUAGES: L[] = ["java", "python", "cpp"];
const compiles = (text: string) => {
  execFileSync(PYTHON!, ["-I", "-c", "import sys; compile(sys.stdin.read(), 'cfg.py', 'exec')"], { input: text, stdio: ["pipe", "pipe", "pipe"] });
  return true;
};
const lag = (l: L, v: number) => l === "java" ? `.withLag(${v})` : `.with_lag(${v})`;
const noLag = (c: RobotConfig) => ({ ...c, tuning: { ...c.tuning, lagS: undefined } });
const terrain = (l: L, caps: string) => l === "java" ? `.withTerrain(new TerrainConfigs()${caps})`
  : l === "python" ? `.with_terrain(TerrainConfigs()${caps})` : `.with_terrain(tempo::TerrainConfigs{}${caps})`;
const SUPPLY: Record<L, string> = {
  java: ".withModule(SDS.MK4i(L3, DCMotor.getKrakenX60Foc(1), 60, 40).supplyCurrentLimit(30))",
  python: ".with_module(SwerveModules.SDS.MK4i(SwerveModules.SdsMk4iGear.L3, DCMotor.krakenX60FOC(1), 60, 40).supply_current_limit(30))",
  cpp: ".with_module(tempo::SwerveModules::SDS::MK4i(tempo::SwerveModules::SdsMk4iGear::L3, tempo::DcMotor::kraken_x60_foc(), 60.0, 40.0).supply_current_limit(30))",
};

describe("a Python chain continued with backslashes", () => {
  const header = "from tempo import TempoConfig, SwerveModules\nfrom wpimath.system.plant import DCMotor\n\n";
  const chain = (calls: string[]) => `CONFIG = TempoConfig() \\\n${calls.map((call, index) => `    ${call}${index < calls.length - 1 ? " \\" : ""}`).join("\n")}\n`;
  const save = (source: string, change: Parameters<typeof edit>[1]) => withStatement(source, "python", write(edit(read(source, "python"), change)).config)!;
  it.each([
    ["at the end of the file", `${header}${chain(swerve("python"))}`, { obstacleMarginM: 0.2 }],
    ["in the middle", `${header}${chain([M.python, O.python, mass("python", 54), frame("python"), lag("python", 0.05)])}`, { obstacleMarginM: 0.2 }],
    ["a value only", `${header}${chain(swerve("python"))}`, { mass: "60 kg" }],
    ["with code after it", `${header}${chain(swerve("python"))}\nNEXT = 1\n`, { obstacleMarginM: 0.2 }],
    ["with a comment after it", `${header}${chain(swerve("python"))}\n# end of file\n`, { obstacleMarginM: 0.2 }],
  ] as const)("adds a setting %s and stays valid", (_name, source, change) => {
    const saved = save(source, change as Partial<RobotConfig>);
    expect(compiles(saved)).toBe(true);
    if ("obstacleMarginM" in change) expect(saved).toMatch(/\.with_obstacle_margin\(0\.2\)/);
    if (source.includes("NEXT = 1")) expect(saved).toContain("\nNEXT = 1\n");
    if (source.includes("# end of file")) expect(saved).toContain("\n# end of file\n");
  });
  it("removes the last setting and leaves no dangling backslash", () => {
    const saved = save(`${header}${chain([...swerve("python"), lag("python", 0.05)])}\nNEXT = 1\n`, noLag);
    expect(saved).not.toContain("with_lag");
    expect(compiles(saved)).toBe(true);
  });
});

describe.each(LANGUAGES)("%s", (l) => {
  it("clearing a repeated setting leaves no earlier call to take over", () => {
    const s = read(file(l, swerve(l, lag(l, 0.1), lag(l, 0.03))), l);
    const saved = write(edit(s, noLag)).config;
    expect(saved).not.toMatch(/\.with_?[Ll]ag\(/);
    expect(read(saved, l).cfg.tuning?.lagS).toBeUndefined();
  });
  it("editing the second of two caps on one terrain edits the one the library keeps", () => {
    const s = read(file(l, swerve(l, terrain(l, '.cap("bumpLeft", 1).cap("bumpLeft", 2)'))), l);
    const caps = s.cfg.tuning!.terrain!.caps!;
    const saved = write(edit(s, (c) => ({ ...c, tuning: { ...c.tuning, terrain: { ...c.tuning!.terrain, caps: caps.map((cap, index) => index === caps.length - 1 ? { ...cap, mps: 3 } : cap) } } }))).config;
    expect(saved.match(/\.cap\([^)]*\)/g)).toEqual(['.cap("bumpLeft", 1)', '.cap("bumpLeft", 3.0)']);
  });
  it("clearing a supply limit stated twice clears both", () => {
    const s = read(file(l, [SUPPLY[l], O[l], mass(l, 54), frame(l)]), l);
    expect(s.cfg.supplyCurrentLimit).toBe("30");
    const saved = write(edit(s, { supplyCurrentLimit: "" })).config;
    expect(saved).not.toMatch(/supply_?[Cc]urrent/);
    expect(discoverRobotConfig(saved, l, s.cfg)!.config.supplyCurrentLimit).toBe("");
  });
});

describe("through a real save", () => {
  installFlow();
  const massRe = (lang: Lang) => lang === "java" ? /\.withMass\([^)]*\)/ : /\.with_mass\([^)]*\)/;
  const after = (lang: Lang, extra: string) => (text: string) => text.replace(massRe(lang), (call) => `${call}\n        ${extra}`);
  async function flow(lang: Lang, transform: (text: string) => string, change: (c: RobotConfig) => RobotConfig) {
    useSettingsStore.getState().update({ defaultLang: lang });
    const path = pathOf(lang);
    await writeRobotProject([setupFile()]);
    disk.set(path, transform(disk.get(path)!));
    await checkReadBack(["config"]);
    useRobotStore.getState().setRobot(change);
    await writeCodeFileNow(setupFile());
    return disk.get(path)!;
  }
  it.each(LANGUAGES)("%s clears a repeated lag", async (lang) => {
    const saved = await flow(lang, after(lang, `${lag(lang, 0.1)}\n        ${lag(lang, 0.03)}`), noLag);
    expect(saved).not.toMatch(/\.with_?[Ll]ag\(/);
  });
  it.each(LANGUAGES)("%s edits a repeated cap", async (lang) => {
    const saved = await flow(lang, after(lang, terrain(lang, '.cap("bumpLeft", 1).cap("bumpLeft", 2)')), (c) => {
      const caps = c.tuning!.terrain!.caps!;
      return { ...c, tuning: { ...c.tuning, terrain: { ...c.tuning!.terrain, caps: caps.map((cap, index) => index === caps.length - 1 ? { ...cap, mps: 3 } : cap) } } };
    });
    expect(saved.match(/\.cap\([^)]*\)/g)).toEqual(['.cap("bumpLeft", 1)', '.cap("bumpLeft", 3.0)']);
  });
  it("a backslash chain takes a new call", async () => {
    const saved = await flow("python", (text) => {
      const at = text.indexOf("CONFIG = (TempoConfig()");
      const lines = text.slice(at).replace("CONFIG = (TempoConfig()", "CONFIG = TempoConfig()").trimEnd().replace(/\)$/, "").split("\n");
      return text.slice(0, at) + lines.map((line, index) => index < lines.length - 1 ? `${line} \\` : line).join("\n") + "\n";
    }, (c) => ({ ...c, obstacleMarginM: 0.2 }));
    expect(saved).toContain(".with_obstacle_margin(0.2)");
    expect(compiles(saved)).toBe(true);
    expect(robot().obstacleMarginM).toBe(0.2);
  });
});
