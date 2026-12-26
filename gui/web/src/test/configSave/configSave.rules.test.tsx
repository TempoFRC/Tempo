import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";
import { cleanup, fireEvent, render, screen } from "@testing-library/react";
vi.mock("../../features/robot/constantStore", async (original) => ({ ...(await original<typeof import("../../features/robot/constantStore")>()),
  readConnectedConstants: vi.fn(async () => (globalThis as { __catalog?: unknown }).__catalog ?? null),
  sourceConstantScope: vi.fn(() => {
    const values = (globalThis as { __constants?: Record<string, number> }).__constants ?? {};
    return { values, references: Object.fromEntries(Object.keys(values).map((name) => [name, name])), catalog: values };
  }) }));
import { RobotConfig } from "../../features/robot/RobotConfig";
import { DEFAULT_ROBOT, useRobotStore } from "../../features/robot/robotStore";
import { robotSetupCode } from "../../features/robot/code/robotSetupCode";
import { importedPathLimits } from "../../features/robot/defaultLimits";
import { heldSettings } from "../../features/robot/tuning";
import { useSettingsStore } from "../../features/settings/settingsStore";
import { discoverRobotConfig } from "../../features/sync/configSource";
import { checkReadBack, useReadBackStore } from "../../features/robotCode/readBack";
import { writeRobotProject } from "../../features/robotCode/projectSync";
import { writeCodeFileNow } from "../../features/robotCode/codeProject";
import { workspaceRobotFiles } from "../../features/robotCode/workspaceFiles";
import { setHome } from "../../features/robotCode/destinationEdits";
import { useCodeActivity } from "../../features/robotCode/codeActivity";
import { useImportStore } from "../../features/robotCode/importEvents";
import { useCodeSyncStore } from "../../features/sync/syncStore";
import { useBindingsStore } from "../../features/bindings/bindingsStore";
import { useEditorStore } from "../../features/paths/pathEditorStore";
import { useAutoEditorStore } from "../../features/autos/autoEditorStore";
import { useProjectStore } from "../../workspace/projectStore";
import { setWorkspaceActivity } from "../../workspace/activity";
import { edit, file, frame, M, mass, O, read, swerve, write, type L } from "./harness";
import { changeWpilibYear, configKey, saveTracking } from "../../features/robotCode/writtenFiles";

const LANGUAGES: L[] = ["java", "python", "cpp"];
const call = (name: string, lang: L, ...args: string[]) => `.${lang === "java" ? name : name.replace(/[A-Z]/g, (c) => `_${c.toLowerCase()}`)}(${args.join(", ")})`;
const head = (type: string, lang: L) => lang === "java" ? `new ${type}()` : lang === "python" ? `${type}()` : `tempo::${type}{}`;
const margin = { obstacleMarginM: 0.2 };

describe("a save edits only what changed", () => {
  it.each(LANGUAGES)("leaves a %s file byte for byte when nothing changed", (lang) => {
    const text = file(lang, [`${lang === "python" ? "#" : "//"} drive base`, M[lang], O[lang], frame(lang), mass(lang, 54), `${lang === "python" ? "#" : "//"} tuned on carpet`, call("withLag", lang, "0.02")]);
    const s = read(text, lang);
    const statement = s.cfg.writtenCode![lang]!.statement;
    expect(write(s).config).toBe(statement);
  });

  it.each(LANGUAGES)("changes one %s number and no other byte", (lang) => {
    const calls = [M[lang], O[lang], frame(lang, "0.660,   0.66"), `${lang === "python" ? "#" : "//"} weighed`, mass(lang, 54), call("withLag", lang, "0.020")];
    const s = read(file(lang, calls), lang);
    const before = write(s).config;
    const after = write(edit(s, { mass: "60 kg" })).config;
    expect(after).toBe(before.replace(mass(lang, 54), mass(lang, 60)));
  });

  it.each(LANGUAGES)("adds a new %s call in its place and removes it again", (lang) => {
    const s = read(file(lang, [M[lang], O[lang], mass(lang, 54), frame(lang)]), lang);
    const before = write(s).config;
    const added = write(edit(s, margin)).config;
    expect(added).toContain(call("withObstacleMargin", lang, "0.2"));
    expect(write(edit(s, {})).config).toBe(before);
  });
});

describe("a value left to a default", () => {
  it("is stated once the default moves away from it", () => {
    const s = read(file("java", swerve("java")), "java");
    const text = write(edit(s, { swervePreset: { label: "WCP Swerve X2S", ratio: "X1 (15t)" } })).config;
    expect(text).toContain("SwerveX2s");
    expect(text).toContain(".wheelRadius(0.0508)");
  });

  it("writes the mass a tank needs when a mecanum config had none", () => {
    const mecanum = { ...structuredClone(DEFAULT_ROBOT), drivetrainType: "mecanum" as const, swervePreset: null, mass: "54 kg" };
    const line = ".withMecanum(new MecanumConfigs().strafeEfficiency(0.7))";
    const found = read(file("java", [line, frame("java"), ".withLimits(new LimitsConfigs().maxVelocity(3).maxAcceleration(4).maxCentripetal(5))"]), "java", mecanum);
    expect(write(edit(found, { drivetrainType: "differential" })).config).toContain(".withMass(54)");
  });
});

describe("repeated calls follow the library", () => {
  const SUPPLIER: Record<L, string> = { java: "kLag::get", python: "k_lag.get", cpp: "[&] { return kLag.Get(); }" };

  it.each(LANGUAGES)("reads the later of two %s lag calls and edits only it", (lang) => {
    const first = call("withLag", lang, SUPPLIER[lang]), second = call("withLag", lang, "0.03");
    const s = read(file(lang, [...swerve(lang), first, second]), lang);
    expect(s.cfg.tuning?.lagS).toBe(0.03);
    expect(heldSettings(s.cfg.keptCode, s.cfg.writtenCode, lang).has("lagS")).toBe(false);
    const text = write(edit(s, (c) => ({ ...c, tuning: { ...c.tuning, lagS: 0.05 } }))).config;
    expect(text).toContain(first);
    expect(text).toContain(call("withLag", lang, "0.05"));
    expect(text).not.toContain(second);
  });

  it.each(LANGUAGES)("holds a %s setting whose last call is a variable", (lang) => {
    const s = read(file(lang, [...swerve(lang), call("withLag", lang, "0.03"), call("withLag", lang, SUPPLIER[lang])]), lang);
    expect(heldSettings(s.cfg.keptCode, s.cfg.writtenCode, lang).has("lagS")).toBe(true);
    expect(write(edit(s, margin)).config).toContain(call("withLag", lang, SUPPLIER[lang]));
  });

  it.each(LANGUAGES)("never merges two %s limits groups", (lang) => {
    const limits = (member: string) => call("withLimits", lang, `${head("LimitsConfigs", lang)}${member}`);
    const first = limits(call("maxVelocity", lang, "3")), second = limits(call("maxAcceleration", lang, "6"));
    const found = discoverRobotConfig(file(lang, [...swerve(lang), first, second]), lang, structuredClone(DEFAULT_ROBOT))!;
    expect(found.defaults).toEqual({ maxA: 6 });
    const s = read(file(lang, [...swerve(lang), first, second]), lang);
    const text = write({ ...s, limits: { ...s.limits, maxA: 7 } }).config;
    expect(text).toContain(first);
    expect(text).toContain(limits(call("maxAcceleration", lang, "7")));
  });

  it("keeps the last of two members of a group", () => {
    const line = ".withLimits(new LimitsConfigs().maxVelocity(kMax).maxVelocity(3.5))";
    const found = discoverRobotConfig(file("java", [...swerve("java"), line]), "java", structuredClone(DEFAULT_ROBOT))!;
    expect(found.defaults).toEqual({ maxV: 3.5 });
    expect(found.config.keptCode).toBeUndefined();
  });
});

describe("a file the library would refuse stays refused", () => {
  it.each(LANGUAGES)("keeps both %s drivetrains", (lang) => {
    const tank = call("withTank", lang, "kTank");
    const text = write(edit(read(file(lang, [...swerve(lang), tank]), lang), margin)).config;
    expect(text).toContain(tank);
    expect(text).toContain(lang === "java" ? ".withModule(" : ".with_module(");
  });

  it.each(LANGUAGES)("adds no %s offsets to a swerve config without them", (lang) => {
    const first = read(file(lang, swerve(lang)), lang);
    const second = read(file(lang, [M[lang], mass(lang, 54), frame(lang)]), lang, first.cfg);
    expect(write(edit(second, margin)).config).not.toMatch(/with_?[mM]odule_?[oO]ffsets/);
  });

  it.each(LANGUAGES)("keeps bad %s replanning values as written and locked", (lang) => {
    for (const [name, value, key] of [["drift", "-1", "replanning.drift"], ["rate", "0", "replanning.rate"], ["blend", "-0.5", "replanning.blend"]]) {
      const member = call(name, lang, value);
      const s = read(file(lang, swerve(lang, call("withReplanning", lang, `${head("ReplanningConfigs", lang)}${member}`))), lang);
      expect(heldSettings(s.cfg.keptCode, s.cfg.writtenCode, lang).has(key)).toBe(true);
      expect(write(edit(s, margin)).config).toContain(member);
    }
  });
});

describe("what the GUI can't write is locked", () => {
  beforeEach(() => cleanup());
  const open = (source: string, lang: L) => {
    const initial = useSettingsStore.getInitialState();
    const found = discoverRobotConfig(source, lang, structuredClone(DEFAULT_ROBOT))!;
    useSettingsStore.setState({ ...initial, defaultLang: lang, units: "m", ...importedPathLimits(found.defaults, initial, found.config, found.heldLimits) }, true);
    useRobotStore.setState({ config: found.config });
    render(<RobotConfig />);
  };

  it("shows a held module as locked, with the drivetrain type", () => {
    open(file("java", [".withModule(kModule)", O.java, mass("java", 54), frame("java")]), "java");
    for (const name of ["Drive motor", "Wheel radius", "Module preset", "Drivetrain type"]) expect(screen.getByRole("note", { name: `${name} is set in code` })).toBeInTheDocument();
    expect(screen.queryByRole("radiogroup", { name: "Drivetrain type" })).toBeNull();
  });

  it("locks the drivetrain type with held offsets", () => {
    open(file("java", [M.java, ".withModuleOffsets(kOffsets)", mass("java", 54), frame("java")]), "java");
    expect(screen.getByRole("note", { name: "Drivetrain type is set in code" })).toBeInTheDocument();
    expect(screen.getByRole("note", { name: "Front left X is set in code" })).toBeInTheDocument();
  });

  it("tells the team what a year change could not translate", () => {
    const source = `import edu.wpi.first.units.Units;\n${file("java", [...swerve("java"), ".withTelemetry(new edu.wpi.first.wpilibj.Notifier(() -> {}))"])}`;
    open(source, "java");
    expect(screen.queryByRole("alert")).toBeNull();
    cleanup();
    // the file is tracked under 2026 when the user changes the year.
    useSettingsStore.getState().update({ codebaseDir: "/robot" });
    saveTracking({ [configKey()!]: { text: source, setup: "", year: "2026" } });
    changeWpilibYear("2027");
    render(<RobotConfig />);
    expect(screen.getByRole("alert")).toHaveTextContent("edu.wpi.first.wpilibj.Notifier");
  });

  it("puts the value back after a kept line is removed", () => {
    open(file("java", swerve("java", ".withLag(kLag)")), "java");
    fireEvent.click(screen.getByRole("button", { name: "Remove .withLag(kLag)" }));
    expect(robotSetupCode(useRobotStore.getState().config, "java", "2026").config).not.toContain("kLag");
    expect(screen.getByRole("textbox", { name: "Lag" })).toBeInTheDocument();
  });
});

describe("year changes", () => {
  it("translates the kept C++ spellings and leaves a right file alone", () => {
    const text = `#include <units/length.h>\n#include <frc/geometry/Translation2d.h>\n${file("cpp", [M.cpp,
      ".with_module_offsets(frc::Translation2d{11_in, 11_in}, frc::Translation2d{11_in, -11_in}, frc::Translation2d{-11_in, 11_in}, frc::Translation2d{-11_in, -11_in})", mass("cpp", 54), frame("cpp")])}`;
    const s = read(text, "cpp");
    expect(write(s).config).toContain("frc::Translation2d{11_in, 11_in}");
    const next = write({ ...s, year: "2027", respell: true });
    expect(next.config).toContain("wpi::math::Translation2d{11_in, 11_in}");
    expect(next.imports).toContain("#include <wpi/units/length.hpp>");
    expect(next.imports).toContain("#include <wpi/math/geometry/Translation2d.hpp>");
    expect(next.untranslated).toEqual([]);
  });

  it("names a WPILib class it has no translation for", () => {
    const s = read(file("cpp", [...swerve("cpp"), ".with_telemetry(frc::Notifier{})"]), "cpp");
    expect(write({ ...s, year: "2027", respell: true }).untranslated).toContain("frc::Notifier");
  });
});

describe("a kept line in a marked block", () => {
  const disk = new Map<string, string>();
  const bridge = vi.fn(async (command: string, args: Record<string, string>) => {
    if (command === "list_code_files") return [...disk.keys()];
    if (command === "read_code_file") { if (!disk.has(args.path)) throw new Error("missing"); return disk.get(args.path); }
    if (command === "create_code_file" || command === "write_code_file") { disk.set(args.path, args.contents); return { changed: true, backupPath: null, backupId: null }; }
    return undefined;
  });
  const setupFile = () => workspaceRobotFiles().files.find((entry) => entry.id === "setup")!;
  beforeEach(() => {
    localStorage.clear(); disk.clear(); bridge.mockClear();
    (globalThis as { __catalog?: unknown }).__catalog = null; (globalThis as { __constants?: unknown }).__constants = {};
    vi.stubGlobal("__TAURI__", { core: { invoke: bridge } });
    setWorkspaceActivity("workspace");
    useSettingsStore.setState({ ...useSettingsStore.getInitialState(), codebaseDir: "/robot", defaultLang: "java" }, true);
    useRobotStore.setState({ config: { ...structuredClone(DEFAULT_ROBOT), mass: "62 kg" } });
    useBindingsStore.setState(useBindingsStore.getInitialState(), true);
    useEditorStore.setState(useEditorStore.getInitialState(), true);
    useAutoEditorStore.setState(useAutoEditorStore.getInitialState(), true);
    useCodeSyncStore.setState({ master: true, live: {}, status: {}, pending: {}, notices: [] });
    useReadBackStore.setState({ status: {}, removed: null });
    useImportStore.setState({ events: {}, toast: null, toastResult: null, askAgain: {} });
    useCodeActivity.setState({ entries: [] });
    useProjectStore.setState({ paths: {}, autos: {} });
  });
  afterEach(() => { vi.unstubAllGlobals(); setWorkspaceActivity("workspace"); });

  it("keeps a fully qualified game pack through an unrelated edit", async () => {
    const team = "frc/robot/subsystems/Drive.java";
    disk.set(team, "package frc.robot.subsystems;\n\npublic class Drive {\n  private int x = 1;\n}\n");
    setHome("setup", { path: team, kind: "block" });
    await writeRobotProject([setupFile()]);
    const line = ".withGamePack(com.tempo.GamePack.bundled(com.tempo.GamePacks.REBUILT_2026))";
    disk.set(team, disk.get(team)!.replace(".withMass(62)", `.withMass(62)\n        ${line}`));
    await checkReadBack(["config"]);
    expect(useReadBackStore.getState().status.config?.state).toBe("imported");
    useRobotStore.getState().setRobot({ mass: "70 kg" });
    await writeCodeFileNow(setupFile());
    expect(disk.get(team)).toContain(line);
    expect(disk.get(team)).toContain(".withMass(70)");
  });

  it("changes one value of a whole file and no other byte, the team's own imports included", async () => {
    await writeRobotProject([setupFile()]);
    const at = [...disk.keys()].find((key) => key.endsWith(setupFile().destination.path))!;
    const team = disk.get(at)!.replace("import com.tempo.config.TempoConfig;", "import static edu.wpi.first.units.Units.Pounds;\nimport com.tempo.config.LimitsConfigs;\nimport com.tempo.config.TempoConfig;")
      .replace("    public static final TempoConfig CONFIG", "    // Weighed with the battery.\n    public static final TempoConfig CONFIG")
      .replace(".withMass(62)", ".withMass(Pounds.of(120)) // competition weight")
      .replace(".withFrame(0.66, 0.66)", ".withFrame(0.66,   0.66)\n        .withLag(kLag::get)\n        .withLag(0.03)\n        .withLimits(new LimitsConfigs().maxVelocity(kMaxV).maxAcceleration(8.5))");
    disk.set(at, team);
    await checkReadBack(["config"]);
    expect(useReadBackStore.getState().status.config?.state).toBe("imported");
    useRobotStore.getState().setRobot({ mass: "125 lb" });
    await writeCodeFileNow(setupFile());
    expect(disk.get(at)).toBe(team.replace("Pounds.of(120)", "Pounds.of(125)"));
  });

  it("keeps a binding through a reopened workspace", async () => {
    await writeRobotProject([setupFile()]);
    const path = setupFile().destination.path;
    const at = [...disk.keys()].find((key) => key.endsWith(path))!;
    disk.set(at, disk.get(at)!.replace(/\.withFrame\([^)]*\)/, ".withFrame(Constants.W, Constants.L)"));
    (globalThis as { __catalog?: unknown }).__catalog = {};
    (globalThis as { __constants?: unknown }).__constants = { "Constants.W": 0.7, "Constants.L": 0.7 };
    await checkReadBack(["config"]);
    expect(useRobotStore.getState().config.constantBindings?.frameWidth?.expression).toBe("Constants.W");
    useRobotStore.getState().setRobot(({ keptCode: _k, writtenCode: _w, constantBindings: _b, ...config }) => ({ ...config, keptCodeWithheld: true }));
    await checkReadBack(["config"]);
    expect(useRobotStore.getState().config.constantBindings?.frameWidth?.expression).toBe("Constants.W");
    expect(useRobotStore.getState().config.keptCodeWithheld).toBeUndefined();
  });
});
