import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";
vi.mock("../../features/robot/constantStore", async (original) => ({ ...(await original<typeof import("../../features/robot/constantStore")>()),
  readConnectedConstants: vi.fn(async () => (globalThis as { __catalog?: unknown }).__catalog ?? null),
  sourceConstantScope: vi.fn(() => {
    const values = (globalThis as { __constants?: Record<string, number> }).__constants ?? {};
    return { values, references: Object.fromEntries(Object.keys(values).map((name) => [name, name])), catalog: values };
  }) }));
import { checkReadBack, useReadBackStore } from "../../features/robotCode/readBack";
import { writeRobotProject } from "../../features/robotCode/projectSync";
import { writeCodeFileNow } from "../../features/robotCode/codeProject";
import { workspaceRobotFiles } from "../../features/robotCode/workspaceFiles";
import { setHome } from "../../features/robotCode/destinationEdits";
import { placement } from "../../features/robotCode/where";
import { useCodeActivity } from "../../features/robotCode/codeActivity";
import { useImportStore } from "../../features/robotCode/importEvents";
import { useSettingsStore } from "../../features/settings/settingsStore";
import { DEFAULT_ROBOT, useRobotStore } from "../../features/robot/robotStore";
import { useCodeSyncStore } from "../../features/sync/syncStore";
import { useBindingsStore } from "../../features/bindings/bindingsStore";
import { useEditorStore } from "../../features/paths/pathEditorStore";
import { useAutoEditorStore } from "../../features/autos/autoEditorStore";
import { useProjectStore } from "../../workspace/projectStore";
import { setWorkspaceActivity } from "../../workspace/activity";
import { SWERVE_PRESETS, presetPatch, presetTreadPatch } from "../../features/robot/swervePresets";
import type { RobotConfig } from "../../features/robot/robotStore";
import { GOOGLE_JAVA_FORMAT } from "../javaFormatter";

type Lang = "java" | "python" | "cpp";
const disk = new Map<string, string>();
let failReads = 0;
const bridge = vi.fn(async (command: string, args: Record<string, string>) => {
  if (command === "list_code_files") return [...disk.keys()];
  if (command === "read_code_file") {
    if (failReads > 0) { failReads--; throw new Error("EACCES: file is locked"); }
    if (!disk.has(args.path)) throw new Error("missing");
    return disk.get(args.path);
  }
  if (command === "create_code_file" || command === "write_code_file") {
    disk.set(args.path, args.contents);
    return { changed: true, backupPath: null, backupId: null };
  }
  return undefined;
});
const setupFile = () => workspaceRobotFiles().files.find((file) => file.id === "setup")!;
const robot = () => useRobotStore.getState().config;
const status = () => useReadBackStore.getState().status.config;
const pathOf = (lang: Lang) => placement("setup", lang, useSettingsStore.getState().robotCode[lang])!.path;

beforeEach(() => {
  localStorage.clear(); disk.clear(); bridge.mockClear(); failReads = 0;
  (globalThis as { __catalog?: unknown }).__catalog = null; (globalThis as { __constants?: unknown }).__constants = {};
  vi.stubGlobal("__TAURI__", { core: { invoke: bridge } });
  setWorkspaceActivity("workspace");
  useSettingsStore.setState({ ...useSettingsStore.getInitialState(), codebaseDir: "/robot" }, true);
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

describe.each(["java", "python", "cpp"] as const)("%s", (lang: Lang) => {
  const massCall = (v: number) => lang === "java" ? `.withMass(${v})` : `.with_mass(${v})`;
  it("comment outside the chain", async () => {
    useSettingsStore.getState().update({ defaultLang: lang });
    const path = pathOf(lang);
    await writeRobotProject([setupFile()]);
    const decl = lang === "java" ? "    public static final TempoConfig CONFIG" : lang === "python" ? "CONFIG = (TempoConfig()" : "inline const tempo::TempoConfig kConfig";
    const mark = lang === "python" ? "#" : "//";
    disk.set(path, disk.get(path)!.replace(decl, `${lang === "java" ? "    " : ""}${mark} Weighed with battery on 11/20.\n${decl}`));
    await checkReadBack(["config"]);
    const state = status()?.state ?? null;
    useRobotStore.getState().setRobot({ mass: "70 kg" });
    await writeCodeFileNow(setupFile());
    expect(state).toBe("imported");
    expect(disk.get(path)).toContain(massCall(70));
    expect(disk.get(path)).toContain("Weighed with battery");
  });
  it("a failed read lifts the withheld guard", async () => {
    useSettingsStore.getState().update({ defaultLang: lang });
    const path = pathOf(lang);
    await writeRobotProject([setupFile()]);
    const line = lang === "java" ? "    .withTelemetry(Telemetry.verbose())" : lang === "python" ? "    .with_telemetry(Telemetry.verbose())" : "    .with_telemetry(Telemetry::Verbose())";
    disk.set(path, disk.get(path)!.replace(massCall(62), `${massCall(62)}\n${lang === "java" ? "    " : ""}${line}`));
    await checkReadBack(["config"]);
    expect(robot().keptCode?.[lang]).toBeDefined();
    // a workspace reopened: its file carries no kept lines.
    useRobotStore.getState().setRobot(({ keptCode: _k, writtenCode: _w, ...config }) => ({ ...config, keptCodeWithheld: true }));
    failReads = 1;
    await checkReadBack(["config"]);
    const flag = robot().keptCodeWithheld ?? false;
    useRobotStore.getState().setRobot({ mass: "70 kg" });
    let error: unknown = null;
    try { await writeCodeFileNow(setupFile()); } catch (cause) { error = cause; }
    expect(error).toBeNull();
    expect(flag).toBe(true);
    expect(disk.get(path)).toContain("elemetry");
  });
  it("a reformat with a pending Tempo edit", async () => {
    useSettingsStore.getState().update({ defaultLang: lang });
    const path = pathOf(lang);
    await writeRobotProject([setupFile()]);
    useRobotStore.getState().setRobot({ mass: "70 kg" });
    disk.set(path, disk.get(path)!.replace(massCall(62), `${massCall(62)}  `));
    await checkReadBack(["config"]);
    expect(status()?.state).not.toBe("conflict");
    expect(robot().mass).toBe("70 kg");
  });
});

it("workspace reopen loses constant bindings to kept lines", async () => {
  useSettingsStore.getState().update({ defaultLang: "java" });
  const path = pathOf("java");
  await writeRobotProject([setupFile()]);
  disk.set(path, disk.get(path)!.replace(/\.withFrame\([^)]*\)/, ".withFrame(Constants.W, Constants.L)"));
  (globalThis as { __catalog?: unknown }).__catalog = {};
  (globalThis as { __constants?: unknown }).__constants = { "Constants.W": 0.7, "Constants.L": 0.7 };
  await checkReadBack(["config"]);
  const normal = { kept: (robot().keptCode?.java?.calls ?? []).map((c) => c.text), width: robot().drivetrain.width };
  useRobotStore.getState().setRobot(({ keptCode: _k, writtenCode: _w, ...config }) => ({ ...config, keptCodeWithheld: true }));
  await checkReadBack(["config"]);
  const after = { kept: (robot().keptCode?.java?.calls ?? []).map((c) => c.text) };
  useRobotStore.getState().setRobot((c) => ({ ...c, drivetrain: { ...c.drivetrain, width: "0.8 m" }, constantBindings: undefined }));
  await writeCodeFileNow(setupFile());
  expect(normal.kept).toEqual([]);
  expect(after.kept).toEqual([]);
  expect(disk.get(path)).toContain(".withFrame(0.8,");
});

it("block with a fully qualified name", async () => {
  useSettingsStore.getState().update({ defaultLang: "java" });
  const team = "frc/robot/subsystems/Drive.java";
  disk.set(team, "package frc.robot.subsystems;\n\nimport edu.wpi.first.units.Units;\nimport edu.wpi.first.wpilibj2.command.SubsystemBase;\n\npublic class Drive extends SubsystemBase {\n  private double m = Units.Meters.of(1).baseUnitMagnitude();\n}\n");
  setHome("setup", { path: team, kind: "block" });
  await writeRobotProject([setupFile()]);
  disk.set(team, disk.get(team)!.replace(".withMass(62)", ".withMass(edu.wpi.first.math.util.Units.lbsToKilograms(125))"));
  await checkReadBack(["config"]);
  const state = status()?.state ?? null;
  useRobotStore.getState().setRobot({ obstacleMarginM: 0.2 });
  await writeCodeFileNow(setupFile());
  const text = disk.get(team)!;
  expect(state).toBe("imported");
  expect(text).toContain("edu.wpi.first.math.util.Units.lbsToKilograms(125)");
});

it("My code wins with a reformat", async () => {
  useSettingsStore.getState().update({ defaultLang: "java", bothChange: "code" } as never);
  const path = pathOf("java");
  await writeRobotProject([setupFile()]);
  useRobotStore.getState().setRobot({ mass: "70 kg" });
  disk.set(path, disk.get(path)!.replace(".withMass(62)", ".withMass(62)  "));
  await checkReadBack(["config"]);
  expect(robot().mass).toBe("70 kg");
});

it("F1b comment beside the config in a class block", async () => {
  useSettingsStore.getState().update({ defaultLang: "java" });
  const team = "frc/robot/subsystems/Drive.java";
  disk.set(team, "package frc.robot.subsystems;\n\npublic class Drive {\n  private int x = 1;\n}\n");
  setHome("setup", { path: team, kind: "block" });
  await writeRobotProject([setupFile()]);
  disk.set(team, disk.get(team)!.replace("public static final TempoConfig CONFIG", "// Weighed with battery on 11/20.\n  public static final TempoConfig CONFIG"));
  await checkReadBack(["config"]);
  useRobotStore.getState().setRobot({ mass: "70 kg" });
  await writeCodeFileNow(setupFile());
  expect(disk.get(team)).toContain(".withMass(70)");
  expect(disk.get(team)).toContain("Weighed with battery");
});

describe("a Java setup file whose imports the team's editor or formatter sorted", () => {
  const preset = (label: string, ratio: string) => (config: RobotConfig): RobotConfig => {
    const chosen = SWERVE_PRESETS.find((entry) => entry.label === label)!;
    return { ...config, ...presetTreadPatch(chosen), swervePreset: { label, ratio },
      modules: config.modules.map((module) => ({ ...module, ...presetPatch(chosen, chosen.ratios.find((entry) => entry.name === ratio)!) })) };
  };
  const staticGears = (text: string) => text.split("\n").filter((line) => /^import static com\.tempo\.config\.SwerveModules\.\w+Gear\./.test(line));
  /** the setup file written for MK4i L2, with its mass edited and its imports put in another order by `reorder`. */
  async function reordered(reorder: (text: string) => string) {
    useSettingsStore.getState().update({ defaultLang: "java" });
    useRobotStore.getState().setRobot(preset("SDS MK4i", "L2"));
    await writeRobotProject([setupFile()]);
    disk.set(pathOf("java"), reorder(disk.get(pathOf("java"))!.replace(".withMass(62)", ".withMass(58)")));
    await checkReadBack(["config"]);
    expect(robot().mass).toBe("58 kg");
  }
  /** Organize Imports: plain imports sorted, then static ones. */
  const organize = (text: string) => {
    const lines = text.split("\n");
    const imports = lines.filter((line) => line.startsWith("import "));
    const at = lines.findIndex((line) => line.startsWith("import "));
    const sorted = [...imports.filter((line) => !line.startsWith("import static")).sort(), "", ...imports.filter((line) => line.startsWith("import static")).sort()];
    return [...lines.slice(0, at), ...sorted, ...lines.slice(at).filter((line) => !line.startsWith("import "))].join("\n");
  };

  it.each([["SDS MK4", "L2"], ["SDS MK4i", "L3"], ["SDS MK4n", "L2+"]])("imports only the %s %s gear after a preset change", async (label, ratio) => {
    await reordered(organize);
    useRobotStore.getState().setRobot(preset(label, ratio));
    await writeCodeFileNow(setupFile());
    const after = disk.get(pathOf("java"))!;
    expect(after).toContain(".withMass(58)");
    // the chain's gear is imported once, from the new module's gear enum.
    const chosen = SWERVE_PRESETS.find((entry) => entry.label === label)!;
    const member = chosen.ratios.find((entry) => entry.name === ratio)!.member;
    expect(staticGears(after).filter((line) => line.endsWith(`.${member};`))).toEqual([`import static com.tempo.config.SwerveModules.${chosen.gearEnum}.${member};`]);
    expect(after).toContain(`(${member},`);
  });

  it.skipIf(!GOOGLE_JAVA_FORMAT)("imports only the new gear after the file was formatted with google-java-format", async () => {
    await reordered(GOOGLE_JAVA_FORMAT!);
    useRobotStore.getState().setRobot(preset("SDS MK4", "L2"));
    await writeCodeFileNow(setupFile());
    const after = disk.get(pathOf("java"))!;
    expect(staticGears(after)).toEqual(["import static com.tempo.config.SwerveModules.SdsMk4Gear.L2;"]);
    expect(after).toContain("SDS.MK4(L2,");
  });
});
