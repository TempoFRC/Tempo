import { afterEach, beforeEach, describe, expect, it, onTestFinished, vi } from "vitest";
import { act, renderHook, waitFor } from "@testing-library/react";
import { LIVE_DEBOUNCE_MS, onLiveWrite, SCOPE_CHANGED, setLiveUpdate, setMasterLive, updateFile, useCodeSync } from "./liveUpdate";
import { setReadEditsBack } from "../robotCode/fileControl";
import { removeHome } from "../robotCode/homes";
import { withSourceLock } from "./codeSync";
import { liveScopeOf, reloadLiveUpdates, sameFileScope, saveLiveUpdates, useCodeSyncStore } from "./syncStore";
import { findSourceDestinations, initializeAtDestination } from "./sourceDestinations";
import { prepareSyncSections } from "./syncSource";
import { convertManagedSource } from "./plainSource";
import type { ManagedSection } from "./managedSource";
import { autosFileCode } from "./syncPayload";
import { useSettingsStore } from "../settings/settingsStore";
import { DEFAULT_ROBOT, useRobotStore } from "../robot/robotStore";
import { useBindingsStore } from "../bindings/bindingsStore";
import { useEditorStore } from "../paths/pathEditorStore";
import { useAutoEditorStore } from "../autos/autoEditorStore";
import type { CodeDestinations, CodeHome, Piece } from "../robotCode/destinations";
import { migrateCodeSyncConnections } from "../robotCode/connectionMigration";
import { homesFromLegacy, legacyLiveScope, legacyPlace, legacySettings, migrateLiveScopes, type LegacySettings } from "../robotCode/homeMigration";
import { placement } from "../robotCode/where";
import { workspaceRobotFiles } from "../robotCode/workspaceFiles";
import { writeRobotProject } from "../robotCode/projectSync";
import { OldSetupError } from "../robotCode/oldSetup";
import { SETUP_FILE_NOTE } from "../robotCode/projectFiles";
import { writeCodeFileNow } from "../robotCode/codeProject";
import { checkReadBack, forgetWritten, forgettable, useReadBackStore } from "../robotCode/readBack";
import { readLocalTracking, trackingKey, writtenFile } from "../robotCode/writtenFiles";
import { definitionSources } from "../../code";
import { useProjectStore } from "../../workspace/projectStore";
import { setWorkspaceActivity } from "../../workspace/activity";
import { DEPOT_RUN, DEPOT_SWEEP } from "../../code/testFixtures";
import { insertedDestinations, ownFileDestinations } from "../../test/destinations";

type Lang = "java" | "python" | "cpp";
const disk = new Map<string, string>();
const bridge = vi.fn(async (command: string, args: Record<string, string>) => {
  if (command === "list_code_files") return [...disk.keys()];
  if (command === "read_code_file") {
    if (!disk.has(args.path)) throw new Error("missing");
    return disk.get(args.path);
  }
  if (command === "create_code_file" || command === "write_code_file") {
    if (command === "create_code_file") expect(disk.has(args.path)).toBe(false);
    else expect(disk.get(args.path)).toBe(args.expectedContents);
    const changed = disk.get(args.path) !== args.contents;
    disk.set(args.path, args.contents);
    return { changed, backupPath: command === "write_code_file" && changed ? `/backups/${args.path.split("/").at(-1)}` : null };
  }
  return undefined;
});

/** a team class with a constructor, as the WPILib templates have it. */
function teamClass(lang: Lang, name: string, packageName = ""): string {
  const call = lang === "python" ? "self.initialize_hardware()" : lang === "cpp" ? "InitializeHardware();" : "initializeHardware();";
  if (lang === "java") return `${packageName ? `package ${packageName};\n\n` : ""}public class ${name} {\n  public ${name}() {\n    ${call}\n  }\n}\n`;
  if (lang === "python") return `class ${name}:\n    def __init__(self):\n        ${call}\n`;
  return `#include "${name}.h"\n\n${name}::${name}() {\n  ${call}\n}\n`;
}

function useDestinations(lang: Lang, destinations: CodeDestinations) {
  const settings = useSettingsStore.getState();
  settings.update({ defaultLang: lang, robotCode: { ...settings.robotCode, [lang]: destinations } });
}

const pathOf = (piece: Piece, lang: Lang) => placement(piece, lang, useSettingsStore.getState().robotCode[lang])!.path;
/** the destinations with some pieces given another home. */
const withHomes = (destinations: CodeDestinations, homes: Partial<Record<Piece, CodeHome>>): CodeDestinations =>
  ({ ...destinations, homes: { ...destinations.homes, ...homes } });
const TEAM_AUTOS: CodeHome = { path: "frc/robot/TeamAutos.java", kind: "file", scope: "frc.robot" };
const ROBOT_SETUP: CodeHome = { path: "frc/robot/RobotSetup.java", kind: "file", scope: "frc.robot" };
const massText = (lang: Lang, kilograms: number) => lang === "java" ? `.withMass(${kilograms})` : `.with_mass(${kilograms})`;
/** the call that hands the config to Tempo, which is robot code's own and never in a file Tempo writes whole. */
const CONFIGURE_CALL = /(?:Tempo\.|wpi::)configure\(/;
const setupFile = () => workspaceRobotFiles().files.find((file) => file.id === "setup")!;
const edit = (path: string, from: string, to: string) => {
  const text = disk.get(path)!;
  expect(text).toContain(from);
  disk.set(path, text.replace(from, to));
};

beforeEach(() => {
  localStorage.clear(); disk.clear(); bridge.mockClear();
  vi.stubGlobal("__TAURI__", { core: { invoke: bridge } });
  setWorkspaceActivity("workspace");
  useSettingsStore.setState({ ...useSettingsStore.getInitialState(), robotCode: insertedDestinations(), codebaseDir: "/robot" }, true);
  useRobotStore.setState({ config: { ...structuredClone(DEFAULT_ROBOT), mass: "62 kg" } });
  useBindingsStore.setState(useBindingsStore.getInitialState(), true);
  useEditorStore.setState(useEditorStore.getInitialState(), true);
  useAutoEditorStore.setState(useAutoEditorStore.getInitialState(), true);
  useReadBackStore.setState({ status: {} });
  useCodeSyncStore.setState({ master: true, live: {}, status: {}, pending: {}, notices: [] });
  useReadBackStore.setState({ status: {}, removed: null });
  useProjectStore.setState({ paths: { [DEPOT_RUN.id]: structuredClone(DEPOT_RUN) }, autos: { [DEPOT_SWEEP.id]: structuredClone(DEPOT_SWEEP) } });
});
afterEach(() => { vi.unstubAllGlobals(); setWorkspaceActivity("workspace"); });

const LAYOUTS = {
  "a file of its own for each piece": (lang: Lang): CodeDestinations => ownFileDestinations()[lang],
  "autos inside RobotContainer": (lang: Lang): CodeDestinations => insertedDestinations()[lang],
  "whole files in folders of a custom package": (lang: Lang): CodeDestinations => ({ homes: lang === "python" ? {
    setup: { path: "team/config/robot_setup.py", kind: "file" },
    autos: { path: "team/autos/team_autos.py", kind: "file" },
    poses: { path: "team/AutoPoses.py", kind: "file" },
  } : {
    setup: { path: `team/config/RobotSetup.${lang === "java" ? "java" : "h"}`, kind: "file", scope: "team.config" },
    autos: { path: `team/autos/TeamAutos.${lang === "java" ? "java" : "h"}`, kind: "file", scope: "team.autos" },
    poses: { path: `team/AutoPoses.${lang === "java" ? "java" : "h"}`, kind: "file", scope: "team" },
  } }),
};

describe.each(["java", "python", "cpp"] as const)("%s Live update", (lang) => {
  it.each(Object.keys(LAYOUTS) as (keyof typeof LAYOUTS)[])("connects, writes and reads back with %s", async (layout) => {
    const destinations = LAYOUTS[layout](lang);
    useDestinations(lang, destinations);
    const autos = pathOf("autos", lang);
    if (destinations.homes.autos?.kind === "block") disk.set(autos, teamClass(lang, "RobotContainer", lang === "java" ? "frc.robot" : ""));
    const setup = pathOf("setup", lang);

    const ids = workspaceRobotFiles().files.map((file) => file.id);
    expect([...ids].sort()).toEqual(["autos", "poses", "setup"]);
    for (const id of ids) await setLiveUpdate(id, true);
    for (const id of ids) {
      expect(useCodeSyncStore.getState().status[id], id).toEqual({ state: "synced", message: "Up to date" });
    }
    expect(disk.get(autos)).toContain(lang === "python" ? "depot_run" : "depotRun");
    expect(disk.get(setup)!.split("\n")[0]).toBe(`${lang === "python" ? "#" : "//"} ${SETUP_FILE_NOTE}`);
    expect(disk.get(setup)).toContain(massText(lang, 62));
    expect(disk.get(setup)).not.toMatch(CONFIGURE_CALL);
    expect(disk.get(pathOf("poses", lang))).toBeDefined();
    // the setup, the poses and a whole autos file are files of their own; an autos block goes into a team file.
    expect(disk.size).toBe(3);

    // a workspace change is written.
    useProjectStore.getState().updatePath(DEPOT_RUN.id, { maxV: 3.9 });
    await updateFile("autos");
    expect(disk.get(autos)).toContain("3.9");

    // a path edited in the file is imported, and the file stays as edited.
    edit(autos, "4.7, 5.05", "4.9, 5.05");
    await updateFile("autos");
    expect(useProjectStore.getState().paths[DEPOT_RUN.id].waypoints[2].x).toBe(4.9);
    expect(useCodeSyncStore.getState().status.autos).toEqual({ state: "synced", message: "Up to date" });
    expect(disk.get(autos)).toContain("4.9, 5.05");

    // the robot configuration edited in the setup file is imported, and the file stays as edited.
    edit(setup, massText(lang, 62), massText(lang, 68));
    const edited = disk.get(setup);
    await updateFile("setup");
    expect(useRobotStore.getState().config.mass).toBe("68 kg");
    expect(useCodeSyncStore.getState().status.setup).toEqual({ state: "synced", message: "Up to date" });
    expect(disk.get(setup)).toBe(edited);

    // and a Tempo change after the import is written again.
    useRobotStore.getState().setRobot({ mass: "70 kg" });
    await updateFile("setup");
    expect(disk.get(setup)).toContain(massText(lang, 70));
    expect(disk.get(setup)).not.toContain(massText(lang, 68));
    expect(disk.get(setup)).not.toMatch(CONFIGURE_CALL);
  });

  it("stops at a configuration changed in both Tempo and the file, and writes nothing", async () => {
    useDestinations(lang, insertedDestinations()[lang]);
    const setup = pathOf("setup", lang);
    const name = setup.split("/").at(-1)!;
    await setLiveUpdate("setup", true);
    await setLiveUpdate("setup", false);
    useRobotStore.getState().setRobot({ mass: "70 kg" });
    edit(setup, massText(lang, 62), massText(lang, 75));
    const edited = disk.get(setup);
    await updateFile("setup", true);
    // the message lists each setting that differs, the mass first and the limits derived from it after.
    const message = useCodeSyncStore.getState().status.setup!.message as string;
    expect(useCodeSyncStore.getState().status.setup!.state).toBe("blocked");
    expect(message.startsWith(`Robot configuration changed in both Tempo and ${name}. Tempo \u2192 ${name}: Robot mass 70 kg \u2192 75 kg`)).toBe(true);
    expect(message.endsWith(". Pick a version, or undo one of the two changes.")).toBe(true);
    expect(useReadBackStore.getState().status.config).toMatchObject({ state: "conflict", versions: true, message });
    expect(disk.get(setup)).toBe(edited);
    expect(useRobotStore.getState().config.mass).toBe("70 kg");
    // undoing the file's edit lets the update write Tempo's.
    edit(setup, massText(lang, 75), massText(lang, 62));
    await updateFile("setup", true);
    expect(useCodeSyncStore.getState().status.setup).toEqual({ state: "synced", message: "Updated" });
    expect(disk.get(setup)).toContain(massText(lang, 70));
  });

  it("stops at code changed around the config in the setup file, until an Overwrite takes Tempo's", async () => {
    useDestinations(lang, insertedDestinations()[lang]);
    const setup = pathOf("setup", lang);
    await setLiveUpdate("setup", true);
    const written = disk.get(setup)!;
    disk.set(setup, `${written}${lang === "java" ? "class Extra {}" : lang === "python" ? "EXTRA = 1" : "struct Extra {};"}\n`);
    const edited = disk.get(setup);
    useRobotStore.getState().setRobot({ mass: "70 kg" });
    await updateFile("setup");
    expect(useCodeSyncStore.getState().status.setup).toEqual({ state: "blocked",
      message: `Only the robot config in ${setup.split("/").at(-1)} can be edited outside Tempo.` });
    expect(useReadBackStore.getState().status.config).toMatchObject({ state: "blocked" });
    expect(disk.get(setup)).toBe(edited);
    // a whole file has no tracked block to forget.
    expect(forgettable("config")).toBe(false);
    const result = await writeRobotProject([setupFile()], { overwrite: [setup] });
    expect(result.backups).toEqual([{ file: setupFile().destination.file, path: `/backups/${setup.split("/").at(-1)}` }]);
    expect(disk.get(setup)).toBe(setupFile().text);
    expect(disk.get(setup)).toContain(massText(lang, 70));
    await updateFile("setup");
    expect(useCodeSyncStore.getState().status.setup).toEqual({ state: "synced", message: "Up to date" });
  });

  it("reads back a setup file already in a project Tempo has not written to", async () => {
    useDestinations(lang, insertedDestinations()[lang]);
    const setup = pathOf("setup", lang);
    disk.set(setup, setupFile().text.replace(massText(lang, 62), massText(lang, 68)));
    const existing = disk.get(setup);
    await setLiveUpdate("setup", true);
    expect(useRobotStore.getState().config.mass).toBe("68 kg");
    expect(useCodeSyncStore.getState().status.setup).toEqual({ state: "synced", message: "Up to date" });
    expect(disk.get(setup)).toBe(existing);
  });

  it("imports an auto added to and removed from RobotContainer", async () => {
    useDestinations(lang, insertedDestinations()[lang]);
    const autos = pathOf("autos", lang);
    disk.set(autos, teamClass(lang, "RobotContainer", lang === "java" ? "frc.robot" : ""));
    await setLiveUpdate("autos", true);
    const sweep = lang === "python" ? "depot_sweep" : "depotSweep";
    const range = definitionSources(disk.get(autos)!, lang).get(sweep)!;
    const text = disk.get(autos)!;
    const lineStart = text.lastIndexOf("\n", range.start - 1) + 1;
    const copy = range.text.replaceAll(sweep, lang === "python" ? "extra_sweep" : "extraSweep").replace('"Depot Sweep"', '"Extra Sweep"');
    disk.set(autos, `${text.slice(0, range.end)}\n${text.slice(lineStart, range.start)}${copy}${text.slice(range.end)}`);
    await updateFile("autos");
    expect(useCodeSyncStore.getState().status.autos).toEqual({ state: "synced", message: "Up to date" });
    expect(Object.values(useProjectStore.getState().autos).map((auto) => auto.name).sort()).toEqual(["Depot Sweep", "Extra Sweep"]);
    disk.set(autos, text.slice(0, lineStart) + text.slice(range.end).replace(/^[^\n]*\n/, ""));
    await updateFile("autos");
    expect(useProjectStore.getState().autos[DEPOT_SWEEP.id]).toBeUndefined();
    expect(useReadBackStore.getState().removed?.autos.map((auto) => auto.name).sort()).toEqual(["Depot Sweep", "Extra Sweep"]);
  });

  it("forgets a removed block and places it again", async () => {
    useDestinations(lang, insertedDestinations()[lang]);
    const autos = pathOf("autos", lang);
    const team = teamClass(lang, "RobotContainer", lang === "java" ? "frc.robot" : "");
    disk.set(autos, team);
    await setLiveUpdate("autos", true);
    const written = disk.get(autos)!;
    const definitions = [...definitionSources(written, lang).values()];
    const start = written.lastIndexOf("\n", definitions[0].start - 1) + 1;
    disk.set(autos, written.slice(0, start) + written.slice(definitions.at(-1)!.end).replace(/^[^\n]*\n/, ""));
    await updateFile("autos");
    expect(useCodeSyncStore.getState().status.autos).toMatchObject({ state: "blocked" });
    expect(forgettable("autos")).toBe(true);
    await forgetWritten();
    await updateFile("autos", true);
    expect(useCodeSyncStore.getState().status.autos).toEqual({ state: "synced", message: "Up to date" });
    expect(disk.get(autos)!.match(lang === "python" ? /depot_run =/g : /depotRun =/g)).toHaveLength(1);
  });
});

it("takes over the autos class the Robot Code page wrote", async () => {
  useDestinations("java", withHomes(insertedDestinations().java, { autos: { path: "frc/robot/autos/TempoPaths.java", kind: "file", scope: "frc.robot.autos" } }));
  const files = workspaceRobotFiles().files.filter((file) => file.id === "autos");
  await writeRobotProject(files);
  const path = "frc/robot/autos/TempoPaths.java";
  const written = disk.get(path);
  expect(written).toContain("public final class TempoPaths");
  await setLiveUpdate("autos", true);
  expect(useCodeSyncStore.getState().status.autos).toEqual({ state: "synced", message: "Up to date" });
  expect(disk.get(path)).toBe(written);
});

it("pauses when the file a piece is written to changes, until turned on again", async () => {
  useDestinations("java", insertedDestinations().java);
  disk.set("frc/robot/RobotContainer.java", teamClass("java", "RobotContainer", "frc.robot"));
  await setLiveUpdate("autos", true);
  const writes = bridge.mock.calls.filter(([command]) => command === "write_code_file" || command === "create_code_file").length;
  useDestinations("java", withHomes(insertedDestinations().java, { autos: TEAM_AUTOS }));
  await updateFile("autos");
  expect(useCodeSyncStore.getState().live.autos).toMatchObject({ enabled: false, paused: "scope" });
  expect(useCodeSyncStore.getState().status.autos).toEqual({ state: "idle", message: SCOPE_CHANGED });
  expect(bridge.mock.calls.filter(([command]) => command === "write_code_file" || command === "create_code_file")).toHaveLength(writes);
  await setLiveUpdate("autos", false);
  expect(useCodeSyncStore.getState().live.autos?.paused).toBeUndefined();
  await setLiveUpdate("autos", true);
  expect(useCodeSyncStore.getState().live.autos?.paused).toBeUndefined();
  expect(disk.get("frc/robot/TeamAutos.java")).toContain("public final class TeamAutos");
});

it("pauses only the piece whose file changed", async () => {
  useDestinations("java", insertedDestinations().java);
  disk.set("frc/robot/RobotContainer.java", teamClass("java", "RobotContainer", "frc.robot"));
  for (const id of ["autos", "poses", "setup"] as const) await setLiveUpdate(id, true);
  useDestinations("java", withHomes(insertedDestinations().java, { autos: TEAM_AUTOS }));
  for (const id of ["poses", "setup"] as const) {
    await updateFile(id);
    expect(useCodeSyncStore.getState().live[id]).toMatchObject({ enabled: true });
    expect(useCodeSyncStore.getState().live[id]?.paused).toBeUndefined();
  }
  await updateFile("autos");
  expect(useCodeSyncStore.getState().live.autos).toMatchObject({ enabled: false, paused: "scope" });
  useDestinations("java", withHomes(insertedDestinations().java, { autos: TEAM_AUTOS, setup: ROBOT_SETUP }));
  await updateFile("poses");
  await updateFile("setup");
  expect(useCodeSyncStore.getState().live.poses).toMatchObject({ enabled: true });
  expect(useCodeSyncStore.getState().live.setup).toMatchObject({ enabled: false, paused: "scope" });
  useDestinations("java", withHomes(insertedDestinations().java, { autos: TEAM_AUTOS, setup: ROBOT_SETUP,
    poses: { path: "team/FieldPoses.java", kind: "file", scope: "team" } }));
  await updateFile("poses");
  expect(useCodeSyncStore.getState().live.poses).toMatchObject({ enabled: false, paused: "scope" });
});

it.each([
  ["Live update", () => updateFile("autos")],
  ["Write now", () => writeCodeFileNow(workspaceRobotFiles().files.find((file) => file.id === "autos")!).catch(() => undefined)],
] as const)("%s writes nothing into a robot project picked while the read-back of another ran", async (_name, write) => {
  const roots = new Map<string, string>();
  let switchOnRead = false;
  const original = bridge.getMockImplementation()!;
  onTestFinished(() => { bridge.mockImplementation(original); });
  bridge.mockImplementation(async (command: string, args: Record<string, string>) => {
    const key = `${args.root}|${args.path}`;
    if (command === "list_code_files") return [...roots.keys()].filter((entry) => entry.startsWith(`${args.root}|`)).map((entry) => entry.split("|")[1]);
    if (command === "read_code_file") {
      if (switchOnRead) { switchOnRead = false; useSettingsStore.getState().update({ codebaseDir: "/other" }); }
      if (!roots.has(key)) throw new Error("missing");
      return roots.get(key);
    }
    if (command === "create_code_file" || command === "write_code_file") {
      roots.set(key, args.contents);
      return { changed: true, backupPath: null };
    }
    return undefined;
  });
  useDestinations("java", insertedDestinations().java);
  for (const root of ["/other", "/robot"]) {
    useSettingsStore.getState().update({ codebaseDir: root });
    roots.set(`${root}|frc/robot/RobotContainer.java`, teamClass("java", "RobotContainer", "frc.robot"));
    await writeRobotProject(workspaceRobotFiles().files.filter((file) => file.id === "autos"));
  }
  await setLiveUpdate("autos", true);
  const other = roots.get("/other|frc/robot/RobotContainer.java");
  const path = structuredClone(DEPOT_RUN);
  path.waypoints[2] = { ...path.waypoints[2], x: 4.4 };
  useProjectStore.setState({ paths: { [DEPOT_RUN.id]: path } });
  switchOnRead = true;
  await write();
  expect(useSettingsStore.getState().codebaseDir).toBe("/other");
  expect(roots.get("/other|frc/robot/RobotContainer.java")).toBe(other);
});

it("compares each piece's scope by its own file", () => {
  const base = insertedDestinations().java;
  const before = liveScopeOf("/robot", "java", base);
  const autos = liveScopeOf("/robot", "java", withHomes(base, { autos: TEAM_AUTOS }));
  expect(sameFileScope("poses", before, autos)).toBe(true);
  expect(sameFileScope("setup", before, autos)).toBe(true);
  expect(sameFileScope("autos", before, autos)).toBe(false);
  const connected = liveScopeOf("/robot", "java", withHomes(base, { autos: { path: "frc/robot/Autos.java", kind: "block" } }));
  expect(sameFileScope("poses", before, connected)).toBe(true);
  expect(sameFileScope("setup", before, connected)).toBe(true);
  expect(sameFileScope("autos", before, connected)).toBe(false);
  const setup = liveScopeOf("/robot", "java", withHomes(base, { setup: ROBOT_SETUP }));
  expect(sameFileScope("autos", before, setup)).toBe(true);
  expect(sameFileScope("poses", before, setup)).toBe(true);
  expect(sameFileScope("setup", before, setup)).toBe(false);
  for (const id of ["autos", "poses", "setup"] as const) expect(sameFileScope(id, before, liveScopeOf("/other", "java", base)), id).toBe(false);
  expect(sameFileScope("poses", "not json", before)).toBe(false);
});

/** the sections a Code sync connection kept in a team class: the autos, or the robot setup block with its configure call. */
function legacySections(kind: "autos" | "config", lang: Lang): ManagedSection[] {
  if (kind === "autos") {
    const payload = autosFileCode(lang);
    return [{ id: "autos-imports", text: payload.imports }, { id: "autos", text: payload.body }];
  }
  if (lang === "java") {
    return [{ id: "config-imports", text: "import com.tempo.Tempo;\nimport com.tempo.config.TempoConfig;" },
      { id: "config", text: "TempoConfig tempoConfig = TempoConfig.of(Kilograms.of(62));\nTempo.configure(this::getPose, this::resetPose, this::getSpeeds, this::drive, tempoConfig, this);" }];
  }
  if (lang === "python") {
    return [{ id: "config-imports", text: "from tempo import TempoConfig\nfrom tempo.wpi import Tempo" },
      { id: "config", text: "tempo_config = TempoConfig.of(mass(62))\nTempo.configure(self.get_pose, self.reset_pose, self.get_speeds, self.drive, tempo_config, self)" }];
  }
  return [{ id: "config-imports", text: "#include <tempo/TempoConfig.h>" },
    { id: "config", text: "auto tempoConfig = tempo::TempoConfig::Of(mass(62));\ntempo::wpi::configure([this] { return GetPose(); }, [this](auto pose) { ResetPose(pose); }, tempoConfig, {this});" }];
}

describe.each(["java", "python", "cpp"] as const)("%s Code sync connections", (lang) => {
  /** a file as a Code sync connection left it: generated sections in a constructor, tracked without comments. */
  function connected(source: string, language: Lang, kind: "autos" | "config") {
    const destination = findSourceDestinations(source, language, kind).find((entry) => entry.kind === "constructor")!;
    const prepared = prepareSyncSections(source, language, legacySections(kind, language));
    const marked = initializeAtDestination(source, language, prepared, destination);
    return { marked: marked.contents, ...convertManagedSource(marked.contents, language, prepared.map((section) => section.id), marked.baseline) };
  }

  /** a saved Code sync connection for `kind` in `root` and `language`, tracking blocks in a team file. */
  function legacyConnection(kind: "autos" | "config", root: string, language: Lang, path: string, enabled = true) {
    const plain = connected(teamClass(language, kind === "config" ? "Drive" : "Autos", language === "java" ? "frc.robot" : ""), language, kind);
    disk.set(path, plain.contents);
    return { root, path, language, enabled, baseline: plain.baseline, slices: plain.slices };
  }

  const drivePathOf = (language: Lang) => language === "java" ? "frc/robot/Drive.java" : language === "python" ? "drive.py" : "Drive.cpp";
  const autosPathOf = (language: Lang) => language === "java" ? "frc/robot/Autos.java" : language === "python" ? "autos.py" : "Autos.cpp";

  /** destinations as they were stored before pieces had homes, the autos in RobotContainer unless `autosClass` names a class. */
  const storedLegacy = (autosClass = ""): LegacySettings =>
    legacySettings({ java: { autosClass }, python: { autosClass }, cpp: { autosClass } }, lang);

  // A connection's tracked blocks are kept as slices, which a file's record holds in its autos part, the robot configuration's too.
  /** the homes that stored legacy destinations and the saved connections become when the settings load, installed as the settings. */
  function migrate(legacy: LegacySettings) {
    const moved = migrateCodeSyncConnections(legacy, "/robot", lang);
    const sync = useCodeSyncStore.getState();
    const robotCode = homesFromLegacy(moved.robotCode, { codebaseDir: "/robot", lang, local: readLocalTracking(), workspace: {}, stopped: [] });
    saveLiveUpdates({ master: sync.master,
      files: migrateLiveScopes(sync.live, legacyLiveScope("/robot", lang, moved.robotCode[lang]), liveScopeOf("/robot", lang, robotCode[lang])) });
    reloadLiveUpdates();
    useSettingsStore.getState().update({ defaultLang: lang, robotCode });
    return { robotCode, migrated: moved.migrated };
  }

  it("make the connected autos file the autos' home, keep Live update and update in place", async () => {
    const drivePath = drivePathOf(lang), autosPath = autosPathOf(lang);
    localStorage.setItem("tempo.codeSync.v1", JSON.stringify({
      config: { ...legacyConnection("config", "/robot", lang, drivePath), backupPath: "/backups/Drive" },
      autos: legacyConnection("autos", "/robot", lang, autosPath, false),
    }));
    const drive = disk.get(drivePath);

    const { robotCode } = migrate(storedLegacy());
    // only the autos take the connected file; a config and waypoints nothing was written for have no file.
    expect(robotCode[lang].homes).toEqual({ autos: { path: autosPath, kind: "block" } });
    expect(pathOf("autos", lang)).toBe(autosPath);
    expect(useCodeSyncStore.getState().live).toEqual({
      setup: expect.objectContaining({ enabled: true, backupPath: "/backups/Drive" }),
      autos: expect.objectContaining({ enabled: false }), poses: expect.objectContaining({ enabled: false }) });
    expect(useCodeSyncStore.getState().notices).toEqual([]);

    useProjectStore.getState().updatePath(DEPOT_RUN.id, { maxV: 3.9 });
    await updateFile("autos", true);
    expect(useCodeSyncStore.getState().status.autos).toEqual({ state: "synced", message: "Updated" });
    expect(disk.get(autosPath)).toContain("3.9");
    expect(disk.get(autosPath)!.match(lang === "python" ? /depot_run =/g : /depotRun =/g)).toHaveLength(1);
    expect(disk.get(drivePath)).toBe(drive);
    // the config has no file, so nothing is written for it.
    await updateFile("setup", true);
    expect(disk.get(drivePath)).toBe(drive);
    expect([...disk.keys()].sort()).toEqual([autosPath, drivePath].sort());
  });

  it("keep the autos file Tempo already writes, with a notice naming the file no longer written", async () => {
    const legacy = storedLegacy("autos.TempoPaths");
    const place = legacyPlace("autos", lang, legacy[lang]);
    const destination = place.path;
    // the whole autos file as it was written under those destinations.
    useDestinations(lang, { homes: { autos: { path: destination, kind: "file", ...(lang !== "python" ? { scope: place.packageName } : {}) } } });
    await writeRobotProject(workspaceRobotFiles().files.filter((file) => file.id === "autos"));
    const autosPath = autosPathOf(lang);
    localStorage.setItem("tempo.codeSync.v1", JSON.stringify({ autos: legacyConnection("autos", "/robot", lang, autosPath) }));
    const { robotCode } = migrate(legacy);
    expect(robotCode[lang].homes).toEqual({ autos: expect.objectContaining({ path: destination, kind: "file" }) });
    expect(pathOf("autos", lang)).toBe(destination);
    expect(useCodeSyncStore.getState().notices).toEqual([expect.stringContaining(`Live update no longer writes ${autosPath}`)]);
    expect(useCodeSyncStore.getState().notices[0]).toContain(destination);
    const connected = disk.get(autosPath), written = disk.get(destination);
    await updateFile("autos");
    expect(disk.get(autosPath)).toBe(connected);
    expect(disk.get(destination)).toBe(written);
    expect(useCodeSyncStore.getState().live.autos).toMatchObject({ enabled: true });
    expect(useCodeSyncStore.getState().status.autos).toEqual({ state: "synced", message: "Up to date" });
    useCodeSyncStore.getState().dismissNotices();
    expect(useCodeSyncStore.getState().notices).toEqual([]);
  });

  it("keep a robot configuration connection's tracked block, which holds a setup file back, with no home and no notice", async () => {
    const drivePath = drivePathOf(lang);
    localStorage.setItem("tempo.codeSync.v1", JSON.stringify({ config: legacyConnection("config", "/robot", lang, drivePath) }));
    const drive = disk.get(drivePath);
    const { robotCode, migrated } = migrate(storedLegacy());
    expect(migrated).toBe(true);
    expect(robotCode[lang].homes).toEqual({});
    expect(useCodeSyncStore.getState().notices).toEqual([]);
    expect(useCodeSyncStore.getState().live).toEqual({ setup: expect.objectContaining({ enabled: true }) });
    expect(writtenFile(trackingKey("/robot", lang, drivePath), "autos")?.slices?.map((slice) => slice.id)).toContain("config");
    expect(workspaceRobotFiles().files).toEqual([]);

    // a setup file given to the config is not written while the team file still holds the tracked block.
    useDestinations(lang, { homes: { setup: ownFileDestinations()[lang].homes.setup } });
    const refused = await writeRobotProject([setupFile()]).catch((error: unknown) => error);
    expect(refused).toBeInstanceOf(OldSetupError);
    expect((refused as OldSetupError).old).toMatchObject({ root: "/robot", path: drivePath, name: drivePath.split("/").at(-1) });
    useRobotStore.getState().setRobot({ mass: "70 kg" });
    await updateFile("setup", true);
    expect(useCodeSyncStore.getState().status.setup).toEqual({ state: "blocked",
      message: `${drivePath.split("/").at(-1)} still has Tempo's old setup block.` });
    expect(disk.has(pathOf("setup", lang))).toBe(false);
    expect(disk.get(drivePath)).toBe(drive);
    expect(writtenFile(trackingKey("/robot", lang, drivePath), "autos")?.slices).toBeDefined();
  });

  it("keep only the tracked blocks of a connection in another robot folder", async () => {
    const drivePath = drivePathOf(lang);
    localStorage.setItem("tempo.codeSync.v1", JSON.stringify({ config: legacyConnection("config", "/other", lang, drivePath) }));
    const { robotCode, migrated } = migrate(storedLegacy());
    expect(migrated).toBe(true);
    expect(robotCode[lang].homes).toEqual({});
    expect(useCodeSyncStore.getState().live.setup).toBeUndefined();
    expect(writtenFile(trackingKey("/other", lang, drivePath), "autos")?.slices).toBeDefined();
    // a block tracked in another robot folder leaves a setup file in this folder free to be written.
    disk.delete(drivePath);
    useDestinations(lang, { homes: { setup: ownFileDestinations()[lang].homes.setup } });
    await writeRobotProject([setupFile()]);
    expect(disk.get(pathOf("setup", lang))).toContain(massText(lang, 62));
  });

  it("make a connected autos file in another language that language's home without turning on Live update", () => {
    const other = lang === "java" ? "python" : "java";
    const drivePath = drivePathOf(other), autosPath = autosPathOf(other);
    localStorage.setItem("tempo.codeSync.v1", JSON.stringify({ config: legacyConnection("config", "/robot", other, drivePath),
      autos: legacyConnection("autos", "/robot", other, autosPath) }));
    const { robotCode } = migrate(storedLegacy());
    expect(robotCode[other].homes).toEqual({ autos: { path: autosPath, kind: "block" } });
    expect(robotCode[lang].homes).toEqual({});
    expect(useCodeSyncStore.getState().live).toEqual({});
    expect(writtenFile(trackingKey("/robot", other, drivePath), "autos")?.slices).toBeDefined();
    expect(writtenFile(trackingKey("/robot", other, autosPath), "autos")?.slices).toBeDefined();
  });

  it("adopts sections still marked with sync comments", async () => {
    useDestinations(lang, insertedDestinations()[lang]);
    const autosPath = pathOf("autos", lang);
    const autos = connected(teamClass(lang, "RobotContainer", lang === "java" ? "frc.robot" : ""), lang, "autos");
    expect(autos.marked).toContain("tempo:begin");
    disk.set(autosPath, autos.marked);
    await updateFile("autos", true);
    expect(useCodeSyncStore.getState().status.autos).toEqual({ state: "synced", message: "Updated" });
    expect(disk.get(autosPath)).not.toMatch(/tempo:(begin|end)/);
    expect(disk.get(autosPath)!.match(lang === "python" ? /depot_run =/g : /depotRun =/g)).toHaveLength(1);
    expect(disk.get(autosPath)).toMatch(/initializeHardware|initialize_hardware|InitializeHardware/);
  });
});

describe("each file on its own", () => {
  beforeEach(() => {
    useDestinations("java", insertedDestinations().java);
    disk.set("frc/robot/RobotContainer.java", teamClass("java", "RobotContainer", "frc.robot"));
  });
  const writes = () => bridge.mock.calls.filter(([command]) => command === "write_code_file" || command === "create_code_file").length;

  it("stops only the file a conflict is in; the others keep writing", async () => {
    for (const id of ["autos", "poses", "setup"] as const) await setLiveUpdate(id, true);
    edit("frc/robot/RobotContainer.java", "4.7, 5.05", "4.9, 5.05");
    useProjectStore.getState().updatePath(DEPOT_RUN.id, { waypoints: DEPOT_RUN.waypoints.map((point, index) => index === 2 ? { ...point, x: 4.6 } : point) });
    await updateFile("autos");
    expect(useCodeSyncStore.getState().status.autos).toMatchObject({ state: "blocked" });
    useRobotStore.getState().setRobot({ mass: "70 kg" });
    await updateFile("setup");
    await updateFile("poses");
    expect(useCodeSyncStore.getState().status.setup).toEqual({ state: "synced", message: "Up to date" });
    expect(useCodeSyncStore.getState().status.poses).toEqual({ state: "synced", message: "Up to date" });
    expect(disk.get("frc/robot/TempoSetup.java")).toContain(massText("java", 70));
  });

  it("writes nothing on its own while the switch for every file is off, and keeps each file's switch", async () => {
    await setLiveUpdate("autos", true);
    await setMasterLive(false);
    const before = writes();
    useProjectStore.getState().updatePath(DEPOT_RUN.id, { maxV: 3.9 });
    await updateFile("autos");
    expect(writes()).toBe(before);
    expect(useCodeSyncStore.getState().live.autos?.enabled).toBe(true);
    await setMasterLive(true);
    await updateFile("autos");
    expect(disk.get("frc/robot/RobotContainer.java")).toContain("3.9");
  });

  it("marks only the files a change touches as waiting, then writes them a second after the last change", async () => {
    for (const id of ["autos", "setup"] as const) await setLiveUpdate(id, true);
    const hook = renderHook(() => useCodeSync());
    try {
      await waitFor(() => expect(useCodeSyncStore.getState().pending).toEqual({}), { timeout: 3000 });
      const changed = Date.now();
      act(() => useProjectStore.getState().updatePath(DEPOT_RUN.id, { maxV: 3.9 }));
      await waitFor(() => expect(Object.keys(useCodeSyncStore.getState().pending)).toEqual(["autos"]));
      const due = useCodeSyncStore.getState().pending.autos!;
      expect(due - changed).toBeGreaterThanOrEqual(LIVE_DEBOUNCE_MS);
      expect(disk.get("frc/robot/RobotContainer.java")).not.toContain("3.9");
      await waitFor(() => expect(disk.get("frc/robot/RobotContainer.java")).toContain("3.9"), { timeout: 3000 });
      expect(Date.now() - changed).toBeGreaterThanOrEqual(LIVE_DEBOUNCE_MS - 50);
      await waitFor(() => expect(useCodeSyncStore.getState().pending).toEqual({}));
    } finally { hook.unmount(); }
  });

  it("turns every file on from the switch for every file when none is on", async () => {
    await setMasterLive(true);
    expect(Object.fromEntries(Object.entries(useCodeSyncStore.getState().live).map(([id, entry]) => [id, entry?.enabled])))
      .toEqual({ autos: true, poses: true, setup: true });
    expect(disk.get("frc/robot/FieldPoses.java")).toContain("class FieldPoses");
    expect(disk.get("frc/robot/TempoSetup.java")).toContain("class TempoSetup");
  });

  it("replaces an edit to the robot setup with Tempo's when Read edits back is off, keeping a backup", async () => {
    await setLiveUpdate("setup", true);
    setReadEditsBack("setup", false);
    edit("frc/robot/TempoSetup.java", massText("java", 62), massText("java", 75));
    const written: { replaced: string[]; lastBackup: string | null }[] = [];
    onLiveWrite((_file, result) => written.push(result));
    await updateFile("setup", true);
    onLiveWrite(null);
    expect(useRobotStore.getState().config.mass).toBe("62 kg");
    expect(disk.get("frc/robot/TempoSetup.java")).toContain(massText("java", 62));
    expect(disk.get("frc/robot/TempoSetup.java")).not.toContain(massText("java", 75));
    expect(written[0]).toMatchObject({ replaced: ["TempoSetup.java"], lastBackup: "/backups/TempoSetup.java" });
    // turned back on, an edit is imported again.
    setReadEditsBack("setup", true);
    edit("frc/robot/TempoSetup.java", massText("java", 62), massText("java", 68));
    await updateFile("setup", true);
    expect(useRobotStore.getState().config.mass).toBe("68 kg");
  });

  it("leaves a file as it is when its piece loses its home while a write waited for the source lock", async () => {
    await setLiveUpdate("autos", true);
    const before = disk.get("frc/robot/RobotContainer.java");
    useProjectStore.getState().updatePath(DEPOT_RUN.id, { maxV: 3.9 });
    const autos = workspaceRobotFiles().files.find((file) => file.id === "autos")!;
    let release!: () => void;
    const gate = new Promise<void>((resolve) => { release = resolve; });
    const held = withSourceLock(() => gate);
    const write = writeRobotProject([autos]);
    const removed = removeHome("autos");
    release();
    await held;
    await expect(write).rejects.toThrow("The project changed before writing.");
    await removed;
    expect(disk.get("frc/robot/RobotContainer.java")).toBe(before);
    expect(writtenFile(trackingKey("/robot", "java", "frc/robot/RobotContainer.java"), "autos")).toBeUndefined();
  });

  it("writes nothing when Live update is turned off while the write is prepared", async () => {
    await setLiveUpdate("autos", true);
    const before = disk.get("frc/robot/RobotContainer.java");
    useProjectStore.getState().updatePath(DEPOT_RUN.id, { maxV: 3.9 });
    const list = bridge.getMockImplementation()!;
    bridge.mockImplementationOnce(async (command, args) => {
      useCodeSyncStore.getState().setMaster(false);
      return list(command, args);
    });
    await updateFile("autos");
    expect(disk.get("frc/robot/RobotContainer.java")).toBe(before);
    expect(useCodeSyncStore.getState().status.autos).toEqual({ state: "idle", message: "Live update off" });
  });

  it("leaves the file of a piece that lost its home alone: no Live update, no write and no read-back", async () => {
    await setLiveUpdate("autos", true);
    await removeHome("autos");
    expect(useSettingsStore.getState().robotCode.java.homes.autos).toBeUndefined();
    expect(useSettingsStore.getState().codebaseFile).toBe("");
    expect(useCodeSyncStore.getState().live.autos).toBeUndefined();
    expect(useCodeSyncStore.getState().status.autos).toBeUndefined();
    expect(writtenFile(trackingKey("/robot", "java", "frc/robot/RobotContainer.java"), "autos")).toBeUndefined();
    expect(workspaceRobotFiles().files.map((file) => file.id).sort()).toEqual(["poses", "setup"]);
    // the autos stay as code to copy.
    expect(workspaceRobotFiles().pieces.find((piece) => piece.id === "autos")).toBeDefined();
    const before = writes();
    edit("frc/robot/RobotContainer.java", "4.7, 5.05", "4.9, 5.05");
    const kept = disk.get("frc/robot/RobotContainer.java");
    useProjectStore.getState().updatePath(DEPOT_RUN.id, { maxV: 3.9 });
    await updateFile("autos", true);
    expect(writes()).toBe(before);
    expect(disk.get("frc/robot/RobotContainer.java")).toBe(kept);
    // nothing is read back from a file no piece is written to.
    await checkReadBack(["autos"]);
    expect(useProjectStore.getState().paths[DEPOT_RUN.id].waypoints[2].x).not.toBe(4.9);
    // the other pieces keep their files.
    await setMasterLive(true);
    expect(Object.keys(useCodeSyncStore.getState().live).sort()).toEqual(["poses", "setup"]);
    expect(disk.get("frc/robot/TempoSetup.java")).toContain("class TempoSetup");
    expect(disk.get("frc/robot/RobotContainer.java")).toBe(kept);
  });
});
