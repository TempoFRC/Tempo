// Settling a conflict by picking a version, the My code wins policy, and Undo
// of an import, on the team classes Tempo writes blocks into.
import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";
import { setLiveUpdate, updateFile } from "../sync/liveUpdate";
import { useCodeSyncStore } from "../sync/syncStore";
import { useSettingsStore } from "../settings/settingsStore";
import { DEFAULT_ROBOT, useRobotStore } from "../robot/robotStore";
import { useBindingsStore } from "../bindings/bindingsStore";
import { useEditorStore } from "../paths/pathEditorStore";
import { useAutoEditorStore } from "../autos/autoEditorStore";

import { placement } from "./where";
import { workspaceRobotFiles } from "./workspaceFiles";
import { checkReadBack, takeFileVersion, useReadBackStore } from "./readBack";
import { writeCodeFileNow } from "./codeProject";
import { undoImport } from "./codeImports";
import { documentsUndo, noteImport, undoableImport, useImportStore } from "./importEvents";
import { useCodeActivity } from "./codeActivity";
import { useProjectStore } from "../../workspace/projectStore";
import { setWorkspaceActivity } from "../../workspace/activity";
import { DEPOT_RUN, DEPOT_SWEEP } from "../../code/testFixtures";
import { insertedDestinations } from "../../test/destinations";

type Lang = "java" | "python" | "cpp";
const disk = new Map<string, string>();
const bridge = vi.fn(async (command: string, args: Record<string, string>) => {
  if (command === "list_code_files") return [...disk.keys()];
  if (command === "read_code_file") {
    if (!disk.has(args.path)) throw new Error("missing");
    return disk.get(args.path);
  }
  if (command === "create_code_file" || command === "write_code_file") {
    if (command === "write_code_file") expect(disk.get(args.path)).toBe(args.expectedContents);
    const changed = disk.get(args.path) !== args.contents;
    disk.set(args.path, args.contents);
    return { changed, backupPath: command === "write_code_file" && changed ? `/backups/${args.path.split("/").at(-1)}` : null,
      backupId: command === "write_code_file" && changed ? "0000000000001-0" : null };
  }
  return undefined;
});

function teamClass(lang: Lang, name: string): string {
  if (lang === "java") return `package frc.robot;\n\npublic class ${name} {\n  public ${name}() {\n    initializeHardware();\n  }\n}\n`;
  if (lang === "python") return `class ${name}:\n    def __init__(self):\n        self.initialize_hardware()\n`;
  return `#include "${name}.h"\n\n${name}::${name}() {\n  InitializeHardware();\n}\n`;
}

const massText = (lang: Lang, kilograms: number) => lang === "java" ? `.withMass(${kilograms})` : `.with_mass(${kilograms})`;
/** a mass call holding a second `TempoConfig`: read-back takes one chain per config, so it can't read this edit. */
const unreadableMass = (lang: Lang) => lang === "java" ? ".withMass(new TempoConfig().mass())" : lang === "python" ? ".with_mass(TempoConfig().mass())" : ".with_mass(tempo::TempoConfig{}.mass())";
const edit = (path: string, from: string, to: string) => {
  const text = disk.get(path)!;
  expect(text).toContain(from);
  disk.set(path, text.replace(from, to));
};
const setupId = () => "setup" as const;
const setupFile = () => workspaceRobotFiles().files.find((file) => file.id === setupId())!;

beforeEach(() => {
  localStorage.clear(); disk.clear(); bridge.mockClear();
  vi.stubGlobal("__TAURI__", { core: { invoke: bridge } });
  setWorkspaceActivity("workspace");
  useSettingsStore.setState({ ...useSettingsStore.getInitialState(), robotCode: insertedDestinations(), codebaseDir: "/robot" }, true);
  useRobotStore.setState({ config: { ...structuredClone(DEFAULT_ROBOT), mass: "62 kg" } });
  useBindingsStore.setState(useBindingsStore.getInitialState(), true);
  useEditorStore.setState(useEditorStore.getInitialState(), true);
  useAutoEditorStore.setState(useAutoEditorStore.getInitialState(), true);
  useCodeSyncStore.setState({ master: true, live: {}, status: {}, pending: {}, notices: [] });
  useReadBackStore.setState({ status: {}, removed: null });
  useImportStore.setState({ events: {}, toast: null, toastResult: null, askAgain: {} });
  useCodeActivity.setState({ entries: [] });
  useProjectStore.setState({ paths: { [DEPOT_RUN.id]: structuredClone(DEPOT_RUN) }, autos: { [DEPOT_SWEEP.id]: structuredClone(DEPOT_SWEEP) } });
});
afterEach(() => { vi.unstubAllGlobals(); setWorkspaceActivity("workspace"); });

describe.each(["java", "python", "cpp"] as const)("%s robot setup changed in both the file and Tempo", (lang) => {
  let drive: string;
  beforeEach(async () => {
    const settings = useSettingsStore.getState();
    settings.update({ defaultLang: lang, robotCode: { ...settings.robotCode, [lang]: insertedDestinations()[lang] } });
    drive = placement("setup", lang, useSettingsStore.getState().robotCode[lang])!.path;
    await setLiveUpdate(setupId(), true);
    await setLiveUpdate(setupId(), false);
    useRobotStore.getState().setRobot({ mass: "70 kg" });
    edit(drive, massText(lang, 62), massText(lang, 75));
    await checkReadBack(["config"]);
  });

  it("asks by default, with either version on offer", () => {
    expect(useReadBackStore.getState().status.config).toMatchObject({ state: "conflict", versions: true,
      message: expect.stringContaining("Pick a version") });
    expect(useRobotStore.getState().config.mass).toBe("70 kg");
  });

  it("takes the file's version, then Undo puts the Tempo change back and shows the conflict again", async () => {
    const edited = disk.get(drive);
    await takeFileVersion("config");
    expect(useRobotStore.getState().config.mass).toBe("75 kg");
    const status = useReadBackStore.getState().status.config!;
    expect(status).toMatchObject({ state: "imported" });
    expect(undoableImport(status.importId)).toMatchObject({ resolved: { by: "you" },
      changes: expect.arrayContaining([expect.objectContaining({ label: "Robot mass", card: "Chassis" })]) });
    expect(useCodeActivity.getState().entries[0]).toMatchObject({ title: expect.stringMatching(/^Imported Robot mass/), actions: ["undo-import"] });
    // nothing is left to write: the file already holds the version Tempo took.
    await updateFile(setupId(), true);
    expect(disk.get(drive)).toBe(edited);

    const text = await undoImport(status.importId!);
    expect(text).toContain("keeps its edit until you pick a version");
    expect(useRobotStore.getState().config.mass).toBe("70 kg");
    expect(useReadBackStore.getState().status.config).toMatchObject({ state: "conflict", versions: true });
    expect(disk.get(drive)).toBe(edited);
    expect(undoableImport(status.importId)).toBeNull();
    await expect(undoImport(status.importId!)).rejects.toThrow("can't be undone");
  });

  it("writes Tempo's version over the edited file, keeping a backup", async () => {
    await writeCodeFileNow(setupFile(), { overwrite: drive });
    expect(disk.get(drive)).toContain(massText(lang, 70));
    expect(disk.get(drive)).not.toContain(massText(lang, 75));
    expect(disk.get(drive)!.match(/\b(?:CONFIG|kConfig) =/g)).toHaveLength(1);
    await checkReadBack(["config"]);
    expect(useReadBackStore.getState().status.config ?? null).toBeNull();
    expect(useCodeActivity.getState().entries[0]).toMatchObject({ title: `Wrote ${drive.split("/").at(-1)}`, actions: ["restore-backup"] });
  });

  it("imports the file's version on its own under My code wins, and Undo asks again until the file changes", async () => {
    useSettingsStore.getState().update({ bothChange: "code" });
    await checkReadBack(["config"]);
    expect(useRobotStore.getState().config.mass).toBe("75 kg");
    const id = useReadBackStore.getState().status.config!.importId!;
    expect(undoableImport(id)?.resolved?.by).toBe("policy");
    expect(useCodeActivity.getState().entries[0].detail).toMatch(/^My code wins: /);

    await undoImport(id);
    expect(useRobotStore.getState().config.mass).toBe("70 kg");
    await checkReadBack(["config"]);
    expect(useReadBackStore.getState().status.config).toMatchObject({ state: "conflict", versions: true });
    // a new edit in the file is the code's again.
    edit(drive, massText(lang, 75), massText(lang, 77));
    await checkReadBack(["config"]);
    expect(useRobotStore.getState().config.mass).toBe("77 kg");
  });

  it("lets the file's own setting ask while the project lets code win", async () => {
    useSettingsStore.getState().update({ bothChange: "code" });
    useCodeSyncStore.getState().put(setupId(), { ...useCodeSyncStore.getState().live[setupId()]!, wins: "ask" });
    await checkReadBack(["config"]);
    expect(useReadBackStore.getState().status.config).toMatchObject({ state: "conflict", versions: true });
    expect(useRobotStore.getState().config.mass).toBe("70 kg");
  });

  it("still stops at an edit Tempo can't read under My code wins", async () => {
    useSettingsStore.getState().update({ bothChange: "code" });
    edit(drive, massText(lang, 75), unreadableMass(lang));
    await checkReadBack(["config"]);
    expect(useReadBackStore.getState().status.config).toMatchObject({ state: "blocked" });
    expect(useRobotStore.getState().config.mass).toBe("70 kg");
  });
});

it("logs a robot setup import for Robot, and Undo with Live update on writes Tempo's value back", async () => {
  const settings = useSettingsStore.getState();
  settings.update({ defaultLang: "java", robotCode: { ...settings.robotCode, java: insertedDestinations().java } });
  const drive = placement("setup", "java", useSettingsStore.getState().robotCode.java)!.path;
  await setLiveUpdate(setupId(), true);
  edit(drive, massText("java", 62), massText("java", 68));
  // the poll imports the edit; Undo comes before Live update's own write after the import.
  await checkReadBack(["config"]);
  expect(useRobotStore.getState().config.mass).toBe("68 kg");
  const toast = useImportStore.getState().toast!;
  const event = undoableImport(toast)!;
  expect(event.resolved).toBeUndefined();
  expect(event.changes).toEqual([{ label: "Robot mass", card: "Chassis", before: [{ value: 62, unit: "kg", precision: 3 }], after: [{ value: 68, unit: "kg", precision: 3 }] }]);
  expect(useCodeActivity.getState().entries.find((entry) => entry.title.startsWith("Imported")))
    .toMatchObject({ title: "Imported from TempoSetup.java", detail: "Robot mass 62 kg → 68 kg.", actions: ["undo-import"] });

  const text = await undoImport(toast);
  expect(text).toBe("Put 62 kg back for Robot mass. Live update writes Tempo's version to TempoSetup.java and keeps a backup.");
  expect(useRobotStore.getState().config.mass).toBe("62 kg");
  expect(useReadBackStore.getState().status.config ?? null).toBeNull();
  await updateFile(setupId());
  expect(disk.get(drive)).toContain(massText("java", 62));
  expect(useCodeActivity.getState().entries.map((entry) => entry.title)).toContain("Undid the import from TempoSetup.java");
});

it("refuses Undo once what the import changed was changed again", async () => {
  const settings = useSettingsStore.getState();
  settings.update({ defaultLang: "java", robotCode: { ...settings.robotCode, java: insertedDestinations().java } });
  const drive = placement("setup", "java", useSettingsStore.getState().robotCode.java)!.path;
  await setLiveUpdate(setupId(), true);
  edit(drive, massText("java", 62), massText("java", 68));
  await updateFile(setupId());
  const toast = useImportStore.getState().toast!;
  useRobotStore.getState().setRobot({ mass: "71 kg" });
  await expect(undoImport(toast)).rejects.toThrow("changed after the import");
  expect(useRobotStore.getState().config.mass).toBe("71 kg");
});

it("takes the file's version of an auto block definition both sides changed, and Undo shows the conflict again", async () => {
  const settings = useSettingsStore.getState();
  settings.update({ defaultLang: "java", robotCode: { ...settings.robotCode, java: insertedDestinations().java } });
  const autos = placement("autos", "java", useSettingsStore.getState().robotCode.java)!.path;
  disk.set(autos, teamClass("java", "RobotContainer"));
  await setLiveUpdate("autos", true);
  await setLiveUpdate("autos", false);
  useProjectStore.getState().updatePath(DEPOT_RUN.id, { maxV: 3.9 });
  edit(autos, "4.7, 5.05", "4.9, 5.05");
  await checkReadBack(["autos"]);
  expect(useReadBackStore.getState().status.autos).toMatchObject({ state: "conflict", versions: true });

  await takeFileVersion("autos");
  const path = useProjectStore.getState().paths[DEPOT_RUN.id];
  expect(path.waypoints[2].x).toBe(4.9);
  expect(path.maxV).not.toBe(3.9);
  const id = useReadBackStore.getState().status.autos!.importId!;
  expect(undoableImport(id)).toMatchObject({ names: ["Depot Run"], resolved: { by: "you" } });

  await undoImport(id);
  expect(useProjectStore.getState().paths[DEPOT_RUN.id]).toMatchObject({ maxV: 3.9 });
  expect(useProjectStore.getState().paths[DEPOT_RUN.id].waypoints[2].x).toBe(4.7);
  expect(useReadBackStore.getState().status.autos).toMatchObject({ state: "conflict", versions: true });

  // Use Tempo's version replaces the edited block.
  const file = workspaceRobotFiles().files.find((entry) => entry.id === "autos")!;
  await writeCodeFileNow(file, { overwrite: autos });
  expect(disk.get(autos)).toContain("4.7, 5.05");
  expect(disk.get(autos)).toContain("3.9");
});

it("logs each of two imports with the same message, each with its own Undo", async () => {
  const settings = useSettingsStore.getState();
  settings.update({ defaultLang: "java", robotCode: { ...settings.robotCode, java: insertedDestinations().java } });
  const drive = placement("setup", "java", useSettingsStore.getState().robotCode.java)!.path;
  await setLiveUpdate(setupId(), true);
  edit(drive, massText("java", 62), massText("java", 68));
  await checkReadBack(["config"]);
  const first = useReadBackStore.getState().status.config!.importId;
  edit(drive, massText("java", 68), massText("java", 69));
  await checkReadBack(["config"]);
  const second = useReadBackStore.getState().status.config!.importId;
  expect(second).not.toBe(first);
  expect(useCodeActivity.getState().entries.filter((entry) => entry.title === "Imported from TempoSetup.java").map((entry) => entry.importId)).toEqual([second, first]);
});

it("clears a code name the undone import gave a path", async () => {
  const settings = useSettingsStore.getState();
  settings.update({ defaultLang: "java", robotCode: { ...settings.robotCode, java: { homes: { ...insertedDestinations().java.homes, autos: { path: "frc/robot/autos/TeamAutos.java", kind: "file", scope: "frc.robot.autos" } } } } });
  await writeCodeFileNow(workspaceRobotFiles().files.find((entry) => entry.id === "autos")!);
  const autos = placement("autos", "java", useSettingsStore.getState().robotCode.java)!.path;
  disk.set(autos, disk.get(autos)!.replaceAll("depotRun", "depotLane"));
  await checkReadBack(["autos"]);
  expect(useProjectStore.getState().paths[DEPOT_RUN.id].codeName).toBe("depotLane");
  await undoImport(useReadBackStore.getState().status.autos!.importId!);
  expect(useProjectStore.getState().paths[DEPOT_RUN.id].codeName).toBeUndefined();
});

it("refuses Undo of an added path that an auto made since uses", async () => {
  const added = { ...structuredClone(DEPOT_RUN), id: "source-depotCopy", name: "Depot Copy", codeName: "depotCopy" };
  const before = useProjectStore.getState();
  useProjectStore.getState().addProjects([added], []);
  const after = useProjectStore.getState();
  const id = noteImport({ source: "autos", file: "RobotContainer.java", names: ["Depot Copy"], changes: [],
    undo: documentsUndo(before, after, [added.id], []) });
  const auto = { ...structuredClone(DEPOT_SWEEP), id: "later", name: "Later" };
  auto.root = { ...auto.root, children: [{ ...auto.root.children[0], composerId: added.id }] } as typeof auto.root;
  useProjectStore.getState().addProjects([], [auto]);
  // a saved auto that uses the path holds it while its open draft has dropped the step.
  useAutoEditorStore.setState({ auto: { ...auto, root: { ...auto.root, children: [] } } as never, dirty: true });
  await expect(undoImport(id)).rejects.toThrow(/Later/);
  useAutoEditorStore.setState(useAutoEditorStore.getInitialState(), true);
  expect(useProjectStore.getState().paths[added.id]).toBeDefined();
  // an open auto's unsaved steps that use the path hold it too.
  useProjectStore.getState().deleteProjects("autos", ["later"]);
  useAutoEditorStore.setState({ auto: auto as never, dirty: true });
  await expect(undoImport(id)).rejects.toThrow(/Later/);
  useAutoEditorStore.setState(useAutoEditorStore.getInitialState(), true);
  await undoImport(id);
  expect(useProjectStore.getState().paths[added.id]).toBeUndefined();
});
