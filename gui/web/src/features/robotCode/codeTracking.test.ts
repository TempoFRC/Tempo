import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";
import { writeRobotProject } from "./projectSync";
import { workspaceRobotFiles } from "./workspaceFiles";

import { checkReadBack } from "./readBack";
import { forgetTracking, hydrateCodeTracking, LOCAL_TRACKING_KEY, readTracking, saveTracking, setNewCodeTracking, trackingKey, useWorkspaceTracking,
  WORKSPACE_TRACKING_KEY } from "./writtenFiles";
import { useSettingsStore } from "../settings/settingsStore";
import { DEFAULT_ROBOT, useRobotStore } from "../robot/robotStore";
import { useBindingsStore } from "../bindings/bindingsStore";
import { useCodeSyncStore } from "../sync/syncStore";
import { useReadBackStore } from "./readBack";
import { useProjectStore } from "../../workspace/projectStore";
import { setPracticeFolder, setWorkspaceActivity } from "../../workspace/activity";
import { applyWorkspace, buildWorkspace, parseWorkspace } from "../../workspace/workspace";
import { DEPOT_RUN } from "../../code/testFixtures";
import { insertedDestinations } from "../../test/destinations";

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
    return { changed, backupPath: null, backupId: null };
  }
  // workspace persistence: the desktop has no file yet, so the browser copy is read.
  if (command === "read_file") throw new Error("(os error 2)");
  return undefined;
});

const CONTAINER = "frc/robot/RobotContainer.java";
const KEY = trackingKey("/robot", "java", CONTAINER);
/** the workspace keys the file by its language and its path in the robot project. */
const REL = `java\n${CONTAINER}`;
/** a record as tracking with New code tracking off keeps it, without anchors. */
const plain = (entry: { slices?: { anchor?: unknown }[] }) => ({ ...entry, slices: entry.slices?.map(({ anchor: _anchor, ...slice }) => slice) });
const team = "package frc.robot;\n\npublic class RobotContainer {\n  public RobotContainer() {\n    configureBindings();\n  }\n}\n";
const autosFile = () => workspaceRobotFiles().files.filter((file) => file.id === "autos");
const local = () => JSON.parse(localStorage.getItem(LOCAL_TRACKING_KEY) ?? "{}");
const saved = () => JSON.parse(localStorage.getItem(WORKSPACE_TRACKING_KEY) ?? "null");
const blocks = () => disk.get(CONTAINER)!.match(/public final Composer depotRun/g)?.length ?? 0;

beforeEach(() => {
  localStorage.clear(); disk.clear(); bridge.mockClear();
  vi.stubGlobal("__TAURI__", { core: { invoke: bridge } });
  setWorkspaceActivity("workspace");
  useSettingsStore.setState({ ...useSettingsStore.getInitialState(), robotCode: insertedDestinations(), codebaseDir: "/robot" }, true);
  useSettingsStore.getState().update({ defaultLang: "java", robotCode: { ...useSettingsStore.getState().robotCode, java: insertedDestinations().java } });
  useRobotStore.setState({ config: { ...structuredClone(DEFAULT_ROBOT) } });
  useBindingsStore.setState(useBindingsStore.getInitialState(), true);
  useCodeSyncStore.setState({ master: true, live: {}, status: {}, pending: {} });
  useReadBackStore.setState({ status: {}, removed: null });
  useWorkspaceTracking.setState({ files: {} });
  useProjectStore.setState({ paths: { [DEPOT_RUN.id]: structuredClone(DEPOT_RUN) }, autos: {} });
  disk.set(CONTAINER, team);
});
afterEach(() => { vi.unstubAllGlobals(); setPracticeFolder(null); setWorkspaceActivity("workspace"); });

describe("New code tracking off", () => {
  it("keeps what Tempo wrote on this computer, as before, and nothing with the workspace", async () => {
    expect(useSettingsStore.getState().newCodeTracking).toBe(false);
    await writeRobotProject(autosFile());
    expect(local()[KEY].slices).toBeDefined();
    expect(saved()).toBeNull();
    expect(useWorkspaceTracking.getState().files).toEqual({});
    expect(buildWorkspace(0).codeTracking).toBeUndefined();
  });
});

describe("New code tracking on", () => {
  it("takes over a project written before, without placing Tempo's code again", async () => {
    // a project Tempo wrote with tracking on this computer.
    await writeRobotProject(autosFile());
    const before = local()[KEY];
    setNewCodeTracking(true);
    expect(useSettingsStore.getState().newCodeTracking).toBe(true);
    expect(useWorkspaceTracking.getState().files[REL]).toEqual(before);
    expect(saved()[REL]).toEqual(before);
    expect(saved()[KEY]).toBeUndefined();

    // a Tempo change is written into the same block, and only the workspace records it.
    useProjectStore.getState().updatePath(DEPOT_RUN.id, { maxV: 3.9 });
    await writeRobotProject(autosFile());
    expect(blocks()).toBe(1);
    expect(disk.get(CONTAINER)).toContain("3.9");
    expect(saved()[REL]).not.toEqual(before);
    expect(local()[KEY]).toEqual(before);

    // an edit in the file is read back against the workspace's record.
    disk.set(CONTAINER, disk.get(CONTAINER)!.replace("4.7, 5.05", "4.9, 5.05"));
    await checkReadBack(["autos"]);
    expect(useProjectStore.getState().paths[DEPOT_RUN.id].waypoints[2].x).toBe(4.9);
    expect(useReadBackStore.getState().status.autos).toMatchObject({ state: "imported" });
  });

  it("copies the workspace's record back to this computer when turned off", async () => {
    setNewCodeTracking(true);
    await writeRobotProject(autosFile());
    expect(local()[KEY]).toBeUndefined();
    setNewCodeTracking(false);
    expect(local()[KEY]).toEqual(plain(useWorkspaceTracking.getState().files[REL]));
    // and writing on with it off finds Tempo's block where the workspace left it.
    useProjectStore.getState().updatePath(DEPOT_RUN.id, { maxV: 3.8 });
    await writeRobotProject(autosFile());
    expect(blocks()).toBe(1);
    expect(disk.get(CONTAINER)).toContain("3.8");
  });

  it("takes this computer's newer record when turned on again", async () => {
    setNewCodeTracking(true);
    await writeRobotProject(autosFile());
    setNewCodeTracking(false);
    useProjectStore.getState().updatePath(DEPOT_RUN.id, { maxV: 3.8 });
    await writeRobotProject(autosFile());
    const newer = local()[KEY];
    setNewCodeTracking(true);
    expect(useWorkspaceTracking.getState().files[REL]).toEqual(newer);
    useProjectStore.getState().updatePath(DEPOT_RUN.id, { maxV: 3.7 });
    await writeRobotProject(autosFile());
    expect(blocks()).toBe(1);
    expect(disk.get(CONTAINER)).toContain("3.7");
  });

  it("keeps a record forgotten while it was off forgotten when turned on again", async () => {
    setNewCodeTracking(true);
    await writeRobotProject(autosFile());
    setNewCodeTracking(false);
    forgetTracking(KEY, "autos");
    setNewCodeTracking(true);
    expect(useWorkspaceTracking.getState().files[REL]).toBeUndefined();
  });

  it("keeps a record forgotten while it was on forgotten when turned off", async () => {
    await writeRobotProject(autosFile());
    setNewCodeTracking(true);
    forgetTracking(KEY, "autos");
    setNewCodeTracking(false);
    expect(local()[KEY]).toBeUndefined();
  });

  it("loads the workspace's record at startup, and this computer's only while the workspace has none", async () => {
    const a = trackingKey("/robot", "java", "a.java"), b = trackingKey("/robot", "java", "b.java");
    localStorage.setItem(LOCAL_TRACKING_KEY, JSON.stringify({ [a]: { text: "local a" }, [b]: { text: "local b" } }));
    localStorage.setItem(WORKSPACE_TRACKING_KEY, JSON.stringify({ "java\na.java": { text: "workspace a" }, "java\nbad.java": { text: 4 } }));
    useSettingsStore.setState({ newCodeTracking: true });
    await hydrateCodeTracking();
    expect(readTracking()).toEqual({ [a]: { text: "workspace a" } });
    localStorage.removeItem(WORKSPACE_TRACKING_KEY);
    await hydrateCodeTracking();
    expect(readTracking()).toEqual({ [a]: { text: "local a" }, [b]: { text: "local b" } });
  });

  it("travels with a workspace export, and an import without it keeps the current record", async () => {
    setNewCodeTracking(true);
    await writeRobotProject(autosFile());
    const exported = buildWorkspace(0);
    expect(exported.codeTracking?.[REL]).toBeDefined();
    expect(Object.keys(exported.codeTracking!).every((key) => !key.startsWith("/robot"))).toBe(true);
    const parsed = parseWorkspace(JSON.stringify(exported));
    if (!parsed.ok) throw new Error(parsed.error);
    useWorkspaceTracking.setState({ files: {} });
    await applyWorkspace(parsed.bundle);
    expect(useWorkspaceTracking.getState().files[REL]).toEqual(exported.codeTracking![REL]);
    expect(saved()[REL]).toEqual(exported.codeTracking![REL]);
    const { codeTracking: _dropped, ...without } = exported;
    const older = parseWorkspace(JSON.stringify(without));
    if (!older.ok) throw new Error(older.error);
    await applyWorkspace(older.bundle);
    expect(useWorkspaceTracking.getState().files[REL]).toEqual(exported.codeTracking![REL]);
  });

  it("leaves a practice lesson's record in its practice preferences", () => {
    useSettingsStore.setState({ newCodeTracking: true });
    setWorkspaceActivity("practice");
    setPracticeFolder("/practice");
    expect(readTracking()).toEqual({});
    saveTracking({ [KEY]: { text: "practice" } });
    expect(readTracking()).toEqual({ [KEY]: { text: "practice" } });
    expect(useWorkspaceTracking.getState().files).toEqual({});
    expect(localStorage.getItem(LOCAL_TRACKING_KEY)).toBeNull();
  });
});
