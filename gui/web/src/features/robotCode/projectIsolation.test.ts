// Two robot projects opened in turn on one computer: what Tempo tracks in one
// is never read, written or forgotten while the other is open.
import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";
import { previewRobotProject, staleSetups, writeRobotProject } from "./projectSync";
import { workspaceRobotFiles } from "./workspaceFiles";
import { setHome } from "./destinationEdits";
import { readTracking, trackingKey } from "./writtenFiles";
import { placement, sourceLocation } from "./where";
import { useSettingsStore } from "../settings/settingsStore";
import { DEFAULT_ROBOT, useRobotStore } from "../robot/robotStore";
import { useCodeSyncStore } from "../sync/syncStore";
import { useBindingsStore } from "../bindings/bindingsStore";
import { setWorkspaceActivity, workspaceGeneration } from "../../workspace/activity";
import { ownFileDestinations } from "../../test/destinations";
import { applyWorkspace, buildWorkspace } from "../../workspace/workspace";
import { useProjectStore } from "../../workspace/projectStore";
import { settleWorkspaceWrites } from "../../workspace/persist";
import { usePoseStore } from "../poses/poseStore";
import { writeCodeFiles } from "./codeProject";

type Lang = "java" | "python" | "cpp";
/** every file of both projects, by its folder and its path in it. */
const disk = new Map<string, string>();
const writes: string[] = [];
const at = (root: string, path: string) => `${root}//${path}`;
const bridge = vi.fn(async (command: string, args: Record<string, string>) => {
  const under = `${args.root}//`;
  if (command === "list_code_files") return [...disk.keys()].filter((key) => key.startsWith(under)).map((key) => key.slice(under.length));
  if (command === "read_code_file") {
    if (!disk.has(at(args.root, args.path))) throw new Error("missing");
    return disk.get(at(args.root, args.path));
  }
  if (command === "create_code_file" || command === "write_code_file") {
    if (command === "write_code_file") expect(disk.get(at(args.root, args.path))).toBe(args.expectedContents);
    disk.set(at(args.root, args.path), args.contents); writes.push(at(args.root, args.path));
    return { changed: true, backupPath: null, backupId: null };
  }
  return undefined;
});

/** the code folder of the project named `name`, and the constants class the config block goes into. */
const FOLDER: Record<Lang, (name: string) => string> = {
  java: (name) => `/home/team/${name}/src/main/java`, python: (name) => `/home/team/${name}`, cpp: (name) => `/home/team/${name}/src/main/cpp`,
};
const CONSTANTS: Record<Lang, { path: string; source: string }> = {
  java: { path: "frc/robot/Constants.java", source: "package frc.robot;\n\npublic final class Constants {\n  public static final double LOOP = 0.02;\n}\n" },
  python: { path: "constants.py", source: "LOOP = 0.02\n" },
  cpp: { path: "Constants.h", source: "#pragma once\n\nclass Constants {\n public:\n  static constexpr double kLoop = 0.02;\n};\n" },
};
/** Homes the config of the current language as a block in the class file at `path`, or (null) in a setup file of its own. */
const setConfigFile = (path: string | null) => setHome("setup",
  path ? { path, kind: "block" } : ownFileDestinations()[useSettingsStore.getState().defaultLang].homes.setup!);
const setupFile = () => workspaceRobotFiles().files.find((file) => file.id === "setup")!;
const open = (lang: Lang, name: string) => useSettingsStore.getState().update({ codebaseDir: FOLDER[lang](name) });
/** where the open project keeps `path`, as the disk and tracking key it. */
const located = (lang: Lang, path: string) => sourceLocation(useSettingsStore.getState().codebaseDir, lang, path);
const files = (name: string) => Object.fromEntries([...disk].filter(([key]) => key.startsWith(`/home/team/${name}/`)));

beforeEach(() => {
  localStorage.clear(); disk.clear(); writes.length = 0; bridge.mockClear();
  vi.stubGlobal("__TAURI__", { core: { invoke: bridge } });
  setWorkspaceActivity("workspace");
  useSettingsStore.setState({ ...useSettingsStore.getInitialState() }, true);
  useRobotStore.setState({ config: structuredClone(DEFAULT_ROBOT) });
  useProjectStore.setState({ paths: {}, autos: {} });
  usePoseStore.setState({ poses: {} });
  useBindingsStore.setState(useBindingsStore.getInitialState(), true);
  useCodeSyncStore.setState({ master: true, live: {}, status: {}, pending: {}, notices: [] });
});
afterEach(() => { vi.unstubAllGlobals(); setWorkspaceActivity("workspace"); });

describe.each(["java", "python", "cpp"] as const)("%s projects opened in turn", (lang: Lang) => {
  const constants = CONSTANTS[lang];
  /** writes the config into the open project, as a block in its constants class or as its own setup file. */
  async function writeConfig(form: "block" | "file") {
    if (form === "block") {
      const location = located(lang, constants.path);
      disk.set(at(location.root, location.path), constants.source);
    }
    setConfigFile(form === "block" ? constants.path : null);
    const file = setupFile();
    const location = located(lang, file.destination.path!);
    await writeRobotProject([file]);
    return { ...location, key: trackingKey(location.root, lang, location.path) };
  }

  it.each([["block", "file"], ["file", "block"], ["block", "block"], ["file", "file"]] as const)(
    "a config %s in one project is left as it is by a config %s written in another", async (first, second) => {
      expect(useSettingsStore.getState().newCodeTracking).toBe(false);
      useSettingsStore.getState().update({ defaultLang: lang });
      open(lang, "alpha");
      const alpha = await writeConfig(first);
      const before = files("alpha");
      const record = readTracking()[alpha.key];
      expect(record).toBeDefined();
      expect(disk.get(at(alpha.root, alpha.path))).toContain(first === "block" ? "tempo:begin config" : "TempoConfig");

      open(lang, "beta");
      if (second === "block") { const spot = located(lang, constants.path); disk.set(at(spot.root, spot.path), constants.source); }
      setConfigFile(second === "block" ? constants.path : null);
      expect((await previewRobotProject([setupFile()]))[0].movesFrom).toBeUndefined();
      writes.length = 0;
      const beta = await writeConfig(second);
      expect(writes.every((path) => path.startsWith("/home/team/beta/")), writes.join(", ")).toBe(true);
      expect(files("alpha")).toEqual(before);
      expect(readTracking()[alpha.key]).toEqual(record);
      expect(readTracking()[beta.key]).toBeDefined();

      // and back: the first project's config is still tracked, so a change in Robot writes there and only there.
      open(lang, "alpha");
      setConfigFile(first === "block" ? constants.path : null);
      const kept = files("beta");
      useRobotStore.getState().setRobot({ mass: "61 kg" });
      writes.length = 0;
      await writeRobotProject([setupFile()]);
      expect(writes).toEqual([at(alpha.root, alpha.path)]);
      expect(files("beta")).toEqual(kept);
      expect(readTracking()[beta.key]).toBeDefined();
    });

  it("moves the config only between files of the open project", async () => {
    useSettingsStore.getState().update({ defaultLang: lang });
    open(lang, "alpha");
    const alpha = await writeConfig("block");
    open(lang, "beta");
    const beta = await writeConfig("block");
    setConfigFile(null);
    const own = located(lang, placement("setup", lang, useSettingsStore.getState().robotCode[lang])!.path);
    const stale = staleSetups(readTracking(), lang, trackingKey(own.root, lang, own.path), useSettingsStore.getState().codebaseDir);
    expect(stale.map((entry) => entry.key)).toEqual([beta.key]);
    const result = await writeRobotProject([setupFile()]);
    expect(result.moved.removed).toEqual([constants.path.split("/").at(-1)]);
    expect(disk.get(at(beta.root, beta.path))).toBe(constants.source);
    expect(disk.get(at(alpha.root, alpha.path))).toContain("tempo:begin config");
    expect(readTracking()[alpha.key]).toBeDefined();
  });
});

it("rejects an imported workspace while reading the same linked project's block holder", async () => {
  open("java", "alpha");
  setConfigFile(CONSTANTS.java.path);
  const pending = workspaceRobotFiles().files.filter((file) => file.id === "poses");
  let start!: () => void;
  let finish!: (source: string) => void;
  const reading = new Promise<void>((resolve) => { start = resolve; });
  const source = new Promise<string>((resolve) => { finish = resolve; });
  await settleWorkspaceWrites();
  bridge.mockImplementationOnce(async () => { start(); return source; });
  const batch = writeCodeFiles(pending);
  await reading;
  expect(bridge.mock.calls.at(-1)).toMatchObject(["read_code_file", { path: CONSTANTS.java.path }]);
  const before = useProjectStore.getState().generation;
  const activity = workspaceGeneration();
  await applyWorkspace({ ...buildWorkspace(1), poses: {
    shot: { id: "shot", name: "Shot", kind: "waypoint", x: 3, y: 4, headingRad: 0, createdAt: 1, updatedAt: 1 },
  } });
  expect(workspaceGeneration()).toBe(activity);
  expect(useProjectStore.getState().generation).toBe(before + 1);
  finish(CONSTANTS.java.source);
  const report = await batch;
  const after = workspaceRobotFiles().files.find((file) => file.id === "poses")!;
  expect(after.destination.path).toBe(pending[0].destination.path);
  expect(after.text).not.toBe(pending[0].text);
  expect(writes).toEqual([]);
  expect(report.written).toEqual([]);
  expect(report.failed).toMatchObject([{ id: "poses", message: expect.stringContaining("changed") }]);
});

it("allows a batch when only the class holding a block was filled in", async () => {
  open("java", "alpha");
  setConfigFile(CONSTANTS.java.path);
  const location = located("java", CONSTANTS.java.path);
  disk.set(at(location.root, location.path), CONSTANTS.java.source);
  const report = await writeCodeFiles(workspaceRobotFiles().files.filter((file) => file.id === "poses"));
  expect(useSettingsStore.getState().robotCode.java.homes.setup).toMatchObject({ holder: { classes: ["Constants"] } });
  expect(report.written).toEqual(["FieldPoses.java"]);
  expect(writes).toEqual([at(location.root, "frc/robot/FieldPoses.java")]);
});
