import { afterEach, expect, it, vi } from "vitest";
import { readFileSync } from "node:fs";
import { join } from "node:path";
import { wasmPackageDir } from "../test/paths";

async function initializeCore() {
  const { initSync } = await import("@pkg/wasm.js");
  initSync({ module: readFileSync(join(wasmPackageDir, "wasm_bg.wasm")) });
}

afterEach(() => { vi.unstubAllGlobals(); vi.resetModules(); localStorage.clear(); sessionStorage.clear(); });

it("keeps an unsaved workspace, history, selection, settings and recovery bytes through practice enter/reset/exit", async () => {
  vi.resetModules();
  await initializeCore();
  const parentActivity = await import("../workspace/activity");
  const { useEditorStore: parentEditor } = await import("../features/paths/pathEditorStore");
  const { useProjectStore: parentProjects } = await import("../workspace/projectStore");
  const { useSettingsStore: parentSettings } = await import("../features/settings/settingsStore");
  const { usePackStore: parentPacks } = await import("../features/packs/packStore");
  const { seedPath } = await import("./lessons");
  const path = { ...seedPath(), id: "unsaved-project", name: "Match auto" };
  parentProjects.setState({ paths: { [path.id]: path } });
  parentEditor.getState().loadProject(path);
  parentEditor.getState().moveWaypoint(1, 3, 3);
  parentEditor.getState().select(1);
  parentEditor.getState().setSnapEnabled(false);
  parentSettings.getState().update({ team: "1234", units: "in", defaultFieldFocus: "full" });
  localStorage.setItem("tempo.workspace-import.v1", "recovery snapshot");
  sessionStorage.setItem("tempo-screen", '{"view":"home"}');
  const editor = parentEditor.getState(), projects = parentProjects.getState();
  const settings = parentSettings.getState(), packs = parentPacks.getState();
  const stored = Object.fromEntries(Object.keys(localStorage).map((key) => [key, localStorage.getItem(key)]));
  expect(editor.dirty).toBe(true);
  expect(editor.past.length).toBeGreaterThan(0);
  parentActivity.setWorkspaceActivity("suspended");

  // A fresh module graph models the lesson frame's independent stores.
  vi.resetModules();
  await initializeCore();
  const practiceActivity = await import("../workspace/activity");
  practiceActivity.setWorkspaceActivity("practice");
  const { TutorialRuntime } = await import("./runtime");
  const { useEditorStore } = await import("../features/paths/pathEditorStore");
  const { useSettingsStore } = await import("../features/settings/settingsStore");
  const { usePackStore } = await import("../features/packs/packStore");
  const runtime = new TutorialRuntime({ init: vi.fn(), loadPack: vi.fn(), planRouted: vi.fn(), planPreview: vi.fn(), parsePack: vi.fn() });
  runtime.open("move-destination");
  useEditorStore.getState().moveWaypoint(1, 2.9, 5.6);
  useEditorStore.getState().saveProject();
  useSettingsStore.getState().update({ units: "m", showFieldOverlays: false });
  expect(usePackStore.getState().getActivePackToml()).toContain('id = "neutralZone"');
  runtime.open("move-destination", true);
  expect(useEditorStore.getState().past).toHaveLength(0);
  runtime.dispose();
  parentActivity.setWorkspaceActivity("workspace");
  expect(parentEditor.getState()).toBe(editor);
  expect(parentProjects.getState()).toBe(projects);
  expect(parentSettings.getState()).toBe(settings);
  expect(parentPacks.getState()).toBe(packs);
  for (const [key, bytes] of Object.entries(stored)) expect(localStorage.getItem(key)).toBe(bytes);
  expect(Object.keys(localStorage).filter((key) => !(key in stored))).toEqual(["tempo-tutorial-progress:v1"]);
  expect(Object.keys(sessionStorage)).toEqual(["tempo-screen"]);
  expect(sessionStorage.getItem("tempo-screen")).toBe('{"view":"home"}');
});

it("blocks workspace hydration, recovery writes, and the desktop bridge in a practice realm", async () => {
  vi.resetModules();
  const invoke = vi.fn();
  vi.stubGlobal("__TAURI__", { core: { invoke } });
  localStorage.setItem("tempo.paths.v2", '{"normal":true}');
  const { setWorkspaceActivity } = await import("../workspace/activity");
  setWorkspaceActivity("practice");
  const { loadPersisted, loadPersistedChecked, save, persistChecked } = await import("../workspace/persist");
  expect(await loadPersisted("tempo.paths.v2", "paths.json")).toBeNull();
  expect(await loadPersistedChecked("tempo.paths.v2", "paths.json")).toBeUndefined();
  save("tempo.paths.v2", "paths.json", { lesson: true });
  await expect(persistChecked("tempo.paths.v2", "paths.json", {})).rejects.toThrow(/suspended/);
  const bridge = await import("../platform/tauriBridge");
  await expect(bridge.invoke("write_code_file", { contents: "lesson" })).rejects.toThrow(/unavailable/);
  expect(localStorage.getItem("tempo.paths.v2")).toBe('{"normal":true}');
  expect(invoke).not.toHaveBeenCalled();
  setWorkspaceActivity("workspace");
});

it("flushes every accepted desktop save before practice and reloads the latest path", async () => {
  vi.resetModules();
  let release!: () => void;
  const gate = new Promise<void>((resolve) => { release = resolve; });
  const disk = new Map([["normal.json", '{"draft":false}']]);
  const invoke = vi.fn(async (command: string, args: { path: string; contents: string }) => {
    if (command === "read_file") return disk.get(args.path);
    if (args.path === "first.json") await gate;
    disk.set(args.path, args.contents);
  });
  vi.stubGlobal("__TAURI__", { core: { invoke } });
  const { setWorkspaceActivity } = await import("../workspace/activity");
  const { save, settleWorkspaceWrites, loadPersisted } = await import("../workspace/persist");
  save("first", "first.json", {});
  await vi.waitFor(() => expect(invoke).toHaveBeenCalledOnce());
  save("normal", "normal.json", { draft: true });
  setWorkspaceActivity("suspended");
  let flushed = false;
  const settling = settleWorkspaceWrites().then(() => { flushed = true; });
  await Promise.resolve();
  expect(flushed).toBe(false);
  release();
  await settling;
  expect(disk.get("normal.json")).toBe('{"draft":true}');
  setWorkspaceActivity("workspace");
  expect(await loadPersisted("normal", "normal.json")).toEqual({ draft: true });
});

it("refuses to swap a tutorial document into the normal editor realm", async () => {
  vi.resetModules();
  const { TutorialRuntime } = await import("./runtime");
  expect(() => new TutorialRuntime({ init: vi.fn(), loadPack: vi.fn(), planRouted: vi.fn(), planPreview: vi.fn(), parsePack: vi.fn() }))
    .toThrow(/practice realm/);
});
