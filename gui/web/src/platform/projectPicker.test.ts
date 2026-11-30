import { afterEach, expect, test, vi } from "vitest";

afterEach(async () => {
  (await import("../workspace/activity")).setWorkspaceActivity("workspace");
  vi.unstubAllGlobals(); vi.resetModules();
});

/** a browser offering the File System Access pickers. */
function browser() {
  vi.stubGlobal("indexedDB", { open: vi.fn() });
  const showDirectoryPicker = vi.fn();
  const showOpenFilePicker = vi.fn();
  vi.stubGlobal("showDirectoryPicker", showDirectoryPicker);
  vi.stubGlobal("showOpenFilePicker", showOpenFilePicker);
  return { showDirectoryPicker, showOpenFilePicker };
}

test("the browser build picks no robot project paths, even with folder pickers", async () => {
  const { showDirectoryPicker, showOpenFilePicker } = browser();
  const { pickProjectPath, canPickProjectPaths } = await import("./projectPicker");
  expect(canPickProjectPaths()).toBe(false);
  expect(await pickProjectPath(true, "")).toBeNull();
  expect(await pickProjectPath(false, "Robot Code")).toBeNull();
  expect(showDirectoryPicker).not.toHaveBeenCalled();
  expect(showOpenFilePicker).not.toHaveBeenCalled();
  expect(indexedDB.open).not.toHaveBeenCalled();
});

test("the desktop app picks through the shell", async () => {
  const invoke = vi.fn().mockResolvedValue("/robot");
  vi.stubGlobal("__TAURI__", { core: { invoke } });
  const { pickProjectPath, canPickProjectPaths } = await import("./projectPicker");
  expect(canPickProjectPaths()).toBe(true);
  expect(await pickProjectPath(true, "/old")).toBe("/robot");
  expect(invoke).toHaveBeenCalledWith("pick_codebase_path", { directory: true, codebaseDir: "/old" });
});

test("a suspended workspace picks nothing", async () => {
  const invoke = vi.fn().mockResolvedValue("/robot");
  vi.stubGlobal("__TAURI__", { core: { invoke } });
  (await import("../workspace/activity")).setWorkspaceActivity("suspended");
  const { pickProjectPath, canPickProjectPaths } = await import("./projectPicker");
  expect(canPickProjectPaths()).toBe(false);
  expect(await pickProjectPath(true, "")).toBeNull();
  expect(invoke).not.toHaveBeenCalled();
});

test("practice in the browser never opens IndexedDB or a picker", async () => {
  const { showDirectoryPicker, showOpenFilePicker } = browser();
  (await import("../workspace/activity")).setWorkspaceActivity("practice");
  const practice = await import("./projectPicker");
  expect(practice.canPickProjectPaths()).toBe(false);
  expect(await practice.pickProjectPath(false, "Robot Code")).toBeNull();
  expect(await practice.pickProjectPath(true, "")).toBeNull();
  expect(indexedDB.open).not.toHaveBeenCalled();
  expect(showDirectoryPicker).not.toHaveBeenCalled();
  expect(showOpenFilePicker).not.toHaveBeenCalled();
});
