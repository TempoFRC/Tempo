// A workspace file never carries the team's hand-written chain lines. Until
// the project's file gives them back, the config is not written over them.
import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";
import { checkReadBack, useReadBackStore } from "./readBack";
import { writeRobotProject } from "./projectSync";
import { workspaceRobotFiles } from "./workspaceFiles";
import { DEFAULT_ROBOT, useRobotStore } from "../robot/robotStore";
import { useSettingsStore } from "../settings/settingsStore";
import { useCodeSyncStore } from "../sync/syncStore";
import { useBindingsStore } from "../bindings/bindingsStore";
import { useEditorStore } from "../paths/pathEditorStore";
import { useAutoEditorStore } from "../autos/autoEditorStore";
import { useProjectStore } from "../../workspace/projectStore";
import { setWorkspaceActivity } from "../../workspace/activity";

const disk = new Map<string, string>();
const bridge = vi.fn(async (command: string, args: Record<string, string>) => {
  if (command === "list_code_files") return [...disk.keys()];
  if (command === "read_code_file") {
    if (!disk.has(args.path)) throw new Error("missing");
    return disk.get(args.path);
  }
  if (command === "create_code_file" || command === "write_code_file") {
    const changed = disk.get(args.path) !== args.contents;
    disk.set(args.path, args.contents);
    return { changed, backupPath: null, backupId: null };
  }
  return undefined;
});
const LINE = ".withPID(kP::get, kRotationP::get)";
const setupPath = () => workspaceRobotFiles().files.find((file) => file.id === "setup")!.destination.path;
const onDisk = () => [...disk.entries()].find(([path]) => path.endsWith(setupPath()))![1];
const robot = () => useRobotStore.getState().config;

beforeEach(async () => {
  localStorage.clear(); disk.clear(); bridge.mockClear();
  vi.stubGlobal("__TAURI__", { core: { invoke: bridge } });
  setWorkspaceActivity("workspace");
  useSettingsStore.setState({ ...useSettingsStore.getInitialState(), codebaseDir: "/robot" }, true);
  useRobotStore.setState({ config: { ...structuredClone(DEFAULT_ROBOT), keptCode: { java: { imports: [], calls: [{ group: null, name: "withPID", text: LINE, after: null }] } } } });
  useBindingsStore.setState(useBindingsStore.getInitialState(), true);
  useEditorStore.setState(useEditorStore.getInitialState(), true);
  useAutoEditorStore.setState(useAutoEditorStore.getInitialState(), true);
  useCodeSyncStore.setState({ master: true, live: {}, status: {}, pending: {}, notices: [] });
  useReadBackStore.setState({ status: {}, removed: null });
  useProjectStore.setState({ paths: {}, autos: {} });
  await writeRobotProject(workspaceRobotFiles().files);
  expect(onDisk()).toContain(LINE);
});
afterEach(() => { vi.unstubAllGlobals(); setWorkspaceActivity("workspace"); });

/** the workspace as a file reopens it: the same robot without the lines it can't carry. */
function reopen(patch = {}) {
  const { keptCode: _kept, ...config } = robot();
  useRobotStore.setState({ config: { ...config, keptCodeWithheld: true, ...patch } });
}

describe("kept lines a workspace file left out", () => {
  it("are not written over, then come back from the project's file", async () => {
    reopen({ mass: "60 kg" });
    await writeRobotProject(workspaceRobotFiles().files);
    expect(onDisk()).toContain(LINE);
    expect(onDisk()).toContain(".withMass(54)");
    await checkReadBack(["config"]);
    expect(robot().keptCodeWithheld).toBeUndefined();
    expect(robot().keptCode!.java!.calls.map((call) => call.text)).toEqual([LINE]);
    expect(robot().mass).toBe("60 kg");
    await writeRobotProject(workspaceRobotFiles().files);
    expect(onDisk()).toContain(LINE);
    expect(onDisk()).toContain(".withMass(60)");
  });

  it("stop holding the config when the project no longer has the file", async () => {
    reopen();
    disk.clear();
    await checkReadBack(["config"]);
    expect(robot().keptCodeWithheld).toBeUndefined();
  });
});
