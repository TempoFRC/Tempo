import { vi, beforeEach, afterEach } from "vitest";
import { useRobotStore, DEFAULT_ROBOT } from "../../features/robot/robotStore";
import { checkReadBack, useReadBackStore } from "../../features/robotCode/readBack";
import { writeRobotProject } from "../../features/robotCode/projectSync";
import { writeCodeFileNow } from "../../features/robotCode/codeProject";
import { workspaceRobotFiles } from "../../features/robotCode/workspaceFiles";
import { setHome } from "../../features/robotCode/destinationEdits";
import { placement } from "../../features/robotCode/where";
import { useCodeActivity } from "../../features/robotCode/codeActivity";
import { useImportStore } from "../../features/robotCode/importEvents";
import { useSettingsStore } from "../../features/settings/settingsStore";
import { useCodeSyncStore } from "../../features/sync/syncStore";
import { useBindingsStore } from "../../features/bindings/bindingsStore";
import { useEditorStore } from "../../features/paths/pathEditorStore";
import { useAutoEditorStore } from "../../features/autos/autoEditorStore";
import { useProjectStore } from "../../workspace/projectStore";
import { setWorkspaceActivity } from "../../workspace/activity";

export type Lang = "java" | "python" | "cpp";
export const disk = new Map<string, string>();
export const bridge = vi.fn(async (command: string, args: Record<string, string>) => {
  if (command === "list_code_files") return [...disk.keys()];
  if (command === "read_code_file") { if (!disk.has(args.path)) throw new Error("missing"); return disk.get(args.path); }
  if (command === "create_code_file" || command === "write_code_file") { disk.set(args.path, args.contents); return { changed: true, backupPath: null, backupId: null }; }
  return undefined;
});
export const setupFile = () => workspaceRobotFiles().files.find((file) => file.id === "setup")!;
export const robot = () => useRobotStore.getState().config;
export const status = () => useReadBackStore.getState().status.config;
export const pathOf = (lang: Lang) => placement("setup", lang, useSettingsStore.getState().robotCode[lang])!.path;
/** A workspace with an empty robot project, as each flow starts from. */
export function resetFlow() {
  localStorage.clear(); disk.clear(); bridge.mockClear();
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
}

export function installFlow() {
  beforeEach(resetFlow);
  afterEach(() => { vi.unstubAllGlobals(); setWorkspaceActivity("workspace"); });
}
export { checkReadBack, writeRobotProject, writeCodeFileNow, setHome, useSettingsStore, useRobotStore, useReadBackStore };
