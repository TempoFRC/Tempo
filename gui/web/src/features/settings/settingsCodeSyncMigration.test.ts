import { afterEach, beforeEach, expect, test, vi } from "vitest";
import { useSettingsStore } from "./settingsStore";
import { DEFAULT_ROBOT, useRobotStore } from "../robot/robotStore";
import * as persist from "../../workspace/persist";

const LEGACY = "tempo.codeSync.v1";
const slices = [{ id: "autos-imports", text: "import com.tempo.*;\n", before: "package frc.robot;\n", after: "\nclass Autos {\n", indent: "", newline: "\n" },
  { id: "autos", text: "    Composer route = Composer.startAt(0, 0, 0);\n", before: "    Autos() {\n", after: "    }\n}\n", indent: "    ", newline: "\n" }];

beforeEach(() => {
  localStorage.clear();
  // the desktop app: homes are files in a robot project, which the browser build has none of.
  vi.stubGlobal("__TAURI__", { core: { invoke: vi.fn(async () => null) } });
  useSettingsStore.setState(useSettingsStore.getInitialState(), true);
  useRobotStore.setState({ config: structuredClone(DEFAULT_ROBOT), hadStoredConfig: false });
  localStorage.setItem("tempo.settings.v2", JSON.stringify({ codebaseDir: "/robot", defaultLang: "java" }));
  localStorage.setItem(LEGACY, JSON.stringify({ autos: { root: "/robot", path: "frc/robot/Autos.java", language: "java", enabled: true,
    baseline: { autos: slices[1].text, "autos-imports": slices[0].text }, slices } }));
});
afterEach(async () => { await persist.settleWorkspaceWrites(); vi.restoreAllMocks(); vi.unstubAllGlobals(); });

test("keeps no homes in the browser build, where every piece is shown to copy", async () => {
  vi.unstubAllGlobals();
  await useSettingsStore.getState().hydrate();
  expect(useSettingsStore.getState().robotCode.java.homes).toEqual({});
  expect(useSettingsStore.getState().codebaseFile).toBe("");
});

test("forgets the old connections once the homes they moved into are saved", async () => {
  await useSettingsStore.getState().hydrate();
  expect(useSettingsStore.getState().robotCode.java.homes.autos).toEqual({ path: "frc/robot/Autos.java", kind: "block" });
  expect(useSettingsStore.getState().codebaseFile).toBe("frc/robot/Autos.java");
  expect(JSON.parse(localStorage.getItem("tempo.settings.v2")!).robotCode.java.homes.autos).toEqual({ path: "frc/robot/Autos.java", kind: "block" });
  expect(localStorage.getItem(LEGACY)).toBeNull();
});

test("keeps the old connections when the settings cannot be saved, to migrate again on the next start", async () => {
  vi.spyOn(persist, "persistChecked").mockRejectedValue(new Error("disk full"));
  await useSettingsStore.getState().hydrate();
  expect(useSettingsStore.getState().robotCode.java.homes.autos).toEqual({ path: "frc/robot/Autos.java", kind: "block" });
  expect(localStorage.getItem(LEGACY)).not.toBeNull();
});

test("reads the class of a migrated block home from its file, and keeps the home when the file can't be read", async () => {
  const source = "package frc.robot;\n\nclass Wiring {\n}\n\nclass Autos {\n    Autos() {\n    Composer route = Composer.startAt(0, 0, 0);\n    }\n}\n";
  const invoke = vi.fn(async (command: string, args?: Record<string, string>) => command === "read_code_file" && args?.path === "frc/robot/Autos.java" ? source : null);
  vi.stubGlobal("__TAURI__", { core: { invoke } });
  localStorage.setItem("tempo.robotCodeWrites.v1", JSON.stringify({ "/robot\njava\nfrc/robot/Autos.java": { slices } }));
  await useSettingsStore.getState().hydrate();
  expect(invoke).toHaveBeenCalledWith("read_code_file", { root: "/robot", path: "frc/robot/Autos.java" });
  expect(useSettingsStore.getState().robotCode.java.homes.autos).toEqual({ path: "frc/robot/Autos.java", kind: "block", className: "Autos" });
  expect(JSON.parse(localStorage.getItem("tempo.settings.v2")!).robotCode.java.homes.autos).toEqual({ path: "frc/robot/Autos.java", kind: "block", className: "Autos" });
});

test("reads the holder of a stored config block home that records none", async () => {
  localStorage.removeItem(LEGACY);
  localStorage.setItem("tempo.settings.v2", JSON.stringify({ codebaseDir: "/robot", defaultLang: "java",
    robotCode: { java: { homes: { setup: { path: "frc/lib/Constants.java", kind: "block", className: "Drive" } } }, python: { homes: {} }, cpp: { homes: {} } } }));
  const source = "package frc.lib;\n\nclass Constants {\n    static class Drive {\n        // tempo:begin config\n        // tempo:end config\n    }\n}\n";
  vi.stubGlobal("__TAURI__", { core: { invoke: vi.fn(async (command: string) => command === "read_code_file" ? source : null) } });
  await useSettingsStore.getState().hydrate();
  expect(useSettingsStore.getState().robotCode.java.homes.setup).toEqual({ path: "frc/lib/Constants.java", kind: "block", holder: { scope: ["frc", "lib"], classes: ["Constants", "Drive"] } });
});
