import { beforeEach, describe, expect, it, vi } from "vitest";
import { persistChecked } from "../../workspace/persist";
import { DEFAULT_ROBOT, useRobotStore } from "../robot/robotStore";
import { defaultPathLimits } from "../robot/defaultLimits";
import { useSettingsStore } from "../settings/settingsStore";
import { applyImportedConfig } from "./configUpdates";
import type { DiscoveredRobotConfig } from "./configSource";

vi.mock("../../workspace/persist", async (importOriginal) => ({
  ...await importOriginal<typeof import("../../workspace/persist")>(), persistChecked: vi.fn(),
}));

const ROBOT_KEY = "tempo.robot.v3", SETTINGS_KEY = "tempo.settings.v2";
const config = () => ({ ...structuredClone(DEFAULT_ROBOT), mass: "60 kg" });
const incoming = (defaults?: DiscoveredRobotConfig["defaults"]): DiscoveredRobotConfig => ({ config: config(), defaults, range: { start: 0, end: 0 } });
const ALL_CALCULATED = { maxV: true, maxA: true, maxC: true };
const NONE_CALCULATED = { maxV: false, maxA: false, maxC: false };
function deferred() {
  let resolve!: () => void;
  const promise = new Promise<void>((accept) => { resolve = accept; });
  return { promise, resolve };
}

beforeEach(() => {
  vi.clearAllMocks();
  localStorage.clear();
  useRobotStore.setState(useRobotStore.getInitialState(), true);
  useSettingsStore.setState(useSettingsStore.getInitialState(), true);
  useRobotStore.setState({ config: structuredClone(DEFAULT_ROBOT) });
  useSettingsStore.setState({ defaultLang: "java", wpilibYear: "2026", maxV: 1, maxA: 2, maxC: 3, autoPathLimits: false });
  vi.mocked(persistChecked).mockImplementation(async (key, _file, value) => { localStorage.setItem(key, JSON.stringify(value)); });
});

describe("durable robot configuration import", () => {
  it("imports absent trajectory limits as calculated values and snapshots both stores", async () => {
    const next = incoming(), expected = defaultPathLimits({ ...useSettingsStore.getState(), autoPathLimits: true }, next.config);
    await applyImportedConfig(next, () => true);
    expect(useRobotStore.getState().config).toBe(next.config);
    expect(useSettingsStore.getState().autoPathLimits).toEqual(ALL_CALCULATED);
    expect(defaultPathLimits(useSettingsStore.getState(), next.config)).toEqual(expected);
    expect(JSON.parse(localStorage.getItem(ROBOT_KEY)!)).toEqual(next.config);
    const storedSettings = JSON.parse(localStorage.getItem(SETTINGS_KEY)!);
    expect(storedSettings.autoPathLimits).toEqual(ALL_CALCULATED);
    expect(defaultPathLimits(storedSettings, next.config)).toEqual(expected);
    expect(storedSettings).not.toHaveProperty("hydrated");
    expect(storedSettings).not.toHaveProperty("update");
  });

  it("imports explicit trajectory limits as manual overrides", async () => {
    const defaults = { maxV: 2.5, maxA: 4.5, maxC: 7.5 };
    await applyImportedConfig(incoming(defaults), () => true);
    expect(useSettingsStore.getState()).toMatchObject({ ...defaults, autoPathLimits: NONE_CALCULATED });
    expect(JSON.parse(localStorage.getItem(SETTINGS_KEY)!)).toMatchObject({ ...defaults, autoPathLimits: NONE_CALCULATED });
  });

  it("imports a limit the file states as a manual override and leaves the others calculated", async () => {
    const next = incoming({ maxA: 4.5 });
    const calculated = defaultPathLimits({ ...useSettingsStore.getState(), autoPathLimits: true }, next.config);
    await applyImportedConfig(next, () => true);
    expect(useSettingsStore.getState().autoPathLimits).toEqual({ maxV: true, maxA: false, maxC: true });
    expect(defaultPathLimits(useSettingsStore.getState(), next.config)).toEqual({ ...calculated, maxA: 4.5 });
  });

  it("quantizes imported quantities before durable writes and publication", async () => {
    for (let index = 1; index <= 32; index++) {
      const value = index * 0.123456789;
      const next = incoming({ maxV: value, maxA: value, maxC: value });
      next.config.obstacleMarginM = value;
      next.config.maxAngularVelocityRadS = value;
      next.config.mass = `${50 + value} kg`;
      await applyImportedConfig(next, () => true);
      const stored = useRobotStore.getState().config;
      expect(stored).toMatchObject({ obstacleMarginM: Number(value.toFixed(3)), maxAngularVelocityRadS: Number(value.toFixed(4)),
        mass: `${Number((50 + value).toFixed(3))} kg` });
      expect(JSON.parse(localStorage.getItem(ROBOT_KEY)!)).toEqual(stored);
      expect(JSON.parse(localStorage.getItem(SETTINGS_KEY)!)).toMatchObject({ maxV: Number(value.toFixed(3)),
        maxA: Number(value.toFixed(3)), maxC: Number(value.toFixed(3)) });
    }
  });

  it("publishes neither store until both durable writes finish", async () => {
    const gate = deferred(), oldRobot = useRobotStore.getState().config, oldSettings = useSettingsStore.getState();
    vi.mocked(persistChecked).mockImplementation(async (key, _file, value) => {
      if (key === SETTINGS_KEY) await gate.promise;
      localStorage.setItem(key, JSON.stringify(value));
    });
    const operation = applyImportedConfig(incoming(), () => true);
    await vi.waitFor(() => expect(persistChecked).toHaveBeenCalledTimes(2));
    expect(useRobotStore.getState().config).toBe(oldRobot);
    expect(useSettingsStore.getState()).toBe(oldSettings);
    gate.resolve();
    await operation;
    expect(useRobotStore.getState().config).not.toBe(oldRobot);
    expect(useSettingsStore.getState().autoPathLimits).toEqual(ALL_CALCULATED);
  });

  it("restores durable robot and settings values if the settings write fails", async () => {
    const oldRobot = useRobotStore.getState().config, oldSettings = useSettingsStore.getState();
    let failed = false;
    vi.mocked(persistChecked).mockImplementation(async (key, _file, value) => {
      localStorage.setItem(key, JSON.stringify(value));
      if (key === SETTINGS_KEY && !failed) { failed = true; throw new Error("Settings save failed"); }
    });
    await expect(applyImportedConfig(incoming(), () => true)).rejects.toThrow("Settings save failed");
    expect(useRobotStore.getState().config).toBe(oldRobot);
    expect(useSettingsStore.getState()).toBe(oldSettings);
    expect(JSON.parse(localStorage.getItem(ROBOT_KEY)!)).toEqual(oldRobot);
    expect(JSON.parse(localStorage.getItem(SETTINGS_KEY)!)).toMatchObject({ maxV: 1, maxA: 2, maxC: 3, autoPathLimits: false });
  });

  it("restores the latest user edits when the workspace changes during persistence", async () => {
    const gate = deferred();
    vi.mocked(persistChecked).mockImplementationOnce(async (key, _file, value) => {
      await gate.promise;
      localStorage.setItem(key, JSON.stringify(value));
    });
    const operation = applyImportedConfig(incoming(), () => true);
    await vi.waitFor(() => expect(persistChecked).toHaveBeenCalledOnce());
    const edited = { ...useRobotStore.getState().config, mass: "65 kg" };
    useRobotStore.setState({ config: edited });
    useSettingsStore.setState({ maxV: 2, maxA: 3, maxC: 4 });
    gate.resolve();
    await expect(operation).rejects.toThrow(/workspace changed/);
    expect(useRobotStore.getState().config).toBe(edited);
    expect(JSON.parse(localStorage.getItem(ROBOT_KEY)!)).toEqual(edited);
    expect(JSON.parse(localStorage.getItem(SETTINGS_KEY)!)).toMatchObject({ maxV: 2, maxA: 3, maxC: 4, autoPathLimits: false });
  });

  it("rejects stale imports before persistence", async () => {
    await expect(applyImportedConfig(incoming(), () => false)).rejects.toThrow(/workspace changed/);
    expect(persistChecked).not.toHaveBeenCalled();
  });

  it("reports recovery failures without publishing imported state", async () => {
    const oldRobot = useRobotStore.getState().config;
    vi.mocked(persistChecked).mockRejectedValue(new Error("Storage unavailable"));
    await expect(applyImportedConfig(incoming(), () => true)).rejects.toThrow(/Configuration recovery failed/);
    expect(useRobotStore.getState().config).toBe(oldRobot);
  });
});

