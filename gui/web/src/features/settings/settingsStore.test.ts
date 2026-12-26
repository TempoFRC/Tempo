import { quantizeDocument } from "../../units/documentPrecision";
import { UNIT_PAIRS } from "../../test/quantityDrafts";
import { afterEach, beforeEach, vi } from "vitest";
import { useSettingsStore, type Settings } from "./settingsStore";
import { UI_FONT_FAMILY } from "../../styles/fonts";
import { DEFAULT_ROBOT, useRobotStore } from "../robot/robotStore";
import { defaultPathLimits } from "../robot/defaultLimits";
import { deriveConstraints } from "../robot/deriveConstraints";
import { settleWorkspaceWrites } from "../../workspace/persist";

const reset = () => {
  localStorage.clear();
  useSettingsStore.setState(useSettingsStore.getInitialState(), true);
  useRobotStore.setState({ config: structuredClone(DEFAULT_ROBOT), hadStoredConfig: false });
  document.documentElement.style.removeProperty("--font-ui");
  document.documentElement.style.removeProperty("--font-mono");
};
beforeEach(reset);
afterEach(async () => { await settleWorkspaceWrites(); vi.unstubAllGlobals(); });

test("defaults match the kit constants", () => {
  const s = useSettingsStore.getState();
  expect(s.team).toBe("10219");
  expect(s.units).toBe("m");
  expect(s.robotUnits).toBe("editor");
  expect(s.massUnit).toBe("kg");
  expect(s.angularUnit).toBe("rad");
  expect(s.defaultFieldFocus).toBe("full");
  expect(s.showDonate).toBe(true);
  expect(s.defaultLang).toBe("java");
  expect(s.theme).toBe("10219");
  expect(s.uiFont).toBe("inter");
  expect(s.fieldLen).toBeCloseTo(16.541);
  expect(s.maxV).toBe(4.5);
});

test("a new install starts with no robot folder, and one saved with the old placeholder loads as none", async () => {
  expect(useSettingsStore.getState().codebaseDir).toBe("");
  await useSettingsStore.getState().hydrate();
  expect(useSettingsStore.getState().codebaseDir).toBe("");
  for (const [saved, loaded] of [["~/FRC/RobotCode-2026/src/main/java", ""], ["/home/team/Robot2026", "/home/team/Robot2026"]]) {
    reset();
    localStorage.setItem("tempo.settings.v2", JSON.stringify({ codebaseDir: saved }));
    await useSettingsStore.getState().hydrate();
    expect(useSettingsStore.getState().codebaseDir).toBe(loaded);
  }
});

test.each(UNIT_PAIRS)(
  "robot unit choice persists independently under %j", async (preferences) => {
    const config = useRobotStore.getState().config;
    const limits = defaultPathLimits(useSettingsStore.getState(), config);
    const sources = useSettingsStore.getState().autoPathLimits;
    useSettingsStore.getState().update(preferences);
    expect(JSON.parse(localStorage.getItem("tempo.settings.v2")!)).toMatchObject(preferences);
    expect(useSettingsStore.getState().autoPathLimits).toBe(sources);
    useSettingsStore.setState(useSettingsStore.getInitialState(), true);
    await useSettingsStore.getState().hydrate();
    expect(useSettingsStore.getState()).toMatchObject(preferences);
    expect(useRobotStore.getState().config).toBe(config);
    expect(defaultPathLimits(useSettingsStore.getState(), config)).toEqual(limits);
  });

test.each([undefined, null, "m", "in", "", "invalid", 42, false, {}, []].map((value) => [value]))(
  "missing or invalid robot unit choice %j inherits the saved editor units", async (robotUnits) => {
    for (const units of ["in", "m"] as const) {
      localStorage.setItem("tempo.settings.v2", JSON.stringify({ units, robotUnits, maxV: 3.123456789, autoPathLimits: false }));
      await useSettingsStore.getState().hydrate();
      expect(useSettingsStore.getState()).toMatchObject(quantizeDocument({ units, robotUnits: "editor", maxV: 3.123456789 }));
      expect(JSON.parse(localStorage.getItem("tempo.settings.v2")!)).toMatchObject({ units, robotUnits: "editor" });
      useSettingsStore.getState().updateUnits("robot", { units: "m" });
      useSettingsStore.getState().update({ robotUnits } as unknown as Partial<Settings>);
      expect(useSettingsStore.getState()).toMatchObject({ units, robotUnits: "editor" });
    }
  });

test("editing one default leaves the other limits calculated", () => {
  useSettingsStore.getState().update({ maxV: 2.5 });
  expect(useSettingsStore.getState().autoPathLimits).toEqual({ maxV: false, maxA: true, maxC: true });
  const config = { ...structuredClone(DEFAULT_ROBOT), mass: "100 kg", cof: "1.5" };
  useRobotStore.setState({ config });
  const derived = deriveConstraints(config);
  expect(defaultPathLimits(useSettingsStore.getState(), config)).toEqual(quantizeDocument({
    maxV: 2.5, maxA: derived.maxAccelerationMps2, maxC: derived.maxCentripetalMps2,
  }));
  useSettingsStore.getState().update({ maxA: 4 });
  expect(useSettingsStore.getState().autoPathLimits).toEqual({ maxV: false, maxA: false, maxC: true });
  useSettingsStore.getState().update({ autoPathLimits: { maxV: true, maxA: false, maxC: true } });
  expect(defaultPathLimits(useSettingsStore.getState(), config)).toEqual(quantizeDocument({
    maxV: derived.velocityLimitMps, maxA: 4, maxC: derived.maxCentripetalMps2,
  }));
});

test.each(["kg", "lb"] as const)("mass preference %s persists without changing robot mass", async (massUnit) => {
  const mass = useRobotStore.getState().config.mass;
  useSettingsStore.getState().update({ massUnit });
  expect(JSON.parse(localStorage.getItem("tempo.settings.v2")!).massUnit).toBe(massUnit);
  useSettingsStore.setState(useSettingsStore.getInitialState(), true);
  await useSettingsStore.getState().hydrate();
  expect(useSettingsStore.getState().massUnit).toBe(massUnit);
  expect(useRobotStore.getState().config.mass).toBe(mass);
});

test.each([undefined, null, "lbs", "", 42, {}])("invalid saved mass preference %j falls back to kilograms", async (massUnit) => {
  localStorage.setItem("tempo.settings.v2", JSON.stringify({ massUnit }));
  await useSettingsStore.getState().hydrate();
  expect(useSettingsStore.getState().massUnit).toBe("kg");
  useSettingsStore.getState().update({ massUnit: "lb" });
  useSettingsStore.getState().update({ massUnit } as unknown as Partial<Settings>);
  expect(useSettingsStore.getState().massUnit).toBe("kg");
});

test.each(["deg", "rad"] as const)("rotation preference %s persists without changing robot or path limits", async (angularUnit) => {
  const config = useRobotStore.getState().config;
  const limits = defaultPathLimits(useSettingsStore.getState(), config);
  const sources = useSettingsStore.getState().autoPathLimits;
  useSettingsStore.getState().update({ angularUnit });
  expect(JSON.parse(localStorage.getItem("tempo.settings.v2")!).angularUnit).toBe(angularUnit);
  expect(useSettingsStore.getState().autoPathLimits).toBe(sources);
  expect(defaultPathLimits(useSettingsStore.getState(), config)).toEqual(limits);
  useSettingsStore.setState(useSettingsStore.getInitialState(), true);
  await useSettingsStore.getState().hydrate();
  expect(useSettingsStore.getState().angularUnit).toBe(angularUnit);
  expect(useRobotStore.getState().config).toBe(config);
  expect(defaultPathLimits(useSettingsStore.getState(), config)).toEqual(limits);
});

test.each([undefined, null, "radians", "RAD", "", 42, false, {}, []].map((value) => [value]))("invalid or missing rotation preference %j restores radians", async (angularUnit) => {
  useSettingsStore.getState().update({ angularUnit: "rad" });
  localStorage.setItem("tempo.settings.v2", JSON.stringify({ angularUnit, team: "9764" }));
  await useSettingsStore.getState().hydrate();
  expect(useSettingsStore.getState()).toMatchObject({ angularUnit: "rad", team: "9764" });
  expect(JSON.parse(localStorage.getItem("tempo.settings.v2")!).angularUnit).toBe("rad");
  useSettingsStore.getState().update({ angularUnit: "rad" });
  useSettingsStore.getState().update({ angularUnit } as unknown as Partial<Settings>);
  expect(useSettingsStore.getState().angularUnit).toBe("rad");
  expect(JSON.parse(localStorage.getItem("tempo.settings.v2")!).angularUnit).toBe("rad");
});

test("unrelated settings updates preserve the rotation preference", () => {
  useSettingsStore.getState().update({ angularUnit: "rad" });
  useSettingsStore.getState().update({ team: "9764", units: "m", massUnit: "lb" });
  expect(useSettingsStore.getState()).toMatchObject({ angularUnit: "rad", team: "9764", units: "m", massUnit: "lb" });
  expect(JSON.parse(localStorage.getItem("tempo.settings.v2")!).angularUnit).toBe("rad");
});

test("selecting custom captures only that limit's current calculated value", () => {
  const before = defaultPathLimits(useSettingsStore.getState(), DEFAULT_ROBOT);
  useSettingsStore.getState().update({ autoPathLimits: { maxV: true, maxA: false, maxC: true } });
  expect(useSettingsStore.getState()).toMatchObject({ maxV: 4.5, maxA: before.maxA, maxC: 8.1 });
  expect(defaultPathLimits(useSettingsStore.getState(), DEFAULT_ROBOT)).toEqual(before);
});

test("independent sources survive persistence without restoring the legacy cap", async () => {
  useRobotStore.setState({ config: { ...structuredClone(DEFAULT_ROBOT), maxV: "1 m/s" } });
  useSettingsStore.getState().update({ maxA: 6 });
  const saved = JSON.parse(localStorage.getItem("tempo.settings.v2")!);
  expect(saved.autoPathLimits).toEqual({ maxV: true, maxA: false, maxC: true });
  useSettingsStore.setState(useSettingsStore.getInitialState(), true);
  await useSettingsStore.getState().hydrate();
  expect(useSettingsStore.getState().autoPathLimits).toEqual(saved.autoPathLimits);
  const limits = defaultPathLimits(useSettingsStore.getState(), useRobotStore.getState().config);
  expect(limits.maxV).toBeGreaterThan(1);
  expect(limits.maxA).toBe(6);
});

test.each([true, undefined])("legacy calculated settings (%s) preserve a lower cap as a velocity override", async (autoPathLimits) => {
  useRobotStore.setState({ config: { ...structuredClone(DEFAULT_ROBOT), maxV: "3 m/s" } });
  localStorage.setItem("tempo.settings.v2", JSON.stringify({ autoPathLimits }));
  await useSettingsStore.getState().hydrate();
  expect(useSettingsStore.getState()).toMatchObject({ maxV: 3, autoPathLimits: { maxV: false, maxA: true, maxC: true } });
  expect(JSON.parse(localStorage.getItem("tempo.settings.v2")!).autoPathLimits).toEqual({ maxV: false, maxA: true, maxC: true });
  useSettingsStore.getState().update({ autoPathLimits: { maxV: true, maxA: true, maxC: true } });
  await useSettingsStore.getState().hydrate();
  expect(defaultPathLimits(useSettingsStore.getState(), useRobotStore.getState().config).maxV).toBeGreaterThan(3);
});

test("legacy inactive caps leave all three limits calculated", async () => {
  useRobotStore.setState({ config: { ...structuredClone(DEFAULT_ROBOT), maxV: "20 m/s" } });
  localStorage.setItem("tempo.settings.v2", JSON.stringify({ autoPathLimits: true }));
  await useSettingsStore.getState().hydrate();
  expect(useSettingsStore.getState().autoPathLimits).toEqual({ maxV: true, maxA: true, maxC: true });
});

test("a stored robot without settings retains its cap as an explicit override", async () => {
  localStorage.setItem("tempo.robot.v3", JSON.stringify({ ...DEFAULT_ROBOT, maxV: "2.5 m/s" }));
  await useRobotStore.getState().hydrate();
  await useSettingsStore.getState().hydrate();
  expect(useSettingsStore.getState()).toMatchObject({ maxV: 2.5, autoPathLimits: { maxV: false, maxA: true, maxC: true } });
});

test.each([undefined, null, "", "invalid", "Infinity", "-1", 3])("an unusable legacy cap %s does not block calculated defaults", async (maxV) => {
  localStorage.setItem("tempo.robot.v3", JSON.stringify({ ...DEFAULT_ROBOT, maxV }));
  await useRobotStore.getState().hydrate();
  await useSettingsStore.getState().hydrate();
  expect(useSettingsStore.getState().autoPathLimits).toEqual({ maxV: true, maxA: true, maxC: true });
  expect(defaultPathLimits(useSettingsStore.getState(), useRobotStore.getState().config).maxV).toBeGreaterThan(0);
});

test("fresh calculated defaults persist before the first robot edit", async () => {
  await useRobotStore.getState().hydrate();
  await useSettingsStore.getState().hydrate();
  expect(useSettingsStore.getState().autoPathLimits).toEqual({ maxV: true, maxA: true, maxC: true });
  useRobotStore.getState().setRobot({ mass: "75 kg" });
  await useRobotStore.getState().hydrate();
  await useSettingsStore.getState().hydrate();
  expect(useSettingsStore.getState().autoPathLimits).toEqual({ maxV: true, maxA: true, maxC: true });
});

test.each([false, undefined])("legacy custom defaults (%s) retain all three authored values", async (autoPathLimits) => {
  const values = { maxV: 2, maxA: 4, maxC: 6 };
  localStorage.setItem("tempo.settings.v2", JSON.stringify({ ...values, autoPathLimits }));
  await useSettingsStore.getState().hydrate();
  expect(useSettingsStore.getState().autoPathLimits).toEqual({ maxV: false, maxA: false, maxC: false });
  expect(defaultPathLimits(useSettingsStore.getState(), DEFAULT_ROBOT)).toEqual(values);
});

test("update strips non-digits from team and persists", () => {
  useSettingsStore.getState().update({ team: "abc102x19" });
  expect(useSettingsStore.getState().team).toBe("10219");
  expect(JSON.parse(localStorage.getItem("tempo.settings.v2")!).team).toBe("10219");
});

test("legacy theme updates cannot switch away from 10219", () => {
  useSettingsStore.getState().update({ theme: "180" } as unknown as Partial<Settings>);
  expect(useSettingsStore.getState().theme).toBe("10219");
  expect(document.documentElement.style.getPropertyValue("--tempo-accent")).toBe("#ffc544");
  expect(JSON.parse(localStorage.getItem("tempo.settings.v2")!).theme).toBe("10219");
});

test.each(["2556", "180", "179", "unknown"])("hydrate replaces saved palette %s without changing the robot team", async (theme) => {
  localStorage.setItem("tempo.settings.v2", JSON.stringify({ theme, team: "9764", units: "m" }));
  await useSettingsStore.getState().hydrate();
  expect(useSettingsStore.getState()).toMatchObject({ theme: "10219", team: "9764", units: "m" });
  expect(document.documentElement.style.getPropertyValue("--tempo-accent")).toBe("#ffc544");
  expect(document.documentElement.style.getPropertyValue("--tempo-accent-hi")).toBe("#ffd97a");
  expect(document.documentElement.style.getPropertyValue("--tempo-accent-dim")).toBe("#3d2e00");
  expect(document.documentElement.style.getPropertyValue("--tempo-on-accent")).toBe("#1a1205");
});

test("hydrate restores persisted settings over defaults", async () => {
  localStorage.setItem("tempo.settings.v2", JSON.stringify({ team: "9764", units: "m" }));
  await useSettingsStore.getState().hydrate();
  const s = useSettingsStore.getState();
  expect(s.team).toBe("9764");
  expect(s.units).toBe("m");
  expect(s.defaultLang).toBe("java"); // default preserved for missing keys
  expect(s.hydrated).toBe(true);
});

test("packEditorUnit defaults to the global units setting", () => {
  const s = useSettingsStore.getState();
  expect(s.packEditorUnit).toBe(s.units);
});

test("hydrate: settings without packEditorUnit use meters", async () => {
  localStorage.setItem("tempo.settings.v2", JSON.stringify({ units: "m" }));
  await useSettingsStore.getState().hydrate();
  expect(useSettingsStore.getState().packEditorUnit).toBe("m");
});

test("hydrate: a stored packEditorUnit wins over the units fallback and persists via update", async () => {
  localStorage.setItem("tempo.settings.v2", JSON.stringify({ units: "m", packEditorUnit: "in" }));
  await useSettingsStore.getState().hydrate();
  expect(useSettingsStore.getState().packEditorUnit).toBe("in");
  useSettingsStore.getState().update({ packEditorUnit: "m" });
  expect(JSON.parse(localStorage.getItem("tempo.settings.v2")!).packEditorUnit).toBe("m");
});

test.each(["full", "alliance"] as const)("default field focus %s persists and hydrates", async (defaultFieldFocus) => {
  useSettingsStore.getState().update({ defaultFieldFocus });
  expect(useSettingsStore.getState().defaultFieldFocus).toBe(defaultFieldFocus);
  expect(JSON.parse(localStorage.getItem("tempo.settings.v2")!).defaultFieldFocus).toBe(defaultFieldFocus);

  useSettingsStore.setState(useSettingsStore.getInitialState(), true);
  await useSettingsStore.getState().hydrate();
  expect(useSettingsStore.getState().defaultFieldFocus).toBe(defaultFieldFocus);
});

test("legacy settings without default field focus restore the full field", async () => {
  useSettingsStore.getState().update({ defaultFieldFocus: "alliance" });
  localStorage.setItem("tempo.settings.v2", JSON.stringify({ team: "9764", units: "m" }));
  await useSettingsStore.getState().hydrate();
  expect(useSettingsStore.getState()).toMatchObject({ defaultFieldFocus: "full", team: "9764", units: "m" });
});

test.each([undefined, null, "blue", "red", "ALLIANCE", "", 42, false, {}, [], ["alliance"]].map((value) => [value]))("hydrate replaces invalid default field focus %j with full field", async (defaultFieldFocus) => {
  localStorage.setItem("tempo.settings.v2", JSON.stringify({ defaultFieldFocus, team: "9764" }));
  await useSettingsStore.getState().hydrate();
  expect(useSettingsStore.getState()).toMatchObject({ defaultFieldFocus: "full", team: "9764" });
});

test.each([undefined, null, "blue", "red", "ALLIANCE", "", 42, false, {}, [], ["alliance"]].map((value) => [value]))("updates replace invalid default field focus %j with full field", (defaultFieldFocus) => {
  useSettingsStore.getState().update({ defaultFieldFocus: "alliance" });
  useSettingsStore.getState().update({ defaultFieldFocus } as unknown as Partial<Settings>);
  expect(useSettingsStore.getState().defaultFieldFocus).toBe("full");
  expect(JSON.parse(localStorage.getItem("tempo.settings.v2")!).defaultFieldFocus).toBe("full");
});

test("unrelated settings changes preserve the default field focus", () => {
  useSettingsStore.getState().update({ defaultFieldFocus: "alliance" });
  useSettingsStore.getState().update({ team: "9764", units: "m" });
  expect(useSettingsStore.getState()).toMatchObject({ defaultFieldFocus: "alliance", team: "9764", units: "m" });
  expect(JSON.parse(localStorage.getItem("tempo.settings.v2")!).defaultFieldFocus).toBe("alliance");
});

test("Inter persists, hydrates, and applies its bundled family", async () => {
  useSettingsStore.getState().update({ uiFont: "inter" });
  expect(useSettingsStore.getState().uiFont).toBe("inter");
  expect(JSON.parse(localStorage.getItem("tempo.settings.v2")!).uiFont).toBe("inter");

  useSettingsStore.setState(useSettingsStore.getInitialState(), true);
  document.documentElement.style.removeProperty("--font-ui");
  await useSettingsStore.getState().hydrate();

  expect(useSettingsStore.getState().uiFont).toBe("inter");
  expect(document.documentElement.style.getPropertyValue("--font-ui")).toBe(UI_FONT_FAMILY);
});

test.each(["system", "ibm-plex-sans", "space-grotesk", undefined, null, "unknown", "serif; color: red", 42, {}, []])("hydrate replaces saved font %j with Inter", async (uiFont) => {
  document.documentElement.style.setProperty("--font-ui", '"Inter"');
  localStorage.setItem("tempo.settings.v2", JSON.stringify({ uiFont, team: "9764" }));
  await useSettingsStore.getState().hydrate();
  expect(useSettingsStore.getState()).toMatchObject({ uiFont: "inter", team: "9764" });
  expect(document.documentElement.style.getPropertyValue("--font-ui")).toBe(UI_FONT_FAMILY);
});

test.each(["system", "ibm-plex-sans", "space-grotesk", undefined, null, "unknown", "serif; color: red", 42, {}, []])("updates cannot replace Inter with %j", (uiFont) => {
  useSettingsStore.getState().update({ uiFont: "inter" });
  useSettingsStore.getState().update({ uiFont } as unknown as Partial<Settings>);
  expect(useSettingsStore.getState().uiFont).toBe("inter");
  expect(JSON.parse(localStorage.getItem("tempo.settings.v2")!).uiFont).toBe("inter");
  expect(document.documentElement.style.getPropertyValue("--font-ui")).toBe(UI_FONT_FAMILY);
});

test("applying Inter leaves the code font unchanged", () => {
  document.documentElement.style.setProperty("--font-mono", '"Test Mono", monospace');
  useSettingsStore.getState().update({ uiFont: "inter" });
  expect(document.documentElement.style.getPropertyValue("--font-mono")).toBe('"Test Mono", monospace');
  expect(document.documentElement.style.getPropertyValue("--font-ui")).toBe(UI_FONT_FAMILY);
  expect(document.documentElement.style.getPropertyValue("--font-mono")).toBe('"Test Mono", monospace');
});

test("unrelated settings changes retain Inter and the fixed palette", () => {
  useSettingsStore.getState().update({ uiFont: "inter" });
  useSettingsStore.getState().update({ team: "9764", units: "m", theme: "180" } as unknown as Partial<Settings>);
  expect(useSettingsStore.getState()).toMatchObject({ uiFont: "inter", team: "9764", units: "m", theme: "10219" });
  expect(JSON.parse(localStorage.getItem("tempo.settings.v2")!)).toMatchObject({ uiFont: "inter", theme: "10219" });
  expect(document.documentElement.style.getPropertyValue("--font-ui")).toBe(UI_FONT_FAMILY);
  expect(document.documentElement.style.getPropertyValue("--tempo-accent")).toBe("#ffc544");
});

test("field overlay visibility persists without changing the default focus", async () => {
  expect(useSettingsStore.getState().showFieldOverlays).toBe(true);
  useSettingsStore.getState().update({ showFieldOverlays: false });
  expect(JSON.parse(localStorage.getItem("tempo.settings.v2")!)).toMatchObject({ showFieldOverlays: false, defaultFieldFocus: "full" });
  useSettingsStore.setState(useSettingsStore.getInitialState(), true);
  await useSettingsStore.getState().hydrate();
  expect(useSettingsStore.getState().showFieldOverlays).toBe(false);
});

test.each([undefined, null, "false", 0, {}])("missing or invalid overlay setting %j keeps field overlays visible", async (showFieldOverlays) => {
  localStorage.setItem("tempo.settings.v2", JSON.stringify({ showFieldOverlays }));
  await useSettingsStore.getState().hydrate();
  expect(useSettingsStore.getState().showFieldOverlays).toBe(true);
});

test.each(["together", "tabs"] as const)("home layout %s persists and hydrates", async (homeLayout) => {
  expect(useSettingsStore.getState().homeLayout).toBe("together");
  useSettingsStore.getState().update({ homeLayout });
  expect(JSON.parse(localStorage.getItem("tempo.settings.v2")!).homeLayout).toBe(homeLayout);
  useSettingsStore.setState(useSettingsStore.getInitialState(), true);
  await useSettingsStore.getState().hydrate();
  expect(useSettingsStore.getState().homeLayout).toBe(homeLayout);
});

test.each([undefined, null, "separate", "TABS", 1, {}].map((value) => [value]))("home layout %j reads as together", async (homeLayout) => {
  localStorage.setItem("tempo.settings.v2", JSON.stringify({ homeLayout, team: "9764" }));
  await useSettingsStore.getState().hydrate();
  expect(useSettingsStore.getState()).toMatchObject({ homeLayout: "together", team: "9764" });
  useSettingsStore.getState().update({ homeLayout: "tabs" });
  useSettingsStore.getState().update({ homeLayout } as unknown as Partial<Settings>);
  expect(useSettingsStore.getState().homeLayout).toBe("together");
});


test.each([undefined, null, "false", 0, {}])("missing or invalid Learn preference %j defaults to shown", async (showLearn) => {
  localStorage.setItem("tempo.settings.v2", JSON.stringify({ showLearn }));
  await useSettingsStore.getState().hydrate();
  expect(useSettingsStore.getState().showLearn).toBe(true);
});

test("Simple names is off by default, persists when turned on, and reads back after a reload", async () => {
  localStorage.removeItem("tempo.settings.v2");
  await useSettingsStore.getState().hydrate();
  expect(useSettingsStore.getState().simpleNames).toBe(false);
  useSettingsStore.getState().update({ simpleNames: true });
  expect(JSON.parse(localStorage.getItem("tempo.settings.v2")!).simpleNames).toBe(true);
  useSettingsStore.setState({ simpleNames: false });
  await useSettingsStore.getState().hydrate();
  expect(useSettingsStore.getState().simpleNames).toBe(true);
  useSettingsStore.getState().update({ simpleNames: false });
});

test.each([undefined, null, "true", 1, {}])("missing or invalid Simple names preference %j reads as off", async (simpleNames) => {
  localStorage.setItem("tempo.settings.v2", JSON.stringify({ simpleNames }));
  await useSettingsStore.getState().hydrate();
  expect(useSettingsStore.getState().simpleNames).toBe(false);
  useSettingsStore.getState().update({ simpleNames } as unknown as Partial<Settings>);
  expect(useSettingsStore.getState().simpleNames).toBe(false);
});

test.each([undefined, null, "false", 0, {}])("missing or invalid donation preference %j defaults to shown", async (showDonate) => {
  localStorage.setItem("tempo.settings.v2", JSON.stringify({ showDonate }));
  await useSettingsStore.getState().hydrate();
  expect(useSettingsStore.getState().showDonate).toBe(true);
  useSettingsStore.getState().update({ showDonate: false });
  useSettingsStore.getState().update({ showDonate } as unknown as Partial<Settings>);
  expect(useSettingsStore.getState().showDonate).toBe(true);
});

test.each([false, true])("donation preference %s persists to the desktop settings file", async (showDonate) => {
  let saved = "";
  const invoke = vi.fn(async (command: string, args: { path: string; contents?: string }) => {
    expect(args.path).toBe("tempo-settings-v2.json");
    if (command === "write_file") saved = args.contents!;
    if (command === "read_file") return saved;
  });
  vi.stubGlobal("__TAURI__", { core: { invoke } });
  useSettingsStore.getState().update({ showDonate });
  await settleWorkspaceWrites();
  expect(JSON.parse(saved).showDonate).toBe(showDonate);
  localStorage.clear();
  useSettingsStore.setState(useSettingsStore.getInitialState(), true);
  await useSettingsStore.getState().hydrate();
  expect(useSettingsStore.getState().showDonate).toBe(showDonate);
  expect(invoke).toHaveBeenCalledWith("read_file", { path: "tempo-settings-v2.json" });
});
