import { afterEach, beforeEach, expect, test, vi } from "vitest";
import { ALL_UNIT_CHOICES, ALL_ROBOT_UNIT_CHOICES, ALL_UNIT_PAIRS, expectedRobotUnits, UNIT_CHOICES, canonicalFactor, randomDrafts, selectedUnit } from "../../test/quantityDrafts";
import { formatMeasurementValue, measurementUnit, parseMeasurementInput, preserveDisplayedValue } from "../../units/measurements";
import { editorUnits, scopedUnits } from "../../units/preferences";
import { DEFAULT_ROBOT, useRobotStore } from "../robot/robotStore";
import { defaultPathLimits } from "../robot/defaultLimits";
import { useSettingsStore } from "./settingsStore";
import { settleWorkspaceWrites } from "../../workspace/persist";

beforeEach(() => {
  localStorage.clear();
  useSettingsStore.setState(useSettingsStore.getInitialState(), true);
  useRobotStore.setState({ config: structuredClone(DEFAULT_ROBOT), hadStoredConfig: false });
});
afterEach(async () => { await settleWorkspaceWrites(); vi.unstubAllGlobals(); });

test.each(ALL_ROBOT_UNIT_CHOICES)("desktop settings preserve both quantity groups under %j", async (editor) => {
  let saved = "";
  vi.stubGlobal("__TAURI__", { core: { invoke: async (command: string, args: { path: string; contents?: string }) => {
    expect(args.path).toBe("tempo-settings-v2.json");
    if (command === "write_file") saved = args.contents!;
    if (command === "read_file") return saved;
  } } });
  const robotUnits = { ...editor, units: editor.units === "in" ? "m" as const : "in" as const };
  useSettingsStore.getState().update({ ...editorUnits(editor), robotUnits });
  await settleWorkspaceWrites();
  localStorage.clear();
  useSettingsStore.setState(useSettingsStore.getInitialState(), true);
  await useSettingsStore.getState().hydrate();
  expect(useSettingsStore.getState()).toMatchObject({ ...editorUnits(editor), robotUnits });
  useSettingsStore.getState().setRobotUnitsLinked(true);
  await settleWorkspaceWrites();
  expect(JSON.parse(saved).robotUnits).toBe("editor");
});

test.each(ALL_UNIT_PAIRS)("independent quantities persist and parse under %j", async (settings) => {
  const robot = useRobotStore.getState().config;
  const limits = defaultPathLimits(useSettingsStore.getState(), robot);
  useSettingsStore.getState().update(settings);
  useSettingsStore.setState(useSettingsStore.getInitialState(), true);
  await useSettingsStore.getState().hydrate();
  const restored = useSettingsStore.getState();
  expect(restored).toMatchObject(settings);
  expect(JSON.parse(localStorage.getItem("tempo.settings.v2")!)).toMatchObject(settings);
  for (const scope of ["editor", "robot"] as const) {
    const expected = scope === "robot" ? expectedRobotUnits(settings.robotUnits === "editor" ? settings : settings.robotUnits) : settings;
    const preferences = scopedUnits(restored, scope);
    for (const source of ["m", "m/s", "m/s²", "kg", "kg·m²", "rad", "rad/s", "rad/s²"]) {
      const factor = canonicalFactor(source, expected);
      expect(measurementUnit(source, preferences).unit).toBe(selectedUnit(source, expected));
      for (const draft of randomDrafts(0x172173, 4)) {
        const parsed = parseMeasurementInput(draft.text, source, preferences);
        if (draft.value === null) expect(parsed).toBeNull();
        else expect(parsed).toBeCloseTo(draft.value * factor, 7);
      }
      const canonical = 1.23456789123456;
      let value = canonical;
      for (let cycle = 0; cycle < 10; cycle++) {
        const entered = parseMeasurementInput(formatMeasurementValue(value, source, preferences), source, preferences)!;
        value = preserveDisplayedValue(entered, value, source, preferences);
      }
      expect(value).toBe(canonical);
    }
  }
  expect(useRobotStore.getState().config).toBe(robot);
  expect(defaultPathLimits(restored, robot)).toEqual(limits);
});

test.each(ALL_UNIT_CHOICES)("unlink copies current editor quantities and relink follows live changes under %j", (preferences) => {
  const state = useSettingsStore.getState();
  state.update(preferences);
  state.setRobotUnitsLinked(false);
  const snapshot = useSettingsStore.getState().robotUnits;
  expect(snapshot).toEqual(expectedRobotUnits(editorUnits(preferences)));
  expect(snapshot).not.toBe(preferences);
  for (const next of ALL_UNIT_CHOICES) {
    state.update(next);
    expect(useSettingsStore.getState().robotUnits).toBe(snapshot);
  }
  state.setRobotUnitsLinked(false);
  expect(useSettingsStore.getState().robotUnits).toEqual(snapshot);
  state.setRobotUnitsLinked(true);
  for (const next of ALL_UNIT_CHOICES) {
    state.update(next);
    expect(scopedUnits(useSettingsStore.getState(), "robot")).toEqual(expectedRobotUnits(editorUnits(next)));
  }
  state.setRobotUnitsLinked(false);
  expect(useSettingsStore.getState().robotUnits).toEqual(expectedRobotUnits(editorUnits(useSettingsStore.getState())));
});

test.each(UNIT_CHOICES.flatMap((editor) => [undefined, "editor", "metric", "imperial"].map((robotUnits) => ({ ...editor, robotUnits }))))(
  "saved units migrate without changing displayed quantities under %j", async (stored) => {
    localStorage.setItem("tempo.settings.v2", JSON.stringify(stored));
    await useSettingsStore.getState().hydrate();
    const state = useSettingsStore.getState();
    const expected = stored.robotUnits === "metric" || stored.robotUnits === "imperial"
      ? expectedRobotUnits(editorUnits({ ...stored, units: stored.robotUnits === "metric" ? "m" : "in" })) : "editor";
    expect(state.robotUnits).toEqual(expected);
    const saved = JSON.parse(localStorage.getItem("tempo.settings.v2")!);
    expect(saved.robotUnits).toEqual(JSON.parse(JSON.stringify(expected)));
    state.update({ massUnit: stored.massUnit === "kg" ? "lb" : "kg", angularUnit: stored.angularUnit === "deg" ? "rad" : "deg" });
    if (expected !== "editor") expect(useSettingsStore.getState().robotUnits).toEqual(expected);
    await state.hydrate();
    expect(useSettingsStore.getState().robotUnits).toEqual(expected);
  });

test.each(["editor", "robot"] as const)("%s rates follow length only until selected separately", (scope) => {
  const state = useSettingsStore.getState();
  for (const units of ["in", "m", "in"] as const) {
    state.updateUnits(scope, { units });
    const preferences = scopedUnits(useSettingsStore.getState(), scope);
    expect(measurementUnit("m/s", preferences).unit).toBe(units === "in" ? "ft/s" : "m/s");
    expect(measurementUnit("m/s²", preferences).unit).toBe(units === "in" ? "ft/s²" : "m/s²");
    if (scope === "robot") expect(preferences.inertiaUnit).toBe("kg·m²");
  }
  state.updateUnits(scope, { speedUnit: "m/s", accelerationUnit: "ft/s²", massUnit: "lb", angularUnit: "deg", inertiaUnit: "lb·in²" });
  for (const units of ["m", "in"] as const) {
    state.updateUnits(scope, { units });
    const preferences = scopedUnits(useSettingsStore.getState(), scope);
    expect(preferences).toMatchObject({ units, massUnit: "lb", angularUnit: "deg", speedUnit: "m/s", accelerationUnit: "ft/s²" });
    if (scope === "robot") expect(preferences.inertiaUnit).toBe("lb·in²");
  }
});

test.each([null, "in/s", "yards", false, 7, {}, []])("invalid saved rate choices %j use each scope's length system", async (invalid) => {
  localStorage.setItem("tempo.settings.v2", JSON.stringify({ units: "in", speedUnit: invalid, accelerationUnit: invalid,
    robotUnits: { units: "m", massUnit: "lb", angularUnit: "rad", speedUnit: invalid, accelerationUnit: invalid } }));
  await useSettingsStore.getState().hydrate();
  for (const scope of ["editor", "robot"] as const) {
    const preferences = scopedUnits(useSettingsStore.getState(), scope);
    expect(measurementUnit("m/s", preferences).unit).toBe(scope === "editor" ? "ft/s" : "m/s");
    expect(measurementUnit("m/s²", preferences).unit).toBe(scope === "editor" ? "ft/s²" : "m/s²");
  }
});

function partialChoices(fields: Record<string, readonly string[]>): Record<string, string>[] {
  return Object.entries(fields).reduce<Record<string, string>[]>((rows, [key, choices]) =>
    rows.flatMap((row) => [row, ...choices.map((value) => ({ ...row, [key]: value }))]), [{}]);
}

const savedChoices = { units: ["m", "in"], angularUnit: ["rad", "deg"], massUnit: ["kg", "lb"],
  speedUnit: ["m/s", "ft/s"], accelerationUnit: ["m/s²", "ft/s²"] };

test("every partial settings shape preserves saved fields and supplies SI defaults", async () => {
  const verify = (actual: ReturnType<typeof scopedUnits>, saved: Record<string, string | undefined>, robot = false) => {
    expect(actual.units).toBe(saved.units ?? "m");
    expect(actual.angularUnit).toBe(saved.angularUnit ?? "rad");
    expect(actual.massUnit).toBe(saved.massUnit ?? "kg");
    expect(actual.speedUnit).toBe(saved.speedUnit);
    expect(actual.accelerationUnit).toBe(saved.accelerationUnit);
    expect(measurementUnit("m/s", actual).unit).toBe(saved.speedUnit ?? (saved.units === "in" ? "ft/s" : "m/s"));
    expect(measurementUnit("m/s²", actual).unit).toBe(saved.accelerationUnit ?? (saved.units === "in" ? "ft/s²" : "m/s²"));
    if (robot) expect(actual.inertiaUnit).toBe(saved.inertiaUnit ?? "kg·m²");
  };
  for (const saved of partialChoices({ ...savedChoices, packEditorUnit: ["m", "in"] })) {
    for (const legacy of [undefined, "editor", "metric", "imperial"]) {
      localStorage.setItem("tempo.settings.v2", JSON.stringify({ ...saved, robotUnits: legacy }));
      await useSettingsStore.getState().hydrate();
      const state = useSettingsStore.getState();
      verify(scopedUnits(state, "editor"), saved);
      expect(state.packEditorUnit).toBe(saved.packEditorUnit ?? "m");
      verify(scopedUnits(state, "robot"), legacy === "metric" || legacy === "imperial"
        ? { ...saved, units: legacy === "metric" ? "m" : "in", speedUnit: undefined, accelerationUnit: undefined } : saved, true);
      for (const [field, value] of Object.entries(saved)) expect(JSON.parse(localStorage.getItem("tempo.settings.v2")!)[field]).toBe(value);
    }
  }
  for (const saved of partialChoices({ ...savedChoices, inertiaUnit: ["kg·m²", "lb·ft²", "lb·in²"] }).filter((row) => Object.keys(row).length)) {
    localStorage.setItem("tempo.settings.v2", JSON.stringify({ units: "in", angularUnit: "deg", massUnit: "lb", robotUnits: saved }));
    await useSettingsStore.getState().hydrate();
    verify(scopedUnits(useSettingsStore.getState(), "robot"), saved, true);
    await useSettingsStore.getState().hydrate();
    verify(scopedUnits(useSettingsStore.getState(), "robot"), saved, true);
  }
}, 30000);
