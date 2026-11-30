import { assertShortNumbers } from "../test/numberDisplay";
import { afterEach, beforeEach, expect, test, vi } from "vitest";
import { act, cleanup, fireEvent, render, within } from "@testing-library/react";
import { RobotInertia } from "../features/robot/RobotLimits";
import { deriveConstraintDetails } from "../features/robot/deriveConstraints";
import { DEFAULT_ROBOT, useRobotStore } from "../features/robot/robotStore";
import { useSettingsStore } from "../features/settings/settingsStore";
import { ALL_ROBOT_UNIT_CHOICES, ALL_UNIT_CHOICES, INERTIA_FACTORS, INERTIA_UNITS, randomDrafts } from "../test/quantityDrafts";
import { roundCommittedValue, formatMeasurementValue, measurement, measurementUnit, parseMeasurementInput, quantityText } from "./measurements";
import { MeasurementScope } from "./useMeasurements";
import { InfoHint } from "../components/InfoHint";

beforeEach(() => {
  localStorage.clear();
  useSettingsStore.setState(useSettingsStore.getInitialState(), true);
});
afterEach(cleanup);

test.each(ALL_ROBOT_UNIT_CHOICES)("MOI conversions preserve dimensions and precision under %j", (preferences) => {
  const factor = INERTIA_FACTORS[preferences.inertiaUnit];
  expect(measurementUnit("kg·m²", preferences)).toEqual({ unit: preferences.inertiaUnit, scale: 1 / factor });
  let seed = 0x173172;
  for (let index = 0; index < 300; index++) {
    seed = (Math.imul(seed, 1664525) + 1013904223) >>> 0;
    const canonical = (seed / 0xffffffff) * 10 ** ((index % 12) - 5);
    for (let cycle = 0; cycle < 12; cycle++) {
      const inertiaUnit = INERTIA_UNITS[cycle % 3];
      const selected = { ...preferences, inertiaUnit };
      const text = formatMeasurementValue(canonical, "kg·m²", selected);
      assertShortNumbers(text, inertiaUnit);
      const value = parseMeasurementInput(text + (cycle % 2 ? ` ${inertiaUnit}` : ""), "kg·m²", selected)!;
      expect(Math.abs(value - canonical)).toBeLessThanOrEqual(0.0005 * INERTIA_FACTORS[inertiaUnit] + canonical * 5e-6);
    }
  }
  for (const [mass, massFactor] of [["kg", 1], ["lb", 0.45359237]] as const) {
    for (const [length, lengthFactor] of [["m", 1], ["ft", 0.3048], ["in", 0.0254], ["cm", 0.01], ["mm", 0.001]] as const) {
      for (const suffix of [`${mass}·${length}²`, `${mass}*${length}^2`, `${length}²·${mass}`]) {
        expect(parseMeasurementInput(`(2 + 3) / 2 ${suffix}`, "kg·m²", preferences)).toBeCloseTo(2.5 * massFactor * lengthFactor ** 2, 12);
      }
    }
  }
  for (const suffix of ["kg", "m²", "lb·ft", "kg·m³", "kg·m²/s", "ft/s²"]) {
    expect(parseMeasurementInput(`3 ${suffix}`, "kg·m²", preferences)).toBeNull();
  }
});

test.each(ALL_ROBOT_UNIT_CHOICES)("MOI fields, estimates and explanations follow only the robot choice under %j", (robotUnits) => {
  const editor = ALL_UNIT_CHOICES[(ALL_ROBOT_UNIT_CHOICES.indexOf(robotUnits) + 17) % 32];
  useSettingsStore.setState({ ...editor, robotUnits });
  const factor = INERTIA_FACTORS[robotUnits.inertiaUnit];
  const set = vi.fn();
  const config = { ...structuredClone(DEFAULT_ROBOT), momentOfInertiaKgM2: 3.925123456789 };
  const warning = quantityText`MOI exceeds ${measurement(2, "kg·m²", 9)}.`;
  const content = (estimated = false) => <MeasurementScope value="robot">
    <RobotInertia cfg={{ ...config, momentOfInertiaKgM2: estimated ? 0 : config.momentOfInertiaKgM2 }} set={set} />
    <div role="alert"><InfoHint text={warning} /></div>
  </MeasurementScope>;
  const view = render(content());
  const input = view.getByLabelText("Robot MOI");
  expect(input.parentElement).toHaveTextContent(robotUnits.inertiaUnit);
  expect(Number((input as HTMLInputElement).value)).toBe(Number(Number((config.momentOfInertiaKgM2 / factor).toFixed(3)).toPrecision(6)));
  expect(view.getByRole("note", { name: /^Robot moment of inertia/ })).toHaveAttribute("title", expect.stringContaining(`in ${robotUnits.inertiaUnit}.`));
  expect(within(view.getByRole("alert")).getByRole("note")).toHaveAttribute("title", `MOI exceeds ${Number(Number((2 / factor).toFixed(3)).toPrecision(6))} ${robotUnits.inertiaUnit}.`);
  act(() => input.focus());
  const equation = view.getByRole("tooltip").querySelector('[role="math"]');
  expect(equation?.getAttribute("aria-label")).toContain(robotUnits.inertiaUnit.replace("²", "^2"));
  fireEvent.blur(input);
  expect(set).not.toHaveBeenCalled();
  for (const draft of [...randomDrafts(0x173, 8), { text: "100. / 2", value: 50 }]) {
    set.mockClear();
    fireEvent.change(input, { target: { value: draft.text } });
    expect(set).not.toHaveBeenCalled();
    fireEvent.blur(input);
    if (draft.value === null || draft.value <= 0) expect(set).not.toHaveBeenCalled();
    else expect(set.mock.lastCall![0].momentOfInertiaKgM2).toBe(roundCommittedValue(draft.value * factor, "kg·m²", robotUnits));
  }
  set.mockClear();
  fireEvent.change(input, { target: { value: "100" } });
  act(() => useSettingsStore.getState().updateUnits("robot", { inertiaUnit: INERTIA_UNITS[(INERTIA_UNITS.indexOf(robotUnits.inertiaUnit) + 1) % 3] }));
  fireEvent.blur(input);
  expect(set).not.toHaveBeenCalled();
  act(() => useSettingsStore.getState().update({ robotUnits }));
  fireEvent.keyDown(input, { key: "ArrowUp" });
  const stepped = Number(formatMeasurementValue(set.mock.lastCall![0].momentOfInertiaKgM2, "kg·m²", robotUnits));
  expect(Math.abs(stepped - Math.round(stepped * 100) / 100) * factor).toBeLessThanOrEqual(0.0005 + 0.0005 * factor);
  set.mockClear();
  view.rerender(content(true));
  expect(input).toHaveAttribute("readonly");
  expect(Number((input as HTMLInputElement).value)).toBe(Number(Number((deriveConstraintDetails({ ...config, momentOfInertiaKgM2: 0 }).momentOfInertiaKgM2 / factor).toFixed(3)).toPrecision(6)));
  fireEvent.focus(input); fireEvent.blur(input);
  expect(set).not.toHaveBeenCalled();
  expect(useSettingsStore.getState()).toMatchObject(editor);
});

test.each(ALL_UNIT_CHOICES)("legacy robot objects receive the SI MOI default without model edits under %j", async (robotUnits) => {
  const config = useRobotStore.getState().config;
  for (const inertiaUnit of [undefined, null, "kg·in²", "lb·m²", "bad", 2, {}, []]) {
    localStorage.setItem("tempo.settings.v2", JSON.stringify({ units: robotUnits.units === "m" ? "in" : "m", robotUnits: { ...robotUnits, inertiaUnit } }));
    await useSettingsStore.getState().hydrate();
    expect(useSettingsStore.getState().robotUnits).toEqual({ ...robotUnits, inertiaUnit: "kg·m²" });
    expect(useRobotStore.getState().config).toBe(config);
  }
});
