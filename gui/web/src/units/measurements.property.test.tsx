import { quantize } from "./precision";
import { assertShortNumbers, precisionForUnit } from "../test/numberDisplay";
import { scopedUnits } from "./preferences";
import { evalNumeric } from "./evalNumeric";
import { stepInUnits, typeQuantity } from "../tutorial/stepModel";
import { afterEach, beforeEach, expect, test, vi } from "vitest";
import { act, cleanup, fireEvent, render, screen } from "@testing-library/react";
import { robotConfigCode } from "../features/robot/code/robotCodegen";
import { DEFAULT_ROBOT, useRobotStore } from "../features/robot/robotStore";
import { generatePathCode } from "../code/codegen";
import { poseConstants } from "../features/poses/PoseCodeMode";
import type { PathProject } from "../workspace/projectStore";
import { LenField, UnitField } from "../components/form/Controls";
import { NumberField } from "../components/form/NumberField";
import { UnitLengthField } from "../components/form/UnitLengthField";
import { OptionalNumberField } from "../features/paths/OptionalNumberField";
import { useSettingsStore } from "../features/settings/settingsStore";
import { MeasurementScope } from "./useMeasurements";
import { roundCommittedValue, formatQuantityText, measurement, quantityText, quantityTextLines, joinQuantityText, formatMeasurementValue, measurementUnit, parseMeasurementInput, type UnitPreferences } from "./measurements";

import { UNIT_CHOICES, UNIT_PAIRS, ALL_UNIT_CHOICES, ALL_UNIT_PAIRS, SCOPED_UNIT_CHOICES, canonicalFactor, selectedUnit } from "../test/quantityDrafts";
const SOURCES = ["m", "deg", "rad", "m/s", "m/s²", "deg/s", "rad/s", "rad/s²", "kg", "kg·m²"];
beforeEach(() => useSettingsStore.setState(useSettingsStore.getInitialState(), true));
afterEach(cleanup);

test.each(UNIT_CHOICES)("readout rounding is bounded and stable under %j", (preferences) => {
  let seed = 0x97531246;
  const random = () => { seed = (Math.imul(seed, 1664525) + 1013904223) >>> 0; return seed / 0x100000000; };
  for (const source of SOURCES) {
    for (let index = 0; index < 1500; index++) {
      const original = (random() - 0.5) * 10 ** (random() * 16 - 8);
      let value = original;
      const selected = measurementUnit(source, preferences);
      const bound = 0.5 * 10 ** -precisionForUnit(selected.unit) / selected.scale + Math.abs(original) * 5e-6;
      let previous: string | undefined;
      for (let cycle = 0; cycle < 20; cycle++) {
        const formatted = formatMeasurementValue(value, source, preferences);
        assertShortNumbers(formatted, selected.unit);
        if (previous !== undefined) expect(formatted).toBe(previous);
        previous = formatted;
        const suffix = cycle % 2 ? ` ${measurementUnit(source, preferences).unit}` : "";
        value = parseMeasurementInput(formatted + suffix, source, preferences)!;
        expect(Number.isFinite(value)).toBe(true);
        expect(Math.abs(value - original)).toBeLessThanOrEqual(bound + Math.abs(original) * 1e-14);
      }
    }
  }
});

test.each(UNIT_CHOICES)("edits, unit switches and untouched commits preserve canonical inputs under %j", (preferences) => {
  useSettingsStore.setState(preferences);
  for (const source of SOURCES) {
    const commit = vi.fn();
    const original = 1.2345678912345;
    const view = render(<NumberField value={original} onChange={commit} si={source} displayPrecision={2} ariaLabel="quantity" />);
    const input = screen.getByLabelText("quantity");
    fireEvent.focus(input);
    fireEvent.blur(input);
    expect(commit).not.toHaveBeenCalled();
    fireEvent.focus(input);
    fireEvent.change(input, { target: { value: "12.3456789 / 2" } });
    fireEvent.blur(input);
    expect(commit).toHaveBeenLastCalledWith(roundCommittedValue(parseMeasurementInput("12.3456789 / 2", source, preferences)!, source, preferences, 2));
    const canonical = commit.mock.lastCall![0];
    view.rerender(<NumberField value={canonical} onChange={commit} si={source} displayPrecision={2} ariaLabel="quantity" />);
    for (let cycle = 0; cycle < 12; cycle++) {
      act(() => useSettingsStore.setState({ units: cycle % 2 ? "in" : "m", angularUnit: cycle % 2 ? "rad" : "deg" }));
      fireEvent.focus(input); fireEvent.blur(input);
    }
    expect(commit).toHaveBeenCalledTimes(1);
    view.unmount();
    useSettingsStore.setState(preferences);
  }
});

test("length and optional inputs retain fine values and discard drafts when units change", () => {
  useSettingsStore.setState({ units: "in", angularUnit: "rad" });
  const length = vi.fn(), speed = vi.fn();
  const view = render(<><UnitLengthField valueM={0.00000123456789} unit="in" onChangeM={length} ariaLabel="length" />
    <OptionalNumberField value={0.00000123456789} si="m/s" onChange={speed} ariaLabel="speed" /></>);
  for (const name of ["length", "speed"]) { fireEvent.focus(screen.getByLabelText(name)); fireEvent.blur(screen.getByLabelText(name)); }
  expect(length).not.toHaveBeenCalled(); expect(speed).not.toHaveBeenCalled();
  fireEvent.change(screen.getByLabelText("speed"), { target: { value: "12" } });
  act(() => useSettingsStore.setState({ units: "m" }));
  fireEvent.blur(screen.getByLabelText("speed"));
  expect(speed).not.toHaveBeenCalled();
  view.unmount();
});

test("explicit suffixes enforce dimensions and reject invalid arithmetic", () => {
  const preferences: UnitPreferences = { units: "in", angularUnit: "rad" };
  expect(parseMeasurementInput("90 deg", "rad", preferences)).toBeCloseTo(Math.PI / 2, 14);
  expect(parseMeasurementInput("(2 + 3) ft/s", "m/s", preferences)).toBeCloseTo(1.524, 14);
  for (const text of ["1 m/s", "1 kg", "2 rad", "Infinity", "1e309", "1/0", "1.2.3", "1 2", "1 m junk"]) {
    expect(parseMeasurementInput(text, "m", preferences), text).toBeNull();
  }
});


test.each([...UNIT_PAIRS, ...ALL_UNIT_PAIRS])(
  "configuration inputs store canonical values and code remains stable under %j", (preferences) => {
  useSettingsStore.setState(preferences);
  const effective = preferences.robotUnits === "editor" ? preferences : preferences.robotUnits;
  const units = effective.units;
  const length = vi.fn(), speed = vi.fn();
  const view = render(<MeasurementScope value="robot"><LenField label="Length" value="0.6604 m" defaultUnit={units} onChange={length} />
    <UnitField label="Speed" value="4 m/s" unit="m/s" onChange={speed} /></MeasurementScope>);
  for (const label of ["Length", "Speed"]) {
    fireEvent.focus(screen.getByLabelText(label)); fireEvent.blur(screen.getByLabelText(label));
    fireEvent.change(screen.getByLabelText(label), { target: { value: "12.5" } });
    fireEvent.blur(screen.getByLabelText(label));
  }
  const canonical = units === "in" ? 0.318 : 12.5;
  expect(length).toHaveBeenLastCalledWith(`${canonical} m`);
  expect(speed.mock.lastCall![0]).toMatch(/ m\/s$/);
  expect(Number(speed.mock.lastCall![0].slice(0, -4))).toBe(quantize(12.5 * canonicalFactor("m/s", effective)));
  view.unmount();
  useRobotStore.setState({ config: structuredClone(DEFAULT_ROBOT) });
  const path: PathProject = { id: "units", name: "Units", createdAt: 0, updatedAt: 0, fieldLen: 16, fieldWid: 8,
    maxV: 2, maxA: 3, maxC: 4, maxOmega: 1, maxAlpha: 2, robotLimits: false,
    waypoints: [{ x: 2, y: 2, heading: { fixedRad: 0.4 } }, { x: 3, y: 3, heading: { fixedRad: 1.2 } }] };
  const poses = [{ id: "pose", name: "Pickup", kind: "waypoint" as const, createdAt: 0, updatedAt: 0, x: 3, y: 2, headingRad: 0.6 }];
  for (const language of ["java", "python", "cpp"] as const) {
    const code = () => [generatePathCode(path, language), robotConfigCode(DEFAULT_ROBOT, language), poseConstants(poses, language, "2026", { className: "FieldPoses" })];
    useSettingsStore.setState({ units: "m", angularUnit: "deg", massUnit: "kg", robotUnits: "editor" });
    const baseline = code();
    useSettingsStore.setState(preferences);
    expect(code()).toEqual(baseline);
  }
});

test.each(UNIT_CHOICES)("linear quantities select length and rate units independently under %j", (preferences) => {
  for (const [atom, factor] of [["m", 1], ["in", 0.0254], ["ft", 0.3048], ["cm", 0.01], ["mm", 0.001]] as const) {
    for (const suffix of ["", "/s", "/s²"]) {
      const shown = preferences.units === "in" ? suffix ? "ft" : "in" : "m";
      const selected = measurementUnit(atom + suffix, preferences);
      expect(selected.unit).toBe(shown + suffix);
      expect(selected.scale).toBeCloseTo(factor / (shown === "ft" ? 0.3048 : shown === "in" ? 0.0254 : 1), 12);
      for (const value of [-120.5, 0, 0.0012345, 12.3, 1e12]) {
        expect(parseMeasurementInput(`${value} ${atom}${suffix}`, "m" + suffix, preferences)).toBeCloseTo(value * factor, 2);
      }
    }
  }
});

test.each([...UNIT_CHOICES, ...ALL_UNIT_CHOICES])("arrow keys snap lengths and rates to round displayed values under %j", (preferences) => {
  useSettingsStore.setState(preferences);
  for (const source of ["m", "m/s", "m/s²"]) {
    const factor = canonicalFactor(source, preferences);
    const increment = source === "m" ? preferences.units === "in" ? 0.25 : 0.01 : selectedUnit(source, preferences).startsWith("ft") ? 1 : 0.01;
    const write = vi.fn();
    const view = render(<NumberField value={1.2345} si={source} onChange={write} ariaLabel="quantity" />);
    const input = view.getByLabelText("quantity");
    for (let index = -30; index <= 30; index++) {
      const base = index * 1.127;
      for (const [key, direction] of [["ArrowUp", 1], ["ArrowDown", -1]] as const) {
        fireEvent.change(input, { target: { value: String(base) } });
        fireEvent.keyDown(input, { key });
        const shown = write.mock.lastCall![0] / factor;
        expect(Math.abs(shown - Math.round(shown / increment) * increment) * factor).toBeLessThanOrEqual(0.0005 + 1e-10);
        expect((shown - base) * direction).toBeGreaterThan(0);
        expect(Math.abs(shown - base)).toBeLessThanOrEqual(increment + 0.0005 / factor + 1e-10);
      }
    }
    view.unmount();
  }
});

test("only structured quantities are formatted", () => {
  const preferences: UnitPreferences = { units: "m", angularUnit: "rad" };
  expect(formatQuantityText("Route colors 2, 3 and 4 in turn.", preferences)).toBe("Route colors 2, 3 and 4 in turn.");
  expect(formatQuantityText(quantityText`Speed ${measurement(2.54, "m/s")}; heading ${measurement(90, "deg")}.`, { ...preferences, units: "in" }))
    .toBe("Speed 8.33 ft/s; heading 1.571 rad.");
});

test.each(UNIT_CHOICES)("diagnostic lines preserve quantities and literal prose under %j", (preferences) => {
  const speed = measurement(2.54, "m/s"), angle = measurement(90, "deg");
  const source = quantityText`\nSpeed ${speed}.\n\nHeading ${angle}.\nVEX Grip V2 1.916 in 2025\n`;
  const lines = quantityTextLines(source);
  expect(lines.flat()).toContain(speed);
  expect(lines.flat()).toContain(angle);
  expect(lines.map((line) => formatQuantityText(line, preferences))).toEqual(formatQuantityText(source, preferences).split("\n"));
  expect(formatQuantityText(joinQuantityText(lines, "\n"), preferences)).toBe(formatQuantityText(source, preferences));
  expect(quantityTextLines("one\n\ntwo\n")).toEqual(["one", "", "two", ""]);
});


test.each(UNIT_CHOICES)("literal prose, coefficients and ratios survive formatting under %j", (preferences) => {
  const facts = "VEX Grip V2 1.916 in 2025; 6.12:1 reduction; route colors 2, 3 and 4 in turn.";
  expect(formatQuantityText(facts, preferences)).toBe(facts);
  expect(formatQuantityText(quantityText`${facts} Clearance ${measurement(0.1, "m")}.`, preferences)).toBe(
    `${facts} Clearance ${preferences.units === "in" ? "3.94 in" : "0.1 m"}.`);
});


test.each(SCOPED_UNIT_CHOICES)("tutorial expressions preserve multipliers and store the instructed result under %j", (settings) => {
  for (const scope of ["editor", "robot"] as const) {
    const preferences = scopedUnits(settings, scope);
    for (const unit of SOURCES) for (const value of [0.00000123456789, 2.54, 12345.6789012345]) for (const multiplier of [0.5, 2, 12]) {
      const step = typeQuantity(unit, "quantity", "Enter {value} in Value.", "#value",
        [measurement(value, unit), ` * ${multiplier}`], { unitsScope: scope });
      const shown = stepInUnits(step, settings);
      if (shown.action.kind !== "type") throw new Error("Expected a quantity expression");
      const expression = shown.action.value;
      expect(expression.split(" * ")[1]).toBe(String(multiplier));
      expect(shown.goal).toBe(`Enter ${expression} in Value.`);
      assertShortNumbers(expression, selectedUnit(unit, preferences));
      const canonical = evalNumeric(expression)! * canonicalFactor(unit, preferences);
      expect(roundCommittedValue(canonical, unit, preferences)).toBeCloseTo(shown.action.quantity!.value, 7);
    }
  }
});

test("arrow steps parse complete suffixed drafts and reject overflow", () => {
  useSettingsStore.setState({ units: "in", angularUnit: "rad" });
  const write = vi.fn();
  render(<NumberField value={1.27} onChange={write} si="m/s" ariaLabel="speed" />);
  const input = screen.getByLabelText("speed");
  fireEvent.change(input, { target: { value: "2.54 m/s" } });
  fireEvent.keyDown(input, { key: "ArrowUp" });
  expect(write).toHaveBeenLastCalledWith(2.743);
  write.mockClear();
  fireEvent.change(input, { target: { value: "1e308" } });
  fireEvent.keyDown(input, { key: "ArrowUp" });
  expect(write).not.toHaveBeenCalled();
});
