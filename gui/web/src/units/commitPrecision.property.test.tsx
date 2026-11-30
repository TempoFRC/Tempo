import { useState } from "react";
import { act, cleanup, fireEvent, render } from "@testing-library/react";
import { afterEach, expect, test } from "vitest";
import { LenField, MassField, UnitField } from "../components/form/Controls";
import { NumberField } from "../components/form/NumberField";
import { UnitLengthField } from "../components/form/UnitLengthField";
import { OptionalNumberField } from "../features/paths/OptionalNumberField";
import { useSettingsStore } from "../features/settings/settingsStore";
import { ALL_UNIT_PAIRS, UNIT_PAIRS, SCOPED_UNIT_CHOICES, canonicalFactor, selectedUnit } from "../test/quantityDrafts";
import { precisionForUnit } from "../test/numberDisplay";
import { formatMeasurementValue, measurementUnit, parseMeasurementInput, preserveDisplayedValue, roundCommittedValue, storedNumber, type UnitPreferences } from "./measurements";
import { scopedUnits } from "./preferences";
import { MeasurementScope } from "./useMeasurements";

const sources = ["m", "m/s", "m/s²", "rad", "kg", "kg·m²", "deg", "deg/s", ""];
const decimalFormats = [0, 1, 2, 3].map((maximumFractionDigits) => new Intl.NumberFormat("en-US", { useGrouping: false, maximumFractionDigits }));
function shown(value: number, source: string, preferences: UnitPreferences): string {
  const scale = measurementUnit(source, preferences).scale;
  const places = precisionForUnit(selectedUnit(source, preferences));
  // Decimal spelling removes conversion noise from the independent display oracle.
  const decimal = Number((value * scale).toPrecision(15));
  return String(Number(Number(decimalFormats[places].format(decimal)).toPrecision(6)));
}
function decimals(value: number): number {
  const [mantissa, exponent = "0"] = String(value).split("e");
  return Math.max(0, (mantissa.split(".")[1]?.length ?? 0) - Number(exponent));
}
function checkCommit(raw: number, stored: number, source: string, preferences: UnitPreferences) {
  const places = /^rad(?:\/|$)/.test(source) || source === "" ? 4 : 3;
  const step = 10 ** -places;
  expect(Math.abs(stored - raw)).toBeLessThanOrEqual(step / 2 + Number.EPSILON * Math.max(1, Math.abs(raw)));
  expect(decimals(stored)).toBeLessThanOrEqual(places);
  expect(roundCommittedValue(stored, source, preferences)).toBe(stored);
  expect(preserveDisplayedValue(stored, stored, source, preferences)).toBe(stored);
  expect(Number(storedNumber(stored))).toBe(stored);
  expect(JSON.parse(JSON.stringify(stored))).toBe(stored);
  const display = shown(stored, source, preferences);
  for (const suffix of ["", ` ${selectedUnit(source, preferences)}`]) {
    const parsed = parseMeasurementInput(display + suffix, source, preferences)!;
    expect(preserveDisplayedValue(parsed, stored, source, preferences)).toBe(stored);
  }
}

afterEach(cleanup);

test("unit conversion preserves decimal midpoints on both sides of zero", () => {
  for (const settings of ALL_UNIT_PAIRS) for (const scope of ["editor", "robot"] as const) {
    const preferences = scopedUnits(settings, scope);
    for (const source of sources) {
      const unit = selectedUnit(source, preferences);
      const places = precisionForUnit(unit);
      const [midpoint, expected] = places === 1 ? ["1.25", "1.3"] : places === 2 ? ["1.235", "1.24"] : ["1.2345", "1.235"];
      for (const sign of ["", "-"]) {
        const parsed = parseMeasurementInput(`${sign}${midpoint} ${unit}`, source, preferences)!;
        const stored = roundCommittedValue(parsed, source, preferences);
        expect(formatMeasurementValue(parsed, source, preferences)).toBe(sign + expected);
        checkCommit(parsed, stored, source, preferences);
        expect(preserveDisplayedValue(parsed, stored, source, preferences)).toBe(stored);
      }
    }
  }
});

test("every unit pair quantizes realistic, tiny and boundary inputs in SI", () => {
  let seed = 0x15ca11;
  const random = () => { seed = (Math.imul(seed, 1664525) + 1013904223) >>> 0; return seed / 0x100000000; };
  for (const settings of [...ALL_UNIT_PAIRS, ...UNIT_PAIRS]) for (const scope of ["editor", "robot"] as const) {
    const preferences = scopedUnits(settings, scope);
    for (const source of sources) {
      const unit = selectedUnit(source, preferences);
      const factor = source ? canonicalFactor(source, preferences) : 1;
      const boundary = Math.floor(random() * 100) + (0.5 - 1e-7) * 10 ** -precisionForUnit(unit);
      for (const value of [(random() - 0.5) * 400, random() * 0.004, random() * 1e-8, boundary]) {
        const raw = value * factor;
        const parsed = parseMeasurementInput(`${value} ${unit}`, source, preferences)!;
        expect(parsed).toBeCloseTo(raw, 9);
        checkCommit(parsed, roundCommittedValue(parsed, source, preferences), source, preferences);
      }
    }
    for (const [source, suffix, factor] of [
      ["m", "m", 1], ["m", "in", 0.0254], ["m", "ft", 0.3048], ["m", "cm", 0.01], ["m", "mm", 0.001],
      ["m/s", "ft/s", 0.3048], ["m/s²", "ft/s^2", 0.3048], ["rad", "deg", Math.PI / 180], ["rad", "rad", 1],
      ["kg", "lbs", 0.45359237], ["kg", "pounds", 0.45359237], ["kg", "grams", 0.001], ["kg", "ounces", 0.45359237 / 16],
      ["kg·m²", "lb*ft^2", 0.45359237 * 0.3048 ** 2], ["kg·m²", "lb*in^2", 0.45359237 * 0.0254 ** 2],
    ] as const) for (const value of [random() * 200, random() * 0.004]) {
      const parsed = parseMeasurementInput(`${value} ${suffix}`, source, preferences)!;
      expect(parsed).toBeCloseTo(value * factor, 9);
      checkCommit(parsed, roundCommittedValue(parsed, source, preferences), source, preferences);
    }
  }
}, 120000);

test.each([
  ["135 lbs", "kg", { units: "m", angularUnit: "rad", massUnit: "lb" }, 61.235],
  ["12 in", "m", { units: "in", angularUnit: "rad" }, 0.305],
  ["45 deg", "rad", { units: "m", angularUnit: "deg" }, 0.7854],
  ["12 ft/s", "m/s", { units: "in", angularUnit: "rad" }, 3.658],
  ["12 ft/s^2", "m/s²", { units: "in", angularUnit: "rad" }, 3.658],
  ["1 lb*ft^2", "kg·m²", { units: "m", angularUnit: "rad", inertiaUnit: "lb·ft²" }, 0.042],
  ["1 lb*in^2", "kg·m²", { units: "m", angularUnit: "rad", inertiaUnit: "lb·in²" }, 0],
  ["1.23456789 kg", "kg", { units: "m", angularUnit: "rad", massUnit: "kg" }, 1.235],
] as const)("commits %s in %s at canonical precision", (text, source, preferences, expected) => {
  const parsed = parseMeasurementInput(text, source, preferences)!;
  expect(parsed).not.toBeNull();
  const stored = roundCommittedValue(parsed, source, preferences);
  expect(stored).toBe(expected);
  checkCommit(parsed, stored, source, preferences);
});

test.each(SCOPED_UNIT_CHOICES)("all quantity controls commit and re-commit in %j", (settings) => {
  useSettingsStore.setState(settings);
  for (const scope of ["editor", "robot"] as const) for (const source of sources) {
    const preferences = scopedUnits(settings, scope);
    const values = new Map<string, number>();
    const raw = source === "kg" ? "135.123456789 lbs" : `12.3456789123 ${selectedUnit(source, preferences)}`;
    const parsed = parseMeasurementInput(raw, source, preferences)!;
    const expected = roundCommittedValue(parsed, source, preferences);
    function Fields() {
      const [state, set] = useState<Record<string, number | null>>({ number: 0, optional: null, unit: 0, length: 0, unitLength: 0, mass: 0 });
      const write = (key: string, value: number) => { values.set(key, value); set((current) => ({ ...current, [key]: value })); };
      const text = (key: string, value: string) => write(key, parseMeasurementInput(value, source, { units: "m", angularUnit: "rad", massUnit: "kg" })!);
      return <>
        <NumberField ariaLabel="number" si={source} value={state.number!} onChange={(value) => write("number", value)} />
        <OptionalNumberField ariaLabel="optional" si={source} value={state.optional} onChange={(value) => write("optional", value!)} />
        <UnitField ariaLabel="unit" unit={source} value={values.has("unit") ? `${state.unit} ${source}` : ""} onChange={(value) => text("unit", value)} />
        {source === "m" && <>
          <LenField ariaLabel="length" value={`${state.length} m`} defaultUnit={preferences.units} onChange={(value) => text("length", value)} />
          <UnitLengthField ariaLabel="unitLength" valueM={state.unitLength!} unit={preferences.units} onChangeM={(value) => write("unitLength", value)} />
        </>}
        {source === "kg" && <MassField ariaLabel="mass" value={`${state.mass} kg`} defaultUnit={preferences.massUnit} onChange={(value) => text("mass", value)} />}
      </>;
    }
    const view = render(<MeasurementScope value={scope}><Fields /></MeasurementScope>);
    for (const input of view.container.querySelectorAll("input")) {
      const name = input.getAttribute("aria-label")!;
      act(() => input.focus());
      fireEvent.change(input, { target: { value: raw } });
      act(() => input.blur());
      expect(values.get(name), `${name}: ${raw}`).toBe(expected);
      const display = formatMeasurementValue(expected, source, preferences);
      expect(input.value).toBe(display);
      for (let cycle = 0; cycle < 3; cycle++) {
        act(() => input.focus());
        fireEvent.change(input, { target: { value: "" } });
        fireEvent.change(input, { target: { value: ` ${display} ` } });
        act(() => input.blur());
        expect(values.get(name)).toBe(expected);
        expect(input.value).toBe(display);
      }
    }
    view.unmount();
  }
}, 30000);
