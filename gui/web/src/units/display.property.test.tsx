import { useState } from "react";
import { act, cleanup, fireEvent, render } from "@testing-library/react";
import { afterEach, expect, test } from "vitest";
import { LenField, MassField, UnitField } from "../components/form/Controls";
import { NumberField } from "../components/form/NumberField";
import { UnitLengthField } from "../components/form/UnitLengthField";
import { OptionalNumberField } from "../features/paths/OptionalNumberField";
import { useSettingsStore } from "../features/settings/settingsStore";
import { SCOPED_UNIT_CHOICES } from "../test/quantityDrafts";
import { assertShortNumbers } from "../test/numberDisplay";
import { measurementUnit } from "./measurements";
import { scopedUnits } from "./preferences";
import { MeasurementScope } from "./useMeasurements";

afterEach(cleanup);

test.each(SCOPED_UNIT_CHOICES)("rounded input edits preserve full canonical storage in %j", (settings) => {
  useSettingsStore.setState(settings);
  let seed = 713;
  for (const scope of ["editor", "robot"] as const) for (const source of ["m", "m/s", "m/s²", "rad", "deg", "kg", "kg·m²", ""]) {
    const preferences = scopedUnits(settings, scope);
    const unit = measurementUnit(source, preferences).unit;
    seed = (Math.imul(seed, 1664525) + 1013904223) >>> 0;
    const original = (seed / 0x100000000 - 0.5) * 100;
    const stored = new Map<string, number | string>();
    function Fields() {
      const [values, setValues] = useState<Record<string, number | string>>({
        number: original, optional: original, unit: source ? `${original} ${source}` : String(original),
        length: `${original} m`, unitLength: original, mass: `${original} kg`,
      });
      const write = (name: string, value: number | string) => { stored.set(name, value); setValues((state) => ({ ...state, [name]: value })); };
      for (const [name, value] of Object.entries(values)) if (!stored.has(name)) stored.set(name, value);
      return <>
        <NumberField ariaLabel="number" si={source} value={Number(values.number)} onChange={(value) => write("number", value)} />
        <OptionalNumberField ariaLabel="optional" si={source} value={Number(values.optional)} onChange={(value) => write("optional", value!)} />
        <UnitField ariaLabel="unit" unit={source} value={String(values.unit)} onChange={(value) => write("unit", value)} />
        {source === "m" && <>
          <LenField ariaLabel="length" value={String(values.length)} defaultUnit={preferences.units} onChange={(value) => write("length", value)} />
          <UnitLengthField ariaLabel="unitLength" valueM={Number(values.unitLength)} unit={preferences.units} onChangeM={(value) => write("unitLength", value)} />
        </>}
        {source === "kg" && <MassField ariaLabel="mass" value={String(values.mass)} defaultUnit={preferences.massUnit} onChange={(value) => write("mass", value)} />}
      </>;
    }
    const view = render(<MeasurementScope value={scope}><Fields /></MeasurementScope>);
    for (const input of view.container.querySelectorAll("input")) {
      const key = input.getAttribute("aria-label")!;
      const before = stored.get(key);
      const shown = input.value;
      assertShortNumbers(shown, unit);
      for (let cycle = 0; cycle < 3; cycle++) {
        act(() => input.focus());
        expect(input.value).toBe(shown);
        fireEvent.change(input, { target: { value: "" } });
        fireEvent.change(input, { target: { value: ` ${shown} ` } });
        act(() => input.blur());
        expect(stored.get(key)).toBe(before);
        expect(input.value).toBe(shown);
      }
    }
    view.unmount();
  }
});
