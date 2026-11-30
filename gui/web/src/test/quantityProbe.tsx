import { useId, type ComponentType, type ReactNode } from "react";
import { fireEvent } from "@testing-library/react";
import { expect } from "vitest";
import { SI_UNITS, roundCommittedValue, parseMeasurementInput, type UnitPreferences } from "../units/measurements";
import { quantize } from "../units/precision";
import { canonicalFactor, randomDrafts, selectedUnit } from "./quantityDrafts";
import { assertShortNumbers } from "./numberDisplay";

type Kind = "number" | "optional" | "length" | "mass" | "unit" | "unitLength";
interface Field {
  source: string;
  serialized: boolean;
  optional: boolean;
  initial: number | null;
  min?: number;
  precision?: number;
  places?: number;
}
const fields = new Map<string, Field>();
const covered = new Set<string>();
const examples = new Map<string, { source: string; places?: number; render: (value: number, preferences: UnitPreferences) => ReactNode }>();
let pending: { id: string; writes: unknown[] } | null = null;

/** Records the canonical storage boundary of each real control rendered by a screen. */
export function probeQuantity<P extends object>(Component: ComponentType<P>, props: P, kind: Kind) {
  const id = useId();
  const field = props as { value?: number | string | null; valueM?: number; si?: string; unit?: string; ariaLabel?: string; label?: unknown;
    min?: number; minM?: number; displayPrecision?: number; readOnly?: boolean; onChange?: (value: unknown) => void; onChangeM?: (value: unknown) => void;
    onUnset?: () => void; places?: number };
  const source = kind === "length" || kind === "unitLength" ? "m" : kind === "mass" ? "kg"
    : kind === "unit" ? field.unit! : field.si ?? "";
  const physical = /^(m|rad|deg|kg)(?:$|[/·])/.test(source) && !field.readOnly;
  const value = kind === "unitLength" ? field.valueM! : field.value;
  const serialized = kind === "unit" || kind === "length" || kind === "mass";
  if (physical) fields.set(id, { source, serialized, optional: kind === "optional", min: field.min ?? field.minM, precision: field.displayPrecision, places: field.places,
    initial: typeof value === "string" ? parseMeasurementInput(value, source, SI_UNITS) : value ?? null });
  const key = kind === "unitLength" ? "onChangeM" : "onChange";
  const name = `${kind}/${source}/${field.ariaLabel ?? (typeof field.label === "string" ? field.label : "value")}`;
  if (!examples.has(name)) examples.set(name, { source, places: field.places, render: (value, preferences) => <Component {...props} {...{
    [kind === "unitLength" ? "valueM" : "value"]: serialized ? `${value} ${source}` : value,
    [key]: () => {}, ...(kind === "unitLength" ? { unit: preferences.units } : {}),
    ...(kind === "length" ? { defaultUnit: preferences.units } : {}),
    ...(kind === "mass" ? { defaultUnit: preferences.massUnit, onUnit: () => {} } : {}),
  }} /> });
  const write = (value: unknown) => {
    if (pending?.id === id) pending.writes.push(value);
    else field[key]?.(value);
  };
  // a control with an unset state (NumberField's onUnset) takes a blank entry as that state, not a
  // number; while a draft is replayed it writes nothing, so the control stays rendered for the next draft.
  const unset = field.onUnset && (() => { if (pending?.id !== id) field.onUnset?.(); });
  return <span data-quantity-probe={physical ? id : undefined}><Component {...props} {...{ [key]: write, ...(unset ? { onUnset: unset } : {}) }} /></span>;
}

export function fuzzRenderedQuantities(preferences: UnitPreferences, context: string) {
  for (const wrapper of document.querySelectorAll<HTMLElement>("[data-quantity-probe]")) {
    const input = wrapper.querySelector("input");
    if (!input || input.disabled || input.readOnly) continue;
    const id = wrapper.dataset.quantityProbe!;
    const field = fields.get(id)!;
    const name = `${context}: ${input.getAttribute("aria-label") ?? input.id} (${field.source})`;
    covered.add(name);
    const drafts = [...randomDrafts(covered.size, 8),
      { text: `100. ${selectedUnit(field.source, preferences)}`, value: 100 },
      { text: `100. ${field.source}`, value: 100 / canonicalFactor(field.source, preferences) },
      { text: "100. wrong/s", value: null }];
    for (const draft of drafts) {
      const probe = { id, writes: [] as unknown[] };
      pending = probe;
      try {
        fireEvent.focus(input);
        fireEvent.change(input, { target: { value: draft.text } });
        if (draft.value === null) expect(probe.writes, `${name}: ${draft.text} during edit`).toEqual([]);
        fireEvent.blur(input);
        const typed = draft.value === null ? null : draft.value * canonicalFactor(field.source, preferences);
        let expected = typed === null ? null : field.places !== undefined ? quantize(typed, field.places) : roundCommittedValue(typed, field.source, preferences, field.precision);
        const cleared = field.optional && draft.text.trim() === "";
        if (expected === null && !cleared) {
          expect(probe.writes, `${name}: ${draft.text}`).toEqual([]);
          continue;
        }
        if (expected !== null && field.min !== undefined) expected = Math.max(field.min, expected);
        if (expected !== field.initial) expect(probe.writes.length, `${name}: ${draft.text}`).toBeGreaterThan(0);
        for (const stored of probe.writes) {
          let canonical = stored;
          if (field.serialized) {
            expect(typeof stored, name).toBe("string");
            expect((stored as string).endsWith(` ${field.source}`), name).toBe(true);
            canonical = Number((stored as string).slice(0, -field.source.length - 1));
          }
          if (cleared) expect(canonical, name).toBeNull();
          else {
            expect(typeof canonical, name).toBe("number");
            expect(Number.isFinite(canonical), name).toBe(true);
            expect(canonical, `${name}: ${draft.text}`).toBeCloseTo(expected!, 8);
          }
        }
      } finally { pending = null; }
    }
  }
  fields.clear();
}

export const quantityCoverage = () => [...covered];

/** Replays every discovered inspector and form control with generated canonical values. */
export function quantityExamples(preferences: UnitPreferences, seed: number): ReactNode {
  return [...examples].map(([name, example]) => {
    seed = (Math.imul(seed, 1664525) + 1013904223) >>> 0;
    const value = (seed / 0x100000000 - 0.5) * 10 ** (seed % 5);
    return <span key={name} data-display-example={name} data-display-unit={selectedUnit(example.source, preferences)} data-display-places={example.places}>
      {example.render(value, preferences)}
    </span>;
  });
}

export function auditQuantityExamples(container: HTMLElement): void {
  for (const wrapper of container.querySelectorAll<HTMLElement>("[data-display-example]")) {
    for (const input of wrapper.querySelectorAll("input")) {
      const places = wrapper.dataset.displayPlaces ? Number(wrapper.dataset.displayPlaces) : undefined;
      assertShortNumbers(input.value, wrapper.dataset.displayUnit, wrapper.dataset.displayExample, places);
      assertShortNumbers(input.placeholder, wrapper.dataset.displayUnit, wrapper.dataset.displayExample, places);
    }
  }
}
