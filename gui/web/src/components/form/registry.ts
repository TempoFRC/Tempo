import type { QuantityText } from "../../units/measurements";
// bindings: what a schema `key` reads and writes. The schema decides
// arrangement; a binding owns the value, so no arrangement can point at
// something that does not exist or render a control the value cannot hold.

import type { ControlKind } from "./Schema";

/** the value behind a field. Decides which controls are offerable. */
export type ValueType = "text" | "length" | "mass" | "number" | "bool" | "enum";

const ALLOWED: Record<ValueType, ControlKind[]> = {
  text: ["text"],
  length: ["length"],
  mass: ["mass"],
  number: ["number"],
  bool: ["toggle", "segmented"],
  enum: ["select", "segmented"],
};

/** controls compatible with this value type. */
export function allowedControls(type: ValueType): ControlKind[] {
  return ALLOWED[type];
}

export function defaultControl(type: ValueType): ControlKind {
  return ALLOWED[type][0];
}

/** A typed planner limit as a number, or null when no plan can be made from it.
 *  A zero or negative velocity makes the core emit a 1650 s trajectory with no
 *  diagnostic, so it is refused here and the field keeps the number it had. */
export function positiveNumber(raw: string): number | null {
  const n = Number(raw);
  return raw.trim() !== "" && Number.isFinite(n) && n > 0 ? n : null;
}

export interface Option {
  value: string;
  label: string;
}

/** one bound value. `Ctx` is whatever the page needs to read and write (for the
 *  robot page: the config plus its setters). */
export interface Binding<Ctx> {
  key: string;
  label: string;
  type: ValueType;
  hint?: string;
  /** accessible name when it differs from the visible label. */
  aria?: string;
  /** data-driven visibility: a track width is meaningless on swerve. */
  when?: (ctx: Ctx) => boolean;
  read: (ctx: Ctx) => string;
  write: (ctx: Ctx, value: string) => void;
  /** enum only. */
  options?: (ctx: Ctx) => Option[];
  /** right-aligned readout under the control (e.g. the metre equivalent). */
  si?: (ctx: Ctx) => QuantityText;
  /** length/number: step for the numeric control. */
  step?: number;
  displayPrecision?: number;
  /** length: the decimal places, in meters, the value is stored to where they differ from a millimeter. */
  places?: number;
  /** text values that carry a fixed unit suffix, e.g. "kg". */
  unit?: string;
  /** true when the current value is invalid, such as an empty required name
   *  or duplicate ID. The control draws itself in the error colour. */
  invalid?: (ctx: Ctx) => boolean;
  /** true when code outside the form owns the value: the field shows that in place of its control. */
  held?: (ctx: Ctx) => boolean;
}

export type Registry<Ctx> = Map<string, Binding<Ctx>>;

export function buildRegistry<Ctx>(bindings: Binding<Ctx>[]): Registry<Ctx> {
  const map: Registry<Ctx> = new Map();
  for (const b of bindings) map.set(b.key, b);
  return map;
}

/** compatible controls for this key, or [] when the key is unknown. */
export function controlsFor<Ctx>(registry: Registry<Ctx>, key: string): ControlKind[] {
  const b = registry.get(key);
  return b ? allowedControls(b.type) : [];
}
