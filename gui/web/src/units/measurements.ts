import { decimalLiteral, quantize, quantityPrecision } from "./precision";
import { evalNumeric } from "./evalNumeric";

export interface UnitPreferences {
  units: LengthUnit;
  angularUnit: "deg" | "rad";
  massUnit?: MassUnit;
  speedUnit?: "ft/s" | "m/s";
  accelerationUnit?: "ft/s²" | "m/s²";
  inertiaUnit?: InertiaUnit;
}
export type InertiaUnit = "kg·m²" | "lb·ft²" | "lb·in²";
export const SI_UNITS: UnitPreferences = { units: "m", angularUnit: "rad", massUnit: "kg" };

const ATOMS: Record<string, { dimension: string; factor: number }> = {
  m: { dimension: "length", factor: 1 }, in: { dimension: "length", factor: 0.0254 },
  ft: { dimension: "length", factor: 0.3048 }, cm: { dimension: "length", factor: 0.01 }, mm: { dimension: "length", factor: 0.001 },
  rad: { dimension: "angle", factor: 1 }, deg: { dimension: "angle", factor: Math.PI / 180 }, "°": { dimension: "angle", factor: Math.PI / 180 },
  g: { dimension: "mass", factor: 0.001 }, oz: { dimension: "mass", factor: 0.45359237 / 16 },
  kg: { dimension: "mass", factor: 1 }, lb: { dimension: "mass", factor: 0.45359237 },
};

/** Accepted mass spellings share conversion and display precision. */
export function normalizeUnit(unit: string): string {
  return unit.replace(/\b(kg|kgs|kilograms?|g|grams?|lb|lbs|pounds?|oz|ounces?)\b/gi, (atom) => {
    if (/^(lb|lbs|pounds?)$/i.test(atom)) return "lb";
    if (/^(oz|ounces?)$/i.test(atom)) return "oz";
    return /^(g|grams?)$/i.test(atom) ? "g" : "kg";
  });
}

/** Converts a quantity's unit, including powers and rates, without changing its stored unit. */
export function measurementUnit(source: string, preferences: UnitPreferences): { unit: string; scale: number } {
  source = normalizeUnit(source);
  const inertia = /^(kg|lb)[·*](m|in|ft|cm|mm)²$/.exec(source);
  const reversedInertia = /^(m|in|ft|cm|mm)²[·*](kg|lb)$/.exec(source);
  if (preferences.inertiaUnit && (inertia || reversedInertia)) {
    const mass = inertia?.[1] ?? reversedInertia![2];
    const length = inertia?.[2] ?? reversedInertia![1];
    const [targetMass, targetLength] = preferences.inertiaUnit.split("·");
    const factor = ATOMS[mass].factor * ATOMS[length].factor ** 2;
    const targetFactor = ATOMS[targetMass].factor * ATOMS[targetLength.slice(0, -1)].factor ** 2;
    return { unit: preferences.inertiaUnit, scale: factor / targetFactor };
  }
  let scale = 1;
  const rate = /^(m|in|ft|cm|mm)\/s(²)?$/.exec(source);
  const selectedRate = rate?.[2] ? preferences.accelerationUnit : preferences.speedUnit;
  const lengthUnit = rate ? selectedRate?.startsWith("ft") ? "ft" : selectedRate ? "m"
    : preferences.units === "in" ? "ft" : "m" : preferences.units;
  const parts = source.split("/").map((part, index) => part.replace(/(^|[·*])(m|in|ft|cm|mm|rad|deg|°|kg|lb|g|oz)([²³]?)(?=$|[·*])/g,
    (_match, separator: string, atom: string, power: string) => {
      const target = ATOMS[atom].dimension === "length" ? lengthUnit
        : ATOMS[atom].dimension === "angle" ? preferences.angularUnit === "deg" ? "°" : "rad"
          : preferences.massUnit ?? "kg";
      const exponent = (power === "²" ? 2 : power === "³" ? 3 : 1) * (index === 0 ? 1 : -1);
      scale *= (ATOMS[atom].factor / ATOMS[target].factor) ** exponent;
      return separator + target + power;
    }));
  return { unit: parts.join("/"), scale };
}

/** Display precision belongs to the selected unit, independent of storage precision. */
export function displayPrecision(unit: string): number {
  unit = normalizeUnit(unit);
  if (/[·*]/.test(unit)) return 3;
  if (/^(°|deg)(\/|$)/.test(unit)) return 1;
  if (/^rad(\/|$)/.test(unit)) return 3;
  if (/^(in|ft|kg|lb|g|oz)$/.test(unit) || /^(m|ft|in)\/s/.test(unit)) return 2;
  return 3;
}

/** Readouts use at most six significant digits and never expose negative zero. */
export function formatNumber(value: number, precision = 3, significant = 6): string {
  if (!Number.isFinite(value)) return "—";
  const factor = 10 ** Math.max(0, precision);
  const scaled = Math.abs(value) * factor;
  // Unit conversion can land one floating-point step below a decimal midpoint.
  const rounded = Number.isFinite(scaled)
    ? Math.sign(value) * Math.round(scaled + Number.EPSILON * scaled) / factor : value;
  return String(Number(rounded.toPrecision(Math.min(6, Math.max(1, significant)))));
}

export function formatMeasurementValue(value: number, source: string, preferences: UnitPreferences, precision?: number, _padded = false): string {
  const selected = measurementUnit(source, preferences);
  return formatNumber(value * selected.scale, Math.min(precision ?? displayPrecision(selected.unit), displayPrecision(selected.unit)));
}

export function formatMeasurement(value: number, source: string, preferences: UnitPreferences, precision?: number, padded = false): string {
  const unit = measurementUnit(source, preferences).unit;
  return `${formatMeasurementValue(value, source, preferences, precision, padded)}${unit === "°" ? "" : " "}${unit}`;
}

/** Committed values use SI precision independently of the selected display units. */
export function roundCommittedValue(value: number, source: string, _preferences: UnitPreferences, _precision?: number): number {
  return quantize(value, quantityPrecision(source));
}

export const storedNumber = decimalLiteral;

export interface TextQuantity {
  value: number;
  unit: string;
  precision?: number;
  significant?: number;
  suffix?: boolean;
  /** decimal places to show in the selected unit, for a value stored finer than that unit's display steps. */
  places?: number;
}
/** Compares matching dimensions with a tolerance in the target's unit. */
export function sameQuantity(a: TextQuantity | null | undefined, b: TextQuantity, tolerance = 0): boolean {
  if (!a) return false;
  const from = measurementUnit(a.unit, SI_UNITS), to = measurementUnit(b.unit, SI_UNITS);
  const left = a.value * from.scale, right = b.value * to.scale;
  return from.unit === to.unit && Number.isFinite(left) && Number.isFinite(right)
    && Math.abs(left - right) <= tolerance * to.scale + Number.EPSILON * 8 * Math.max(1, Math.abs(left), Math.abs(right));
}

/** Unchanged display edits preserve storage; changed quantities use commit precision. */
export function preserveDisplayedValue(parsed: number, stored: number, source: string, preferences: UnitPreferences, precision?: number): number {
  if (sameQuantity({ value: parsed, unit: source }, { value: stored, unit: source })) return stored;
  const displayed = parseMeasurementInput(formatMeasurementValue(stored, source, preferences, precision), source, preferences);
  return displayed !== null && sameQuantity({ value: parsed, unit: source }, { value: displayed, unit: source })
    ? stored : roundCommittedValue(parsed, source, preferences, precision);
}

export type QuantityText = string | readonly (string | TextQuantity)[];
export const measurement = (value: number, unit: string, precision = 3): TextQuantity => ({ value, unit, precision });

/** Only explicit quantity nodes change with display units. Literal text is preserved. */
export function quantityText(strings: TemplateStringsArray, ...values: (QuantityText | TextQuantity | number)[]): QuantityText {
  return strings.flatMap((part, index) => {
    const value = values[index];
    return [part, ...(value === undefined ? [] : Array.isArray(value) ? value : [typeof value === "number" ? formatNumber(value) : value])];
  }) as (string | TextQuantity)[];
}

export function joinQuantityText(parts: readonly QuantityText[], separator: string): QuantityText {
  if (parts.every((part) => typeof part === "string")) return parts.join(separator);
  return parts.flatMap((part, index) => [...(index ? [separator] : []), ...(typeof part === "string" ? [part] : part)]);
}

/** Line breaks separate diagnostics without formatting their quantities. */
export function quantityTextLines(text: QuantityText): QuantityText[] {
  if (typeof text === "string") return text.split("\n");
  const lines: (string | TextQuantity)[][] = [[]];
  for (const part of text) {
    if (typeof part !== "string") { lines[lines.length - 1].push(part); continue; }
    for (const [index, line] of part.split("\n").entries()) {
      if (index > 0) lines.push([]);
      lines[lines.length - 1].push(line);
    }
  }
  return lines;
}

/** Error boundaries retain quantity nodes until a view selects display units. */
export class QuantityError extends Error {
  constructor(readonly detail: QuantityText, summary = "Invalid document.") {
    super(typeof detail === "string" ? detail : summary);
    this.name = "QuantityError";
  }
}

export function errorText(error: unknown): QuantityText {
  return error instanceof QuantityError ? error.detail : error instanceof Error ? error.message : String(error);
}

export function formatQuantityText(text: QuantityText, preferences: UnitPreferences): string {
  if (typeof text === "string") return text;
  return text.map((part) => {
    if (typeof part === "string") return part;
    const selected = measurementUnit(part.unit, preferences);
    const value = part.places !== undefined ? formatNumber(part.value * selected.scale, part.places) : part.significant
      ? formatNumber(part.value * selected.scale, Math.min(part.precision ?? displayPrecision(selected.unit), displayPrecision(selected.unit)), part.significant)
      : formatMeasurementValue(part.value, part.unit, preferences, part.precision);
    return part.suffix === false ? value : `${value}${selected.unit === "°" ? "" : " "}${selected.unit}`;
  }).join("");
}

/** Bare expressions use the selected unit; explicit suffixes must have the same dimension. */
export function parseMeasurementInput(text: string, source: string, preferences: UnitPreferences): number | null {
  const selected = measurementUnit(source, preferences);
  const normalized = normalizeUnit(text.trim()).replace(/["″]$/, " in").replace(/\bdegrees?$/i, "deg").replace(/\bradians?$/i, "rad");
  const suffix = normalized.match(/\s*((?:m|in|ft|cm|mm|rad|deg|°|kg|lb|g|oz|s|N|A|V)(?:[²³]|\^?[23])?(?:[·*/](?:m|in|ft|cm|mm|rad|deg|°|kg|lb|g|oz|s|N|A|V)(?:[²³]|\^?[23])?)*)$/i);
  let scale = selected.scale;
  let expression = normalized;
  if (suffix) {
    const entered = suffix[1].replace(/cm|mm|ft|in|deg|rad|kg|lb|oz|g|m|s/gi, (atom) => atom.toLowerCase()).replace(/\^?2/g, "²").replace(/\^?3/g, "³").replace(/\*/g, "·");
    const converted = measurementUnit(entered, preferences);
    if (converted.unit !== selected.unit) return null;
    scale /= converted.scale;
    expression = normalized.slice(0, suffix.index);
  }
  const value = evalNumeric(expression);
  const result = value === null ? NaN : value / scale;
  return Number.isFinite(result) ? result : null;
}

export function nudgeAmount(unit: LengthUnit, coarse = false): number {
  return unit === "in" ? inchesToMeters(coarse ? 1 : 0.25) : coarse ? 0.25 : 0.05;
}

/**
 * a nudge of `step` meters (nudgeAmount, signed) from a coordinate stored at
 * `value`: the exact place it aims at, and the move to make. Coordinates are
 * stored to the millimetre, which an inch step is not a multiple of (a quarter
 * inch is 6.35 mm). `last` is the exact place the previous nudge of this
 * coordinate aimed at: while the stored value is still that place rounded,
 * the nudge goes on from it, so a run of nudges drops no rounding while every
 * nudge moves a full step.
 */
export function nudgeTarget(value: number, step: number, last?: number): { exact: number; delta: number } {
  const from = last !== undefined && quantize(last) === value ? last : value;
  return { exact: from + step, delta: step === 0 ? 0 : from === value ? step : from + step - value };
}

export function angleStep(preferences: UnitPreferences, coarse = false): number {
  return preferences.angularUnit === "rad" ? coarse ? 0.25 : 0.01 : coarse ? 15 : 1;
}

export function parseLen(s: string): number {
  return parseLengthInput(s, "m") ?? 0;
}

/** mass in kilograms; unitless values use kg. Unrecognized input returns zero. */
export function parseMass(s: string): number {
  return parseMassInput(s) ?? 0;
}

export type MassUnit = "kg" | "lb";
export const KILOGRAMS_PER_POUND = 0.45359237;

/** Returns kilograms, or null for an invalid mass. Explicit suffixes override the active unit. */
export function parseMassInput(s: string, activeUnit: MassUnit = "kg"): number | null {
  const match = String(s).trim().match(/^([+-]?(?:\d+\.?\d*|\.\d+)(?:e[+-]?\d+)?)\s*(kg|kgs|kilograms?|g|grams?|lb|lbs|pounds?|oz|ounces?)?$/i);
  if (!match) return null;
  const unit = (match[2] ?? activeUnit).toLowerCase();
  const factor = /^(lb|lbs|pounds?)$/.test(unit) ? KILOGRAMS_PER_POUND
    : /^(oz|ounces?)$/.test(unit) ? KILOGRAMS_PER_POUND / 16
      : /^(g|grams?)$/.test(unit) ? 0.001 : 1;
  const kg = Number(match[1]) * factor;
  return Number.isFinite(kg) ? kg : null;
}

// length editing (meters stored, meters-or-inches displayed)

export type LengthUnit = "m" | "in";
export const METERS_PER_INCH = 0.0254;
export function inchesToMeters(v: number): number { return v * METERS_PER_INCH; }
export function metersToInches(m: number): number { return m / METERS_PER_INCH; }

/** Editable lengths share the readout precision; storage retains the original value. */
export function formatLengthValue(meters: number, unit: LengthUnit): string {
  return formatMeasurementValue(meters, "m", { units: unit, angularUnit: "rad" });
}

export function formatLengthReadout(meters: number, unit: LengthUnit): string {
  return formatLengthValue(meters, unit);
}

/**
 * parse a user-typed length. A bare number is read in `activeUnit`; an explicit
 * suffix ("62.5 in", 62.5", "1.5875 m", "3 ft", "40 cm", "500 mm") always wins.
 * returns meters, or null when the text is not a length.
 */
export function parseLengthInput(text: string, activeUnit: LengthUnit): number | null {
  return parseMeasurementInput(text, "m", { units: activeUnit, angularUnit: "rad" });
}
export function fmtLen(m: number, units: LengthUnit): string { return `${formatLengthReadout(m, units)} ${units}`; }
