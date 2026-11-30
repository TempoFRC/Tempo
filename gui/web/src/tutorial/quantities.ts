import { displayPrecision, formatMeasurementValue, formatNumber, measurementUnit, parseMeasurementInput, roundCommittedValue, sameQuantity, SI_UNITS, type QuantityText, type TextQuantity, type UnitPreferences } from "../units/measurements";

export interface PracticeQuantity extends TextQuantity {
  tolerance: number;
  display: { unit: string; text: string; precision: number };
}

/** Typed targets use coarse steps in the displayed unit. */
export function practiceQuantity(value: number, source: string, preferences: UnitPreferences): PracticeQuantity {
  const selected = measurementUnit(source, preferences);
  const converted = value * selected.scale;
  const magnitude = Math.abs(converted);
  const step = selected.unit === "in" ? magnitude >= 100 ? 5 : magnitude >= 10 ? 1 : 0.5
    : /^(ft\/|kg$|lb$|°)/.test(selected.unit) ? 1
      : selected.unit === "m" && magnitude < 0.1 ? 0.01 : 0.1;
  const text = formatMeasurementValue(Math.round(converted / step) * step / selected.scale, source, preferences);
  return quantityFromText(text, source, preferences);
}

function quantityFromText(text: string, source: string, preferences: UnitPreferences): PracticeQuantity {
  const selected = measurementUnit(source, preferences);
  const value = roundCommittedValue(parseMeasurementInput(text, source, preferences)!, source, preferences);
  const displayed = formatMeasurementValue(value, source, preferences);
  const magnitude = Math.abs(Number(displayed));
  const precision = Math.min(displayPrecision(selected.unit), magnitude ? 5 - Math.floor(Math.log10(magnitude)) : 3);
  return { value: roundCommittedValue(value, source, preferences), unit: source,
    tolerance: 0.5 * 10 ** -precision / selected.scale,
    display: { unit: selected.unit, text: displayed, precision } };
}

/** Expression operands are rounded before the instructed result is calculated. */
export function practiceExpression(parts: Exclude<QuantityText, string>, source: string, preferences: UnitPreferences) {
  const value = parts.map((part) => typeof part === "string" ? part
    : formatMeasurementValue(practiceQuantity(part.value, part.unit, preferences).value, part.unit, preferences)).join("");
  return { value, quantity: quantityFromText(value, source, preferences) };
}

/** Both half-step boundaries are excluded, including floating-point representations of decimal ties. */
export function matchesPracticeQuantity(actual: TextQuantity | null | undefined,
  target: TextQuantity & Partial<Pick<PracticeQuantity, "display">>): boolean {
  if (!target.display) return sameQuantity(actual, target);
  if (!actual) return false;
  const from = measurementUnit(actual.unit, SI_UNITS), to = measurementUnit(target.display.unit, SI_UNITS);
  if (from.unit !== to.unit) return false;
  const value = actual.value * from.scale / to.scale;
  const center = Number(target.display.text);
  const halfStep = 0.5 * 10 ** -target.display.precision;
  const noise = Number.EPSILON * 8 * Math.max(1, Math.abs(value), Math.abs(center));
  return Math.abs(value - center) < halfStep - noise
    && formatNumber(value, target.display.precision) === target.display.text;
}
