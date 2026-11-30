import { parseMeasurementInput, SI_UNITS } from "./measurements";
import { decimalLiteral, quantize, quantityPrecision } from "./precision";

const FOUR_PLACES = new Set([
  "fixedRad", "headingRad", "rad", "rotRad", "dirRad", "turnRateRadPerSec", "maxOmega", "maxAlpha",
  "maxAngVel", "maxAngAccel", "maxAngularVelocityRadS", "maxAngularAccelerationRadS2",
  "fraction", "at", "startT", "endT", "cof", "gearing", "followArg",
]);
const TEXT_UNITS: Readonly<Record<string, string>> = {
  x: "m", y: "m", length: "m", width: "m", wheel: "m", trackWidth: "m",
  front: "m", back: "m", left: "m", right: "m", radius: "m", chamfer: "m",
  mass: "kg", maxV: "m/s", driveSpeedAt12V: "m/s", slip: "A", supplyCurrentLimit: "A", gearing: "", cof: "", strafeEfficiency: "", mecanumMargin: "",
};

/** A wheel radius keeps a tenth of a millimeter: stock wheels such as 0.0508 m don't round to a whole millimeter. */
const TEXT_PLACES: Readonly<Record<string, number>> = { wheel: 4 };

/** Authored quantities are quantized before persistence; planner samples retain full precision. */
export function quantizeDocument<T>(value: T, key = "", committedText = true): T {
  // The compatibility allowance stores twice the physical crossing depth.
  if (typeof value === "number" && key === "allowanceM") return quantize(quantize(value / 2) * 2) as T;
  if (typeof value === "number") return quantize(value, FOUR_PLACES.has(key) ? 4 : 3) as T;
  if (typeof value === "string" && !committedText) return value;
  if (typeof value === "string" && Object.hasOwn(TEXT_UNITS, key)) {
    const unit = TEXT_UNITS[key];
    const parsed = parseMeasurementInput(value, unit, SI_UNITS);
    if (parsed === null) return value;
    const rounded = quantize(parsed, TEXT_PLACES[key] ?? quantityPrecision(unit));
    return (rounded === parsed ? value : `${decimalLiteral(rounded)}${unit ? ` ${unit}` : ""}`) as T;
  }
  // File-backed packs and survey attachments retain their authored precision.
  if (key === "packs") return value;
  if (value === null || typeof value !== "object") return value;
  if (Array.isArray(value)) {
    const next = value.map((entry) => quantizeDocument(entry, key, committedText));
    return (next.every((entry, i) => Object.is(entry, value[i])) ? value : next) as T;
  }
  let next: Record<string, unknown> | undefined;
  for (const [field, entry] of Object.entries(value)) {
    // External constants retain their resolved source values beside the quantized robot fields.
    if (field === "constantBindings") continue;
    // Gains, curve points and code kept from the team's file hold what was written.
    if (field === "tuning" || field === "keptCode" || field === "writtenCode") continue;
    const rounded = quantizeDocument(entry, field, committedText);
    if (!Object.is(rounded, entry)) { next ??= { ...value } as Record<string, unknown>; next[field] = rounded; }
  }
  return (next ?? value) as T;
}
