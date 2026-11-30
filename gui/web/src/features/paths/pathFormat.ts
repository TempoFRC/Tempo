// readouts the path screen repeats: a position in the user's unit, a leg's
// name. One place so the outline, inspector title and footer agree.
import type { LengthUnit } from "../../units/measurements";
import { formatMeasurement, formatMeasurementValue } from "../../units/measurements";

export function fmtXY(x: number, y: number, unit: LengthUnit): string {
  const preferences = { units: unit, angularUnit: "rad" as const };
  return `(${formatMeasurementValue(x, "m", preferences, unit === "in" ? 1 : 2, true)}, ${formatMeasurementValue(y, "m", preferences, unit === "in" ? 1 : 2, true)}) ${unit}`;
}

export function fmtLength(m: number, unit: LengthUnit): string {
  return formatMeasurement(m, "m", { units: unit, angularUnit: "rad" }, unit === "in" ? 1 : 2, true);
}

export function waypointLabel(index: number): string {
  return index === 0 ? "Start" : `Waypoint ${index}`;
}
