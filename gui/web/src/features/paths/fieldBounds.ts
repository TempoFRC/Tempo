import { measurement, quantityText, type QuantityText } from "../../units/measurements";
// the field a route's coordinates must stay on, as every binding checks them
// when a route is authored (Composer.requireOnField): x within the pack's
// length and y within its width, measured from the corner its origin puts the
// field's minimum at ((0, 0) for `alwaysBlue`, (-L/2, -W/2) for
// `fieldCenter`), with one robot circumradius of slack past each edge. The
// circumradius is that of the outline robot code builds, chamfered or rounded
// corners cut in (robotOutline). A coordinate outside it throws on the robot,
// so the editor stops export on it.
import { usePackStore, selectActivePack } from "../packs/packStore";
import { useRobotStore } from "../robot/robotStore";
import { robotOutline } from "../robot/robotOutline";
import { FIELD } from "../../canvas/field/fieldRender";
import { fieldBounds, type FieldOrigin } from "../../canvas/view/transform";

export interface FieldBounds {
  lengthM: number;
  widthM: number;
  /** the circumradius of the robot's outline, meters; 0 while the exported config would not build one. */
  slackM: number;
  /** the pack's coordinate origin; a corner origin when absent. */
  origin?: FieldOrigin;
}

/** the active game pack's size, else `fallback` (a path's own), else the 2026 field, with the robot's circumradius. */
export function routeFieldBounds(fallback?: { fieldLen: number; fieldWid: number }): FieldBounds {
  const pack = selectActivePack(usePackStore.getState());
  const lengthM = pack?.fieldLen ?? fallback?.fieldLen ?? FIELD.L;
  const widthM = pack?.fieldWid ?? fallback?.fieldWid ?? FIELD.W;
  const slackM = robotOutline(useRobotStore.getState().config)?.circumradiusM ?? 0;
  return { lengthM, widthM, slackM, origin: pack?.origin ?? "alwaysBlue" };
}

/** the first axis of (x, y) that is off the field, with its value, or null for a point on it. */
export function offFieldAxis(x: number, y: number, bounds: FieldBounds): { axis: "x" | "y"; value: number } | null {
  const b = fieldBounds(bounds.lengthM, bounds.widthM, bounds.origin);
  const inside = (value: number, min: number, max: number) =>
    Number.isFinite(value) && value >= min - bounds.slackM && value <= max + bounds.slackM;
  if (!inside(x, b.minX, b.maxX)) return { axis: "x", value: x };
  if (!inside(y, b.minY, b.maxY)) return { axis: "y", value: y };
  return null;
}

const length = (value: number) => measurement(value, "m");

/** "is off the field (x = 20 m). ...": what follows the name of the point that is off. */
export function offFieldReason(off: { axis: "x" | "y"; value: number }, bounds: FieldBounds): QuantityText {
  return quantityText`is off the field (${off.axis} = ${Number.isFinite(off.value) ? length(off.value) : String(off.value)}). The field is ${length(bounds.lengthM)} x ${length(bounds.widthM)}${bounds.origin === "fieldCenter" ? ", centered on (0, 0)" : ""}, and the robot refuses a point more than ${length(bounds.slackM)}, one robot radius, past its edge.`;
}
