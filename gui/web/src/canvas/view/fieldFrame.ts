// where a pack's field sits in its own coordinates. The origin fixes the
// bounds (transform.ts fieldBounds); the alliance tags on the pack's shapes
// fix which end of x belongs to blue. A `fieldCenter` pack fixes no axis
// direction, so blue can sit at +x as well as at -x.
import { shapeBounds } from "../../features/packs/geometry";
import type { PackShape } from "../../features/packs/packStore";
import { fieldBounds, type FieldOrigin } from "./transform";

/** the end of the x axis the blue alliance's half of the field is on. */
export type BlueEnd = "low" | "high";

export interface FieldFrameSource {
  fieldLen: number;
  fieldWid: number;
  origin?: FieldOrigin;
  fieldCenter?: readonly [number, number];
  shapes?: readonly PackShape[];
}

// a pack's shapes array is replaced, never mutated, so it keys the answer.
const blueEndCache = new WeakMap<readonly PackShape[], { px: number; end: BlueEnd | null }>();

/** the middle of the field rectangle: (L/2, W/2) from a corner origin, (0, 0) from a center origin. */
export function fieldMidpoint(fieldLen: number, fieldWid: number, origin: FieldOrigin = "alwaysBlue"): [number, number] {
  const b = fieldBounds(fieldLen, fieldWid, origin);
  return [(b.minX + b.maxX) / 2, (b.minY + b.maxY) / 2];
}

/** the pack's flip pivot: its declared field center, else the middle of its field. */
export function fieldPivot(pack: FieldFrameSource): [number, number] {
  return pack.fieldCenter ? [pack.fieldCenter[0], pack.fieldCenter[1]] : fieldMidpoint(pack.fieldLen, pack.fieldWid, pack.origin);
}

/**
 * the end of x blue's half of the field is on. An `alwaysBlue` origin puts the
 * blue wall at low x by definition. A `fieldCenter` origin fixes no axis
 * direction, so the pack's alliance tags decide it: each blue shape off the
 * pivot votes for its own side and each red shape for the other side. A tie,
 * or a pack with no tagged shape off the pivot, puts blue at low x.
 */
export function blueEnd(pack?: FieldFrameSource | null): BlueEnd {
  return pack?.origin === "fieldCenter" ? taggedBlueEnd(pack) ?? "low" : "low";
}

/** the end of x a pack's alliance tags put blue on; null when they don't say. */
export function taggedBlueEnd(pack: FieldFrameSource): BlueEnd | null {
  if (!pack.shapes?.length) return null;
  const [px] = fieldPivot(pack);
  const hit = blueEndCache.get(pack.shapes);
  if (hit && hit.px === px) return hit.end;
  let side = 0;
  for (const shape of pack.shapes) {
    const vote = shape.alliance === "blue" ? 1 : shape.alliance === "red" ? -1 : 0;
    if (vote === 0) continue;
    const b = shapeBounds(shape.geom);
    if (!b) continue;
    const offset = (b.min[0] + b.max[0]) / 2 - px;
    if (Math.abs(offset) > 1e-9) side += vote * Math.sign(offset);
  }
  const end = side > 0 ? "high" : side < 0 ? "low" : null;
  blueEndCache.set(pack.shapes, { px, end });
  return end;
}

/** the origin and the blue end a field view needs from a pack; the corner frame without one. */
export function fieldFrame(pack?: FieldFrameSource | null): { origin: FieldOrigin; blueEnd: BlueEnd } {
  return { origin: pack?.origin ?? "alwaysBlue", blueEnd: blueEnd(pack) };
}
