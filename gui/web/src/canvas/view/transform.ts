export interface FieldTransform {
  fieldToPx(fx: number, fy: number): [number, number];
  pxToField(px: number, py: number): [number, number];
  scale: number;
  minX: number;
  maxX: number;
  minY: number;
  maxY: number;
}

export type FieldOrigin = "alwaysBlue" | "fieldCenter";

export function fieldBounds(fieldLen: number, fieldWid: number, origin: FieldOrigin = "alwaysBlue") {
  if (origin === "fieldCenter") {
    return { minX: -fieldLen / 2, maxX: fieldLen / 2, minY: -fieldWid / 2, maxY: fieldWid / 2 };
  }
  return { minX: 0, maxX: fieldLen, minY: 0, maxY: fieldWid };
}

/** build a centered, aspect-preserving field<->canvas transform.
 * w/h are the canvas backing-store dimensions (DPR-scaled); margin is in the same px. */
export function makeTransform(
  w: number,
  h: number,
  fieldLen: number,
  fieldWid: number,
  margin: number,
  origin: FieldOrigin = "alwaysBlue",
  marginY: number = margin,
): FieldTransform {
  const bounds = fieldBounds(fieldLen, fieldWid, origin);
  const s = Math.max(1e-6, Math.min((w - 2 * margin) / fieldLen, (h - 2 * marginY) / fieldWid));
  const ox = (w - fieldLen * s) / 2;
  const oy = (h - fieldWid * s) / 2;
  return {
    scale: s,
    ...bounds,
    fieldToPx: (fx, fy) => [ox + (fx - bounds.minX) * s, h - oy - (fy - bounds.minY) * s],
    pxToField: (px, py) => [bounds.minX + (px - ox) / s, bounds.minY + (h - oy - py) / s],
  };
}
