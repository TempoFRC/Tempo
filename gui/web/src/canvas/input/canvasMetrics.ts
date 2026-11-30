// Interactive point radii are declared once, in metres, so a handle keeps its
// size relative to the robot and the field, then converted to device pixels
// through the same transform the drawing code uses. Draw calls and hit tests
// both go through `pointRadiusPx`, which keeps the hit target aligned with
// the drawn dot.

import type { FieldTransform } from "../view/transform";

/** interactive point kinds, sized in metres of field. */
export type PointKind = "waypoint" | "rotMarker" | "commandMarker" | "segment" | "biasHandle";

/** Radii in metres; the 0.16 m waypoint radius is sized for a 16 m field. */
const RADIUS_M: Record<PointKind, number> = {
  waypoint: 0.16,
  rotMarker: 0.13,
  commandMarker: 0.10,
  segment: 0.12,
  biasHandle: 0.09,
};

/** Clamp handle radii in CSS pixels to keep them usable on small and large displays. */
const MIN_CSS_PX = 7;
const MAX_CSS_PX = 16;

/**
 * device-pixel radius for `kind` under transform `t`.
 * `t.scale` is px-per-metre, so this tracks the canvas size automatically.
 */
export function pointRadiusPx(kind: PointKind, t: FieldTransform, dpr = 1): number {
  const raw = RADIUS_M[kind] * t.scale;
  return Math.max(MIN_CSS_PX * dpr, Math.min(MAX_CSS_PX * dpr, raw));
}

/**
 * radius used when hit-testing `kind`: the drawn radius plus a small margin for
 * coarse pointers, so the target is at least as large as the drawn dot.
 */
export function hitRadiusPx(kind: PointKind, t: FieldTransform, dpr = 1, coarse = false): number {
  return pointRadiusPx(kind, t, dpr) * (coarse ? 1.6 : 1);
}

/** selection ring sits just outside the dot; hover ring just outside that. */
export function ringRadiusPx(kind: PointKind, t: FieldTransform, dpr = 1): number {
  return pointRadiusPx(kind, t, dpr) + 3 * dpr;
}
