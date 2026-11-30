// Direct manipulation of a path's zones on the field: the grips a zone
// offers, what a press lands on, and the shape a drag leaves. A rectangle has
// a move grip at its center, corner grips and edge grips; a square has a move
// grip and corner grips that keep it square about its center; a circle has a
// move grip and one grip on its rim that sets the radius. A speed zone spans
// whole legs, so its grips sit on its band beside the route and move it, or
// either end, by whole legs.
import type { FieldTransform } from "../view/transform";
import type { SnapGuide, SnapResult } from "./snap";

/** a zone drawn with its own geometry, as avoid zones and keep-ins store it. Pack-zone references have none to edit. */
export type ZoneShape =
  | { kind: "rect"; minX: number; minY: number; maxX: number; maxY: number }
  | { kind: "square"; cx: number; cy: number; side: number }
  | { kind: "circle"; cx: number; cy: number; r: number };

/**
 * the part of a zone a grip moves: the whole zone, a rectangle's edges (`x`
 * and `y` name the edge each axis moves, -1 the min edge, 1 the max, 0
 * neither), a square's corner, or a circle's radius.
 */
export type ZonePart = { kind: "move" } | { kind: "edge"; x: -1 | 0 | 1; y: -1 | 0 | 1 } | { kind: "radius" };

/** the smallest side or diameter a drag leaves, in metres. */
export const MIN_ZONE_M = 0.1;
/** CSS px: a grip's drawn half-size and its hit radius. */
const GRIP_HALF = 4;
const GRIP_HIT = 8;
/** CSS px: the move grip's radius, which shrinks with a small zone so its corner grips stay reachable. */
const MOVE_MAX = 20;
const MOVE_MIN = 6;
/** CSS px a press moves before it counts as a drag, so a click still places or selects. */
export const DRAG_SLOP = 4;

export function editableShape(region: unknown): ZoneShape | null {
  if (!region || typeof region !== "object") return null;
  const r = region as Record<string, unknown>;
  const finite = (...keys: string[]) => keys.every((key) => typeof r[key] === "number" && Number.isFinite(r[key]));
  if (r.kind === "rect" && finite("minX", "minY", "maxX", "maxY")) return region as ZoneShape;
  if (r.kind === "square" && finite("cx", "cy", "side")) return region as ZoneShape;
  if (r.kind === "circle" && finite("cx", "cy", "r")) return region as ZoneShape;
  return null;
}

export function shapeCenter(shape: ZoneShape): { x: number; y: number } {
  return shape.kind === "rect" ? { x: (shape.minX + shape.maxX) / 2, y: (shape.minY + shape.maxY) / 2 } : { x: shape.cx, y: shape.cy };
}

/** half the zone's smaller extent, in metres. */
function halfExtent(shape: ZoneShape): number {
  if (shape.kind === "rect") return Math.min(shape.maxX - shape.minX, shape.maxY - shape.minY) / 2;
  return shape.kind === "square" ? shape.side / 2 : shape.r;
}

export interface ZoneGrip { part: ZonePart; px: number; py: number }

/** the move grip's radius in device px for `shape` under `t`. */
export function moveGripRadius(shape: ZoneShape, t: FieldTransform, dpr: number): number {
  return Math.min(MOVE_MAX * dpr, Math.max(MOVE_MIN * dpr, 0.45 * halfExtent(shape) * t.scale));
}

/** the resize grips a selected zone shows, in device px. */
export function resizeGrips(shape: ZoneShape, t: FieldTransform): ZoneGrip[] {
  if (shape.kind === "circle") {
    const [x, y] = t.fieldToPx(shape.cx, shape.cy);
    return [{ part: { kind: "radius" }, px: x + shape.r * t.scale, py: y }];
  }
  const rect = shape.kind === "rect" ? shape : { minX: shape.cx - shape.side / 2, maxX: shape.cx + shape.side / 2,
    minY: shape.cy - shape.side / 2, maxY: shape.cy + shape.side / 2 };
  const at = (sx: -1 | 0 | 1, sy: -1 | 0 | 1) => t.fieldToPx(
    sx < 0 ? rect.minX : sx > 0 ? rect.maxX : (rect.minX + rect.maxX) / 2,
    sy < 0 ? rect.minY : sy > 0 ? rect.maxY : (rect.minY + rect.maxY) / 2);
  const grips: ZoneGrip[] = [];
  for (const sx of [-1, 0, 1] as const) {
    for (const sy of [-1, 0, 1] as const) {
      if (sx === 0 && sy === 0) continue;
      // a square resizes about its center from its corners alone.
      if (shape.kind === "square" && (sx === 0 || sy === 0)) continue;
      const [px, py] = at(sx, sy);
      grips.push({ part: { kind: "edge", x: sx, y: sy }, px, py });
    }
  }
  return grips;
}

/** the grip under (px, py): a resize grip when `resize`, else nothing; then the move grip at the center. */
export function gripAt(shape: ZoneShape, t: FieldTransform, px: number, py: number, dpr: number, resize: boolean): { part: ZonePart; distancePx: number } | null {
  if (resize) {
    let best: { part: ZonePart; distancePx: number } | null = null;
    for (const grip of resizeGrips(shape, t)) {
      const d = Math.hypot(grip.px - px, grip.py - py);
      if (d <= GRIP_HIT * dpr && (!best || d < best.distancePx)) best = { part: grip.part, distancePx: d };
    }
    if (best) return best;
  }
  const c = shapeCenter(shape);
  const [cx, cy] = t.fieldToPx(c.x, c.y);
  const d = Math.hypot(cx - px, cy - py);
  return d <= moveGripRadius(shape, t, dpr) ? { part: { kind: "move" }, distancePx: d } : null;
}

/** the CSS cursor for a grip, from the direction it faces on screen. */
export function gripCursor(part: ZonePart, shape: ZoneShape, t: FieldTransform): string {
  if (part.kind === "move") return "move";
  if (part.kind === "radius") return "ew-resize";
  const grip = resizeGrips(shape, t).find((g) => g.part.kind === "edge" && g.part.x === part.x && g.part.y === part.y);
  const c = shapeCenter(shape);
  const [cx, cy] = t.fieldToPx(c.x, c.y);
  if (!grip) return "move";
  const dx = grip.px - cx, dy = grip.py - cy;
  if (part.x === 0) return "ns-resize";
  if (part.y === 0) return "ew-resize";
  return Math.sign(dx) === Math.sign(dy) ? "nwse-resize" : "nesw-resize";
}

/** the tooltip for a grip. */
export function gripHint(part: ZonePart): string {
  if (part.kind === "move") return "Drag to move the zone. Escape cancels.";
  if (part.kind === "radius") return "Drag to change the radius. Escape cancels.";
  return "Drag to resize the zone. Escape cancels.";
}

/** a snap of a field point to the other points, or null where snapping is off. */
export type Snapper = (x: number, y: number) => SnapResult | null;

/** the rectangle spanned by two corners, at least MIN_ZONE_M on each side, growing away from `anchor`. */
export function spannedRect(anchor: { x: number; y: number }, corner: { x: number; y: number }): Extract<ZoneShape, { kind: "rect" }> {
  const span = (a: number, b: number): [number, number] => {
    if (Math.abs(b - a) >= MIN_ZONE_M) return a < b ? [a, b] : [b, a];
    return b < a ? [a - MIN_ZONE_M, a] : [a, a + MIN_ZONE_M];
  };
  const [minX, maxX] = span(anchor.x, corner.x);
  const [minY, maxY] = span(anchor.y, corner.y);
  return { kind: "rect", minX, minY, maxX, maxY };
}

/**
 * the zone a drag of `part` leaves, from the shape at the press, the field
 * point pressed and the pointer now. A move and a rectangle's edges snap the
 * point they carry through `snap`, axis by axis; the guides name what they
 * locked to. A radius has no axis to align and does not snap.
 */
export function draggedShape(original: ZoneShape, part: ZonePart, grab: { x: number; y: number }, pointer: { x: number; y: number },
  snap: Snapper): { shape: ZoneShape; guides: SnapGuide[] } {
  if (part.kind === "move") {
    const c = shapeCenter(original);
    const moved = { x: c.x + pointer.x - grab.x, y: c.y + pointer.y - grab.y };
    const snapped = snap(moved.x, moved.y);
    const dx = (snapped?.x ?? moved.x) - c.x, dy = (snapped?.y ?? moved.y) - c.y;
    const shape: ZoneShape = original.kind === "rect"
      ? { ...original, minX: original.minX + dx, maxX: original.maxX + dx, minY: original.minY + dy, maxY: original.maxY + dy }
      : { ...original, cx: original.cx + dx, cy: original.cy + dy };
    return { shape, guides: snapped?.guides ?? [] };
  }
  if (part.kind === "radius" || original.kind === "circle") {
    if (original.kind !== "circle") return { shape: original, guides: [] };
    return { shape: { ...original, r: Math.max(MIN_ZONE_M / 2, Math.hypot(pointer.x - original.cx, pointer.y - original.cy)) }, guides: [] };
  }
  // the grip carries the point it was pressed on, so a press beside it does not jump the edge to the pointer.
  const start = resizeGripPoint(original, part);
  const carried = { x: start.x + pointer.x - grab.x, y: start.y + pointer.y - grab.y };
  const snapped = snap(carried.x, carried.y);
  const guides = (snapped?.guides ?? []).filter((g) => (g.axis === "x" ? part.x : part.y) !== 0);
  const point = { x: part.x !== 0 && snapped ? snapped.x : carried.x, y: part.y !== 0 && snapped ? snapped.y : carried.y };
  if (original.kind === "square") {
    const half = Math.max(Math.abs(point.x - original.cx), Math.abs(point.y - original.cy));
    return { shape: { ...original, side: Math.max(MIN_ZONE_M, 2 * half) }, guides };
  }
  const anchor = { x: part.x < 0 ? original.maxX : original.minX, y: part.y < 0 ? original.maxY : original.minY };
  const rect = spannedRect(anchor, point);
  return {
    shape: { kind: "rect", minX: part.x === 0 ? original.minX : rect.minX, maxX: part.x === 0 ? original.maxX : rect.maxX,
      minY: part.y === 0 ? original.minY : rect.minY, maxY: part.y === 0 ? original.maxY : rect.maxY },
    guides,
  };
}

/** the field point a resize grip sits on. */
function resizeGripPoint(shape: Exclude<ZoneShape, { kind: "circle" }>, part: Extract<ZonePart, { kind: "edge" }>): { x: number; y: number } {
  const rect = shape.kind === "rect" ? shape : { minX: shape.cx - shape.side / 2, maxX: shape.cx + shape.side / 2,
    minY: shape.cy - shape.side / 2, maxY: shape.cy + shape.side / 2 };
  return { x: part.x < 0 ? rect.minX : part.x > 0 ? rect.maxX : (rect.minX + rect.maxX) / 2,
    y: part.y < 0 ? rect.minY : part.y > 0 ? rect.maxY : (rect.minY + rect.maxY) / 2 };
}

/** draws a zone's grips: its resize grips when selected, and its move grip when selected or under the pointer. */
export function drawZoneGrips(ctx: CanvasRenderingContext2D, shape: ZoneShape, t: FieldTransform, dpr: number, color: string,
  options: { resize: boolean; hot: ZonePart | null }) {
  ctx.save();
  if (options.resize) {
    for (const grip of resizeGrips(shape, t)) {
      const hot = options.hot != null && samePart(options.hot, grip.part);
      drawSquareGrip(ctx, grip.px, grip.py, dpr, color, hot);
    }
  }
  const c = shapeCenter(shape);
  const [cx, cy] = t.fieldToPx(c.x, c.y);
  drawMoveGrip(ctx, cx, cy, dpr, color, options.hot?.kind === "move");
  ctx.restore();
}

export function samePart(a: ZonePart, b: ZonePart): boolean {
  if (a.kind !== b.kind) return false;
  return a.kind !== "edge" || (b.kind === "edge" && a.x === b.x && a.y === b.y);
}

export function drawSquareGrip(ctx: CanvasRenderingContext2D, x: number, y: number, dpr: number, color: string, hot: boolean) {
  const h = (hot ? GRIP_HALF + 1 : GRIP_HALF) * dpr;
  ctx.fillStyle = hot ? color : "#161616";
  ctx.strokeStyle = color;
  ctx.lineWidth = 1.5 * dpr;
  ctx.beginPath();
  ctx.rect(x - h, y - h, 2 * h, 2 * h);
  ctx.fill(); ctx.stroke();
}

/** a ring with four outward ticks, the move grip's mark. */
export function drawMoveGrip(ctx: CanvasRenderingContext2D, x: number, y: number, dpr: number, color: string, hot: boolean) {
  const r = 5 * dpr, tick = 4 * dpr;
  ctx.fillStyle = hot ? color : "#161616";
  ctx.strokeStyle = color;
  ctx.lineWidth = 1.5 * dpr;
  ctx.beginPath(); ctx.arc(x, y, r, 0, Math.PI * 2); ctx.fill(); ctx.stroke();
  ctx.beginPath();
  for (const [dx, dy] of [[1, 0], [-1, 0], [0, 1], [0, -1]] as const) {
    ctx.moveTo(x + dx * r, y + dy * r);
    ctx.lineTo(x + dx * (r + tick), y + dy * (r + tick));
  }
  ctx.stroke();
}

/** a speed zone's grips on its band: where it starts, where it ends, and its middle, which moves it. */
export type SpeedPart = "start" | "end" | "move";

/** the point `d` px along a polyline, x then y. */
function pointAlong(band: readonly number[], d: number): { px: number; py: number } {
  let walked = 0;
  for (let i = 2; i + 1 < band.length; i += 2) {
    const step = Math.hypot(band[i] - band[i - 2], band[i + 1] - band[i - 1]);
    if (walked + step >= d) {
      const u = step > 0 ? (d - walked) / step : 0;
      return { px: band[i - 2] + (band[i] - band[i - 2]) * u, py: band[i - 1] + (band[i + 1] - band[i - 1]) * u };
    }
    walked += step;
  }
  return { px: band[band.length - 2], py: band[band.length - 1] };
}

/**
 * the grips along a band, a px polyline x then y: one `insetPx` in from each
 * end and one halfway along it. A speed zone ends at waypoints, so the inset
 * keeps its end grips clear of the waypoints' own grips; a short band holds
 * them a quarter of its length in.
 */
export function bandGrips(band: readonly number[], insetPx = 0): Record<SpeedPart, { px: number; py: number }> | null {
  if (band.length < 4) return null;
  let total = 0;
  for (let i = 2; i + 1 < band.length; i += 2) total += Math.hypot(band[i] - band[i - 2], band[i + 1] - band[i - 1]);
  const inset = Math.min(insetPx, total / 4);
  return { start: pointAlong(band, inset), end: pointAlong(band, total - inset), move: pointAlong(band, total / 2) };
}

/** the band grip under (px, py): either end, `insetPx` in, when `resize`, then the middle. */
export function bandGripAt(band: readonly number[], px: number, py: number, dpr: number, resize: boolean, insetPx = 0): SpeedPart | null {
  const grips = bandGrips(band, insetPx);
  if (!grips) return null;
  const parts: SpeedPart[] = resize ? ["start", "end", "move"] : ["move"];
  let best: SpeedPart | null = null, bestD = Infinity;
  for (const part of parts) {
    const d = Math.hypot(grips[part].px - px, grips[part].py - py);
    const reach = (part === "move" ? 10 : GRIP_HIT) * dpr;
    if (d <= reach && d < bestD) { bestD = d; best = part; }
  }
  return best;
}

export function speedHint(part: SpeedPart): string {
  return part === "move" ? "Drag along the path to move the speed zone a leg at a time. Escape cancels."
    : `Drag along the path to set the leg the speed zone ${part === "start" ? "starts" : "ends"} on. Escape cancels.`;
}

/** the legs a speed zone covers after a drag of `part` from leg `pressLeg` to `leg`, on a path of `legCount` legs. */
export function draggedLegs(legs: readonly [number, number], part: SpeedPart, pressLeg: number, leg: number, legCount: number): [number, number] {
  const [first, last] = legs;
  if (part === "start") return [Math.min(leg, last), last];
  if (part === "end") return [first, Math.max(leg, first)];
  const shift = Math.max(1 - first, Math.min(legCount - last, leg - pressLeg));
  return [first + shift, last + shift];
}

/**
 * the stored span of a speed zone covering legs `first` to `last`: their chord
 * fractions, rounded inward to the four places a fraction is stored with so a
 * neighbouring leg never counts as touched.
 */
export function legSpan(first: number, last: number, fractions: readonly number[]): { startT: number; endT: number } {
  const startT = Math.ceil(fractions[first - 1] * 1e4 - 1e-6) / 1e4;
  const endT = Math.floor(fractions[last] * 1e4 + 1e-6) / 1e4;
  return { startT: Math.max(0, startT), endT: Math.min(1, endT) };
}
