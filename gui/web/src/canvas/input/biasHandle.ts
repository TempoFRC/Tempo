import { formatMeasurement } from "../../units/measurements";
import { useSettingsStore } from "../../features/settings/settingsStore";
import { biasHandles, biasUseText, type BiasHandleEnds, type BiasSides } from "../../features/paths/bias";
import type { Bias } from "../../features/paths/pathEditorStore";
import type { FieldTransform } from "../view/transform";
import { UI_FONT_FAMILY } from "../../styles/fonts";
import { pointRadiusPx } from "./canvasMetrics";
import { nameOf } from "../../vocabulary/names";

export type BiasHandleEnd = "ahead" | "behind";

const SNAP_RAD = Math.PI / 12;

/** how strongly the handles of a waypoint with no bias draw, against a set bias's. */
const GHOST_ALPHA = 0.4;

/**
 * the handles' tooltip. A handle's tip is where the curve's Bezier control
 * point sits. Faint handles (`set` false) carry no bias yet and sit where the
 * curve already passes; a drag adds one. Set ones say a double-click clears it.
 */
export const biasHint = (set: boolean) => {
  const bias = nameOf("shape.bias").toLowerCase();
  const snap = `Shift snaps to ${formatMeasurement(SNAP_RAD, "rad", useSettingsStore.getState())}. Escape cancels.`;
  const what = "the direction the path passes through this waypoint and how far its control point sits from it.";
  return set ? `Drag to move the curve's control point: ${what} ${snap} Double-click clears the ${bias}.`
    : `Drag to add a ${bias} by moving the curve's control point: ${what} ${snap}`;
};

/** whether `ends` shows the handle end `end`. */
const shows = (ends: BiasHandleEnds, end: BiasHandleEnd) => ends === "both" || ends === end;

/** `bias` with its direction rounded to the nearest snap step. */
export function snappedBias(bias: Bias): Bias {
  const step = Math.round(bias.dirRad / SNAP_RAD) * SNAP_RAD;
  return { ...bias, dirRad: Math.atan2(Math.sin(step), Math.cos(step)) };
}

/**
 * the handle end under pixel (px, py), within the handle's hit radius, and
 * its distance in pixels. A pointer nearer the waypoint's own center than to
 * the handle picks the waypoint, so a short reach never covers the
 * waypoint's drag.
 */
export function biasHandleAt(w: { x: number; y: number }, bias: Bias, t: FieldTransform, px: number, py: number,
  radiusPx: number, ends: BiasHandleEnds = "both"): { end: BiasHandleEnd; distancePx: number } | null {
  const { ahead, behind } = biasHandles(w, bias);
  const [wx, wy] = t.fieldToPx(w.x, w.y);
  const toCenter = Math.hypot(px - wx, py - wy);
  let best: { end: BiasHandleEnd; distancePx: number } | null = null, bestD = radiusPx;
  for (const [end, point] of [["ahead", ahead], ["behind", behind]] as const) {
    if (!shows(ends, end)) continue;
    const [hx, hy] = t.fieldToPx(point.x, point.y);
    const d = Math.hypot(px - hx, py - hy);
    if (d <= bestD && d < toCenter) { bestD = d; best = { end, distancePx: d }; }
  }
  return best;
}

export function hitBiasHandle(w: { x: number; y: number }, bias: Bias, t: FieldTransform, px: number, py: number, radiusPx: number,
  ends: BiasHandleEnds = "both"): BiasHandleEnd | null {
  return biasHandleAt(w, bias, t, px, py, radiusPx, ends)?.end ?? null;
}

/**
 * whether a bias handle `distancePx` from the pointer takes the press over
 * the other grabbable things under it (the rotation arc, waypoints), given
 * their distances (null where absent): the nearest wins, and a tie goes to
 * the other thing, whose drag existed first.
 */
export function biasHandleWins(distancePx: number, others: readonly (number | null)[]): boolean {
  return others.every((other) => other == null || distancePx < other);
}


/** the distance in pixels from (px, py) to the segment from (ax, ay) to (bx, by). */
function segmentDistance(px: number, py: number, ax: number, ay: number, bx: number, by: number): number {
  const dx = bx - ax, dy = by - ay, length2 = dx * dx + dy * dy;
  const s = length2 > 0 ? Math.max(0, Math.min(1, ((px - ax) * dx + (py - ay) * dy) / length2)) : 0;
  return Math.hypot(px - (ax + s * dx), py - (ay + s * dy));
}

/**
 * the handle end whose dashed part pixel (px, py) is within `radiusPx` of:
 * from the reach that end's leg used out to the stored one. Null off them.
 */
export function biasUnusedAt(w: { x: number; y: number }, bias: Bias, use: BiasSides, t: FieldTransform, px: number, py: number,
  radiusPx: number, ends: BiasHandleEnds = "both"): BiasHandleEnd | null {
  const full = biasHandles(w, bias);
  for (const end of ["ahead", "behind"] as const) {
    const side = use[end];
    if (!side || !shows(ends, end)) continue;
    const used = biasHandles(w, { ...bias, reachM: side.usedM })[end];
    const [ax, ay] = t.fieldToPx(used.x, used.y), [bx, by] = t.fieldToPx(full[end].x, full[end].y);
    if (segmentDistance(px, py, ax, ay, bx, by) <= radiusPx) return end;
  }
  return null;
}

/**
 * the two linked handles: a line through the waypoint, solid toward the
 * direction and faint behind it, with a grab dot at each end. `active` labels
 * the handle with its direction and reach. `ghost` draws the handles of a
 * waypoint with no bias, at the bias a drag would start from, faint and dashed.
 * `ends` leaves out the end a start or last waypoint has no leg for. `use`
 * marks, by end, a bias the leg on that side used less of: the line is solid
 * out to the reach that leg used and dashed on to the stored reach, where the
 * grab dot stays, and the label gives the core's reason.
 */
export function drawBiasHandles(ctx: CanvasRenderingContext2D, w: { x: number; y: number }, bias: Bias, t: FieldTransform, dpr: number,
  accent: string, fill: string, active: boolean, ghost = false, ends: BiasHandleEnds = "both", use: BiasSides | null = null): void {
  const { ahead, behind } = biasHandles(w, bias);
  const [wx, wy] = t.fieldToPx(w.x, w.y);
  const [ax, ay] = t.fieldToPx(ahead.x, ahead.y);
  const [bx, by] = t.fieldToPx(behind.x, behind.y);
  const radius = pointRadiusPx("biasHandle", t, dpr);
  const fade = ghost ? GHOST_ALPHA : 1;
  ctx.save();
  ctx.lineCap = "round";
  ctx.strokeStyle = accent;
  if (ghost) ctx.setLineDash([4 * dpr, 4 * dpr]);
  // a lone end draws at full strength: there is no other end to tell it from.
  const behindAlpha = ends === "behind" ? 1 : 0.6;
  for (const [end, ex, ey, alpha, width] of [
    ["behind", bx, by, (ends === "behind" ? 1 : 0.45) * fade, ends === "behind" ? 2 : 1.5],
    ["ahead", ax, ay, fade, 2],
  ] as const) {
    if (!shows(ends, end)) continue;
    ctx.globalAlpha = alpha;
    ctx.lineWidth = width * dpr;
    const side = use?.[end];
    if (!side) { ctx.beginPath(); ctx.moveTo(wx, wy); ctx.lineTo(ex, ey); ctx.stroke(); continue; }
    const used = biasHandles(w, { ...bias, reachM: side.usedM })[end];
    const [ux, uy] = t.fieldToPx(used.x, used.y);
    if (side.usedM > 0) { ctx.beginPath(); ctx.moveTo(wx, wy); ctx.lineTo(ux, uy); ctx.stroke(); }
    ctx.setLineDash([3 * dpr, 4 * dpr]);
    ctx.beginPath(); ctx.moveTo(ux, uy); ctx.lineTo(ex, ey); ctx.stroke();
    ctx.setLineDash([]);
  }
  ctx.setLineDash([]);
  const dots = [[bx, by, behindAlpha, radius * (ends === "behind" ? 0.85 : 0.7), "behind"], [ax, ay, 1, radius * 0.85, "ahead"]] as const;
  for (const [x, y, alpha, r, end] of dots) {
    if (!shows(ends, end)) continue;
    ctx.globalAlpha = alpha * fade;
    ctx.fillStyle = fill;
    ctx.beginPath(); ctx.arc(x, y, r, 0, Math.PI * 2); ctx.fill();
    ctx.lineWidth = 2 * dpr;
    ctx.beginPath(); ctx.arc(x, y, r, 0, Math.PI * 2); ctx.stroke();
  }
  if (active) {
    const settings = useSettingsStore.getState();
    const marked = use?.ahead ?? use?.behind;
    const label = `${formatMeasurement(bias.dirRad, "rad", settings)}, ${formatMeasurement(bias.reachM, "m", settings)}${marked ? `. ${biasUseText(marked)}` : ""}`;
    ctx.globalAlpha = 1;
    ctx.font = `500 ${12 * dpr}px ${UI_FONT_FAMILY}`;
    ctx.textAlign = "left"; ctx.textBaseline = "middle";
    const [tx, ty] = ends === "behind" ? [bx, by] : [ax, ay];
    const lx = tx + radius + 6 * dpr, ly = ty - radius - 6 * dpr;
    const width = ctx.measureText(label).width + 12 * dpr;
    ctx.fillStyle = fill; ctx.fillRect(lx - 6 * dpr, ly - 10 * dpr, width, 20 * dpr);
    ctx.fillStyle = accent; ctx.fillText(label, lx, ly);
  }
  ctx.restore();
}
