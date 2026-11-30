import type { PlanResult } from "../../planner/types";
import { isHeadingMarker, type HeadingMarker, type LockKeyMarker, type RotTarget, type Waypoint } from "../../features/paths/pathEditorStore";
import type { FieldTransform } from "../view/transform";
import { interpAtTime, sampleAt } from "./trajectory";
import { draw as robotArtDraw, type RobotSnap } from "../robot/robotArt";
import { waypointDeparturesFor, waypointTimesFor } from "../../planner/waypointTiming";
import { activeTheme } from "../../features/colors/colorStore";
import { progressAt, progressTime } from "../../planner/commandTiming";
import { isLockMarker, type LockMarkerKind } from "../../features/paths/rotationLocks";
import { lockMarkerColor } from "../colors";

export { waypointSamples } from "../../planner/waypointTiming";

/**
 * a rotation marker placed on its plan. A rotation target sits at its point
 * along the leg. An aim sits at its window's start (x, y), facing its point,
 * with the window's end and the path between the two. A Rotation Lock or Key
 * sits at its point along the leg and has no heading of its own (0).
 */
export type RotationMarker = { id: string; x: number; y: number; headingRad: number } & (
  | { kind: "angle" }
  | { kind: "aim"; end: { x: number; y: number }; aim: { x: number; y: number }; path: [number, number][] }
  | { kind: LockMarkerKind }
);

/** positions sampled along an aim's window, enough to draw its bar along a curved leg. */
const WINDOW_SAMPLES = 24;

/** sampled spline position at a constraint zone's waypoint-chord fraction. */
export function posAtWaypointFrac(plan: PlanResult, wpIdx: number[], frac: number[], tFrac: number) {
  let seg = 1; while (seg < frac.length - 1 && tFrac > frac[seg]) seg++;
  const lo = frac[seg - 1], span = frac[seg] - lo;
  const local = span > 1e-9 ? (tFrac - lo) / span : 1;
  const i0 = wpIdx[seg - 1] ?? 0, i1 = wpIdx[seg] ?? plan.count - 1;
  const idx = Math.max(0, Math.min(plan.count - 1, Math.round(i0 + (i1 - i0) * local)));
  return sampleAt(plan, idx);
}

const NO_MARKERS: RotationMarker[] = [];
const markerCache = new WeakMap<PlanResult, WeakMap<Waypoint[], WeakMap<RotTarget[], RotationMarker[]>>>();

/** markers for a plan, memoized on the identity of its three inputs. The
 *  canvases call this from hit tests, hover updates and every repaint. */
export function rotationMarkersForPlan(plan: PlanResult, waypoints: Waypoint[], rotTargets: RotTarget[] = NO_TARGETS): RotationMarker[] {
  if (plan.count < 2 || waypoints.length < 2 || rotTargets.length === 0) return NO_MARKERS;
  let byWaypoints = markerCache.get(plan);
  if (!byWaypoints) { byWaypoints = new WeakMap(); markerCache.set(plan, byWaypoints); }
  let byTargets = byWaypoints.get(waypoints);
  if (!byTargets) { byTargets = new WeakMap(); byWaypoints.set(waypoints, byTargets); }
  let markers = byTargets.get(rotTargets);
  if (!markers) { markers = computeRotationMarkers(plan, waypoints, rotTargets); byTargets.set(rotTargets, markers); }
  return markers;
}
const NO_TARGETS: RotTarget[] = [];

function computeRotationMarkers(plan: PlanResult, waypoints: Waypoint[], rotTargets: RotTarget[]): RotationMarker[] {
  const arrivals = waypointTimesFor(plan, waypoints);
  const departures = waypointDeparturesFor(plan, arrivals);
  // an unknown kind has no marker here.
  return rotTargets.filter((r): r is HeadingMarker | LockKeyMarker => isHeadingMarker(r) || isLockMarker(r)).map((r): RotationMarker => {
    const lo = departures[r.segment - 1] ?? 0, hi = arrivals[r.segment] ?? plan.duration;
    // `at` and `until` are fractions of the leg's path distance, where the robot is due.
    const start = progressTime(plan, lo, hi, r.at);
    const p = interpAtTime(plan, start);
    if (isLockMarker(r)) return { id: r.id, kind: r.kind, x: p.x, y: p.y, headingRad: 0 };
    if (r.kind !== "aim") return { id: r.id, kind: "angle", x: p.x, y: p.y, headingRad: r.rad };
    const finish = progressTime(plan, lo, hi, r.until);
    const path: [number, number][] = [];
    for (let i = 0; i <= WINDOW_SAMPLES; i++) {
      const q = interpAtTime(plan, start + (finish - start) * (i / WINDOW_SAMPLES));
      path.push([q.x, q.y]);
    }
    const q = interpAtTime(plan, finish);
    return { id: r.id, kind: "aim", x: p.x, y: p.y, headingRad: Math.atan2(r.aimY - p.y, r.aimX - p.x),
      end: { x: q.x, y: q.y }, aim: { x: r.aimX, y: r.aimY }, path };
  });
}

/** project onto one authored leg, between that leg's departure and arrival
 *  times, and read the nearest point as a fraction of the leg's path distance. */
export function rotationTargetAtPoint(plan: PlanResult, waypoints: Waypoint[], segment: number,
  x: number, y: number, preferredAt = 0.5): number | null {
  return projectOntoLeg(plan, waypoints, segment, x, y, preferredAt)?.at ?? null;
}

/** where a dragged Lock or Key lands. It stays on its own leg while the
 *  pointer projects inside that leg; only a pointer past the leg's arrival
 *  (or departure) end can move it onto the next (or previous) leg, and then
 *  only when that leg lies nearer. A path that passes the same place twice
 *  therefore keeps the marker on the pass it was dragged along. Positions
 *  never pass 0 or 1. */
export function lockMarkerAtPoint(plan: PlanResult, waypoints: Waypoint[], segment: number,
  x: number, y: number, preferredAt = 0.5): { segment: number; at: number } | null {
  const own = projectOntoLeg(plan, waypoints, segment, x, y, preferredAt);
  if (!own) return null;
  const neighbor = own.at >= 1 ? segment + 1 : own.at <= 0 ? segment - 1 : null;
  if (neighbor != null) {
    const hit = projectOntoLeg(plan, waypoints, neighbor, x, y, neighbor > segment ? 0 : 1);
    if (hit && hit.distance < own.distance - 1e-12) return { segment: neighbor, at: hit.at };
  }
  return { segment, at: own.at };
}

function projectOntoLeg(plan: PlanResult, waypoints: Waypoint[], segment: number,
  x: number, y: number, preferredAt: number): { at: number; distance: number } | null {
  if (plan.count < 2 || segment < 1 || segment >= waypoints.length || !Number.isInteger(segment)) return null;
  const arrivals = waypointTimesFor(plan, waypoints);
  const departures = waypointDeparturesFor(plan, arrivals);
  const lo = departures[segment - 1], hi = arrivals[segment];
  if (!(hi > lo) || !Number.isFinite(x) || !Number.isFinite(y)) return null;
  let distance = Infinity, tied: number[] = [];
  for (let i = 1; i < plan.count; i++) {
    const start = sampleAt(plan, i - 1), end = sampleAt(plan, i);
    if (end.t <= lo || start.t >= hi || end.t <= start.t) continue;
    const a = start.t < lo ? interpAtTime(plan, lo) : start;
    const b = end.t > hi ? interpAtTime(plan, hi) : end;
    const dx = b.x - a.x, dy = b.y - a.y, length2 = dx * dx + dy * dy;
    if (length2 < 1e-16) continue;
    const u = Math.max(0, Math.min(1, ((x - a.x) * dx + (y - a.y) * dy) / length2));
    const d = (x - a.x - u * dx) ** 2 + (y - a.y - u * dy) ** 2;
    const time = a.t + u * (b.t - a.t);
    if (d < distance - 1e-12) { distance = d; tied = [time]; }
    else if (Math.abs(d - distance) <= 1e-12) tied.push(time);
  }
  // a path that passes the point twice keeps the pass nearer the marker's last position.
  let best: number | null = null;
  for (const time of tied) {
    const at = progressAt(plan, lo, hi, time);
    if (best == null || Math.abs(at - preferredAt) < Math.abs(best - preferredAt)) best = at;
  }
  return best == null ? null : { at: Math.max(0, Math.min(1, best)), distance: Math.sqrt(distance) };
}

/** which end of an aim's window a pointer holds, or `null` for the bar between them. */
export type AimWindowEnd = "start" | "end";

/**
 * the aim window under pixel (px, py): a handle at either end within
 * `handlePx`, nearer handles first, else the bar within `barPx`. Rotation
 * targets are not windows and never hit here.
 */
export function hitTestAimWindow(markers: readonly RotationMarker[], t: FieldTransform, px: number, py: number,
  handlePx: number, barPx: number): { id: string; end: AimWindowEnd | null } | null {
  let best: { id: string; end: AimWindowEnd } | null = null, bestD = handlePx;
  for (const m of markers) {
    if (m.kind !== "aim") continue;
    for (const [end, point] of [["start", m], ["end", m.end]] as const) {
      const [x, y] = t.fieldToPx(point.x, point.y);
      const d = Math.hypot(x - px, y - py);
      if (d <= bestD) { bestD = d; best = { id: m.id, end }; }
    }
  }
  if (best) return best;
  let bar: string | null = null, barD = barPx;
  for (const m of markers) {
    if (m.kind !== "aim") continue;
    for (let i = 1; i < m.path.length; i++) {
      const [ax, ay] = t.fieldToPx(...m.path[i - 1]), [bx, by] = t.fieldToPx(...m.path[i]);
      const dx = bx - ax, dy = by - ay, length2 = dx * dx + dy * dy;
      const u = length2 > 0 ? Math.max(0, Math.min(1, ((px - ax) * dx + (py - ay) * dy) / length2)) : 0;
      const d = Math.hypot(px - (ax + u * dx), py - (ay + u * dy));
      if (d <= barD) { barD = d; bar = m.id; }
    }
  }
  return bar ? { id: bar, end: null } : null;
}

export function drawRotationMarkers(
  ctx: CanvasRenderingContext2D,
  markers: RotationMarker[],
  t: FieldTransform,
  dpr: number,
  robot: RobotSnap,
  team: string,
  accent: string,
  selectedId?: string | null,
) {
  for (const m of markers) {
    if (m.kind === "aim") { drawAimWindow(ctx, m, t, dpr, selectedId === m.id); continue; }
    const [rx, ry] = t.fieldToPx(m.x, m.y);
    const selected = selectedId === m.id;
    if (m.kind === "lock" || m.kind === "key") { drawLockMarker(ctx, rx, ry, m.kind, dpr, selected); continue; }
    ctx.save();
    ctx.globalAlpha = selected ? 0.9 : 0.55;
    robotArtDraw(ctx, rx, ry, t.scale, m.headingRad, robot, { team, accent, view: "footprint" });
    ctx.strokeStyle = activeTheme().colors.rotation;
    ctx.lineWidth = 2.5 * dpr;
    ctx.beginPath();
    ctx.moveTo(rx, ry);
    ctx.lineTo(rx + Math.cos(m.headingRad) * 16 * dpr, ry - Math.sin(m.headingRad) * 16 * dpr);
    ctx.stroke();
    if (selected) {
      ctx.beginPath();
      ctx.arc(rx, ry, 14 * dpr, 0, Math.PI * 2);
      ctx.strokeStyle = "#efefef";
      ctx.lineWidth = 1.5 * dpr;
      ctx.stroke();
    }
    ctx.restore();
  }
}

/** the handle radius at each end of an aim's window, in device pixels per dpr. */
export const AIM_HANDLE_RADIUS = 5;

/**
 * an aim: a bar along the path over its window, a handle at each end, and a
 * crosshair on the point it faces, joined to the window's middle while it is
 * selected.
 */
function drawAimWindow(ctx: CanvasRenderingContext2D, m: Extract<RotationMarker, { kind: "aim" }>, t: FieldTransform, dpr: number, selected: boolean) {
  const color = activeTheme().colors.rotation;
  const pixels = m.path.map(([x, y]) => t.fieldToPx(x, y));
  ctx.save();
  ctx.globalAlpha = selected ? 0.95 : 0.7;
  ctx.lineCap = "round";
  ctx.strokeStyle = color;
  ctx.lineWidth = (selected ? 6 : 4.5) * dpr;
  ctx.beginPath();
  pixels.forEach(([x, y], i) => (i === 0 ? ctx.moveTo(x, y) : ctx.lineTo(x, y)));
  ctx.stroke();
  const [ax, ay] = t.fieldToPx(m.aim.x, m.aim.y);
  if (selected && pixels.length > 0) {
    const [mx, my] = pixels[Math.floor(pixels.length / 2)];
    ctx.setLineDash([4 * dpr, 4 * dpr]);
    ctx.lineWidth = 1.5 * dpr;
    ctx.beginPath();
    ctx.moveTo(mx, my);
    ctx.lineTo(ax, ay);
    ctx.stroke();
    ctx.setLineDash([]);
  }
  drawCrosshair(ctx, ax, ay, dpr, color);
  for (const [x, y] of [pixels[0], pixels[pixels.length - 1]]) {
    ctx.beginPath();
    ctx.arc(x, y, AIM_HANDLE_RADIUS * dpr, 0, Math.PI * 2);
    ctx.fillStyle = color;
    ctx.fill();
    ctx.strokeStyle = selected ? "#efefef" : "rgba(0, 0, 0, 0.55)";
    ctx.lineWidth = 1.5 * dpr;
    ctx.stroke();
  }
  ctx.restore();
}

/** the crosshair icon's shape: a ring with four ticks and a center dot. */
function drawCrosshair(ctx: CanvasRenderingContext2D, x: number, y: number, dpr: number, color: string) {
  const ring = 7 * dpr, tick = 11 * dpr;
  ctx.strokeStyle = color;
  ctx.lineWidth = 2 * dpr;
  ctx.beginPath();
  ctx.arc(x, y, ring, 0, Math.PI * 2);
  ctx.moveTo(x, y - tick); ctx.lineTo(x, y - ring + 2 * dpr);
  ctx.moveTo(x, y + ring - 2 * dpr); ctx.lineTo(x, y + tick);
  ctx.moveTo(x - tick, y); ctx.lineTo(x - ring + 2 * dpr, y);
  ctx.moveTo(x + ring - 2 * dpr, y); ctx.lineTo(x + tick, y);
  ctx.stroke();
  ctx.beginPath();
  ctx.arc(x, y, 1.5 * dpr, 0, Math.PI * 2);
  ctx.fillStyle = color;
  ctx.fill();
}

/** a Rotation Lock (padlock) or Key (key) disc in the theme's lock or key colour. */
function drawLockMarker(ctx: CanvasRenderingContext2D, x: number, y: number, kind: LockMarkerKind, dpr: number, selected: boolean) {
  const r = 8 * dpr;
  ctx.save();
  ctx.fillStyle = lockMarkerColor(kind);
  ctx.strokeStyle = "#101010";
  ctx.lineWidth = 1.5 * dpr;
  ctx.beginPath(); ctx.arc(x, y, r, 0, Math.PI * 2); ctx.fill(); ctx.stroke();
  ctx.strokeStyle = "#101010"; ctx.fillStyle = "#101010"; ctx.lineWidth = 1.4 * dpr;
  if (kind === "lock") {
    ctx.fillRect(x - 3.5 * dpr, y - 0.5 * dpr, 7 * dpr, 5 * dpr);
    ctx.beginPath(); ctx.arc(x, y - 0.5 * dpr, 2.5 * dpr, Math.PI, 0); ctx.stroke();
  } else {
    ctx.beginPath(); ctx.arc(x - 2.5 * dpr, y, 2.2 * dpr, 0, Math.PI * 2); ctx.stroke();
    ctx.beginPath(); ctx.moveTo(x - 0.3 * dpr, y); ctx.lineTo(x + 4.5 * dpr, y); ctx.lineTo(x + 4.5 * dpr, y + 2.5 * dpr); ctx.stroke();
  }
  if (selected) {
    ctx.beginPath();
    ctx.arc(x, y, r + 4 * dpr, 0, Math.PI * 2);
    ctx.strokeStyle = "#efefef";
    ctx.lineWidth = 1.5 * dpr;
    ctx.stroke();
  }
  ctx.restore();
}
