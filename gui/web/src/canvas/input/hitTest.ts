import type { FieldTransform } from "../view/transform";
import type { Waypoint } from "../../features/paths/pathEditorStore";
import type { PlanResult } from "../../planner/types";
import { sampleAt } from "../path/trajectory";

/** the index of the point nearest pixel (px, py) within `radiusPx`: a path's waypoint or a saved position. */
export function hitTestWaypoint(waypoints: readonly { x: number; y: number }[], t: FieldTransform, px: number, py: number, radiusPx: number): number | null {
  let best = -1;
  let bestD = radiusPx;
  for (let i = 0; i < waypoints.length; i++) {
    const [wx, wy] = t.fieldToPx(waypoints[i].x, waypoints[i].y);
    const d = Math.hypot(wx - px, wy - py);
    if (d <= bestD) { bestD = d; best = i; }
  }
  return best === -1 ? null : best;
}

/** distance (px) from point P to segment AB. */
function distToSeg(px: number, py: number, ax: number, ay: number, bx: number, by: number): number {
  const dx = bx - ax, dy = by - ay;
  const len2 = dx * dx + dy * dy;
  let tt = len2 === 0 ? 0 : ((px - ax) * dx + (py - ay) * dy) / len2;
  tt = Math.max(0, Math.min(1, tt));
  return Math.hypot(px - (ax + tt * dx), py - (ay + tt * dy));
}

export function hitTestSegment(waypoints: Waypoint[], t: FieldTransform, px: number, py: number, radiusPx: number): number | null {
  let best = -1, bestD = radiusPx;
  for (let i = 0; i < waypoints.length - 1; i++) {
    const [ax, ay] = t.fieldToPx(waypoints[i].x, waypoints[i].y);
    const [bx, by] = t.fieldToPx(waypoints[i + 1].x, waypoints[i + 1].y);
    const d = distToSeg(px, py, ax, ay, bx, by);
    if (d <= bestD) { bestD = d; best = i; }
  }
  return best === -1 ? null : best;
}

/**
 * the leg of the drawn route nearest pixel (px, py) within `radiusPx`, as the
 * index of the waypoint it leaves (hitTestSegment's answer for the straight
 * line between waypoints). `wpIdx` is each waypoint's sample in `plan`.
 */
export function hitTestRoute(plan: PlanResult, wpIdx: readonly number[], t: FieldTransform, px: number, py: number, radiusPx: number): number | null {
  if (wpIdx.length < 2) return null;
  let best = -1, bestD = radiusPx;
  for (let i = 1; i < plan.count; i++) {
    const a = sampleAt(plan, i - 1), b = sampleAt(plan, i);
    const [ax, ay] = t.fieldToPx(a.x, a.y);
    const [bx, by] = t.fieldToPx(b.x, b.y);
    const d = distToSeg(px, py, ax, ay, bx, by);
    if (d <= bestD) { bestD = d; best = i; }
  }
  if (best < 0) return null;
  // the piece ending at sample `best` is on the first leg whose end sample is at or past it.
  let leg = 1;
  while (leg < wpIdx.length - 1 && best > wpIdx[leg]) leg++;
  return leg - 1;
}

export function hitTestRotMarker(markers: { id: string; x: number; y: number }[], t: FieldTransform, px: number, py: number, radiusPx: number): string | null {
  let best: string | null = null, bestD = radiusPx;
  for (const m of markers) {
    const [x, y] = t.fieldToPx(m.x, m.y);
    const d = Math.hypot(x - px, y - py);
    if (d <= bestD) { bestD = d; best = m.id; }
  }
  return best;
}
