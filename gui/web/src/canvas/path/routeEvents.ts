// what happens along a planned route, as both fields mark it: a command that
// fires at a point, a command that runs along a stretch, and the route's other
// events (an arrival hold, an end condition, a terrain crossing, a speed zone).
// Positions are sample indexes into the plan, fractional between two samples,
// so a mark sits on the route the preview draws. routeEventArt.ts lays the
// marks out and draws them.
import type { PlanResult } from "../../planner/types";
import type { ConstraintZone, Waypoint } from "../../features/paths/pathEditorStore";
import type { RunCommand } from "../../features/autos/tree";
import { fractionalIndexAtTime, sampleAt } from "./trajectory";
import { progressTime } from "../../planner/commandTiming";
import { validWaypointTimes, waypointDeparturesFor } from "../../planner/waypointTiming";

export type RouteEventKind = "command" | "hold" | "end" | "crossing" | "zone";

export interface RouteEvent {
  /** names the event for selection and hover, unique on its field. */
  readonly key: string;
  readonly kind: RouteEventKind;
  /** the chip's words, a command's or a speed zone's name; none for an event its icon marks alone. */
  readonly label?: string;
  /** where it starts and ends, as fractional sample indexes; equal for an event at a point. */
  readonly from: number;
  readonly to: number;
  /** what the event belongs to: a leg on the path field, a step on the auto field. */
  readonly owner: string;
  /** a drive step's own command's step color, which edges its chip. */
  readonly accent?: string;
  /** a path's own command shown beside an auto's commands on the same drive: its chip's edge is dashed. */
  readonly dashed?: boolean;
}

/** the names the events read, from the stores the field reads. */
export interface RouteEventNames {
  /** a command's name by id, for an auto's own commands. */
  command(id: string): string;
  /** the field points a terrain covers, to find where a leg crosses it. */
  terrainCenters(id: string): readonly (readonly [number, number])[];
}

/**
 * straight chords through `points` as a plan with one sample per point, for a
 * path the planner has not planned yet, so its events still mark the lines
 * between its waypoints.
 */
export function chordPlan(points: readonly { x: number; y: number }[]): PlanResult {
  const samples = new Float64Array(points.length * 5);
  points.forEach((p, i) => {
    const next = points[Math.min(points.length - 1, i + 1)], prev = points[Math.max(0, i - 1)];
    const [ax, ay, bx, by] = i + 1 < points.length ? [p.x, p.y, next.x, next.y] : [prev.x, prev.y, p.x, p.y];
    samples.set([i, p.x, p.y, Math.atan2(by - ay, bx - ax), 0], i * 5);
  });
  return { samples, stride: 5, count: points.length, duration: Math.max(0, points.length - 1) };
}

/** a fractional sample index at `fraction` of the distance along the samples from `from` to `to`. */
export function sampleAlong(plan: PlanResult, from: number, to: number, fraction: number): number {
  if (to <= from) return from;
  const lengths: number[] = [0];
  for (let i = from + 1; i <= to; i++) {
    const a = sampleAt(plan, i - 1), b = sampleAt(plan, i);
    lengths.push(lengths[lengths.length - 1] + Math.hypot(b.x - a.x, b.y - a.y));
  }
  const total = lengths[lengths.length - 1];
  if (total <= 1e-9) return from + (to - from) * fraction;
  const goal = Math.max(0, Math.min(1, fraction)) * total;
  for (let k = 1; k < lengths.length; k++) {
    if (lengths[k] >= goal) {
      const span = lengths[k] - lengths[k - 1];
      return from + k - 1 + (span > 1e-12 ? (goal - lengths[k - 1]) / span : 0);
    }
  }
  return to;
}

function commandBounds(plan: PlanResult, wpIdx: readonly number[]) {
  const arrivals = validWaypointTimes(plan.waypointTimes, wpIdx.length, plan.duration)
    ? Array.from(plan.waypointTimes) : wpIdx.map((index) => sampleAt(plan, index).t);
  return { arrivals, departures: waypointDeparturesFor(plan, arrivals) };
}

/** the field point at a fractional sample index, and the route's direction there as a unit vector. */
export function routePoint(plan: PlanResult, index: number): { x: number; y: number; dx: number; dy: number } {
  const last = plan.count - 1;
  const i = Math.max(0, Math.min(last, index));
  const lo = Math.min(Math.floor(i), Math.max(0, last - 1)), hi = Math.min(last, lo + 1);
  const a = sampleAt(plan, lo), b = sampleAt(plan, hi), u = i - lo;
  let dx = b.x - a.x, dy = b.y - a.y;
  let len = Math.hypot(dx, dy);
  // a stop has no direction between two equal samples; the heading stands in.
  if (len < 1e-9) { dx = Math.cos(a.heading); dy = Math.sin(a.heading); len = 1; }
  return { x: a.x + (b.x - a.x) * u, y: a.y + (b.y - a.y) * u, dx: dx / len, dy: dy / len };
}

/** the nearest sample to any of `points` between samples `from` and `to`. */
function nearestSample(plan: PlanResult, from: number, to: number, points: readonly (readonly [number, number])[]): number | null {
  let best: number | null = null, bestD = Infinity;
  for (let i = from; i <= to; i++) {
    const s = sampleAt(plan, i);
    for (const [x, y] of points) {
      const d = Math.hypot(s.x - x, s.y - y);
      if (d < bestD) { bestD = d; best = i; }
    }
  }
  return best;
}

/**
 * a path's own events, keyed with `prefix` and owned by `owner(leg)`: each
 * leg's commands (before at its start, after at its end, at the fraction of
 * its path distance, during along it), its arrival hold, what ends it early, its
 * terrain crossings, and each speed zone along the legs it covers. `wpIdx` is
 * each waypoint's sample; `zones` are the path's visible zone ranges over
 * `fractions`, each waypoint's share of the path.
 */
export function pathRouteEvents(waypoints: readonly Waypoint[], plan: PlanResult, wpIdx: readonly number[],
  zones: readonly ConstraintZone[], fractions: readonly number[], names: RouteEventNames,
  prefix: string, owner: (leg: number) => string): RouteEvent[] {
  const out: RouteEvent[] = [];
  if (plan.count < 2) return out;
  const { arrivals, departures } = commandBounds(plan, wpIdx);
  for (let leg = 1; leg < waypoints.length; leg++) {
    const w = waypoints[leg];
    const start = wpIdx[leg - 1], end = wpIdx[leg];
    if (start == null || end == null) continue;
    const who = owner(leg);
    const commandStart = fractionalIndexAtTime(plan, departures[leg - 1]);
    const commandEnd = fractionalIndexAtTime(plan, arrivals[leg]);
    for (const event of w.events ?? []) {
      const label = event.name.trim() || "Unassigned command";
      const key = `${prefix}event:${event.id}`;
      if (event.phase === "during") out.push({ key, kind: "command", label, from: commandStart, to: commandEnd, owner: who });
      else {
        const at = event.phase === "before" ? commandStart : event.phase === "after" ? commandEnd
          : fractionalIndexAtTime(plan, progressTime(plan, departures[leg - 1], arrivals[leg], event.fraction ?? 0.5));
        out.push({ key, kind: "command", label, from: at, to: at, owner: who });
      }
    }
    if (w.junction?.type === "stop" || w.junction?.type === "wait") out.push({ key: `${prefix}hold:${leg}`, kind: "hold", from: end, to: end, owner: who });
    if (w.untilSensor || w.until?.trim()) out.push({ key: `${prefix}until:${leg}`, kind: "end", from: end, to: end, owner: who });
    if (w.timeout != null) out.push({ key: `${prefix}timeout:${leg}`, kind: "end", from: end, to: end, owner: who });
    if (w.failCase) out.push({ key: `${prefix}fail:${leg}`, kind: "end", from: end, to: end, owner: who });
    (w.crossings ?? []).forEach((crossing, n) => {
      const points = crossing.target ? [[crossing.target.xM, crossing.target.yM] as const] : names.terrainCenters(crossing.terrainId);
      const at = points.length ? nearestSample(plan, start, end, points) ?? sampleAlong(plan, start, end, 0.5) : sampleAlong(plan, start, end, 0.5);
      out.push({ key: `${prefix}crossing:${leg}:${n}`, kind: "crossing", from: at, to: at, owner: who });
    });
  }
  for (const zone of zones) {
    const first = fractions.findIndex((f) => Math.abs(f - zone.startT) < 1e-9);
    const last = fractions.findIndex((f) => Math.abs(f - zone.endT) < 1e-9);
    const from = wpIdx[first], to = wpIdx[last];
    if (first < 0 || last <= first || from == null || to == null) continue;
    out.push({ key: `${prefix}zone:${zone.id}`, kind: "zone", label: zone.name.trim() || "Speed zone", from, to, owner: owner(first + 1) });
  }
  return out;
}

/**
 * a drive step's own commands on its run of a path, keyed with `prefix` and
 * owned by `owner`: before at the start of the run or its leg, after at the
 * end, at a progress fraction along it, and during, or at a sensor, along it;
 * what ends the run or the leg early, at its end. `wpIdx` is each waypoint's
 * sample, `legOf` each entry's leg number or null for the whole run.
 */
export function runRouteEvents(commands: readonly RunCommand[], plan: PlanResult, wpIdx: readonly number[],
  legOf: (entry: RunCommand) => number | null | undefined, names: RouteEventNames, prefix: string, owner: string): RouteEvent[] {
  const out: RouteEvent[] = [];
  if (plan.count < 2) return out;
  const { arrivals, departures } = commandBounds(plan, wpIdx);
  for (const entry of commands) {
    const leg = entry.leg == null ? null : legOf(entry);
    if (entry.leg != null && leg == null) continue;
    const from = leg == null ? 0 : departures[leg - 1], to = leg == null ? plan.duration : arrivals[leg];
    if (from == null || to == null) continue;
    const start = fractionalIndexAtTime(plan, from), end = fractionalIndexAtTime(plan, to);
    const key = `${prefix}${entry.id}`;
    const name = entry.commandId ? names.command(entry.commandId) : "Unassigned command";
    const point = (at: number, kind: RouteEventKind, label?: string) => out.push({ key, kind, label, from: at, to: at, owner });
    switch (entry.phase) {
      case "before": point(start, "command", name); break;
      case "after": point(end, "command", name); break;
      case "during": out.push({ key, kind: "command", label: name, from: start, to: end, owner }); break;
      case "at":
        // a progress fraction fires at a point; a sensor or the match clock can fire anywhere along the run or leg.
        if (entry.at?.kind === "progress") point(fractionalIndexAtTime(plan, progressTime(plan, from, to, entry.at.fraction)), "command", name);
        else out.push({ key, kind: "command", label: name, from: start, to: end, owner });
        break;
      case "endWhen": if (entry.untilSensor || entry.until?.trim()) point(end, "end"); break;
      case "giveUpAfter": if (entry.seconds != null) point(end, "end"); break;
      case "onFailure": point(end, "end"); break;
    }
  }
  return out;
}
