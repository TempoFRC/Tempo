import type { PlanResult } from "./types";
import { interpAtTime, type TrajectorySample } from "../canvas/path/trajectory";

/** the points of the plan from time `from` to time `to`: the pose at each end and every sample between. */
function stretch(plan: PlanResult, from: number, to: number): TrajectorySample[] {
  const points = [interpAtTime(plan, from)];
  for (let i = 0; i < plan.count; i++) {
    const time = plan.samples[i * plan.stride];
    if (time <= from) continue;
    if (time >= to) break;
    points.push(interpAtTime(plan, time));
  }
  points.push(interpAtTime(plan, to));
  return points;
}

/**
 * the time at which the plan has covered `fraction` of its path distance between
 * times `from` and `to`: 0 leaving, 1 arriving. A position along a drive is a
 * fraction of distance along the path, the measure Condition.progress, aims and
 * rotation targets fire on (the core's leg_distance_fraction). A stretch that
 * covers no distance, a turn in place, reads the fraction as a share of its time.
 */
export function progressTime(plan: PlanResult, from: number, to: number, fraction: number): number {
  const f = Math.max(0, Math.min(1, fraction));
  if (!(to > from)) return from;
  if (f <= 0) return from;
  if (f >= 1) return to;
  const points = stretch(plan, from, to);
  let total = 0;
  for (let i = 1; i < points.length; i++) total += Math.hypot(points[i].x - points[i - 1].x, points[i].y - points[i - 1].y);
  if (total <= 1e-9) return from + f * (to - from);
  const goal = f * total;
  let covered = 0;
  for (let i = 1; i < points.length; i++) {
    const a = points[i - 1], b = points[i];
    const step = Math.hypot(b.x - a.x, b.y - a.y);
    if (covered + step >= goal && step > 1e-12) return a.t + ((goal - covered) / step) * (b.t - a.t);
    covered += step;
  }
  return to;
}

/**
 * the fraction of the plan's path distance between times `from` and `to` covered
 * by time `t`, in [0, 1]: the inverse of {@link progressTime}.
 */
export function progressAt(plan: PlanResult, from: number, to: number, t: number): number {
  if (!(to > from)) return 1;
  const points = stretch(plan, from, to);
  const at = Math.max(from, Math.min(to, t));
  let total = 0, covered = 0;
  for (let i = 1; i < points.length; i++) {
    const a = points[i - 1], b = points[i];
    const step = Math.hypot(b.x - a.x, b.y - a.y);
    total += step;
    if (b.t <= at) covered += step;
    else if (a.t < at) covered += step * (at - a.t) / (b.t - a.t);
  }
  return total <= 1e-9 ? (at - from) / (to - from) : Math.max(0, Math.min(1, covered / total));
}
