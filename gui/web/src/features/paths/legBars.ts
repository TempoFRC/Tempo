// each leg's slice of the plan's duration, for the bars under the scrubber.
// boundaries follow the ordered waypoint arrivals, including repeated positions.
import type { PlanResult } from "../../planner/types";
import { waypointTimesFor } from "../../planner/waypointTiming";

export interface LegBar {
  /** index of the waypoint the leg ends at (≥ 1). */
  index: number;
  startS: number;
  endS: number;
}

export function legBarsFor(plan: PlanResult | null, waypoints: { x: number; y: number }[]): LegBar[] {
  if (waypoints.length < 2) return [];
  if (!plan || plan.count < 2) {
    // no plan yet: equal shares over a unit span, so the footer can draw a skeleton.
    const n = waypoints.length - 1;
    return waypoints.slice(1).map((_, i) => ({ index: i + 1, startS: i / n, endS: (i + 1) / n }));
  }
  const times = waypointTimesFor(plan, waypoints);
  const bars: LegBar[] = [];
  let prev = 0;
  for (let i = 1; i < waypoints.length; i++) {
    const end = Math.max(prev, times[i]);
    bars.push({ index: i, startS: prev, endS: i === waypoints.length - 1 ? Math.max(end, plan.duration) : end });
    prev = end;
  }
  return bars;
}
