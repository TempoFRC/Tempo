// A wait at a junction is a stop the robot holds for N seconds. The planner
// brings the robot to rest there (speed cap 0); this stretches the previewed
// timeline so the robot visibly sits, exactly as the generated
// `.arrival(Arrival.pause(N))` will make it.
import type { PlanResult } from "./types";
import type { Waypoint } from "../features/paths/pathEditorStore";
import { interpAtTime } from "../canvas/path/trajectory";
import { waypointDeparturesFor, waypointTimesFor } from "./waypointTiming";

const MAX_HOLD_SAMPLES = 400;

export function withJunctionHolds(plan: PlanResult, waypoints: readonly Waypoint[]): PlanResult {
  const stride = plan.stride;
  const holds = waypoints
    .map((w, i) => ({ i, w, seconds: w.junction?.type === "wait" ? w.junction.seconds : 0 }))
    .filter((h) => h.i > 0 && h.i < waypoints.length - 1 && h.seconds > 0);
  if (holds.length === 0 || plan.count < 2) return plan;

  const arrivals = waypointTimesFor(plan, waypoints);
  const shiftedArrivals = [...arrivals];
  const departures = waypointDeparturesFor(plan, arrivals);
  const dt = plan.duration / (plan.count - 1);
  const out: number[] = [];
  let shift = 0;
  let cursor = 0;
  for (const h of holds) {
    const time = arrivals[h.i];
    while (cursor < plan.count && plan.samples[cursor * stride] <= time) {
      pushShifted(out, plan, cursor, shift);
      cursor += 1;
    }
    const heading = plan.waypointHeadings?.[h.i] ?? interpAtTime(plan, time).heading;
    if (out.length === 0 || out[out.length - stride] !== time + shift) {
      out.push(time + shift, h.w.x, h.w.y, heading, 0);
    } else if (plan.waypointHeadings !== undefined) {
      out[out.length - stride + 3] = heading;
      out[out.length - stride + 4] = 0;
    }
    const n = Math.min(MAX_HOLD_SAMPLES, Math.max(1, Math.round(h.seconds / dt)));
    const step = h.seconds / n;
    const nextShift = shift + h.seconds;
    for (let j = 1; j <= n; j++) {
      out.push(j === n ? time + nextShift : time + shift + j * step, h.w.x, h.w.y, heading, 0);
    }
    shift = nextShift;
    for (let i = h.i + 1; i < shiftedArrivals.length; i++) shiftedArrivals[i] += h.seconds;
    for (let i = h.i; i < departures.length; i++) departures[i] += h.seconds;
  }
  for (let i = cursor; i < plan.count; i++) pushShifted(out, plan, i, shift);
  const duration = plan.duration + shift;
  shiftedArrivals[shiftedArrivals.length - 1] = duration;
  departures[departures.length - 1] = duration;
  return {
    ...plan, samples: new Float64Array(out), count: out.length / stride, duration,
    waypointTimes: new Float64Array(shiftedArrivals), waypointDepartures: new Float64Array(departures),
  };
}

function pushShifted(out: number[], plan: PlanResult, i: number, shift: number): void {
  const b = i * plan.stride;
  out.push(plan.samples[b] + shift);
  for (let k = 1; k < plan.stride; k++) out.push(plan.samples[b + k]);
}
