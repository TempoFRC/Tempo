import type { PlanResult } from "./types";

type WaypointPosition = { x: number; y: number };

export function validWaypointTimes(times: Float64Array | undefined, count: number, duration: number): times is Float64Array {
  if (times === undefined || times.length !== count || count === 0 || !Number.isFinite(duration) || duration < 0) return false;
  const tolerance = 1e-9 * Math.max(1, duration);
  if (Math.abs(times[0]) > tolerance || Math.abs(times[count - 1] - duration) > tolerance) return false;
  let previous = 0;
  for (const time of times) {
    if (!Number.isFinite(time) || time < previous || time > duration + tolerance) return false;
    previous = time;
  }
  return true;
}

function nearestTimeSample(plan: PlanResult, time: number): number {
  if (plan.count < 2) return 0;
  let lo = 0, hi = plan.count - 1;
  while (lo < hi) {
    const mid = (lo + hi) >>> 1;
    if (plan.samples[mid * plan.stride] < time) lo = mid + 1;
    else hi = mid;
  }
  if (lo === 0) return 0;
  return time - plan.samples[(lo - 1) * plan.stride] <= plan.samples[lo * plan.stride] - time ? lo - 1 : lo;
}

/** unannotated plans use an ordered nearest-sample approximation. */
function estimatedWaypointSamples(plan: PlanResult, waypoints: readonly WaypointPosition[]): number[] {
  let previous = 0;
  return waypoints.map((waypoint, index) => {
    if (index === 0 || plan.count < 2) return 0;
    if (index === waypoints.length - 1) return plan.count - 1;
    let best = previous, distance = Infinity;
    for (let i = previous; i < plan.count; i++) {
      const base = i * plan.stride;
      const d = (plan.samples[base + 1] - waypoint.x) ** 2 + (plan.samples[base + 2] - waypoint.y) ** 2;
      if (d < distance) { distance = d; best = i; }
    }
    previous = best;
    return best;
  });
}

export function waypointSamples(plan: PlanResult, waypoints: readonly WaypointPosition[]): number[] {
  if (!validWaypointTimes(plan.waypointTimes, waypoints.length, plan.duration)) return estimatedWaypointSamples(plan, waypoints);
  return Array.from(plan.waypointTimes, (time, index) => index === waypoints.length - 1 ? Math.max(0, plan.count - 1) : nearestTimeSample(plan, time));
}

export function waypointTimesFor(plan: PlanResult, waypoints: readonly WaypointPosition[]): number[] {
  if (validWaypointTimes(plan.waypointTimes, waypoints.length, plan.duration)) return Array.from(plan.waypointTimes);
  return estimatedWaypointSamples(plan, waypoints).map((index) => plan.count === 0 ? 0 : plan.samples[index * plan.stride]);
}

export function waypointDeparturesFor(plan: PlanResult, arrivals: readonly number[]): number[] {
  const departures = plan.waypointDepartures;
  const tolerance = 1e-9 * Math.max(1, plan.duration);
  if (departures?.length === arrivals.length && departures.every((time, index) =>
    Number.isFinite(time) && time >= arrivals[index] - tolerance && time <= (arrivals[index + 1] ?? plan.duration) + tolerance)) {
    return Array.from(departures, (time, index) => Math.min(arrivals[index + 1] ?? plan.duration, Math.max(arrivals[index], time)));
  }
  return [...arrivals];
}
