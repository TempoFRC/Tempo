import type { PlanResult } from "../../planner/types";

export function sampleAt(plan: PlanResult, i: number) {
  const k = Math.min(plan.count - 1, Math.max(0, i)) * plan.stride;
  const s = plan.samples;
  return { t: s[k], x: s[k + 1], y: s[k + 2], heading: s[k + 3], speed: s[k + 4] };
}

/** Fractional sample index shared by event markers and the rendered pose. */
export function fractionalIndexAtTime(plan: PlanResult, t: number): number {
  if (plan.count < 2) return 0;
  const tc = Math.min(plan.duration, Math.max(0, t));
  const samples = plan.samples, stride = plan.stride;
  let lo = 0, hi = plan.count - 1;
  while (hi - lo > 1) {
    const mid = (lo + hi) >> 1;
    if (samples[mid * stride] <= tc) lo = mid; else hi = mid;
  }
  const from = samples[lo * stride], to = samples[hi * stride];
  return lo + (tc - from) / (to - from || 1);
}

export interface TrajectorySample { t: number; x: number; y: number; heading: number; speed: number }

export function interpAtTime(plan: PlanResult, t: number, out: TrajectorySample = { t: 0, x: 0, y: 0, heading: 0, speed: 0 }): TrajectorySample {
  if (plan.count === 0) {
    out.t = out.x = out.y = out.heading = out.speed = 0;
    return out;
  }
  const tc = Math.min(plan.duration, Math.max(0, t));
  const index = fractionalIndexAtTime(plan, tc);
  const lo = Math.floor(index), hi = Math.min(plan.count - 1, lo + 1);
  const a = lo * plan.stride, b = hi * plan.stride, u = index - lo, samples = plan.samples;
  // Headings wrap at +/-pi, so adjacent samples interpolate along the shortest arc.
  const delta = samples[b + 3] - samples[a + 3];
  out.t = tc;
  out.x = samples[a + 1] + (samples[b + 1] - samples[a + 1]) * u;
  out.y = samples[a + 2] + (samples[b + 2] - samples[a + 2]) * u;
  out.heading = samples[a + 3] + Math.atan2(Math.sin(delta), Math.cos(delta)) * u;
  out.speed = samples[a + 4] + (samples[b + 4] - samples[a + 4]) * u;
  return out;
}

/** the distance the plan drives, in meters: the sum of the straight steps between its samples. */
export function planDistance(plan: PlanResult): number {
  const samples = plan.samples, stride = plan.stride;
  let total = 0;
  for (let i = 1; i < plan.count; i++) {
    const a = (i - 1) * stride, b = i * stride;
    total += Math.hypot(samples[b + 1] - samples[a + 1], samples[b + 2] - samples[a + 2]);
  }
  return total;
}
