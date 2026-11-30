import type { PlanResult } from "../../planner/types";
import type { RobotSnap } from "./robotArt";
import { sampleAt } from "../path/trajectory";

export type ModuleAngles = Record<string, number>;

function wrapDelta(rad: number): number {
  let a = rad;
  while (a <= -Math.PI) a += Math.PI * 2;
  while (a > Math.PI) a -= Math.PI * 2;
  return a;
}

function unwrapNear(angle: number, reference: number): number {
  return reference + wrapDelta(angle - reference);
}

export function optimizeModuleAngle(target: number, previous: number): number {
  const direct = unwrapNear(target, previous);
  const flipped = unwrapNear(target + Math.PI, previous);
  return Math.abs(flipped - previous) < Math.abs(direct - previous) ? flipped : direct;
}

export function sampleIndexAtTime(plan: PlanResult, t: number): number {
  if (plan.count <= 1) return 0;
  const tc = Math.max(0, Math.min(plan.duration, t));
  const samples = plan.samples, stride = plan.stride;
  let lo = 0, hi = plan.count - 1;
  while (hi - lo > 1) {
    const mid = (lo + hi) >> 1;
    if (samples[mid * stride] <= tc) lo = mid; else hi = mid;
  }
  const ta = samples[lo * stride], tb = samples[hi * stride];
  return Math.abs(tc - ta) <= Math.abs(tb - tc) ? lo : hi;
}

export function swerveModuleAngles(
  robot: RobotSnap,
  vxRobotMps: number,
  vyRobotMps: number,
  omegaRadPs: number,
  previous?: ModuleAngles
): ModuleAngles {
  if (robot.tank) return {};
  const out: ModuleAngles = {};
  for (const m of robot.modules) {
    const vx = vxRobotMps - omegaRadPs * m.yM;
    const vy = vyRobotMps + omegaRadPs * m.xM;
    const raw = Math.hypot(vx, vy) < 1e-4 ? previous?.[m.id] ?? 0 : Math.atan2(vy, vx);
    out[m.id] = previous?.[m.id] == null ? raw : optimizeModuleAngle(raw, previous[m.id]);
  }
  return out;
}

export function swerveModuleAnglesAtSample(
  plan: PlanResult,
  robot: RobotSnap,
  index: number,
  visualHeadingRad = sampleAt(plan, index).heading,
  previous?: ModuleAngles,
): ModuleAngles {
  if (plan.count <= 1 || robot.tank) return {};
  const i = Math.max(0, Math.min(plan.count - 1, index));
  const lo = Math.max(0, i - 1), hi = Math.min(plan.count - 1, i + 1);
  if (lo === hi) return swerveModuleAngles(robot, 0, 0, 0, previous);
  const a = sampleAt(plan, lo), b = sampleAt(plan, hi);
  const dt = b.t - a.t;
  if (!(dt > 1e-6)) return swerveModuleAngles(robot, 0, 0, 0, previous);

  const vxField = (b.x - a.x) / dt;
  const vyField = (b.y - a.y) / dt;
  const omega = wrapDelta(b.heading - a.heading) / dt;
  const c = Math.cos(visualHeadingRad), s = Math.sin(visualHeadingRad);
  const vxRobot = vxField * c + vyField * s;
  const vyRobot = -vxField * s + vyField * c;
  return swerveModuleAngles(robot, vxRobot, vyRobot, omega, previous);
}

export function optimizedSwerveModuleAnglesAtSample(
  plan: PlanResult,
  robot: RobotSnap,
  index: number,
  visualHeadingRad = sampleAt(plan, index).heading,
  headingAtSample?: (i: number) => number
): ModuleAngles {
  if (plan.count <= 1 || robot.tank) return {};
  const target = Math.max(0, Math.min(plan.count - 1, index));
  let angles: ModuleAngles | undefined;
  for (let i = 0; i <= target; i++) {
    const heading = i === target ? visualHeadingRad : headingAtSample?.(i) ?? sampleAt(plan, i).heading;
    angles = swerveModuleAnglesAtSample(plan, robot, i, heading, angles);
  }
  return angles ?? {};
}

export type SwerveModuleAngleSampler = ReturnType<typeof createSwerveModuleAngleSampler>;

const samplers = new WeakMap<PlanResult, WeakMap<RobotSnap, SwerveModuleAngleSampler>>();

/** Sampler shared across frames. Cached prefixes avoid recomputing preceding
 *  samples and stay valid until the immutable plan or robot snapshot is replaced. */
export function swerveModuleAngleSamplerFor(plan: PlanResult, robot: RobotSnap): SwerveModuleAngleSampler {
  let byRobot = samplers.get(plan);
  if (!byRobot) { byRobot = new WeakMap(); samplers.set(plan, byRobot); }
  let sampler = byRobot.get(robot);
  if (!sampler) { sampler = createSwerveModuleAngleSampler(plan, robot); byRobot.set(robot, sampler); }
  return sampler;
}

/** shares module-angle prefixes across queries. Inputs remain unchanged for its lifetime. */
export function createSwerveModuleAngleSampler(
  plan: PlanResult,
  robot: RobotSnap,
  headingAtSample?: (i: number) => number,
) {
  const prefixes: ModuleAngles[] = [];
  const step = (index: number, heading: number): ModuleAngles =>
    swerveModuleAnglesAtSample(plan, robot, index, heading, prefixes[index - 1]);

  return {
    /** the result belongs to this query; its heading override never enters the stored prefix. */
    at(index: number, visualHeadingRad = sampleAt(plan, index).heading): ModuleAngles {
      if (plan.count <= 1 || robot.tank) return {};
      const target = Math.max(0, Math.min(plan.count - 1, index));
      if (!Number.isInteger(target)) {
        return optimizedSwerveModuleAnglesAtSample(plan, robot, index, visualHeadingRad, headingAtSample);
      }
      for (let i = prefixes.length; i < target; i++) {
        prefixes.push(step(i, headingAtSample?.(i) ?? sampleAt(plan, i).heading));
      }
      return step(target, visualHeadingRad);
    },
  };
}
