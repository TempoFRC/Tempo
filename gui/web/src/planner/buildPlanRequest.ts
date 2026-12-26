import { turnRateRadians } from "../features/paths/angleStorage";
import type { PlanRequest } from "./types";
import type { Waypoint, RotTarget } from "../features/paths/pathEditorStore";
import { headingTargets } from "../features/paths/rotationLocks";
import { pathLimitsIssue } from "../features/paths/pathLimitIssues";
import { biasTangent, waypointBias } from "../features/paths/bias";
import { effectiveAngularLimits, resolvedPathLimits, robotAngularLimits } from "../features/paths/pathLimits";
import type { AngularLimits } from "../features/robot/angularLimits";

export interface PlanInputs {
  waypoints: Waypoint[];
  maxV: number; maxA: number; maxC: number;
  /** the path's own angular velocity limit, lowering the robot's. */
  maxOmega?: number;
  robotLimits?: boolean;
  /** the speed the path finishes at where its last waypoint names none. */
  endVel?: number;
  /** Robot-wide angular limits captured when a preview starts. */
  angularLimits?: AngularLimits;
  rotTargets?: RotTarget[];
  drivetrain?: number; // 0 = swerve, 1 = differential
  trackM?: number;
}

/** Mirror of the WASM plan_preview encoding (see rust/wasm/src/lib.rs). Lowers
 *  fixed heading targets and reactive point aims into the core preview arrays. */
export function buildPlanRequest(s: PlanInputs, samples = 240): PlanRequest {
  const limitsIssue = pathLimitsIssue(s);
  if (limitsIssue) throw new Error(limitsIssue);
  const xs = s.waypoints.map((w) => w.x);
  const ys = s.waypoints.map((w) => w.y);
  const modes: number[] = [];
  for (let i = 1; i < s.waypoints.length; i++) {
    modes.push(s.waypoints[i].curve === "straight" ? 1 : 0);
  }
  // a waypoint's bias sets its tangent, three times the bias vector
  // (biasTangent); NaN leaves the planner's own. With no bias anywhere tx/ty
  // stay empty, which plan_preview reads as automatic everywhere. A start
  // bias is the start's tangent, index 0.
  const biases = s.waypoints.map((_, i) => waypointBias(s.waypoints, i));
  const tx: number[] = [];
  const ty: number[] = [];
  if (biases.some((bias) => bias != null)) {
    for (const bias of biases) {
      const [dx, dy] = bias ? biasTangent(bias) : [NaN, NaN];
      tx.push(dx); ty.push(dy);
    }
  }

  const h0 = s.waypoints[0]?.heading;
  const startHeadingRad = h0 && typeof h0 === "object" && "fixedRad" in h0 ? h0.fixedRad : 0;
  const endVel = s.waypoints[s.waypoints.length - 1]?.endVel ?? s.endVel ?? 0;

  // Fixed end headings arrive at fraction 1; point aims arm at the leg start.
  const kfSeg: number[] = [], kfAt: number[] = [], kfAngle: number[] = [];
  const kfTurn: number[] = [], kfIsFacing: number[] = [], kfAimX: number[] = [], kfAimY: number[] = [];
  const push = (seg: number, at: number, angle: number, turn: number, facing: number, ax: number, ay: number) => {
    kfSeg.push(seg); kfAt.push(at); kfAngle.push(angle); kfTurn.push(turn);
    kfIsFacing.push(facing); kfAimX.push(ax); kfAimY.push(ay);
  };
  for (const rt of headingTargets(s.rotTargets ?? [])) {
    const rate = turnRateRadians(rt);
    const turn = rate != null && rate > 0 ? rate : NaN;
    // this fallback preview has no window end, so an aim holds to its leg's end.
    if (rt.kind === "aim") push(rt.segment, rt.at, 0, turn, 1, rt.aimX, rt.aimY);
    else if (rt.kind === "angle") push(rt.segment, rt.at, rt.rad, turn, 0, 0, 0);
  }
  for (let i = 1; i < s.waypoints.length; i++) {
    const h = s.waypoints[i].heading;
    if (typeof h === "object" && "fixedRad" in h) push(i, 1, h.fixedRad, NaN, 0, 0, 0);
    else if (typeof h === "object" && "facePoint" in h) push(i, 0, 0, NaN, 1, h.facePoint.x, h.facePoint.y);
  }

  // the same limit the routed request sends: the robot's, lowered by the path's. A differential drive has none.
  const angular = s.angularLimits ?? robotAngularLimits();
  const maxOmega = s.drivetrain === 1 ? 0 : effectiveAngularLimits(resolvedPathLimits(s, angular), angular).maxOmega;

  return {
    xs, ys, maxV: s.maxV, maxA: s.maxA, maxC: s.maxC, samples, modes, tx, ty,
    startHeadingRad, startVel: 0, endVel, drivetrain: s.drivetrain ?? 0, trackM: s.trackM ?? 0,
    kfSeg, kfAt, kfAngle, kfTurn, kfIsFacing, kfAimX, kfAimY,
    maxAngularVelRadS: maxOmega > 0 ? maxOmega : NaN,
  };
}
