import { rotationRadians, turnRateRadians } from "../features/paths/angleStorage";
// The stamp records numeric planning inputs and configuration identities.
// Compare stamps to detect stale previews across reloads, robot footprint or
// active-pack changes, and undo that restores matching inputs.

import type { Waypoint, RotTarget, ConstraintZone } from "../features/paths/pathEditorStore";
import type { PathAvoidance } from "../workspace/projectStore";
import { configuredRobotLimits, robotAngularLimits } from "../features/paths/pathLimits";
import { useRobotStore } from "../features/robot/robotStore";

export interface PlanInputs extends PathAvoidance {
  waypoints: Waypoint[];
  rotTargets: RotTarget[];
  constraintZones?: ConstraintZone[];
  maxV: number;
  maxA: number;
  maxC: number;
  maxOmega?: number;
  maxAlpha?: number;
  endVel?: number;
  /** pack identity + revision, or "none". */
  packStamp: string;
  /** robot footprint identity: bumpers change the planning radius. */
  footprintStamp: string;
  /** drivetrain kind and track width both change the trajectory. */
  drivetrain: string;
}

/** Round off floating-point noise from dragging before comparing inputs. */
const q = (n: number) => (Number.isFinite(n) ? Math.round(n * 1e4) / 1e4 : 0);

/**
 * fingerprint the inputs. Only fields the planner reads go in: a waypoint's
 * name or ui-only state must not invalidate a plan.
 */
export function planStampOf(i: PlanInputs): string {
  const wps = i.waypoints.map((w) => [
    q(w.x), q(w.y),
    typeof w.heading === "string" ? w.heading
      : "fixedRad" in w.heading ? `f${q(w.heading.fixedRad)}`
      : `p${q(w.heading.facePoint.x)},${q(w.heading.facePoint.y)}`,
    w.curve ?? "", w.follow ?? "", q(w.followArg ?? 0),
    w.junction ? JSON.stringify(w.junction) : "",
    w.preset ?? "", w.inheritLimits ?? false, q(w.maxVel ?? 0), q(w.maxAccel ?? 0), q(w.maxCentripetal ?? 0), q(w.endVel ?? 0),
    w.maxAngVel == null ? "" : q(w.maxAngVel), w.maxAngAccel == null ? "" : q(w.maxAngAccel),
    w.timeout ?? "", w.untilSensor ? `sensor:${w.untilSensor}` : w.until ?? "", JSON.stringify(w.tolerance ?? null), JSON.stringify(w.failCase ?? null), JSON.stringify(w.events ?? []),
    w.arriveWith?.command.trim() ? "arriveWith" : "",
    w.keepIn ? JSON.stringify(w.keepIn) : "",
    w.crossings ? JSON.stringify(w.crossings) : "",
    w.extension ? JSON.stringify(w.extension) : "", w.extensionMode ?? "",
    w.bias ? `b${q(w.bias.dirRad)},${q(w.bias.reachM)}` : "",
  ].join("|"));
  const rots = i.rotTargets.map((r) => `${r.segment}@${q(r.at)}:${r.kind === "aim"
    ? `aim:${q(r.until)}:${q(r.aimX)},${q(r.aimY)}` : r.kind === "angle" ? `angle:${q(rotationRadians(r))}` : JSON.stringify(r)}:${q(turnRateRadians(r) ?? 0)}`);
  return [
    wps.join(";"),
    rots.join(";"),
    JSON.stringify((i.constraintZones ?? []).map((zone) => [zone.startT, zone.endT, zone.maxVel, zone.maxAccel, zone.maxAngVel, zone.maxAngAccel])),
    q(i.maxV), q(i.maxA), q(i.maxC),
    q(i.maxOmega ?? 0), q(i.maxAlpha ?? 0),
    q(i.endVel ?? 0), JSON.stringify([i.avoidZones ?? [], i.disableZones ?? [], i.enableZones ?? []]),
    // the robot's Speed.FULL lowers every leg, and a leg at a speed level takes that level's limits
    JSON.stringify(i.waypoints.some((w) => w.preset) ? configuredRobotLimits() : { ...configuredRobotLimits(), hardwarePresets: undefined }),
    JSON.stringify(robotAngularLimits()),
    useRobotStore.getState().config.obstacleMarginM ?? 0.10,
    i.packStamp, i.footprintStamp, i.drivetrain,
  ].join("~");
}

/** true when the drawn plan came from different inputs than these. */
export function isPlanStale(stamp: string | null, current: string): boolean {
  return stamp !== null && stamp !== current;
}
