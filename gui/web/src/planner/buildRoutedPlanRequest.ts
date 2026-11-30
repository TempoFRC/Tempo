import { toleranceRadians, turnRateRadians } from "../features/paths/angleStorage";
import type { PlanExit, RoutedKeyframe, RoutedPlanRequest } from "./types";
import type { Waypoint, RotTarget, RobotExtensionSpec, ConstraintZone } from "../features/paths/pathEditorStore";
import { legLockMarkers } from "../features/paths/rotationLocks";
import { pathLegLimits, resolvedPathLimits } from "../features/paths/pathLimits";
import { pathLimitsIssue } from "../features/paths/pathLimitIssues";
import { biasVector, waypointBias } from "../features/paths/bias";
import type { PathAvoidance } from "../workspace/projectStore";
import { useRobotStore } from "../features/robot/robotStore";
import { angularLimitsIssue, plannedAngularLimits, type AngularLimits } from "../features/robot/angularLimits";
import { plannedPathLimits } from "../features/robot/defaultLimits";
import { useSettingsStore } from "../features/settings/settingsStore";
import type { MecanumPlanInputs } from "../features/robot/mecanum";

/** authoring-frame alliance: the project's `origin` field ("blue" default). */
export type ProjectOrigin = "blue" | "red" | "neutral";

export interface RoutedPlanInputs extends PathAvoidance {
  waypoints: Waypoint[];
  maxV: number; maxA: number; maxC: number;
  maxOmega?: number; maxAlpha?: number;
  robotLimits?: boolean;
  rotTargets?: RotTarget[];
  constraintZones?: ConstraintZone[];
  drivetrain?: number; // 0 = holonomic, 1 = differential
  trackM?: number;
  /** mecanum strafe efficiency and wheel lever arm; absent for swerve and differential. */
  mecanum?: MecanumPlanInputs;
  endVel?: number;
  /** the project's origin field; missing/undefined = blue. */
  origin?: ProjectOrigin | null;
  /** bumper-inclusive body (metres) with resolved extension dimensions. */
  footprint?: PreviewFootprint | null;
  /** Robot-wide angular limits captured when a preview starts. */
  angularLimits?: AngularLimits;
  obstacleMarginM?: number;
  /** where the drive before hands the robot over still moving: the plan starts there, from that
   *  motion (`entry`), rather than from rest at the path's start. */
  entry?: PlanExit;
  /** the drive the route ends moving into: the join's turn cap and that drive's request (`flow_out`),
   *  and whether the exit is negotiated from the entry (a connecting drive's) or from rest at the start. */
  flowOut?: { capMps: number; next: RoutedPlanRequest; withEntry?: boolean };
}

export interface PreviewFootprint {
  vertices: [number, number][];
  extension?: RobotExtensionSpec | null;
  /** resolved extensions in target order, excluding the start waypoint. */
  legExtensions?: (RobotExtensionSpec | null)[];
}

function extensionRequest(extension: RobotExtensionSpec | null | undefined) {
  return extension && (extension.frontM || extension.backM || extension.leftM || extension.rightM)
    ? { front_m: extension.frontM, back_m: extension.backM, left_m: extension.leftM, right_m: extension.rightM } : null;
}

/** Waypoint speed ceiling; omitted arrivals carry the full neighboring speed cap. */
export function junctionSpeedCap(w: Waypoint, maxV: number): number | undefined {
  const j = w.junction;
  if (!j) return undefined;
  if (j.type === "stop" || j.type === "wait") return 0;
  const f = j.fraction ?? 1;
  return f < 1 ? Math.max(0, f) * maxV : undefined;
}

const ALLIANCE: Record<ProjectOrigin, number> = { blue: 0, red: 1, neutral: 2 };

/** runtime conditions and progress callbacks require their own planning leg. */
function needsOwnPlan(w: Waypoint): boolean {
  return w.timeout != null || !!w.until?.trim() || !!w.untilSensor?.trim() || !!w.tolerance
    || !!w.failCase?.command.trim()
    || !!w.arriveWith?.command.trim()
    || !!w.events?.some((event) => event.phase === "at" && event.name.trim());
}

function hasEvent(w: Waypoint, phase: "before" | "after"): boolean {
  return !!w.events?.some((event) => event.phase === phase && event.name.trim());
}

/**
 * lower editor waypoints into the `plan_preview_routed` request JSON (see the
 * schema in the doc comment on plan_preview_routed, rust/wasm/src/lib.rs).
 * sibling of buildPlanRequest, but for the routed pipeline: the first waypoint
 * is the start pose, every subsequent waypoint an ordered target the planner
 * owns the geometry between. Curve style belongs to the leg ending at each target.
 * Fixed headings and reactive aims use the same 1-based target ordinal.
 */
export function buildRoutedPlanRequest(s: RoutedPlanInputs, samples = 240): RoutedPlanRequest {
  const limitsIssue = pathLimitsIssue(s);
  if (limitsIssue) throw new Error(limitsIssue);
  const angular = s.drivetrain === 1 ? undefined : s.angularLimits ?? plannedAngularLimits(useRobotStore.getState().config);
  s = { ...s, ...resolvedPathLimits(s, angular) };
  // the robot's default limits as robot code plans them, each custom one within its ceiling
  if (s.robotLimits) {
    const planned = plannedPathLimits(useSettingsStore.getState(), useRobotStore.getState().config);
    s = { ...s, maxV: planned.maxV, maxA: planned.maxA, maxC: planned.maxC };
  }
  const angularIssue = angular && angularLimitsIssue(angular);
  if (angularIssue) throw new Error(angularIssue);
  if (s.waypoints.length < 2) {
    throw new Error("routed preview needs a start waypoint and at least one target");
  }
  const [start, ...rest] = s.waypoints;
  if (s.footprint?.legExtensions && s.footprint.legExtensions.length !== rest.length) {
    throw new Error("preview footprint needs one extension per leg");
  }
  const h0 = start.heading;
  const startHeading = h0 && typeof h0 === "object" && "fixedRad" in h0 ? h0.fixedRad : 0;
  // the direction the first leg leaves the start from rest.
  const startBias = waypointBias(s.waypoints, 0);
  const defaultExtension = extensionRequest(s.footprint?.extension);
  const limits = pathLegLimits(s, undefined, angular);
  const endVel = rest[rest.length - 1]?.endVel ?? s.endVel ?? 0;

  // A leg's `.cross(...)` travels with the target it reaches, so the planner can
  // thread its anchor in the right place. Without this the preview routes around
  // terrain the generated source drives straight through.
  const targets = rest.map((w, i) => {
    const target: RoutedPlanRequest["targets"][number] = { x: w.x, y: w.y };
    if (w.tolerance) target.tolerance = {
      translation_m: w.tolerance.transM,
      rotation_rad: toleranceRadians(w.tolerance),
    };
    const own = limits[i + 1];
    const hasEndSpeed = own.endVel !== endVel || (i < rest.length - 1 && own.endVel > 0);
    const angularChanged = s.drivetrain !== 1 && ((own.maxOmega ?? 0) !== (s.maxOmega ?? 0) || (own.maxAlpha ?? 0) !== (s.maxAlpha ?? 0));
    if (own.maxV !== s.maxV || own.maxA !== s.maxA || own.maxC !== s.maxC || hasEndSpeed || angularChanged) {
      target.constraints = { max_velocity_mps: own.maxV, max_acceleration_mps2: own.maxA, max_centripetal_mps2: own.maxC,
        ...(angularChanged ? { max_angular_velocity_rad_s: own.maxOmega ?? 0, max_angular_acceleration_rad_s2: own.maxAlpha ?? 0 } : {}),
        ...(hasEndSpeed ? { end_velocity_mps: own.endVel } : {}) };
    }
    const previous = rest[i - 1];
    if (previous && (needsOwnPlan(previous) || needsOwnPlan(w)
      || hasEvent(previous, "after") || hasEvent(w, "before"))) target.break_before = true;
    const cross = (w.crossings ?? []).map((c) => ({
      id: c.terrainId, allowance_m: c.target ? 0 : c.allowanceM,
      ...(c.target ? { target: { xM: c.target.xM, yM: c.target.yM,
        ...(c.target.headingRad !== undefined ? { headingRad: c.target.headingRad } : {}),
      } } : {}),
    }));
    if (cross.length > 0) target.cross = cross;
    if (w.curve === "straight") target.straight = true;
    if (w.heading === "any" && s.drivetrain !== 1) target.free_heading = true;
    const bias = waypointBias(s.waypoints, i + 1);
    if (bias) target.bias = biasVector(bias);
    // a differential drive faces its travel, so it holds nothing
    const locks = s.drivetrain === 1 ? [] : legLockMarkers(s.rotTargets ?? [], i + 1);
    if (locks.length > 0) target.rotation_locks = locks.map((m) => ({ at: m.at, kind: m.kind }));
    if (w.keepIn) target.keep_in = w.keepIn;
    if (s.footprint?.legExtensions) {
      const extension = extensionRequest(s.footprint.legExtensions[i]);
      if (extension?.front_m !== defaultExtension?.front_m || extension?.back_m !== defaultExtension?.back_m
        || extension?.left_m !== defaultExtension?.left_m || extension?.right_m !== defaultExtension?.right_m) {
        target.extension = extension;
      }
    }
    // explicit stops cap the final target; other final speeds come from the end-velocity constraint.
    // the leg after an arriveWith waypoint starts from rest, as the robot's does.
    const cap = rest[i + 1] && (hasEvent(rest[i + 1], "before") || !!w.arriveWith?.command.trim()) ? 0
      : i < rest.length - 1 || w.junction?.type === "stop" || w.junction?.type === "wait"
        ? junctionSpeedCap(w, Math.min(own.maxV, limits[i + 2]?.maxV ?? own.maxV)) : undefined;
    if (cap !== undefined) target.speed_cap_mps = cap;
    return target;
  });

  // Fixed end headings arrive at fraction 1; a waypoint's point aim arms at the leg start.
  // Segments use the 1-based ordinal of their target waypoint.
  const keyframes: RoutedKeyframe[] = [];
  const push = (seg: number, at: number, angleOrAim: { angle: number } | { aim: [number, number]; until?: number }, turnRateRadPerSec?: number | null) => {
    if (seg < 1 || seg > targets.length) return; // stale target for a deleted waypoint
    const kf: RoutedKeyframe = { seg, at, ...angleOrAim };
    if (turnRateRadPerSec != null && turnRateRadPerSec > 0) kf.turn_rate = turnRateRadPerSec;
    keyframes.push(kf);
  };
  for (const rt of s.rotTargets ?? []) {
    // an aim whose window ends before the leg does retires at `until`.
    if (rt.kind === "aim") push(rt.segment, rt.at, { aim: [rt.aimX, rt.aimY], ...(rt.until < 1 && rt.until > rt.at ? { until: rt.until } : {}) }, turnRateRadians(rt));
    else if (rt.kind === "angle") push(rt.segment, rt.at, { angle: rt.rad }, turnRateRadians(rt));
  }
  rest.forEach((w, i) => {
    const h = w.heading;
    if (typeof h === "object" && "fixedRad" in h) push(i + 1, 1, { angle: h.fixedRad });
    else if (typeof h === "object" && "facePoint" in h) push(i + 1, 0, { aim: [h.facePoint.x, h.facePoint.y] });
  });

  const obstacleMarginM = s.obstacleMarginM ?? useRobotStore.getState().config.obstacleMarginM ?? 0.10;
  if (!Number.isFinite(obstacleMarginM) || obstacleMarginM < 0) {
    throw new Error("Obstacle margin must be finite and non-negative.");
  }
  const request: RoutedPlanRequest = {
    obstacle_margin_m: obstacleMarginM,
    alliance: ALLIANCE[s.origin ?? "blue"] ?? 0,
    start: { x: start.x, y: start.y, heading: startHeading, ...(startBias ? { bias: biasVector(startBias) } : {}) },
    targets,
    constraints: {
      max_velocity_mps: s.maxV,
      max_acceleration_mps2: s.maxA,
      max_centripetal_mps2: s.maxC,
      ...(s.drivetrain !== 1 && s.maxOmega ? { max_angular_velocity_rad_s: s.maxOmega } : {}),
      ...(s.drivetrain !== 1 && s.maxAlpha ? { max_angular_acceleration_rad_s2: s.maxAlpha } : {}),
      start_velocity_mps: 0,
      end_velocity_mps: endVel,
    },
    drivetrain: s.drivetrain ?? 0,
    track_m: s.trackM ?? 0,
    samples,
  };
  if (s.mecanum && s.drivetrain !== 1) {
    request.mecanum = { mecanum_margin: s.mecanum.mecanumMargin, strafe_efficiency: s.mecanum.strafeEfficiency, turn_radius_m: s.mecanum.turnRadiusM };
  }
  if (angular?.maxAngularVelocityRadS) request.max_angular_velocity_rad_s = angular.maxAngularVelocityRadS;
  if (angular?.maxAngularAccelerationRadS2) request.max_angular_acceleration_rad_s2 = angular.maxAngularAccelerationRadS2;
  if (keyframes.length > 0) request.keyframes = keyframes;
  if (s.avoidZones?.length) request.avoid_regions = s.avoidZones;
  if (s.disableZones?.length) request.disable_zones = s.disableZones;
  if (s.enableZones?.length) request.enable_zones = s.enableZones;
  if (s.footprint) {
    request.footprint = { vertices: s.footprint.vertices };
    if (defaultExtension) request.footprint.extension = defaultExtension;
  }
  if (s.entry) {
    // a robot that flows in plans its first leg from where the drive before
    // hands it over; the authored start stays the route's own
    request.entry = { velocity: [s.entry.vxMps, s.entry.vyMps], omega: s.entry.omegaRadS, heading: s.entry.headingRad,
      at: [s.entry.xM, s.entry.yM] };
  }
  if (s.flowOut) request.flow_out = { cap_mps: s.flowOut.capMps, next: s.flowOut.next, ...(s.flowOut.withEntry ? { with_entry: true } : {}) };
  return request;
}
