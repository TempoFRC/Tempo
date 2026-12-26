import { quantizeDocument } from "../../units/documentPrecision";
import type { Waypoint, ConstraintZone } from "./pathEditorStore";
import { useRobotStore } from "../robot/robotStore";
import { defaultPathLimits, type DefaultPathLimits } from "../robot/defaultLimits";
import { useSettingsStore } from "../settings/settingsStore";
import { chordFractions } from "./heading";
import type { AngularLimits } from "../robot/angularLimits";
import { plannedAngularLimits, plannedPathLimits, runtimeLimits, type RuntimeLimits } from "../robot/runtimeLimits";

export interface MotionLimits {
  maxV: number; maxA: number; maxC: number;
  maxOmega?: number;
  maxAlpha?: number;
  hardwarePresets?: Record<NonNullable<Waypoint["preset"]>, MotionLimits>;
}
export interface PathLimits extends MotionLimits {
  waypoints: Waypoint[];
  constraintZones?: ConstraintZone[];
  endVel?: number;
  robotLimits?: boolean;
}

/** fractions of a limit set that carries no speed levels of its own, matching the public Speed enum. */
export const LIMIT_PRESETS = {
  FULL: [1, 1, 1], CAREFUL: [0.8, 0.5, 0.71],
  HALF: [0.5, 0.5, 0.5], CRAWL: [0.25, 0.25, 0.25],
} as const;

/** the robot-wide angular limits robot code runs every route under (runtimeLimits.ts). */
export function robotAngularLimits(config = useRobotStore.getState().config, settings: DefaultPathLimits = useSettingsStore.getState()): AngularLimits {
  return plannedAngularLimits(config, settings);
}

const robotLimitsByRuntime = new WeakMap<RuntimeLimits, MotionLimits>();

/**
 * The limits robot code resolves from the robot config: its `Speed.FULL`, which every leg's
 * own limits are lowered to, and each speed level. FULL holds the team's default path limits
 * within the drivetrain's ceilings and any measured limits, and the levels follow it.
 */
export function configuredRobotLimits(config = useRobotStore.getState().config, settings: DefaultPathLimits = useSettingsStore.getState()): MotionLimits {
  const runtime = runtimeLimits(config, settings);
  const cached = robotLimitsByRuntime.get(runtime);
  if (cached) return cached;
  const { FULL } = runtime.levels;
  const derived = quantizeDocument({ maxV: FULL.maxV, maxA: FULL.maxA, maxC: FULL.maxC, hardwarePresets: runtime.levels });
  robotLimitsByRuntime.set(runtime, derived);
  return derived;
}

export function presetLimits(preset: NonNullable<Waypoint["preset"]>, ceiling: MotionLimits): MotionLimits {
  if (ceiling.hardwarePresets) return { ...ceiling.hardwarePresets[preset] };
  const [v, a, c] = LIMIT_PRESETS[preset];
  return quantizeDocument({ maxV: ceiling.maxV * v, maxA: ceiling.maxA * a, maxC: ceiling.maxC * c });
}

/**
 * `limits` as the robot runs them: a velocity, acceleration or centripetal limit above the
 * robot's Speed.FULL is lowered to it, as robot code lowers a leg's own limits
 * (auto_runtime::resolve in the core). A FULL limit that is not a positive finite number
 * lowers nothing.
 */
export function withinRobotLimits<T extends MotionLimits>(limits: T, robot: MotionLimits = configuredRobotLimits()): T {
  const lowered = (value: number, full: number) => Number.isFinite(full) && full > 0 ? Math.min(value, full) : value;
  return { ...limits, maxV: lowered(limits.maxV, robot.maxV), maxA: lowered(limits.maxA, robot.maxA), maxC: lowered(limits.maxC, robot.maxC) };
}

/** Zero selects the robot cap; a positive authored limit cannot exceed that cap. */
export function cappedAngularLimit(value: number | null | undefined, cap: number): number {
  if (value == null || value === 0) return 0;
  return cap > 0 ? Math.min(value, cap) : value;
}

export function effectiveAngularLimits(limits: Pick<MotionLimits, "maxOmega" | "maxAlpha">,
  robot: AngularLimits = robotAngularLimits()) {
  return {
    maxOmega: cappedAngularLimit(limits.maxOmega, robot.maxAngularVelocityRadS) || robot.maxAngularVelocityRadS,
    maxAlpha: cappedAngularLimit(limits.maxAlpha, robot.maxAngularAccelerationRadS2) || robot.maxAngularAccelerationRadS2,
  };
}

/**
 * A path's default limits as planning and code take them: its own as authored, or for a
 * path that follows the robot's defaults the robot's Speed.FULL, which is what a route with
 * no limits of its own runs. A path document holds `storedPathLimits`.
 */
export function resolvedPathLimits(path: MotionLimits & { robotLimits?: boolean },
  robot: AngularLimits = robotAngularLimits(),
  config = useRobotStore.getState().config): MotionLimits {
  const limits = path.robotLimits ? plannedPathLimits(useSettingsStore.getState(), config) : path;
  return quantizeDocument({ maxV: limits.maxV, maxA: limits.maxA, maxC: limits.maxC,
    ...(path.maxOmega === undefined ? {} : { maxOmega: path.robotLimits ? 0 : cappedAngularLimit(path.maxOmega, robot.maxAngularVelocityRadS) }),
    ...(path.maxAlpha === undefined ? {} : { maxAlpha: path.robotLimits ? 0 : cappedAngularLimit(path.maxAlpha, robot.maxAngularAccelerationRadS2) }),
  });
}

/**
 * The default limits a path document holds: its own, or for a path that follows the robot's
 * defaults the values Robot Configuration holds, entered or calculated. Those are what the
 * path keeps when it takes limits of its own, so a robot whose limits rise later raises it
 * too; what the robot lowers them to is resolved where they are planned and written.
 */
export function storedPathLimits(path: MotionLimits & { robotLimits?: boolean },
  robot: AngularLimits = robotAngularLimits(),
  config = useRobotStore.getState().config): MotionLimits {
  const resolved = resolvedPathLimits(path, robot, config);
  return path.robotLimits ? { ...resolved, ...defaultPathLimits(useSettingsStore.getState(), config) } : resolved;
}

/** zones constrain every intersected leg. This is the same span emitted as per-leg limits.
 *  Callers walking several zones over one path pass the chord fractions once. */
export function zoneLegs(path: Pick<PathLimits, "waypoints">, zone: Pick<ConstraintZone, "startT" | "endT">,
  fractions = chordFractions(path.waypoints)): number[] {
  if (zone.startT >= zone.endT) return [];
  return path.waypoints.flatMap((_, index) => index > 0
    && zone.startT < fractions[index] && zone.endT > fractions[index - 1] ? [index] : []);
}

/** legs whose limits a zone lowers: the zone intersects them and carries a velocity or acceleration cap. */
export function zonedLegs(path: Pick<PathLimits, "waypoints" | "constraintZones">): Set<number> {
  const fractions = chordFractions(path.waypoints);
  return new Set((path.constraintZones ?? []).filter((zone) => zone.maxVel != null || zone.maxAccel != null || (zone.maxAngVel ?? 0) > 0 || (zone.maxAngAccel ?? 0) > 0)
    .flatMap((zone) => zoneLegs(path, zone, fractions)));
}

/** bands use the same whole-leg span as planning and code generation. */
export function visibleZoneRanges(path: Pick<PathLimits, "waypoints" | "constraintZones">): ConstraintZone[] {
  const fractions = chordFractions(path.waypoints);
  return (path.constraintZones ?? []).flatMap((zone) => {
    const legs = zoneLegs(path, zone, fractions);
    return legs.length ? [{ ...zone, startT: fractions[legs[0] - 1], endT: fractions[legs[legs.length - 1]] }] : [];
  });
}

/** motion limits before local zone caps; sourceIndex zero denotes path defaults. */
export function authoredLegLimits(path: PathLimits, robot = configuredRobotLimits(),
  angular: AngularLimits = robotAngularLimits()) {
  const defaults = resolvedPathLimits(path, angular);
  let active: MotionLimits & { preset: Waypoint["preset"]; sourceIndex: number } = {
    ...defaults, preset: null, sourceIndex: 0,
  };
  return path.waypoints.map((w, index) => {
    if (index === 0 || w.inheritLimits) return { ...active };
    const custom = w.maxVel != null || w.maxAccel != null || w.maxCentripetal != null || w.maxAngVel != null || w.maxAngAccel != null;
    active = w.preset ? { ...presetLimits(w.preset, robot), preset: w.preset, sourceIndex: index } : {
      maxV: w.maxVel ?? defaults.maxV, maxA: w.maxAccel ?? defaults.maxA, maxC: w.maxCentripetal ?? defaults.maxC,
      ...(w.maxAngVel == null && defaults.maxOmega === undefined ? {} : { maxOmega: cappedAngularLimit(w.maxAngVel ?? defaults.maxOmega, angular.maxAngularVelocityRadS) }),
      ...(w.maxAngAccel == null && defaults.maxAlpha === undefined ? {} : { maxAlpha: cappedAngularLimit(w.maxAngAccel ?? defaults.maxAlpha, angular.maxAngularAccelerationRadS2) }),
      preset: null, sourceIndex: custom ? index : 0,
    };
    return { ...active };
  });
}

/** each leg's limits as authored, with the speed zones over it: the values code generation writes. */
export function pathLegLimits(path: PathLimits, robot = configuredRobotLimits(),
  angular: AngularLimits = robotAngularLimits()) {
  const authored = authoredLegLimits(path, robot, angular);
  const zonesByLeg = path.waypoints.map(() => [] as ConstraintZone[]);
  const fractions = chordFractions(path.waypoints);
  for (const zone of path.constraintZones ?? []) for (const leg of zoneLegs(path, zone, fractions)) zonesByLeg[leg].push(zone);
  return path.waypoints.map((w, index) => {
    const base = authored[index];
    const limits = { maxV: base.maxV, maxA: base.maxA, maxC: base.maxC,
      ...(base.maxOmega === undefined ? {} : { maxOmega: base.maxOmega }),
      ...(base.maxAlpha === undefined ? {} : { maxAlpha: base.maxAlpha }),
      endVel: w.endVel ?? (index === path.waypoints.length - 1 ? path.endVel ?? 0 : 0) };
    for (const zone of zonesByLeg[index]) {
      if (zone.maxVel != null) limits.maxV = Math.min(limits.maxV, zone.maxVel);
      if (zone.maxAccel != null) limits.maxA = Math.min(limits.maxA, zone.maxAccel);
      if ((zone.maxAngVel ?? 0) > 0) limits.maxOmega = Math.min(effectiveAngularLimits(limits, angular).maxOmega || Infinity, zone.maxAngVel!);
      if ((zone.maxAngAccel ?? 0) > 0) limits.maxAlpha = Math.min(effectiveAngularLimits(limits, angular).maxAlpha || Infinity, zone.maxAngAccel!);
    }
    const preset = limits.maxV === base.maxV && limits.maxA === base.maxA && limits.endVel === 0
      && (limits.maxOmega ?? 0) === (base.maxOmega ?? 0) && (limits.maxAlpha ?? 0) === (base.maxAlpha ?? 0) ? base.preset : null;
    return { ...limits, preset };
  });
}

/**
 * Each leg's limits as the robot runs them: `pathLegLimits` within the robot's Speed.FULL.
 * The preview plans with these, and the inspectors show them wherever they differ from the
 * authored values.
 */
export function plannedLegLimits(path: PathLimits, robot = configuredRobotLimits(),
  angular: AngularLimits = robotAngularLimits()) {
  return pathLegLimits(path, robot, angular).map((leg) => withinRobotLimits(leg, robot));
}
