import { quantizeDocument } from "../../units/documentPrecision";
import type { Waypoint, ConstraintZone } from "./pathEditorStore";
import { useRobotStore } from "../robot/robotStore";
import type { RobotConfig } from "../robot/deriveConstraints";
import { deriveConstraints } from "../robot/deriveConstraints";
import { defaultPathLimits } from "../robot/defaultLimits";
import { useSettingsStore } from "../settings/settingsStore";
import { chordFractions } from "./heading";
import { configuredAngularLimits, type AngularLimits } from "../robot/angularLimits";
import { SHARE_OF_FULL } from "./speedLevels";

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

/** fractions of the configured robot limits, matching the public Speed enum. */
export const LIMIT_PRESETS = {
  FULL: [1, 1, 1], CAREFUL: [0.8, 0.5, 0.71],
  HALF: [0.5, 0.5, 0.5], CRAWL: [0.25, 0.25, 0.25],
} as const;

/** rated velocity, current and grip budgets behind each budget level, matching the
 *  public Speed enum. HALF and CRAWL take shares of FULL instead (SHARE_OF_FULL). */
export const HARDWARE_BUDGETS = { FULL: [1, 1, 1], CAREFUL: [0.95, 0.85, 0.90] } as const;

/** a share of every one of FULL's limits. An angular limit left unset or at zero
 *  inherits the robot's angular cap, so the share applies to that cap; with no cap
 *  either, it stays unset. Matches the runtime's HALF and CRAWL. */
export function shareOfFull<T extends MotionLimits>(full: T, share: number, robot: AngularLimits): T {
  const inherited = (leg: number | undefined, cap: number) =>
    leg !== undefined && leg > 0 ? leg : Number.isFinite(cap) && cap > 0 ? cap : 0;
  const maxOmega = inherited(full.maxOmega, robot.maxAngularVelocityRadS) * share;
  const maxAlpha = inherited(full.maxAlpha, robot.maxAngularAccelerationRadS2) * share;
  return { ...full, maxV: full.maxV * share, maxA: full.maxA * share, maxC: full.maxC * share,
    ...(maxOmega > 0 ? { maxOmega } : {}), ...(maxAlpha > 0 ? { maxAlpha } : {}) };
}

// the robot store replaces its config object on every edit, so limits derived
// from one config object stay valid for as long as that object is reachable.
const robotLimitsByConfig = new WeakMap<RobotConfig, MotionLimits>();

export function configuredRobotLimits(config = useRobotStore.getState().config): MotionLimits {
  const cached = robotLimitsByConfig.get(config);
  if (cached) return cached;
  const limits = deriveConstraints(config);
  const maxV = limits.velocityLimitMps;
  const budgets = Object.fromEntries(Object.entries(HARDWARE_BUDGETS).map(([name, [v, current, grip]]) => {
    const derived = deriveConstraints(config, { current, grip });
    return [name, { maxV: Math.min(maxV, limits.driveSpeedAt12VMps * v), maxA: derived.maxAccelerationMps2, maxC: derived.maxCentripetalMps2 }];
  })) as Record<keyof typeof HARDWARE_BUDGETS, MotionLimits>;
  const hardwarePresets = { ...budgets, ...Object.fromEntries(Object.entries(SHARE_OF_FULL)
    .map(([name, share]) => [name, shareOfFull(budgets.FULL, share!, configuredAngularLimits(config))])) } as NonNullable<MotionLimits["hardwarePresets"]>;
  const derived = quantizeDocument({ maxV, maxA: limits.maxAccelerationMps2, maxC: limits.maxCentripetalMps2, hardwarePresets });
  robotLimitsByConfig.set(config, derived);
  return derived;
}

export function presetLimits(preset: NonNullable<Waypoint["preset"]>, ceiling: MotionLimits): MotionLimits {
  if (ceiling.hardwarePresets) return { ...ceiling.hardwarePresets[preset] };
  const [v, a, c] = LIMIT_PRESETS[preset];
  return quantizeDocument({ maxV: ceiling.maxV * v, maxA: ceiling.maxA * a, maxC: ceiling.maxC * c });
}

/** Zero selects the robot cap; a positive authored limit cannot exceed that cap. */
export function cappedAngularLimit(value: number | null | undefined, cap: number): number {
  if (value == null || value === 0) return 0;
  return cap > 0 ? Math.min(value, cap) : value;
}

export function effectiveAngularLimits(limits: Pick<MotionLimits, "maxOmega" | "maxAlpha">,
  robot: AngularLimits = configuredAngularLimits(useRobotStore.getState().config)) {
  return {
    maxOmega: cappedAngularLimit(limits.maxOmega, robot.maxAngularVelocityRadS) || robot.maxAngularVelocityRadS,
    maxAlpha: cappedAngularLimit(limits.maxAlpha, robot.maxAngularAccelerationRadS2) || robot.maxAngularAccelerationRadS2,
  };
}

export function resolvedPathLimits(path: MotionLimits & { robotLimits?: boolean },
  robot: AngularLimits = configuredAngularLimits(useRobotStore.getState().config),
  config = useRobotStore.getState().config): MotionLimits {
  const limits = path.robotLimits ? defaultPathLimits(useSettingsStore.getState(), config) : path;
  return quantizeDocument({ maxV: limits.maxV, maxA: limits.maxA, maxC: limits.maxC,
    ...(path.maxOmega === undefined ? {} : { maxOmega: path.robotLimits ? 0 : cappedAngularLimit(path.maxOmega, robot.maxAngularVelocityRadS) }),
    ...(path.maxAlpha === undefined ? {} : { maxAlpha: path.robotLimits ? 0 : cappedAngularLimit(path.maxAlpha, robot.maxAngularAccelerationRadS2) }),
  });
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
  angular: AngularLimits = configuredAngularLimits(useRobotStore.getState().config)) {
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

export function pathLegLimits(path: PathLimits, robot = configuredRobotLimits(),
  angular: AngularLimits = configuredAngularLimits(useRobotStore.getState().config)) {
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
