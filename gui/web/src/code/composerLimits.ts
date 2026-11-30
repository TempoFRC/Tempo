import type { Waypoint } from "../features/paths/pathEditorStore";
import { SHARE_OF_FULL } from "../features/paths/speedLevels";
import { HARDWARE_BUDGETS, LIMIT_PRESETS, pathLegLimits, shareOfFull, resolvedPathLimits, type MotionLimits, type PathLimits } from "../features/paths/pathLimits";
import { deriveConstraints } from "../features/robot/deriveConstraints";
import { calculatedPathLimits, defaultPathLimits, withinCeiling } from "../features/robot/defaultLimits";
import { useRobotStore } from "../features/robot/robotStore";
import { useSettingsStore } from "../features/settings/settingsStore";
import { configuredWheelCof } from "../features/robot/wheelTreads";
import { configuredAngularLimits } from "../features/robot/angularLimits";
import { runtimeDriveSpeedAt12V } from "../features/robot/code/robotCodegen";
import { storedNumber } from "../units/measurements";

type Preset = NonNullable<Waypoint["preset"]>;

export function sameMotionLimits(left: MotionLimits, right: MotionLimits): boolean {
  return (["maxV", "maxA", "maxC", "maxOmega", "maxAlpha"] as const).every((key) => (left[key] ?? 0) === (right[key] ?? 0));
}

/** Equal as Composer code prints them: linear limits to three decimals, angular limits to four. */
export function samePrintedLimits(left: MotionLimits, right: MotionLimits): boolean {
  return (["maxV", "maxA", "maxC"] as const).every((key) => storedNumber(left[key] ?? 0, 3) === storedNumber(right[key] ?? 0, 3))
    && (["maxOmega", "maxAlpha"] as const).every((key) => storedNumber(left[key] ?? 0, 4) === storedNumber(right[key] ?? 0, 4));
}

/** Native Speed applies the exported trajectory ceiling to hardware budgets; HALF
 *  and CRAWL are shares of FULL and carry FULL's motor headroom. An exported
 *  mecanum config carries no drive model, so the runtime scales the ceiling by
 *  the level's fractions (Speed.of(TrajectoryConstraints)) and FULL is the
 *  ceiling itself; its angular caps live on that ceiling and are the robot-wide
 *  caps an unset leg limit inherits. */
function nativeSpeedModel(preset: Preset): { limits: MotionLimits; motorHeadroom: number } {
  const share = SHARE_OF_FULL[preset];
  if (share !== undefined) {
    const full = nativeSpeedModel("FULL");
    const robot = configuredAngularLimits(useRobotStore.getState().config);
    return { limits: shareOfFull(full.limits, share, robot), motorHeadroom: full.motorHeadroom };
  }
  const budget = preset as keyof typeof HARDWARE_BUDGETS;
  const config = useRobotStore.getState().config;
  const ceiling = defaultPathLimits(useSettingsStore.getState(), config);
  if (config.drivetrainType === "mecanum") {
    const [v, a, c] = LIMIT_PRESETS[budget];
    return { limits: { maxV: ceiling.maxV * v, maxA: ceiling.maxA * a, maxC: ceiling.maxC * c }, motorHeadroom: Infinity };
  }
  const [velocity, current, grip] = HARDWARE_BUDGETS[budget];
  const hardware = deriveConstraints({ ...config, driveSpeedAt12V: String(runtimeDriveSpeedAt12V(config)) }, { current, grip });
  const centripetal = configuredWheelCof(config) * 9.81 * grip;
  // FULL takes a stated limit above an estimate up to the drivetrain's ceiling from simple
  // physics; CAREFUL budgets the estimates
  const estimates = [hardware.driveSpeedAt12VMps * velocity,
    Math.min(hardware.motorAccelerationMps2, centripetal), centripetal] as const;
  const ceilings = [hardware.ceilings.velocityMps, hardware.ceilings.accelerationMps2,
    hardware.ceilings.centripetalMps2] as const;
  const custom = calculatedPathLimits(useSettingsStore.getState().autoPathLimits);
  const stated = [!custom.maxV, !custom.maxA, !custom.maxC] as const;
  // a calculated limit is left out of the exported config, so the runtime holds the estimate itself.
  const resolve = (value: number, i: 0 | 1 | 2) => !stated[i] ? estimates[i]
    : budget === "FULL" ? withinCeiling(value, estimates[i], ceilings[i]) : Math.min(value, estimates[i]);
  const limits: MotionLimits = {
    maxV: resolve(ceiling.maxV, 0),
    maxA: resolve(ceiling.maxA, 1),
    maxC: resolve(ceiling.maxC, 2),
  };
  return { limits, motorHeadroom: hardware.motorAccelerationMps2 - limits.maxA };
}

export function nativeSpeedLimits(preset: Preset = "FULL"): MotionLimits {
  return nativeSpeedModel(preset).limits;
}

/**
 * A named speed is emitted only when the exported configuration preserves its
 * caps. FULL is the robot's own limits, which code leaves for the runtime to
 * calculate and the editor stores rounded, so it compares as code prints them.
 */
export function composerPreset(preset: Waypoint["preset"], limits: MotionLimits): Waypoint["preset"] {
  if (!preset) return null;
  const native = nativeSpeedModel(preset);
  // Motor arithmetic can differ by an ulp across hosts. Named speeds require
  // at least one acceleration step of headroom below that calculated cap.
  const same = preset === "FULL" ? samePrintedLimits : sameMotionLimits;
  return native.motorHeadroom > 0.001 && same(limits, native.limits) ? preset : null;
}

/**
 * Whether a route's limits are the ones a Composer with no `.limits(...)` call
 * resolves at runtime (Speed.FULL against the exported robot config), to the
 * precision code prints. Only then can the route-wide call be omitted.
 */
export function routeUsesRuntimeDefaults(routeLimits: MotionLimits): boolean {
  return samePrintedLimits(routeLimits, nativeSpeedLimits());
}

export function firstLegUsesPathDefaults(path: PathLimits): boolean {
  const first = pathLegLimits(path)[1];
  return !first || (!first.preset && first.endVel === 0 && sameMotionLimits(first, resolvedPathLimits(path)));
}
