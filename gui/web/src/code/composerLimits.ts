import type { Waypoint } from "../features/paths/pathEditorStore";
import { pathLegLimits, resolvedPathLimits, type MotionLimits, type PathLimits } from "../features/paths/pathLimits";
import { SHARE_OF_FULL } from "../features/paths/speedLevels";
import { runtimeLimits } from "../features/robot/runtimeLimits";
import { useRobotStore } from "../features/robot/robotStore";
import { useSettingsStore } from "../features/settings/settingsStore";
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

/** the speed levels robot code resolves from the exported robot config (runtimeLimits.ts). */
const runtime = () => runtimeLimits(useRobotStore.getState().config, useSettingsStore.getState());

/** a speed level's limits as the runtime resolves them, unrounded. */
export function nativeSpeedLimits(preset: Preset = "FULL"): MotionLimits {
  return runtime().levels[preset];
}

/**
 * A named speed is emitted only when the exported configuration preserves its
 * caps. FULL is the robot's own limits, which code leaves for the runtime to
 * calculate and the editor stores rounded, so it compares as code prints them.
 * HALF and CRAWL are named only where the runtime's hold the same turn limits.
 */
export function composerPreset(preset: Waypoint["preset"], limits: MotionLimits): Waypoint["preset"] {
  if (!preset) return null;
  const native = runtime();
  if (SHARE_OF_FULL[preset] !== undefined && !native.sharesTurnLimits) return null;
  // Motor arithmetic can differ by an ulp across hosts. Named speeds require
  // at least one acceleration step of headroom below that calculated cap.
  const same = preset === "FULL" ? samePrintedLimits : sameMotionLimits;
  return native.motorHeadroom > 0.001 && same(limits, native.levels[preset]) ? preset : null;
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
