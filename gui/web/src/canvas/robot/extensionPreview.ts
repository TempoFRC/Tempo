import type { Waypoint, RobotExtensionSpec } from "../../features/paths/pathEditorStore";
import { plannedLegExtensions, type EffectMap } from "../../features/bindings/extensionResolve";

export function hasExtension(ext: RobotExtensionSpec | null | undefined): ext is RobotExtensionSpec {
  return !!ext && (ext.frontM > 0 || ext.backM > 0 || ext.leftM > 0 || ext.rightM > 0);
}

const EMPTY: EffectMap = new Map();

/** each leg's extension as the robot plans it (plannedLegExtensions), index 0 the start. */
export function segmentExtensions(
  waypoints: Waypoint[],
  effects: EffectMap = EMPTY,
): Array<RobotExtensionSpec | null> {
  return plannedLegExtensions(waypoints, effects);
}

export function extensionForSample(
  extensions: Array<RobotExtensionSpec | null>,
  waypointSampleIndices: number[],
  sampleIndex: number,
): RobotExtensionSpec | null {
  let seg = 1;
  while (seg < waypointSampleIndices.length - 1 && sampleIndex > (waypointSampleIndices[seg] ?? 0)) seg++;
  return extensions[seg] ?? null;
}
