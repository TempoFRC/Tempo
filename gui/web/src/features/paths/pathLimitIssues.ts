import { authoredLegLimits, pathLegLimits, resolvedPathLimits, type PathLimits } from "./pathLimits";

export const DRIVE_CURRENT_ISSUE = "Drive current budget cannot overcome calibrated drivetrain losses at 12 V. Check measured speed at 12 V and drive current, or choose another limits preset.";

/** Zero velocity produces a 1650 s trajectory; motion caps must be finite and positive. */
export function acceptLimit(n: number): boolean {
  return Number.isFinite(n) && n > 0;
}

export function accelerationLimitIssue(maxA: number, hardwareDerived = false): string | undefined {
  if (acceptLimit(maxA)) return undefined;
  return hardwareDerived && maxA === 0 ? DRIVE_CURRENT_ISSUE
    : "Acceleration limit must be finite and greater than zero.";
}

/** shared preview/export check; zero acceleration cannot describe a moving path. */
export function pathLimitsIssue(path: PathLimits): string | undefined {
  return pathLimitsProblem(path)?.message;
}

/** `pathLimitsIssue`, with the waypoint whose limits it is about when a waypoint's are. */
export function pathLimitsProblem(path: PathLimits): { message: string; waypoint?: number } | undefined {
  const places: [label: string, limits: { maxOmega?: number | null; maxAlpha?: number | null }, waypoint?: number][] = [
    ["Path", path],
    ...path.waypoints.map((waypoint, index): [string, { maxOmega?: number | null; maxAlpha?: number | null }, number] =>
      [`Waypoint ${index}`, { maxOmega: waypoint.maxAngVel, maxAlpha: waypoint.maxAngAccel }, index]),
    ...(path.constraintZones ?? []).map((zone): [string, { maxOmega?: number | null; maxAlpha?: number | null }] =>
      [`Speed zone ${zone.name}`, { maxOmega: zone.maxAngVel, maxAlpha: zone.maxAngAccel }]),
  ];
  for (const [label, limits, waypoint] of places) {
    if ([limits.maxOmega, limits.maxAlpha].some((value) => value != null && (!Number.isFinite(value) || value < 0))) {
      const message = `${label}: Angular limits must be finite and nonnegative. Zero inherits the robot limit.`;
      return waypoint === undefined ? { message } : { message, waypoint };
    }
  }
  const defaults = accelerationLimitIssue(resolvedPathLimits(path).maxA, path.robotLimits);
  if (defaults) return { message: `Path limits: ${defaults}` };
  const legs = pathLegLimits(path);
  const authored = authoredLegLimits(path);
  for (let index = 1; index < legs.length; index++) {
    const issue = accelerationLimitIssue(legs[index].maxA, !!authored[index].preset);
    if (issue) return { message: `Waypoint ${index}: ${issue}`, waypoint: index };
  }
  return undefined;
}
