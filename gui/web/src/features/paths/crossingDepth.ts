import type { PathProject } from "../../workspace/projectStore";

/** stored crossing amounts must survive conversion to physical depth exactly. */
export function crossingDepthIssue(allowanceM: number, hasTarget: boolean): string | null {
  if (!Number.isFinite(allowanceM) || allowanceM < 0) return "allowanceM must be finite and nonnegative.";
  if (!hasTarget && (allowanceM / 2) * 2 !== allowanceM) {
    return "The automatic crossing amount cannot be represented as a crossing depth. Set Crossing depth to zero or a representable positive distance.";
  }
  return null;
}

export function pathCrossingDepthIssues(path: Pick<PathProject, "waypoints">): { path: string; message: string }[] {
  const issues: { path: string; message: string }[] = [];
  path.waypoints.forEach((waypoint, index) => waypoint.crossings?.forEach((crossing, crossingIndex) => {
    const message = crossingDepthIssue(crossing.allowanceM, crossing.target !== undefined);
    if (message) issues.push({
      path: `waypoints.${index}.crossings.${crossingIndex}.allowanceM`,
      message: `Waypoint ${index} crossing ${crossingIndex + 1}: ${message}`,
    });
  }));
  return issues;
}
