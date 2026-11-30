// A differential drivetrain faces along its path. Tempo keeps a waypoint's
// fixed heading on such a robot only where its leg ends at rest, where the
// robot can turn in place: the route's last waypoint, or one the robot stops
// or waits at, or one whose arrival a command drives, after which the next leg
// starts from a stop. Tempo reads a pass-through at 0% as a stop too; the
// editor never writes one, but a document from code may hold it. It cannot
// face a point at all, so a Face point heading is never written for it.
import type { Waypoint } from "./pathEditorStore";
import { useRobotStore, type DrivetrainType } from "../robot/robotStore";

/** the drivetrain code is written for: the one given, else the configured robot's. */
export function codeDrivetrain(drivetrain?: DrivetrainType): DrivetrainType {
  return drivetrain ?? useRobotStore.getState().config.drivetrainType;
}

/** whether the leg ending at waypoint `index` ends with the robot at rest. */
export function legEndsAtRest(waypoints: readonly Waypoint[], index: number): boolean {
  if (index >= waypoints.length - 1) return true;
  const { junction, arriveWith } = waypoints[index];
  if (arriveWith?.command.trim()) return true;
  return junction?.type === "stop" || junction?.type === "wait" || (junction?.type === "smooth" && junction.fraction === 0);
}

/**
 * whether a differential drivetrain's code leaves out waypoint `index`'s
 * heading: a Face point anywhere after the start, or a fixed heading on a leg
 * that does not end at rest. The start heading is the start pose and stays.
 */
export function tankDropsHeading(waypoints: readonly Waypoint[], index: number): boolean {
  const heading = waypoints[index]?.heading;
  if (index < 1 || typeof heading !== "object" || heading === null) return false;
  return "facePoint" in heading || !legEndsAtRest(waypoints, index);
}
