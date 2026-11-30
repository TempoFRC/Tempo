import type { NamedPose } from "./poseStore";

/** the kind a saved entry is, as the list and the inspector name it. */
export function kindLabel(pose: NamedPose): "Waypoint" | "Landmark" {
  return pose.kind === "landmark" ? "Landmark" : "Waypoint";
}
