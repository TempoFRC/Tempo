import type { Waypoint } from "./pathEditorStore";

/** legacy control fields stay readable until an explicit, undoable conversion. */
export function standardControlIssue(waypoint: Pick<Waypoint, "follow" | "followArg">): string | null {
  if (waypoint.follow !== undefined && waypoint.follow !== "trajectory" && waypoint.follow !== "differential") {
    return `Control '${waypoint.follow}' is no longer available. Use standard control.`;
  }
  if (waypoint.followArg != null) {
    return "Control settings come from Robot Configuration. Use standard control.";
  }
  return null;
}
