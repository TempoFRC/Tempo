import type { Waypoint } from "../../features/paths/pathEditorStore";
import type { PlanResult } from "../../planner/types";
import { waypointSamples } from "../../planner/waypointTiming";
import { sampleAt } from "./trajectory";

export function waypointHeading(st: { waypoints: Waypoint[]; plan: PlanResult | null }, index: number): number {
  if (!st.waypoints[index]) return 0;
  if (st.plan && st.plan.count > 0) return sampleAt(st.plan, waypointSamples(st.plan, st.waypoints)[index] ?? 0).heading;
  for (let i = index; i >= 0; i--) {
    const w = st.waypoints[i];
    if (typeof w.heading !== "object") continue;
    if ("fixedRad" in w.heading) return w.heading.fixedRad;
    return Math.atan2(w.heading.facePoint.y - w.y, w.heading.facePoint.x - w.x);
  }
  return 0;
}
