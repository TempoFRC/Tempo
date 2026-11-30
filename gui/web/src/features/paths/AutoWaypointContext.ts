// what the path editor's waypoint list and inspector read while an auto edits
// one of its drives in place: the auto's own commands at each waypoint, and
// the wording that names the path's own limits as the default.
import { createContext, useContext } from "react";

export interface AutoWaypoints {
  /** how many of the auto's own commands run at waypoint `index`. */
  commandsAt(index: number): number;
}

export const AutoWaypointContext = createContext<AutoWaypoints | null>(null);

/** the auto that edits this path in place, or null in the path editor. */
export function useAutoWaypoints(): AutoWaypoints | null {
  return useContext(AutoWaypointContext);
}
