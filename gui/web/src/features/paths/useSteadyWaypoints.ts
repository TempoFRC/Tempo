// the path's waypoints for a view that shows nothing of a bias. A bias drag
// writes the dragged waypoint on every pointer move; a view subscribed to the
// whole array would render again each time for nothing it shows.
import { useCallback, useRef } from "react";
import { useEditorStore, type Waypoint } from "./pathEditorStore";

/** whether `a` and `b` hold the same waypoints apart from their biases. */
export function sameApartFromBias(a: readonly Waypoint[], b: readonly Waypoint[]): boolean {
  if (a.length !== b.length) return false;
  for (let i = 0; i < a.length; i++) {
    const p = a[i], q = b[i];
    if (p === q) continue;
    const keys = new Set([...Object.keys(p), ...Object.keys(q)]);
    for (const key of keys) {
      if (key !== "bias" && !Object.is(p[key as keyof Waypoint], q[key as keyof Waypoint])) return false;
    }
  }
  return true;
}

/**
 * the editor's waypoints, holding the array last returned while a gesture
 * changes nothing but biases. The gesture's end returns the current array,
 * so nothing outlives the drag with an old bias; a view that reads a bias
 * subscribes to the waypoints itself.
 */
export function useSteadyWaypoints(): Waypoint[] {
  const held = useRef<Waypoint[] | null>(null);
  return useEditorStore(useCallback((s) => {
    const last = held.current;
    if (last && s._gesture && last !== s.waypoints && sameApartFromBias(last, s.waypoints)) return last;
    held.current = s.waypoints;
    return s.waypoints;
  }, []));
}

/** waypoint `index` as useSteadyWaypoints holds it: the one last returned while a gesture changes only its bias. */
export function useSteadyWaypoint(index: number): Waypoint | undefined {
  const held = useRef<Waypoint | undefined>(undefined);
  return useEditorStore(useCallback((s) => {
    const last = held.current, w = s.waypoints[index];
    if (last && w && s._gesture && last !== w && sameApartFromBias([last], [w])) return last;
    held.current = w;
    return w;
  }, [index]));
}
