export type PointerAction =
  | { kind: "add" }
  | { kind: "insert"; afterIndex: number }
  | { kind: "select"; index: number }
  | { kind: "select-rot"; id: string }
  | { kind: "clear" };

export interface Hits {
  waypoint: number | null;  // waypoint index
  rot: string | null;       // rotation-target id
  segment: number | null;   // chord segment index -> insert after
}

/** two-arg form: explicit tool mode.
 *  add tool:    segment hit -> insert after segment; empty -> add waypoint.
 *  select tool: waypoint -> select; rot -> select-rot; empty -> clear. */
export function resolvePointerDown(tool: "add" | "select", h: Hits): PointerAction;
/** one-arg form: direct-manipulation (no tool split).
 *  waypoint -> select; rot -> select-rot; segment -> insert; empty -> add. */
export function resolvePointerDown(h: Hits): PointerAction;
export function resolvePointerDown(toolOrHits: "add" | "select" | Hits, h?: Hits): PointerAction {
  if (typeof toolOrHits === "string") {
    const tool = toolOrHits;
    const hits = h!;
    if (tool === "add") {
      return hits.segment !== null ? { kind: "insert", afterIndex: hits.segment } : { kind: "add" };
    }
    if (hits.waypoint !== null) return { kind: "select", index: hits.waypoint };
    if (hits.rot !== null) return { kind: "select-rot", id: hits.rot };
    return { kind: "clear" };
  }
  // direct-manip mode (no tool):
  const hits = toolOrHits;
  if (hits.waypoint !== null) return { kind: "select", index: hits.waypoint };
  if (hits.rot !== null) return { kind: "select-rot", id: hits.rot };
  if (hits.segment !== null) return { kind: "insert", afterIndex: hits.segment };
  return { kind: "add" };
}
