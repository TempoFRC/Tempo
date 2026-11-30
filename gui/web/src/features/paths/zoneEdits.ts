// the zones the path field edits in place: avoid zones and keep-ins drawn with
// their own geometry, and speed zones, which span whole legs. Each reads the
// zone from the editor store and writes a new shape or span back.
import { editableShape, legSpan, type ZoneShape } from "../../canvas/input/zoneDrag";
import { chordFractions } from "./heading";
import { zoneLegs } from "./pathLimits";
import { useEditorStore, type PathItemRef, type Waypoint } from "./pathEditorStore";

type EditorState = ReturnType<typeof useEditorStore.getState>;

/** a zone with its own geometry: an avoid zone by its index, or a leg's keep-in by its waypoint. */
export type ShapedZoneRef = Extract<PathItemRef, { kind: "avoid" } | { kind: "keepIn" }>;

export interface ShapedZone { ref: ShapedZoneRef; shape: ZoneShape }

/** every zone the field can move or resize, keep-ins after avoid zones, as the field draws them. */
export function shapedZones(st: Pick<EditorState, "avoidZones" | "waypoints">): ShapedZone[] {
  const out: ShapedZone[] = [];
  st.avoidZones.forEach((region, index) => {
    const shape = editableShape(region);
    if (shape) out.push({ ref: { kind: "avoid", index }, shape });
  });
  st.waypoints.forEach((w, index) => {
    const shape = index > 0 && w.id ? editableShape(w.keepIn) : null;
    if (shape) out.push({ ref: { kind: "keepIn", waypointId: w.id! }, shape });
  });
  return out;
}

export function sameZoneRef(a: ShapedZoneRef | null, b: PathItemRef | null): boolean {
  if (!a || !b || a.kind !== b.kind) return false;
  return a.kind === "avoid" ? a.index === (b as { index: number }).index : a.waypointId === (b as { waypointId: string }).waypointId;
}

/** the zone's shape as the store holds it now, or null once it is gone or no longer has its own geometry. */
export function zoneShape(st: Pick<EditorState, "avoidZones" | "waypoints">, ref: ShapedZoneRef): ZoneShape | null {
  if (ref.kind === "avoid") return editableShape(st.avoidZones[ref.index]);
  const w = st.waypoints.find((wp) => wp.id === ref.waypointId);
  return w ? editableShape(w.keepIn) : null;
}

/** writes the zone's new shape. Inside a gesture it adds no undo step of its own. */
export function writeZoneShape(ref: ShapedZoneRef, shape: ZoneShape): void {
  const st = useEditorStore.getState();
  if (ref.kind === "avoid") {
    if (!st.avoidZones[ref.index]) return;
    st.setAvoidance({ avoidZones: st.avoidZones.map((region, index) => index === ref.index ? shape : region) });
    return;
  }
  const index = st.waypoints.findIndex((w) => w.id === ref.waypointId);
  // a keep-in is a rectangle or a circle; a square is an avoid-zone shape alone.
  if (index > 0 && shape.kind !== "square") st.updateWaypoint(index, { keepIn: shape });
}

/**
 * adds a drawn zone of the tool's kind: an avoid zone at the end of the list,
 * or a keep-in on leg `leg`, in place of the one it had. Returns its ref.
 */
export function addDrawnZone(tool: "avoid" | "keepIn", shape: Extract<ZoneShape, { kind: "rect" }>, leg: number): ShapedZoneRef | null {
  const st = useEditorStore.getState();
  if (tool === "avoid") {
    st.setAvoidance({ avoidZones: [...st.avoidZones, shape] });
    return { kind: "avoid", index: useEditorStore.getState().avoidZones.length - 1 };
  }
  const w: Waypoint | undefined = st.waypoints[leg];
  if (leg < 1 || !w?.id) return null;
  st.updateWaypoint(leg, { keepIn: shape });
  return { kind: "keepIn", waypointId: w.id };
}

/** the first and last leg a speed zone covers, or null where it covers none. */
export function speedZoneLegs(st: Pick<EditorState, "waypoints" | "constraintZones">, id: string): [number, number] | null {
  const zone = st.constraintZones.find((z) => z.id === id);
  const legs = zone ? zoneLegs(st, zone) : [];
  return legs.length ? [legs[0], legs[legs.length - 1]] : null;
}

/** sets the speed zone to cover legs `first` to `last`, unless it already does. */
export function writeSpeedLegs(id: string, first: number, last: number): void {
  const st = useEditorStore.getState();
  const now = speedZoneLegs(st, id);
  if (now && now[0] === first && now[1] === last) return;
  st.updateZone(id, legSpan(first, last, chordFractions(st.waypoints)));
}
