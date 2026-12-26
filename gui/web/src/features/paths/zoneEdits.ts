// the zones the path field edits in place: avoid zones and keep-ins drawn with
// their own geometry, and speed zones, which span whole legs. Each reads the
// zone from the editor store and writes a new shape or span back.
import { editableShape, legSpan, type ZoneShape } from "../../canvas/input/zoneDrag";
import { quantize } from "../../units/precision";
import { chordFractions } from "./heading";
import { zoneLegs } from "./pathLimits";
import { splitLegFraction } from "./rotationLocks";
import { useEditorStore, type ConstraintZone, type PathItemRef, type Waypoint } from "./pathEditorStore";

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

/**
 * how a waypoint edit renumbers the legs: they keep their numbers ("same"),
 * a waypoint inserted after `afterIndex` splits the next leg at `share` of its
 * length ("insert", insertShare), or waypoint `index` goes and the two legs
 * that met there merge ("delete").
 */
export type LegEdit = { kind: "same" } | { kind: "insert"; afterIndex: number; share: number } | { kind: "delete"; index: number };

/** fraction `at` of leg `leg` of `before`, on the legs the edit leaves. A point on a leg a deleted end waypoint takes with it goes to the end of the route that remains. */
function legPointAfter(edit: LegEdit, before: readonly Waypoint[], leg: number, at: number): { leg: number; at: number } {
  if (edit.kind === "insert") {
    const split = edit.afterIndex + 1;
    if (leg !== split) return { leg: leg > split ? leg + 1 : leg, at };
    const half = splitLegFraction(at, edit.share);
    return { leg: half.second ? leg + 1 : leg, at: half.at };
  }
  if (edit.kind === "delete") {
    const d = edit.index;
    if (d === 0) return leg === 1 ? { leg: 1, at: 0 } : { leg: leg - 1, at };
    if (d === before.length - 1) return leg === d ? { leg: d - 1, at: 1 } : { leg, at };
    if (leg < d || leg > d + 1) return { leg: leg > d + 1 ? leg - 1 : leg, at };
    const length = (a: number, b: number) => Math.hypot(before[b].x - before[a].x, before[b].y - before[a].y);
    const first = length(d - 1, d), total = first + length(d, d + 1);
    const share = total > 1e-9 ? first / total : 0.5;
    return { leg: d, at: leg === d ? at * share : share + at * (1 - share) };
  }
  return { leg, at };
}

/** a stored fraction this close to a waypoint's is at the waypoint. */
const AT_WAYPOINT = 1e-4 + 1e-9;

/**
 * the speed zones after an edit that took the waypoints from `before` to
 * `after`. A zone is stored as fractions of the whole path's straight-line
 * length, which moving, adding or removing any waypoint changes, so each zone
 * is placed again on the legs it covered (renumbered by `edit`), its ends at
 * the same fraction of their legs. A zone on no leg, or a path of no length,
 * keeps what it has. Returns `zones` itself when nothing moves.
 */
export function zonesAfterEdit(zones: ConstraintZone[], before: readonly Waypoint[], after: readonly Waypoint[],
  edit: LegEdit = { kind: "same" }): ConstraintZone[] {
  if (zones.length === 0 || before.length < 2 || after.length < 2) return zones;
  const was = chordFractions(before as Waypoint[]), now = chordFractions(after as Waypoint[]);
  if (was[was.length - 1] !== 1 || now[now.length - 1] !== 1) return zones;
  if (edit.kind === "same" && was.length === now.length && was.every((value, index) => value === now[index])) return zones;
  const covers = (span: { startT: number; endT: number }, first: number, last: number) => {
    const legs = zoneLegs({ waypoints: after as Waypoint[] }, span, now);
    return legs.length === last - first + 1 && legs[0] === first;
  };
  let changed = false;
  const next = zones.map((zone) => {
    const legs = zoneLegs({ waypoints: before as Waypoint[] }, zone, was);
    if (legs.length === 0) return zone;
    const along = (t: number, leg: number, end: boolean) => {
      const lo = was[leg - 1], hi = was[leg];
      if (Math.abs(t - (end ? hi : lo)) <= AT_WAYPOINT) return end ? 1 : 0;
      return hi > lo ? Math.max(0, Math.min(1, (t - lo) / (hi - lo))) : end ? 1 : 0;
    };
    let start = legPointAfter(edit, before, legs[0], along(zone.startT, legs[0], false));
    let end = legPointAfter(edit, before, legs[legs.length - 1], along(zone.endT, legs[legs.length - 1], true));
    // a zone the edit leaves no length of takes the whole leg it is on.
    if (start.leg > end.leg || (start.leg === end.leg && start.at >= end.at)) { start = { leg: start.leg, at: 0 }; end = { leg: start.leg, at: 1 }; }
    const place = (point: { leg: number; at: number }) => now[point.leg - 1] + point.at * (now[point.leg] - now[point.leg - 1]);
    const whole = legSpan(start.leg, end.leg, now);
    let span = {
      startT: start.at === 0 ? whole.startT : Math.max(quantize(place(start), 4), whole.startT),
      endT: end.at === 1 ? whole.endT : Math.min(quantize(place(end), 4), whole.endT),
    };
    if (!covers(span, start.leg, end.leg)) span = whole;
    if (!covers(span, start.leg, end.leg) || (span.startT === zone.startT && span.endT === zone.endT)) return zone;
    changed = true;
    return { ...zone, ...span };
  });
  return changed ? next : zones;
}
