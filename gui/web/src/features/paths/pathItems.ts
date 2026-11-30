// the items on a path besides its waypoints, as the panel lists, names,
// removes and places them: game-pack region defaults, avoid and keep-in zones,
// speed zones, terrain crossings, rotation targets, aims, Rotation Locks and
// Keys, extensions and commands. Each names its leg by the waypoint it leads to.
import type { AvoidZoneSpec } from "../../code/codegen";
import { sampleAt } from "../../canvas/path/trajectory";
import { chordPlan, routePoint } from "../../canvas/path/routeEvents";
import { waypointSamples } from "../../planner/waypointTiming";
import type { PlanResult } from "../../planner/types";
import type { GamePack } from "../packs/packStore";
import { resolvedPackShapes } from "../packs/resolveShapes";
import { shapeBounds } from "../packs/geometry";
import { chordFractions } from "./heading";
import { lockMarkers, nextMarkerKind } from "./rotationLocks";
import { zoneLegs } from "./pathLimits";
import { useEditorStore, type PathItem, type PathTool, type Waypoint } from "./pathEditorStore";

type EditorState = ReturnType<typeof useEditorStore.getState>;

/** the kind of mark beside an item in the list, which picks its color. */
export type ItemTone = "pack" | "rotation" | "avoid" | "keepIn" | "speed" | "crossing" | "lock" | "aim" | "extension" | "command";

export interface PathItemRow {
  key: string;
  item: PathItem;
  label: string;
  /** where the item applies: "path", "leg 2", "legs 1–3", "3 regions". */
  scope: string;
  tone: ItemTone;
}

const legs = (list: readonly number[]) => list.length === 0 ? "no leg"
  : list.length === 1 ? `leg ${list[0]}` : `legs ${list[0]}–${list[list.length - 1]}`;

/** the region names a pack's avoid defaults cover, plus those the path turned on or off. */
export function packDefaultIds(pack: GamePack | null, s: Pick<EditorState, "enableZones" | "disableZones">): string[] {
  return [...new Set([
    ...(pack ? resolvedPackShapes(pack).filter((shape) => shape.bucket === "region" && shape.region?.effect === "avoid").map((shape) => shape.id) : []),
    ...s.enableZones, ...s.disableZones,
  ])];
}

export function regionName(region: AvoidZoneSpec | NonNullable<Waypoint["keepIn"]>): string {
  return region.kind === "zone" || region.kind === "near" ? region.id
    : ({ rect: "Rectangle", circle: "Circle", square: "Square" } as const)[region.kind];
}

/**
 * every item on the path in list order: the pack's defaults, then each leg's
 * items in route order, with avoid zones (which apply to the whole path) and
 * speed zones (which span legs) after them. A Lock and the Key that releases
 * it list as one row.
 */
export function pathItemRows(s: Pick<EditorState, "waypoints" | "rotTargets" | "avoidZones" | "enableZones" | "disableZones" | "constraintZones">,
  pack: GamePack | null, names: { angle: (rad: number) => string; speed: (mps: number) => string; command: (id: string) => string; keepIn: string; differential: boolean }): PathItemRow[] {
  const rows: PathItemRow[] = [];
  const defaults = packDefaultIds(pack, s);
  if (defaults.length) rows.push({ key: "pack", item: { kind: "packDefaults" }, label: "Game-pack defaults",
    scope: `${defaults.length} ${defaults.length === 1 ? "region" : "regions"}`, tone: "pack" });
  const locks = lockMarkers(s.rotTargets).slice().sort((a, b) => a.segment - b.segment || a.at - b.at);
  const pairedKeys = new Set<string>();
  s.waypoints.forEach((w, leg) => {
    if (leg === 0) return;
    for (const r of s.rotTargets) {
      if (r.segment !== leg || names.differential && r.kind !== "lock" && r.kind !== "key") continue;
      if (r.kind === "angle") rows.push({ key: `rot:${r.id}`, item: { kind: "rot", id: r.id }, label: `Rotation target · ${names.angle(r.rad)}`, scope: `leg ${leg}`, tone: "rotation" });
      else if (r.kind === "aim") rows.push({ key: `rot:${r.id}`, item: { kind: "rot", id: r.id }, label: `Aim · ${r.poseId ? "saved point" : "custom point"}`, scope: `leg ${leg}`, tone: "aim" });
    }
    for (const lock of locks) {
      if (lock.segment !== leg || lock.kind !== "lock" || names.differential) continue;
      const after = locks.find((m) => m.kind === "key" && !pairedKeys.has(m.id)
        && (m.segment > lock.segment || (m.segment === lock.segment && m.at >= lock.at)));
      if (after) pairedKeys.add(after.id);
      rows.push({ key: `rot:${lock.id}`, item: { kind: "rot", id: lock.id }, label: after ? "Lock → Key" : "Lock",
        scope: after && after.segment !== leg ? `leg ${leg}–${after.segment}` : `leg ${leg}`, tone: "lock" });
    }
    (w.crossings ?? []).forEach((crossing, index) => rows.push({ key: `cross:${w.id}:${index}`,
      item: { kind: "crossing", waypointId: w.id!, index }, label: `Cross ${crossing.terrainId || "terrain"}`, scope: `leg ${leg}`, tone: "crossing" }));
    if (w.keepIn) rows.push({ key: `keep:${w.id}`, item: { kind: "keepIn", waypointId: w.id! }, label: `${names.keepIn} · ${regionName(w.keepIn)}`, scope: `leg ${leg}`, tone: "keepIn" });
    if (w.extensionMode === "custom" || w.extensionMode === "none" || (w.extensionMode == null && w.extension)) {
      rows.push({ key: `ext:${w.id}`, item: { kind: "extension", waypointId: w.id! },
        label: w.extensionMode === "none" ? "No extension" : "Extension", scope: `leg ${leg}`, tone: "extension" });
    }
    for (const event of w.events ?? []) rows.push({ key: `cmd:${event.id}`, item: { kind: "command", index: leg, eventId: event.id },
      label: event.name ? names.command(event.name) : "Unassigned command", scope: `leg ${leg}`, tone: "command" });
  });
  for (const key of locks) {
    if (key.kind !== "key" || pairedKeys.has(key.id) || names.differential) continue;
    rows.push({ key: `rot:${key.id}`, item: { kind: "rot", id: key.id }, label: "Key", scope: `leg ${key.segment}`, tone: "lock" });
  }
  s.avoidZones.forEach((region, index) => rows.push({ key: `avoid:${index}`, item: { kind: "avoid", index },
    label: `Avoid · ${regionName(region)}`, scope: "path", tone: "avoid" }));
  for (const zone of s.constraintZones) rows.push({ key: `zone:${zone.id}`, item: { kind: "zone", id: zone.id },
    label: zone.maxVel != null ? `Speed zone · ${names.speed(zone.maxVel)}` : `Speed zone · ${zone.name || "unnamed"}`,
    scope: legs(zoneLegs({ waypoints: s.waypoints }, zone)), tone: "speed" });
  return rows;
}

/** the waypoint index an item rides on, or -1 for a path-wide item or one that is gone. */
export function itemLeg(s: Pick<EditorState, "waypoints" | "rotTargets">, item: PathItem): number {
  switch (item.kind) {
    case "keepIn": case "crossing": case "extension": return s.waypoints.findIndex((w) => w.id === item.waypointId);
    case "rot": return s.rotTargets.find((r) => r.id === item.id)?.segment ?? -1;
    case "command": return item.index;
    default: return -1;
  }
}

/** whether the item still exists on the path. */
export function itemExists(s: Pick<EditorState, "waypoints" | "rotTargets" | "avoidZones" | "constraintZones">, item: PathItem, pack: GamePack | null,
  avoidance: Pick<EditorState, "enableZones" | "disableZones">): boolean {
  const leg = itemLeg(s, item);
  switch (item.kind) {
    case "packDefaults": return packDefaultIds(pack, avoidance).length > 0;
    case "avoid": return s.avoidZones[item.index] != null;
    case "zone": return s.constraintZones.some((zone) => zone.id === item.id);
    case "rot": return leg > 0;
    case "keepIn": return leg > 0 && s.waypoints[leg].keepIn != null;
    case "crossing": return leg > 0 && s.waypoints[leg].crossings?.[item.index] != null;
    case "extension": {
      const w = s.waypoints[leg];
      return leg > 0 && (w.extensionMode === "custom" || w.extensionMode === "none" || (w.extensionMode == null && !!w.extension));
    }
    case "command": return s.waypoints[leg]?.events?.some((event) => event.id === item.eventId) ?? false;
  }
}

/** removes the item from the path as one undo step and clears the selection. */
export function deletePathItem(item: PathItem): void {
  const st = useEditorStore.getState();
  const leg = itemLeg(st, item);
  st.selectItem(null);
  switch (item.kind) {
    case "packDefaults": st.setAvoidance({ enableZones: [], disableZones: [] }); return;
    case "avoid": st.setAvoidance({ avoidZones: st.avoidZones.filter((_, index) => index !== item.index) }); return;
    case "zone": st.deleteZone(item.id); return;
    case "rot": st.deleteRotTarget(item.id); return;
    case "command": st.deleteEvent(item.index, item.eventId); return;
    case "keepIn": if (leg > 0) st.updateWaypoint(leg, { keepIn: null }); return;
    case "crossing": if (leg > 0) st.updateWaypoint(leg, { crossings: (st.waypoints[leg].crossings ?? []).filter((_, index) => index !== item.index) }); return;
    case "extension": if (leg > 0) st.updateWaypoint(leg, { extensionMode: undefined, extension: undefined }); return;
  }
}

/** a spot on the planned route: the leg it is on, the fraction of that leg's distance, the path-wide chord fraction and the route's heading there. */
export interface RouteSpot { leg: number; at: number; pathT: number; heading: number; x: number; y: number }

/**
 * the spot on the route nearest field point (x, y). It reads the plan where
 * there is one and the straight chords between waypoints otherwise, so a
 * path still planning takes items too.
 */
export function routeSpotAt(plan: PlanResult | null, waypoints: readonly Waypoint[], x: number, y: number): RouteSpot | null {
  if (waypoints.length < 2) return null;
  const route = plan && plan.count > 1 ? plan : chordPlan(waypoints);
  const wpIdx = waypointSamples(route, waypoints);
  // the nearest point on any sample segment, as a fractional sample index.
  let best = 0, bestD = Infinity;
  for (let i = 1; i < route.count; i++) {
    const a = sampleAt(route, i - 1), b = sampleAt(route, i);
    const dx = b.x - a.x, dy = b.y - a.y, len2 = dx * dx + dy * dy;
    const u = len2 === 0 ? 0 : Math.max(0, Math.min(1, ((x - a.x) * dx + (y - a.y) * dy) / len2));
    const d = Math.hypot(x - (a.x + u * dx), y - (a.y + u * dy));
    if (d < bestD) { bestD = d; best = i - 1 + u; }
  }
  let leg = 1;
  while (leg < waypoints.length - 1 && best > (wpIdx[leg] ?? 0)) leg++;
  const from = wpIdx[leg - 1] ?? 0, to = Math.max(from, wpIdx[leg] ?? route.count - 1);
  const along = (end: number) => {
    let total = 0;
    for (let i = from + 1; i <= Math.min(to, Math.floor(end)); i++) {
      const a = sampleAt(route, i - 1), b = sampleAt(route, i);
      total += Math.hypot(b.x - a.x, b.y - a.y);
    }
    const lo = Math.floor(end);
    if (end > lo && lo >= from && lo < to) {
      const a = sampleAt(route, lo), b = sampleAt(route, lo + 1);
      total += Math.hypot(b.x - a.x, b.y - a.y) * (end - lo);
    }
    return total;
  };
  const length = along(to);
  const at = length > 1e-9 ? Math.max(0, Math.min(1, along(Math.max(from, Math.min(to, best))) / length)) : 0.5;
  const frac = chordFractions(waypoints as Waypoint[]);
  // the robot's heading at the sample the spot follows; rounding instead could take the next leg's at a waypoint.
  const point = routePoint(route, best);
  const heading = sampleAt(route, Math.floor(best)).heading;
  return { leg, at, pathT: frac[leg - 1] + (frac[leg] - frac[leg - 1]) * at, heading, x: point.x, y: point.y };
}

const round = (value: number) => Math.round(value * 100) / 100;

/**
 * places one item of `tool`'s kind at field point (x, y) and selects it.
 * Avoid and keep-in zones are centered on the point; the aim point is the
 * point; every item that rides a leg goes on the leg nearest the point, where
 * the route passes it. Returns whether an item was placed.
 */
export function placeItemAt(tool: Exclude<PathTool, "select" | "waypoint">, x: number, y: number, pack: GamePack | null): boolean {
  const st = useEditorStore.getState();
  if (tool === "avoid") {
    st.setAvoidance({ avoidZones: [...st.avoidZones, { kind: "rect", minX: round(x - 1), minY: round(y - 1), maxX: round(x + 1), maxY: round(y + 1) }] });
    st.selectItem({ kind: "avoid", index: useEditorStore.getState().avoidZones.length - 1 });
    return true;
  }
  const spot = routeSpotAt(st.plan, st.waypoints, x, y);
  if (!spot) return false;
  const leg = spot.leg, at = Math.round(spot.at * 100) / 100;
  const waypoint = st.waypoints[leg];
  switch (tool) {
    case "keepIn": {
      if (!waypoint.keepIn) st.updateWaypoint(leg, { keepIn: { kind: "rect", minX: round(x - 1), minY: round(y - 1), maxX: round(x + 1), maxY: round(y + 1) } });
      st.selectItem({ kind: "keepIn", waypointId: waypoint.id! });
      return true;
    }
    case "speed": {
      st.beginGesture();
      st.addZone();
      const id = useEditorStore.getState().selectedZone!;
      st.updateZone(id, { startT: Math.max(0, round(spot.pathT - 0.1)), endT: Math.min(1, round(spot.pathT + 0.1)) });
      st.endGesture();
      st.selectItem({ kind: "zone", id });
      return true;
    }
    case "crossing": {
      const terrains = pack ? resolvedPackShapes(pack).filter((shape) => shape.bucket === "terrain") : [];
      const nearest = terrains.map((shape) => {
        const b = shapeBounds(shape.geom);
        return { id: shape.id, d: b ? Math.hypot((b.min[0] + b.max[0]) / 2 - x, (b.min[1] + b.max[1]) / 2 - y) : Infinity };
      }).sort((a, b) => a.d - b.d)[0];
      const crossings = waypoint.crossings ?? [];
      st.updateWaypoint(leg, { crossings: [...crossings, { terrainId: nearest?.id ?? "", allowanceM: 0 }] });
      st.selectItem({ kind: "crossing", waypointId: waypoint.id!, index: crossings.length });
      return true;
    }
    case "aim": {
      st.beginGesture();
      st.addRotTarget(leg, at, 0);
      const id = useEditorStore.getState().selectedRot!;
      st.setRotTargetKind(id, "aim");
      st.updateRotTarget(id, { aimX: round(x), aimY: round(y), until: 1 });
      st.endGesture();
      st.selectItem({ kind: "rot", id });
      return true;
    }
    case "rotation": {
      st.addRotTarget(leg, at, Math.round(spot.heading * 1e4) / 1e4);
      st.selectItem({ kind: "rot", id: useEditorStore.getState().selectedRot! });
      return true;
    }
    case "lock": {
      st.addLockMarker(leg, at, nextMarkerKind(st.rotTargets, leg, at));
      st.selectItem({ kind: "rot", id: useEditorStore.getState().selectedRot! });
      return true;
    }
    case "extension": {
      if (!(waypoint.extensionMode === "custom" || waypoint.extensionMode === "none")) {
        st.updateWaypoint(leg, { extensionMode: "custom", extension: waypoint.extension ?? { frontM: 0, backM: 0, leftM: 0, rightM: 0 } });
      }
      st.selectItem({ kind: "extension", waypointId: waypoint.id! });
      return true;
    }
  }
}

/** the key an item's row in On this path and its editor in the panel both carry. */
export function itemKey(item: PathItem): string {
  switch (item.kind) {
    case "packDefaults": return "pack";
    case "avoid": return `avoid:${item.index}`;
    case "zone": return `zone:${item.id}`;
    case "rot": return `rot:${item.id}`;
    case "command": return `cmd:${item.eventId}`;
    case "keepIn": return `keep:${item.waypointId}`;
    case "crossing": return `cross:${item.waypointId}:${item.index}`;
    case "extension": return `ext:${item.waypointId}`;
  }
}
