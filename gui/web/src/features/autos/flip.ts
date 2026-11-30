// Left/right flips point drive steps at copies named "<path> (mirrored)" and
// tagged with mirrorOf, leaving originals unchanged. Reuse an existing copy
// only if it exactly mirrors the current original; otherwise create one.
// Flipping a mirrored step back selects its original. If the copy differs
// from that original's mirror, changedCopies lists it because the drive will
// omit those edits. If the original was deleted, mirror the copy under the
// original's name and tag it with the copy so another flip returns to it.
import { quantizeDocument } from "../../units/documentPrecision";
import type { PathProject } from "../../workspace/projectStore";
import type { GamePack } from "../packs/packStore";
import { mirrorPath } from "../paths/mirrorPath";
import { findNode, type GroupNode, type CheckSide, type SetlistNode } from "./tree";
import { uniqueName } from "../../workspace/names";
import { withWaypointIds } from "./runCommands";
import { toRunPath } from "./toStep";
import { FIELD } from "../../canvas/field/fieldRender";

export interface FlipResult {
  readonly root: GroupNode;
  /** mirrored copies made for this flip, to add to the project. */
  readonly created: readonly PathProject[];
  /** drive steps that now point at a different path, and drive-to steps whose target moved. */
  readonly flipped: number;
  /** existing paths given waypoint ids for this flip, to write back to the project. */
  readonly withIds: readonly PathProject[];
  /** IDs of copies whose steps are being flipped back to the original paths.
   *  Each listed copy differs from its original's current mirror. */
  readonly changedCopies: readonly string[];
}

export interface FlipInput {
  readonly root: GroupNode;
  readonly paths: Readonly<Record<string, PathProject>>;
  readonly pack?: GamePack | null;
  readonly now: number;
  readonly newId: () => string;
}

// fields that identify or file a path rather than describe its route.
const IDENTITY = new Set(["id", "name", "codeName", "createdAt", "updatedAt", "thumb", "folder", "mirrorOf"]);
// a waypoint's id names it and is not part of the route either.
const routeOf = (path: PathProject) => {
  const stored = quantizeDocument(path);
  return JSON.stringify(Object.entries({ ...stored, waypoints: stored.waypoints.map(({ id: _id, ...rest }) => rest) })
    .filter(([key, value]) => !IDENTITY.has(key) && value !== undefined)
    .sort(([a], [b]) => a.localeCompare(b)));
};

/** "Depot Run (mirrored) 2" -> "Depot Run". */
const originalName = (name: string) => name.replace(/ \(mirrored\)( \d+)?$/, "") || name;

/**
 * flip every drive step under `nodeId`, or the whole auto for null. Steps
 * that run another auto are left alone. Throws the mirror's own error when a path cannot be
 * mirrored, for example a terrain crossing with no left/right counterpart.
 */
export function planFlip(input: FlipInput, nodeId: string | null): FlipResult {
  const target = nodeId == null ? input.root : findNode(input.root, nodeId);
  if (!target) return { root: input.root, created: [], flipped: 0, withIds: [], changedCopies: [] };
  const created: PathProject[] = [];
  const withIds = new Map<string, PathProject>();
  const changedCopies = new Set<string>();
  const names = new Set(Object.values(input.paths).map((path) => path.name));
  const lookup = (id: string) => withIds.get(id) ?? input.paths[id] ?? created.find((path) => path.id === id);
  // an original the pack can no longer mirror (a terrain crossing with no left/right counterpart) has no exact mirror.
  const mirrorsExactly = (copy: PathProject, original: PathProject): boolean => {
    try { return routeOf(mirrorPath(original, input.pack)) === routeOf(copy); } catch { return false; }
  };
  const counterpart = (pathId: string): string | null => {
    const path = lookup(pathId);
    if (!path) return null;
    const original = path.mirrorOf ? lookup(path.mirrorOf) : undefined;
    if (original) {
      if (!mirrorsExactly(path, original)) changedCopies.add(path.id);
      return original.id;
    }
    const mirrored = mirrorPath(path, input.pack);
    const route = routeOf(mirrored);
    const existing = [...Object.values(input.paths), ...created]
      .find((candidate) => candidate.mirrorOf === path.id && routeOf(candidate) === route);
    if (existing) return existing.id;
    const { codeName: _codeName, ...rest } = mirrored;
    const name = uniqueName(path.mirrorOf ? originalName(path.name) : `${path.name} (mirrored)`, names);
    names.add(name);
    // a copy has an id on every waypoint from the start: opening it to edit
    // (ensureWaypointIds) changes nothing in it, and an undone flip still
    // finds it unedited.
    const copy = withWaypointIds<PathProject>({ ...rest, id: input.newId(), name, createdAt: input.now, updatedAt: input.now, thumb: null, mirrorOf: path.id }, input.newId);
    created.push(copy);
    return copy.id;
  };
  let flipped = 0;
  const flip = (node: SetlistNode): SetlistNode => {
    if (node.kind === "group") return { ...node, children: node.children.map(flip) };
    if (node.kind === "check") return { ...node, yes: node.yes && flip(node.yes) as CheckSide, no: node.no && flip(node.no) as CheckSide };
    if (node.kind === "to") {
      // a target mirrors as a waypoint at its place does: across the field's left/right line, its heading and bias with it.
      if (node.code) return node;
      const [, mirrored] = mirrorPath({
        id: "", name: "", createdAt: 0, updatedAt: 0, fieldLen: input.pack?.fieldLen ?? FIELD.L, fieldWid: input.pack?.fieldWid ?? FIELD.W,
        maxV: 0, maxA: 0, maxC: 0, waypoints: toRunPath(node).waypoints,
      }, input.pack).waypoints;
      const heading = mirrored.heading;
      // a mirrored target stands apart from the saved waypoint it followed, as a mirrored path's waypoints do.
      const { headingRad: _heading, bias: _bias, poseId: _poseId, ...rest } = node;
      flipped++;
      return { ...rest, x: mirrored.x, y: mirrored.y,
        ...(typeof heading === "object" && "fixedRad" in heading ? { headingRad: heading.fixedRad } : {}),
        ...(mirrored.bias ? { bias: mirrored.bias } : {}) };
    }
    if (node.kind !== "composer") return node;
    const next = counterpart(node.composerId);
    if (next == null || next === node.composerId) return node;
    flipped++;
    if (node.commands?.some((entry) => entry.leg != null)) giveIds(node.composerId, next);
    const commands = node.commands?.map((entry) => ({ ...entry, ...(entry.leg == null ? {} : { leg: sameLeg(entry.leg, node.composerId, next) }) }));
    return { ...node, composerId: next, ...(commands ? { commands } : {}) };
  };
  // a run's command stays on the leg of the same number: a mirror keeps its waypoints in order.
  const sameLeg = (leg: string, from: string, to: string): string => {
    const index = lookup(from)?.waypoints.findIndex((waypoint) => waypoint.id === leg) ?? -1;
    return index >= 0 ? lookup(to)?.waypoints[index]?.id ?? leg : leg;
  };
  // a leg is stored by its end waypoint's id, so the path a step flips onto
  // needs one on every waypoint: the id at the same place on the path it
  // leaves, which a flip back then finds again, or a new one. A copy made
  // here has them already.
  const giveIds = (from: string, to: string): void => {
    const source = lookup(from), path = lookup(to);
    if (!source || !path || path.waypoints.every((waypoint) => waypoint.id != null)) return;
    const used = new Set(path.waypoints.flatMap((waypoint) => waypoint.id == null ? [] : [waypoint.id]));
    const waypoints = path.waypoints.map((waypoint, index) => {
      if (waypoint.id != null) return waypoint;
      const same = source.waypoints[index]?.id;
      const id = same != null && !used.has(same) ? same : input.newId();
      used.add(id);
      return { ...waypoint, id };
    });
    withIds.set(to, { ...path, waypoints });
  };
  const replace = (node: SetlistNode): SetlistNode => {
    if (node.id === target.id) return flip(node);
    if (node.kind === "check") return { ...node, yes: node.yes && replace(node.yes) as CheckSide, no: node.no && replace(node.no) as CheckSide };
    return node.kind === "group" ? { ...node, children: node.children.map(replace) } : node;
  };
  const root = replace(input.root) as GroupNode;
  return { root, created, flipped, withIds: [...withIds.values()], changedCopies: [...changedCopies] };
}
