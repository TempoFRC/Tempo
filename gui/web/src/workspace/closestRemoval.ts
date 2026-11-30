// the closest spot items a load takes out of a saved project, since Tempo has
// no closest spot: closest spot steps in autos, the other spots of a waypoint
// whose leg ended at the closest spot, and spot sets. The stores hold the
// project without them, so the next save writes none. The app lists them in a
// notice, saved beside the project, until it is dismissed, so a reload before
// it is read keeps it.
import { create } from "zustand";
import { plural } from "../vocabulary/text";
import type { SetlistNode } from "../features/autos/tree";
import { loadPersisted, save } from "./persist";

/**
 * the step that leads an Until the leader finishes group once the closest
 * spot step that led it is taken out: its kind and what it drives, runs or
 * waits, named when the notice is shown.
 */
export interface RemovedLeader {
  readonly kind: "composer" | "command" | "setlist" | "wait" | "group" | "check";
  /** the path, command or auto it names; absent for a wait, group or check. */
  readonly ref?: string;
  /** a wait's seconds. */
  readonly seconds?: number;
}

export type ClosestRemoval =
  | {
    readonly kind: "auto"; readonly id: string; readonly name: string; readonly steps: number;
    /** the step that now leads each Until the leader finishes group a closest spot step led. */
    readonly leaders?: readonly RemovedLeader[];
  }
  /** `waypoints` are waypoint indexes, 0 the start; each keeps its own pose and heading. */
  | { readonly kind: "path"; readonly id: string; readonly name: string; readonly waypoints: readonly number[] }
  | { readonly kind: "spotSet"; readonly id: string; readonly name: string };

interface ClosestRemovalState {
  removals: readonly ClosestRemoval[];
}

export const useClosestRemovalStore = create<ClosestRemovalState>(() => ({ removals: [] }));

const K_REMOVALS = "tempo.closestRemovals.v1", F_REMOVALS = "tempo-closest-removals-v1.json";

let pending: ClosestRemoval[] | null = null;

const sameItem = (a: ClosestRemoval, b: ClosestRemoval) => a.kind === b.kind && a.id === b.id;

/** `entries` after `kept`, each replacing a kept entry for the same item. */
function merged(kept: readonly ClosestRemoval[], entries: readonly ClosestRemoval[]): ClosestRemoval[] {
  return [...kept.filter((entry) => !entries.some((next) => sameItem(entry, next))), ...entries];
}

function store(removals: readonly ClosestRemoval[]): void {
  useClosestRemovalStore.setState({ removals });
  save(K_REMOVALS, F_REMOVALS, removals);
}

function publish(entries: readonly ClosestRemoval[]): void {
  if (entries.length === 0) return;
  store(merged(useClosestRemovalStore.getState().removals, entries));
}

/**
 * the saved notice back in the store, ahead of anything this run's loads
 * listed; an entry that cannot be read is dropped.
 */
export async function hydrateClosestRemovals(): Promise<void> {
  const saved = await loadPersisted<unknown>(K_REMOVALS, F_REMOVALS);
  const kept = Array.isArray(saved) ? saved.flatMap((entry) => readRemoval(entry) ?? []) : [];
  if (kept.length === 0) return;
  store(merged(kept, useClosestRemovalStore.getState().removals));
}

const isString = (value: unknown): value is string => typeof value === "string";

function readLeader(raw: unknown): RemovedLeader | null {
  if (raw === null || typeof raw !== "object" || Array.isArray(raw)) return null;
  const { kind, ref, seconds } = raw as Record<string, unknown>;
  if (kind !== "composer" && kind !== "command" && kind !== "setlist" && kind !== "wait" && kind !== "group" && kind !== "check") return null;
  return {
    kind,
    ...(isString(ref) ? { ref } : {}),
    ...(typeof seconds === "number" && Number.isFinite(seconds) ? { seconds } : {}),
  };
}

/** a saved notice entry, or null when it cannot be read. */
function readRemoval(raw: unknown): ClosestRemoval | null {
  if (raw === null || typeof raw !== "object" || Array.isArray(raw)) return null;
  const value = raw as Record<string, unknown>;
  if (!isString(value.id) || !isString(value.name)) return null;
  const { id, name } = value;
  switch (value.kind) {
    case "auto": {
      if (typeof value.steps !== "number" || !Number.isInteger(value.steps) || value.steps < 1) return null;
      const leaders = Array.isArray(value.leaders) ? value.leaders.flatMap((leader) => readLeader(leader) ?? []) : [];
      return { kind: "auto", id, name, steps: value.steps, ...(leaders.length > 0 ? { leaders } : {}) };
    }
    case "path": {
      if (!Array.isArray(value.waypoints)) return null;
      const waypoints = value.waypoints.filter((index): index is number => Number.isInteger(index) && index >= 0);
      return waypoints.length > 0 ? { kind: "path", id, name, waypoints } : null;
    }
    case "spotSet":
      return { kind: "spotSet", id, name };
    default:
      return null;
  }
}

/** the step that leads a group now, as a notice entry names it. */
export function removedLeader(node: SetlistNode): RemovedLeader {
  switch (node.kind) {
    case "composer": return { kind: "composer", ref: node.composerId };
    // a drive to a target names no path, and reads as a drive.
    case "to": return { kind: "composer" };
    case "command": return { kind: "command", ref: node.commandId };
    case "setlist": return { kind: "setlist", ref: node.setlistId };
    case "wait": return { kind: "wait", seconds: node.seconds };
    default: return { kind: node.kind };
  }
}

/** record what one item's load took out; a later record for the same item replaces it. */
export function noteClosestRemoval(entry: ClosestRemoval): void {
  if (pending) pending.push(entry);
  else publish([entry]);
}

/**
 * runs `load` and publishes what it took out only when it returns, so a load
 * that is refused partway lists nothing.
 */
export function collectClosestRemovals<T>(load: () => T): T {
  const outer = pending;
  const collected: ClosestRemoval[] = [];
  pending = collected;
  try {
    const result = load();
    if (outer) outer.push(...collected);
    else publish(collected);
    return result;
  } finally {
    pending = outer;
  }
}

export function dismissClosestRemovals(): void {
  store([]);
}

/** how the notice names the step that leads a group now: "Drive Score Left". */
export type LeaderName = (leader: RemovedLeader) => string;

/** a leader named by its kind alone, for a notice shown without the project's names. */
export const leaderKind: LeaderName = (leader) => ({
  composer: "a path drive", command: "a command", setlist: "another auto",
  wait: "a wait", group: "a group", check: "a check",
})[leader.kind];


const joined = (names: readonly string[]) =>
  names.length === 1 ? names[0] : `${names.slice(0, -1).join(", ")} and ${names[names.length - 1]}`;

/** "waypoint 3 now ends at its own pose", "waypoints 2 and 3 now end at their own poses". */
function waypointList(indexes: readonly number[]): string {
  const others = indexes.filter((index) => index !== 0);
  const subject = joined([
    ...(indexes.includes(0) ? ["the start"] : []),
    ...(others.length === 0 ? [] : [`${others.length === 1 ? "waypoint" : "waypoints"} ${joined(others.map(String))}`]),
  ]);
  return indexes.length === 1 ? `${subject} now ends at its own pose` : `${subject} now end at their own poses`;
}

function describe(removal: ClosestRemoval, leaderName: LeaderName): string {
  switch (removal.kind) {
    case "auto": return [
      `auto "${removal.name}": ${plural(removal.steps, "closest spot step", "closest spot steps")}`,
      ...(removal.leaders ?? []).map((leader) =>
        `a group led by a closest spot step now ends when ${leaderName(leader)} finishes`),
    ].join("; ");
    case "path": return `path "${removal.name}": ${waypointList(removal.waypoints)}`;
    case "spotSet": return `spot set "${removal.name}"`;
  }
}

const KIND_ORDER: readonly ClosestRemoval["kind"][] = ["auto", "path", "spotSet"];

/**
 * the notice for `removals`, autos first, then paths, then spot sets, with
 * each group's new leader named by `leaderName`; null when the load took
 * nothing out.
 */
export function closestRemovalNotice(removals: readonly ClosestRemoval[], leaderName: LeaderName = leaderKind): string | null {
  if (removals.length === 0) return null;
  const listed = KIND_ORDER.flatMap((kind) => removals.filter((removal) => removal.kind === kind));
  return `Closest spot was removed from Tempo. This project's closest spot items were taken out: ${listed.map((removal) => describe(removal, leaderName)).join("; ")}.`;
}

/** the closest spot keys a saved waypoint can hold. */
const WAYPOINT_KEYS = ["spots", "spotHeadingRad"] as const;

/** whether a saved waypoint holds closest spot data. */
export function holdsClosestSpots(waypoint: object): boolean {
  return WAYPOINT_KEYS.some((key) => Object.hasOwn(waypoint, key));
}

/**
 * `waypoint` without its closest spot data, and whether it ended its leg at
 * the closest of several spots. Its own position and heading, the first spot,
 * stay. An empty list of other spots, or a first spot heading alone, ended
 * the leg at the waypoint already.
 */
export function withoutClosestSpots<T extends object>(waypoint: T): { waypoint: T; ended: boolean } {
  if (!holdsClosestSpots(waypoint)) return { waypoint, ended: false };
  const { spots, spotHeadingRad: _heading, ...rest } = waypoint as T & { spots?: unknown; spotHeadingRad?: unknown };
  return { waypoint: rest as T, ended: Array.isArray(spots) ? spots.length > 0 : spots != null };
}

/** the spot sets a saved bindings file lists, by id and name, in its order. */
export function savedSpotSets(rawBindings: unknown): { id: string; name: string }[] {
  if (rawBindings === null || typeof rawBindings !== "object" || Array.isArray(rawBindings)) return [];
  const sets = (rawBindings as Record<string, unknown>).spotSets;
  if (!Array.isArray(sets)) return [];
  const seen = new Set<string>();
  const out: { id: string; name: string }[] = [];
  for (const entry of sets) {
    if (entry === null || typeof entry !== "object" || Array.isArray(entry)) continue;
    const { id, label } = entry as Record<string, unknown>;
    if (typeof id !== "string" || !id.trim() || seen.has(id.trim())) continue;
    seen.add(id.trim());
    out.push({ id: id.trim(), name: typeof label === "string" && label.trim() ? label.trim() : id.trim() });
  }
  return out;
}
