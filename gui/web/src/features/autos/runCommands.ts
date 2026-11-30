import { formatNumber } from "../../units/measurements";
import { capital } from "../../vocabulary/text";
// the commands one run of a path carries in an auto (RunCommand), and the
// rules the Setlist bindings apply to them as they are written. Legs are
// stored by the id of the waypoint that ends them and numbered from 1, as the
// path editor shows them, when code is written.
import type { PathProject } from "../../workspace/projectStore";
import { nameOf, type NameKey } from "../../vocabulary/names";
import { innerNodes, isRunStep, nodeId, type RunCommand, type RunPhase, type RunStep, type SetlistNode } from "./tree";
import { toRunPath } from "./toStep";

/** a run's legs as its commands name them: the waypoints that end them, from the second on. */
export type RunPath = Pick<PathProject, "name" | "waypoints">;

/** the legs a run step's commands name: its path's, or a drive-to step's one leg. */
export function runPath(step: RunStep, paths: Readonly<Record<string, PathProject>>): RunPath | undefined {
  return step.kind === "to" ? toRunPath(step) : paths[step.composerId];
}

/** the phases the editor's names cover: a drive's ways to end early (vocabulary/names.ts). */
export const PHASE_NAME: Readonly<Partial<Record<RunPhase, NameKey>>> = { endWhen: "end.until", giveUpAfter: "end.limit", onFailure: "end.fallback" };

const PHASE_WORD: Readonly<Partial<Record<RunPhase, string>>> = { before: "Before", during: "During", at: "At", after: "After" };

/** each phase as the auto editor names it; `name` reads the editor's names, the current
 *  ones by default, or a component's through useNames so it follows Simple names. */
export function runPhaseLabel(phase: RunPhase, name: (key: NameKey) => string = nameOf): string {
  const key = PHASE_NAME[phase];
  return key ? name(key) : PHASE_WORD[phase] ?? phase;
}

/** the phases that run a command. */
export const COMMAND_PHASES: ReadonlySet<RunPhase> = new Set<RunPhase>(["before", "during", "at", "after", "onFailure"]);

/** the phases a scope, the whole run or one leg, holds at most one of. */
export const SINGLE_PHASES: ReadonlySet<RunPhase> = new Set<RunPhase>(["endWhen", "giveUpAfter", "onFailure"]);

/** a leg's number, counted from 1 as the path editor numbers legs, or null when `path` has no such leg. */
export function legNumber(path: Pick<PathProject, "waypoints"> | undefined, leg: string | undefined): number | null {
  if (!path || leg == null) return null;
  const index = path.waypoints.findIndex((waypoint) => waypoint.id === leg);
  return index >= 1 ? index : null;
}

/**
 * the waypoint a command is listed at: null for the whole drive, else the
 * index of the waypoint whose way there holds it, as `.to(n)` in code and the
 * path editor list it, or undefined when the path no longer has that
 * waypoint. A command before leaving runs at the previous waypoint before the
 * robot leaves for this one.
 */
export function commandWaypoint(entry: Pick<RunCommand, "leg">, path: Pick<PathProject, "waypoints"> | undefined): number | null | undefined {
  if (entry.leg == null) return null;
  return legNumber(path, entry.leg) ?? undefined;
}

/**
 * the waypoint, by its index, whose way there holds a command at waypoint
 * `index` of a path of `count` waypoints, or null when none can: the start
 * has no way there.
 */
export function stretchAt(index: number, count: number): number | null {
  return index >= 1 && index < count ? index : null;
}

/** a waypoint as Waypoint commands name it: Start, or Waypoint and its number. */
export function waypointWord(index: number): string {
  return index === 0 ? "Start" : `Waypoint ${index}`;
}

/** where a command sits in its run's code: the whole run first, then legs in order, a lost leg last. */
function scopeOrder(entry: RunCommand, path: Pick<PathProject, "waypoints"> | undefined): number {
  if (entry.leg == null) return -1;
  return legNumber(path, entry.leg) ?? Number.MAX_SAFE_INTEGER;
}

/**
 * the commands in the order code writes them: the whole run's first, then each
 * leg's in leg order, each scope in its own order. Code has no way back to the
 * whole run after `.at(n)`, so this is the only order that reads back as stored.
 */
export function sortRunCommands(commands: readonly RunCommand[], path: Pick<PathProject, "waypoints"> | undefined): RunCommand[] {
  return commands.map((entry, index) => ({ entry, index, order: scopeOrder(entry, path) }))
    .sort((a, b) => a.order - b.order || a.index - b.index).map(({ entry }) => entry);
}

/** the fields a command keeps when its phase becomes `phase`; the rest belong to the old phase. */
export function withPhase(entry: RunCommand, phase: RunPhase): RunCommand {
  const next: RunCommand = { id: entry.id, phase };
  if (entry.leg != null) next.leg = entry.leg;
  if (COMMAND_PHASES.has(phase)) next.commandId = entry.commandId ?? "";
  if (phase === "during" && entry.phase === "during") {
    if (entry.from != null) next.from = entry.from;
    if (entry.to != null) next.to = entry.to;
    if (entry.onEnd != null) next.onEnd = entry.onEnd;
  }
  if (phase === "at") {
    next.at = entry.at ?? (entry.leg != null ? { kind: "progress", fraction: 0.5 } : { kind: "sensor", sensorId: "" });
  }
  if (phase === "endWhen") {
    if (entry.untilSensor != null) next.untilSensor = entry.untilSensor;
    else next.until = entry.until ?? "";
  }
  if (phase === "giveUpAfter") next.seconds = entry.seconds ?? 3;
  return next;
}

/** a count of seconds as the editor shows it, to the millisecond code writes: "6 s", "0.25 s". */
export function secondsText(seconds: number): string {
  return `${Number.isFinite(seconds) ? formatNumber(seconds) : 0} s`;
}

/** the drive step whose run carries the command `id`, or null. */
export function runCommandStep(root: SetlistNode, id: string): RunStep | null {
  if (isRunStep(root)) return root.commands?.some((entry) => entry.id === id) ? root : null;
  for (const child of innerNodes(root)) {
    const found = runCommandStep(child, id);
    if (found) return found;
  }
  return null;
}

/** a new command for a run: while the run drives, on the whole run. */
export function newRunCommand(): RunCommand {
  return { id: nodeId(), phase: "during", commandId: "" };
}

/** the same command moved to `leg`, or the whole run for undefined, keeping what the new scope allows. */
export function withLeg(entry: RunCommand, leg: string | undefined): RunCommand {
  const next: RunCommand = { ...entry };
  if (leg == null) delete next.leg; else next.leg = leg;
  return next;
}

/** where a command moved to another run lands there, and what the move changes. */
export interface RunCommandLanding {
  /** the leg it covers there, numbered from 1 as legNumber numbers it, or null for the whole run. */
  readonly leg: number | null;
  /** what differs there, in a sentence; absent when every setting holds. */
  readonly change?: string;
  /** why it cannot go there: that run has no leg to hold a point along a leg. */
  readonly refused?: string;
}

/**
 * where `entry`, a command of the run `from`, lands on the run `to`: the leg
 * that ends at the same waypoint, else the leg with the same number, keeping
 * every setting. Where `to` has neither, a point along a leg goes on its last
 * leg, the only kind of scope that measures one, with its share and its wait,
 * and any other command covers the whole run. A whole-run command stays one.
 */
export function runCommandLanding(entry: RunCommand, from: RunPath | undefined, to: RunPath | undefined): RunCommandLanding {
  if (entry.leg == null) return { leg: null };
  const source = legNumber(from, entry.leg);
  const same = legNumber(to, entry.leg);
  if (same != null) return same === source ? { leg: same } : { leg: same, change: `At ${waypointWord(same).toLowerCase()} there.` };
  const legs = to ? Math.max(0, to.waypoints.length - 1) : 0;
  if (source != null && source <= legs) return { leg: source };
  const reason = to && source != null ? ` ${capital(to.name)} has no ${waypointWord(source).toLowerCase()}.` : "";
  if (entry.phase === "at" && entry.at?.kind === "progress") {
    if (legs === 0) return { leg: null, refused: `${to ? capital(to.name) : "Its path"} has no waypoint after its start to measure the way to.` };
    return { leg: legs, change: `${Math.round(entry.at.fraction * 100)}% of the way to ${waypointWord(legs).toLowerCase()} there.${reason}` };
  }
  return { leg: null, change: `Covers the whole drive there.${reason}` };
}


/** every run command in a tree, with the drive step that carries it, in step order. */
export function runCommandsIn(root: SetlistNode): { step: RunStep; command: RunCommand }[] {
  const out: { step: RunStep; command: RunCommand }[] = [];
  const visit = (node: SetlistNode) => {
    if (isRunStep(node)) for (const command of node.commands ?? []) out.push({ step: node, command });
    else if (node.kind === "group") node.children.forEach(visit);
    else if (node.kind === "check") { if (node.yes) visit(node.yes); if (node.no) visit(node.no); }
  };
  visit(root);
  return out;
}

/**
 * `path` with an id on every waypoint, or `path` itself when each has one. A
 * leg is stored by its end waypoint's id, and paths made outside the path
 * editor can lack them.
 */
export function withWaypointIds<T extends Pick<PathProject, "waypoints">>(path: T, mint: () => string): T {
  if (path.waypoints.every((waypoint) => waypoint.id != null)) return path;
  return { ...path, waypoints: path.waypoints.map((waypoint) => waypoint.id != null ? waypoint : { ...waypoint, id: mint() }) };
}
