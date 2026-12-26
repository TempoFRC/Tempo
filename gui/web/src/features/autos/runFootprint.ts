// the footprint a drive step's own commands give its run, as the Java, Python
// and C++ libraries plan that run (runLegExtensions): each leg of a path
// drive, and the drive to a path's start, which runs the whole run's before,
// during and at commands.
// The preview plans and draws each run with it; a run whose commands change
// no footprint keeps the legs the robot plans for the path (plannedLegExtensions)
// and drives the path's own plan.
import type { PathProject } from "../../workspace/projectStore";
import type { CommandCodeLanguage, NamedCommandLookup, NamedCommandLookupEntry } from "../bindings/commandLookup";
import { commandAlias } from "../bindings/cppNames";
import { plannedLegExtensions, runLegExtensions, type EffectMap, type RunEffectCommand } from "../bindings/extensionResolve";
import type { RobotExtensionSpec, Waypoint } from "../paths/pathEditorStore";
import { legNumber, type RunPath } from "./runCommands";
import { innerNodes, isRunStep, runPathId, type RunCommand, type RunStep, type SetlistNode } from "./tree";

type Legs = Array<RobotExtensionSpec | null>;

/** a run's commands that can change the footprint, as runLegExtensions reads them; a command on a leg the path lacks is left out. */
export function runEffects(entries: readonly RunCommand[], path: RunPath, lookup: NamedCommandLookup): RunEffectCommand[] {
  return entries.flatMap((entry) => {
    if (entry.phase !== "before" && entry.phase !== "during" && entry.phase !== "at" && entry.phase !== "after") return [];
    const command = entry.commandId ? lookup.byId[entry.commandId] : undefined;
    const name = command ? (command.name ?? command.label).trim() : "";
    if (!name) return [];
    const leg = entry.leg == null ? null : legNumber(path, entry.leg);
    if (entry.leg != null && leg == null) return [];
    return [{ name, phase: entry.phase, leg }];
  });
}

/** the phases of a run's own commands footprint inference reads. */
export const RUN_EFFECT_PHASES: ReadonlySet<string> = new Set(["before", "during", "at", "after"]);

/** whether any of `run` changes the footprint. */
const changes = (run: readonly RunEffectCommand[], effects: EffectMap) => run.some((command) => effects.has(command.name.trim()));

/**
 * each leg's footprint on this step's run, index 0 the start. Null when none
 * of the step's own commands changes the footprint, so the run drives the
 * legs as they are.
 */
export function runLegs(step: RunStep, paths: Readonly<Record<string, PathProject>>, lookup: NamedCommandLookup, effects: EffectMap): Legs | null {
  const path = paths[runPathId(step)];
  return path ? legsOn(step.commands ?? [], path, lookup, effects) : null;
}

/** what `commands` leave each leg of `path`; null when they change no footprint. */
function legsOn(commands: readonly RunCommand[], path: RunPath, lookup: NamedCommandLookup, effects: EffectMap): Legs | null {
  const run = runEffects(commands, path, lookup);
  return changes(run, effects) ? runLegExtensions(path.waypoints as Waypoint[], effects, run) : null;
}

/**
 * the Library commands an auto states the footprint of for one of its drives:
 * each command with a footprint effect it adds to the drive itself (before,
 * during, at, after), whatever it changes, since the drive's legs and its
 * connecting drive to the path's start are planned with the run's commands.
 * A command only the path runs is the path's: its legs carry the extension.
 * Where a path's legs carry no extension, a Clear among its own commands
 * still ends a Set the run adds (runLegExtensions walks both), so a run that
 * adds a Set also states the path's Clears.
 */
export function runFootprintBindings(step: RunStep, path: RunPath, lookup: NamedCommandLookup, effects: EffectMap): NamedCommandLookupEntry[] {
  const found = new Map<string, NamedCommandLookupEntry>();
  const add = (command: NamedCommandLookupEntry | undefined) => {
    if (command && effects.has(commandAlias(command)) && !found.has(command.id)) found.set(command.id, command);
  };
  for (const entry of step.commands ?? []) {
    if (RUN_EFFECT_PHASES.has(entry.phase) && entry.commandId) add(lookup.byId[entry.commandId]);
  }
  if ([...found.values()].some((command) => effects.get(commandAlias(command))?.kind === "set")) {
    for (const command of pathClears(path, lookup, effects)) add(command);
  }
  return [...found.values()];
}

/** the Library commands with a Clear effect a path runs as its own waypoint commands. */
export function pathClears(path: RunPath, lookup: NamedCommandLookup, effects: EffectMap): NamedCommandLookupEntry[] {
  const library = Object.values(lookup.byId);
  return path.waypoints.flatMap((waypoint) => (waypoint.events ?? []).flatMap((event) => {
    const command = library.find((entry) => commandAlias(entry) === event.name.trim());
    return command && effects.get(commandAlias(command))?.kind === "clear" ? [command] : [];
  }));
}

/**
 * whether `language` passes `command` as one object robot code holds, which
 * `Tempo.commands().bind(...)` can give its footprint: a C++ handle, or a Java
 * or Python field. A method (`deploy()`) makes a new command at each use.
 */
export function bindsFootprint(command: Pick<NamedCommandLookupEntry, "codeRefs">, language: CommandCodeLanguage): boolean {
  const ref = command.codeRefs[language].trim();
  return language === "cpp" || (ref !== "" && !ref.endsWith("()"));
}

/**
 * whether the preview plans `step`'s run otherwise without `entries`: its legs,
 * or, for a path drive, the connecting drive to the path's start.
 */
export function plansWith(step: RunStep, path: RunPath, lookup: NamedCommandLookup, effects: EffectMap, entries: readonly RunCommand[]): boolean {
  const commands = step.commands ?? [];
  const without = commands.filter((other) => !entries.includes(other));
  const own = plannedLegExtensions(path.waypoints as Waypoint[], effects);
  if (!sameLegs(legsOn(commands, path, lookup, effects) ?? own, legsOn(without, path, lookup, effects) ?? own)) return true;
  return step.kind === "composer"
    && JSON.stringify(connectorExtension(step, lookup, effects)) !== JSON.stringify(connectorExtension({ ...step, commands: without }, lookup, effects));
}

/** the drive to a path's start as a path of one leg, which runs the whole run's commands. */
const CONNECTOR_PATH: RunPath = { name: "", waypoints: [{ x: 0, y: 0, heading: "any" }, { x: 0, y: 0, heading: "any" }] };

/** the drive a path step makes to its path's start: one leg that runs the whole run's commands. Null when they change nothing. */
export function connectorExtension(step: RunStep, lookup: NamedCommandLookup, effects: EffectMap): RobotExtensionSpec | null {
  const run = runEffects(step.commands ?? [], CONNECTOR_PATH, lookup).filter((command) => command.leg == null);
  return changes(run, effects) ? runLegExtensions(CONNECTOR_PATH.waypoints as Waypoint[], effects, run)[1] : null;
}

/** every path drive and drive to a target the auto runs, nested autos included, by node id. An auto that runs itself is not entered again. */
export function runSteps(root: SetlistNode, setlistRoot: (id: string) => SetlistNode | undefined): Map<string, RunStep> {
  const out = new Map<string, RunStep>();
  const visit = (node: SetlistNode, open: ReadonlySet<string>) => {
    if (isRunStep(node)) out.set(node.id, node);
    else if (node.kind === "group" || node.kind === "check") innerNodes(node).forEach((child) => visit(child, open));
    else if (node.kind === "setlist" && !open.has(node.setlistId)) {
      const nested = setlistRoot(node.setlistId);
      if (nested) visit(nested, new Set(open).add(node.setlistId));
    }
  };
  visit(root, new Set());
  return out;
}

/** a footprint some of the auto's runs of a path drive with, and the drive steps that do. */
export interface RunFootprintGroup {
  readonly pathId: string;
  readonly legs: Legs;
  readonly nodeIds: readonly string[];
}

/**
 * the path drives whose own commands give their run another footprint than
 * the path's, grouped by path and footprint in list order: the preview plans
 * each group once, under runPlanKey for each of its steps. A run that ends
 * with the path's own legs joins no group and drives the path's plan.
 */
export function runFootprintGroups(steps: ReadonlyMap<string, RunStep>, paths: Readonly<Record<string, PathProject>>,
  lookup: NamedCommandLookup, effects: EffectMap): RunFootprintGroup[] {
  const groups = new Map<string, { pathId: string; legs: Legs; nodeIds: string[] }>();
  for (const [id, step] of steps) {
    const path = paths[runPathId(step)];
    const legs = path ? runLegs(step, paths, lookup, effects) : null;
    if (!path || !legs || sameLegs(legs, plannedLegExtensions(path.waypoints, effects))) continue;
    const key = `${path.id}\n${JSON.stringify(legs)}`;
    const group = groups.get(key) ?? { pathId: path.id, legs, nodeIds: [] };
    group.nodeIds.push(id);
    groups.set(key, group);
  }
  return [...groups.values()];
}

const sameLegs = (a: Legs, b: Legs) => a.length === b.length && a.every((leg, i) => JSON.stringify(leg) === JSON.stringify(b[i] ?? null));
