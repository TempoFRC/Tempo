// the footprint a drive step's own commands give its run, as the Java, Python
// and C++ libraries plan that run (runLegExtensions): each leg of a path
// drive, and the drive to a path's start, which runs the whole run's before,
// during and at commands.
// The preview plans and draws each run with it; a run whose commands change
// no footprint keeps the legs the robot plans for the path (plannedLegExtensions)
// and drives the path's own plan.
import type { PathProject } from "../../workspace/projectStore";
import type { NamedCommandLookup } from "../bindings/commandLookup";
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

/** whether any of `run` changes the footprint. */
const changes = (run: readonly RunEffectCommand[], effects: EffectMap) => run.some((command) => effects.has(command.name.trim()));

/**
 * each leg's footprint on this step's run, index 0 the start. Null when none
 * of the step's own commands changes the footprint, so the run drives the
 * legs as they are.
 */
export function runLegs(step: RunStep, paths: Readonly<Record<string, PathProject>>, lookup: NamedCommandLookup, effects: EffectMap): Legs | null {
  const path = paths[runPathId(step)];
  if (!path) return null;
  const run = runEffects(step.commands ?? [], path, lookup);
  return changes(run, effects) ? runLegExtensions(path.waypoints as Waypoint[], effects, run) : null;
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
