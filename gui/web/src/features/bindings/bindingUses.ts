// where Library's commands and sensors are used: the paths and autos that
// name them, with the path open in the path editor read from the editor.
import { innerNodes, type RunStep, type SetlistNode } from "../autos/tree";
import type { Waypoint } from "../paths/pathEditorStore";
import type { AutoProject, PathProject } from "../../workspace/projectStore";
import type { NormalizedNamedCommand } from "../robot/robotStore";

/** the documents a use is looked for in. `draftWaypoints` are the waypoints of path `draftPathId` open in the editor. */
export interface UseSources {
  autos: Record<string, AutoProject>;
  paths: Record<string, PathProject>;
  draftPathId: string | null;
  draftWaypoints: readonly Waypoint[];
}

export interface BindingUse { id: string; name: string; view: "auto" | "path" }

/** a step with its own run commands: a path drive or a drive to a target. */
const isRunStep = (node: SetlistNode): node is RunStep => node.kind === "composer" || node.kind === "to";

/** the paths that name the command `id` by `pathAlias`, and the autos that run it. */
export function commandUses(id: string | undefined, pathAlias: string | undefined,
  { autos, paths, draftPathId, draftWaypoints, commands }: UseSources & { commands: readonly NormalizedNamedCommand[] }): BindingUse[] {
  const uses: BindingUse[] = [];
  if (!id) return uses;
  // a code-only step runs this command while its code is the command's code name.
  const library = commands.find((command) => command.id === id);
  if (pathAlias?.trim()) {
    const hasAlias = (waypoints: readonly Waypoint[]) => waypoints.some((waypoint) =>
      waypoint.events?.some((event) => event.name.trim() === pathAlias.trim() || event.onEnd?.trim() === pathAlias.trim())
      || waypoint.failCase?.command.trim() === pathAlias.trim()
      || waypoint.arriveWith?.command.trim() === pathAlias.trim());
    for (const path of Object.values(paths)) {
      if (hasAlias(path.waypoints) || (draftPathId === path.id && hasAlias(draftWaypoints))) {
        uses.push({ id: path.id, name: path.name, view: "path" });
      }
    }
  }
  for (const auto of Object.values(autos)) {
    const stack: SetlistNode[] = [auto.root];
    let found = false;
    while (stack.length > 0) {
      const node = stack.pop()!;
      if (node.kind === "command" && (node.commandId === id || node.code && library?.codeRefs?.[node.code.lang] === node.code.text)) found = true;
      if (isRunStep(node) && node.commands?.some((entry) => entry.commandId === id || entry.onEnd === id)) found = true;
      stack.push(...innerNodes(node));
    }
    if (found) uses.push({ id: auto.id, name: auto.name, view: "auto" });
  }
  return uses;
}

/** the paths with a leg that ends early on the sensor `id`, and the autos that check it. */
export function sensorUses(id: string | undefined, { autos, paths, draftPathId, draftWaypoints }: UseSources): BindingUse[] {
  const uses: BindingUse[] = [];
  if (!id) return uses;
  const checks = (waypoints: readonly Waypoint[]) => waypoints.some((waypoint) => waypoint.untilSensor?.trim() === id);
  for (const path of Object.values(paths)) {
    if (checks(path.waypoints) || (draftPathId === path.id && checks(draftWaypoints))) {
      uses.push({ id: path.id, name: path.name, view: "path" });
    }
  }
  // a Check, or the end when or at command of a path drive, that reads the sensor.
  const reads = (node: SetlistNode): boolean =>
    (node.kind === "check" && node.condition.kind === "sensor" && node.condition.sensorId === id)
    || (isRunStep(node) && (node.commands ?? []).some((entry) => entry.untilSensor === id
      || (entry.at?.kind === "sensor" && entry.at.sensorId === id)))
    || innerNodes(node).some(reads);
  for (const auto of Object.values(autos)) {
    if (reads(auto.root)) uses.push({ id: auto.id, name: auto.name, view: "auto" });
  }
  return uses;
}
