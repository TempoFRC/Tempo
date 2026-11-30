// what a drive step relates to beyond its own settings, as the context under
// the step list shows it: how far each leg of its run reaches past the
// bumpers, counting the step's own commands the way robot code plans the
// run (runLegExtensions), and the other autos that drive the same path.
import type { AutoProject, PathProject } from "../../workspace/projectStore";
import type { NamedCommandLookup } from "../bindings/commandLookup";
import { matchingExtension, runLegExtensions, type EffectMap } from "../bindings/extensionResolve";
import type { NamedRobotExtension } from "../robot/robotStore";
import type { RobotExtensionSpec } from "../paths/pathEditorStore";
import { runEffects } from "./runFootprint";
import { innerNodes, type RunCommand, type SetlistNode } from "./tree";

export { runEffects } from "./runFootprint";

/** each leg's extension on this run of `path`, index 0 the start, with the run's own `commands` counted. */
export function runExtensions(path: PathProject, commands: readonly RunCommand[], lookup: NamedCommandLookup,
  effects: EffectMap): (RobotExtensionSpec | null)[] {
  return runLegExtensions(path.waypoints, effects, runEffects(commands, path, lookup));
}

/** the autos other than `exceptId` that drive `pathId`, themselves or through an auto one of their steps runs, by name. */
export function autosDriving(pathId: string, autos: Readonly<Record<string, AutoProject>>, exceptId: string): AutoProject[] {
  const drives = (node: SetlistNode, open: ReadonlySet<string>): boolean => {
    if (node.kind === "composer") return node.composerId === pathId;
    if (node.kind === "setlist") {
      const inner = autos[node.setlistId];
      return inner != null && !open.has(inner.id) && drives(inner.root, new Set(open).add(inner.id));
    }
    return innerNodes(node).some((child) => drives(child, open));
  };
  return Object.values(autos).filter((auto) => auto.id !== exceptId && drives(auto.root, new Set([auto.id])))
    .sort((a, b) => a.name.localeCompare(b.name));
}

/**
 * the waypoints that end `legs`: "waypoint 2", "waypoints 1 and 2",
 * "waypoints 1 to 3", "waypoints 1, 3 and 5 to 7"; three or more in a row
 * read as a range.
 */
export function waypointList(legs: readonly number[]): string {
  const parts: string[] = [];
  for (let i = 0; i < legs.length;) {
    let j = i;
    while (j + 1 < legs.length && legs[j + 1] === legs[j] + 1) j++;
    if (j - i >= 2) parts.push(`${legs[i]} to ${legs[j]}`);
    else for (let k = i; k <= j; k++) parts.push(String(legs[k]));
    i = j + 1;
  }
  const words = parts.length === 1 ? parts[0] : `${parts.slice(0, -1).join(", ")} and ${parts[parts.length - 1]}`;
  return `${legs.length === 1 ? "waypoint" : "waypoints"} ${words}`;
}

/**
 * the stretches of a run that reach past the bumpers, by the waypoint each
 * leads to: "Extended on the way to waypoint 2", with the Robot Config
 * extension's name when every such stretch uses the same one: "Intake out on
 * the way to waypoints 1 to 3". Null when none does.
 */
export function extensionWords(extensions: readonly (RobotExtensionSpec | null)[], presets: readonly NamedRobotExtension[]): string | null {
  const legs = extensions.flatMap((ext, leg) => leg > 0 && ext ? [leg] : []);
  if (legs.length === 0) return null;
  const names = new Set(legs.map((leg) => matchingExtension(extensions[leg], presets)?.name.trim() || null));
  const [only] = names;
  return names.size === 1 && only ? `${only} on the way to ${waypointList(legs)}` : `Extended on the way to ${waypointList(legs)}`;
}
