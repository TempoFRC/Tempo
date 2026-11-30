import { innerNodes, type SetlistNode } from "../autos/tree";
import type { AutoProject, PathProject } from "../../workspace/projectStore";
import { firstAutoPath, type AllianceGeometry, type AuthoringAlliance } from "../../planner/allianceFrame";
import { buildNamedCommandLookup, type NamedCommandLookup } from "../bindings/commandLookup";
import { pathRoute } from "../autos/pathRoute";
import { summarizeSetlistRoute } from "../autos/routeSummary";
import { toLegPathId, toStepPaths, toSteps, toTargetPath } from "../autos/toStep";

export interface HomePreviewRoute {
  path: PathProject;
  runtimeAlliance?: AuthoringAlliance;
}

/** what a card draws: the routes it references. */
export interface HomePreview {
  routes: HomePreviewRoute[];
}

interface PreviewSources {
  paths: Readonly<Record<string, PathProject>>;
  autos: Readonly<Record<string, AutoProject>>;
  /** Library's commands, which say whether a step before a drive-to step moves the robot; none when absent. */
  commands?: NamedCommandLookup;
  /** the field the auto's routes are compared on; a path's own when absent. */
  geometry?: AllianceGeometry;
}

/**
 * the legs of the auto's drive-to steps as the Autos page previews them
 * (summarizeSetlistRoute): each from where the step before it leaves the
 * robot, a nested auto's first at each place the auto runs. A leg whose start
 * is unknown, as the auto's first step has, is its target alone.
 */
function toLegRoutes(project: AutoProject, sources: PreviewSources): PathProject[] {
  const setlistRoot = (id: string) => sources.autos[id]?.root;
  const steps = toSteps(project.root, setlistRoot);
  if (steps.size === 0) return [];
  const summary = summarizeSetlistRoute(project.root, {
    hostSetlistId: project.id, composerRoute: (id) => pathRoute(sources.paths[id]), setlistRoot,
    namedCommands: sources.commands ?? NO_COMMANDS, allianceGeometry: sources.geometry,
  });
  const legs = toStepPaths(summary.toLegs, steps, summary.toField);
  return summary.toLegs.flatMap((leg) => {
    const step = steps.get(leg.nodeId);
    return legs.get(toLegPathId(leg)) ?? (step && toTargetPath(step, leg, summary.toField)) ?? [];
  });
}

const NO_COMMANDS: NamedCommandLookup = buildNamedCommandLookup([]);

/** referenced routes and the legs of drive-to steps, without connecting routes. */
export function collectHomePreview(project: AutoProject, sources: PreviewSources): HomePreview {
  const result: HomePreview = { routes: [] };
  const seenPaths = new Set<string>();
  const seenAutos = new Set<string>();
  const seenNodes = new Set<SetlistNode>();
  const pending: SetlistNode[] = [];
  const first = firstAutoPath(project.root, {
    pathById: (id: string) => sources.paths[id], setlistRoot: (id: string) => sources.autos[id]?.root,
  });
  const runtimeAlliance = first ? first.origin ?? "blue" : "neutral";

  const addPath = (id: string) => {
    if (seenPaths.has(id)) return;
    seenPaths.add(id);
    const path = sources.paths[id];
    if (path?.waypoints.some((point) => Number.isFinite(point.x) && Number.isFinite(point.y))) {
      result.routes.push({ path, ...(runtimeAlliance === (path.origin ?? "blue") ? {} : { runtimeAlliance }) });
    }
  };
  const addAuto = (auto: AutoProject) => {
    if (seenAutos.has(auto.id)) return;
    seenAutos.add(auto.id);
    pending.push(auto.root);
  };

  addAuto(project);
  while (pending.length > 0) {
    const node = pending.pop()!;
    if (seenNodes.has(node)) continue;
    seenNodes.add(node);
    if (node.kind === "composer") addPath(node.composerId);
    else if (node.kind === "group" || node.kind === "check") {
      const inner = innerNodes(node);
      for (let index = inner.length - 1; index >= 0; index--) pending.push(inner[index]);
    } else if (node.kind === "setlist") {
      const auto = sources.autos[node.setlistId];
      if (auto) addAuto(auto);
    }
  }
  // a leg is in the frame the auto's routes are compared in, which is the one the card draws in.
  for (const path of toLegRoutes(project, sources)) result.routes.push({ path });
  return result;
}
