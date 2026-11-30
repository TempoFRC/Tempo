import { quantizeDocument } from "../../units/documentPrecision";
import { persistChecked } from "../../workspace/persist";
import { practiceRealm } from "../../workspace/activity";
import { useProjectStore, type PathProject } from "../../workspace/projectStore";
import { enqueueBindingsPersistence } from "../bindings/bindingsStore";
import { isPathOpen, useEditorStore, type Waypoint } from "../paths/pathEditorStore";
import { usePoseStore } from "../poses/poseStore";
import { StaleImportError } from "./staleImport";

const PATHS_KEY = "tempo.paths.v2";
const PATHS_FILE = "tempo-paths-v2.json";

function detachedExternalChanges(path: PathProject, previous: PathProject): PathProject {
  const previousById = new Map(previous.waypoints.filter((point) => point.id).map((point) => [point.id, point]));
  const waypoints = path.waypoints.map((point, index): Waypoint => {
    const before = point.id ? previousById.get(point.id) : previous.waypoints[index];
    const linkedHeading = typeof point.heading === "object" && "fixedRad" in point.heading ? point.heading.fixedRad : undefined;
    const previousHeading = before && typeof before.heading === "object" && "fixedRad" in before.heading
      ? before.heading.fixedRad : point.poseId ? usePoseStore.getState().poses[point.poseId]?.headingRad : undefined;
    const changed = !before || point.x !== before.x || point.y !== before.y
      || (linkedHeading !== undefined && linkedHeading !== previousHeading);
    // Source edits belong to this path; changed coordinates no longer follow a shared pose.
    const next = point.poseId && changed ? { ...point, poseId: null } : point;
    if (!next.crossings?.some((crossing) => crossing.target?.poseId)) return next;
    return { ...next, crossings: next.crossings.map((crossing, crossingIndex) => {
      const target = crossing.target;
      if (!target?.poseId) return crossing;
      const oldTarget = before?.crossings?.[crossingIndex]?.target;
      if (oldTarget?.poseId === target.poseId && oldTarget.xM === target.xM && oldTarget.yM === target.yM
        && oldTarget.headingRad === target.headingRad && oldTarget.usePoseHeading === target.usePoseHeading) return crossing;
      const { usePoseHeading: _inherit, ...detached } = target;
      return { ...crossing, target: { ...detached, poseId: null } };
    }) };
  });
  return { ...path, waypoints };
}

async function restoreSavedPaths(): Promise<void> {
  let paths: Record<string, PathProject>;
  do {
    paths = useProjectStore.getState().paths;
    if (!practiceRealm()) await persistChecked(PATHS_KEY, PATHS_FILE, paths);
  } while (useProjectStore.getState().paths !== paths);
}

export async function applyImportedPaths(updates: readonly PathProject[], stillCurrent: () => boolean): Promise<void> {
  updates = quantizeDocument(updates);
  if (!stillCurrent()) throw new StaleImportError("The workspace changed before source paths could be imported.");
  if (updates.length === 0) return;
  const previousPaths = useProjectStore.getState().paths;
  const activeProject = () => {
    const editor = useEditorStore.getState();
    return isPathOpen(editor) && updates.some((path) => path.id === editor.pathId) ? editor.currentProject() : null;
  };
  const activeBefore = activeProject();
  const authoringBefore = JSON.stringify(activeBefore);
  const ready = () => {
    if (!stillCurrent() || useProjectStore.getState().paths !== previousPaths) return false;
    const active = activeProject();
    if (!active) return true;
    const editor = useEditorStore.getState();
    if (editor.codeBlocked || editor._gesture) return false;
    return active.id === activeBefore?.id ? JSON.stringify(active) === authoringBefore : !editor.dirty;
  };
  if (!ready()) throw new StaleImportError("The workspace changed before source paths could be imported.");
  const paths = { ...previousPaths };
  const seen = new Set<string>();
  const updatedAt = Date.now();
  for (const update of updates) {
    const previous = previousPaths[update.id];
    if (!update.id || seen.has(update.id)) throw new Error("The source path no longer matches a unique saved path.");
    seen.add(update.id);
    if (!previous) {
      paths[update.id] = { ...update, createdAt: updatedAt, updatedAt, thumb: null };
      continue;
    }
    const detached = detachedExternalChanges(update, activeBefore?.id === update.id ? activeBefore : previous);
    paths[update.id] = { ...previous, ...detached, id: previous.id, createdAt: previous.createdAt,
      folder: previous.folder, lang: previous.lang, updatedAt, thumb: null };
  }
  // Workspace replacement and its recovery must not interleave with path persistence or rollback.
  return enqueueBindingsPersistence(async () => {
    if (!ready()) throw new StaleImportError("The workspace changed before source paths could be imported.");
    try {
      // practice documents live in memory; a lesson's robot files still import into them.
      if (!practiceRealm()) await persistChecked(PATHS_KEY, PATHS_FILE, paths);
      if (!ready()) throw new StaleImportError("The workspace changed while source paths were being saved.");
    } catch (error) {
      try { await restoreSavedPaths(); } catch (restoreError) {
        throw new Error(`${String(error)} Saved path recovery failed: ${String(restoreError)}`);
      }
      throw error;
    }
    const openBefore = activeProject();
    useProjectStore.setState({ paths });
    if (openBefore) useEditorStore.getState().applyImportedProject(paths[openBefore.id], openBefore);
  });
}
