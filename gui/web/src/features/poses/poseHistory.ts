// undo and redo for the saved-positions library while the Waypoints screen is
// open. Each edit the library's own actions make is one step: an add, a
// rename, a delete, a typed coordinate, a run of nudges on one entry, or a
// whole drag on the field between beginPoseGesture and endPoseGesture. Undo
// puts the library back and moves every path linked to an entry along with
// it; undoing a delete links the paths and autos that used the entry again.
//
// A step applies only to the library it left behind. A replacement that is
// not an edit, such as a workspace import or a practice lesson's reset,
// leaves a different library in place, and undo then clears the history
// instead of restoring a library from another workspace.
import { create } from "zustand";
import { detachDestinationLinks, onPoseEdit, usePoseStore, type NamedPose } from "./poseStore";
import { usePoseEditorStore } from "./poseEditorStore";
import { useProjectStore } from "../../workspace/projectStore";
import { useAutoEditorStore } from "../autos/autoEditorStore";
import { linkedToSteps, relinkToPose } from "../autos/toLinks";
import type { SetlistNode } from "../autos/tree";
import { followLinkedPose, useEditorStore, type RotTarget, type Waypoint } from "../paths/pathEditorStore";

type Library = Record<string, NamedPose>;

/**
 * a reference a delete detached: a path waypoint's own link or a crossing
 * target's, an aim by its marker id, or an auto's drive-to step by its step
 * id. `pathId` is null for the path open in the path editor and `autoId` for
 * the auto open in the auto editor, which each hold their document apart from
 * the saved ones.
 */
export type PoseLink =
  | { poseId: string; pathId: string | null; waypointIndex: number; field: "poseId" | { crossing: number; usePoseHeading?: boolean } }
  | { poseId: string; pathId: string | null; aimId: string }
  | { poseId: string; autoId: string | null; stepId: string };
type WaypointLink = Extract<PoseLink, { waypointIndex: number }>;

/** one step: the library before and after it, and the links the step detached. */
export interface PoseStep { before: Library; after: Library; links: PoseLink[] }

/** how long a run of edits to the same entries stays one step, such as a held arrow key. */
const COALESCE_MS = 800;
const LIMIT = 100;

interface PoseHistoryState {
  past: PoseStep[];
  future: PoseStep[];
}

/** the library's steps back and forward; empty while the Waypoints screen is closed. */
export const usePoseHistoryStore = create<PoseHistoryState>(() => ({ past: [], future: [] }));

let gesture: { id: string; start: NamedPose } | null = null;
let last: { key: string; at: number } | null = null;

const clear = () => { last = null; usePoseHistoryStore.setState({ past: [], future: [] }); };

/** the ids of the entries an edit changed in place, as one key; null when it added or removed one, which is always its own step. */
function changedKey(before: Library, after: Library): string | null {
  const ids = [...new Set([...Object.keys(before), ...Object.keys(after)])].filter((id) => before[id] !== after[id]);
  return ids.every((id) => before[id] && after[id]) ? ids.sort().join("|") : null;
}

/** the waypoints `after` holds as landmarks. Their path links detach as a delete's do. */
function demoted(before: Library, after: Library): string[] {
  return Object.keys(after).filter((id) => before[id]?.kind === "waypoint" && after[id].kind === "landmark");
}

/**
 * every reference that detaches when the entries `removed` are deleted or
 * `demoted` become landmarks, in the saved paths and autos and the ones open
 * in their editors. Aims stay linked to a landmark, so only a delete detaches
 * them.
 */
function linksTo(removed: readonly string[], demoted: readonly string[]): PoseLink[] {
  const ids = [...removed, ...demoted];
  if (!ids.length) return [];
  const found: PoseLink[] = [];
  const scan = (pathId: string | null, waypoints: readonly Waypoint[]) => waypoints.forEach((waypoint, waypointIndex) => {
    if (waypoint.poseId && ids.includes(waypoint.poseId)) found.push({ poseId: waypoint.poseId, pathId, waypointIndex, field: "poseId" });
    waypoint.crossings?.forEach((crossing, index) => {
      const poseId = crossing.target?.poseId;
      if (poseId && ids.includes(poseId)) {
        found.push({ poseId, pathId, waypointIndex, field: { crossing: index, usePoseHeading: crossing.target?.usePoseHeading } });
      }
    });
  });
  const aims = (pathId: string | null, targets: readonly RotTarget[] | undefined) => targets?.forEach((target) => {
    if (target.kind === "aim" && target.poseId && removed.includes(target.poseId)) found.push({ poseId: target.poseId, pathId, aimId: target.id });
  });
  const steps = (autoId: string | null, root: SetlistNode) => linkedToSteps(root).forEach((step) => {
    if (ids.includes(step.poseId!)) found.push({ poseId: step.poseId!, autoId, stepId: step.id });
  });
  for (const path of Object.values(useProjectStore.getState().paths)) { scan(path.id, path.waypoints); aims(path.id, path.rotTargets); }
  scan(null, useEditorStore.getState().waypoints);
  aims(null, useEditorStore.getState().rotTargets);
  for (const auto of Object.values(useProjectStore.getState().autos)) steps(auto.id, auto.root);
  const open = useAutoEditorStore.getState().auto;
  if (open) steps(null, open.root);
  return found;
}

/** `waypoints` with each of `links` attached again, where the waypoint still holds a custom position there. */
function relinked(waypoints: Waypoint[], links: readonly WaypointLink[]): Waypoint[] {
  let next = waypoints;
  for (const link of links) {
    const waypoint = next[link.waypointIndex];
    if (!waypoint) continue;
    let changed: Waypoint | null = null;
    if (link.field === "poseId") {
      if (!waypoint.poseId) changed = { ...waypoint, poseId: link.poseId };
    } else {
      const { crossing, usePoseHeading } = link.field;
      const target = waypoint.crossings?.[crossing]?.target;
      if (target && !target.poseId) {
        changed = { ...waypoint, crossings: waypoint.crossings!.map((c, index) => index !== crossing ? c
          : { ...c, target: { ...target, poseId: link.poseId, ...(usePoseHeading === undefined ? {} : { usePoseHeading }) } }) };
      }
    }
    if (changed) { if (next === waypoints) next = waypoints.slice(); next[link.waypointIndex] = changed; }
  }
  return next;
}

/** `targets` with the aims in `links` that hold a custom point aimed at their entries again. */
function relinkedAims(targets: RotTarget[] | undefined, links: readonly PoseLink[]): RotTarget[] | undefined {
  if (!targets) return targets;
  let next = targets;
  for (const link of links) {
    if (!("aimId" in link)) continue;
    const index = next.findIndex((target) => target.id === link.aimId);
    const target = next[index];
    if (target?.kind !== "aim" || target.poseId) continue;
    if (next === targets) next = targets.slice();
    next[index] = { ...target, poseId: link.poseId };
  }
  return next;
}

/** link the paths and autos in `links` to their entries again. */
function attach(links: readonly PoseLink[]) {
  const project = useProjectStore.getState();
  const pathLinks = (pathId: string | null) => links.filter((link) => "pathId" in link && link.pathId === pathId);
  const waypointLinks = (list: PoseLink[]) => list.filter((link): link is WaypointLink => "waypointIndex" in link);
  for (const pathId of new Set(links.flatMap((link) => "pathId" in link && link.pathId ? [link.pathId] : []))) {
    const path = project.paths[pathId];
    if (!path) continue;
    const waypoints = relinked(path.waypoints, waypointLinks(pathLinks(pathId)));
    const rotTargets = relinkedAims(path.rotTargets, pathLinks(pathId));
    if (waypoints !== path.waypoints || rotTargets !== path.rotTargets) project.updatePath(pathId, { waypoints, ...(rotTargets ? { rotTargets } : {}) });
  }
  const editor = useEditorStore.getState();
  const waypoints = relinked(editor.waypoints, waypointLinks(pathLinks(null)));
  const rotTargets = relinkedAims(editor.rotTargets, pathLinks(null))!;
  if (waypoints !== editor.waypoints || rotTargets !== editor.rotTargets) useEditorStore.setState({ waypoints, rotTargets, dirty: true });
  const poses = usePoseStore.getState().poses;
  const stepLinks = links.filter((link): link is Extract<PoseLink, { stepId: string }> => "stepId" in link);
  for (const poseId of new Set(stepLinks.map((link) => link.poseId))) {
    const pose = poses[poseId];
    if (pose?.kind !== "waypoint") continue;
    const ofPose = stepLinks.filter((link) => link.poseId === poseId);
    for (const autoId of new Set(ofPose.flatMap((link) => link.autoId ? [link.autoId] : []))) {
      const auto = project.autos[autoId];
      if (!auto) continue;
      const root = relinkToPose(auto.root, ofPose.filter((link) => link.autoId === autoId).map((link) => link.stepId), pose);
      if (root !== auto.root) project.updateAuto(autoId, { root, semanticRevision: (auto.semanticRevision ?? 0) + 1 });
    }
    const open = ofPose.filter((link) => link.autoId == null).map((link) => link.stepId);
    if (open.length) useAutoEditorStore.getState().relinkPose(pose, open);
  }
}

function onEdit(next: Library, previous: Library) {
  if (gesture) return;
  const removed = Object.keys(previous).filter((id) => !next[id]);
  const landmarks = demoted(previous, next);
  // a kind change detaches links, so it is always a step of its own.
  const key = landmarks.length ? null : changedKey(previous, next), now = Date.now();
  const { past } = usePoseHistoryStore.getState();
  const top = past.at(-1);
  const coalesce = key != null && last != null && last.key === key && now - last.at < COALESCE_MS && top != null && top.after === previous;
  last = key == null ? null : { key, at: now };
  if (coalesce) {
    usePoseHistoryStore.setState({ past: [...past.slice(0, -1), { ...top!, after: next }], future: [] });
    return;
  }
  // the action calls this before it detaches the paths, so their links are still in place.
  const step: PoseStep = { before: previous, after: next, links: linksTo(removed, landmarks) };
  usePoseHistoryStore.setState({ past: [...past, step].slice(-LIMIT), future: [] });
}

/**
 * record library edits until the returned function runs, which forgets
 * them. The Waypoints screen tracks while it is open.
 */
export function trackPoseHistory(): () => void {
  clear();
  gesture = null;
  const stop = onPoseEdit(onEdit);
  return () => {
    stop();
    gesture = null;
    clear();
  };
}

/**
 * show `pose` in place of the library's entry, and move the paths linked to
 * it, without saving either or recording a step. A drag shows each pointer
 * move this way; endPoseGesture saves the result once.
 */
function preview(pose: NamedPose) {
  usePoseStore.setState((state) => ({ poses: { ...state.poses, [pose.id]: pose } }));
  if (pose.kind === "landmark") return;
  useProjectStore.setState((state) => ({
    paths: Object.fromEntries(Object.entries(state.paths).map(([id, path]) => {
      const waypoints = path.waypoints.map((waypoint) => followLinkedPose(waypoint, pose));
      return [id, waypoints.some((waypoint, index) => waypoint !== path.waypoints[index]) ? { ...path, waypoints } : path];
    })),
  }));
  useEditorStore.getState().applyPose(pose);
}

/** open a drag of entry `id`: every change until endPoseGesture is one step, saved once. */
export function beginPoseGesture(id: string): void {
  const start = usePoseStore.getState().poses[id];
  gesture = start ? { id, start } : null;
}

/** move the entry in hand to `patch` for the drag in progress, in memory only. */
export function movePoseLive(patch: { x?: number; y?: number; headingRad?: number }): void {
  const current = gesture ? usePoseStore.getState().poses[gesture.id] : undefined;
  if (!current) return;
  const { headingRad, ...position } = patch;
  preview(current.kind === "landmark" ? { ...current, ...position }
    : { ...current, ...position, ...(headingRad === undefined ? {} : { headingRad }) });
}

/** close the drag: what it moved is saved once, as one step; a drag that changed nothing leaves none. */
export function endPoseGesture(): void {
  const open = gesture;
  gesture = null;
  last = null;
  if (!open) return;
  const moved = usePoseStore.getState().poses[open.id];
  if (!moved || moved === open.start) return;
  // back to where the drag began, then one saved update from there, which the
  // path editor's history and this one each record as a single step.
  preview(open.start);
  usePoseStore.getState().updatePose(open.id, { x: moved.x, y: moved.y, ...(moved.kind === "waypoint" ? { headingRad: moved.headingRad } : {}) });
}

/** close the drag without its changes: the entry and its linked paths go back to where it began. */
export function cancelPoseGesture(): void {
  const open = gesture;
  gesture = null;
  if (!open) return;
  const current = usePoseStore.getState().poses[open.id];
  if (current && current !== open.start) preview(open.start);
}

/** whether a drag is open. */
export function poseGestureOpen(): boolean {
  return gesture != null;
}

/** put `library` in place, move every linked path to match it, and detach the paths of entries it lacks. */
function restore(library: Library) {
  const current = usePoseStore.getState().poses;
  const removed = Object.keys(current).filter((id) => !library[id]);
  const editor = useEditorStore.getState();
  // a landmark is never a path destination: only the aims at it follow it.
  const moved = Object.values(library).flatMap((pose): ({ id: string; x: number; y: number; headingRad?: number })[] => {
    const was = current[pose.id];
    if (was?.kind !== pose.kind || (was.x === pose.x && was.y === pose.y && was.headingRad === pose.headingRad)) return [];
    return [pose.kind === "landmark" ? { id: pose.id, x: pose.x, y: pose.y } : pose];
  });
  // the path editor's and the auto editor's own histories keep a step for the move they are about to follow.
  for (const pose of moved) { editor.recordPoseChange(pose.id); useAutoEditorStore.getState().recordPoseChange(pose.id); }
  usePoseStore.getState().replaceAll(library);
  const project = useProjectStore.getState();
  for (const pose of moved) { project.applyPose(pose); useEditorStore.getState().applyPose(pose); }
  for (const id of removed) { project.clearPose(id); useEditorStore.getState().clearPose(id); }
  for (const id of demoted(current, library)) detachDestinationLinks(id);
  last = null;
  const view = usePoseEditorStore.getState();
  if (view.selectedId && !library[view.selectedId]) view.select(null);
}

/**
 * `steps` with the last one's `side` moved from `was` to `now`: a restore
 * puts back a copy of a library, which the next step must recognise as the
 * library it applies to.
 */
function rebased(steps: PoseStep[], was: Library, now: Library, side: "before" | "after"): PoseStep[] {
  const top = steps.at(-1);
  return top && top[side] === was ? [...steps.slice(0, -1), { ...top, [side]: now }] : steps;
}

export function undoPose(): void {
  if (gesture) return;
  const { past, future } = usePoseHistoryStore.getState();
  const step = past.at(-1);
  if (!step) return;
  if (usePoseStore.getState().poses !== step.after) { clear(); return; }
  restore(step.before);
  attach(step.links);
  const now = usePoseStore.getState().poses;
  usePoseHistoryStore.setState({ past: rebased(past.slice(0, -1), step.before, now, "after"), future: [...future, { ...step, before: now }] });
}

export function redoPose(): void {
  if (gesture) return;
  const { past, future } = usePoseHistoryStore.getState();
  const step = future.at(-1);
  if (!step) return;
  if (usePoseStore.getState().poses !== step.before) { clear(); return; }
  const links = linksTo(Object.keys(step.before).filter((id) => !step.after[id]), demoted(step.before, step.after));
  restore(step.after);
  const now = usePoseStore.getState().poses;
  usePoseHistoryStore.setState({ future: rebased(future.slice(0, -1), step.after, now, "before"), past: [...past, { ...step, after: now, links }] });
}
