// named waypoints share field positions and fixed headings across paths.
// both library edits and moves in a path update every reference to the same id.
// a landmark is a saved field point with no heading: an aim point, a face point
// or a scoring spot. It is never a path destination.
import { createQuantizedStore } from "../../units/quantizedStore";
import { save, loadPersisted } from "../../workspace/persist";
import { useProjectStore, type AutoProject, type PathProject } from "../../workspace/projectStore";
import { aimReferenceCount, detachPose, poseReferenceCount, useEditorStore } from "../paths/pathEditorStore";
import { copyName } from "../../workspace/names";
import { useAutoEditorStore } from "../autos/autoEditorStore";
import { toPoseUses } from "../autos/toLinks";

const KEY = "tempo.poses.v1", FILE = "tempo-poses-v1.json";
/** where the pre-pose "linked waypoint" registry lived; read once, then superseded. */
const LEGACY_KEY = "tempo.linked.v1", LEGACY_FILE = "tempo-linked-v1.json";

interface SavedPoint {
  id: string;
  name: string;
  /** field meters. */
  x: number;
  y: number;
  createdAt: number;
  updatedAt: number;
}

/** a saved position and heading a path waypoint can link to. */
export interface WaypointPose extends SavedPoint {
  kind: "waypoint";
  headingRad: number;
}

/** a saved field point with no heading; generated code carries it as a Translation2d. */
export interface LandmarkPose extends SavedPoint {
  kind: "landmark";
  headingRad?: undefined;
}

export type NamedPose = WaypointPose | LandmarkPose;
export type PoseKind = NamedPose["kind"];

export interface PoseValues { x: number; y: number; headingRad: number }

/** why a landmark is offered but not selectable as a path destination. */
export const LANDMARK_DESTINATION_ISSUE = "A landmark has no heading, so a path cannot drive to it.";

export function isLandmark(pose: NamedPose): pose is LandmarkPose {
  return pose.kind === "landmark";
}

/** saved entries a path waypoint or crossing target may link to: every entry with a heading. */
export function destinationPoses(poses: readonly NamedPose[]): WaypointPose[] {
  return poses.filter((pose): pose is WaypointPose => pose.kind === "waypoint");
}

/**
 * a stored entry in the current shape. Entries written before landmarks
 * existed carry no kind and are waypoints that keep their heading; a landmark
 * drops any heading it carries.
 */
export function migrateNamedPose(stored: Omit<SavedPoint, "createdAt" | "updatedAt"> & Partial<SavedPoint>
  & { kind?: unknown; headingRad?: number }): NamedPose {
  const base = { id: stored.id, name: stored.name, x: stored.x, y: stored.y,
    createdAt: stored.createdAt ?? 0, updatedAt: stored.updatedAt ?? 0 };
  return stored.kind === "landmark" ? { ...base, kind: "landmark" }
    : { ...base, kind: "waypoint", headingRad: stored.headingRad ?? 0 };
}

let seq = 0;
const uid = () => `pose-${Date.now().toString(36)}-${(seq++).toString(36)}`;

/** numbered waypoint names skip entries already in the library. */
/**
 * `paths` with every link to a landmark cleared. A landmark has no heading to
 * arrive with, so a waypoint linked to one keeps its coordinates and heading
 * and stops following it. Paths with no such link come back as the same objects.
 */
export function detachLandmarkLinks(paths: Record<string, PathProject>, poses: Record<string, NamedPose>): Record<string, PathProject> {
  const landmarks = Object.values(poses).filter(isLandmark).map((pose) => pose.id);
  if (landmarks.length === 0) return paths;
  return Object.fromEntries(Object.entries(paths).map(([id, path]) => {
    if (!path.waypoints.some((w) => landmarks.some((landmark) => poseReferenceCount(w, landmark) > 0))) return [id, path];
    return [id, { ...path, waypoints: path.waypoints.map((w) => landmarks.reduce(detachPose, w)) }];
  }));
}

/**
 * detach every path waypoint, crossing target and drive-to step linked to
 * `poseId`, in the saved paths and autos and the ones open in their editors.
 * Each keeps its last coordinates and heading. Aims at the entry stay linked: a landmark can be aimed at.
 */
export function detachDestinationLinks(poseId: string): void {
  const project = useProjectStore.getState();
  for (const path of Object.values(project.paths)) {
    if (!path.waypoints.some((w) => poseReferenceCount(w, poseId) > 0)) continue;
    project.updatePath(path.id, { waypoints: path.waypoints.map((w) => detachPose(w, poseId)) });
  }
  const editor = useEditorStore.getState();
  if (editor.waypoints.some((w) => poseReferenceCount(w, poseId) > 0)) {
    useEditorStore.setState({ waypoints: editor.waypoints.map((w) => detachPose(w, poseId)), dirty: true });
  }
  project.detachToPose(poseId);
}

export function nextPoseName(poses: Record<string, NamedPose>, base: string = "Waypoint"): string {
  const taken = new Set(Object.values(poses).map((p) => p.name));
  let n = 1;
  while (taken.has(`${base} ${n}`)) n += 1;
  return `${base} ${n}`;
}

/** poses in the order the outline lists them: by name, then creation. */
export function sortedPoses(poses: Record<string, NamedPose>): NamedPose[] {
  return Object.values(poses).sort((a, b) => a.name.localeCompare(b.name) || a.createdAt - b.createdAt);
}

/** paths linked to a pose, counting waypoints, crossing targets and aim targets. */
export function usesOfPose(paths: Record<string, PathProject>, poseId: string): { id: string; name: string; count: number }[] {
  const out: { id: string; name: string; count: number }[] = [];
  for (const path of Object.values(paths)) {
    const count = path.waypoints.reduce((sum, w) => sum + poseReferenceCount(w, poseId), 0) + aimReferenceCount(path.rotTargets, poseId);
    if (count > 0) out.push({ id: path.id, name: path.name, count });
  }
  return out;
}

/** autos with a drive-to step linked to a pose, counting those steps. */
export function autoUsesOfPose(autos: Record<string, AutoProject>, poseId: string): { id: string; name: string; count: number }[] {
  return Object.values(autos).flatMap((auto) => {
    const count = toPoseUses(auto.root, poseId);
    return count > 0 ? [{ id: auto.id, name: auto.name, count }] : [];
  });
}

interface PoseState {
  poses: Record<string, NamedPose>;
  hydrated: boolean;
  newPose: (name: string, at?: Partial<PoseValues>) => WaypointPose;
  newLandmark: (name: string, at?: Partial<Pick<PoseValues, "x" | "y">>) => LandmarkPose;
  /** updates linked positions and headings that inherit this pose's rotation. A landmark takes no heading. */
  updatePose: (id: string, patch: Partial<PoseValues>) => void;
  renamePose: (id: string, name: string) => void;
  /**
   * make the entry a waypoint or a landmark. A new waypoint faces 0; a new
   * landmark drops its heading, and the path waypoints and crossing targets
   * linked to it keep their coordinates and heading and stop following it.
   */
  setPoseKind: (id: string, kind: PoseKind) => void;
  /** a copy of the entry under a "copy" name, or null when there is no such entry. */
  duplicatePose: (id: string) => NamedPose | null;
  /** linked waypoints and crossing targets keep their positions and become custom. */
  deletePose: (id: string) => void;
  replaceAll: (poses: Record<string, NamedPose>) => void;
  hydrate: () => Promise<void>;
}

type Library = Record<string, NamedPose>;
const editListeners = new Set<(next: Library, previous: Library) => void>();

/**
 * calls `listener` after each change the library's own actions make (add,
 * update, rename, delete), before a delete detaches the paths using the
 * entry. A wholesale replacement, such as a workspace import, replaceAll or
 * a raw setState, calls no listener.
 */
export function onPoseEdit(listener: (next: Library, previous: Library) => void): () => void {
  editListeners.add(listener);
  return () => { editListeners.delete(listener); };
}

export const usePoseStore = createQuantizedStore<PoseState>(["poses"], (set, get) => {
  const persist = () => save(KEY, FILE, get().poses);
  const edited = (previous: Library) => {
    const next = get().poses;
    if (next !== previous) editListeners.forEach((listener) => listener(next, previous));
  };
  return {
    poses: {},
    hydrated: false,

    newPose: (name, at) => {
      const now = Date.now();
      const pose: WaypointPose = {
        id: uid(), name: name.trim() || nextPoseName(get().poses), kind: "waypoint",
        x: at?.x ?? 0, y: at?.y ?? 0, headingRad: at?.headingRad ?? 0,
        createdAt: now, updatedAt: now,
      };
      const previous = get().poses;
      set((st) => ({ poses: { ...st.poses, [pose.id]: pose } }));
      persist();
      edited(previous);
      return get().poses[pose.id] as WaypointPose;
    },

    newLandmark: (name, at) => {
      const now = Date.now();
      const landmark: LandmarkPose = {
        id: uid(), name: name.trim() || nextPoseName(get().poses, "Landmark"), kind: "landmark",
        x: at?.x ?? 0, y: at?.y ?? 0, createdAt: now, updatedAt: now,
      };
      const previous = get().poses;
      set((st) => ({ poses: { ...st.poses, [landmark.id]: landmark } }));
      persist();
      edited(previous);
      return get().poses[landmark.id] as LandmarkPose;
    },

    updatePose: (id, patch) => {
      const current = get().poses[id];
      if (!current) return;
      useEditorStore.getState().recordPoseChange(id);
      useAutoEditorStore.getState().recordPoseChange(id);
      const { headingRad, ...position } = patch;
      const pose: NamedPose = current.kind === "landmark"
        ? { ...current, ...position, updatedAt: Date.now() }
        : { ...current, ...position, ...(headingRad === undefined ? {} : { headingRad }), updatedAt: Date.now() };
      const previous = get().poses;
      set((st) => ({ poses: { ...st.poses, [id]: pose } }));
      persist();
      edited(previous);
      // a landmark is never a path destination; only aims at it follow.
      const moved = pose.kind === "landmark" ? { id: pose.id, x: pose.x, y: pose.y } : pose;
      useProjectStore.getState().applyPose(moved);
      useEditorStore.getState().applyPose(moved);
    },

    renamePose: (id, name) => {
      const clean = name.trim();
      if (!clean || !get().poses[id]) return;
      const previous = get().poses;
      set((st) => ({ poses: { ...st.poses, [id]: { ...st.poses[id], name: clean, updatedAt: Date.now() } } }));
      persist();
      edited(previous);
    },

    setPoseKind: (id, kind) => {
      const current = get().poses[id];
      if (!current || current.kind === kind) return;
      const { name, x, y, createdAt } = current;
      const pose: NamedPose = kind === "landmark" ? { id, name, kind, x, y, createdAt, updatedAt: Date.now() }
        : { id, name, kind, x, y, headingRad: 0, createdAt, updatedAt: Date.now() };
      if (kind === "landmark") { useEditorStore.getState().recordPoseChange(id); useAutoEditorStore.getState().recordPoseChange(id); }
      const previous = get().poses;
      set((st) => ({ poses: { ...st.poses, [id]: pose } }));
      persist();
      edited(previous);
      if (kind === "landmark") detachDestinationLinks(id);
    },

    duplicatePose: (id) => {
      const source = get().poses[id];
      if (!source) return null;
      const name = copyName(source.name, Object.values(get().poses).map((pose) => pose.name));
      return source.kind === "landmark" ? get().newLandmark(name, { x: source.x, y: source.y })
        : get().newPose(name, { x: source.x, y: source.y, headingRad: source.headingRad });
    },

    deletePose: (id) => {
      if (!get().poses[id]) return;
      const previous = get().poses;
      set((st) => { const poses = { ...st.poses }; delete poses[id]; return { poses }; });
      persist();
      edited(previous);
      useProjectStore.getState().clearPose(id);
      useEditorStore.getState().clearPose(id);
    },

    replaceAll: (poses) => { set({ poses: Object.fromEntries(Object.entries(poses).map(([id, pose]) => [id, migrateNamedPose(pose)])) }); persist(); },

    hydrate: async () => {
      const stored = await loadPersisted<Record<string, NamedPose>>(KEY, FILE);
      if (stored !== null) {
        set({ poses: Object.fromEntries(Object.entries(stored).map(([id, pose]) => [id, migrateNamedPose(pose)])) });
        if (JSON.stringify(stored) !== JSON.stringify(get().poses)) persist();
      } else {
        // A project from before poses existed carried a name -> position
        // registry and a `linkedName` on each waypoint. Each name becomes a
        // pose and each waypoint takes that pose's id.
        const legacy = await loadPersisted<Record<string, { x: number; y: number }>>(LEGACY_KEY, LEGACY_FILE);
        if (legacy && Object.keys(legacy).length) {
          const now = Date.now();
          const poses: Record<string, NamedPose> = {};
          const byName: Record<string, string> = {};
          for (const [name, pos] of Object.entries(legacy)) {
            const pose: NamedPose = { id: uid(), name, kind: "waypoint", x: pos.x, y: pos.y, headingRad: 0, createdAt: now, updatedAt: now };
            poses[pose.id] = pose; byName[name] = pose.id;
          }
          set({ poses }); persist();
          const project = useProjectStore.getState();
          for (const path of Object.values(project.paths)) {
            const legacyLinked = path.waypoints.some((w) => (w as { linkedName?: unknown }).linkedName);
            if (!legacyLinked) continue;
            project.updatePath(path.id, {
              waypoints: path.waypoints.map((w) => {
                const { linkedName, ...rest } = w as typeof w & { linkedName?: string | null };
                const poseId = linkedName ? byName[linkedName] : undefined;
                return poseId ? { ...rest, poseId } : rest;
              }),
            });
          }
        }
      }
      // paths hydrate first, so their links are checked against the loaded poses.
      const project = useProjectStore.getState();
      const detached = detachLandmarkLinks(project.paths, get().poses);
      for (const [id, path] of Object.entries(detached)) {
        if (path !== project.paths[id]) project.updatePath(id, { waypoints: path.waypoints });
      }
      set({ hydrated: true });
    },
  };
});
