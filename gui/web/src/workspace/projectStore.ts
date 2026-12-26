import { quantizeDocument } from "../units/documentPrecision";
import { canonicalTolerance } from "../features/paths/angleStorage";
import { assertBindingsEditable, useBindingsStore } from "../features/bindings/bindingsStore";
import { createQuantizedStore } from "../units/quantizedStore";
import type { Lang } from "../planner/types";
import type { Waypoint, RotTarget, ConstraintZone } from "../features/paths/pathEditorStore";
import { detachPose, followLinkedPose, poseReferenceCount, uid as editorUid } from "../features/paths/pathEditorStore";
import { aimReferenceCount, detachAimPose, followAimPose, isCurrentRotTarget, migrateRotTarget } from "../features/paths/pathEditorStore";
import { storedSpeedLevel } from "../features/paths/speedLevels";
import { validBias } from "../features/paths/bias";
import { useSettingsStore } from "../features/settings/settingsStore";
import { save, saveProjectRecord, loadPersisted } from "./persist";
import { workspaceWritable } from "./activity";
import { isTauri } from "../platform/tauriBridge";
import { copyName } from "./names";
import {
  MAX_SETLIST_STRING_LENGTH,
  emptySetlistGroup,
  migrateSetlistTree,
  storedTree,
  withFreshIds,
  type SetlistNode,
} from "../features/autos/tree";
import type { AvoidZoneSpec } from "../code/codegen";
import { buildNamedCommandLookup, type NamedCommandLookup } from "../features/bindings/commandLookup";
import { crossingDepthIssue } from "../features/paths/crossingDepth";
import { checkedCodeName } from "../code/codeName";
import { storedPathLimits } from "../features/paths/pathLimits";
import { setLoadNotes } from "../features/autos/loadNotes";
import { detachToPose, followToPose } from "../features/autos/toLinks";
import { zonesAfterEdit } from "../features/paths/zoneEdits";
import { useAutoEditorStore } from "../features/autos/autoEditorStore";
import { prunedLayout, readStepLayout, type StepLayout } from "../features/autos/stepCanvasLayout";
import { withWaypointIds } from "../features/autos/runCommands";
import { noteClosestRemoval, removedLeader, withoutClosestSpots } from "./closestRemoval";

export interface PathAvoidance {
  avoidZones?: AvoidZoneSpec[];
  disableZones?: string[];
  enableZones?: string[];
}

export interface PathProject extends PathAvoidance {
  id: string;
  name: string;
  codeName?: string;
  createdAt: number;
  updatedAt: number;
  waypoints: Waypoint[];
  fieldLen: number; fieldWid: number;
  maxV: number; maxA: number; maxC: number;
  maxOmega?: number; maxAlpha?: number;
  /** follows Default path limits in Robot config until a path limit is edited. */
  robotLimits?: boolean;
  lang?: Lang;
  thumb?: { samples: number[] } | null;
  rotTargets?: RotTarget[];
  /** PathPlanner-style constraint zones (lower to per-segment constraints in codegen). */
  constraintZones?: ConstraintZone[];
  /** goal end velocity (m/s), emitted into the final segment's TrajectoryConstraints. */
  endVel?: number;
  /** project-browser folder name (one level). null/undefined = root. */
  folder?: string | null;
  /** authoring-frame alliance. BLUE/RED auto-flip for the opposite side; NEUTRAL never flips. Default blue. */
  origin?: "blue" | "red" | "neutral";
  /** whether a standalone command for this path should reset odometry to its start pose. Default true. */
  resetOdometry?: boolean;
  /** the path this one is a left/right mirrored copy of, set when an auto step is flipped. */
  mirrorOf?: string;
}

export interface AutoProject {
  id: string;
  name: string;
  codeName?: string;
  createdAt: number;
  updatedAt: number;
  /** durable typed Setlist source. The root is always a group. */
  root: Extract<SetlistNode, { kind: "group" }>;
  /** increments for every accepted semantic authoring edit. */
  semanticRevision?: number;
  startPose?: { x: number; y: number; headingRad: number } | null;
  resetOdometry?: boolean;
  /** authoring-frame alliance. BLUE/RED auto-flip for the opposite side; NEUTRAL never flips. Default blue. */
  origin?: "blue" | "red" | "neutral";
  /** custom keep-out regions added to the whole auto. */
  avoidZones?: AvoidZoneSpec[];
  /** built-in pack avoid-zone ids to turn off for this auto. */
  disableZones?: string[];
  /** project-browser folder name (one level). null/undefined = root. */
  folder?: string | null;
  /**
   * how far the step canvas shows each step from the step graph's place for
   * it, by step key (stepCanvasLayout.ts). Editor data only: generated code never
   * reads it, and an auto without it shows the step graph's arrangement.
   */
  stepLayout?: StepLayout;
}

export class AutoMigrationBoundaryError extends Error {
  constructor(message: string) {
    super(message);
    this.name = "AutoMigrationBoundaryError";
  }
}

/**
 * upgrade both legacy Auto Builder trees and current Setlist definitions at every persistence
 * boundary. Stable node/reference IDs and child order are retained; references are not resolved
 * here, so deleted definitions remain visible to validation.
 */
export function migrateAuto(raw: unknown): AutoProject {
  if (!isPlainDataRecord(raw)) {
    throw new AutoMigrationBoundaryError("Setlist definition must be a plain object");
  }
  const id = requiredBoundedString(raw.id, "Setlist definition id");
  const name = requiredBoundedString(raw.name, "Setlist definition name");
  const createdAt = finiteNumber(raw.createdAt, 0);
  const updatedAt = finiteNumber(raw.updatedAt, createdAt);
  const rootInput = Object.hasOwn(raw, "root")
    ? raw.root
    : legacyPathRefsRoot(raw.pathRefs);
  assertPlainBoundedTreeData(rootInput);
  const migrated = migrateSetlistTree(rootInput);
  if (!migrated.root || migrated.root.kind !== "group") {
    const detail = migrated.issues[0]?.message ?? "Setlist root must be a group";
    throw new AutoMigrationBoundaryError(`${name}: ${detail}`);
  }
  setLoadNotes(id, migrated.notes);
  if (migrated.closestSteps > 0) {
    const leaders = migrated.leaders.map((change) => removedLeader(change.leader));
    noteClosestRemoval({ kind: "auto", id, name, steps: migrated.closestSteps, ...(leaders.length > 0 ? { leaders } : {}) });
  }

  const result: AutoProject = {
    id,
    name,
    createdAt,
    updatedAt,
    root: migrated.root,
    semanticRevision: nonNegativeInteger(raw.semanticRevision, 0),
    startPose: migrateStartPose(raw.startPose),
    resetOdometry: typeof raw.resetOdometry === "boolean" ? raw.resetOdometry : true,
  };
  if (raw.codeName !== undefined) result.codeName = checkedCodeName(raw.codeName);
  if (raw.origin === "blue" || raw.origin === "red" || raw.origin === "neutral") result.origin = raw.origin;
  if (raw.avoidZones !== undefined) result.avoidZones = migrateAvoidZones(raw.avoidZones);
  if (Array.isArray(raw.disableZones)) {
    result.disableZones = raw.disableZones.filter((zone): zone is string =>
      typeof zone === "string" && zone.length <= MAX_SETLIST_STRING_LENGTH);
  }
  if (raw.folder === null || (typeof raw.folder === "string" && raw.folder.length <= MAX_SETLIST_STRING_LENGTH)) {
    result.folder = raw.folder;
  }
  const stepLayout = prunedLayout(readStepLayout(raw.stepLayout), migrated.root);
  if (stepLayout) result.stepLayout = stepLayout;
  return quantizeDocument(result);
}

export function migrateAvoidZones(value: unknown, label = "Setlist"): AvoidZoneSpec[] {
  if (!Array.isArray(value) || value.length > 1024) {
    throw new AutoMigrationBoundaryError(`${label} avoid zones must be a bounded array`);
  }
  return value.map((candidate, index) => {
    if (!isPlainDataRecord(candidate)) {
      throw new AutoMigrationBoundaryError(`${label} avoid zone ${index} must be a plain object`);
    }
    if (candidate.kind === "zone") {
      if (typeof candidate.id !== "string" || !candidate.id.trim() || candidate.id.length > MAX_SETLIST_STRING_LENGTH) {
        throw new AutoMigrationBoundaryError(`${label} avoid zone ${index}.id must be a nonblank bounded string`);
      }
      return { kind: "zone", id: candidate.id };
    }
    const finite = (field: string): number => {
      const number = candidate[field];
      if (typeof number !== "number" || !Number.isFinite(number)) {
        throw new AutoMigrationBoundaryError(`${label} avoid zone ${index}.${field} must be finite`);
      }
      return number;
    };
    if (candidate.kind === "rect") return {
      kind: "rect", minX: finite("minX"), minY: finite("minY"),
      maxX: finite("maxX"), maxY: finite("maxY"),
    };
    if (candidate.kind === "circle") return {
      kind: "circle", cx: finite("cx"), cy: finite("cy"), r: finite("r"),
    };
    if (candidate.kind === "square") return {
      kind: "square", cx: finite("cx"), cy: finite("cy"), side: finite("side"),
    };
    throw new AutoMigrationBoundaryError(`${label} avoid zone ${index} has an unknown kind`);
  });
}

/** autos as they are saved: each Check side kept from a newer version back in its place (storedTree). */
export function storedAutos(autos: Readonly<Record<string, AutoProject>>): Record<string, AutoProject> {
  return Object.fromEntries(Object.entries(autos).map(([id, auto]) => [id, { ...auto, root: storedTree(auto.root) as AutoProject["root"] }]));
}

/** migrate a complete Setlist registry without allowing its lookup keys to fork from stable IDs. */
export function migrateAutoRecords(raw: unknown): Record<string, AutoProject> {
  if (!isPlainDataRecord(raw)) {
    throw new AutoMigrationBoundaryError("Setlist collection must be a plain object");
  }
  const entries = Object.entries(raw);
  if (entries.length > 1024) {
    throw new AutoMigrationBoundaryError("Setlist collection exceeds the bounded size");
  }
  return Object.fromEntries(entries.map(([recordKey, value]) => {
    const migrated = migrateAuto(value);
    if (migrated.id !== recordKey) {
      throw new AutoMigrationBoundaryError(
        `Setlist registry key '${recordKey}' does not match definition id '${migrated.id}'`,
      );
    }
    return [recordKey, migrated];
  }));
}

/**
 * upgrade persisted rotation, end-velocity, crossing and empty fail-case fields, and take out
 * the closest spot data of a waypoint saved with it, which keeps its own pose
 * and heading (closestRemoval.ts). Idempotent.
 */
export function migratePath(p: PathProject): PathProject {
  let rotTargets = p.rotTargets;
  let waypoints = p.waypoints;
  let changed = false;
  if (rotTargets?.some((r) => !isCurrentRotTarget(r))) {
    rotTargets = rotTargets.map((r) => migrateRotTarget(r as unknown as Record<string, unknown>, waypoints));
    changed = true;
  }
  if (typeof p.endVel === "number" && p.endVel !== 0 && waypoints.length > 0) {
    const last = waypoints.length - 1;
    if (waypoints[last].endVel == null) {
      waypoints = waypoints.map((w, i) => (i === last ? { ...w, endVel: p.endVel } : w));
      changed = true;
    }
  }
  // a fail case with no command runs nothing; its deadline is the leg's time
  // limit, which the inspector shows and the bindings emit as giveUpAfter.
  waypoints = waypoints.map((waypoint) => {
    if (!waypoint.failCase || (waypoint.failCase.command ?? "").trim() !== "") return waypoint;
    changed = true;
    return { ...waypoint, failCase: null, timeout: waypoint.timeout ?? waypoint.failCase.timeoutSec ?? null };
  });
  waypoints = waypoints.map((waypoint) => {
    const hasIgnoredDepth = (crossing: NonNullable<Waypoint["crossings"]>[number]) =>
      crossing.target && crossing.allowanceM !== 0 && crossingDepthIssue(crossing.allowanceM, true) === null;
    if (!waypoint.crossings?.some(hasIgnoredDepth)) return waypoint;
    changed = true;
    return { ...waypoint, crossings: waypoint.crossings.map((crossing) =>
      hasIgnoredDepth(crossing) ? { ...crossing, allowanceM: 0 } : crossing) };
  });
  waypoints = waypoints.map((waypoint) => {
    const preset = storedSpeedLevel(waypoint.preset);
    if (preset === waypoint.preset) return waypoint;
    changed = true;
    return { ...waypoint, preset };
  });
  waypoints = waypoints.map((waypoint) => {
    if (!waypoint.tolerance || !("rotDeg" in waypoint.tolerance)) return waypoint;
    changed = true;
    return { ...waypoint, tolerance: canonicalTolerance(waypoint.tolerance) };
  });
  const ended: number[] = [];
  waypoints = waypoints.map((waypoint, index) => {
    const taken = withoutClosestSpots(waypoint);
    if (taken.waypoint === waypoint) return waypoint;
    changed = true;
    if (taken.ended) ended.push(index);
    return taken.waypoint;
  });
  if (ended.length > 0) noteClosestRemoval({ kind: "path", id: p.id, name: p.name, waypoints: ended });
  return storedBiases(quantizeDocument(changed ? { ...p, rotTargets, waypoints } : p));
}

/** `p` without a bias the core rejects; a reach quantized to zero is one. The same
 *  object when nothing goes. */
function storedBiases(p: PathProject): PathProject {
  const kept = (waypoint: Waypoint) => validBias(waypoint.bias) !== null;
  if (p.waypoints.every((waypoint) => waypoint.bias === undefined || kept(waypoint))) return p;
  return { ...p, waypoints: p.waypoints.map((waypoint) => {
    if (waypoint.bias === undefined || kept(waypoint)) return waypoint;
    const { bias: _bias, ...rest } = waypoint;
    return rest;
  }) };
}

const K_PATHS = "tempo.paths.v2", F_PATHS = "tempo-paths-v2.json";
const K_AUTOS = "tempo.autos.v2", F_AUTOS = "tempo-autos-v2.json";
const K_FOLDERS = "tempo.folders.v1", F_FOLDERS = "tempo-folders-v1.json";

const THUMB_ROUTE_FIELDS: readonly (keyof PathProject)[] = [
  "waypoints", "fieldLen", "fieldWid", "maxV", "maxA", "maxC", "maxOmega", "maxAlpha", "robotLimits", "rotTargets", "constraintZones", "endVel", "origin",
  "avoidZones", "disableZones", "enableZones",
];

export type FolderSection = "paths" | "autos";
export type ProjectSaveState = { pending: true } | { pending: false; error: string };
const SAVE_SECTION = { paths: [K_PATHS, F_PATHS], autos: [K_AUTOS, F_AUTOS] } as const;

export function projectSaveLabel(dirty: boolean, state: ProjectSaveState | undefined): string {
  if (state?.pending) return "Saving changes…";
  if (state) return "Changes could not be saved";
  return dirty ? "Unsaved changes" : "All changes saved";
}
export interface FoldersRegistry { paths: string[]; autos: string[]; }

/**
 * missing registries are reconstructed from document membership in older workspaces.
 * A stored `fsms` folder list names folders the editor does not show and is not read.
 */
export function migrateFolders(raw: unknown, members: Partial<Record<FolderSection, readonly { folder?: string | null }[]>> = {}): FoldersRegistry {
  if (raw !== undefined && !isPlainDataRecord(raw)) throw new AutoMigrationBoundaryError("Project folders must be a plain object");
  const registry = raw as Record<string, unknown> | undefined;
  const folders: FoldersRegistry = { paths: [], autos: [] };
  for (const section of ["paths", "autos"] as const) {
    const stored = registry?.[section] === undefined ? [] : registry[section];
    if (!Array.isArray(stored) || stored.length > 1024
      || (Object.getPrototypeOf(stored) !== Array.prototype && Object.getPrototypeOf(stored) !== null)
      || Object.values(Object.getOwnPropertyDescriptors(stored)).some((descriptor) => descriptor.get !== undefined || descriptor.set !== undefined)) {
      throw new AutoMigrationBoundaryError(`Project folders.${section} must be a bounded array`);
    }
    const names = new Set<string>();
    for (let index = 0; index < stored.length; index++) {
      const name = stored[index];
      if (typeof name !== "string" || !name.trim() || name.length > MAX_SETLIST_STRING_LENGTH) {
        throw new AutoMigrationBoundaryError(`Project folders.${section} must contain bounded, nonempty names`);
      }
      names.add(name);
    }
    for (const member of members[section] ?? []) {
      if (typeof member.folder === "string" && member.folder.trim() && member.folder.length <= MAX_SETLIST_STRING_LENGTH) names.add(member.folder);
    }
    if (names.size > 1024) throw new AutoMigrationBoundaryError(`Project folders.${section} exceeds the bounded size`);
    folders[section] = [...names];
  }
  return folders;
}

export interface AutoDefinitionLookup {
  composer(id: string): PathProject | undefined;
  setlist(id: string): AutoProject | undefined;
  readonly namedCommands: NamedCommandLookup;
}

/** snapshot the three disjoint reusable-definition registries without switching on display names. */
export function buildAutoDefinitionLookup(): AutoDefinitionLookup {
  const paths = useProjectStore.getState().paths;
  const autos = useProjectStore.getState().autos;
  const namedCommands = buildNamedCommandLookup(useBindingsStore.getState().bindings.commands);
  return Object.freeze({
    composer: (id: string) => paths[id],
    setlist: (id: string) => autos[id],
    namedCommands,
  });
}

let _seq = 0;
const uid = (prefix: string) => `${prefix}-${Date.now().toString(36)}-${(_seq++).toString(36)}`;

/** `record` with `entry` added right after `afterId`, so a copy lists beside its original. */
function insertAfter<T>(record: Record<string, T>, afterId: string, id: string, entry: T): Record<string, T> {
  const next: Record<string, T> = {};
  for (const [key, value] of Object.entries(record)) {
    next[key] = value;
    if (key === afterId) next[id] = entry;
  }
  if (!(id in next)) next[id] = entry;
  return next;
}

interface ProjectState {
  saving: Partial<Record<FolderSection, ProjectSaveState>>;
  retrySave: (section: FolderSection) => void;
  externalPathVersions: Record<string, number>;
  paths: Record<string, PathProject>;
  autos: Record<string, AutoProject>;
  folders: FoldersRegistry;
  hydrated: boolean;
  /**
   * counts workspace replacements (applyWorkspace), bumped once every store
   * holds the new workspace. An editor holding a copy of a path, an auto or a
   * game pack loaded under an older generation loads it again, or closes it
   * when the new workspace has none by that id.
   */
  generation: number;
  newPath: (name: string) => PathProject;
  /** add a fully formed path, such as a mirrored copy. */
  addPath: (path: PathProject) => void;
  newAuto: (name: string) => AutoProject;
  /**
   * a copy of the path, named by copyName and listed right after it in the
   * same folder. The copy drops the code name, which generated code requires
   * to be unique, and mirrorOf, so a flip never takes it for a mirrored copy.
   */
  duplicatePath: (id: string) => PathProject | null;
  /**
   * a copy of the auto, named by copyName and listed right after it in the
   * same folder. The copy drops the code name and gives every step a new id:
   * connecting drives are looked up by step id across nested autos.
   */
  duplicateAuto: (id: string) => AutoProject | null;
  renamePath: (id: string, name: string) => void;
  renameAuto: (id: string, name: string) => void;
  deletePath: (id: string) => void;
  deleteAuto: (id: string) => void;
  /** remove several paths or autos, saving once. */
  deleteProjects: (section: FolderSection, ids: readonly string[]) => void;
  updatePath: (id: string, patch: Partial<PathProject>) => void;
  fillPathThumbnail: (path: PathProject, thumb: NonNullable<PathProject["thumb"]>) => void;
  /**
   * the saved path `id` with an id on every waypoint, giving and saving any
   * it lacks, or undefined when there is no such path. A drive command stores
   * its leg by the id of the waypoint that ends it; the path editor loads a
   * path through this and the leg picker picks through it, so both hold the
   * same ids. Ids change neither the route nor any code, so updatedAt and the
   * thumbnail stay as they were.
   */
  ensureWaypointIds: (id: string) => PathProject | undefined;
  updateAuto: (id: string, patch: Partial<AutoProject>) => void;
  replaceAll: (paths: Record<string, PathProject>, autos: Record<string, AutoProject>) => void;
  /** add paths and autos whose ids are not taken, as read-back adds them and restores removed ones; saves once. */
  addProjects: (paths: readonly PathProject[], autos: readonly AutoProject[]) => void;
  // folders (one level, per section)
  createFolder: (section: FolderSection, name: string) => void;
  renameFolder: (section: FolderSection, name: string, nextName: string) => void;
  deleteFolder: (section: FolderSection, name: string) => void;
  moveToFolder: (section: FolderSection, id: string, folder: string | null) => void;
  // named poses (src/features/poses/poseStore.ts) reach into paths through these two.
  /** A pose moved: every saved waypoint and aim set from it follows. A landmark has no heading and moves aims only. */
  applyPose: (pose: { id: string; x: number; y: number; headingRad?: number }) => void;
  /** A pose was deleted: waypoints and aims set from it keep their place as custom points. */
  clearPose: (poseId: string) => void;
  /** the drive-to steps linked to `poseId`, in the saved autos and the open one, keep their position and heading and stop following it. */
  detachToPose: (poseId: string) => void;
  hydrate: () => Promise<void>;
}

export const useProjectStore = createQuantizedStore<ProjectState>(["paths", "autos"], (set, get) => {
  const saves = { paths: 0, autos: 0 };
  const failedBrowserBase: Partial<Record<FolderSection, string | null>> = {};
  const persistProjects = (section: FolderSection) => {
    if (!workspaceWritable()) return;
    const [key, file] = SAVE_SECTION[section];
    const attempt = ++saves[section];
    const generation = get().generation;
    const status = (value?: ProjectSaveState) => {
      if (saves[section] !== attempt || get().generation !== generation) return;
      const saving = { ...get().saving };
      if (value) saving[section] = value;
      else if (saving[section]) delete saving[section];
      else return;
      set({ saving });
    };
    const failed = (cause: unknown) => status({ pending: false, error: cause instanceof Error ? cause.message : String(cause) });
    let browserBase: string | null | undefined;
    try {
      if (!isTauri()) {
        browserBase = localStorage.getItem(key);
        if (get().saving[section]?.pending === false && section in failedBrowserBase && browserBase !== failedBrowserBase[section]) {
          failed("Another tab saved changes while this save was failing. Export the workspace before reloading.");
          return;
        }
      }
      const pending = saveProjectRecord(key, file, section === "paths" ? get().paths : storedAutos(get().autos));
      delete failedBrowserBase[section];
      if (pending) {
        status({ pending: true });
        void pending.then(() => status(), failed);
      } else status();
    } catch (cause) {
      if (browserBase !== undefined) failedBrowserBase[section] = browserBase;
      failed(cause);
    }
  };
  const persistPaths = () => persistProjects("paths");
  const persistAutos = () => persistProjects("autos");
  const persistFolders = () => save(K_FOLDERS, F_FOLDERS, get().folders);

  return {
    paths: {},
    autos: {},
    saving: {},
    retrySave: persistProjects,
    externalPathVersions: {},
    folders: { paths: [], autos: [] },
    hydrated: false,
    generation: 0,

    newPath: (name) => {
      const s = useSettingsStore.getState();
      const robotLimits = true;
      const limits = storedPathLimits({ ...s, robotLimits });
      const now = Date.now();
      const p: PathProject = {
        id: uid("path"), name, createdAt: now, updatedAt: now,
        waypoints: [], fieldLen: s.fieldLen, fieldWid: s.fieldWid,
        ...limits, robotLimits, lang: s.defaultLang, thumb: null,
        resetOdometry: true,
      };
      set((st) => ({ paths: { ...st.paths, [p.id]: p } }));
      persistPaths();
      return get().paths[p.id];
    },

    addPath: (path) => {
      set((st) => ({ paths: { ...st.paths, [path.id]: path } }));
      persistPaths();
    },

    newAuto: (name) => {
      const now = Date.now();
      const a: AutoProject = { id: uid("auto"), name, createdAt: now, updatedAt: now,
        root: emptySetlistGroup("sequence") as Extract<SetlistNode, { kind: "group" }>,
        semanticRevision: 0, startPose: null, resetOdometry: true };
      set((st) => ({ autos: { ...st.autos, [a.id]: a } }));
      persistAutos();
      return a;
    },

    duplicatePath: (id) => {
      const source = get().paths[id];
      if (!source) return null;
      const { codeName: _codeName, mirrorOf: _mirrorOf, ...rest } = structuredClone(source);
      const now = Date.now();
      const copy: PathProject = { ...rest, id: uid("path"), createdAt: now, updatedAt: now,
        name: copyName(source.name, Object.values(get().paths).map((p) => p.name)) };
      set((st) => ({ paths: insertAfter(st.paths, id, copy.id, copy) }));
      persistPaths();
      return copy;
    },

    duplicateAuto: (id) => {
      const source = get().autos[id];
      if (!source) return null;
      // the copy's steps take new ids, so the positions kept under the old ones are left behind.
      const { codeName: _codeName, stepLayout: _stepLayout, ...rest } = structuredClone(source);
      const now = Date.now();
      const copy: AutoProject = { ...rest, id: uid("auto"), createdAt: now, updatedAt: now,
        root: withFreshIds(rest.root), name: copyName(source.name, Object.values(get().autos).map((a) => a.name)) };
      set((st) => ({ autos: insertAfter(st.autos, id, copy.id, copy) }));
      persistAutos();
      return copy;
    },

    renamePath: (id, name) => {
      if (!get().paths[id]) return;
      set((st) => ({ paths: { ...st.paths, [id]: { ...st.paths[id], name, updatedAt: Date.now() } } }));
      persistPaths();
    },

    renameAuto: (id, name) => {
      if (!get().autos[id]) return;
      set((st) => ({ autos: { ...st.autos, [id]: { ...st.autos[id], name, updatedAt: Date.now() } } }));
      persistAutos();
    },

    deletePath: (id) => get().deleteProjects("paths", [id]),

    deleteAuto: (id) => get().deleteProjects("autos", [id]),

    deleteProjects: (section, ids) => {
      if (!ids.some((id) => Object.hasOwn(get()[section], id))) return;
      if (section === "paths") {
        set((st) => {
          const paths = { ...st.paths };
          for (const id of ids) delete paths[id];
          return { paths };
        });
        persistPaths();
      } else {
        set((st) => {
          const autos = { ...st.autos };
          for (const id of ids) delete autos[id];
          return { autos };
        });
        persistAutos();
      }
    },

    updatePath: (id, patch) => {
      if (!get().paths[id]) return;
      const clearThumb = !Object.hasOwn(patch, "thumb") && THUMB_ROUTE_FIELDS.some((key) => Object.hasOwn(patch, key));
      set((st) => ({ paths: { ...st.paths, [id]: {
        ...st.paths[id], ...patch, ...(clearThumb ? { thumb: null } : {}), updatedAt: Date.now(),
      } } }));
      persistPaths();
    },

    fillPathThumbnail: (path, thumb) => {
      if (get().paths[path.id] !== path || path.thumb !== null) return;
      set((st) => ({ paths: { ...st.paths, [path.id]: { ...path, thumb } } }));
      persistPaths();
    },

    ensureWaypointIds: (id) => {
      const path = get().paths[id];
      if (!path) return undefined;
      const withIds = withWaypointIds(path, () => editorUid("wp"));
      if (withIds === path) return path;
      set((st) => ({ paths: { ...st.paths, [id]: withIds } }));
      persistPaths();
      return withIds;
    },

    updateAuto: (id, patch) => {
      if (!get().autos[id]) return;
      set((st) => ({ autos: { ...st.autos, [id]: { ...st.autos[id], ...patch, updatedAt: Date.now() } } }));
      persistAutos();
    },

    replaceAll: (paths, autos) => {
      set({ paths, autos });
      persistPaths();
      persistAutos();
    },

    addProjects: (paths, autos) => {
      assertBindingsEditable();
      const fresh = <T extends { id: string }>(docs: readonly T[], taken: Record<string, T>) => docs.filter((doc) => !Object.hasOwn(taken, doc.id));
      const newPaths = fresh(paths, get().paths), newAutos = fresh(autos, get().autos);
      if (newPaths.length) {
        set((st) => ({ paths: { ...st.paths, ...Object.fromEntries(newPaths.map((path) => [path.id, path])) } }));
        persistPaths();
      }
      if (newAutos.length) {
        set((st) => ({ autos: { ...st.autos, ...Object.fromEntries(newAutos.map((auto) => [auto.id, auto])) } }));
        persistAutos();
      }
    },

    createFolder: (section, name) => {
      assertBindingsEditable();
      const clean = name.trim();
      if (!clean || clean.length > MAX_SETLIST_STRING_LENGTH || get().folders[section].length >= 1024) return;
      set((st) => st.folders[section].includes(clean) ? st
        : { folders: { ...st.folders, [section]: [...st.folders[section], clean] } });
      persistFolders();
    },

    renameFolder: (section, name, nextName) => {
      assertBindingsEditable();
      const clean = nextName.trim();
      const current = get();
      const folders = migrateFolders(current.folders, {
        paths: Object.values(current.paths), autos: Object.values(current.autos),
      });
      if (!clean || clean.length > MAX_SETLIST_STRING_LENGTH || clean === name
        || !folders[section].includes(name) || folders[section].includes(clean)) return;
      set({ [section]: Object.fromEntries(Object.entries(current[section]).map(([id, project]) => [id,
        project.folder === name ? { ...project, folder: clean, updatedAt: Date.now() } : project,
      ])) });
      if (section === "paths") persistPaths(); else persistAutos();
      set({ folders: { ...folders, [section]: folders[section].map((folder) => folder === name ? clean : folder) } });
      persistFolders();
    },

    deleteFolder: (section, name) => {
      assertBindingsEditable();
      const st = get();
      const ids = Object.values(st[section]).filter((project) => project.folder === name).map((project) => project.id);
      get().deleteProjects(section, ids);
      set((s) => ({ folders: { ...s.folders, [section]: s.folders[section].filter((f) => f !== name) } }));
      persistFolders();
    },

    moveToFolder: (section, id, folder) => {
      assertBindingsEditable();
      if (!Object.hasOwn(get()[section], id)) return;
      if (folder != null && !get().folders[section].includes(folder)) {
        get().createFolder(section, folder);
        if (!get().folders[section].includes(folder)) return;
      }
      if (section === "paths") get().updatePath(id, { folder });
      else get().updateAuto(id, { folder });
    },

    applyPose: (pose) => {
      const headingRad = pose.headingRad;
      set((st) => ({
        paths: Object.fromEntries(Object.entries(st.paths).map(([k, p]) => {
          const linked = headingRad !== undefined && p.waypoints.some((w) => poseReferenceCount(w, pose.id) > 0);
          if (!linked && aimReferenceCount(p.rotTargets, pose.id) === 0) return [k, p];
          const waypoints = linked ? quantizeDocument(p.waypoints.map((w) => followLinkedPose(w, { ...pose, headingRad })), "waypoints") : p.waypoints;
          return [k, { ...p, waypoints,
            ...(p.constraintZones ? { constraintZones: zonesAfterEdit(p.constraintZones, p.waypoints, waypoints) } : {}),
            ...(p.rotTargets ? { rotTargets: followAimPose(p.rotTargets, pose) } : {}), thumb: null, updatedAt: Date.now() }];
        })),
      }));
      persistPaths();
      // a drive-to step linked to the waypoint follows it; a landmark has no heading and no such step.
      if (headingRad === undefined) return;
      const autos = get().autos;
      const moved = Object.values(autos).flatMap((auto) => {
        const root = followToPose(auto.root, { ...pose, headingRad });
        return root === auto.root ? [] : [{ ...auto, root, semanticRevision: (auto.semanticRevision ?? 0) + 1, updatedAt: Date.now() }];
      });
      if (moved.length > 0) {
        set({ autos: { ...autos, ...Object.fromEntries(moved.map((auto) => [auto.id, auto])) } });
        persistAutos();
      }
      useAutoEditorStore.getState().applyPose({ ...pose, headingRad });
    },

    clearPose: (poseId) => {
      set((st) => ({
        paths: Object.fromEntries(Object.entries(st.paths).map(([k, p]) => {
          if (!p.waypoints.some((w) => poseReferenceCount(w, poseId) > 0) && aimReferenceCount(p.rotTargets, poseId) === 0) return [k, p];
          return [k, { ...p, waypoints: p.waypoints.map((w) => detachPose(w, poseId)),
            ...(p.rotTargets ? { rotTargets: detachAimPose(p.rotTargets, poseId) } : {}) }];
        })),
      }));
      persistPaths();
      get().detachToPose(poseId);
    },

    detachToPose: (poseId) => {
      const autos = get().autos;
      const detached = Object.values(autos).flatMap((auto) => {
        const root = detachToPose(auto.root, poseId);
        return root === auto.root ? [] : [{ ...auto, root, semanticRevision: (auto.semanticRevision ?? 0) + 1, updatedAt: Date.now() }];
      });
      if (detached.length > 0) {
        set({ autos: { ...autos, ...Object.fromEntries(detached.map((auto) => [auto.id, auto])) } });
        persistAutos();
      }
      useAutoEditorStore.getState().clearPose(poseId);
    },

    hydrate: async () => {
      const paths = await loadPersisted<Record<string, PathProject>>(K_PATHS, F_PATHS);
      if (paths && Object.keys(paths).length) {
        const migrated = Object.fromEntries(Object.entries(paths).map(([k, p]) => [k, migratePath(p as PathProject)]));
        set({ paths: migrated });
        // closest spot data a load takes out is saved away at once, so the next load finds none.
        if (JSON.stringify(paths) !== JSON.stringify(get().paths)) persistPaths();
      }
      // nothing persisted means a new install, which starts with no autos.
      const autos = await loadPersisted<unknown>(K_AUTOS, F_AUTOS);
      if (isPlainDataRecord(autos) && Object.keys(autos).length) {
        const migrated = migrateAutoRecords(autos);
        set({ autos: migrated });
        if (JSON.stringify(storedAutos(migrated)) !== JSON.stringify(autos)) persistAutos();
      }
      const folders = await loadPersisted<unknown>(K_FOLDERS, F_FOLDERS);
      set({ folders: migrateFolders(folders ?? undefined, {
        paths: Object.values(get().paths), autos: Object.values(get().autos),
      }) });
      set({ hydrated: true });
    },
  };
});

/** `next`, keeping each entry of `current` whose saved form did not change, so a view of it stays as it is. */
function keepUnchanged<T>(current: Record<string, T>, next: Record<string, T>, stored: (value: T) => unknown = (value) => value): Record<string, T> {
  return Object.fromEntries(Object.entries(next).map(([id, value]) =>
    [id, Object.hasOwn(current, id) && JSON.stringify(stored(current[id])) === JSON.stringify(stored(value)) ? current[id] : value]));
}

/**
 * Another tab of the browser build saved paths, autos or folders: this tab
 * takes what it saved, so a later save here writes it back instead of this
 * tab's older copy. An editor keeps its open document and saves it into the
 * new set. A record this tab cannot read is left for the next load. Returns
 * the function that stops following.
 */
export function followOtherTabs(): () => void {
  const onStorage = (event: StorageEvent) => {
    if (event.storageArea !== localStorage || event.newValue === null || !workspaceWritable()) return;
    if (event.key !== K_PATHS && event.key !== K_AUTOS && event.key !== K_FOLDERS) return;
    try {
      // The event can wait behind a newer save, including one made in this tab.
      const current = localStorage.getItem(event.key);
      if (current === null) return;
      const value: unknown = JSON.parse(current);
      const state = useProjectStore.getState();
      const section = event.key === K_PATHS ? "paths" : event.key === K_AUTOS ? "autos" : null;
      if (section && !isTauri() && state.saving[section]?.pending === false) {
        useProjectStore.setState({ saving: { ...state.saving, [section]: {
          pending: false, error: "Another tab saved changes while this save was failing. Export the workspace before reloading.",
        } } });
        return;
      }
      if (event.key === K_PATHS && isPlainDataRecord(value)) {
        const paths = Object.fromEntries(Object.entries(value).map(([id, path]) => [id, migratePath(path as PathProject)]));
        const next = keepUnchanged(state.paths, paths);
        const externalPathVersions = { ...state.externalPathVersions };
        for (const id of new Set([...Object.keys(state.paths), ...Object.keys(next)])) {
          if (state.paths[id] !== next[id]) externalPathVersions[id] = (externalPathVersions[id] ?? 0) + 1;
        }
        useProjectStore.setState({ paths: next, externalPathVersions });
      } else if (event.key === K_AUTOS) {
        useProjectStore.setState({ autos: keepUnchanged(state.autos, migrateAutoRecords(value), (auto) => storedAutos({ [auto.id]: auto })) });
      } else if (event.key === K_FOLDERS) {
        useProjectStore.setState({ folders: migrateFolders(value, { paths: Object.values(state.paths), autos: Object.values(state.autos) }) });
      }
    } catch { /* left for the next load */ }
  };
  window.addEventListener("storage", onStorage);
  return () => window.removeEventListener("storage", onStorage);
}

function legacyPathRefsRoot(value: unknown): Record<string, unknown> {
  const refs = Array.isArray(value) ? value : [];
  return {
    kind: "group",
    id: "legacy-root",
    type: "sequence",
    children: refs.map((candidate, index) => {
      const pathId = requiredBoundedString(candidate, `Legacy pathRefs[${index}]`);
      return {
        kind: "composer",
        id: `legacy-path-${index}-${pathId}`.slice(0, MAX_SETLIST_STRING_LENGTH),
        composerId: pathId,
      };
    }),
  };
}

function migrateStartPose(value: unknown): AutoProject["startPose"] {
  if (value === null || value === undefined) return null;
  if (!isPlainDataRecord(value)) return null;
  const x = value.x, y = value.y, headingRad = value.headingRad;
  return typeof x === "number" && Number.isFinite(x)
    && typeof y === "number" && Number.isFinite(y)
    && typeof headingRad === "number" && Number.isFinite(headingRad)
    ? { x, y, headingRad }
    : null;
}

function isPlainDataRecord(value: unknown): value is Record<string, unknown> {
  if (typeof value !== "object" || value === null || Array.isArray(value)) return false;
  const prototype = Object.getPrototypeOf(value);
  if (prototype !== Object.prototype && prototype !== null) return false;
  return Object.values(Object.getOwnPropertyDescriptors(value)).every((descriptor) =>
    descriptor.get === undefined && descriptor.set === undefined);
}

function requiredBoundedString(value: unknown, label: string): string {
  if (typeof value !== "string" || value.length > MAX_SETLIST_STRING_LENGTH) {
    throw new AutoMigrationBoundaryError(`${label} must be a bounded string`);
  }
  return value;
}

function finiteNumber(value: unknown, fallback: number): number {
  return typeof value === "number" && Number.isFinite(value) ? value : fallback;
}

function nonNegativeInteger(value: unknown, fallback: number): number {
  return typeof value === "number" && Number.isSafeInteger(value) && value >= 0 ? value : fallback;
}

/** reject accessors/exotic prototypes before the shared migrator reads any recursive property. */
function assertPlainBoundedTreeData(root: unknown): void {
  const pending: Array<{ value: unknown; depth: number }> = [{ value: root, depth: 0 }];
  let values = 0;
  while (pending.length > 0) {
    const { value, depth } = pending.pop()!;
    values++;
    if (values > 8192 || depth > 64) {
      throw new AutoMigrationBoundaryError("Setlist input exceeds the bounded data graph");
    }
    if (typeof value === "string") {
      if (value.length > MAX_SETLIST_STRING_LENGTH) {
        throw new AutoMigrationBoundaryError("Setlist input contains an overlong string");
      }
      continue;
    }
    if (value === null || typeof value !== "object") continue;
    const prototype = Object.getPrototypeOf(value);
    const expectedPrototype = Array.isArray(value) ? Array.prototype : Object.prototype;
    if (prototype !== expectedPrototype && prototype !== null) {
      throw new AutoMigrationBoundaryError("Setlist input contains an invalid prototype");
    }
    const descriptors = Object.getOwnPropertyDescriptors(value);
    for (const descriptor of Object.values(descriptors)) {
      if (descriptor.get !== undefined || descriptor.set !== undefined) {
        throw new AutoMigrationBoundaryError("Setlist input contains an accessor property");
      }
      pending.push({ value: descriptor.value, depth: depth + 1 });
    }
  }
}
