import type { QuantityText } from "../../units/measurements";
import { readPreference, removePreference, writePreference } from "../../workspace/preferences";
import { create } from "zustand";
import type { Lang } from "../../planner/types";
import type { CodeDestinations } from "../robotCode/destinations";

/**
 * What Live update writes, each on its own: the three pieces of generated
 * code that have a file (the autos, the waypoints as `poses` and the robot
 * config as `setup`), and the field copy (`deploy`), the active game pack's
 * TOML in the deploy folder.
 */
export type SyncFileId = "autos" | "poses" | "setup" | "deploy";
/** the robot code files, which the generated code writes. */
export const SYNC_FILES: readonly Exclude<SyncFileId, "deploy">[] = ["autos", "poses", "setup"];
/** every file Live update can write: the robot code files and the field copy. */
export const LIVE_FILES: readonly SyncFileId[] = [...SYNC_FILES, "deploy"];

/** The files each Live update kind of `tempo.codeSync.v2` wrote. */
export const LEGACY_KIND_FILES = { autos: ["autos", "poses"], config: ["setup"] } as const satisfies Record<string, readonly SyncFileId[]>;

/** Live update and writing for one robot code file. */
export interface FileSync {
  enabled: boolean;
  /** the robot folder, language and destinations it was turned on for; a change pauses it. */
  scope: string;
  backupPath?: string | null;
  /** turned off because the robot folder, language or destinations changed, not by hand. */
  paused?: "scope";
  /** false when edits to the robot config this file holds are not read back; Tempo's version wins on the next write. */
  readBack?: boolean;
  /** who wins when the file and Tempo both changed, in place of the project setting: ask, or import the file's version. */
  wins?: BothChange;
}

/** When a file and Tempo both changed: stop and ask, or take the file's version (My code wins). */
export type BothChange = "ask" | "code";
export type FileSyncs = Partial<Record<SyncFileId, FileSync>>;
export interface SyncStatus {
  state: "idle" | "pending" | "synced" | "blocked";
  message: QuantityText;
}
const KEY = "tempo.codeSync.v3";
/** Live update per kind (autos and poses; the robot setup), read once to migrate it to per-file. */
export const LIVE_V2_KEY = "tempo.codeSync.v2";
const NOTICES_KEY = "tempo.codeSync.notices.v1";
/** Connections of the Code sync that kept their own source locations; read once to migrate them. */
export const LEGACY_KEY = "tempo.codeSync.v1";

/** What Live update writes to: the robot folder, the language and each piece's file. A change to a file's own part pauses it until it is turned on again. */
export function liveScopeOf(root: string, lang: Lang, destinations: CodeDestinations): string {
  const home = (piece: "setup" | "autos" | "poses") => {
    const at = destinations.homes[piece];
    return at ? `${at.kind}:${at.path}${at.beside ? ":beside" : ""}` : null;
  };
  return JSON.stringify([root, lang, home("setup"), home("autos"), home("poses")]);
}

/** The parts of a `liveScopeOf` scope that decide where each robot code file goes: the robot folder, the language and the piece's own file. */
const SCOPE_PARTS: Record<Exclude<SyncFileId, "deploy">, readonly number[]> = {
  setup: [0, 1, 2],
  autos: [0, 1, 3],
  poses: [0, 1, 4],
};

/** Whether two `liveScopeOf` scopes put the file `id` in the same place; a change elsewhere leaves it running. */
export function sameFileScope(id: Exclude<SyncFileId, "deploy">, saved: string, current: string): boolean {
  if (saved === current) return true;
  try {
    const before: unknown = JSON.parse(saved);
    const now: unknown = JSON.parse(current);
    if (!Array.isArray(before) || !Array.isArray(now) || before.length !== now.length) return false;
    return SCOPE_PARTS[id].every((index) => JSON.stringify(before[index]) === JSON.stringify(now[index]));
  } catch { return false; }
}

function record(value: unknown): value is Record<string, unknown> {
  return value !== null && typeof value === "object" && !Array.isArray(value);
}

/** one stored file entry, or null when it is malformed. */
function fileSync(entry: unknown): FileSync | null {
  if (!record(entry) || typeof entry.enabled !== "boolean" || typeof entry.scope !== "string"
    || (entry.backupPath != null && typeof entry.backupPath !== "string")) return null;
  return { enabled: entry.enabled, scope: entry.scope, ...(entry.backupPath ? { backupPath: entry.backupPath as string } : {}),
    ...(entry.paused === "scope" && !entry.enabled ? { paused: "scope" as const } : {}),
    ...(entry.readBack === false ? { readBack: false } : {}),
    ...(entry.wins === "ask" || entry.wins === "code" ? { wins: entry.wins } : {}) };
}

/** Live update as saved: the switch for every file, and each file's own. */
export interface SavedLive { master: boolean; files: FileSyncs }

/**
 * Per-kind Live update (`tempo.codeSync.v2`) as per-file: the autos kind's
 * switch, scope, pause and last backup carry to the autos and poses files, the
 * robot configuration's to the setup file. The switch for
 * every file starts on, so each file writes exactly when its kind did.
 */
export function migrateLiveV2(raw: unknown): SavedLive {
  const files: FileSyncs = {};
  if (record(raw)) {
    for (const kind of ["autos", "config"] as const) {
      const entry = fileSync(raw[kind]);
      if (!entry) continue;
      for (const id of LEGACY_KIND_FILES[kind]) files[id] = { ...entry };
    }
  }
  return { master: true, files };
}

export function parseSavedLive(raw: unknown): SavedLive {
  if (!record(raw) || raw.version !== 3) return { master: true, files: {} };
  const files: FileSyncs = {};
  if (record(raw.files)) {
    for (const id of LIVE_FILES) {
      const entry = fileSync(raw.files[id]);
      if (entry) files[id] = entry;
    }
  }
  return { master: raw.master !== false, files };
}

/**
 * The files a stored `tempo.codeSync.v3` marks `stopped: true`, as the
 * releases that kept destinations per piece marked a file stopped by hand.
 * The migration of those destinations leaves each such piece without a
 * file; Live update itself carries no such mark.
 */
export function storedStopped(raw: unknown): SyncFileId[] {
  if (!record(raw) || raw.version !== 3 || !record(raw.files)) return [];
  const files = raw.files;
  return LIVE_FILES.filter((id) => record(files[id]) && files[id].stopped === true);
}

/** `storedStopped` of what this computer stores now. */
export function loadStoredStopped(): SyncFileId[] {
  try { return storedStopped(JSON.parse(readPreference(KEY) ?? "null")); } catch { return []; }
}

function loadLive(): SavedLive {
  try {
    const saved = readPreference(KEY);
    if (saved !== null) return parseSavedLive(JSON.parse(saved));
    const legacy = readPreference(LIVE_V2_KEY);
    return migrateLiveV2(legacy === null ? null : JSON.parse(legacy));
  } catch { return { master: true, files: {} }; }
}

function loadNotices(): string[] {
  try {
    const raw: unknown = JSON.parse(readPreference(NOTICES_KEY) ?? "[]");
    return Array.isArray(raw) ? raw.filter((entry): entry is string => typeof entry === "string") : [];
  } catch { return []; }
}

interface SyncState {
  /** the switch for every file: off, no file writes on its own. */
  master: boolean;
  live: FileSyncs;
  status: Partial<Record<SyncFileId, SyncStatus>>;
  /** when Live update writes each file with a change waiting, in ms since the epoch. */
  pending: Partial<Record<SyncFileId, number>>;
  /** one-time notices about files Live update no longer writes, shown until dismissed. */
  notices: string[];
  dismissNotices: () => void;
  put: (id: SyncFileId, live: FileSync) => void;
  /** forgets a file's Live update, pending write and status, as when its piece has no file any more. */
  remove: (id: SyncFileId) => void;
  pause: (id: SyncFileId, message?: string, reason?: "scope") => void;
  report: (id: SyncFileId, status: SyncStatus) => void;
  setMaster: (on: boolean) => void;
  setPending: (pending: Partial<Record<SyncFileId, number>>) => void;
}

export function saveLiveUpdates(live: SavedLive): void {
  writePreference(KEY, JSON.stringify({ version: 3, master: live.master, files: live.files }));
}

const saveState = (state: { master: boolean; live: FileSyncs }) => saveLiveUpdates({ master: state.master, files: state.live });

export function dropLegacyConnections(): void {
  try { removePreference(LEGACY_KEY); } catch { /* the migrated connections are already stored. */ }
}

const initial = loadLive();

export const useCodeSyncStore = create<SyncState>((set, get) => ({
  master: initial.master, live: initial.files, status: {}, pending: {}, notices: loadNotices(),
  dismissNotices: () => {
    set({ notices: [] });
    try { removePreference(NOTICES_KEY); } catch { /* dismissed for this session. */ }
  },
  put: (id, entry) => {
    const live = { ...get().live, [id]: entry };
    saveState({ master: get().master, live });
    set({ live });
  },
  remove: (id) => {
    const { [id]: _live, ...live } = get().live;
    const { [id]: _pending, ...pending } = get().pending;
    const { [id]: _status, ...status } = get().status;
    set({ live, pending, status });
    try { saveState({ master: get().master, live }); } catch { /* the entry stays forgotten for this session. */ }
  },
  pause: (id, message = "Paused", reason) => {
    const entry = get().live[id];
    const { paused: _paused, ...rest } = entry ?? { enabled: false, scope: "" };
    const live = entry ? { ...get().live, [id]: { ...rest, enabled: false, ...(reason ? { paused: reason } : {}) } } : get().live;
    const { [id]: _pending, ...pending } = get().pending;
    set({ live, pending, status: { ...get().status, [id]: { state: "idle", message } } });
    try { saveState({ master: get().master, live }); } catch { /* Pausing remains effective without storage. */ }
  },
  report: (id, status) => set({ status: { ...get().status, [id]: status } }),
  setMaster: (master) => {
    set({ master, ...(master ? {} : { pending: {} }) });
    try { saveState({ master, live: get().live }); } catch { /* the switch holds for this session. */ }
  },
  setPending: (pending) => set({ pending }),
}));

/** Whether Live update writes the file: the switch for every file and its own are on. */
export function liveOn(state: Pick<SyncState, "master" | "live">, id: SyncFileId): boolean {
  const entry = state.live[id];
  return state.master && !!entry?.enabled;
}

/** The read-backs: the paths and autos in the autos file, the robot config in the setup file, and the poses file. */
export type ReadBackSource = "autos" | "config" | "poses";

/** The read-back of a file, or null for the field copy, which Tempo does not read back. */
export function readBackOf(id: SyncFileId): ReadBackSource | null {
  return id === "setup" ? "config" : id === "deploy" ? null : id;
}

/** The file a read-back reports on. */
export const readBackFile = (source: ReadBackSource): SyncFileId => source === "config" ? "setup" : source;

/** Whether a read-back runs: always, except for the robot config with Read edits back off. */
export function readBackOn(state: Pick<SyncState, "live">, source: ReadBackSource): boolean {
  const entry = state.live[readBackFile(source)];
  return source !== "config" || entry?.readBack !== false;
}

/** Who wins for a file when it and Tempo both changed: its own setting, else the project's. */
export function bothChangeOf(state: Pick<SyncState, "live">, id: SyncFileId, project: BothChange): BothChange {
  return state.live[id]?.wins ?? project;
}

/** Adds notices not already shown. */
export function addSyncNotices(notices: readonly string[]): void {
  const current = useCodeSyncStore.getState().notices;
  const next = [...current, ...notices.filter((notice) => !current.includes(notice))];
  if (next.length === current.length) return;
  useCodeSyncStore.setState({ notices: next });
  try { writePreference(NOTICES_KEY, JSON.stringify(next)); } catch { /* shown for this session. */ }
}

/** Reloads Live update from storage, after a migration wrote it. */
export function reloadLiveUpdates(): void {
  const saved = loadLive();
  useCodeSyncStore.setState({ master: saved.master, live: saved.files });
}
