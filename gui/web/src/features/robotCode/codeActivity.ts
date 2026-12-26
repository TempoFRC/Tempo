// What happened to the robot project's files: writes, read-back imports and
// conflicts, removals, pauses, restores and stopped files. The log is kept
// across restarts, per robot project; each entry keeps only what its action
// needs, such as the id of the backup a write kept.
import { create } from "zustand";
import type { IconName } from "../../icons";
import { readPreference, writePreference } from "../../workspace/preferences";
import { useSettingsStore } from "../settings/settingsStore";
import { robotProjectRoot } from "../bindings/codeImport";
import { onDeployLiveWrite, onLiveWrite } from "../sync/liveUpdate";
import { LIVE_FILES, readBackFile, useCodeSyncStore } from "../sync/syncStore";
import { useReadBackStore, type ReadBackStatus } from "./readBack";
import { changeText, undoableImport, type ImportEvent } from "./importEvents";
import { formatQuantityText } from "../../units/measurements";
import type { CodeFileId } from "./codeScreenStore";
import type { Tone } from "./codeFiles";
import { fileLocation } from "./where";

export type ActivityAction = "resolve" | "restore-removed" | "restore-backup" | "undo-library" | "undo-import";

/** A backup the shell keeps of a file, as Restore backup names it. */
export interface BackupRef { root: string; path: string; id: string }

export interface ActivityEntry {
  id: number;
  at: number;
  tone: Tone;
  icon: IconName;
  title: string;
  detail: string;
  actions: ActivityAction[];
  /** the robot project the entry belongs to. */
  project?: string;
  /** the file Resolve selects. */
  file?: CodeFileId;
  /** the backup Restore backup writes back. */
  backup?: BackupRef;
  /** the Library entries Undo takes back out. */
  library?: string[];
  /** the import Undo puts back. */
  importId?: number;
}

const KEY = "tempo.codeActivity.v1";
/** entries kept across every project. */
const LIMIT = 200;
const TONES: readonly Tone[] = ["danger", "info", "accent", "success", "muted"];
const ACTIONS: readonly ActivityAction[] = ["resolve", "restore-removed", "restore-backup", "undo-library", "undo-import"];

const record = (value: unknown): value is Record<string, unknown> => value !== null && typeof value === "object" && !Array.isArray(value);

/** One stored entry, or null when it is malformed. */
function storedEntry(value: unknown): ActivityEntry | null {
  if (!record(value) || typeof value.id !== "number" || typeof value.at !== "number" || typeof value.title !== "string"
    || typeof value.detail !== "string" || typeof value.icon !== "string" || !TONES.includes(value.tone as Tone)
    || !Array.isArray(value.actions)) return null;
  const backup = record(value.backup) && typeof value.backup.root === "string" && typeof value.backup.path === "string"
    && typeof value.backup.id === "string" ? { root: value.backup.root, path: value.backup.path, id: value.backup.id } : undefined;
  return {
    id: value.id, at: value.at, tone: value.tone as Tone, icon: value.icon as IconName, title: value.title, detail: value.detail,
    // removed documents, what an import replaced and what a Library add made live only in memory, so their Restore and Undo do not survive a restart.
    actions: value.actions.filter((action): action is ActivityAction => ACTIONS.includes(action as ActivityAction)
      && action !== "restore-removed" && action !== "undo-import" && action !== "undo-library"
      && (action !== "restore-backup" || !!backup)),
    ...(typeof value.project === "string" ? { project: value.project } : {}),
    ...(typeof value.file === "string" ? { file: value.file as CodeFileId } : {}),
    ...(backup ? { backup } : {}),
    ...(Array.isArray(value.library) && value.library.every((id) => typeof id === "string") ? { library: value.library as string[] } : {}),
  };
}

export function loadActivity(): ActivityEntry[] {
  try {
    const raw: unknown = JSON.parse(readPreference(KEY) ?? "[]");
    return Array.isArray(raw) ? raw.map(storedEntry).filter((entry): entry is ActivityEntry => entry !== null).slice(0, LIMIT) : [];
  } catch { return []; }
}

const loaded = loadActivity();
let next = Math.max(0, ...loaded.map((entry) => entry.id)) + 1;

export const useCodeActivity = create<{ entries: ActivityEntry[] }>(() => ({ entries: loaded }));

/** the robot project entries are logged for now. */
export function activityProject(): string {
  const root = useSettingsStore.getState().codebaseDir;
  return root ? robotProjectRoot(root) : "";
}

export function logActivity(entry: Omit<ActivityEntry, "id" | "at" | "project">): void {
  const entries = [{ ...entry, project: activityProject(), id: next++, at: Date.now() }, ...useCodeActivity.getState().entries].slice(0, LIMIT);
  useCodeActivity.setState({ entries });
  try { writePreference(KEY, JSON.stringify(entries)); } catch { /* kept for this session. */ }
}

/** The entries of the robot project open now, newest first. */
export const projectEntries = (entries: readonly ActivityEntry[], project: string) =>
  entries.filter((entry) => (entry.project ?? "") === project);

const fileName = (path: string) => path.split("/").at(-1) ?? path;

/** the Code screen file a Live update file is listed as. */

/** An import's title and line: the documents a conflict's file version replaced, or the settings an edit changed. */
function importEntry(status: ReadBackStatus, event: ImportEvent | null): { title: string; detail: string } {
  if (event?.resolved) {
    return { title: `Imported ${event.names.join(", ")}`,
      detail: `${event.resolved.by === "policy" ? "My code wins" : "Used the file's version"}: ${status.file} replaced the Tempo edit.` };
  }
  const changes = event?.changes.filter((change) => change.before !== "") ?? [];
  const settings = useSettingsStore.getState();
  return { title: `Imported from ${status.file}`,
    detail: changes.length ? changes.map((change) => `${changeText(change, (text) => formatQuantityText(text, settings))}.`).join(" ") : status.message };
}

useReadBackStore.subscribe((state, previous) => {
  for (const kind of ["autos", "config", "poses"] as const) {
    const status = state.status[kind];
    const before = previous.status[kind];
    if (!status || status === before || status.message === before?.message && status.importId === before?.importId) continue;
    if (status.state === "imported") {
      if (!/^(Imported|Removed)/.test(status.message)) continue;
      const event = undoableImport(status.importId);
      logActivity({ tone: "info", icon: "import", ...importEntry(status, event), actions: event ? ["undo-import"] : [],
        ...(event ? { importId: event.id } : {}) });
    } else {
      logActivity({ tone: "danger", icon: "error", title: `${status.state === "conflict" ? "Conflict" : "Can't read an edit"} in ${status.file}`,
        detail: `${status.message} Live update skips this file until then; other files keep updating.`, actions: ["resolve"],
        file: readBackFile(kind) });
    }
  }
  if (state.found && state.found !== previous.found) {
    logActivity({ tone: "info", icon: "search", title: `Found Tempo's ${state.found.kind === "autos" ? "autos" : "robot setup"} after a move`,
      detail: `The code around it in ${state.found.file} changed. Tempo matched its code and keeps writing there.`, actions: [] });
  }
  if (state.removed && state.removed !== previous.removed) {
    const names = [...state.removed.paths, ...state.removed.autos].map((doc) => doc.name);
    logActivity({ tone: "accent", icon: "undo", title: `Removed ${names.join(", ")}`,
      detail: `Deleted from ${state.removed.file} by hand, so Tempo removed ${names.length === 1 ? "it" : "them"} too.`, actions: ["restore-removed"] });
  }
});

useCodeSyncStore.subscribe((state, previous) => {
  const paused = LIVE_FILES.filter((id) => state.live[id]?.paused === "scope" && previous.live[id]?.paused !== "scope");
  if (paused.length) {
    logActivity({ tone: "muted", icon: "pause", title: "Live update paused",
      detail: `The robot project, the language or a file Tempo writes to changed, so Live update stopped writing ${paused.length === 1 ? "a file" : `${paused.length} files`}.`,
      actions: [] });
  }
});

onLiveWrite((file, result) => {
  const settings = useSettingsStore.getState();
  const name = file.destination.file;
  const location = fileLocation(settings.codebaseDir, settings.defaultLang, file.destination);
  const backup = result.lastBackupId ? { ...location, id: result.lastBackupId } : undefined;
  if (result.replaced.length) {
    logActivity({ tone: "accent", icon: "pencil", title: `Tempo's version replaced the edit in ${name}`,
      detail: "Read edits back is off for this file, so the edit made outside Tempo was not imported. Backup kept.",
      actions: backup ? ["restore-backup"] : [], backup });
    return;
  }
  logActivity({ tone: "success", icon: "pencil", title: `Live update wrote ${name}`, detail: backup ? "Backup kept." : "",
    actions: backup ? ["restore-backup"] : [], backup });
});

onDeployLiveWrite((write) => {
  const backup = write.backupId ? { root: write.root, path: write.path, id: write.backupId } : undefined;
  logActivity({ tone: "success", icon: "pencil", title: `Live update wrote ${fileName(write.path)}`,
    detail: write.summary ? `${write.summary}${backup ? " Backup kept." : ""}` : backup ? "Backup kept." : `${write.path} created.`,
    actions: backup ? ["restore-backup"] : [], backup });
});
