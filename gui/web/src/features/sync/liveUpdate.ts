// Live update writes each Robot Code destination file on its own whenever the
// workspace changes, through the same write as the Code screen, after the same
// read-back has imported any edits made to it outside Tempo. A file that can't
// be written stops only itself; the others keep updating. The field copy, the
// active game pack's TOML in the robot project's deploy folder, is written the
// same way when its own Live update is on.
import { useContext, useEffect } from "react";
import { PlannerContext } from "../../planner/plannerContext";
import { errorText, QuantityError } from "../../units/measurements";
import { isTauri } from "../../platform/tauriBridge";
import { robotFilesCurrent, useRobotFilesWritable, workspaceGeneration } from "../../workspace/activity";
import { useProjectStore } from "../../workspace/projectStore";
import { useSettingsStore } from "../settings/settingsStore";
import { useRobotStore } from "../robot/robotStore";
import { usePackStore } from "../packs/packStore";
import { usePoseStore } from "../poses/poseStore";
import { useBindingsStore } from "../bindings/bindingsStore";
import { useEditorStore } from "../paths/pathEditorStore";
import { useAutoEditorStore } from "../autos/autoEditorStore";
import { useRobotConstants } from "../robot/constantStore";
import { destinationIssue } from "../robotCode/destinations";
import { workspaceRobotFiles } from "../robotCode/workspaceFiles";
import { writeRobotProject, type WriteResult } from "../robotCode/projectSync";
import { checkReadBack, readBackRuns, useReadBackStore } from "../robotCode/readBack";
import type { RobotCodeFile } from "../robotCode/projectFiles";
import { robotProjectRoot } from "../bindings/codeImport";
import { deployPackPath, readDeployPack, writeDeployPack } from "../packs/deployPack";
import { packBehindSummary } from "../packs/packDiff";
import { packView } from "../packs/packDoc";
import { codeBlocker, withSourceLock } from "./codeSync";
import { draftHeld } from "./draftHold";
import { StaleImportError } from "./staleImport";
import { LIVE_FILES, liveOn, liveScopeOf, readBackOf, sameFileScope, SYNC_FILES, useCodeSyncStore, type SyncFileId } from "./syncStore";

export const DRAFT_SYNC_WAIT = "Waiting for the editable code to parse";
export const SCOPE_CHANGED = "The file this code is written to changed. Turn Live update on to write there.";
/** Live update writes a file this long after the last change. */
export const LIVE_DEBOUNCE_MS = 1000;
/** how soon after a change the files it changed show as waiting to be written. */
const PENDING_CHECK_MS = 200;

export function liveScope(): string {
  const settings = useSettingsStore.getState();
  return liveScopeOf(settings.codebaseDir, settings.defaultLang, settings.robotCode[settings.defaultLang]);
}

/** Why no file can be written now, or null. */
export function syncBlocker(): string | null {
  const blocker = codeBlocker();
  if (blocker) return blocker;
  const settings = useSettingsStore.getState();
  if (!settings.codebaseDir) return "Choose the robot project on the Robot Code page first.";
  return destinationIssue(settings.robotCode[settings.defaultLang], settings.defaultLang);
}

/** What the field copy is written to: the robot project and its deploy layout. A change pauses its Live update. */
export function deployScope(): string {
  const settings = useSettingsStore.getState();
  return JSON.stringify([settings.codebaseDir ? robotProjectRoot(settings.codebaseDir) : "", settings.defaultLang === "python"]);
}

const scopeOf = (id: SyncFileId) => id === "deploy" ? deployScope() : liveScope();

/** Why the field copy can't be written now, or null. */
function deployBlocker(): string | null {
  if (!useSettingsStore.getState().codebaseDir) return "Choose the robot project on the Robot Code page first.";
  return usePackStore.getState().getActivePackToml() ? null : "Select a game pack first.";
}

const deployKey = (contents: string) => JSON.stringify([deployScope(), contents]);

/** the core's own reading of a pack, which refuses what the robot would refuse; none outside the app. */
let corePack: ((toml: string) => Promise<unknown>) | null = null;

/** what each file last had written, so a workspace change that leaves a file unchanged writes nothing. */
const lastWritten = new Map<SyncFileId, string>();
const writtenKey = (file: RobotCodeFile) => JSON.stringify([liveScope(), file.destination.path, file.text]);

/** Records a write made outside Live update, so Live update does not write the same text again. */
export function noteWritten(file: RobotCodeFile): void {
  lastWritten.set(file.id, writtenKey(file));
}

/**
 * Forgets what Live update last wrote to a file, so its next update writes
 * even when the workspace generates that text again, as after Undo of an
 * import whose own write had not run yet.
 */
export function writeAgain(id: SyncFileId): void {
  lastWritten.delete(id);
}

/** Called with what a Live update write replaced and kept, for the Activity log. */
let onWritten: ((file: RobotCodeFile, result: WriteResult) => void) | null = null;
export function onLiveWrite(listener: typeof onWritten): void { onWritten = listener; }

/** a field copy Live update wrote: where, the backup of the copy it replaced, and what changed in Field. */
export interface DeployLiveWrite { root: string; path: string; backupId: string | null; summary: string | null }
let onDeployWritten: ((write: DeployLiveWrite) => void) | null = null;
export function onDeployLiveWrite(listener: typeof onDeployWritten): void { onDeployWritten = listener; }

function pauseForWorkspaceChange(): void {
  const bindings = useBindingsStore.getState();
  if (!bindings.replacementPending && !bindings.recoveryRequired) return;
  for (const id of LIVE_FILES) {
    if (liveOn(useCodeSyncStore.getState(), id)) useCodeSyncStore.getState().pause(id, "Workspace replaced. Resume after review.");
  }
}

// Import recovery runs before the app mounts or starts background updates.
useBindingsStore.subscribe(pauseForWorkspaceChange);

function clearPending(id: SyncFileId): void {
  const { [id]: due, ...rest } = useCodeSyncStore.getState().pending;
  if (due !== undefined) useCodeSyncStore.getState().setPending(rest);
}

/**
 * Reads back and writes one file: on a workspace change while its Live update
 * is on, or once for Write now (`manual`).
 */
export async function updateFile(id: SyncFileId, manual = false): Promise<void> {
  if (id === "deploy") return updateDeploy(manual);
  const generation = workspaceGeneration();
  pauseForWorkspaceChange();
  const store = useCodeSyncStore.getState();
  const live = store.live[id];
  // a file the destinations no longer have (they are invalid, so nothing is generated)
  // has nothing to write or pause; a pause left from before is dropped with it.
  if ((live?.paused || store.status[id] || store.pending[id] !== undefined || manual || liveOn(store, id))
    && !workspaceRobotFiles().files.some((file) => file.id === id)) {
    clearPending(id);
    if (live?.paused) {
      const { paused: _paused, ...rest } = live;
      store.put(id, rest);
    }
    if (store.status[id]) store.report(id, { state: "idle", message: "" });
    return;
  }
  if (!manual && !liveOn(store, id)) return clearPending(id);
  if (!manual && !sameFileScope(id, live!.scope, liveScope())) {
    store.pause(id, SCOPE_CHANGED, "scope");
    return;
  }
  const enabled = () => liveOn(useCodeSyncStore.getState(), id);
  // the Code views emit from the same workspace, so nothing is read back or written while one holds a draft
  // that does not parse; its release changes an editor store, which schedules the waiting update.
  const waitForDraft = () => {
    if (!draftHeld()) return false;
    useCodeSyncStore.getState().report(id, enabled() ? { state: "pending", message: DRAFT_SYNC_WAIT }
      : { state: "idle", message: "The editable code has not parsed. Update again once it does." });
    return true;
  };
  try {
    const blocker = syncBlocker();
    if (blocker) throw new Error(blocker);
    if (waitForDraft()) return;
    const kind = readBackOf(id);
    const scope = liveScope();
    if (kind && readBackRuns(kind)) {
      const settled = await checkReadBack([kind]);
      if (!robotFilesCurrent(generation) || waitForDraft()) return;
      // a robot project, language or destinations picked during the read-back gets its own read-back first.
      if (liveScope() !== scope) throw new StaleImportError("The robot project changed while reading back.");
      if (!settled) throw new StaleImportError("The workspace changed while reading back.");
      const readBack = useReadBackStore.getState().status[kind];
      if (readBack && readBack.state !== "imported") throw new Error(readBack.message);
    }
    const { files, error } = workspaceRobotFiles();
    const file = files.find((entry) => entry.id === id);
    // the destinations no longer have this file.
    if (!file) { clearPending(id); return; }
    if (error && id === "autos") throw new QuantityError(error);
    if (!file.ready) throw new Error("Robot code is incomplete.");
    const written = writtenKey(file);
    // Live update turned off for this file, or for every file, during the read-back writes nothing.
    if (!manual && !enabled()) throw new Error("Live update was turned off.");
    if (manual || lastWritten.get(id) !== written) {
      useCodeSyncStore.getState().report(id, { state: "pending", message: "Writing changes" });
      const result = await writeRobotProject([file], manual ? {} : { proceed: enabled });
      lastWritten.set(id, written);
      const current = useCodeSyncStore.getState().live[id];
      if (result.lastBackup && current) useCodeSyncStore.getState().put(id, { ...current, backupPath: result.lastBackup });
      onWritten?.(file, result);
    }
    if (!robotFilesCurrent(generation)) return;
    clearPending(id);
    useCodeSyncStore.getState().report(id, { state: "synced", message: enabled() ? "Up to date" : "Updated" });
  } catch (error) {
    reportFailure(id, error, manual, generation);
  }
}

/** Reports why a file's update stopped, unless the workspace moved on and a later update reports. */
function reportFailure(id: SyncFileId, error: unknown, manual: boolean, generation: number): void {
  if (!robotFilesCurrent(generation)) return;
  clearPending(id);
  const enabled = liveOn(useCodeSyncStore.getState(), id);
  // Live update turned off while the write was prepared: nothing was written, and nothing is wrong.
  if (!manual && !enabled) {
    useCodeSyncStore.getState().report(id, { state: "idle", message: "Live update off" });
    return;
  }
  // the workspace changed during the write; the change schedules the next one.
  if (error instanceof StaleImportError) {
    useCodeSyncStore.getState().report(id, enabled ? { state: "pending", message: "Waiting for latest changes" }
      : { state: "idle", message: "Changes pending. Update again." });
    return;
  }
  useCodeSyncStore.getState().report(id, { state: "blocked", message: errorText(error) });
}

/**
 * Writes the active game pack as the robot project's field copy: on a change
 * while its Live update is on, or once for Write now (`manual`). The shell
 * refuses a copy changed since it was read and keeps a backup of the one it
 * replaces.
 */
async function updateDeploy(manual: boolean): Promise<void> {
  const generation = workspaceGeneration();
  pauseForWorkspaceChange();
  const store = useCodeSyncStore.getState();
  const live = store.live.deploy;
  if (!manual && !liveOn(store, "deploy")) return clearPending("deploy");
  if (!manual && live!.scope !== deployScope()) {
    store.pause("deploy", SCOPE_CHANGED, "scope");
    return;
  }
  const enabled = () => liveOn(useCodeSyncStore.getState(), "deploy");
  try {
    const blocker = deployBlocker();
    if (blocker) throw new Error(blocker);
    const contents = usePackStore.getState().getActivePackToml();
    if (!contents) throw new Error("Select a game pack first.");
    // a TOML draft that does not parse would replace the robot's working field.
    if (!packView(contents)) throw new Error("The game pack's TOML doesn't parse. Fix it in Field to copy it.");
    if (corePack) {
      try { await corePack(contents); } catch (cause) {
        throw new Error(`The game pack's TOML doesn't load: ${cause instanceof Error ? cause.message : String(cause)} Fix it in Field to copy it.`);
      }
    }
    // the destination is read after the check, with the key the write compares against under the lock;
    // a project changed during the check pauses Live update as any scope change does.
    if (!manual && useCodeSyncStore.getState().live.deploy?.scope !== deployScope()) {
      useCodeSyncStore.getState().pause("deploy", SCOPE_CHANGED, "scope");
      return;
    }
    const settings = useSettingsStore.getState();
    const root = robotProjectRoot(settings.codebaseDir), python = settings.defaultLang === "python";
    const key = deployKey(contents);
    if (manual || lastWritten.get("deploy") !== key) {
      useCodeSyncStore.getState().report("deploy", { state: "pending", message: "Writing changes" });
      const written = await withSourceLock(async () => {
        const copy = await readDeployPack(root, python);
        if (!manual && !enabled()) throw new Error("Live update was turned off.");
        if (!robotFilesCurrent(generation) || usePackStore.getState().getActivePackToml() !== contents || deployKey(contents) !== key) {
          throw new StaleImportError("The field changed while it was written.");
        }
        if (copy === contents) return null;
        return { result: await writeDeployPack(root, python, copy, contents), summary: packBehindSummary(copy, contents) };
      });
      lastWritten.set("deploy", key);
      if (written) {
        const current = useCodeSyncStore.getState().live.deploy;
        if (written.result.backupPath && current) useCodeSyncStore.getState().put("deploy", { ...current, backupPath: written.result.backupPath });
        onDeployWritten?.({ root, path: deployPackPath(settings.defaultLang), backupId: written.result.backupId ?? null, summary: written.summary });
      }
    }
    if (!robotFilesCurrent(generation)) return;
    clearPending("deploy");
    useCodeSyncStore.getState().report("deploy", { state: "synced", message: enabled() ? "Up to date" : "Updated" });
  } catch (error) {
    reportFailure("deploy", error, manual, generation);
  }
}

/**
 * Turns one file's Live update on for the current destinations, writing it at
 * once, or off. Turning a file on also turns on the switch for every file.
 */
export async function setLiveUpdate(id: SyncFileId, enabled: boolean): Promise<void> {
  const store = useCodeSyncStore.getState();
  if (!enabled) {
    store.pause(id, "Live update off");
    return;
  }
  const blocker = id === "deploy" ? deployBlocker() : syncBlocker();
  if (blocker) {
    store.report(id, { state: "blocked", message: blocker });
    return;
  }
  // a piece with no file has nothing for Live update to write.
  const settings = useSettingsStore.getState();
  if (id !== "deploy" && !settings.robotCode[settings.defaultLang].homes[id]) return;
  lastWritten.delete(id);
  const { paused: _paused, ...entry } = store.live[id] ?? { enabled: false, scope: "" };
  store.put(id, { ...entry, enabled: true, scope: scopeOf(id) });
  if (!store.master) store.setMaster(true);
  await updateFile(id);
}

/**
 * The switch for every file. Off: no file writes on its own, and each keeps
 * its own switch for when it comes back on. On with no file switched on: every
 * code file the destinations have is turned on; the field copy keeps its own
 * switch, since the robot reads it only when it boots.
 */
export async function setMasterLive(on: boolean): Promise<void> {
  const store = useCodeSyncStore.getState();
  if (!on) {
    store.setMaster(false);
    return;
  }
  const ids = workspaceRobotFiles().files.map((file) => file.id);
  if (LIVE_FILES.some((id) => store.live[id]?.enabled)) {
    store.setMaster(true);
    return;
  }
  for (const id of ids) await setLiveUpdate(id, true);
}

/** Every file Live update writes now: each written file with Live update on, by when it is due. */
function markPending(due: number): void {
  const state = useCodeSyncStore.getState();
  const ids = SYNC_FILES.filter((id) => liveOn(state, id));
  const pending: Partial<Record<SyncFileId, number>> = {};
  if (liveOn(state, "deploy")) {
    const contents = usePackStore.getState().getActivePackToml();
    if (contents && lastWritten.get("deploy") !== deployKey(contents)) pending.deploy = due;
  }
  if (ids.length) {
    const { files } = workspaceRobotFiles();
    for (const id of ids) {
      const file = files.find((entry) => entry.id === id);
      if (file?.ready && lastWritten.get(id) !== writtenKey(file)) pending[id] = due;
    }
  }
  const before = state.pending;
  if (Object.keys(pending).length || Object.keys(before).length) state.setPending(pending);
}

/** Desktop: keeps every file with Live update on written as the workspace changes. */
export function useCodeSync(): void {
  const writable = useRobotFilesWritable();
  const planner = useContext(PlannerContext);
  useRobotConstants();
  useEffect(() => {
    corePack = planner ? (toml) => planner.parsePack(toml) : null;
    return () => { corePack = null; };
  }, [planner]);
  useEffect(() => {
    if (!isTauri() || !writable) return;
    pauseForWorkspaceChange();
    let timer: ReturnType<typeof setTimeout> | undefined;
    let check: ReturnType<typeof setTimeout> | undefined;
    const schedule = () => {
      clearTimeout(timer);
      clearTimeout(check);
      const due = Date.now() + LIVE_DEBOUNCE_MS;
      check = setTimeout(() => markPending(due), PENDING_CHECK_MS);
      timer = setTimeout(() => {
        for (const id of LIVE_FILES) void updateFile(id);
      }, LIVE_DEBOUNCE_MS);
    };
    // read-back statuses too: a resolved conflict lets the waiting write proceed.
    const disposers = [useProjectStore, useSettingsStore, useRobotStore, usePackStore, usePoseStore, useBindingsStore,
      useEditorStore, useAutoEditorStore, useReadBackStore].map((store) => (store as { subscribe: (listener: () => void) => () => void }).subscribe(schedule));
    disposers.push(useCodeSyncStore.subscribe((state, previous) => {
      if (LIVE_FILES.some((id) => liveOn(state, id) && !liveOn(previous, id))) schedule();
    }));
    schedule();
    return () => { clearTimeout(timer); clearTimeout(check); disposers.forEach((dispose) => dispose()); };
  }, [writable]);
}
