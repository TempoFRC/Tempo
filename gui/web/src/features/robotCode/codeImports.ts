// Undo of a read-back import: the workspace documents go back to what they
// were before it. An import that settled a conflict by taking the file's
// version also puts back what Tempo tracked in the file, so the conflict shows
// again and waits for a choice. Any other import leaves the file as Tempo's,
// so the next write puts Tempo's version back there, keeping a backup.
import { formatQuantityText } from "../../units/measurements";
import { useProjectStore } from "../../workspace/projectStore";
import { isPathOpen, useEditorStore } from "../paths/pathEditorStore";
import { useAutoEditorStore } from "../autos/autoEditorStore";
import { usePoseStore } from "../poses/poseStore";
import { useRobotStore } from "../robot/robotStore";
import { useSettingsStore } from "../settings/settingsStore";
import { restoreConfig } from "../sync/configUpdates";
import { withSourceLock } from "../sync/codeSync";
import { readCodeFile } from "../sync/sourceFiles";
import { liveOn, readBackFile, useCodeSyncStore } from "../sync/syncStore";
import { writeAgain } from "../sync/liveUpdate";
import { checkReadBack, useReadBackStore } from "./readBack";
import { savePoses } from "./poseReadBack";
import { askAgainFor, markUndone, undoableImport, type DocumentUndo, type ImportEvent } from "./importEvents";
import { logActivity } from "./codeActivity";
import { asLocal, pieceRecord, readTracking, saveTracking, trackingInWorkspace, withoutPiece, withPiece, type WrittenFile } from "./writtenFiles";

const same = (a: unknown, b: unknown) => JSON.stringify(a) === JSON.stringify(b);

/** The names of what changed after the import, which Undo would overwrite; empty when everything is as the import left it. */
function changedSince(undo: DocumentUndo): string[] {
  if (undo.kind === "config") {
    const { maxV, maxA, maxC, autoPathLimits } = useSettingsStore.getState();
    return useRobotStore.getState().config === undo.after.config && same({ maxV, maxA, maxC, autoPathLimits }, undo.after.limits) ? [] : ["Robot"];
  }
  if (undo.kind === "poses") {
    const poses = usePoseStore.getState().poses;
    return Object.entries(undo.poses).filter(([id, entry]) => (poses[id] ?? null) !== entry.after)
      .map(([id, entry]) => entry.before?.name ?? entry.after?.name ?? id);
  }
  const { paths, autos } = useProjectStore.getState();
  const editor = useEditorStore.getState(), autoEditor = useAutoEditorStore.getState();
  const unsaved = (id: string) => isPathOpen(editor) && editor.pathId === id && editor.dirty || autoEditor.auto?.id === id && autoEditor.dirty;
  // a document the import added goes again, so an auto made since that uses it would lose a step.
  const added = new Set([...Object.entries(undo.paths), ...Object.entries(undo.autos)].filter(([, entry]) => !entry.before).map(([id]) => id));
  // an open auto's unsaved steps count beside its saved ones.
  const draft = autoEditor.dirty ? autoEditor.auto : null;
  const users = [...Object.values(autos), ...draft ? [draft] : []]
    .filter((auto, index, all) => !undo.autos[auto.id] && [...uses(auto.root)].some((id) => added.has(id))
      && all.findIndex((other) => other.id === auto.id && [...uses(other.root)].some((id) => added.has(id))) === index);
  return [...Object.entries(undo.paths).filter(([id, entry]) => (paths[id] ?? null) !== entry.after || unsaved(id)),
    ...Object.entries(undo.autos).filter(([id, entry]) => (autos[id] ?? null) !== entry.after || unsaved(id))]
    .map(([id, entry]) => entry.before?.name ?? entry.after?.name ?? id).concat(users.map((auto) => auto.name));
}

/** the ids of the paths and autos a step tree uses. */
function uses(root: unknown, found = new Set<string>()): Set<string> {
  if (Array.isArray(root)) root.forEach((value) => uses(value, found));
  else if (root && typeof root === "object") {
    const node = root as Record<string, unknown>;
    for (const key of ["composerId", "setlistId"]) if (typeof node[key] === "string") found.add(node[key] as string);
    Object.values(node).forEach((value) => uses(value, found));
  }
  return found;
}

/** a patch that makes `now` exactly `then`: fields the import added are cleared, not merged over. */
const whole = <T extends object>(now: T, then: T): Partial<T> =>
  ({ ...Object.fromEntries(Object.keys(now).map((key) => [key, undefined])), ...then }) as Partial<T>;

/** Puts every document an import touched back as it was before the import. */
async function restoreDocuments(undo: DocumentUndo): Promise<void> {
  if (undo.kind === "config") {
    // a Robot edit made while the restore waits its turn is kept, and the Undo is refused.
    await restoreConfig(undo.before.config, undo.before.limits, () => !changedSince(undo).length);
    return;
  }
  if (undo.kind === "poses") {
    const library = usePoseStore.getState().poses;
    const next = { ...library };
    for (const [id, entry] of Object.entries(undo.poses)) {
      if (entry.before) next[id] = entry.before;
      else delete next[id];
    }
    // any library edit while the save runs, imported pose or not, keeps the library as it is.
    if (!await savePoses(next, () => usePoseStore.getState().poses === library)) throw new Error("Waypoints changed while the import was undone. Try again.");
    return;
  }
  const store = useProjectStore.getState();
  const paths = Object.entries(undo.paths), autos = Object.entries(undo.autos);
  // paths before the autos that use them come back first; added autos go before the added paths they use.
  store.addProjects(paths.filter(([, entry]) => entry.before && !entry.after).map(([, entry]) => entry.before!), []);
  for (const [id, entry] of paths) if (entry.before && entry.after) store.updatePath(id, whole(entry.after, entry.before));
  store.deleteProjects("autos", autos.filter(([, entry]) => !entry.before).map(([id]) => id));
  store.addProjects([], autos.filter(([, entry]) => entry.before && !entry.after).map(([, entry]) => entry.before!));
  for (const [id, entry] of autos) if (entry.before && entry.after) store.updateAuto(id, whole(entry.after, entry.before));
  store.deleteProjects("paths", paths.filter(([, entry]) => !entry.before).map(([id]) => id));
  const editor = useEditorStore.getState();
  const open = isPathOpen(editor) ? undo.paths[editor.pathId ?? ""]?.before : null;
  const shown = editor.currentProject();
  if (open && shown) editor.applyImportedProject(useProjectStore.getState().paths[open.id], shown);
  const autoEditor = useAutoEditorStore.getState();
  if (autoEditor.auto && undo.autos[autoEditor.auto.id]?.before) autoEditor.loadAuto(autoEditor.auto.id);
}

/** what Undo put back, in words: one setting's old value, or the documents' names. */
function undoneText(event: ImportEvent): string {
  if (event.changes.length === 1 && event.changes[0].before !== "") {
    return `Put ${formatQuantityText(event.changes[0].before, useSettingsStore.getState())} back for ${event.changes[0].label}.`;
  }
  return event.names.length ? `Put back ${event.names.join(", ")} as Tempo had ${event.names.length === 1 ? "it" : "them"}.` : "Put back what Tempo had.";
}

/**
 * Undoes an import and returns what happened, for the toast or card that
 * asked. Refuses when what the import changed has changed again since, so
 * no later edit is lost.
 */
export async function undoImport(id: number): Promise<string> {
  const event = undoableImport(id);
  if (!event) throw new Error("This import can't be undone any more.");
  const changed = changedSince(event.undo);
  if (changed.length) throw new Error(`${changed.join(", ")} changed after the import, so Undo would lose that change. Edit ${changed.length === 1 ? "it" : "them"} in Tempo instead.`);
  const file = readBackFile(event.source);
  // the file holds the imported edit now, whatever Live update last wrote there.
  writeAgain(file);
  await restoreDocuments(event.undo);
  markUndone(id);
  let asked = false;
  let askFor = event.resolved?.source;
  if (event.resolved) {
    const { key, tracking, after, source } = event.resolved;
    asked = await withSourceLock(async () => {
      const current = readTracking();
      // New code tracking: the project may have moved since the import, so the file is found by its path in the code folder.
      const file = !trackingInWorkspace() || key in current ? key
        : Object.keys(current).find((entry) => entry.split("\n").slice(1).join("\n") === key.split("\n").slice(1).join("\n")) ?? key;
      // anchors come and go with New code tracking; what Tempo wrote is compared without them.
      // with New code tracking on, a block read-back tracked again where it moved keeps its text, so only the text counts.
      const plain = (entry: WrittenFile | undefined) => entry && (trackingInWorkspace()
        ? { ...entry, slices: entry.slices?.map((slice) => ({ id: slice.id, text: slice.text })) } as WrittenFile : asLocal(entry));
      // a write since the import made the file Tempo's again; the next write then replaces the edit.
      const held = plain(pieceRecord(current[file], event.source === "config" ? "setup" : event.source));
      if (!same([held?.text, held?.slices, held?.block, held?.poses],
        [plain(after)?.text, plain(after)?.slices, plain(after)?.block, plain(after)?.poses])) return false;
      // New code tracking turned off since the import keeps no anchors on this computer.
      // only this piece's part of the record goes back; a block of another piece in the file keeps its own.
      const piece = event.source === "config" ? "setup" : event.source;
      const next = tracking ? withPiece(current[file], piece, trackingInWorkspace() ? tracking : asLocal(tracking)) : withoutPiece(current[file], piece);
      if (next) current[file] = next;
      else delete current[file];
      saveTracking(current);
      // read-back may have tracked the unchanged block again where the code around it moved; the file as it is now is what to ask about.
      if (trackingInWorkspace()) {
        const [root, , path] = file.split("\n");
        askFor = await readCodeFile(root, path).catch(() => source);
      }
      return true;
    });
    if (asked) askAgainFor(event.source, askFor ?? source);
  }
  // the import's report goes with it; a conflict shown again reports itself.
  if (useReadBackStore.getState().status[event.source]?.importId === id) useReadBackStore.getState().report(event.source, null);
  await checkReadBack([event.source]);
  const live = liveOn(useCodeSyncStore.getState(), file);
  const text = [undoneText(event), asked ? `${event.file} keeps its edit until you pick a version.`
    : live ? `Live update writes Tempo's version to ${event.file} and keeps a backup.`
      : `Write ${event.file} to put Tempo's version back; the write keeps a backup.`].join(" ");
  logActivity({ tone: "info", icon: "undo", title: `Undid the import from ${event.file}`, detail: text, actions: [] });
  return text;
}
