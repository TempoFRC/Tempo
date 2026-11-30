// The setup file's Read edits back switch.
import { useCodeSyncStore, type FileSync, type SyncFileId } from "../sync/syncStore";
import { useReadBackStore } from "./readBack";

const entryOf = (id: SyncFileId): FileSync => useCodeSyncStore.getState().live[id] ?? { enabled: false, scope: "" };

/**
 * Read edits back for the robot config. Off: edits made to the config in its
 * file are not imported, and Tempo's version replaces them on the next
 * write, keeping a backup.
 */
export function setReadEditsBack(id: SyncFileId, on: boolean): void {
  const { readBack: _readBack, ...entry } = entryOf(id);
  useCodeSyncStore.getState().put(id, on ? entry : { ...entry, readBack: false });
  if (!on && useReadBackStore.getState().status.config) useReadBackStore.getState().report("config", null);
}
