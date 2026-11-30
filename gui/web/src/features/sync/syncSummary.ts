import { LIVE_FILES, type useCodeSyncStore } from "./syncStore";

type SyncState = Pick<ReturnType<typeof useCodeSyncStore.getState>, "status" | "live" | "pending">;

/**
 * What the footer's sync link says, counted per file Live update writes.
 * `needs` counts files whose update is blocked or paused because the robot
 * folder, language or destinations changed; `waiting` counts files with a
 * change Live update writes in a moment, or is writing now.
 */
export interface SyncSummary { needs: number; waiting: number }

export function selectSyncSummary(state: SyncState): SyncSummary {
  let needs = 0, waiting = 0;
  for (const id of LIVE_FILES) {
    const status = state.status[id];
    if (status?.state === "blocked" || state.live[id]?.paused === "scope") needs++;
    else if (state.pending[id] !== undefined || status?.state === "pending") waiting++;
  }
  return { needs, waiting };
}

/** the link's text, or null when nothing needs attention or waits to be written. */
export function syncSummaryText({ needs, waiting }: SyncSummary): string | null {
  if (needs > 0) return `${needs} file${needs === 1 ? " needs" : "s need"} you`;
  if (waiting > 0) return `${waiting} change${waiting === 1 ? "" : "s"} waiting`;
  return null;
}
