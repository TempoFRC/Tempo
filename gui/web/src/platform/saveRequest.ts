// The page side of the desktop shell's save requests (desktop/src/close.rs).
// Before the shell closes the window or restarts into an update it sends
// SAVE_EVENT with a request id. The page then writes what it still holds:
// the editors and the Code view save their pending edits on `pagehide`.
// `finish_save` with the id tells the shell the queues have drained.
import { withSourceLock } from "../features/sync/codeSync";
import { enqueueBindingsPersistence } from "../features/bindings/bindingsStore";
import { settleWorkspaceWrites } from "../workspace/persist";
import { invoke } from "./tauriBridge";

/** the shell's event asking the page to save; its payload is the request's id. */
export const SAVE_EVENT = "tempo://save-requested";

type TauriGlobal = {
  event?: { listen?: <T>(event: string, handler: (e: { payload: T }) => void) => Promise<() => void> };
};

/** Run the page's `pagehide` savers and wait for the queued file writes. */
export async function savePending(): Promise<void> {
  window.dispatchEvent(new Event("pagehide"));
  // A source write can still save its tracking record, and an import can
  // queue another file between writes. Drain the queues from outside in.
  await withSourceLock(() => enqueueBindingsPersistence(settleWorkspaceWrites));
}

/** Answer the shell's save requests. Does nothing outside the desktop app. Returns a teardown. */
export async function watchSaveRequests(): Promise<() => void> {
  const listen = (window as unknown as { __TAURI__?: TauriGlobal }).__TAURI__?.event?.listen;
  if (!listen) return () => {};
  return listen<number>(SAVE_EVENT, (event) => {
    void savePending().finally(() => invoke<void>("finish_save", { id: event.payload }))
      .catch((error) => console.warn("Could not answer the save request:", error));
  });
}
