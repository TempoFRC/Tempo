import { savePending } from "../../platform/saveRequest";
import { desktopHost, invoke } from "../../platform/tauriBridge";
import { practiceRealm } from "../../workspace/activity";
import { useSettingsStore } from "../settings/settingsStore";

/** A newer release, as the shell's check_update reports it (desktop/src/updater.rs). */
export interface AvailableUpdate {
  version: string;
  /** false for a copy the updater cannot replace, such as the portable exe, the .deb or a macOS app run from its disk image. */
  installs: boolean;
}

/** Where a copy that cannot update itself sends its user. Allowed by desktop/src/external_link.rs. */
export const RELEASES_URL = "https://github.com/TempoFRC/Tempo/releases/latest";

let pending: Promise<AvailableUpdate | null> | null = null;

/** The desktop editor checks; the browser build, a practice frame and a user who turned it off do not. */
export function updateCheckWanted(): boolean {
  return desktopHost() && !practiceRealm() && useSettingsStore.getState().checkUpdates;
}

/** The startup check, run once per launch. A failure resolves to null and is only logged. */
export function checkForUpdate(): Promise<AvailableUpdate | null> {
  pending ??= invoke<AvailableUpdate | null>("check_update").then(
    (update) => update && typeof update.version === "string" ? update : null,
    (error) => { console.info("Update check failed:", error); return null; },
  );
  return pending;
}

/**
 * Download, install and restart. The page first writes what it holds: the install ends the
 * app, and the shell asks for another save before it does (desktop/src/updater.rs).
 * Resolves to the reason when it failed, and to null otherwise.
 */
export async function installUpdate(): Promise<string | null> {
  const saved = await settleWithin(savePending(), SAVE_WAIT_MS);
  if (saved !== null) return saved;
  return invoke<void>("install_update").then(
    () => null,
    (error) => { console.warn("Update failed:", error); return error instanceof Error ? error.message : String(error); },
  );
}

/** How long the update button waits for pending saves before it gives up. */
export const SAVE_WAIT_MS = 5000;

/** The reason shown when pending saves outlast SAVE_WAIT_MS. */
export const STILL_SAVING = "Tempo is still saving your work. Try the update again in a moment.";

/** Null when `work` resolves within `ms`; otherwise STILL_SAVING, or the reason it failed. */
function settleWithin(work: Promise<unknown>, ms: number): Promise<string | null> {
  return new Promise((resolve) => {
    const timer = setTimeout(() => resolve(STILL_SAVING), ms);
    work.then(
      () => { clearTimeout(timer); resolve(null); },
      (error) => {
        clearTimeout(timer);
        console.warn("Saving before the update failed:", error);
        resolve(`Tempo could not save your work first: ${error instanceof Error ? error.message : String(error)}`);
      },
    );
  });
}

/** Forget the startup check, for tests. */
export function resetUpdateCheck(): void {
  pending = null;
}
