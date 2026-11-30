import { desktopHost, invoke } from "../../platform/tauriBridge";
import { practiceRealm } from "../../workspace/activity";
import { useSettingsStore } from "../settings/settingsStore";

/** A newer release, as the shell's check_update reports it (desktop/src/updater.rs). */
export interface AvailableUpdate {
  version: string;
  /** false for a copy the updater cannot replace, such as the portable exe or the .deb. */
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

/** Download, install and restart. Resolves false when it failed, after logging why. */
export function installUpdate(): Promise<boolean> {
  return invoke<void>("install_update").then(
    () => true,
    (error) => { console.warn("Update failed:", error); return false; },
  );
}

/** Forget the startup check, for tests. */
export function resetUpdateCheck(): void {
  pending = null;
}
