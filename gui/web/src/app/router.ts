import { readPreference, writePreference } from "../workspace/preferences";
import { useEditorStore, type Screen } from "../features/paths/pathEditorStore";
import { useBindingEditorStore } from "../features/bindings/bindingEditorStore";
import { runLeaveGuards } from "./leaveGuard";
import { useRecentDocuments } from "./recentDocuments";
import { useAppUiStore } from "./appUiStore";

const KEY = "tempo-screen";

/**
 * The screen this window had open, or Home. The screen is kept for the window's own session, so a
 * reload returns to it and a newly opened app or tab starts on Home.
 */
export function loadScreen(): Screen {
  try {
    const raw = readPreference(KEY, true);
    if (raw) {
      const saved: unknown = JSON.parse(raw);
      if (saved && typeof saved === "object" && "view" in saved) {
        const id = "id" in saved ? saved.id : undefined;
        switch (saved.view) {
          case "home": case "robot": case "poses":
            return { view: saved.view };
          case "path": {
            if (typeof id === "string" && id) return { view: "path", id };
            break;
          }
          // a reload starts the auto afresh: its selection and history went with the page.
          case "auto":
            if (typeof id === "string" && id) return { view: "auto", id };
            break;
          case "packs": case "commands": case "sensors": case "extensions": case "code":
            if (id === undefined || typeof id === "string") {
              return { view: saved.view, ...(id ? { id } : {}) };
            }
            break;
        }
      }
    }
  } catch { /* corrupt; fall through */ }
  return { view: "home" };
}

export function persistScreen(s: Screen): void {
  const json = JSON.stringify(s);
  try { writePreference(KEY, json, true); } catch { /* private mode */ }
}

/**
 * Opens a screen. The open screen's leave guards run first (leaveGuard.ts) and
 * can keep it open, in which case nothing changes and the result is false.
 * `leave: false` skips them, for a screen closing because its document is gone.
 */
export function navigate(s: Screen, { leave = true }: { leave?: boolean } = {}): boolean {
  if (leave && !runLeaveGuards()) return false;
  useBindingEditorStore.getState().finish();
  useAppUiStore.getState().setQuickSwitch(false);
  if (s.view === "path") useRecentDocuments.getState().opened("path", s.id);
  else if (s.view === "auto") useRecentDocuments.getState().opened("auto", s.id);
  else if (s.view === "packs" && s.id) useRecentDocuments.getState().opened("pack", s.id);
  useEditorStore.getState().setScreen(s);
  persistScreen(s);
  return true;
}

export function openCommands(id?: string): void {
  navigate({ view: "commands", ...(id ? { id } : {}) });
}

export function openSensors(id?: string): void {
  navigate({ view: "sensors", ...(id ? { id } : {}) });
}

export function openExtensions(id?: string): void {
  navigate({ view: "extensions", ...(id ? { id } : {}) });
}
