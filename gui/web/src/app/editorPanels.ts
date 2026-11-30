// Sidebar toggles follow their panel's inner edge and reopen it when hidden.
// Columns remember visibility per page; drawers open over the field.
import { createContext, useContext, useEffect, useState } from "react";
import { commandIn } from "../features/keybinds/keybindStore";

export interface EditorPanels {
  /** what the list is a list of, as the toggle names it: "Steps", "Waypoints". */
  listLabel: string;
  outlineShown: boolean;
  inspectorShown: boolean;
  toggleOutline: () => void;
  toggleInspector: () => void;
  /** something is selected while the properties panel is hidden. */
  selectionHidden: boolean;
  outlineId: string;
  inspectorId: string;
}

export const EditorPanelsContext = createContext<EditorPanels | null>(null);

export function useEditorPanels(): EditorPanels | null {
  return useContext(EditorPanelsContext);
}

/**
 * the sidebar a key press toggles on a `scope` page: the list or the
 * properties. Their defaults are Ctrl+B (Cmd+B on a Mac) and Ctrl+Alt+B, on
 * the B key's place whatever the layout types there, as editors such as VS
 * Code have them.
 */
export function panelShortcut(event: KeyboardEvent, scope: "paths" | "autos" | "waypoints" = "paths"): "outline" | "inspector" | null {
  const command = commandIn(event, scope);
  return command === "global.toggleList" ? "outline" : command === "global.toggleProperties" ? "inspector" : null;
}

/** whether the window matches `query`, following changes; false where media queries are unavailable. */
export function useMedia(query: string): boolean {
  const [matches, setMatches] = useState(() => typeof window.matchMedia === "function" && window.matchMedia(query).matches);
  useEffect(() => {
    if (typeof window.matchMedia !== "function") return;
    const media = window.matchMedia(query);
    const update = () => setMatches(media.matches);
    update();
    media.addEventListener?.("change", update);
    return () => media.removeEventListener?.("change", update);
  }, [query]);
  return matches;
}
