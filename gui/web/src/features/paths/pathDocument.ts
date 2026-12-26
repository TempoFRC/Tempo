import { useSettingsStore } from "../settings/settingsStore";
import { nudgeAmount, nudgeTarget } from "../../units/measurements";
// the path open in the path editor as an editor document: its history and
// the keys that edit it, wherever the path is edited.
import type { EditorDocument } from "../../app/editorDocuments";
import { isTyping } from "../../app/typingTarget";
import { DRAFT_HOLD } from "../../code/useCodeBuffer";
import { selectPathItem, useEditorStore } from "./pathEditorStore";
import { deletePathItem } from "./pathItems";
import { commandIn } from "../keybinds/keybindStore";


const NUDGES: Record<string, [number, number, boolean]> = {
  "paths.nudgeLeft": [-1, 0, false], "paths.nudgeRight": [1, 0, false],
  "paths.nudgeUp": [0, 1, false], "paths.nudgeDown": [0, -1, false],
  "paths.nudgeLeftFar": [-1, 0, true], "paths.nudgeRightFar": [1, 0, true],
  "paths.nudgeUpFar": [0, 1, true], "paths.nudgeDownFar": [0, -1, true],
};

/** the exact place the last nudge aimed the anchor waypoint at (nudgeTarget). */
let lastNudge: { id: string | undefined; x: number; y: number } | null = null;

/** a move on screen, in field axes as the field is drawn, in the path's own coordinates. */
export type ScreenToPath = (dx: number, dy: number) => [number, number];
/** a field that draws the path where it is stored. */
const AS_STORED: ScreenToPath = (dx, dy) => [dx, dy];

/** the Paths command a key press runs, or null when it runs none or runs Undo or Redo. */
export function pathCommand(e: KeyboardEvent): string | null {
  const command = commandIn(e, "paths");
  return command?.startsWith("paths.") ? command : null;
}

/**
 * the Paths commands: nudge the selection, delete the selected waypoints
 * or item, pick the Select or Waypoint tool, copy and paste waypoints, and deselect. Each
 * waits while any form control or dropdown has focus: its keys change its
 * value or open its menu, and never move or delete the selection. A nudge
 * also waits for an arrow a list already used to move its focus. While the
 * code is blocked, only copy and Deselect act: the rest would emit the code
 * again over the draft. A nudge moves the selection the way its arrow points
 * on screen, which `toPath` takes into the path's coordinates.
 */
function pathKey(e: KeyboardEvent, toPath: ScreenToPath): void {
  const el = e.target as HTMLElement | null;
  // a segmented control is a radio group of buttons and the panel's tabs a
  // tab list: Delete and the arrows there belong to the choice, as they do in
  // an input or a dropdown.
  const control = isTyping(el) || el?.tagName === "INPUT" || el?.closest?.('[role="combobox"], [role="radiogroup"], [role="tablist"]') != null;
  if (control) return;
  const command = pathCommand(e);
  if (!command) return;
  const st = useEditorStore.getState();
  if (command === "paths.copy") { e.preventDefault(); st.copySelection(); return; }
  if (command === "paths.deselect") { st.selectItem(null); st.setTool("select"); return; }
  if (command === "paths.toolSelect") { e.preventDefault(); st.setTool("select"); return; }
  if (st.codeBlocked) return;
  if (command === "paths.toolWaypoint") { e.preventDefault(); st.setTool("waypoint"); return; }
  if (command === "paths.paste") { e.preventDefault(); st.pasteClipboard(); return; }
  if (command === "paths.delete") {
    if (st.selected != null || st.multi.length > 0) { e.preventDefault(); st.deleteSelection(); return; }
    const item = selectPathItem(st);
    if (item) { e.preventDefault(); deletePathItem(item); }
    return;
  }
  const nudge = NUDGES[command];
  if (nudge && !e.defaultPrevented && (st.selected != null || st.multi.length > 0)) {
    e.preventDefault();
    const [x, y, coarse] = nudge;
    const step = nudgeAmount(useSettingsStore.getState().units, coarse);
    const [dx, dy] = toPath(x * step, y * step);
    // every selected waypoint moves as the anchor does, so the selection keeps its shape.
    const anchor = st.waypoints[st.selected ?? st.multi[0]];
    if (!anchor) { st.nudgeSelection(dx, dy); return; }
    const last = lastNudge?.id === anchor.id ? lastNudge : null;
    const nx = nudgeTarget(anchor.x, dx, last?.x), ny = nudgeTarget(anchor.y, dy, last?.y);
    lastNudge = { id: anchor.id, x: nx.exact, y: ny.exact };
    st.nudgeSelection(nx.delta, ny.delta);
  }
}

/**
 * the path as an editor document on a field that shows it through `toPath`.
 * Undo and redo do nothing while the code is blocked, and the header says why
 * while it does not parse.
 */
export function pathDocument(toPath: ScreenToPath = AS_STORED): EditorDocument {
  return {
    undo: () => useEditorStore.getState().undo(),
    redo: () => useEditorStore.getState().redo(),
    history: () => {
      const s = useEditorStore.getState();
      return { canUndo: s.past.length > 0, canRedo: s.future.length > 0, hold: s.codeInvalid ? DRAFT_HOLD : undefined };
    },
    subscribe: (listener) => useEditorStore.subscribe(listener),
    onKey: (event) => pathKey(event, toPath),
  };
}

/** the path on the Paths page, whose field draws it where it is stored. */
export const PATH_DOCUMENT: EditorDocument = pathDocument();
