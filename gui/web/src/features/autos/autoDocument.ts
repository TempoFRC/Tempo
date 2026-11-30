// the auto open in the auto editor as an editor document: its history and
// the keys that edit it.
import type { EditorDocument } from "../../app/editorDocuments";
import { isTyping } from "../../app/typingTarget";
import { DRAFT_HOLD } from "../../code/useCodeBuffer";
import { useAutoEditorStore } from "./autoEditorStore";
import { commandIn } from "../keybinds/keybindStore";

/**
 * Delete removes the selected step only when focus is on the page, on the
 * selected step's node in the step graph, or on the auto's field itself. Every other focused
 * control keeps the key: the step's settings, a row's buttons, the step
 * menu, another node and the field's view controls among them.
 */
export function deletesStep(target: EventTarget | null, selectedId: string): boolean {
  if (!(target instanceof HTMLElement) || target === document.body) return true;
  if (target.matches("[data-step-graph] [data-step-id]")) return target.dataset.stepId === selectedId;
  return target.closest('[data-testid="auto-canvas"]') != null
    && target.closest('button, input, select, textarea, [role="combobox"], [role="radio"]') == null;
}

/** the Autos command a key press runs, or null when it runs none or runs Undo or Redo. */
export function autoCommand(e: KeyboardEvent): "autos.deselect" | "autos.delete" | null {
  const command = commandIn(e, "autos");
  return command === "autos.deselect" || command === "autos.delete" ? command : null;
}

/**
 * Deselect closes the open waypoint command, else hands focus from the
 * panel back to the step's graph node, else deselects; Delete step removes the
 * selected step unless the code is blocked. Never while typing: in a text
 * field, or with a menu open. A number field lets go of focus when Escape
 * cancels its edit, and focus goes back up a level: to the open command's
 * entry, else to the step's graph node.
 */
function autoKey(e: KeyboardEvent): void {
  const el = e.target as HTMLElement | null;
  const typing = isTyping(el);
  const st = useAutoEditorStore.getState();
  const command = autoCommand(e);
  const inInspector = el?.closest?.("[data-step-panel]") != null;
  const released = typing && command === "autos.deselect" && inInspector
    && (document.activeElement == null || document.activeElement === document.body);
  if (typing && !released) return;
  const focusOn = (target: HTMLElement | null | undefined) => {
    target?.focus();
    return target != null && document.activeElement === target;
  };
  // each of these keeps the Escape from also closing the inspector's drawer on a narrow screen.
  if (command === "autos.deselect" && st.selectedRunCommandId) {
    if (!released) { e.preventDefault(); st.selectRunCommand(null); return; }
    if (el?.closest("[data-run-editor]")
      && focusOn(document.querySelector<HTMLElement>(`[data-run-entry="${st.selectedRunCommandId}"]`))) { e.preventDefault(); return; }
  }
  if (command === "autos.deselect") {
    if (st.selectedNodeId && inInspector) {
      const row = [...document.querySelectorAll<HTMLElement>("[data-step-graph] [data-step-id]")]
        .find((candidate) => candidate.dataset.stepId === st.selectedNodeId);
      if (focusOn(row)) { e.preventDefault(); return; }
    }
    // a narrow screen's drawer closes with the selection, and focus stays where it is.
    if (!released && st.selectedNodeId) { e.preventDefault(); st.selectNode(null); }
    return;
  }
  if (typing) return;
  if (!st.codeBlocked && command === "autos.delete" && st.selectedNodeId && deletesStep(e.target, st.selectedNodeId)) {
    e.preventDefault(); st.removeNodeAt(st.selectedNodeId);
  }
}

/** undo and redo do nothing while the code is blocked, and the header says why while it does not parse. */
export const AUTO_DOCUMENT: EditorDocument = {
  undo: () => useAutoEditorStore.getState().undo(),
  redo: () => useAutoEditorStore.getState().redo(),
  history: () => {
    const s = useAutoEditorStore.getState();
    return { canUndo: s.past.length > 0, canRedo: s.future.length > 0, hold: s.codeInvalid ? DRAFT_HOLD : undefined };
  },
  subscribe: (listener) => useAutoEditorStore.subscribe(listener),
  onKey: autoKey,
};
