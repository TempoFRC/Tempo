// the controls floating on the auto's field: the tool bar at the top (Undo,
// Redo, Mirror auto) and, while a drive's path is edited in place, the status
// at the top left that names the path and ends the editing.
import { useId } from "react";
import { DOCUMENT_ATTRIBUTE, useHeaderHistory } from "../../app/editorDocuments";
import { Icon } from "../../components/Icon";
import { Button } from "../../components/Button";
import { useKeybindStore, withKey } from "../keybinds/keybindStore";
import { useAutoEditorStore } from "./autoEditorStore";
import { AUTO_DOCUMENT } from "./autoDocument";
import { hasDriveStep, useFlip } from "./useFlip";
import "../../canvas/view/fieldFloat.css";
import "./autoField.css";

export function AutoToolbar() {
  const root = useAutoEditorStore((s) => s.auto?.root);
  const codeInvalid = useAutoEditorStore((s) => s.codeInvalid);
  const overrides = useKeybindStore((s) => s.overrides);
  const history = useHeaderHistory(AUTO_DOCUMENT);
  const { flip, modal } = useFlip();
  const holdId = useId();
  return (
    // a press here leaves the document last pressed in active, so Undo and Redo reach the path while it is edited in place.
    <div className="field-float auto-toolbar" role="toolbar" aria-label="Auto tools" {...{ [DOCUMENT_ATTRIBUTE]: "none" }}>
      <button type="button" className="field-float__button" aria-label="undo" title={history.historyHold?.undo ?? withKey("Undo", "undo", overrides)}
        aria-describedby={history.historyHold ? `${holdId}-undo` : undefined}
        disabled={!history.canUndo || history.historyHold != null} onClick={history.onUndo}><Icon name="undo" /></button>
      <button type="button" className="field-float__button" aria-label="redo" title={history.historyHold?.redo ?? withKey("Redo", "redo", overrides)}
        aria-describedby={history.historyHold ? `${holdId}-redo` : undefined}
        disabled={!history.canRedo || history.historyHold != null} onClick={history.onRedo}><Icon name="redo" /></button>
      <span className="field-float__separator" aria-hidden="true" />
      <button type="button" className="field-float__button" aria-label="Mirror auto" title="Mirror auto"
        disabled={codeInvalid || !root || !hasDriveStep(root)} onClick={() => flip(null)}><Icon name="mirror-field" /></button>
      {history.historyHold && <>
        <span id={`${holdId}-undo`} hidden>{history.historyHold.undo}</span>
        <span id={`${holdId}-redo`} hidden>{history.historyHold.redo}</span>
      </>}
      {modal}
    </div>
  );
}

/** "Editing <path>", with the rest of the auto dimmed, and Done. */
export function EditingStatus({ name, onDone }: { name: string; onDone: () => void }) {
  return (
    <div className="field-float auto-editing" role="status" data-testid="editing-status">
      <span className="auto-editing__text">Editing <strong>{name}</strong></span>
      <span className="auto-editing__muted">rest of the auto dimmed</span>
      <Button size="sm" variant="primary" title="Done (Esc)" data-tutorial="path-done" onClick={onDone}>Done</Button>
    </div>
  );
}
