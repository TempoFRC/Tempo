import React from "react";
import { Button } from "../Button";
import { IconButton } from "../IconButton";
import { Menu, type MenuItem } from "../navigation/Menu";
import { EditorToolbar } from "./EditorToolbar";
import { Icon } from "../Icon";
import "./editorHeader.css";
import { useKeybindStore, withKey } from "../../features/keybinds/keybindStore";
import { DocSwitch } from "../../app/QuickSwitch";
import { usePracticeStage } from "../../app/shellMain";
import type { DocumentKind } from "../../app/recentDocuments";

/**
 * a screen's header row: its title, history and actions. On a document
 * screen (`document`) the title is the document name that opens the quick
 * switch, and a double click renames it.
 */
export function EditorHeader({
  document, title, kind, dirty, onSave, onRename, renameDisabled, nameMaxLength,
  onUndo, onRedo, canUndo, canRedo, historyHold,
  actions, toolbar, menuItems, onHelp, issues, status,
}: {
  /** the open path, auto or game pack, which the title switches. */
  document?: { kind: DocumentKind; id?: string | null };
  title: React.ReactNode;
  kind?: string;
  onRename?: (name: string) => void;
  renameDisabled?: boolean;
  /** the longest name the rename field accepts. */
  nameMaxLength?: number;
  dirty?: boolean;
  onSave?: () => void;
  onUndo?: () => void;
  onRedo?: () => void;
  canUndo?: boolean;
  canRedo?: boolean;
  /** why undo and redo are unavailable. While set, both are disabled and each
   *  gives its reason as its title and accessible description. */
  historyHold?: { undo: string; redo: string };
  actions?: React.ReactNode;
  /** edits to the whole document, such as its mirror, in their own group of the toolbar inside an editor. */
  toolbar?: React.ReactNode;
  menuItems?: MenuItem[];
  onHelp?: () => void;
  /** blocking issues on the document. Clicking goes to the list, or where `title` says. */
  issues?: { count: number; onClick: () => void; title?: string };
  /** the save state beside the name, such as "All changes saved". */
  status?: string;
}) {
  const showHistory = onUndo != null || onRedo != null;
  const keybinds = useKeybindStore((state) => state.overrides);
  const showState = onSave != null;
  const holdId = React.useId();
  const practice = usePracticeStage();
  return (
    <>
      {/* group 1: identity */}
      <div className="editor-header__identity">
        {practice && <span className="practice-bar__label">Practice</span>}
        {document && typeof title === "string"
          ? <h1 className="editor-header__document" aria-label={title}><DocSwitch kind={document.kind} id={document.id ?? null} name={title}
            onRename={onRename} renameDisabled={renameDisabled} maxLength={nameMaxLength} /></h1>
          : <h1 className="editor-header__title" aria-label={typeof title === "string" ? title : undefined}>{typeof title === "string" && onRename
            ? <DocumentTitle key={title} name={title} kind={kind ?? "Document"} onRename={onRename} disabled={renameDisabled} maxLength={nameMaxLength} />
            : title}</h1>}
        {kind && <span className="editor-header__kind">{kind}</span>}
        {status && <span className="editor-header__status">{status}</span>}
      </div>
      <EditorToolbar edit={toolbar} />
      <div className="editor-header__actions">
      {issues != null && <span className="editor-header__issues">{issues.count > 0 && (
        <button type="button" onClick={issues.onClick} data-testid="issues-pill"
          title={issues.title ?? "Show what needs fixing"}
          style={{
            display: "inline-flex", alignItems: "center", gap: 6, height: 28, boxSizing: "border-box", padding: "0 10px 0 8px",
            borderRadius: 999, border: "1px solid color-mix(in srgb, var(--state-danger) 45%, transparent)",
            background: "color-mix(in srgb, var(--state-danger) 12%, transparent)", color: "var(--state-danger)",
            font: `var(--fw-medium) var(--fs-small)/1 var(--font-ui)`, cursor: "pointer",
          }}>
          <Icon name="warning" />
          {issues.count} {issues.count === 1 ? "issue" : "issues"}
        </button>
      )}</span>}

      {/* group 2: history + save state */}
      {(showHistory || showState) && (
        <>
          {showHistory && (
            <div className="editor-header__history">
              <IconButton variant="ghost" size="sm" aria-label="undo" title={historyHold?.undo ?? withKey("Undo", "undo", keybinds)}
                aria-describedby={historyHold ? `${holdId}-undo` : undefined} disabled={!canUndo || historyHold != null} onClick={onUndo}><Icon name="undo" /></IconButton>
              <IconButton variant="ghost" size="sm" aria-label="redo" title={historyHold?.redo ?? withKey("Redo", "redo", keybinds)}
                aria-describedby={historyHold ? `${holdId}-redo` : undefined} disabled={!canRedo || historyHold != null} onClick={onRedo}><Icon name="redo" /></IconButton>
              {historyHold && <>
                <span id={`${holdId}-undo`} hidden>{historyHold.undo}</span>
                <span id={`${holdId}-redo`} hidden>{historyHold.redo}</span>
              </>}
            </div>
          )}
          {showState && (
            <Button size="sm" variant={dirty ? "primary" : "ghost"} disabled={!dirty}
              title={dirty ? "Save (unsaved changes)" : "All changes saved"} onClick={onSave}>
              {dirty ? "Save" : "Saved"}
            </Button>
          )}
          <Divider />
        </>
      )}

      {/* group 3: actions */}
      {actions}
      {onHelp && <IconButton variant="ghost" aria-label="keyboard shortcuts" title="Shortcuts & gestures" onClick={onHelp}><Icon name="keyboard" /></IconButton>}
      {menuItems && menuItems.length > 0 && <Menu items={menuItems} />}
      </div>
    </>
  );
}

function DocumentTitle({ name, kind, onRename, disabled, maxLength }: {
  name: string; kind: string; onRename: (name: string) => void; disabled?: boolean; maxLength?: number;
}) {
  const [editing, setEditing] = React.useState(false);
  const [draft, setDraft] = React.useState(name);
  const input = React.useRef<HTMLInputElement>(null);
  const finished = React.useRef(false);
  React.useEffect(() => { if (editing) { input.current?.focus(); input.current?.select(); } }, [editing]);
  const finish = (save: boolean) => {
    if (finished.current) return;
    finished.current = true;
    setEditing(false);
    const next = draft.trim();
    if (save && !disabled && next && next !== name) onRename(next);
  };
  return editing ? <input ref={input} className="editor-header__name-input" aria-label={`${kind} name`}
    maxLength={maxLength} value={draft} size={Math.max(10, Math.min(40, draft.length + 1))}
    onChange={(event) => setDraft(event.target.value)} onBlur={() => finish(true)}
    onKeyDown={(event) => {
      if (event.key === "Enter" || event.key === "Escape") {
        event.preventDefault(); event.stopPropagation(); finish(event.key === "Enter");
      }
    }} />
    : <button className="editor-header__name-button" type="button" disabled={disabled}
      aria-label={`Rename ${kind.toLowerCase()}`} title="Rename"
      onClick={() => { finished.current = false; setDraft(name); setEditing(true); }}>{name}</button>;
}

function Divider() {
  return <span aria-hidden="true" style={{ width: 1, alignSelf: "stretch", margin: "2px 2px", background: "var(--border-subtle)" }} />;
}
