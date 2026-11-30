// the shared authoring layout: a header over the field column (the field, the
// controls floating on it, and the timeline under it) and the right panel with
// its Properties and Code tabs. The path, auto and Waypoints editors fill the
// same slots so they read the same way. Layout rules live in editorShell.css.
import { type ReactNode, type SyntheticEvent, memo, useCallback, useEffect, useId, useState } from "react";
import { readPreference, writePreference } from "../workspace/preferences";
import { Button } from "../components/Button";
import { IconButton } from "../components/IconButton";
import { Icon } from "../components/Icon";
import { PanelSection, PanelTabs } from "../components/panel/RightPanel";
import { DOCUMENT_ATTRIBUTE, type DocumentKind } from "./editorDocuments";
import { panelShortcut } from "./editorPanels";
import { isTyping } from "./typingTarget";
import "./editorShell.css";

/** the panel's tab: "list" is Properties, "code" is Code. */
export type EditorMode = "list" | "code";

const MODE_KEY = (screenKey: string) => `tempo-editor-mode:${screenKey}`;

/** opens the next path or auto editor of `screenKey` on its Code tab. */
export function requestCodeMode(screenKey: string): void {
  try { writePreference(MODE_KEY(screenKey), "code"); } catch { /* private mode */ }
}

/** Properties | Code, remembered per screen. Storage may be unavailable; the tab still works. */
export function useEditorMode(screenKey: string): [EditorMode, (mode: EditorMode) => void, number] {
  const [codeRequest, setCodeRequest] = useState(0);
  const [mode, setModeState] = useState<EditorMode>(() => {
    try { return readPreference(MODE_KEY(screenKey)) === "code" ? "code" : "list"; } catch { return "list"; }
  });
  const setMode = useCallback((next: EditorMode) => {
    setModeState(next);
    if (next === "code") setCodeRequest((request) => request + 1);
    try { writePreference(MODE_KEY(screenKey), next); } catch { /* private mode */ }
  }, [screenKey]);
  return [mode, setMode, codeRequest];
}

export interface EditorShellProps {
  layoutKey?: string;
  /**
   * the editor document the field and the panel edit: keys from either reach
   * it (editorDocuments.ts). The header belongs to no document.
   */
  documentKind?: DocumentKind;
  header: ReactNode;
  /** the panel's tab. The screen owns it (see useEditorMode). */
  mode: EditorMode;
  onModeChange: (mode: EditorMode) => void;
  /** each explicit request for the Code tab. */
  codeRequest?: number;
  /** problems in the code, counted on the Code tab. */
  codeBadge?: number;
  /** a code draft that does not parse holds edits made outside the Code tab. */
  codeDraft?: { blocked: boolean; invalid: boolean };
  /** what the draft hold calls the things it stops editing: "the path", "steps". */
  listLabel: string;
  /** the Properties tab. Screens that build their own panel pass this; the rest pass the list and inspector slots below. */
  properties?: ReactNode;
  /**
   * whether the code draft's hold covers all of `properties`. A screen whose
   * panel holds its own settings, and leaves what is only read open, says false.
   */
  holdProperties?: boolean;
  /** a list shown as the first section of Properties, titled `listLabel`, with `outlineTitle` as its count. */
  outline?: ReactNode;
  outlineTitle?: ReactNode;
  /** the selection's title, its actions and its deselect, above `inspector`. */
  inspectorTitle?: ReactNode;
  inspectorActions?: ReactNode;
  inspector?: ReactNode;
  onInspectorClose?: () => void;
  /** the deselect button's name; "Deselect" when absent. */
  inspectorCloseLabel?: string;
  code: ReactNode;
  canvas: ReactNode;
  /** controls that float over the field, such as its tool bar and status pill. */
  canvasOverlay?: ReactNode;
  /** the strip under the field, in the field's column: the timeline or the steps. */
  timeline?: ReactNode;
}

/**
 * a page's header, field column and panel. A page that keeps each slot's
 * element while it is unchanged re-renders only the slots that changed.
 */
export const EditorShell = memo(EditorShellView);

function EditorShellView(props: EditorShellProps) {
  const layoutKey = props.layoutKey ?? "editor";
  const region = props.documentKind ? { [DOCUMENT_ATTRIBUTE]: props.documentKind } : {};
  const [codeOpened, setCodeOpened] = useState(props.mode === "code");
  useEffect(() => { if (props.mode === "code") setCodeOpened(true); }, [props.mode]);
  // the properties key (Ctrl+Alt+B) hides and shows the panel. The list key
  // opens the quick switch (DocSwitch).
  const [panelHidden, setPanelHidden] = useState(false);
  const [listOpen, setListOpen] = useState(true);
  useEffect(() => {
    const onKey = (event: KeyboardEvent) => {
      const panel = panelShortcut(event, props.documentKind === "auto" ? "autos" : "paths");
      if (panel !== "inspector" || isTyping(event.target as HTMLElement | null)) return;
      event.preventDefault();
      setPanelHidden((hidden) => !hidden);
    };
    window.addEventListener("keydown", onKey);
    return () => window.removeEventListener("keydown", onKey);
  }, [props.documentKind]);

  const idBase = useId();
  const draftHoldId = useId();
  const guard = (event: SyntheticEvent) => {
    if (props.codeDraft?.blocked) { event.preventDefault(); event.stopPropagation(); }
  };
  // a draft that does not parse holds the screen's own properties, or its list;
  // an inspector beside a list holds its own settings and still opens entries to view.
  const hold = (children: ReactNode) => <fieldset className="editor__list-editing" aria-label={`${props.listLabel} editing`} disabled={props.codeDraft?.invalid}
    aria-describedby={props.codeDraft?.invalid ? draftHoldId : undefined}
    onClickCapture={guard} onDoubleClickCapture={guard} onChangeCapture={guard} onBlurCapture={guard} onPointerDownCapture={guard}
    onKeyDownCapture={(event) => { if (event.key !== "Tab" && event.key !== "Escape") guard(event); }}>
    {children}
  </fieldset>;
  const properties = props.properties != null ? (props.holdProperties === false ? props.properties : hold(props.properties)) : <>
    {props.outline != null && <PanelSection title={props.listLabel} sectionId="list" count={props.outlineTitle} open={listOpen} onToggle={setListOpen}>
      {hold(<div className="editor__outline" data-testid="editor-outline">{props.outline}</div>)}
    </PanelSection>}
    {(props.inspectorTitle != null || props.inspector != null) && <div className="editor__inspector" data-testid="editor-inspector">
      <div className="editor__panel-head">
        <h2 className="editor__panel-title">{props.inspectorTitle}</h2>
        {props.inspectorActions != null && <span className="editor__panel-actions">{props.inspectorActions}</span>}
        {props.onInspectorClose && <IconButton size="sm" variant="ghost" aria-label={props.inspectorCloseLabel ?? "Deselect"}
          title={`${props.inspectorCloseLabel ?? "Deselect"} (Esc)`} onClick={props.onInspectorClose}><Icon name="close" size={14} /></IconButton>}
      </div>
      <div className="editor__inspector-body">{props.inspector}</div>
    </div>}
  </>;
  const code = props.mode === "code";

  return (
    <div className="editor" data-layout={layoutKey} data-mode={props.mode} data-panel-hidden={panelHidden || undefined}>
      <header className="editor__header tempo-page-header" data-testid="editor-header">{props.header}</header>
      <div className="editor__middle">
        <div className="editor__column">
          <section className="editor__canvas" data-testid="editor-canvas" aria-label="Field" {...region}>
            {props.canvas}
            {props.canvasOverlay}
          </section>
          {props.timeline != null && <div className="editor__timeline" data-testid="editor-footer" {...region}>{props.timeline}</div>}
        </div>
        <aside className="right-panel editor__panel" aria-label="Selection" hidden={panelHidden}
          data-testid="editor-panel" {...region}>
          <PanelTabs idBase={idBase} value={props.mode} onChange={props.onModeChange}
            tabs={[{ value: "list", label: "Properties" }, { value: "code", label: "Code", badge: props.codeBadge }]} />
          <div id={`${idBase}-panel-list`} role="tabpanel" aria-labelledby={`${idBase}-tab-list`} hidden={code}
            className="editor__tabpanel">
            {props.codeDraft?.invalid && <div className="editor__draft-hold" data-testid="code-draft-hold">
              <p id={draftHoldId} role="status">Invalid code draft retained. Edit the code to repair it before changing {props.listLabel.toLowerCase()}.</p>
              <Button size="sm" onClick={() => props.onModeChange("code")}>Edit code</Button>
            </div>}
            {properties}
          </div>
          {(codeOpened || code) && <div id={`${idBase}-panel-code`} role="tabpanel" aria-labelledby={`${idBase}-tab-code`} hidden={!code}
            className="editor__tabpanel editor__tabpanel--code">
            {props.code}
          </div>}
        </aside>
      </div>
    </div>
  );
}
