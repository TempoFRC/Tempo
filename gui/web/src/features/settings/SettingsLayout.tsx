import { useId, type ReactNode, type SyntheticEvent } from "react";
import { InfoHint } from "../../components/InfoHint";
import { draftHeld, useDraftInvalid } from "../sync/draftHold";
import { DRAFT_HOLD } from "../../code/useCodeBuffer";

/**
 * A group of setting rows under a sentence-case label. `actions` sit at the
 * label's right, such as a list's Import and New. Without a title the group
 * stands alone, as the first row of a tab often does. The hint sits beside the
 * label, outside it, so the region's accessible name is the title alone.
 */
export function SettingsSection({ title, hint, actions, children }: {
  title?: string; hint?: string; actions?: ReactNode; children: ReactNode;
}) {
  const id = useId();
  const rows = <div className="app-settings-rows tempo-group">{children}</div>;
  if (!title) return <div className="app-settings-section">{rows}</div>;
  return (
    <section className="app-settings-section" aria-labelledby={id}>
      <div className="app-settings-section__head">
        <h3 id={id} className="app-settings-section__title tempo-section-label">{title}</h3>
        {hint && <InfoHint text={hint} />}
        {actions && <div className="app-settings-section__actions">{actions}</div>}
      </div>
      {rows}
    </section>
  );
}

export interface RowIds {
  /** the label's id, for controls named by `aria-labelledby`. */
  labelId: string;
  /** the id a single input takes so the visible label names it. */
  controlId: string;
}

/**
 * One setting: the label, with its "?" when it has one, on the left and the
 * control on the right. `stack` puts a wide control under the label. Narrow
 * dialogs stack every row except an `inline` one, whose control is small
 * enough to stay beside its label (settingsModal.css).
 */
export function SettingsRow({ label, hint, note, stack = false, inline = false, labelsInput = false, children }: {
  label: ReactNode;
  /** an explanation behind a "?" beside the label, outside it, so the control's name is the label alone. */
  hint?: string;
  /** a short line of secondary text under the label, such as the keys a setting answers to. */
  note?: ReactNode;
  stack?: boolean;
  inline?: boolean;
  /** the control is one input, so the label is a `<label for>` that names it. */
  labelsInput?: boolean;
  children: ReactNode | ((ids: RowIds) => ReactNode);
}) {
  const base = useId();
  const ids: RowIds = { labelId: `${base}-label`, controlId: `${base}-control` };
  return (
    <div className={`app-settings-row${stack ? " app-settings-row--stack" : ""}${inline ? " app-settings-row--inline" : ""}`}>
      <span className="app-settings-row__text">
        <span className="app-settings-row__title">
          {labelsInput
            ? <label id={ids.labelId} htmlFor={ids.controlId} className="app-settings-row__label">{label}</label>
            : <span id={ids.labelId} className="app-settings-row__label">{label}</span>}
          {hint && <InfoHint text={hint} />}
        </span>
        {note && <span className="app-settings-row__note">{note}</span>}
      </span>
      <div className="app-settings-row__control">{typeof children === "function" ? children(ids) : children}</div>
    </div>
  );
}

/**
 * Settings that change what an open Code view emits: the year, the language,
 * the robot project's connections and a workspace import would each emit the
 * code again over a draft that has not parsed. While one is held the group is
 * disabled and the tabs stay usable.
 */
export function SettingsHold({ children }: { children: ReactNode }) {
  const held = useDraftInvalid();
  const holdId = useId();
  const guard = (event: SyntheticEvent) => {
    if (!draftHeld()) return;
    event.preventDefault();
    event.stopPropagation();
  };
  return (
    <>
      {held && <p id={holdId} className="app-settings-hold">{DRAFT_HOLD.settings}</p>}
      <fieldset className="app-settings-group" aria-label="Settings" disabled={held}
        title={held ? DRAFT_HOLD.settings : undefined} aria-describedby={held ? holdId : undefined}
        onClickCapture={guard} onChangeCapture={guard} onBlurCapture={guard}
        onKeyDownCapture={(event) => { if (event.key !== "Tab" && event.key !== "Escape") guard(event); }}>
        <div className="app-settings-tab">{children}</div>
      </fieldset>
    </>
  );
}
