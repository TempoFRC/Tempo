import { usePracticeControl } from "../../tutorial/controlState";
import React from "react";
import { InfoHint } from "../InfoHint";
import "./disclosure.css";
import { Icon } from "../Icon";

/** collapsing a section preserves unfinished field edits and local control state. */
export function Disclosure({
  title, children, defaultOpen = false, open: controlledOpen, onToggle,
  marked = false, summary, hint, right, testid, triggerRef, panelId,
}: {
  title: React.ReactNode;
  children: React.ReactNode;
  defaultOpen?: boolean;
  open?: boolean;
  onToggle?: (open: boolean) => void;
  marked?: boolean;
  summary?: string;
  hint?: string;
  right?: React.ReactNode;
  testid?: string;
  triggerRef?: React.RefObject<HTMLButtonElement>;
  /** an external pane owns the expanded content when present. */
  panelId?: string;
}) {
  const [uncontrolled, setUncontrolled] = React.useState(defaultOpen);
  const bodyId = React.useId();
  const open = controlledOpen ?? uncontrolled;
  const practice = usePracticeControl<HTMLButtonElement>({ open }, triggerRef);
  const toggle = () => {
    const next = !open;
    if (controlledOpen == null) setUncontrolled(next);
    onToggle?.(next);
  };

  return (
    <section data-testid={testid} className="disclosure">
      <div className="disclosure__header">
        <button
          ref={practice} type="button" onClick={toggle} aria-expanded={open} aria-controls={panelId ?? bodyId}
          className="disclosure__trigger"
        >
          <Icon name="caret-right" size={11} className="disclosure__chevron" />
          <span className="disclosure__title">{title}</span>
          {summary != null
            ? <span className="disclosure__summary" data-active={marked || undefined}>{summary}</span>
            : marked && <span aria-hidden="true" title="customized" className="disclosure__marker" />}
        </button>
        {hint && <InfoHint text={hint} />}
        {right}
      </div>
      <div id={bodyId} className="disclosure__body" hidden={!open || panelId != null}>
        {children}
      </div>
    </section>
  );
}
