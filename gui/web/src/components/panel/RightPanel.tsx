import { useId, useState, type KeyboardEvent, type ReactNode } from "react";
import { Icon } from "../Icon";
import { Button } from "../Button";
import { usePracticeControl } from "../../tutorial/controlState";
import "./rightPanel.css";

/**
 * The panel on the right of a screen: one width (`--side-panel-w`) whichever
 * tab shows, full height of the middle row, scrolling on its own. Under 900px
 * it stacks under the screen's main column.
 */
export function RightPanel({ label, children }: { label: string; children: ReactNode }) {
  return <aside className="right-panel" aria-label={label}>{children}</aside>;
}

export interface PanelTab<T extends string> { value: T; label: string; badge?: number }

/**
 * Equal-width tabs at the top of the panel, such as Properties | Code. A
 * tab's badge is a count of problems. Arrow keys, Home and End move between
 * tabs and select the one they reach. `align="start"` packs the tabs at
 * the left at their own width instead.
 */
export function PanelTabs<T extends string>({ tabs, value, onChange, idBase, align = "fill" }: {
  tabs: readonly PanelTab<T>[]; value: T; onChange: (value: T) => void; idBase?: string; align?: "fill" | "start";
}) {
  const fallback = useId();
  const base = idBase ?? fallback;
  const onKey = (event: KeyboardEvent<HTMLDivElement>) => {
    // a modified arrow is a page shortcut, not a move between tabs.
    if (event.ctrlKey || event.metaKey || event.altKey) return;
    const at = tabs.findIndex((tab) => tab.value === value);
    const next = event.key === "ArrowRight" ? at + 1 : event.key === "ArrowLeft" ? at - 1
      : event.key === "Home" ? 0 : event.key === "End" ? tabs.length - 1 : null;
    if (next === null || tabs.length === 0) return;
    event.preventDefault();
    const target = tabs[(next + tabs.length) % tabs.length];
    onChange(target.value);
    document.getElementById(`${base}-tab-${target.value}`)?.focus();
  };
  return (
    <div className="right-panel__tabs" role="tablist" aria-label="Panel" data-align={align === "start" ? "start" : undefined} onKeyDown={onKey}>
      {tabs.map((tab) => <TabButton key={tab.value} tab={tab} base={base} selected={tab.value === value} onSelect={() => onChange(tab.value)} />)}
    </div>
  );
}

function TabButton<T extends string>({ tab, base, selected, onSelect }: { tab: PanelTab<T>; base: string; selected: boolean; onSelect: () => void }) {
  const ref = usePracticeControl<HTMLButtonElement>({ active: selected });
  return <button ref={ref} id={`${base}-tab-${tab.value}`} type="button" role="tab"
    aria-selected={selected} aria-controls={`${base}-panel-${tab.value}`} tabIndex={selected ? 0 : -1} data-value={tab.value}
    className="right-panel__tab" onClick={onSelect}>
    {tab.label}
    {tab.badge != null && tab.badge > 0 && <span className="right-panel__badge" aria-label={`${tab.badge} to fix`}>{tab.badge}</span>}
  </button>;
}

/** open or closed per section id, kept for the session so a section stays as it was left across selections. */
const remembered = new Map<string, boolean>();

/**
 * A collapsible section of the panel: a 40px header button with an optional
 * count at its right, then the body while open, ending in its add button.
 * `open`/`onToggle` control it from outside; otherwise it keeps its own state
 * from `defaultOpen`, remembered under `sectionId` when it has one.
 */
export function PanelSection({ title, count, defaultOpen = true, open: controlled, onToggle, sectionId, add, testid, children }: {
  title: string; count?: ReactNode; defaultOpen?: boolean; open?: boolean; onToggle?: (open: boolean) => void;
  sectionId?: string;
  /** the add button at the end of the body: its label, such as "Waypoint", and what it does. */
  add?: { label: string; onClick: () => void; disabled?: boolean; title?: string; ariaLabel?: string };
  testid?: string;
  children?: ReactNode;
}) {
  const [own, setOwn] = useState(() => sectionId != null ? remembered.get(sectionId) ?? defaultOpen : defaultOpen);
  const open = controlled ?? own;
  const id = useId();
  // lessons read whether a section is open.
  const head = usePracticeControl<HTMLButtonElement>({ active: open });
  const toggle = () => {
    setOwn(!open);
    if (sectionId != null) remembered.set(sectionId, !open);
    onToggle?.(!open);
  };
  return (
    <section className="right-panel__section" aria-labelledby={`${id}-head`} data-section={sectionId} data-testid={testid}>
      <button ref={head} id={`${id}-head`} type="button" className="right-panel__section-head" aria-expanded={open} aria-controls={`${id}-body`} onClick={toggle}>
        <Icon name="chevron-right" size={12} className="right-panel__chevron" />
        <span className="right-panel__section-title">{title}</span>
        {count != null && count !== "" && <span className="right-panel__count">{count}</span>}
      </button>
      {open && <div id={`${id}-body`} className="right-panel__section-body">
        {children}
        {add && <Button size="sm" className="right-panel__add" disabled={add.disabled} title={add.title} iconLeft={<Icon name="plus" size={14} />}
          aria-label={add.ariaLabel} onClick={add.onClick}>{add.label}</Button>}
      </div>}
    </section>
  );
}

const CARRIES = "Carries to later legs";

/** a row of a panel section: its label at the left, its control at the right. `carries` marks a setting later legs keep. */
export function PanelRow({ label, carries = false, children, row, stack = false }: {
  label: ReactNode; carries?: boolean; children?: ReactNode; row?: string; stack?: boolean;
}) {
  return <div className={`right-panel__row${stack ? " right-panel__row--stack" : ""}`} data-row={row}>
    <span className="right-panel__label">{label}{carries && <Icon name="arrow-down" size={12} label={CARRIES} title={CARRIES}
      className="right-panel__carries" />}</span>
    {children}
  </div>;
}

/** a short note under rows: muted, or in the accent for a warning. */
export function PanelNote({ children, warning = false, role }: { children: ReactNode; warning?: boolean; role?: string }) {
  return <p className={`right-panel__note${warning ? " right-panel__note--warning" : ""}`} role={role}>{children}</p>;
}
