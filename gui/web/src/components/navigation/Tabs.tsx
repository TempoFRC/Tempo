import { usePracticeControl } from "../../tutorial/controlState";
import React from "react";
import type { Option } from "../form/SegmentedControl";

interface Props {
  tabs: (string | Option)[]; value: string; onChange?: (v: string) => void; fill?: boolean; style?: React.CSSProperties;
  /** names the tab list for screen readers. */
  ariaLabel?: string;
  /** with a base, each tab carries `tabId(base, value)` and controls the element with `tabPanelId(base, value)`. */
  idBase?: string;
}

export const tabId = (base: string, value: string) => `${base}-tab-${value}`;
export const tabPanelId = (base: string, value: string) => `${base}-panel-${value}`;

/** The selected tab is the only tab stop. Arrow keys move focus and selection
 *  together, following the keyboard pattern for the tab role. */
export function Tabs({ tabs, value, onChange, fill = true, style = {}, ariaLabel, idBase }: Props) {
  const values = tabs.map((t) => typeof t === "string" ? t : t.value);
  const walk = (event: React.KeyboardEvent<HTMLDivElement>) => {
    const keys = ["ArrowRight", "ArrowLeft", "Home", "End"];
    if (!keys.includes(event.key) || values.length === 0) return;
    event.preventDefault();
    const at = Math.max(0, values.indexOf(value));
    const next = event.key === "Home" ? 0 : event.key === "End" ? values.length - 1
      : event.key === "ArrowRight" ? (at + 1) % values.length
      : (at === 0 ? values.length : at) - 1;
    onChange?.(values[next]);
    (event.currentTarget.querySelectorAll<HTMLButtonElement>("[role='tab']")[next])?.focus();
  };
  return (
    <div role="tablist" aria-label={ariaLabel} onKeyDown={walk} style={{ display: "flex", flexWrap: "nowrap", minWidth: 0, flexShrink: 0, overflowX: "auto",
      borderBottom: "1px solid var(--tempo-line)", ...style }}>
      {tabs.map((t) => {
        const val = typeof t === "string" ? t : t.value;
        const label = typeof t === "string" ? t : t.label;
        const ids = idBase ? { id: tabId(idBase, val), controls: tabPanelId(idBase, val) } : undefined;
        return <Tab key={val} value={val} on={val === value} fill={fill} ids={ids} onClick={() => onChange && onChange(val)}>{label}</Tab>;
      })}
    </div>
  );
}

function Tab({ value, on, fill, ids, onClick, children }: {
  value: string; on: boolean; fill: boolean; ids?: { id: string; controls: string }; onClick: () => void; children: React.ReactNode;
}) {
  const [hover, setHover] = React.useState(false);
  const practice = usePracticeControl<HTMLButtonElement>({ active: on });
  return (
    <button ref={practice} type="button" role="tab" data-value={value} aria-selected={on} tabIndex={on ? 0 : -1} onClick={onClick}
      id={ids?.id} aria-controls={ids?.controls}
      onMouseEnter={() => setHover(true)} onMouseLeave={() => setHover(false)}
      style={{
        flex: fill ? "1 0 70px" : "0 0 auto", minWidth: 0, border: 0, borderRadius: 0,
        background: !on && hover ? "var(--tempo-panel-2)" : "transparent",
        color: on ? "var(--tempo-accent)" : hover ? "var(--tempo-ink)" : "var(--tempo-muted)",
        padding: "9px 8px", fontSize: "var(--fs-small)", letterSpacing: 0,
        whiteSpace: "nowrap", overflow: "hidden", textOverflow: "ellipsis",
        cursor: "pointer", borderBottom: `2px solid ${on ? "var(--tempo-accent)" : "transparent"}`,
        transition: "var(--transition-control)",
      }}>
      {children}
    </button>
  );
}
