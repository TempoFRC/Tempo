import { usePracticeControl } from "../../tutorial/controlState";
import React, { useId } from "react";

/**
 * `hint` says what an option means or, while it is disabled, why; it shows as
 * a tooltip, a Select lists it under the label, and screen readers read it.
 */
export interface Option { value: string; label: string; disabled?: boolean; selectedColor?: string; hint?: string; }
type Opt = string | Option;

interface Props { options: Opt[]; value: string; onChange?: (v: string) => void; style?: React.CSSProperties; ariaLabel?: string; ariaDescribedBy?: string; size?: "sm" | "md"; }

// A pick-one control, exposed as a radio group: `role="tablist"` announces a set
// of panels, and several tablists on one screen read as a single set of tabs.
// As a radio group it is one tab stop, the checked option (the first enabled
// one when none is checked); the unmodified arrow keys move to the next or
// previous enabled option and check it, wrapping at the ends, and Home and End
// go to the first and last.
export function SegmentedControl({ options, value, onChange, style = {}, ariaLabel, ariaDescribedBy, size = "md" }: Props) {
  const id = useId();
  const entries = options.map((opt) => typeof opt === "string"
    ? { value: opt, label: opt, disabled: false, selectedColor: undefined, hint: undefined }
    : { ...opt, disabled: !!opt.disabled });
  const enabled = entries.filter((entry) => !entry.disabled);
  const stop = enabled.find((entry) => entry.value === value) ?? enabled[0];
  const walk = (event: React.KeyboardEvent<HTMLDivElement>) => {
    // a modified press is a shortcut, such as Ctrl+ArrowRight, and goes on to the keybind handlers.
    if (event.ctrlKey || event.metaKey || event.altKey || event.shiftKey) return;
    if (!["ArrowRight", "ArrowDown", "ArrowLeft", "ArrowUp", "Home", "End"].includes(event.key) || enabled.length === 0) return;
    const radios = [...event.currentTarget.querySelectorAll<HTMLButtonElement>('[role="radio"]')];
    const pressed = (event.target as HTMLElement).closest?.('[role="radio"]');
    const current = enabled.findIndex((entry) => radios.find((radio) => radio.dataset.value === entry.value) === pressed);
    const from = current >= 0 ? current : Math.max(0, enabled.findIndex((entry) => entry.value === value));
    const step = event.key === "ArrowRight" || event.key === "ArrowDown" ? 1 : -1;
    const next = event.key === "Home" ? 0 : event.key === "End" ? enabled.length - 1
      : (from + step + enabled.length) % enabled.length;
    event.preventDefault();
    // the press belongs to this group, so a page shortcut on the same key does not also run.
    event.stopPropagation();
    const target = enabled[next];
    radios.find((radio) => radio.dataset.value === target.value)?.focus();
    if (target.value !== value) onChange?.(target.value);
  };
  return (
    <div role="radiogroup" aria-label={ariaLabel} aria-describedby={ariaDescribedBy} onKeyDown={walk}
      style={{ display: "inline-flex", flexWrap: "wrap", gap: 2, padding: 2, boxSizing: "border-box", width: "fit-content", maxWidth: "100%",
        border: "1px solid var(--tempo-line)", borderRadius: "var(--radius-md)", ...style }}>
      {entries.map((entry) => <Seg key={entry.value} value={entry.value} on={entry.value === value} selectedColor={entry.selectedColor} size={size}
        hint={entry.hint} hintId={`${id}-${entry.value}`} disabled={entry.disabled} tabbable={entry === stop}
        onClick={() => onChange && onChange(entry.value)}>{entry.label}</Seg>)}
    </div>
  );
}

function Seg({ value, on, selectedColor, size, disabled, hint, hintId, tabbable, onClick, children }: {
  value: string; on: boolean; tabbable: boolean; selectedColor?: string; size: "sm" | "md"; disabled?: boolean; hint?: string; hintId: string; onClick: () => void; children: React.ReactNode;
}) {
  const [hover, setHover] = React.useState(false);
  const practice = usePracticeControl<HTMLButtonElement>({ active: on });
  return (<>
    <button ref={practice} type="button" role="radio" data-value={value} aria-checked={on} disabled={disabled} tabIndex={tabbable ? 0 : -1} onClick={onClick}
      title={hint} aria-describedby={hint ? hintId : undefined}
      onMouseEnter={() => setHover(true)} onMouseLeave={() => setHover(false)}
      style={{
        border: 0, borderRadius: "var(--radius-inner)", minHeight: 24, boxSizing: "border-box", padding: size === "sm" ? "2px 6px" : "2px 10px",
        fontSize: "var(--fs-small)", fontWeight: 500, cursor: disabled ? "not-allowed" : "pointer", opacity: disabled ? 0.45 : 1, minWidth: 0, overflowWrap: "anywhere",
        background: on ? selectedColor ?? "var(--tempo-panel-3)" : hover ? "var(--tempo-panel-3)" : "transparent",
        color: on || hover ? "var(--tempo-white)" : "var(--tempo-muted)", transition: "var(--transition-control)",
      }}>
      {children}
    </button>
    {hint && <span id={hintId} hidden>{hint}</span>}
  </>);
}
