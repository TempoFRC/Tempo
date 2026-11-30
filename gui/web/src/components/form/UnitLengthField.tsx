import { usePracticeControl } from "../../tutorial/controlState";
import React from "react";
import { formatLengthValue, parseLengthInput, preserveDisplayedValue, type LengthUnit } from "../../units/measurements";

interface UnitLengthFieldProps {
  label?: React.ReactNode;
  inlineLabel?: boolean;
  compact?: boolean;
  /** the stored value, always meters. */
  valueM: number;
  /** called with meters when the user commits a valid length (blur or Enter). */
  onChangeM: (meters: number) => void;
  /** Bare typed numbers use the selected length unit. */
  unit: LengthUnit;
  ariaLabel?: string;
  /** optional clamp floor, in meters (e.g. 0 for radii). */
  minM?: number;
  /** marks the stored value as one the path cannot use: aria-invalid and the error border. */
  invalid?: boolean;
  /** the id of the text that says what is wrong, read as the field's description. */
  describedBy?: string;
  style?: React.CSSProperties;
}

/**
 * A length input for drawing-driven editing: displays in the active unit,
 * accepts bare numbers in that unit or explicitly suffixed input
 * ("62.5 in", "1.5875 m", "3 ft"), and stores meters. Invalid input reverts
 * on commit; Escape cancels the edit.
 */
export function UnitLengthField({ label, inlineLabel = false, compact = false, valueM, onChangeM, unit, ariaLabel, minM, invalid = false, describedBy, style }: UnitLengthFieldProps) {
  const inputId = React.useId();
  const [draft, setDraft] = React.useState<string | null>(null); // null = showing the stored value
  const [focus, setFocus] = React.useState(false);
  const canceled = React.useRef(false); // Escape pressed: the pending blur must not commit
  const shown = draft ?? formatLengthValue(valueM, unit);
  React.useEffect(() => { setDraft(null); }, [unit]);

  const commit = () => {
    if (canceled.current) { canceled.current = false; setDraft(null); return; }
    if (draft !== null) {
      const meters = parseLengthInput(draft, unit);
      if (meters !== null) {
        const next = preserveDisplayedValue(meters, valueM, "m", { units: unit, angularUnit: "rad" });
        if (next !== valueM) onChangeM(minM !== undefined ? Math.max(minM, next) : next);
      }
    }
    setDraft(null);
  };

  const practice = usePracticeControl<HTMLInputElement>({ value: valueM, quantity: { value: valueM, unit: "m" }, draft, commit,
    matches: (text) => { const parsed = parseLengthInput(text, unit); return parsed !== null && preserveDisplayedValue(parsed, valueM, "m", { units: unit, angularUnit: "rad" }) === valueM; } });
  return (
    <div style={{ margin: "7px 0", ...(inlineLabel ? { display: "grid", gridTemplateColumns: "auto minmax(0, 1fr)", alignItems: "center", gap: compact ? 4 : 6 } : {}), ...style }}>
      {label && <label htmlFor={inputId} style={{ display: "block", fontSize: "var(--fs-small)", color: "var(--tempo-muted)", marginBottom: inlineLabel ? 0 : 4 }}>{label}</label>}
      <div style={{
        display: "flex", alignItems: "center", boxSizing: "border-box", background: "var(--tempo-panel-2)",
        // focus keeps the accent border, which is the field's focus indicator.
        border: `1px solid ${focus ? "var(--tempo-accent)" : invalid ? "var(--tempo-red)" : "var(--tempo-line)"}`,
        borderRadius: "var(--radius-sm)", transition: "var(--transition-control)",
      }}>
        <input ref={practice}
          id={inputId} type="text" inputMode="decimal" value={shown} aria-label={ariaLabel ?? (typeof label === "string" ? label : undefined)}
          aria-invalid={invalid || undefined} aria-describedby={describedBy}
          onChange={(e) => setDraft(e.target.value)}
          onFocus={(e) => { setFocus(true); e.target.select(); }}
          onBlur={() => { setFocus(false); commit(); }}
          onKeyDown={(e) => {
            if (e.key === "Enter") (e.target as HTMLInputElement).blur();
            else if (e.key === "Escape") { canceled.current = true; setDraft(null); (e.target as HTMLInputElement).blur(); }
          }}
          style={{
            flex: 1, minWidth: 0, background: "transparent", border: "none", outline: "none",
            color: "var(--tempo-ink)", padding: compact ? "5px 4px" : "5px 7px",
            font: `${compact ? "var(--fs-small)" : "var(--fs-base)"}/1 var(--font-mono)`, textAlign: "right",
          }}
        />
        <span aria-hidden style={{ color: "var(--tempo-muted)", fontSize: "var(--fs-micro)", padding: "0 7px 0 2px", userSelect: "none" }}>{unit}</span>
      </div>
    </div>
  );
}
