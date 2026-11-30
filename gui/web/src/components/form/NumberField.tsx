import { usePracticeControl } from "../../tutorial/controlState";
import React from "react";
import { angleStep, formatMeasurementValue, measurementUnit, parseMeasurementInput, preserveDisplayedValue, roundCommittedValue } from "../../units/measurements";
import { useMeasurements } from "../../units/useMeasurements";

/**
 * Accepts arithmetic (`2*3`, `26/2`, `1.5+0.25`) and commits on blur.
 * Arrow keys step in detents; invalid input reverts to the committed value.
 * With `onUnset`, a blank entry or a typed `?` calls it instead of reverting.
 * With `unset`, the field shows blank (or `placeholder`) until a value is typed.
 */
export function NumberField({
  label, value, step = 0.01, onChange, onUnset, ariaLabel, si, width = 84, detent, displayPrecision, readOnly = false, unset = false, placeholder,
}: {
  label?: string;
  value: number;
  step?: number;
  onChange: (n: number) => void;
  /** the field's value has an unset state, entered as a blank or `?`. */
  onUnset?: () => void;
  ariaLabel?: string;
  /** Canonical unit of value and onChange; Settings determines the displayed unit. */
  si?: string;
  width?: number;
  /** Arrow-key increment for scalars; angles use coarse steps in the selected unit. */
  detent?: number;
  displayPrecision?: number;
  readOnly?: boolean;
  /** the value is unset: the field shows blank and `value` only seeds the arrow keys. */
  unset?: boolean;
  placeholder?: string;
}) {
  const { preferences } = useMeasurements();
  const measurement = measurementUnit(si ?? "", preferences);
  const [focus, setFocus] = React.useState(false);
  // while focused the field holds raw text so a half-typed expression survives;
  // outside focus it always shows the committed number.
  const [draft, setDraft] = React.useState<string | null>(null);
  const [bad, setBad] = React.useState(false);
  const canceled = React.useRef(false);
  const shown = (readOnly ? null : draft) ?? (unset ? "" : formatMeasurementValue(value, si ?? "", preferences, displayPrecision));
  React.useEffect(() => { if (readOnly) { setDraft(null); setBad(false); } }, [readOnly]);
  React.useEffect(() => { setDraft(null); setBad(false); }, [measurement.unit]);

  const commit = (raw: string) => {
    if (readOnly) return;
    if (onUnset && (raw.trim() === "" || raw.trim() === "?")) {
      setBad(false);
      setDraft(null);
      onUnset();
      return;
    }
    const n = parseMeasurementInput(raw, si ?? "", preferences);
    if (n === null) {
      setBad(true);
      setDraft(null); // revert: an invalid entry does not become the value
      return;
    }
    setBad(false);
    setDraft(null);
    const next = preserveDisplayedValue(n, value, si ?? "", preferences, displayPrecision);
    if (next !== value || unset) onChange(next);
  };

  const practice = usePracticeControl<HTMLInputElement>({ value, quantity: { value, unit: si ?? "" }, draft, commit: () => { if (draft !== null) commit(draft); },
    matches: (text) => { const parsed = parseMeasurementInput(text, si ?? "", preferences); return parsed !== null && preserveDisplayedValue(parsed, value, si ?? "", preferences, displayPrecision) === value; } });

  const bump = (dir: 1 | -1) => {
    if (readOnly) return;
    const inc = /^(rad|°|deg)$/.test(si ?? "") ? angleStep(preferences, detent != null)
      : measurement.scale !== 1 && /^m(\/s[²]?)?$/.test(si ?? "") ? (si === "m" ? 0.25 : 1) : detent ?? step;
    // Snap to the next multiple of the increment, including from off-grid values.
    const base = (parseMeasurementInput(shown, si ?? "", preferences) ?? value) * measurement.scale;
    const next = dir > 0
      ? Math.floor(base / inc + 1e-9) * inc + inc
      : Math.ceil(base / inc - 1e-9) * inc - inc;
    const rounded = Math.round(next * 1e6) / 1e6;
    setDraft(null);
    setBad(false);
    const canonical = roundCommittedValue(rounded / measurement.scale, si ?? "", preferences, displayPrecision);
    if (Number.isFinite(canonical)) onChange(canonical);
  };

  return (
    <span style={{ display: "inline-flex", gap: "5px", alignItems: "center", maxWidth: "100%" }}>
      <input ref={practice}
        type="text"
        inputMode="decimal"
        value={shown}
        placeholder={placeholder}
        readOnly={readOnly}
        aria-label={ariaLabel ?? label}
        title={label}
        onChange={(e) => {
          if (readOnly) return;
          if (onUnset && e.target.value.trim() === "?") { commit("?"); return; }
          setDraft(e.target.value); setBad(false);
        }}
        onFocus={() => setFocus(true)}
        onBlur={() => {
          setFocus(false);
          if (canceled.current) { canceled.current = false; setDraft(null); return; }
          if (!readOnly && draft !== null) commit(draft);
        }}
        onKeyDown={(e) => {
          if (readOnly) return;
          if (e.key === "Enter") { e.currentTarget.blur(); return; }
          if (e.key === "Escape") { canceled.current = true; setDraft(null); setBad(false); e.currentTarget.blur(); return; }
          if (e.key === "ArrowUp") { e.preventDefault(); bump(1); return; }
          if (e.key === "ArrowDown") { e.preventDefault(); bump(-1); }
        }}
        style={{
          width, maxWidth: "100%", boxSizing: "border-box",
          background: readOnly ? "var(--tempo-bg-deep)" : "var(--tempo-panel-2)", color: readOnly ? "var(--text-muted)" : "var(--tempo-ink)",
          border: `1px solid ${bad ? "var(--tempo-red)" : focus ? "var(--tempo-accent)" : "var(--tempo-line)"}`,
          borderRadius: "var(--radius-sm)", padding: "5px 7px",
          font: "var(--fs-small)/1 var(--font-mono)", outline: "none",
          textAlign: "right", transition: "var(--transition-control)",
        }}
      />
      {si && <span style={{ color: "var(--tempo-muted)", fontSize: "var(--fs-micro)" }}>{measurement.unit}</span>}
    </span>
  );
}
