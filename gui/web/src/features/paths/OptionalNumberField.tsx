import { usePracticeControl } from "../../tutorial/controlState";
// A number whose absence means something ("no override", "stop here", "no
// timeout"). Blank commits null, which keeps a 0 the leg does not carry out of
// the document. Same manners as NumberField: arithmetic allowed, commit on blur
// or Enter, Escape reverts.
import { useEffect, useRef, useState } from "react";
import { formatMeasurementValue, measurementUnit, parseMeasurementInput, preserveDisplayedValue, roundCommittedValue } from "../../units/measurements";
import { useMeasurements } from "../../units/useMeasurements";
import "./pathProperties.css";

export function OptionalNumberField({ value, onChange, ariaLabel, si, placeholder, width = 84, min, max, displayPrecision, muted = false }: {
  value: number | null;
  onChange: (n: number | null) => void;
  ariaLabel: string;
  si?: string;
  /** what blank means, in a word: "stop", "none", "path limit". */
  placeholder?: string;
  width?: number;
  min?: number;
  max?: number;
  displayPrecision?: number;
  /** the value comes from elsewhere, such as a leg's inherited limit, and reads in secondary text until focused. */
  muted?: boolean;
}) {
  const { preferences } = useMeasurements();
  const unit = measurementUnit(si ?? "", preferences).unit;
  const [draft, setDraft] = useState<string | null>(null);
  const [focus, setFocus] = useState(false);
  const [bad, setBad] = useState(false);
  const canceled = useRef(false);
  const shown = draft ?? (value == null ? "" : formatMeasurementValue(value, si ?? "", preferences, displayPrecision));
  useEffect(() => { setDraft(null); setBad(false); }, [unit]);
  const hint = placeholder?.trim() && Number.isFinite(Number(placeholder))
    ? formatMeasurementValue(Number(placeholder), si ?? "", preferences, displayPrecision ?? 3) : placeholder;

  const commit = (raw: string) => {
    setDraft(null);
    if (raw.trim() === "") { setBad(false); if (value !== null) onChange(null); return; }
    const n = parseMeasurementInput(raw, si ?? "", preferences);
    if (n === null) { setBad(true); return; }
    setBad(false);
    const preserved = value === null ? roundCommittedValue(n, si ?? "", preferences, displayPrecision) : preserveDisplayedValue(n, value, si ?? "", preferences, displayPrecision);
    if (preserved === value) return;
    const floored = min != null ? Math.max(min, preserved) : preserved;
    const clamped = max != null ? Math.min(max, floored) : floored;
    if (clamped !== value) onChange(clamped);
  };

  const practice = usePracticeControl<HTMLInputElement>({ value: value ?? "", quantity: value == null ? null : { value, unit: si ?? "" }, draft,
    matches: (text) => { const parsed = parseMeasurementInput(text, si ?? "", preferences); return parsed !== null && value !== null && preserveDisplayedValue(parsed, value, si ?? "", preferences, displayPrecision) === value; }, commit: () => { if (draft !== null) commit(draft); } });
  return (
    <span style={{ display: "inline-flex", gap: 5, alignItems: "center", maxWidth: "100%" }}>
      <input ref={practice} type="text" inputMode="decimal" className="optional-number" value={shown} aria-label={ariaLabel} placeholder={hint}
        onChange={(e) => { setDraft(e.target.value); setBad(false); }}
        onFocus={() => setFocus(true)}
        onBlur={() => {
          setFocus(false);
          if (canceled.current) { canceled.current = false; setDraft(null); return; }
          if (draft !== null) commit(draft);
        }}
        onKeyDown={(e) => {
          if (e.key === "Enter") { e.currentTarget.blur(); return; }
          if (e.key === "Escape") { canceled.current = true; setDraft(null); setBad(false); e.currentTarget.blur(); }
        }}
        style={{
          width, maxWidth: "100%", boxSizing: "border-box",
          background: "var(--tempo-panel-2)", color: muted && !focus ? "var(--text-muted)" : "var(--tempo-ink)",
          border: `1px solid ${bad ? "var(--tempo-red)" : focus ? "var(--tempo-accent)" : "var(--tempo-line)"}`,
          borderRadius: "var(--radius-sm)", padding: "5px 7px",
          font: "var(--fs-small)/1 var(--font-mono)", outline: "none", textAlign: "right",
          transition: "var(--transition-control)",
        }} />
      {si && <span style={{ color: "var(--tempo-muted)", fontSize: "var(--fs-micro)" }}>{unit}</span>}
    </span>
  );
}
