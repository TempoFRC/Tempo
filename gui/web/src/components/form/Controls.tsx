import { usePracticeControl } from "../../tutorial/controlState";
import { practiceRealm } from "../../workspace/activity";
// Composite controls shared by schema forms and hand-written configuration panes.

import type React from "react";
import { useEffect, useRef, useState } from "react";
import { useMeasurements } from "../../units/useMeasurements";
import { formatMeasurementValue, formatNumber, measurementUnit, parseMeasurementInput, preserveDisplayedValue, roundCommittedValue, sameQuantity, SI_UNITS } from "../../units/measurements";
import { quantize } from "../../units/precision";
import { Field } from "./Field";
import { Select } from "./Select";
import { parseMassInput, type MassUnit } from "../../units/measurements";

/** Display units follow Settings; valid edits store the canonical unit. */
export function UnitField({ label, value, onChange, unit, si, style, ariaLabel, bad = false }: {
  label?: React.ReactNode;
  value: string;
  onChange: (v: string) => void;
  unit: string;
  si?: React.ReactNode;
  style?: React.CSSProperties;
  ariaLabel?: string;
  bad?: boolean;
}) {
  const measure = useMeasurements();
  const [draft, setDraft] = useState<string | null>(null);
  const selected = measure.unit(unit);
  useEffect(() => { setDraft(null); }, [selected]);
  const stored = parseMeasurementInput(value, unit, SI_UNITS);
  const original = useRef<number | null>(null);
  const shown = draft ?? (stored === null ? value : measure.value(stored, unit));
  const canceled = useRef(false);
  const commit = () => {
    if (!canceled.current && draft !== null) {
      const parsed = parseMeasurementInput(draft, unit, measure.preferences);
      const baseline = original.current ?? stored;
      const next = parsed === null ? null : baseline === null ? roundCommittedValue(parsed, unit, measure.preferences) : preserveDisplayedValue(parsed, baseline, unit, measure.preferences);
      if (parsed === null && unit === "") onChange(draft);
      else if (next !== null && next !== stored) onChange(unit ? `${next} ${unit}` : String(next));
    }
    canceled.current = false;
    setDraft(null); original.current = null;
  };
  return <Field label={label} value={shown} bad={bad} onChange={setDraft} si={<>{selected}{si && <>{selected && " · "}{typeof si === "string" ? measure.text(si) : si}</>}</>} style={style}
    practiceState={{ value: stored ?? value, draft, commit, quantity: stored === null ? null : { value: stored, unit },
      matches: (text) => { const parsed = parseMeasurementInput(text, unit, measure.preferences); return parsed !== null && stored !== null
        && preserveDisplayedValue(parsed, stored, unit, measure.preferences) === stored; } }}
    inputProps={{ "aria-invalid": bad || undefined, onFocus: () => { original.current = stored; }, onBlur: commit, onKeyDown: (event) => { if (event.key === "Escape") { canceled.current = true; event.currentTarget.blur(); } else if (event.key === "Enter") event.currentTarget.blur(); },
      ...(ariaLabel ? { "aria-label": ariaLabel } : {}) }} />;
}

const siStyle: React.CSSProperties = {
  color: "var(--tempo-muted)", fontSize: "var(--fs-micro)", textAlign: "right", paddingRight: 2, marginTop: 2,
};
const lenInput: React.CSSProperties = {
  width: "100%", boxSizing: "border-box", background: "var(--tempo-panel-2)", border: "1px solid var(--tempo-line)",
  color: "var(--tempo-ink)", borderRadius: "var(--radius-sm)", padding: "5px 7px",
  font: "var(--fs-base)/1 var(--font-ui)", outline: "none",
};

const MASS_SUFFIX = /(?:^|\s+|(?<=[\d.]))(kg|kgs|kilograms?|g|grams?|lb|lbs|pounds?|oz|ounces?)$/i;

/** Mass edits store kilograms; unit changes preserve physical mass. */
export function MassField({ label, value, onChange, defaultUnit, onUnit, si, ariaLabel }: {
  label?: React.ReactNode;
  value: string;
  onChange: (v: string) => void;
  defaultUnit?: MassUnit;
  onUnit?: (unit: MassUnit) => void;
  si?: React.ReactNode;
  ariaLabel?: string;
}) {
  const text = value.trim();
  const [localUnit, setUnit] = useState<MassUnit>(defaultUnit ?? "kg");
  const unit = onUnit && defaultUnit ? defaultUnit : localUnit;
  useEffect(() => { if (defaultUnit) setUnit(defaultUnit); }, [defaultUnit]);
  const kilograms = parseMassInput(text);
  const original = useRef<number | null>(null);
  const [draft, setDraft] = useState<string | null>(null);
  useEffect(() => { setDraft(null); }, [unit]);
  const preferences = { ...SI_UNITS, massUnit: unit };
  const numberText = kilograms === null ? text.replace(MASS_SUFFIX, "").trim() : formatMeasurementValue(kilograms, "kg", preferences);
  const name = ariaLabel ?? (typeof label === "string" ? label : "Mass");
  const changeUnit = (next: string) => {
    if (next === unit) return;
    setUnit(next as MassUnit);
    onUnit?.(next as MassUnit);
    setDraft(null);
  };
  const canceled = useRef(false);
  const commit = () => {
    if (!canceled.current && draft !== null) {
      const parsed = parseMassInput(draft, unit);
      const next = parsed === null ? null : kilograms === null ? roundCommittedValue(parsed, "kg", preferences) : preserveDisplayedValue(parsed, original.current ?? kilograms, "kg", preferences);
      if (next !== null && next !== kilograms) onChange(`${next} kg`);
    }
    canceled.current = false;
    setDraft(null); original.current = null;
  };
  const practice = usePracticeControl<HTMLInputElement>({ value: kilograms ?? "", draft, commit,
    quantity: kilograms === null ? null : { value: kilograms, unit: "kg" },
    matches: (text) => { const parsed = parseMassInput(text, unit); return parsed !== null && kilograms !== null
      && preserveDisplayedValue(parsed, kilograms, "kg", preferences) === kilograms; } });
  return <div className="mass-field length-field" style={{ margin: "7px 0" }}>
    <div className="length-field__row" style={{ display: "grid", gridTemplateColumns: "minmax(40px,98px) minmax(56px,1fr) max-content", gap: 8, alignItems: "center" }}>
      {label && <label style={{ minWidth: 0, color: "var(--tempo-muted)", fontSize: "var(--fs-base)" }}>{label}</label>}
      <input ref={practice} type="text" inputMode="decimal" value={draft ?? numberText} aria-label={name}
        aria-invalid={(draft !== null ? parseMassInput(draft, unit) === null : kilograms === null || kilograms <= 0) || undefined}
        onChange={(event) => setDraft(event.target.value)} onFocus={() => { original.current = kilograms; }} onBlur={commit}
        onKeyDown={(event) => { if (event.key === "Escape") { canceled.current = true; event.currentTarget.blur(); } else if (event.key === "Enter") event.currentTarget.blur(); }} style={lenInput} />
      <Select className="tempo-select--unit" aria-label={`${name} unit`} value={unit} onChange={changeUnit}
        title={practiceRealm() ? "Units follow Settings in the main editor." : undefined}
        options={["kg", "lb"].map((value) => ({ value, label: value, disabled: practiceRealm() && value !== unit }))} style={{ width: "100%" }} />
    </div>
    {si && <div style={siStyle}>{si}</div>}
  </div>;
}

/** A length as [number][in/m]. Switching the unit converts the magnitude. */
export function LenField({ label, value, onChange, defaultUnit, si, ariaLabel, places }: {
  label?: React.ReactNode;
  value: string;
  onChange: (v: string) => void;
  defaultUnit: "in" | "m";
  si?: React.ReactNode;
  ariaLabel?: string;
  /** decimal places in meters the value is stored to, shown in full, where they differ from a millimeter. */
  places?: number;
}) {
  const [draft, setDraft] = useState<string | null>(null);
  useEffect(() => { setDraft(null); }, [defaultUnit]);
  const measure = useMeasurements();
  const preferences = { ...measure.preferences, units: defaultUnit };
  const meters = parseMeasurementInput(value, "m", SI_UNITS);
  const original = useRef<number | null>(null);
  const shown = (stored: number) => places === undefined ? formatMeasurementValue(stored, "m", preferences)
    : formatNumber(stored * measurementUnit("m", preferences).scale, places);
  /** the value a typed entry commits: the stored one when the entry is what the field shows. */
  const committed = (parsed: number, stored: number | null) => {
    if (places === undefined) return stored === null ? roundCommittedValue(parsed, "m", preferences) : preserveDisplayedValue(parsed, stored, "m", preferences);
    if (stored === null) return quantize(parsed, places);
    const displayed = parseMeasurementInput(shown(stored), "m", preferences);
    return displayed !== null && sameQuantity({ value: parsed, unit: "m" }, { value: displayed, unit: "m" }) ? stored : quantize(parsed, places);
  };
  const numStr = draft ?? (meters === null ? value : shown(meters));
  const unit = defaultUnit;
  const canceled = useRef(false);
  const commit = () => {
    if (!canceled.current && draft !== null) {
      const parsed = parseMeasurementInput(draft, "m", preferences);
      const next = parsed === null ? null : committed(parsed, meters === null ? null : original.current ?? meters);
      if (next !== null && next !== meters) onChange(`${next} m`);
    }
    canceled.current = false;
    setDraft(null); original.current = null;
  };
  const practice = usePracticeControl<HTMLInputElement>({ value: meters ?? "", draft, commit,
    quantity: meters === null ? null : { value: meters, unit: "m" },
    matches: (text) => { const parsed = parseMeasurementInput(text, "m", preferences); return parsed !== null && meters !== null
      && committed(parsed, meters) === meters; } });
  const onUnit = (next: string) => measure.setLengthUnit(next === "in" ? "in" : "m");
  return (
    <div className="length-field" style={{ margin: "7px 0" }}>
      {/* minimums small enough for a half-width cell; wider columns overflow the
          paired X and Y offsets on the Powertrain tab. */}
      <div className="length-field__row" style={{ display: "grid", gridTemplateColumns: "minmax(40px,98px) minmax(56px,1fr) max-content", gap: 8, alignItems: "center" }}>
        {label && <label style={{ minWidth: 0, overflowWrap: "normal", color: "var(--tempo-muted)", fontSize: "var(--fs-base)" }}>{label}</label>}
        <input ref={practice} type="text" inputMode="decimal" value={numStr}
          aria-label={ariaLabel ?? (typeof label === "string" ? label : undefined)}
          onChange={(event) => setDraft(event.target.value)} onFocus={() => { original.current = meters; }} onBlur={commit}
          onKeyDown={(event) => { if (event.key === "Escape") { canceled.current = true; event.currentTarget.blur(); } else if (event.key === "Enter") event.currentTarget.blur(); }} style={lenInput} />
        <Select className="tempo-select--unit" aria-label={`${ariaLabel ?? (typeof label === "string" ? label : "Length")} unit`} value={unit} onChange={onUnit}
          title={practiceRealm() ? "Units follow Settings in the main editor." : undefined}
          options={["in", "m"].map((value) => ({ value, label: value, disabled: practiceRealm() && value !== unit }))} style={{ width: "100%" }} />
      </div>
      {si && <div style={siStyle}>{typeof si === "string" ? measure.text(si) : si}</div>}
    </div>
  );
}
