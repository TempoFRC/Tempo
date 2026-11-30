import { usePracticeControl, type ControlState } from "../../tutorial/controlState";
import React from "react";
import { CodeInput } from "../code/CodeInput";
import type { SyntaxLanguage } from "../code/SyntaxCode";

interface FieldProps {
  label?: React.ReactNode;
  value: string;
  onChange?: (v: string) => void;
  placeholder?: string;
  bad?: boolean;
  si?: React.ReactNode;
  hint?: React.ReactNode;
  layout?: "row" | "stack";
  title?: string;
  type?: string;
  syntaxLanguage?: SyntaxLanguage;
  style?: React.CSSProperties;
  inputProps?: React.InputHTMLAttributes<HTMLInputElement>;
  practiceState?: ControlState;
}

const siStyle: React.CSSProperties = { color: "var(--tempo-muted)", fontSize: "var(--fs-micro)", textAlign: "right", paddingRight: "2px", marginTop: "2px" };
const hintStyle: React.CSSProperties = { color: "var(--tempo-muted)", fontSize: "var(--fs-micro)", margin: "6px 0" };

export function Field({ label, value, onChange, placeholder, bad = false, si, hint, layout = "row", title, type = "text", syntaxLanguage, style = {}, inputProps = {}, practiceState }: FieldProps) {
  const [focus, setFocus] = React.useState(false);
  const generatedId = React.useId();
  const inputId = inputProps.id ?? generatedId;
  const { onBlur: extOnBlur, onFocus: extOnFocus, style: extInputStyle, ...restInput } = inputProps;
  const attributes: React.InputHTMLAttributes<HTMLInputElement> = {
      id: inputId, placeholder, title,
      onChange: (e) => onChange?.(e.target.value),
      onFocus: (e) => { setFocus(true); extOnFocus?.(e); },
      onBlur: (e) => { setFocus(false); extOnBlur?.(e); },
      style: {
        width: "100%", minWidth: 0, boxSizing: "border-box", background: "var(--tempo-panel-2)",
        border: `1px solid ${bad ? "var(--tempo-red)" : focus ? "var(--tempo-accent)" : "var(--tempo-line)"}`,
        color: "var(--tempo-ink)", borderRadius: "var(--radius-sm)",
        padding: layout === "stack" ? "7px 9px" : "5px 7px", font: "var(--fs-base)/1 var(--font-ui)",
        outline: "none", transition: "var(--transition-control)",
        // caller styles layer on top of the field look. Spreading them last
        // keeps the base style, which a replaced style attribute would drop.
        ...extInputStyle,
      }, ...restInput,
  };
  const { type: overrideType, value: overrideValue, defaultValue: _defaultValue, ...codeAttributes } = attributes;
  const practice = usePracticeControl<HTMLInputElement>(practiceState ?? { value });
  const input = syntaxLanguage && (overrideType ?? type) === "text"
    ? <CodeInput {...codeAttributes} value={String(overrideValue ?? value)} language={syntaxLanguage} />
    : <input ref={practice} type={type} value={value} {...attributes} />;
  if (layout === "stack") {
    return (
      <div style={{ margin: "8px 0", ...style }}>
        {label && <label htmlFor={inputId} style={{ display: "block", fontSize: "var(--fs-small)", color: "var(--tempo-muted)", marginBottom: "4px" }}>{label}</label>}
        {input}
        {si && <div style={siStyle}>{si}</div>}
        {hint && <p style={hintStyle}>{hint}</p>}
      </div>
    );
  }
  return (
    <div style={{ margin: "7px 0", ...style }}>
      <div className="form-field__row" style={{ display: "grid", gridTemplateColumns: label ? "minmax(64px,84px) minmax(0,1fr)" : "minmax(0,1fr)", gap: "10px", alignItems: "center" }}>
        {label && <label htmlFor={inputId} style={{ minWidth: 0, overflowWrap: "anywhere", color: "var(--tempo-muted)", fontSize: "var(--fs-base)" }}>{label}</label>}
        {input}
      </div>
      {si && <div style={siStyle}>{si}</div>}
      {hint && <p style={hintStyle}>{hint}</p>}
    </div>
  );
}
