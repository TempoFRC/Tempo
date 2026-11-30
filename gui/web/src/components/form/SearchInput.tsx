import { usePracticeControl } from "../../tutorial/controlState";
import React from "react";
export function SearchInput({ value, onChange, placeholder = "Search…", width = 220, "aria-label": ariaLabel }: { value: string; onChange: (v: string) => void; placeholder?: string; width?: number; "aria-label"?: string }) {
  const [focus, setFocus] = React.useState(false);
  const practice = usePracticeControl<HTMLInputElement>({ value });
  return (
    <input ref={practice} value={value} placeholder={placeholder} aria-label={ariaLabel ?? placeholder} onChange={(e) => onChange(e.target.value)}
      onFocus={() => setFocus(true)} onBlur={() => setFocus(false)}
      style={{ width, maxWidth: "100%", minHeight: "var(--control-h)", boxSizing: "border-box", background: "var(--surface-app)", color: "var(--tempo-white)",
        border: `1px solid ${focus ? "var(--tempo-accent)" : "var(--tempo-line)"}`, borderRadius: "var(--radius-pill)",
        padding: "6px 10px", font: "var(--fs-base)/1.2 var(--font-ui)", outline: "none", transition: "var(--transition-control)" }} />
  );
}
