import type { ReactNode } from "react";
export function FormRow({ label, children, hint }: { label: ReactNode; children: ReactNode; hint?: string }) {
  return (
    <div style={{ display: "flex", flexDirection: "column", gap: "3px" }}>
      <div className="form-row__content" style={{ display: "flex", flexWrap: "wrap", gap: "6px 10px", alignItems: "center", minHeight: "26px" }}>
        <span style={{ flex: "1 1 120px", minWidth: 0, overflowWrap: "anywhere", color: "var(--tempo-muted)", fontSize: "var(--fs-small)" }}>{label}</span>
        <div style={{ display: "flex", flex: "1 1 auto", minWidth: 0, flexWrap: "wrap", gap: "6px", alignItems: "center", justifyContent: "flex-end" }}>{children}</div>
      </div>
      {hint && <span style={{ color: "var(--tempo-faint)", fontSize: "var(--fs-micro)" }}>{hint}</span>}
    </div>
  );
}
