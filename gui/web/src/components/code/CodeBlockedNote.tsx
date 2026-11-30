import { DRAFT_HOLD } from "../../code/useCodeBuffer";

/**
 * the field's note while the Code view's draft does not parse. It takes no
 * pointer events, so the field still selects, pans and zooms under it; the
 * field ignores edits itself.
 */
export function CodeBlockedNote() {
  return (
    <div role="status" data-testid="code-blocked" style={{ position: "absolute", top: 48, left: 0, right: 0, display: "flex", justifyContent: "center", pointerEvents: "none" }}>
      <span style={{ padding: "6px 12px", borderRadius: 999, background: "var(--surface-card)", border: "1px solid var(--border-strong)", color: "var(--text-body)", fontSize: "var(--fs-small)" }}>
        {DRAFT_HOLD.field}
      </span>
    </div>
  );
}
