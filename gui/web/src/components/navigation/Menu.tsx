import React from "react";
import { IconButton } from "../IconButton";
import { Icon } from "../Icon";

export interface MenuItem {
  label: string;
  onClick: () => void;
  danger?: boolean;
  disabled?: boolean;
  /** a second line under the label, which assistive technology reads as the item's description. */
  hint?: string;
  /** one of a set of choices: the item shows whether it is the current one. */
  checked?: boolean;
}

/**
 * A small dropdown menu anchored to a trigger. Defaults to a "more" overflow
 * `IconButton`; `trigger` replaces it. Opening moves focus into the menu, the
 * arrow keys walk it, and Escape or a pointer outside closes it and gives the
 * trigger its focus back. A custom trigger announces the menu itself, with
 * `aria-haspopup` and `aria-expanded` from the open state it receives. Used
 * by the editor header overflow, the field's view controls and a drive
 * command's move.
 */
export function Menu({
  items, trigger, align = "right", side = "below", label = "more actions",
}: {
  items: MenuItem[];
  trigger?: (open: boolean, toggle: () => void) => React.ReactNode;
  align?: "left" | "right";
  side?: "above" | "below";
  label?: string;
}) {
  const [open, setOpen] = React.useState(false);
  const root = React.useRef<HTMLDivElement>(null);
  const menu = React.useRef<HTMLDivElement>(null);
  const toggle = () => setOpen((o) => !o);
  const close = React.useCallback((restoreFocus: boolean) => {
    setOpen(false);
    if (restoreFocus) root.current?.querySelector<HTMLElement>("button")?.focus();
  }, []);

  React.useEffect(() => {
    if (!open) return;
    menu.current?.querySelector<HTMLButtonElement>("[role='menuitem']:not(:disabled), [role='menuitemradio']:not(:disabled)")?.focus();
    const onKey = (e: KeyboardEvent) => { if (e.key === "Escape") close(true); };
    // a press outside closes: mouse-leave would shut the menu whenever the
    // pointer crossed the gap between the trigger and the panel.
    const onPointerDown = (e: PointerEvent) => {
      if (e.target instanceof Node && root.current?.contains(e.target)) return;
      close(false);
    };
    window.addEventListener("keydown", onKey);
    document.addEventListener("pointerdown", onPointerDown, true);
    return () => {
      window.removeEventListener("keydown", onKey);
      document.removeEventListener("pointerdown", onPointerDown, true);
    };
  }, [open, close]);

  const walk = (e: React.KeyboardEvent) => {
    const keys = ["ArrowDown", "ArrowUp", "Home", "End"];
    if (!keys.includes(e.key)) return;
    e.preventDefault();
    const rows = [...menu.current?.querySelectorAll<HTMLButtonElement>("[role='menuitem']:not(:disabled), [role='menuitemradio']:not(:disabled)") ?? []];
    if (rows.length === 0) return;
    const at = rows.indexOf(document.activeElement as HTMLButtonElement);
    const next = e.key === "Home" ? 0 : e.key === "End" ? rows.length - 1
      : e.key === "ArrowDown" ? (at + 1) % rows.length
      : (at <= 0 ? rows.length : at) - 1;
    rows[next].focus();
  };

  return (
    <div ref={root} style={{ position: "relative", display: "inline-flex" }}>
      {trigger
        ? trigger(open, toggle)
        : <IconButton variant={open ? "default" : "ghost"} aria-label={label} title={label}
            aria-haspopup="menu" aria-expanded={open} onClick={toggle}><Icon name="more" /></IconButton>}
      {open && (
        <div
          ref={menu}
          role="menu"
          aria-label={label}
          onKeyDown={walk}
          style={{
            position: "absolute", [side === "above" ? "bottom" : "top"]: "calc(100% + 4px)", [align]: 0, zIndex: 30,
            minWidth: 160, background: "var(--tempo-panel)", border: "1px solid var(--tempo-line)",
            borderRadius: "var(--radius-md)", boxShadow: "var(--shadow-menu)", overflow: "hidden", padding: "4px",
          }}
        >
          {items.map((it, index) => (
            <MenuRow key={index} item={it} onPick={() => { close(true); it.onClick(); }} />
          ))}
        </div>
      )}
    </div>
  );
}

function MenuRow({ item, onPick }: { item: MenuItem; onPick: () => void }) {
  const [hover, setHover] = React.useState(false);
  const hintId = React.useId();
  const color = item.disabled ? "var(--tempo-faint)" : item.danger ? "var(--tempo-red)" : "var(--tempo-white)";
  return (
    <button
      type="button" role={item.checked == null ? "menuitem" : "menuitemradio"} aria-checked={item.checked}
      disabled={item.disabled} aria-describedby={item.hint ? hintId : undefined}
      onClick={onPick} onMouseEnter={() => setHover(true)} onMouseLeave={() => setHover(false)}
      style={{
        display: "block", width: "100%", minHeight: "var(--control-h)", boxSizing: "border-box", textAlign: "left", padding: "6px 12px", border: 0,
        borderRadius: "var(--radius-sm)", cursor: item.disabled ? "default" : "pointer",
        background: hover && !item.disabled ? "var(--tempo-panel-3)" : "transparent",
        color, fontSize: "var(--fs-base)", fontWeight: 500, transition: "var(--transition-control)",
      }}
    >
      {item.checked != null && <span aria-hidden="true" style={{ display: "inline-block", width: 16, color: "var(--tempo-ink)" }}>{item.checked ? "✓" : ""}</span>}
      {item.label}
      {item.hint && <span id={hintId} aria-hidden="true" style={{
        display: "block", marginTop: 2, color: item.disabled ? "var(--tempo-faint)" : "var(--tempo-muted)", fontSize: "var(--fs-micro)",
      }}>{item.hint}</span>}
    </button>
  );
}
