import type { DragEvent, KeyboardEvent, PointerEvent, ReactNode } from "react";
import "./outline.css";
import { Icon } from "../Icon";

/** modifier keys held by the click or key press that selected a row. */
export interface SelectModifiers { shift: boolean }

export interface OutlineRowProps {
  /** index badge (a number) or nothing. */
  index?: ReactNode;
  icon?: ReactNode;
  /** semantic hue for the icon: a CSS color value. */
  tone?: string;
  label: ReactNode;
  /** small secondary text after the label. */
  sub?: ReactNode;
  /** right-aligned mono readout, e.g. a duration. Hidden while actions show. */
  meta?: ReactNode;
  depth?: number;
  selected?: boolean;
  /** hovered from elsewhere (the canvas). */
  hot?: boolean;
  /** marks the row with an issue dot. A string also names the issue for the dot's tooltip and label. */
  issue?: boolean | string;
  missing?: boolean;
  /** faded because another item is isolated. Still clickable. */
  dim?: boolean;
  actions?: ReactNode;
  onSelect?: (modifiers: SelectModifiers) => void;
  onHover?: (over: boolean) => void;
  /** drag to reorder. The row gets a grip and drop handling. */
  drag?: {
    onDragStart: (e: DragEvent) => void;
    onDrop: (e: DragEvent, position: "before" | "after") => void;
  };
  /** pointer and keyboard reordering supplied by the containing list. */
  reorder?: {
    onPointerDown: (e: PointerEvent<HTMLButtonElement>) => void;
    onKeyDown: (e: KeyboardEvent<HTMLButtonElement>) => void;
    /** the grip's tooltip. */
    title?: string;
    dragging?: boolean;
    dropPosition?: "before" | "after";
  };
  /** a list that moves focus with the arrow keys gives one row 0 and the rest -1; the grip follows the row. */
  tabIndex?: number;
  testid?: string;
  ariaLabel?: string;
}

export function OutlineRow(p: OutlineRowProps) {
  const onKey = (e: KeyboardEvent) => {
    if (e.target !== e.currentTarget) return;
    if (e.key === "Enter" || e.key === " ") { e.preventDefault(); p.onSelect?.({ shift: e.shiftKey }); }
  };
  const drop = (e: DragEvent) => {
    if (!p.drag) return;
    e.preventDefault();
    const rect = e.currentTarget.getBoundingClientRect();
    p.drag.onDrop(e, e.clientY > rect.top + rect.height / 2 ? "after" : "before");
  };
  const tabIndex = p.tabIndex ?? 0;
  return (
    <div className="orow" role="option" aria-selected={p.selected ? "true" : "false"} aria-label={p.ariaLabel}
      data-hot={p.hot ? "true" : undefined} data-dim={p.dim ? "true" : undefined} data-testid={p.testid} tabIndex={tabIndex}
      data-dragging={p.reorder?.dragging ? "true" : undefined} data-drop-position={p.reorder?.dropPosition}
      style={{ ["--orow-depth" as string]: p.depth ?? 0, ["--orow-tone" as string]: p.tone }}
      onClick={(e) => p.onSelect?.({ shift: e.shiftKey })} onKeyDown={onKey}
      onMouseEnter={() => p.onHover?.(true)} onMouseLeave={() => p.onHover?.(false)}
      onDragOver={p.drag ? (e) => e.preventDefault() : undefined} onDrop={p.drag ? drop : undefined}>
      <span className="orow__lead">
        {p.reorder ? (
          <button type="button" className="orow__handle orow__handle--pointer" aria-label={`Reorder ${p.ariaLabel ?? "row"}`}
            title={p.reorder.title ?? "Drag to reorder. Escape cancels a drag."}
            tabIndex={tabIndex < 0 ? -1 : undefined}
            onPointerDown={p.reorder.onPointerDown} onKeyDown={p.reorder.onKeyDown}
            onClick={(e) => e.stopPropagation()}><Icon name="grip" size={12} /></button>
        ) : p.drag && (
          <span className="orow__handle" draggable aria-label="drag to reorder" title="Drag to reorder"
            onDragStart={(e) => { e.stopPropagation(); p.drag!.onDragStart(e); }}
            onClick={(e) => e.stopPropagation()}><Icon name="grip" size={12} /></span>
        )}
        {p.index != null && <span className="orow__badge">{p.index}</span>}
        {p.icon && <span className="orow__icon">{p.icon}</span>}
      </span>
      <span className="orow__text">
        <span className={`orow__label${p.missing ? " orow__label--missing" : ""}`}>
          <span data-row-label style={{ display: "inline-block", maxWidth: "100%" }}>{p.label}</span>
        </span>
        {p.sub != null && <span className="orow__sub">{p.sub}</span>}
      </span>
      <span className="orow__trail">
        {p.issue && <span className="orow__issue" role="img" aria-label={typeof p.issue === "string" ? p.issue : "has an issue"}
          title={typeof p.issue === "string" ? p.issue : undefined} />}
        {p.meta != null && <span className={`orow__meta${p.actions ? " orow__meta--yields" : ""}`}>{p.meta}</span>}
        {p.actions && <span className="orow__actions" onClick={(e) => e.stopPropagation()}>{p.actions}</span>}
      </span>
    </div>
  );
}
