import React from "react";
import "./projectCard.css";
import { Icon } from "../Icon";

/** an inline name field shown in place of the card's name. */
export interface CardRename {
  value: string;
  label: string;
  maxLength?: number;
  onChange: (value: string) => void;
  /** Enter or leaving the field. */
  onCommit: (via: "enter" | "blur") => void;
  /** Escape. */
  onCancel: () => void;
}

interface Props {
  name: string;
  meta?: React.ReactNode;
  /** the planned duration beside the name, such as "5.8 s". */
  time?: string;
  thumbnail?: React.ReactNode;
  onOpen?: () => void;
  onMenu?: (e: React.MouseEvent) => void;
  /** while present, a click checks or unchecks the card and the menu is hidden. */
  selection?: { selected: boolean; onToggle: () => void };
  /** while present, the name is an input that takes focus with its text selected. */
  rename?: CardRename;
  style?: React.CSSProperties;
}

// a card: the thumbnail, then the name with its duration, then a meta line.
export function ProjectCard({ name, meta, time, thumbnail, onOpen, onMenu, selection, rename, style = {} }: Props) {
  const [hover, setHover] = React.useState(false);
  // a checked card or a card being named takes the accent; hover shows a lighter edge.
  const border = selection?.selected || rename ? "var(--tempo-accent)" : hover ? "var(--tempo-muted)" : "var(--tempo-line)";
  const body = <>
    <div className="project-card__thumbnail">{thumbnail}</div>
    <div className="project-card__line">
      {rename ? <RenameField {...rename} /> : <div className="project-card__name">{name}</div>}
      {time && !rename && <span className="project-card__time">{time}</span>}
    </div>
    {meta && <div className="project-card__meta">{meta}</div>}
  </>;
  return (
    <div className="project-card" data-selected={selection?.selected || undefined}
      onMouseEnter={() => setHover(true)} onMouseLeave={() => setHover(false)}
      style={{ borderColor: border, ...style }}>
      {rename && !selection ? <div className="project-card__open project-card__open--renaming">{body}</div>
        : <button type="button" className="project-card__open"
          {...selection
            ? { "aria-label": `Select ${name}`, "aria-pressed": selection.selected, onClick: selection.onToggle }
            : { "aria-label": `Open ${name}`, onClick: onOpen }}>
          {body}
        </button>}
      {selection
        ? <span className="project-card__check" aria-hidden="true">{selection.selected && <Icon name="check" size={12} />}</span>
        : <button type="button" className="project-card__menu" aria-label={`More for ${name}`} title="More" aria-haspopup="menu"
          onClick={(e) => { e.stopPropagation(); onMenu?.(e); }}><Icon name="more" /></button>}
    </div>
  );
}

function RenameField({ value, label, maxLength, onChange, onCommit, onCancel }: CardRename) {
  const input = React.useRef<HTMLInputElement>(null);
  // a field removed by Enter or Escape can still report a blur on its way out.
  const done = React.useRef(false);
  React.useEffect(() => { input.current?.focus(); input.current?.select(); }, []);
  const finish = (action: () => void) => { if (done.current) return; done.current = true; action(); };
  return (
    <input ref={input} className="project-card__rename" aria-label={label} value={value} maxLength={maxLength}
      spellCheck={false} autoComplete="off"
      onChange={(event) => onChange(event.target.value)}
      onBlur={() => finish(() => onCommit("blur"))}
      onKeyDown={(event) => {
        if (event.key === "Enter") { event.preventDefault(); finish(() => onCommit("enter")); }
        else if (event.key === "Escape") { event.preventDefault(); event.stopPropagation(); finish(onCancel); }
      }} />
  );
}
