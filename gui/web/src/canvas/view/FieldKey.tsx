// the Key among a field's view controls: an icon button that opens a card
// above the bar saying what the field's line styles and marks mean, each
// label beside a sample drawn as the field draws it, and a closing line on how
// the view moves. A field passes flat entries, or headed sections when it has
// many. Escape or a press outside closes the card, and Escape gives the button
// its focus back.
import { useEffect, useId, useLayoutEffect, useRef, useState, type ReactNode } from "react";
import { Icon } from "../../components/Icon";
import "./fieldKey.css";

export interface FieldKeyEntry {
  readonly key: string;
  /** the sample's drawing, in a 44 by 18 px box (KeySample). */
  readonly sample: ReactNode;
  /** a short label, not a sentence. */
  readonly words: string;
  readonly title?: string;
}

export interface FieldKeySection {
  readonly heading: string;
  readonly entries: readonly FieldKeyEntry[];
}

/** a sample 44 by 18 px, drawn in the canvas's styles. */
export function KeySample({ children }: { children: ReactNode }) {
  return <svg className="field-key__sample" width={44} height={18} viewBox="0 0 56 20" aria-hidden="true">{children}</svg>;
}

function Entries({ entries }: { entries: readonly FieldKeyEntry[] }) {
  return <ul className="field-key__list">
    {entries.map((entry) => <li key={entry.key} className="field-key__entry" data-entry={entry.key} title={entry.title}>
      <KeySample>{entry.sample}</KeySample>
      <span>{entry.words}</span>
    </li>)}
  </ul>;
}

export function FieldKeyToggle({ entries, sections, hint }: {
  /** one flat list of entries. */
  entries?: readonly FieldKeyEntry[];
  /** headed sections, for a field with many marks. */
  sections?: readonly FieldKeySection[];
  hint?: string;
}) {
  const [open, setOpen] = useState(false);
  const [maxHeight, setMaxHeight] = useState<number>();
  const root = useRef<HTMLDivElement>(null);
  const button = useRef<HTMLButtonElement>(null);
  const id = useId();

  // the card opens above the bar and scrolls within the space there.
  useLayoutEffect(() => {
    if (!open) return;
    const fit = () => {
      const bounds = root.current?.getBoundingClientRect();
      if (bounds) setMaxHeight(Math.max(120, bounds.top - 24));
    };
    fit();
    window.addEventListener("resize", fit);
    return () => window.removeEventListener("resize", fit);
  }, [open]);

  useEffect(() => {
    if (!open) return;
    const onPointerDown = (event: PointerEvent) => {
      if (event.target instanceof Node && root.current?.contains(event.target)) return;
      setOpen(false);
    };
    document.addEventListener("pointerdown", onPointerDown, true);
    return () => document.removeEventListener("pointerdown", onPointerDown, true);
  }, [open]);

  return <div ref={root} className="field-key"
    onKeyDown={(event) => {
      if (!open) return;
      // keep the card's keys local without cancelling native scrolling or focus movement.
      event.stopPropagation();
      if (event.key !== "Escape") return;
      event.preventDefault();
      setOpen(false); button.current?.focus();
    }}>
    <button ref={button} type="button" className="field-float__button" aria-expanded={open} aria-controls={id} aria-label="Field key"
      title="Key" onClick={() => setOpen((value) => !value)}><Icon name="legend" /></button>
    {open && <div id={id} className="field-key__panel" role="dialog" aria-label="Field key" data-sections={sections ? "true" : undefined}
      style={{ maxHeight }} tabIndex={0}>
      <h3 className="field-key__title">Key</h3>
      {entries && <Entries entries={entries} />}
      {sections && <div className="field-key__sections">
        {sections.map((section) => <section key={section.heading} className="field-key__section" aria-label={section.heading}>
          <h4 className="field-key__heading">{section.heading}</h4>
          <Entries entries={section.entries} />
        </section>)}
      </div>}
      {hint && <p className="field-key__hint">{hint}</p>}
    </div>}
  </div>;
}
