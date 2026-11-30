import { usePracticeControl } from "../../tutorial/controlState";
import { useMeasurements } from "../../units/useMeasurements";
import { formatQuantityText, SI_UNITS } from "../../units/measurements";
import { useId, useLayoutEffect, useRef, useState, type CSSProperties } from "react";
import { REFERENCE, REFERENCE_GROUPS, type RefSection } from "./toml/packReference";
import { Button } from "../../components/Button";
import { SearchInput } from "../../components/form/SearchInput";
import { ResizeDivider, usePanelWidth } from "../../components/layout/ResizeDivider";
import { SyntaxCode } from "../../components/code/SyntaxCode";
import { SyntaxText } from "../../components/code/SyntaxText";
import "./packReference.css";

// REFERENCE is static, so each topic's searchable text is built once.
const HAYSTACK = new Map(REFERENCE.map((section) => [section.id,
  [section.label, section.title, section.group, formatQuantityText(section.blurb, SI_UNITS), section.snippet,
    ...(section.notes ?? []), ...(section.keys ?? []).flatMap((key) => [key.key, key.type, key.what])].join(" ").toLowerCase()]));

function matches(section: RefSection, terms: string[]): boolean {
  const text = HAYSTACK.get(section.id) ?? "";
  return terms.every((term) => text.includes(term));
}

/**
 * The pack format reference. Search sits on top; Browse topics swaps the
 * article for the topic index. Insert example puts a topic's example at the
 * TOML caret, and is absent without `onInsert`.
 */
export function PackReference({ onInsert }: { onInsert?: (text: string) => void }) {
  const measure = useMeasurements();
  const [query, setQuery] = useState("");
  const [selectedId, setSelectedId] = useState(REFERENCE[0].id);
  const [browsing, setBrowsing] = useState(false);
  const topicPanel = usePanelWidth("game-pack-topics");
  const workspaceRef = useRef<HTMLDivElement>(null);
  const indexRef = useRef<HTMLElement>(null);
  const topicId = useId(), navigationId = useId();
  const heading = useRef<HTMLHeadingElement>(null);
  const browseButton = useRef<HTMLButtonElement>(null);
  usePracticeControl({ open: browsing }, browseButton);
  const focusTopic = useRef(false);
  const terms = query.trim().toLowerCase().split(/\s+/).filter(Boolean);
  const filtered = REFERENCE.filter((section) => matches(section, terms));
  const selected = filtered.find((section) => section.id === selectedId) ?? filtered[0];

  useLayoutEffect(() => {
    if (focusTopic.current) { heading.current?.focus(); focusTopic.current = false; }
  }, [selected?.id, browsing]);

  const selectTopic = (id: string) => {
    focusTopic.current = browsing;
    setSelectedId(id);
    setBrowsing(false);
  };

  return <div className="pack-reference" onKeyDown={(event) => {
    if (event.key === "Escape" && browsing) {
      event.preventDefault(); event.stopPropagation();
      setBrowsing(false); browseButton.current?.focus();
    }
  }}>
    <div className="pack-reference__search">
      <SearchInput aria-label="Search reference" placeholder="Search topics or keys" value={query} width={1000}
        onChange={(next) => { setQuery(next); if (next.trim()) setBrowsing(true); }} />
    </div>
    <div className="pack-reference__bar">
      <button ref={browseButton} type="button" className="pack-reference__browse" aria-controls={navigationId}
        aria-expanded={browsing} onClick={() => setBrowsing((open) => !open)}>
        {browsing ? "Back to topic" : "Browse topics"}
      </button>
      <span className="pack-reference__current">{selected?.title.startsWith("[") ? selected.title : selected?.label ?? "No matching topics"}</span>
    </div>
    <div ref={workspaceRef} className={`pack-reference__workspace${browsing ? " pack-reference__workspace--browsing" : ""}`}
      style={{ "--saved-topic-width": topicPanel.width === undefined ? undefined : `${topicPanel.width}px` } as CSSProperties}>
      <aside ref={indexRef} className="pack-reference__index" id={navigationId}>
        <div className="pack-reference__search-status">
          <span role="status">{filtered.length} {filtered.length === 1 ? "topic" : "topics"}</span>
          {query && <button type="button" onClick={() => setQuery("")}>Clear search</button>}
        </div>
        <nav aria-label="Reference topics" className="pack-reference__topics">
          {REFERENCE_GROUPS.map((group) => {
            const topics = filtered.filter((section) => section.group === group);
            return topics.length > 0 && <div key={group} className="pack-reference__group">
              <h3>{group}</h3>
              {topics.map((section) => <button key={section.id} type="button" data-topic-id={section.id}
                aria-current={section.id === selected?.id ? "true" : undefined}
                onClick={() => selectTopic(section.id)}>{section.label}</button>)}
            </div>;
          })}
          {filtered.length === 0 && <p className="pack-reference__empty">No matching topics</p>}
        </nav>
        <ResizeDivider panelRef={indexRef} containerRef={workspaceRef} side="right" minWidth={150} maxWidth={320}
          reserveWidth={380} label="Reference topics width" value={topicPanel.width}
          onResize={topicPanel.resize} onCommit={topicPanel.commit} onReset={topicPanel.reset}
          className="pack-reference__topic-resize" />
      </aside>
      {selected ? <article key={selected.id} className="pack-reference__article" aria-labelledby={topicId}>
        <header className="pack-reference__heading">
          <span className="pack-reference__category">{selected.group}</span>
          <h3 ref={heading} id={topicId} tabIndex={-1}>{selected.label}</h3>
          {selected.title.startsWith("[") && <SyntaxCode code={selected.title} language="toml" />}
          <p><SyntaxText text={measure.text(selected.blurb)} language="toml" /></p>
        </header>
        {selected.keys && <section className="pack-reference__fields" aria-label={`${selected.label} fields`}>
          <h4>Fields</h4>
          <dl>{selected.keys.map((key) => <div key={key.key} className="pack-reference__field">
            <dt><SyntaxCode code={key.key} language="toml" /><span className={key.required ? "pack-reference__required" : "pack-reference__optional"}>{key.required ? "Required" : "Optional"}</span></dt>
            <dd className="pack-reference__type">{key.type}</dd>
            <dd className="pack-reference__definition"><SyntaxText text={key.what} language="toml" /></dd>
          </div>)}</dl>
        </section>}
        {selected.snippet && <section className="pack-reference__example" aria-label={`${selected.label} example`}>
          <h4>TOML example</h4>
          <pre tabIndex={0} aria-label={`${selected.label} TOML example`}><SyntaxCode code={selected.snippet} language="toml" /></pre>
          {onInsert && <Button size="sm" aria-label={`Insert ${selected.label.toLowerCase()} example`}
            title="Insert at the TOML caret"
            onClick={() => onInsert(selected.snippet!)}>Insert example</Button>}
        </section>}
        {selected.notes && <section className="pack-reference__notes" aria-label={`${selected.label} rules`}>
          <h4>Rules &amp; behavior</h4>
          <ul>{selected.notes.map((note) => <li key={note}><SyntaxText text={note} language="toml" /></li>)}</ul>
        </section>}
      </article> : <div className="pack-reference__article pack-reference__blank" />}
    </div>
  </div>;
}
