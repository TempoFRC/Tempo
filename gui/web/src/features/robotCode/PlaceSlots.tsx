// Place for a block in a team file: the spots it can go, listed in the
// file's outline by the code beside them. The autos, with New code tracking
// on, move on the next write, and when Tempo can't find them Place lists the
// code that looks like them and the spots to place them again. A config or
// waypoints block between Tempo's markers moves at once.
import { useMemo, useState } from "react";
import { capital } from "../../vocabulary/text";
import { Button } from "../../components/Button";
import { Icon } from "../../components/Icon";
import type { Lang } from "../../planner/types";
import { locatePlainSource, type BlockAnchor, type PlainRegion } from "../sync/plainSource";
import { blockSlots, sameSpot, type BlockSlot } from "../sync/sourceDestinations";
import { lostCandidates, slotOptions, spotWords, withoutBlock } from "./blockPlacement";
import type { CodeFile } from "./codeFiles";
import { blockLabel } from "./codeRows";
import { placeOutline, type OutlineRow } from "./placeOutline";
import { choosePlace, moveMarkedBlock, placeAgain, pointToBlock } from "./placeActions";
import { blockRegions, blockSpots, type MarkedBlock } from "./setupBlock";
import { trackingKey, writtenFile } from "./writtenFiles";

const lineOf = (text: string, offset: number) => text.slice(0, offset).split("\n").length;
const slotDepth = (slot: BlockSlot) => slot.anchor.region === "constructor" ? 2 : 1;

function blanked(text: string, regions: readonly PlainRegion[]): string {
  return regions.reduce((source, region) => source.slice(0, region.start) + source.slice(region.start, region.end).replace(/[^\r\n]/g, " ") + source.slice(region.end), text);
}

export function Outline({ name, rows, render }: { name: string; rows: OutlineRow[]; render: (row: Extract<OutlineRow, { key: string }>) => React.ReactNode }) {
  return <div className="rcode-outline" role="list" aria-label={`Outline of ${name}`}>
    {rows.map((row, index) => {
      const indent = { paddingLeft: 16 + 28 * row.depth };
      if (row.kind === "code") return <div key={index} className="rcode-outline__code" role="listitem" style={indent}>{row.text}</div>;
      if (row.kind === "fixed") return <div key={index} className="rcode-outline__code" role="listitem" style={indent}>
        <span>{row.text}</span><span className="rcode-chip" data-tone="accent">{row.note}</span></div>;
      return <div key={`${row.kind}-${row.key}`} role="listitem" style={{ marginLeft: 16 + 28 * row.depth }}>{render(row)}</div>;
    })}
  </div>;
}

function SlotButton({ slot, now, action, onClick }: { slot: BlockSlot; now?: BlockAnchor; action: string; onClick: () => void }) {
  const here = sameSpot(slot.anchor, now);
  return <button type="button" className="rcode-outline__slot" disabled={!!slot.invalid} title={slot.invalid ?? undefined}
    aria-label={slot.invalid ? `${slot.label}. ${slot.invalid}` : `${action} · ${slot.label}`} onClick={onClick}>
    {slot.invalid ? <><Icon name="close" size={13} /><span>{slot.invalid}</span></>
      : <><Icon name="plus" size={13} /><b>{action}</b><span>· {slot.label}{here ? " · where it is now" : ""}</span></>}
  </button>;
}

/** Place for a file whose block Tempo tracks with anchors: a spot to move it to, or where it is when Tempo lost it. */
export function AnchoredPlace({ file, lang, onDone }: { file: CodeFile; lang: Lang; onDone: () => void }) {
  return file.lost || file.unplaced && !file.spot ? <PointPlace file={file} lang={lang} onDone={onDone} />
    : <SlotPlace file={file} lang={lang} onDone={onDone} />;
}

function SlotPlace({ file, lang, onDone }: { file: CodeFile; lang: Lang; onDone: () => void }) {
  const text = file.after ?? "";
  const className = file.generated?.destination.className;
  // the spot picked, kept by its anchor so a refreshed list of spots finds it again, or drops it when it is gone.
  const [picked, setPicked] = useState<BlockAnchor | null>(null);
  const [busy, setBusy] = useState(false);
  const [error, setError] = useState<string | null>(null);
  const model = useMemo(() => {
    let regions: PlainRegion[] = [];
    try { regions = locatePlainSource(text, lang, file.slices ?? []).regions; } catch { return null; }
    const main = regions.find((region) => region.id === "autos");
    if (!main) return null;
    const slots = blockSlots(blanked(text, regions.filter((region) => region.id === "autos" || region.id === "autos-call")), lang,
      slotOptions(lang, className, main.body));
    const own = slots.findIndex((slot) => slot.anchor.region === "method" ? sameSpot(slot.anchor, file.spot?.next)
      : slot.gap.start <= main.start && main.end <= slot.gap.end);
    const imports = regions.some((region) => region.id.endsWith("imports") && region.end > region.start);
    const rows = placeOutline(text, lang, [{ first: lineOf(text, main.start), last: lineOf(text, Math.max(main.start, main.end - 1)), key: "main" }],
      imports ? `Tempo's ${lang === "cpp" ? "includes go" : "imports go"} here on their own` : undefined,
      slots.flatMap((slot, index) => index === own ? [] : [{ line: lineOf(text, slot.offset), depth: slotDepth(slot), key: String(index) }]));
    return { main, slots, own, rows };
  }, [text, lang, file.slices, file.spot, className]);
  const label = blockLabel("autos", lang, file.generated?.destination.spot);
  const now = file.spot?.now, next = file.spot?.next;
  if (!model) {
    return <div className="rcode-place" role="region" aria-label="Place Tempo's code">
      <div className="rcode-place__head"><span className="rcode-place__title">Where {label.title} goes in {file.name}</span></div>
      <p className="rcode-muted">Tempo's block appears here once the file can be read.</p>
      <div className="rcode-place__foot"><Button onClick={onDone}>Back to changes</Button></div>
    </div>;
  }
  const { main, slots, own, rows } = model;
  const found = picked ? slots.findIndex((slot) => sameSpot(slot.anchor, picked)) : -1;
  const chosen = found >= 0 ? found : null;
  const setChosen = (index: number | null) => setPicked(index === null ? null : slots[index].anchor);
  const target = chosen !== null ? slots[chosen].anchor : next;
  const targetLabel = chosen !== null ? slots[chosen].label : own >= 0 ? slots[own].label : capital(spotWords(next, lang) ?? "where it is now");
  const moves = !sameSpot(target, now);
  const lines = main.body.replace(/\r?\n$/, "").split(/\r\n|\n|\r/).length;
  const meta = `${file.generated?.pathLinks?.length ?? 0} paths · ${lines} lines`;
  const snippet = main.body.split(/\r\n|\n|\r/).find((line) => line.trim())?.trim() ?? "";
  const card = (where: string, moved: boolean) => <div className="rcode-outline__block" data-moved={moved || undefined}>
    <div className="rcode-outline__block-head">
      <Icon name="grip" size={14} className="rcode-accent" />
      <b>{label.title}</b>
      <span className="rcode-muted">{meta}</span>
      <span className="rcode-spacer" />
      <span className="rcode-chip" data-tone={moved ? "accent" : "success"}>{moved ? "Moves here" : "Here now"}</span>
    </div>
    <code className="rcode-outline__snippet">{snippet}</code>
    <span className="rcode-muted">{where}</span>
  </div>;
  const done = async () => {
    if (chosen === null || sameSpot(slots[chosen].anchor, next)) { onDone(); return; }
    setBusy(true); setError(null);
    try { await choosePlace(file.generated!, slots[chosen].anchor, now); onDone(); }
    catch (cause) { setError(cause instanceof Error ? cause.message : String(cause)); }
    finally { setBusy(false); }
  };
  return <div className="rcode-place" role="region" aria-label="Place Tempo's code">
    <div className="rcode-place__head">
      <span className="rcode-place__title">Where {label.title} goes in {file.name}</span>
      <span className="rcode-muted">Click a spot to move the block there. Nothing is added to your file to mark it.</span>
    </div>
    <Outline name={file.name} rows={rows} render={(row) => {
      if (row.kind === "block") {
        if (chosen === null || chosen === own) return card(targetLabel, !sameSpot(next, now));
        if (own >= 0) return <SlotButton slot={slots[own]} now={now} action="Put it here" onClick={() => setChosen(own)} />;
        // a spot no listed slot names stays offered as the block's current spot.
        return <button type="button" className="rcode-outline__slot" onClick={() => setChosen(null)}>
          <Icon name="plus" size={13} /><b>Put it here</b><span>· {capital(spotWords(next, lang) ?? "where it is")} · where it is now</span>
        </button>;
      }
      const index = Number(row.key);
      return chosen === index ? card(slots[index].label, !sameSpot(slots[index].anchor, now))
        : <SlotButton slot={slots[index]} now={now} action="Put it here" onClick={() => setChosen(index)} />;
    }} />
    {error && <p className="rcode-error" role="alert">{error}</p>}
    <div className="rcode-place__foot">
      <Button variant="primary" disabled={busy} onClick={() => void done()}>Done</Button>
      <Button disabled={busy} onClick={() => { setChosen(null); onDone(); }}>Cancel</Button>
      {moves && <span className="rcode-muted">Moving it rewrites {file.name} once. A backup is kept.</span>}
    </div>
  </div>;
}

function PointPlace({ file, lang, onDone }: { file: CodeFile; lang: Lang; onDone: () => void }) {
  const text = file.before ?? "";
  const className = file.generated?.destination.className;
  const [busy, setBusy] = useState(false);
  const [error, setError] = useState<string | null>(null);
  const model = useMemo(() => {
    const owned = file.location ? writtenFile(trackingKey(file.location.root, lang, file.location.path), "autos") : undefined;
    let others: PlainRegion[] = [];
    try { others = owned?.slices ? locatePlainSource(text, lang, withoutBlock(owned.slices)).regions : []; } catch { others = []; }
    const saved = owned?.slices?.find((slice) => slice.id === "autos")?.text ?? file.generated?.body ?? "";
    const candidates = lostCandidates(text, lang, others);
    const slots = blockSlots(blanked(text, []), lang, slotOptions(lang, className, saved));
    const rows = placeOutline(text, lang, candidates.map((range, index) => ({ first: lineOf(text, range.start), last: lineOf(text, Math.max(range.start, range.end - 1)), key: `c${index}` })),
      undefined, slots.map((slot, index) => ({ line: lineOf(text, slot.offset), depth: slotDepth(slot), key: `s${index}` })));
    return { candidates, slots, rows };
  }, [text, lang, file.location, file.generated, className]);
  const label = blockLabel("autos", lang, file.generated?.destination.spot);
  const act = async (work: () => Promise<void>) => {
    setBusy(true); setError(null);
    try { await work(); onDone(); }
    catch (cause) { setError(cause instanceof Error ? cause.message : String(cause)); }
    finally { setBusy(false); }
  };
  return <div className="rcode-place" role="region" aria-label="Point to Tempo's code">
    <div className="rcode-place__head">
      {file.lost ? <>
        <span className="rcode-place__title">Point to {label.title} in {file.name}</span>
        <span className="rcode-muted">Tempo can't find its block. Choose where it is now, or a spot to place it again.</span>
      </> : <>
        <span className="rcode-place__title">Where {label.title} goes in {file.name}</span>
        <span className="rcode-muted">{file.unplaced}</span>
      </>}
    </div>
    <Outline name={file.name} rows={model.rows} render={(row) => {
      if (row.kind === "block") {
        const range = model.candidates[Number(row.key.slice(1))];
        const first = text.slice(range.start, range.end).split(/\r\n|\n|\r/).find((line) => line.trim())?.trim() ?? "";
        return <div className="rcode-outline__candidate">
          <Icon name="search" size={14} />
          <span className="rcode-outline__candidate-text"><b>Looks like {label.title}</b><code className="rcode-outline__snippet">{first}</code></span>
          <Button size="sm" variant="primary" disabled={busy} onClick={() => void act(() => pointToBlock(file.generated!, range, text))}>It's here</Button>
        </div>;
      }
      const slot = model.slots[Number(row.key.slice(1))];
      return <SlotButton slot={slot} action="Place it again here" onClick={() => void act(() => placeAgain(file.generated!, slot.anchor, slot.label))} />;
    }} />
    {!model.candidates.length && <p className="rcode-muted">Nothing in {file.name} reads as {label.title}.</p>}
    {error && <p className="rcode-error" role="alert">{error}</p>}
    <div className="rcode-place__foot">
      <Button disabled={busy} onClick={onDone}>Back to changes</Button>
      <span className="rcode-muted">Placing it again adds Tempo's code at that spot on the next write. A backup is kept.</span>
    </div>
  </div>;
}

/**
 * Place for a config or waypoints block: the spots between the members of
 * the file's classes (Python: the statements of the module), with the block
 * where it is now. Choosing another spot and confirming moves the block
 * there at once.
 */
export function MarkedPlace({ file, lang, id, onDone }: { file: CodeFile; lang: Lang; id: MarkedBlock; onDone: () => void }) {
  const text = file.before ?? "";
  // the spot picked, kept by its line and class so a file read again finds it, or drops it when it is gone.
  const [picked, setPicked] = useState<{ line: number; className?: string } | null>(null);
  const [busy, setBusy] = useState(false);
  const [error, setError] = useState<string | null>(null);
  const model = useMemo(() => {
    const spots = blockSpots(text, lang, id);
    const { block, imports } = blockRegions(text, lang, id);
    if (!spots || !block) return null;
    const rows = placeOutline(spots.stripped, lang, [], imports ? `Tempo's ${lang === "cpp" ? "includes go" : "imports go"} here on their own` : undefined,
      [...spots.slots.map((slot, index) => ({ line: slot.line + 1, depth: slot.depth + 1, key: String(index) })),
        ...(spots.own < 0 ? [{ line: spots.line + 1, depth: 1, key: "own" }] : [])]);
    const body = block.body.replace(/\r?\n$/, "").split(/\r\n|\n|\r/);
    return { ...spots, rows, lines: body.length, snippet: body.find((line) => line.trim())?.trim() ?? "" };
  }, [text, lang, id]);
  const label = blockLabel(id, lang);
  if (!model) {
    return <div className="rcode-place" role="region" aria-label="Place Tempo's code">
      <div className="rcode-place__head"><span className="rcode-place__title">Where {label.title} goes in {file.name}</span></div>
      <p className="rcode-muted">Tempo's block appears here once the file can be read.</p>
      <div className="rcode-place__foot"><Button onClick={onDone}>Back to changes</Button></div>
    </div>;
  }
  const { slots, own, rows } = model;
  const found = picked ? slots.findIndex((slot) => slot.line === picked.line && slot.className === picked.className) : -1;
  const chosen = found >= 0 && found !== own ? found : null;
  const card = (where: string, moved: boolean) => <div className="rcode-outline__block" data-moved={moved || undefined}>
    <div className="rcode-outline__block-head">
      <Icon name="grip" size={14} className="rcode-accent" />
      <b>{label.title}</b>
      <span className="rcode-muted">{model.lines} lines</span>
      <span className="rcode-spacer" />
      <span className="rcode-chip" data-tone={moved ? "accent" : "success"}>{moved ? "Moves here" : "Here now"}</span>
    </div>
    <code className="rcode-outline__snippet">{model.snippet}</code>
    <span className="rcode-muted">{where}</span>
  </div>;
  const done = async () => {
    if (chosen === null) { onDone(); return; }
    setBusy(true); setError(null);
    try { await moveMarkedBlock(file.generated!, slots[chosen], text); setPicked(null); onDone(); }
    catch (cause) { setError(cause instanceof Error ? cause.message : String(cause)); }
    finally { setBusy(false); }
  };
  return <div className="rcode-place" role="region" aria-label="Place Tempo's code">
    <div className="rcode-place__head">
      <span className="rcode-place__title">Where {label.title} goes in {file.name}</span>
      <span className="rcode-muted">Click a spot to move the block there. Tempo finds it by its tempo:begin and tempo:end comments.</span>
    </div>
    <Outline name={file.name} rows={rows} render={(row) => {
      const index = row.key === "own" ? own : Number(row.key);
      const where = row.key === "own" ? capital(label.where) : slots[index].label;
      if (row.key === "own" || index === own) {
        return chosen === null ? card(where, false)
          : <button type="button" className="rcode-outline__slot" aria-label={`Put it here · ${where} · where it is now`} onClick={() => setPicked(null)}>
            <Icon name="plus" size={13} /><b>Put it here</b><span>· {where} · where it is now</span>
          </button>;
      }
      return chosen === index ? card(where, true)
        : <button type="button" className="rcode-outline__slot" aria-label={`Put it here · ${where}`}
          onClick={() => setPicked({ line: slots[index].line, className: slots[index].className })}>
          <Icon name="plus" size={13} /><b>Put it here</b><span>· {where}</span>
        </button>;
    }} />
    {error && <p className="rcode-error" role="alert">{error}</p>}
    <div className="rcode-place__foot">
      <Button variant="primary" disabled={busy} onClick={() => void done()}>Done</Button>
      <Button disabled={busy} onClick={() => { setPicked(null); onDone(); }}>Cancel</Button>
      {chosen !== null && <span className="rcode-muted">Moving it rewrites {file.name} once. A backup is kept.</span>}
    </div>
  </div>;
}
