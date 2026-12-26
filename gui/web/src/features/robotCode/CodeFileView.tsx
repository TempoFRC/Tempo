import { useMemo, useRef, useState } from "react";
import { Button } from "../../components/Button";
import { Icon } from "../../components/Icon";
import { InfoHint } from "../../components/InfoHint";
import { SourceEditor } from "../../components/code/SourceEditor";
import type { SyntaxLanguage } from "../../components/code/SyntaxCode";
import { useCopyText } from "../../components/code/useCopyText";
import type { Lang } from "../../planner/types";
import { usePracticeControl } from "../../tutorial/controlState";
import type { BindingsState, CardAction, CodeFile, ConstantsState, FileCard } from "./codeFiles";
import { bindingArea, blockLabel, blockRanges, constantArea, writtenArea, type CodeArea, type CommandChip } from "./codeRows";
import { gradleArea } from "./buildGradle";
import { useCodeScreenStore, type CodeFileId, type CodeView } from "./codeScreenStore";
import { placeOutline } from "./placeOutline";
import { isConstantsFile } from "./constantsFiles";
import { AnchoredPlace, MarkedPlace } from "./PlaceSlots";
import { blockRegions } from "./setupBlock";
import { useSettingsStore } from "../settings/settingsStore";
import { CodeDraftPanel } from "./CodeDraftPanel";
import { changedDraft, draftKey, generatedDraftText, useCodeDrafts } from "./codeDrafts";

/** where a blank generated file's content is made, behind its empty line's "?". */
const BLANK_FILE_HINT: Partial<Record<CodeFileId, string>> = {
  autos: "Make a path or an auto on Home.",
};

const TONE_CLASS = { danger: "danger", info: "info", accent: "accent", success: "success", muted: "muted" } as const;

export function EventCard({ card, busy, onAction }: { card: FileCard; busy: boolean; onAction: (action: CardAction) => void }) {
  return <div className="rcode-card" data-tone={TONE_CLASS[card.tone]} role={card.tone === "danger" ? "alert" : "status"}>
    <div className="rcode-card__title"><Icon name={card.icon} className="rcode-card__icon" /><span>{card.title}</span></div>
    {card.lines.map((line, index) => <p key={index} className="rcode-card__line">
      {line.key && <span className="rcode-muted">{line.key} </span>}{line.text}
    </p>)}
    {card.actions.length > 0 && <div className="rcode-card__actions">
      {card.actions.map((action) => <Button key={action.id + (action.doc?.id ?? "")} size="sm" variant={action.primary ? "primary" : "default"}
        title={action.title} data-tutorial={action.tutorial} disabled={busy || action.disabled} onClick={() => onAction(action)}>{action.label}</Button>)}
    </div>}
  </div>;
}

/** a code area: read-only source with its diff drawn over it. */
export function CodeAreaView({ area, language, label }: { area: CodeArea; language: SyntaxLanguage; label: string }) {
  return <SourceEditor value={area.text} onChange={() => {}} readOnly softWrap autoHeight ariaLabel={label} language={language} diff={area.diff} />;
}

function PlaceView({ file, lang, onDone }: { file: CodeFile; lang: Lang; onDone: () => void }) {
  const anchored = useSettingsStore((state) => state.newCodeTracking);
  if (file.whole) {
    return <div className="rcode-place">
      <div className="rcode-card rcode-place__whole">
        <span className="rcode-card__title">Tempo owns all of {file.name}</span>
        <p className="rcode-card__line rcode-muted">Tempo writes every line of this file, so there is nothing to place. To move this code, stop writing the file, then create or add to another.</p>
        <div><Button size="sm" onClick={onDone}>Back to changes</Button></div>
      </div>
    </div>;
  }
  // a config or waypoints block the file holds between Tempo's markers moves from here; one the first write has yet to add shows where that puts it.
  const markedId = file.generated?.id === "setup" ? "config" : file.generated?.id === "poses" ? "poses" : null;
  if (markedId && (file.before === null || blockRegions(file.before, lang, markedId).block)) {
    return <MarkedPlace file={file} lang={lang} id={markedId} onDone={onDone} />;
  }
  // the spots come from a robot project read with New code tracking on.
  if (anchored && (file.spot || file.lost || file.unplaced)) return <AnchoredPlace file={file} lang={lang} onDone={onDone} />;
  const text = file.after ?? "";
  const ranges = blockRanges(text, file.slices ?? []);
  const main = ranges.find((range) => !range.slice.id.endsWith("imports"));
  const imports = ranges.some((range) => range.slice.id.endsWith("imports"));
  const label = main ? blockLabel(main.slice.id, lang, file.generated?.destination.spot) : null;
  const rows = main ? placeOutline(text, lang, [{ first: main.start, last: main.end, key: "main" }],
    imports ? `Tempo's ${lang === "cpp" ? "includes go" : "imports go"} here on their own` : undefined) : [];
  const blockLines = main ? main.end - main.start + 1 : 0;
  const snippet = main?.slice.text.split("\n").find((line) => line.trim())?.trim() ?? "";
  // the config and the waypoints sit between comment markers; the autos carry none.
  const marked = main?.slice.id === "config" || main?.slice.id === "poses";
  const meta = marked ? `${blockLines} lines` : `${file.generated?.pathLinks?.length ?? 0} paths · ${blockLines} lines`;
  const spot = label ? label.where[0].toUpperCase() + label.where.slice(1) : "";
  return <div className="rcode-place" role="region" aria-label="Place Tempo's code">
    <div className="rcode-place__head">
      <span className="rcode-place__title">Where {label?.title ?? "Tempo's code"} goes in {file.name}</span>
      <span className="rcode-muted">{marked ? "Tempo finds it by its tempo:begin and tempo:end comments." : "Nothing is added to your file to mark it."}</span>
    </div>
    {!main ? <p className="rcode-muted">Tempo's block appears here once the file can be read.</p>
      : <div className="rcode-outline" role="list" aria-label={`Outline of ${file.name}`}>
        {rows.map((row, index) => {
          const indent = { paddingLeft: 16 + 28 * row.depth };
          if (row.kind === "code") return <div key={index} className="rcode-outline__code" role="listitem" style={indent}>{row.text}</div>;
          if (row.kind === "fixed") return <div key={index} className="rcode-outline__code" role="listitem" style={indent}>
            <span>{row.text}</span><span className="rcode-chip" data-tone="accent">{row.note}</span></div>;
          return <div key={index} className="rcode-outline__block" role="listitem" style={{ marginLeft: 16 + 28 * row.depth }}>
            <div className="rcode-outline__block-head">
              <Icon name="grip" size={14} className="rcode-accent" />
              <b>{label?.title}</b>
              <span className="rcode-muted">{meta}</span>
              <span className="rcode-spacer" />
              <span className="rcode-chip" data-tone="success">Here now</span>
            </div>
            <code className="rcode-outline__snippet">{snippet}</code>
            <span className="rcode-muted">{spot}</span>
          </div>;
        })}
      </div>}
    <div className="rcode-place__foot">
      <Button variant="primary" onClick={onDone}>Done</Button>
    </div>
  </div>;
}

/** chips on the autos file's lines that use a command Library lacks, or one Tempo can mark. */
function autosChips(bindings: BindingsState, onChip: (action: CardAction) => void): CommandChip[] {
  const missing = bindings.found.filter((entry) => entry.spotted && !entry.inLibrary && !entry.unusable).map((entry): CommandChip => ({
    name: entry.name, call: !!entry.call, label: `Add ${entry.name} to Library`,
    title: `Library gets a ${entry.name} command that points at this ${entry.call ? "method" : "field"}`,
    onClick: () => onChip({ id: "add-library", label: "", name: entry.name }) }));
  const marks = bindings.markable.map((entry): CommandChip => ({ name: entry.name, call: entry.call, label: "Mark it @TempoCommand",
    title: `Adds @TempoCommand to ${entry.name} and keeps a backup`, onClick: () => onChip({ id: "mark-command", label: "", name: entry.name }) }));
  return [...missing, ...marks];
}

/**
 * The center of the Code screen for one row. A file: its path and what Tempo
 * does with it, the view switch, the event that needs attention, then its
 * code as an inline diff, or where Tempo's block sits (Place). Code that is
 * only shown: what it is, Copy and its code.
 */
export function CodeFileView({ file, lang, desktop, browser = false, busy, bindings, constants, onAction, onApplied }: {
  file: CodeFile; lang: Lang; desktop: boolean; busy: boolean;
  /** the browser build: the generated code alone, with nothing in a robot file to compare or place it against. */
  browser?: boolean;
  bindings: BindingsState | null; constants: readonly ConstantsState[];
  onAction: (action: CardAction) => void;
  onApplied?: () => void;
}) {
  const view = useCodeScreenStore((state) => state.view);
  const unfolded = useCodeScreenStore((state) => !!state.unfolded[file.id]);
  const placeable = file.group === "writes" && file.id !== "gradle" && !file.copyOnly;
  // code that is only shown has no file to diff against or place a block in.
  const plain = browser || !!file.copyOnly;
  const shown: CodeView = plain ? "whole" : view === "place" && !placeable ? "changes" : view;
  const setView = useCodeScreenStore((state) => state.setView);
  const scope = draftKey(file);
  const [editingScope, setEditingScope] = useState<string | null>(null);
  const draft = useCodeDrafts((state) => state.drafts[scope]);
  const source = generatedDraftText(file);
  const generated = source ?? draft?.base ?? null;
  const editing = editingScope === scope && generated !== null;
  const draftChanged = changedDraft(draft, source);
  const copyText = editing || draftChanged ? draft?.text ?? generated : file.after ?? file.before;
  const copy = useCopyText(copyText);
  const copyControl = usePracticeControl<HTMLButtonElement>({ active: copy.copied });
  const folded = shown === "changes" && !unfolded;
  // one callback per file, so the editor's fold and band rows are redrawn only when the file changes.
  const onUnfold = useMemo(() => () => useCodeScreenStore.getState().unfold(file.id), [file.id]);
  const onPlace = useMemo(() => () => setView("place"), [setView]);
  // chips call the latest handler, so the code area is built again only when what it shows changes.
  const latest = useRef(onAction);
  latest.current = onAction;
  const onChip = useMemo(() => (action: CardAction) => latest.current(action), []);
  const chips = useMemo(() => file.id === "autos" && bindings ? autosChips(bindings, onChip) : undefined, [file.id, bindings, onChip]);
  const area: CodeArea | null = useMemo(() => {
    if (file.id === "bindings") return bindings?.found.length ? bindingArea(bindings, lang, onChip) : null;
    if (isConstantsFile(file.id)) {
      const state = constants.find((entry) => entry.path === file.location?.path);
      return file.before !== null ? constantArea(file.before, state?.names ?? []) : null;
    }
    if (file.id === "gradle") return gradleArea(file);
    return writtenArea(file, lang, folded, onUnfold, onPlace, chips);
  }, [file, bindings, constants, lang, folded, onUnfold, onPlace, onChip, chips]);
  const views: { value: CodeView; label: string; title?: string }[] = [{ value: "changes", label: "Changes" }, { value: "whole", label: "Whole file" },
    ...placeable ? [{ value: "place" as const, label: "Place", title: "See where Tempo's code goes in this file" }] : []];
  const blank = (file.after ?? file.before)?.trim() === "";
  const empty = !area ? file.id === "bindings" ? "Nothing found in the robot project"
    : desktop && file.after === null && file.before === null ? file.card ? "" : "Reading the robot project…" : "Nothing to show"
    : blank ? "Nothing to generate yet" : null;
  const emptyHint = blank ? BLANK_FILE_HINT[file.id] : undefined;
  return <div className="rcode-file">
    <div className="rcode-file__bar">
      <span className="rcode-file__path">
        {file.copyOnly ? <span className="rcode-file__name">{file.name}</span>
          : <span><span className="rcode-muted rcode-mono">{file.dir}</span><span className="rcode-mono rcode-file__name">{file.name}</span></span>}
      </span>
      <span className="rcode-spacer" />
      {!editing && shown !== "place" && !plain && <span className="rcode-legend" aria-hidden="true">
        <span><b className="rcode-mono" data-tone="success">+</b><span className="rcode-muted">Tempo will add</span></span>
        <span><b className="rcode-mono" data-tone="danger">{"−"}</b><span className="rcode-muted">Tempo will remove</span></span>
        <span><i className="rcode-legend__bar" /><span className="rcode-muted">Tempo's block</span></span>
      </span>}
      {!editing && !plain && <div className="rcode-views" role="group" aria-label="View">
        {views.map((entry) => <button key={entry.value} type="button" aria-pressed={shown === entry.value}
          title={entry.title} onClick={() => setView(entry.value)}>{entry.label}</button>)}
      </div>}
      {!editing && generated !== null && <Button size="sm" onClick={() => setEditingScope(scope)}>
        {draftChanged ? "Edit draft" : "Edit code"}
      </Button>}
      {(editing || shown !== "place") && <Button ref={copyControl} size="sm" data-tutorial="code-file-copy" disabled={!copyText?.trim()}
        onClick={() => void copy.copy()}>{copy.copied ? "Copied" : editing || draftChanged ? "Copy draft" : "Copy"}</Button>}
    </div>
    {copy.error && <p className="rcode-error" role="alert">{copy.error}</p>}
    {!editing && shown !== "place" && file.card && <div className="rcode-file__card"><EventCard card={file.card} busy={busy} onAction={onAction} /></div>}
    {editing && generated !== null ? <CodeDraftPanel key={scope} file={file} generated={generated} available={source !== null}
      scope={scope} draft={draft} onClose={() => setEditingScope(null)}
      onApplied={() => { setEditingScope(null); onApplied?.(); }} />
      : shown === "place" ? <PlaceView file={file} lang={lang} onDone={() => setView("changes")} />
      : <div className="rcode-file__code">
        {empty !== null ? empty && <p className="rcode-muted rcode-file__empty">{empty}{emptyHint && <InfoHint text={emptyHint} />}</p>
          : <CodeAreaView area={area!} language={file.language} label={`${file.name} code`} />}
      </div>}
  </div>;
}
