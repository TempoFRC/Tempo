import { usePracticeControl } from "../../tutorial/controlState";
import type { QuantityText } from "../../units/measurements";
import { useMeasurements } from "../../units/useMeasurements";
// the one view of generated code. A bar names the code or picks its language
// and holds Copy and Save file; a line under it says where the code goes in
// robot code. Path and auto chains are editable; every other block is
// read-only. A chain with a scaffold keeps the complete file behind a
// disclosure, with the options for what it includes.
import { Select } from "../form/Select";
import { Button } from "../Button";
import { CodeEditor } from "./CodeEditor";
import { SourceEditor } from "./SourceEditor";
import { SyntaxText } from "./SyntaxText";
import { Toggle } from "../form/Toggle";
import { memo, useId, useState, type ReactNode } from "react";
import type { Lang } from "../../planner/types";
import type { WpilibYear } from "../../code/wpilibNames";
import "./codeView.css";

export interface CodeViewRegion { kind: "scaffold" | "authored"; text: string }
/** One labelled definition in a document's code. An existing block is a single row naming where it already is. */
export interface CodeDisplayBlock { label?: string; note?: ReactNode; text: string; authored?: boolean; existing?: boolean }
export interface CodeViewIssue { message: QuantityText; path?: string; line?: number; action?: "robot-config" | "commands" | "sensors"; fix?: () => void }

export interface CodeViewProps {
  lang: Lang;
  /** shows the language picker in the bar; a page that sets one language for several blocks leaves it out. */
  onLang?: (lang: Lang) => void;
  year?: WpilibYear;
  onYear?: (year: WpilibYear) => void;
  /** the definitions shown in order, as one card; replaces the Full file fold. */
  blocks?: readonly CodeDisplayBlock[];
  saveLabel?: string;
  /** names the block in the bar, after the language picker when both are shown. */
  title?: ReactNode;
  /** where the code goes in robot code, shown directly under the bar. */
  where?: ReactNode;
  /** export preview; null while validation blocks generation. Editing remains available. */
  regions: CodeViewRegion[] | null;
  /** the user's buffer for the authored region (may differ from the emitted text while they type). */
  authored: string;
  onAuthoredChange?: (text: string) => void;
  /** parse error on the authored buffer, 0-based line relative to the region. */
  error?: { line: number; message: QuantityText } | null;
  activeLines?: { from: number; to: number } | null;
  revealLine?: number | null;
  onCursorLine?: (line: number) => void;
  issues?: readonly CodeViewIssue[];
  onIssueAction?: (path: string) => void;
  onCopy: () => void;
  /** names the Copy button for assistive technology when a page shows several blocks. */
  copyLabel?: string;
  /** Save file appears only for code that is a file of its own. */
  onSave?: () => void;
  copied?: boolean;
  /** why the last Copy or Save file did not finish; null once one succeeds. */
  saveError?: string | null;
  /** why Copy and Save file are off when the code itself is not at fault. */
  unavailable?: string | null;
  /** shown in place of the code when there is nothing to generate. */
  empty?: ReactNode;
  /** what editing the region changes: "auto" or "path". */
  noun?: string;
  readOnly?: boolean;
  readOnlyReason?: string;
  pending?: boolean;
  /** guidance for a new document or a saved structure that cannot be rendered. */
  guidance?: ReactNode;
  /** export status shown with the reference options. */
  note?: ReactNode;
  /** whether export includes referenced definitions that are not already in robot code. */
  includeReferences?: { checked: boolean; onChange: (on: boolean) => void; label: string; hint?: string };
  /** names the code for assistive technology; "<noun> code" when editable, else "Generated code". */
  codeLabel?: string;
  /** a test id for the outer element; "code-view" by default. */
  testId?: string;
}

const LANGS: { value: Lang; label: string }[] = [{ value: "java", label: "Java" }, { value: "python", label: "Python" }, { value: "cpp", label: "C++" }];

const ReadOnlyCode = memo(function ReadOnlyCode({ text, lang, testId, label = "Generated code", fitWidth, lineOffset }: { text: string; lang: Lang; testId?: string; label?: string; fitWidth?: boolean; lineOffset?: number }) {
  return (
    <div data-testid={testId}>
      <SourceEditor value={text} language={lang} ariaLabel={label} readOnly fitWidth={fitWidth} autoHeight lineOffset={lineOffset} onChange={() => {}} />
    </div>
  );
});

const NO_ISSUES: readonly CodeViewIssue[] = [];

export function CodeView(p: CodeViewProps) {
  const copyControl = usePracticeControl<HTMLButtonElement>({ active: !!p.copied });
  const measure = useMeasurements();
  const [fullOpen, setFullOpen] = useState(false);
  const issueId = useId(), errorId = useId(), reasonId = useId(), languageReasonId = useId(), whereId = useId();
  const issues = p.issues ?? NO_ISSUES;
  const error = p.error ?? null;
  // Unapplied text keeps its parser and export language until a parse succeeds.
  const languageHeld = error != null || !!p.pending;
  const languageName = LANGS.find((language) => language.value === p.lang)?.label ?? p.lang;
  const languageReason = languageHeld ? `${p.pending ? "Checking" : "Fix the"} ${languageName} code before changing languages.` : undefined;
  const empty = p.empty != null;
  const usable = p.regions != null && issues.length === 0 && error == null && !p.pending && !p.unavailable && !empty;
  const actions = p.onSave ? "Copy and Save file" : "Copy";
  const blockedReason = usable ? undefined : (error ? measure.text(error.message) : undefined) ?? (issues.map((issue) => measure.text(issue.message)).join("\n")
    || p.unavailable || (p.pending ? "Checking code…" : "No generated code"));
  const errorLine = error?.line ?? issues.find((issue) => issue.line != null)?.line ?? null;
  const invalid = error != null || issues.length > 0;
  const description = [error ? errorId : "", issues.length ? issueId : "", !usable && !invalid ? reasonId : ""].filter(Boolean).join(" ") || undefined;
  const hasScaffold = p.regions?.some((region) => region.kind === "scaffold" && region.text.trim() !== "");
  const authoredCode = (lineOffset: number) => <div data-testid="code-authored">
    {p.readOnly && p.readOnlyReason && <p className="cview__note">{p.readOnlyReason}</p>}
    {p.readOnly || !p.onAuthoredChange ? (
      <ReadOnlyCode text={p.authored} lang={p.lang} label={p.codeLabel} fitWidth lineOffset={lineOffset} />
    ) : (
      <CodeEditor ariaLabel={p.codeLabel ?? `${p.noun ?? "generated"} code`} value={p.authored} onChange={p.onAuthoredChange}
        ariaDescribedBy={description} ariaInvalid={invalid}
        language={p.lang} autoHeight softWrap lineOffset={lineOffset}
        errorLine={errorLine} activeLines={p.activeLines ?? null} revealLine={p.revealLine ?? null} onCursorLine={p.onCursorLine} />
    )}
    <p id={errorId} className={error ? "cview__error" : "cview__announcement"} role={error ? "alert" : undefined} aria-live="polite" aria-atomic="true">
      {error ? <><b>Line {error.line + 1 + lineOffset}:</b> <SyntaxText text={measure.text(error.message)} language={p.lang} /></>
        : usable && !p.readOnly && p.onAuthoredChange ? `Code valid. ${actions} available.` : null}
    </p>
  </div>;
  return (
    <div className={`cview${p.blocks ? " cview--document" : ""}`} data-testid={p.testId ?? "code-view"}>
      <div className="cview__bar">
        {p.onLang && <span className="cview__language" role="group" aria-label="Code language" tabIndex={languageHeld ? 0 : undefined}
          aria-describedby={languageHeld ? languageReasonId : undefined}>
          <Select aria-label="language" value={p.lang} options={LANGS} disabled={languageHeld}
            title={languageReason} aria-describedby={languageHeld ? languageReasonId : undefined}
            onChange={(v) => { if (!languageHeld) p.onLang?.(v as Lang); }} />
        </span>}
        {p.onYear && <Select aria-label="WPILib year" value={p.year ?? "2026"} options={["2026", "2027"]}
          disabled={languageHeld} onChange={(value) => p.onYear?.(value as WpilibYear)} />}
        {p.title && <span className="cview__title">{p.title}</span>}
        <span className="cview__bar-end" role="group" aria-label={usable ? "Code export" : "Code export unavailable"}
          tabIndex={usable ? undefined : 0} aria-describedby={description}>
          <span className="cview__status" role="status">{p.copied ? "Copied" : ""}</span>
          {p.saveError && <span className="cview__status cview__status--error" role="alert">{p.saveError}</span>}
          <Button ref={copyControl} data-tutorial="code-copy" size="sm" disabled={!usable} title={blockedReason}
            aria-label={p.copyLabel} aria-describedby={description} onClick={p.onCopy}>Copy</Button>
          {p.onSave && <Button size="sm" variant="primary" data-tutorial="code-save" disabled={!usable} title={blockedReason} aria-describedby={description} onClick={p.onSave}>{p.saveLabel ?? "Save file"}</Button>}
        </span>
      </div>
      {p.where && <p id={whereId} className="cview__where">{p.where}</p>}
      <div aria-live="polite" aria-atomic="true">
        {languageHeld && p.onLang && <p id={languageReasonId} className={`cview__export-reason${p.pending ? " cview__pending-reason" : ""}`}>{languageReason}</p>}
        {issues.length > 0 && <div id={issueId} className="cview__issues" data-testid="export-warning">
          <p className="cview__issues-title">{p.onSave ? "Export blocked" : "Copy blocked"}</p>
          {issues.map((issue, i) => (
            <p key={`${issue.path ?? ""}:${i}`} className="cview__issue">
              <span><SyntaxText text={measure.text(issue.message)} language={p.lang} /></span>
              {issue.action && p.onIssueAction && issue.path ? (
                <Button size="sm" onClick={() => p.onIssueAction?.(issue.path!)}>{issue.action === "commands" ? "Open Commands" : issue.action === "sensors" ? "Open Sensors" : "Open Robot Config"}</Button>
              ) : issue.fix ? (
                <Button size="sm" onClick={issue.fix}>Fix</Button>
              ) : null}
            </p>
          ))}
        </div>}
        {!usable && !invalid && !empty && !p.blocks?.some((block) => block.authored && block.existing) && <p id={reasonId} className={`cview__export-reason${p.pending ? " cview__pending-reason" : ""}`}>{actions} unavailable: {blockedReason}</p>}
      </div>
      <div className="cview__file">
        {p.guidance && <div className="cview__guidance">{p.guidance}</div>}
        {empty ? <div className="cview__empty" id={reasonId}>{p.empty}</div> : p.blocks ? p.blocks.map((block, index) => {
          // Copy joins the shown blocks with one blank line, so each block's numbers continue past it.
          const offset = p.blocks!.slice(0, index).filter((entry) => !entry.existing)
            .reduce((lines, entry) => lines + (entry.authored ? p.authored : entry.text).split("\n").length + 1, 0);
          return <section key={block.authored ? "authored" : `${block.existing ? "existing" : "block"}-${block.label}`} className={`cview__block${block.existing ? " cview__block--existing" : ""}`}>
            {block.label && <div className="cview__block-label"><span>{block.label}</span>{block.note && <span className="cview__block-note">{block.note}</span>}</div>}
            {block.existing ? null : block.authored ? authoredCode(offset) : <ReadOnlyCode text={block.text} lang={p.lang} label={block.label} fitWidth lineOffset={offset} />}
          </section>;
        }) : authoredCode(0)}
        {!p.blocks && hasScaffold && p.regions && (
          // the preview is built and highlighted on open: a closed disclosure
          // would otherwise tokenize the whole file on every keystroke.
          <details className="cview__full" open={fullOpen} onToggle={(e) => setFullOpen(e.currentTarget.open)}>
            <summary tabIndex={0}>
              <span>Full file</span>
              <span className="cview__full-label">Read-only</span>
            </summary>
            {fullOpen && (
              <div className="cview__meta">
                <p className="cview__note">Copy and Save file use this complete file, including imports and referenced definitions.</p>
                {p.includeReferences && <Toggle label={p.includeReferences.label} description={p.includeReferences.hint}
                  ariaLabel={p.includeReferences.label} checked={p.includeReferences.checked} onChange={p.includeReferences.onChange} />}
                {p.note && <p className="cview__note" role="status">{p.note}</p>}
              </div>
            )}
            {fullOpen && <ReadOnlyCode text={p.regions.map((region) => region.text).join("")} lang={p.lang} testId="code-scaffold" />}
          </details>
        )}
      </div>
    </div>
  );
}
