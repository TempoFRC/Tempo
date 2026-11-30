import { usePracticeControl } from "../../tutorial/controlState";
import { useContext, useEffect, useId, useLayoutEffect, useMemo, useRef, useState } from "react";
import type { Token } from "../../features/packs/toml/tomlSyntax";
import { renderTokens, syntaxLines, type SyntaxLanguage } from "./SyntaxCode";
import { toggleLineComments } from "./commentLines";
import { Icon } from "../Icon";
import { useTheme } from "../../features/colors/colorStore";
import { rgba } from "../../features/colors/theme";
import { ariaShortcuts, commandIn, useChords } from "../../features/keybinds/keybindStore";
import { CodeWidthContext } from "./CodeWidthContext";
import { SourceEditor } from "./SourceEditor";

/**
 * A source editor: line-number gutter, syntax highlighting, an error marker, and
 * bracket/quote completion.
 *
 * Wrapped code uses one layout for source text, selections and gutters. The
 * textarea and highlight layer share font, padding, tab-size and wrapping rules.
 */
/**
 * An inline diff over the editor's text. `owned` lines carry an accent bar
 * (Tempo's lines in a robot file), `imported` lines a tint for code taken
 * from a file, `bands` label a block above its first line, `chips` put a
 * small action after a line's text, and `folds` collapse runs of 0-based
 * lines into one row that calls `onUnfold`.
 */
export interface EditorDiff {
  added: readonly number[];
  removed: readonly { before: number; lines: readonly string[] }[];
  owned?: readonly number[];
  imported?: readonly number[];
  bands?: readonly EditorBand[];
  chips?: readonly EditorChip[];
  folds?: readonly { from: number; to: number }[];
  onUnfold?: () => void;
}

export interface EditorBand {
  /** the 0-based line the band sits above. */
  before: number;
  title: string;
  where?: string;
  action?: { label: string; title?: string; onClick: () => void };
}

export interface EditorChip {
  /** the 0-based line the chip follows. */
  line: number;
  label: string;
  title?: string;
  onClick: () => void;
}

export interface CodeEditorProps {
  value: string;
  onChange: (next: string) => void;
  onBlur?: () => void;
  /** group a keyboard editing action into one document undo entry. */
  onEditAction?: (apply: () => void) => void;
  /** 0-based line to flag, and whether the position is certain. */
  errorLine?: number | null;
  errorExact?: boolean;
  /** 0-based lines to tint as the active block. */
  activeLines?: { from: number; to: number } | null;
  /** how the active block shows: a tint (the default) or an accent bar at its left. Soft-wrapped source only. */
  activeMark?: "tint" | "border";
  /**
   * pending changes to show inline, soft-wrapped source only: 0-based lines to
   * mark as added, and runs of removed lines drawn read-only above line
   * `before` (the line count draws them after the last line).
   */
  diff?: EditorDiff | null;
  /** 0-based line to scroll into view when it changes, for reveal-from-the-field. */
  revealLine?: number | null;
  /** reports the caret's 0-based line. */
  onCursorLine?: (line: number) => void;
  ariaLabel: string;
  ariaDescribedBy?: string;
  ariaInvalid?: boolean;
  language?: SyntaxLanguage;
  placeholder?: string;
  /** imperative insert handle for the snippet menu. */
  insertRef?: React.MutableRefObject<((text: string) => void) | null>;
  /** optional custom line highlighter; otherwise the language selects the shared lexer. */
  tokenize?: (line: string) => readonly Token[];
  /** gutter numbering starts here (1-based display), so a region inside a
   *  longer file keeps the file's numbers. */
  lineOffset?: number;
  /** fit the editor to its content instead of filling the parent. */
  autoHeight?: boolean;
  /** wrap long source lines without inserting newlines into the buffer. */
  softWrap?: boolean;
}

const PAD = 8;
const CLOSERS: Record<string, string> = { "[": "]", "{": "}", "(": ")", '"': '"' };

/** insert at the caret as a typed edit, so native undo still works. */
function typeInto(ta: HTMLTextAreaElement, text: string, onChange: (next: string) => void): void {
  if (document.execCommand?.("insertText", false, text)) return;
  const { selectionStart: s, selectionEnd: e, value: v } = ta;
  const next = `${v.slice(0, s)}${text}${v.slice(e)}`;
  ta.value = next;
  ta.setSelectionRange(s + text.length, s + text.length);
  onChange(next);
}

export function CodeEditor(props: CodeEditorProps) {
  return props.softWrap ? <SourceEditor {...props} /> : <TextareaCodeEditor {...props} />;
}

function TextareaCodeEditor(props: CodeEditorProps) {
  const { value, onChange: updateValue, errorLine = null, errorExact = true, activeLines = null, revealLine = null, onCursorLine, ariaLabel, insertRef,
    tokenize, language = "toml", placeholder, lineOffset = 0, autoHeight = false, softWrap = false } = props;
  const taRef = useRef<HTMLTextAreaElement | null>(null);
  usePracticeControl({ value }, taRef);
  const theme = useTheme();
  const commentChords = useChords("code.comment");
  const highlightRef = useRef<HTMLPreElement | null>(null);
  const gutterRef = useRef<HTMLDivElement | null>(null);
  const editorRef = useRef<HTMLDivElement | null>(null);
  const measureRef = useRef<HTMLPreElement | null>(null);
  const sizing = useContext(CodeWidthContext);
  const editing = useRef(false);
  const leaveWithTab = useRef(false);
  const keyboardHelp = useId();
  const onChange = (next: string) => { editing.current = true; updateValue(next); };
  useLayoutEffect(() => { editing.current = false; }, [language, sizing]);
  const [lineHeights, setLineHeights] = useState<number[]>([]);

  const lines = useMemo(() => value.split("\n"), [value]);
  const highlighted = useMemo(() => tokenize ? lines.map((text) => ({ text, tokens: tokenize(text) })) : syntaxLines(value, language), [value, language, lines, tokenize]);

  useLayoutEffect(() => {
    const source = editorRef.current, text = measureRef.current, gutter = gutterRef.current, panel = sizing?.panelRef.current;
    if (!sizing || !source || !text || !gutter || !panel) return;
    let frame = 0;
    const measure = () => {
      cancelAnimationFrame(frame);
      frame = requestAnimationFrame(() => {
        const panelWidth = panel.getBoundingClientRect().width;
        if (!panelWidth || !source.getBoundingClientRect().width) return;
        const chrome = panelWidth - source.clientWidth;
        sizing.measure({ width: text.getBoundingClientRect().width + gutter.getBoundingClientRect().width + chrome, language, source, editing: editing.current });
      });
    };
    measure();
    const observer = new ResizeObserver(measure);
    [text, gutter, source, panel].forEach((element) => observer.observe(element));
    window.addEventListener("resize", measure);
    return () => { cancelAnimationFrame(frame); observer.disconnect(); window.removeEventListener("resize", measure); };
  }, [sizing, value, language]);

  // Wrapped source lines keep one gutter number, spanning all of their visual rows.
  useLayoutEffect(() => {
    const paint = highlightRef.current;
    if (!softWrap || !paint) return;
    const measure = () => {
      if (!paint.clientWidth) return;
      const next = Array.from(paint.children, (line) => line.getBoundingClientRect().height);
      setLineHeights((current) => current.length === next.length && current.every((height, i) => height === next[i]) ? current : next);
    };
    measure();
    const observer = new ResizeObserver(measure);
    observer.observe(paint);
    return () => observer.disconnect();
  }, [softWrap, highlighted]);

  // scroll the three layers together. The textarea is the only scroller.
  const syncScroll = () => {
    const ta = taRef.current;
    if (!ta) return;
    if (highlightRef.current) {
      highlightRef.current.style.transform = `translate(${-ta.scrollLeft}px, ${-ta.scrollTop}px)`;
    }
    if (gutterRef.current) gutterRef.current.scrollTop = ta.scrollTop;
  };
  useLayoutEffect(syncScroll, [value]);

  const reportCursor = () => {
    const ta = taRef.current;
    if (!ta || !onCursorLine) return;
    const upto = ta.value.slice(0, ta.selectionStart);
    onCursorLine(upto.split("\n").length - 1);
  };

  // bring a block into view when the field selects it, since the tint alone is
  // invisible while the block sits off screen.
  useEffect(() => {
    const ta = taRef.current;
    if (revealLine === null || !ta || document.activeElement === ta) return;
    if (autoHeight) {
      highlightRef.current?.children[revealLine]?.scrollIntoView?.({ block: "nearest", inline: "nearest" });
      return;
    }
    const lineH = lineHeights[revealLine] ?? (ta.scrollHeight - PAD * 2) / Math.max(1, ta.value.split("\n").length);
    const top = softWrap && lineHeights.length ? lineHeights.slice(0, revealLine).reduce((sum, height) => sum + height, 0) : revealLine * lineH;
    if (top < ta.scrollTop || top + lineH > ta.scrollTop + ta.clientHeight - PAD * 2) {
      ta.scrollTop = Math.max(0, top - ta.clientHeight / 3);
      syncScroll();
    }
  }, [revealLine, autoHeight, softWrap, lineHeights]);

  useEffect(() => {
    if (!insertRef) return;
    insertRef.current = (text: string) => {
      const ta = taRef.current;
      if (!ta) { onChange(value + (value.endsWith("\n") ? "" : "\n") + text); return; }
      ta.focus();
      const before = ta.value.slice(0, ta.selectionStart);
      // land on a line of its own, with one blank line of separation.
      const lead = before.length === 0 || before.endsWith("\n\n") ? "" : before.endsWith("\n") ? "\n" : "\n\n";
      const body = text.endsWith("\n") ? text : `${text}\n`;
      typeInto(ta, lead + body, onChange);
      reportCursor();
    };
    return () => { insertRef.current = null; };
  });

  const onKeyDown = (e: React.KeyboardEvent<HTMLTextAreaElement>) => {
    const ta = e.currentTarget;
    const { selectionStart: s, selectionEnd: eIdx, value: v } = ta;

    if (e.nativeEvent.isComposing) return;
    if (e.key === "Escape") {
      e.preventDefault(); e.stopPropagation(); leaveWithTab.current = true; return;
    }
    if (e.key === "Tab" && leaveWithTab.current) { leaveWithTab.current = false; return; }
    leaveWithTab.current = false;
    if (commandIn(e.nativeEvent, "code") === "code.comment") {
      e.preventDefault();
      const prefixes = language === "toml" ? ["#", "//"] : language === "python" ? ["#"] : ["//"];
      const edit = toggleLineComments(v, s, eIdx, prefixes);
      const direction = ta.selectionDirection;
      const top = ta.scrollTop, left = ta.scrollLeft;
      const apply = () => {
        ta.setSelectionRange(edit.from, edit.to);
        typeInto(ta, edit.text, onChange);
        ta.setSelectionRange(edit.start, edit.end, direction);
        ta.scrollTop = top; ta.scrollLeft = left;
        syncScroll(); reportCursor();
      };
      if (props.onEditAction) props.onEditAction(apply);
      else apply();
      return;
    }
    if (e.ctrlKey || e.metaKey || e.altKey) return;
    if (e.key === "Tab") {
      e.preventDefault();
      typeInto(ta, "  ", onChange);
      return;
    }
    if (e.key === "Enter") {
      // keep the current line's indent, so a nested array stays lined up.
      const lineStart = v.lastIndexOf("\n", s - 1) + 1;
      const indent = /^[ \t]*/.exec(v.slice(lineStart, s))?.[0] ?? "";
      if (indent) {
        e.preventDefault();
        typeInto(ta, `\n${indent}`, onChange);
      }
      return;
    }
    // typing the closer that is already there steps over it instead of doubling
    // it. This is checked first because `"` both opens and closes.
    if (s === eIdx && (e.key === "]" || e.key === "}" || e.key === ")" || e.key === '"') && v[s] === e.key) {
      e.preventDefault();
      ta.setSelectionRange(s + 1, s + 1);
      return;
    }
    const closer = CLOSERS[e.key];
    if (closer && s === eIdx) {
      e.preventDefault();
      // insertText and the caret move both have to land before the next
      // keystroke arrives, or fast typing lands characters behind itself.
      typeInto(ta, e.key + closer, onChange);
      ta.setSelectionRange(s + 1, s + 1);
    }
  };

  const shared: React.CSSProperties = {
    margin: 0,
    padding: PAD,
    border: 0,
    font: "var(--text-code-font)",
    fontFamily: "var(--font-mono)",
    tabSize: 2,
    whiteSpace: softWrap ? "pre-wrap" : "pre",
    overflowWrap: softWrap ? "anywhere" : "normal",
    letterSpacing: "normal",
    boxSizing: "border-box",
  };

  return (
    <div ref={editorRef} style={{ position: "relative", display: "grid", gridTemplateColumns: "auto minmax(0, 1fr)", minHeight: 0,
      height: autoHeight ? softWrap && lineHeights.length === lines.length
        ? lineHeights.reduce((sum, height) => sum + height, PAD * 2)
        : `calc(${lines.length} * var(--lh-code) * var(--fs-code) + ${PAD * 2 + 14}px)` : "100%",
      background: "var(--surface-canvas)", border: "1px solid var(--border-subtle)", borderRadius: "var(--radius-md)", overflow: "hidden" }}>
      {sizing && <pre ref={measureRef} aria-hidden="true" className="code-editor__measure"
        style={{ ...shared, position: "absolute", visibility: "hidden", width: "max-content", height: 0, overflow: "hidden", whiteSpace: "pre", overflowWrap: "normal" }}>{value || " "}</pre>}
      <div ref={gutterRef} aria-hidden="true"
        style={{ ...shared, paddingRight: 6, overflow: "hidden", color: "var(--tempo-faint)", textAlign: "right", borderRight: "1px solid var(--border-subtle)", background: "var(--tempo-panel)", userSelect: "none" }}>
        {lines.map((_, n) => {
          const isError = errorLine === n;
          return (
            <div key={n} data-testid={isError ? "gutter-error" : undefined}
              title={isError ? (errorExact ? "Error on this line" : "Error near this line") : undefined}
              style={{ whiteSpace: "pre", height: softWrap ? lineHeights[n] : undefined,
                color: isError ? "var(--tempo-red)" : undefined, fontWeight: isError ? 700 : undefined }}>
              {isError && <Icon name={errorExact ? "dot" : "dot-outline"} size={7} style={{ display: "inline-block", marginRight: 3 }} />}{n + 1 + lineOffset}
            </div>
          );
        })}
      </div>
      <div style={{ position: "relative", minWidth: 0 }}>
        <pre ref={highlightRef} aria-hidden="true" className="code-editor__paint" data-language={language}
          style={{ ...shared, position: "absolute", inset: 0, pointerEvents: "none", color: "var(--text-body)", transformOrigin: "0 0" }}>
          {highlighted.map(({ text: line, tokens }, n) => (
            <div key={n} style={{
              background: errorLine === n ? rgba(theme.colors.obstacle, 0.14)
                : activeLines && n >= activeLines.from && n <= activeLines.to ? rgba(theme.colors.selection, 0.08) : undefined,
            }}>
              {line ? renderTokens(line, tokens) : "\n"}
            </div>
          ))}
        </pre>
        <span id={keyboardHelp} hidden>Press Escape then Tab to leave the code editor.</span>
        <textarea
          ref={taRef}
          className="code-editor__input"
          aria-label={ariaLabel}
          aria-describedby={[props.ariaDescribedBy, keyboardHelp].filter(Boolean).join(" ")}
          aria-invalid={props.ariaInvalid}
          aria-keyshortcuts={ariaShortcuts(commentChords) || undefined}
          placeholder={placeholder}
          value={value}
          spellCheck={false}
          autoComplete="off"
          autoCorrect="off"
          autoCapitalize="off"
          wrap={softWrap ? "soft" : "off"}
          onChange={(e) => { onChange(e.target.value); reportCursor(); }}
          onKeyDown={onKeyDown}
          onBlur={() => { leaveWithTab.current = false; props.onBlur?.(); }}
          onKeyUp={reportCursor}
          onClick={reportCursor}
          onSelect={reportCursor}
          onScroll={syncScroll}
          style={{
            ...shared,
            position: "absolute", inset: 0, width: "100%", height: "100%",
            resize: "none", outline: "none",
            background: "transparent",
            color: "transparent",
            caretColor: "var(--tempo-accent)",
            overflow: "auto",
          }}
        />
      </div>
    </div>
  );
}
