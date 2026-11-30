import { usePracticeControl } from "../../tutorial/controlState";
import { useContext, useId, useLayoutEffect, useRef } from "react";
import { Compartment, EditorSelection, EditorState, Prec, RangeSet, Transaction } from "@codemirror/state";
import { Decoration, EditorView, GutterMarker, WidgetType, gutter, keymap, lineNumberMarkers, lineNumbers, placeholder } from "@codemirror/view";
import { defaultKeymap, history, historyKeymap, indentWithTab, insertNewlineKeepIndent } from "@codemirror/commands";
import { closeBrackets, closeBracketsKeymap } from "@codemirror/autocomplete";
import { syntaxLines, TOKEN_COLOR } from "./SyntaxCode";
import { CodeWidthContext } from "./CodeWidthContext";
import { toggleLineComments } from "./commentLines";
import { ariaShortcuts, commandIn, useChords } from "../../features/keybinds/keybindStore";
import type { CodeEditorProps, EditorBand, EditorChip } from "./CodeEditor";
import "./sourceEditor.css";

/** `fitWidth` lets read-only source report its width to a containing sidebar, as editable source does. */
type Props = CodeEditorProps & { readOnly?: boolean; fitWidth?: boolean };
const normalized = (text: string) => text.replace(/\r\n?/g, "\n");

/** Tab stops and hanging indentation use the same two-column grid. */
export function hangingColumns(text: string): number {
  let column = 0;
  for (const char of text) {
    if (char === " ") column++;
    else if (char === "\t") column += 2 - column % 2;
    else break;
  }
  return column + 2;
}

class ErrorNumber extends GutterMarker {
  constructor(private number: number, private exact: boolean) { super(); }
  eq(other: ErrorNumber) { return this.number === other.number && this.exact === other.exact; }
  toDOM() {
    const span = document.createElement("span");
    span.dataset.testid = "gutter-error";
    span.title = this.exact ? "Error on this line" : "Error near this line";
    span.textContent = String(this.number);
    span.className = "source-editor__error-number";
    return span;
  }
}

/** the + beside a line a pending write adds. */
class AddedMarker extends GutterMarker {
  eq() { return true; }
  toDOM() {
    const span = document.createElement("span");
    span.className = "source-editor__diff-mark";
    span.textContent = "+";
    return span;
  }
}
const ADDED = new AddedMarker();

/** lines a pending write removes, drawn between the editable lines and never part of the text. */
class RemovedLines extends WidgetType {
  constructor(private lines: readonly string[]) { super(); }
  eq(other: RemovedLines) { return other.lines.length === this.lines.length && other.lines.every((line, i) => line === this.lines[i]); }
  toDOM() {
    const block = document.createElement("div");
    block.className = "source-editor__removed";
    block.dataset.testid = "diff-removed";
    block.setAttribute("aria-hidden", "true");
    for (const text of this.lines) {
      const line = document.createElement("div");
      line.className = "source-editor__removed-line";
      const mark = document.createElement("span");
      mark.className = "source-editor__removed-mark";
      mark.textContent = "−";
      const body = document.createElement("span");
      body.textContent = text;
      line.append(mark, body);
      block.append(line);
    }
    return block;
  }
  ignoreEvent() { return false; }
}

/** a label above one of Tempo's blocks, never part of the text. */
class BandWidget extends WidgetType {
  constructor(private band: EditorBand) { super(); }
  // the action's callback is part of what is drawn: a reused row would keep the old one.
  eq(other: BandWidget) { return other.band.title === this.band.title && other.band.where === this.band.where
    && other.band.action?.label === this.band.action?.label && other.band.action?.onClick === this.band.action?.onClick; }
  toDOM() {
    const row = document.createElement("div");
    row.className = "source-editor__band";
    row.dataset.band = this.band.title;
    const title = document.createElement("b");
    title.textContent = this.band.title;
    row.append(title);
    if (this.band.where) {
      const where = document.createElement("span");
      where.className = "source-editor__band-where";
      where.textContent = `· ${this.band.where}`;
      row.append(where);
    }
    const action = this.band.action;
    if (action) {
      const button = document.createElement("button");
      button.type = "button";
      button.className = "source-editor__band-action";
      button.textContent = action.label;
      if (action.title) button.title = action.title;
      button.addEventListener("click", () => action.onClick());
      row.append(button);
    }
    return row;
  }
  ignoreEvent() { return true; }
}

/** a small action after a line's text, never part of the text. */
class ChipWidget extends WidgetType {
  constructor(private chip: EditorChip) { super(); }
  eq(other: ChipWidget) { return other.chip.label === this.chip.label && other.chip.title === this.chip.title && other.chip.onClick === this.chip.onClick; }
  toDOM() {
    const button = document.createElement("button");
    button.type = "button";
    button.className = "source-editor__chip";
    button.textContent = this.chip.label;
    if (this.chip.title) button.title = this.chip.title;
    button.addEventListener("click", () => this.chip.onClick());
    return button;
  }
  ignoreEvent() { return true; }
}

/** a run of unchanged lines folded into one row; clicking it shows them. */
class FoldWidget extends WidgetType {
  constructor(private count: number, private onUnfold: (() => void) | undefined) { super(); }
  eq(other: FoldWidget) { return other.count === this.count && other.onUnfold === this.onUnfold; }
  toDOM() {
    const button = document.createElement("button");
    button.type = "button";
    button.className = "source-editor__fold";
    button.textContent = `\u22EF ${this.count} unchanged ${this.count === 1 ? "line" : "lines"} · show`;
    button.addEventListener("click", () => this.onUnfold?.());
    return button;
  }
  ignoreEvent() { return true; }
}

/** Source offsets, selection, gutters and wrapped rows share one editor layout. */
export function SourceEditor(props: Props) {
  const content = useRef<HTMLElement | null>(null);
  usePracticeControl({ value: props.value }, content);
  const host = useRef<HTMLDivElement>(null);
  const measureRef = useRef<HTMLPreElement>(null);
  const viewRef = useRef<EditorView>();
  const latest = useRef(props);
  latest.current = props;
  const configuration = useRef(new Compartment());
  const external = useRef(false);
  const editing = useRef(false);
  const leaveWithTab = useRef(false);
  const keyboardHelp = useId();
  const sizing = useContext(CodeWidthContext);
  const chords = useChords("code.comment");
  useLayoutEffect(() => { editing.current = false; }, [props.language, sizing]);

  useLayoutEffect(() => {
    const view = new EditorView({ parent: host.current!, dispatchTransactions: (transactions, editor) => {
      // Read-only source can only change when its controlled value is refreshed.
      if (latest.current.readOnly && !external.current && transactions.some((transaction) => transaction.docChanged)) return;
      editor.update(transactions);
    }, state: EditorState.create({
      doc: normalized(latest.current.value),
      extensions: [
        EditorState.tabSize.of(2), EditorView.lineWrapping, history(), closeBrackets(),
        keymap.of([{ key: "Enter", run: insertNewlineKeepIndent }, indentWithTab, ...closeBracketsKeymap, ...defaultKeymap, ...historyKeymap]),
        Prec.highest(EditorView.domEventHandlers({ keydown: (event, editor) => {
          if (event.isComposing || commandIn(event, "code") !== "code.comment") return false;
          if (latest.current.readOnly) return true;
          const { from, to, anchor, head } = editor.state.selection.main;
          const language = latest.current.language;
          const edit = toggleLineComments(editor.state.doc.toString(), from, to, language === "python" ? ["#"] : ["//"]);
          const apply = () => editor.dispatch({ changes: { from: edit.from, to: edit.to, insert: edit.text },
            selection: EditorSelection.single(anchor > head ? edit.end : edit.start, anchor > head ? edit.start : edit.end),
            userEvent: "input" });
          if (latest.current.onEditAction) latest.current.onEditAction(apply); else apply();
          return true;
        } })),
        EditorView.updateListener.of((update) => {
          if (update.docChanged && !external.current) {
            editing.current = true;
            latest.current.onChange(update.state.doc.toString());
          }
          if (update.selectionSet && !external.current) {
            latest.current.onCursorLine?.(update.state.doc.lineAt(update.state.selection.main.head).number - 1);
          }
        }),
        configuration.current.of([]),
      ],
    }) });
    viewRef.current = view;
    content.current = view.contentDOM;
    // Sidebar sizing can change immediately after a document update. Re-measure
    // that geometry so gutters and caret positions use the final wrapped rows.
    const measure = () => view.requestMeasure();
    const observer = new ResizeObserver(measure);
    observer.observe(view.scrollDOM);
    observer.observe(view.contentDOM);
    document.fonts?.addEventListener("loadingdone", measure);
    return () => {
      observer.disconnect();
      document.fonts?.removeEventListener("loadingdone", measure);
      view.destroy(); viewRef.current = undefined; content.current = null;
    };
  }, []);

  useLayoutEffect(() => {
    const view = viewRef.current!;
    const value = normalized(props.value);
    const effects = configuration.current.reconfigure([
      EditorState.readOnly.of(!!props.readOnly),
      EditorView.editable.of(!props.readOnly),
      EditorView.contentAttributes.of({ "aria-label": props.ariaLabel, "aria-multiline": "true", role: props.readOnly ? "region" : "textbox", "data-language": props.language ?? "java",
        "aria-readonly": String(!!props.readOnly), "aria-invalid": String(!!props.ariaInvalid),
        "aria-describedby": [props.ariaDescribedBy, keyboardHelp].filter(Boolean).join(" "),
        ...(ariaShortcuts(chords) ? { "aria-keyshortcuts": ariaShortcuts(chords) } : {}),
        tabIndex: "0", spellcheck: "false" }),
      placeholder(props.placeholder ?? ""),
      lineNumbers({ formatNumber: (n) => String(n + (props.lineOffset ?? 0)) }),
      props.diff ? gutter({ class: "source-editor__diff-gutter", markers: (view) => {
        const added = [...new Set(props.diff!.added)].filter((line) => line >= 0 && line < view.state.doc.lines).sort((a, b) => a - b);
        return RangeSet.of(added.map((line) => ADDED.range(view.state.doc.line(line + 1).from)));
      } }) : [],
      lineNumberMarkers.compute(["doc"], (state) => props.errorLine != null && props.errorLine < state.doc.lines && props.errorLine >= 0
        ? RangeSet.of([new ErrorNumber(props.errorLine + 1 + (props.lineOffset ?? 0), props.errorExact !== false).range(state.doc.line(props.errorLine + 1).from)])
        : RangeSet.empty),
      EditorView.decorations.compute(["doc"], (state) => {
        const ranges = [];
        const lines = syntaxLines(state.doc.toString(), props.language ?? "java");
        const added = new Set(props.diff?.added ?? []);
        const owned = new Set(props.diff?.owned ?? []);
        const imported = new Set(props.diff?.imported ?? []);
        for (const band of props.diff?.bands ?? []) {
          if (band.before < 0 || band.before >= state.doc.lines) continue;
          ranges.push(Decoration.widget({ widget: new BandWidget(band), block: true, side: -2 }).range(state.doc.line(band.before + 1).from));
        }
        for (const chip of props.diff?.chips ?? []) {
          if (chip.line < 0 || chip.line >= state.doc.lines) continue;
          ranges.push(Decoration.widget({ widget: new ChipWidget(chip), side: 1 }).range(state.doc.line(chip.line + 1).to));
        }
        for (const fold of props.diff?.folds ?? []) {
          if (fold.from < 0 || fold.to < fold.from || fold.to >= state.doc.lines) continue;
          ranges.push(Decoration.replace({ widget: new FoldWidget(fold.to - fold.from + 1, props.diff?.onUnfold), block: true })
            .range(state.doc.line(fold.from + 1).from, state.doc.line(fold.to + 1).to));
        }
        const activeClass = props.activeMark === "border" ? "source-editor__marked-line" : "source-editor__active-line";
        for (const run of props.diff?.removed ?? []) {
          if (!run.lines.length || run.before < 0) continue;
          const after = run.before >= state.doc.lines;
          const at = after ? state.doc.length : state.doc.line(run.before + 1).from;
          ranges.push(Decoration.widget({ widget: new RemovedLines(run.lines), block: true, side: after ? 1 : -1 }).range(at));
        }
        let offset = 0;
        for (const [index, line] of lines.entries()) {
          ranges.push(Decoration.line({ attributes: {
            style: `--hanging-indent: ${hangingColumns(line.text)}ch`,
            class: [props.errorLine === index ? "source-editor__error-line"
              : props.activeLines && index >= props.activeLines.from && index <= props.activeLines.to ? activeClass : "",
            added.has(index) ? "source-editor__added-line" : imported.has(index) ? "source-editor__imported-line" : "",
            owned.has(index) ? "source-editor__owned-line" : ""].filter(Boolean).join(" "),
          } }).range(offset));
          for (const token of props.tokenize?.(line.text) ?? line.tokens) {
            ranges.push(Decoration.mark({ attributes: { "data-token-kind": token.kind, style: `color: ${TOKEN_COLOR[token.kind]}` },
              class: token.kind === "comment" || token.kind === "punct" ? "" : "source-editor__token" }).range(offset + token.from, offset + token.to));
          }
          offset += line.text.length + 1;
        }
        return Decoration.set(ranges, true);
      }),
    ]);
    external.current = true;
    try {
      view.dispatch({ effects, ...(value !== view.state.doc.toString() ? {
        changes: { from: 0, to: view.state.doc.length, insert: value },
        selection: EditorSelection.single(Math.min(view.state.selection.main.anchor, value.length), Math.min(view.state.selection.main.head, value.length)),
        annotations: Transaction.addToHistory.of(false),
      } : {}) });
    } finally { external.current = false; }
  }, [props.value, props.language, props.readOnly, props.ariaLabel, props.ariaDescribedBy, props.ariaInvalid, props.placeholder,
    props.lineOffset, props.errorLine, props.errorExact, props.activeLines, props.activeMark, props.diff, props.tokenize, chords]);

  useLayoutEffect(() => {
    const view = viewRef.current!;
    if (props.revealLine != null && !view.hasFocus) {
      const line = view.state.doc.line(Math.max(1, Math.min(view.state.doc.lines, props.revealLine + 1)));
      view.dispatch({ effects: EditorView.scrollIntoView(line.from, { y: "nearest" }) });
    }
  }, [props.revealLine]);

  useLayoutEffect(() => {
    if (!props.insertRef) return;
    props.insertRef.current = (text) => {
      const view = viewRef.current!;
      view.focus();
      const before = view.state.doc.sliceString(0, view.state.selection.main.from);
      const lead = !before || before.endsWith("\n\n") ? "" : before.endsWith("\n") ? "\n" : "\n\n";
      view.dispatch(view.state.replaceSelection(lead + text + (text.endsWith("\n") ? "" : "\n")), { userEvent: "input" });
    };
    return () => { props.insertRef!.current = null; };
  }, [props.insertRef]);

  useLayoutEffect(() => {
    const panel = sizing?.panelRef.current, text = measureRef.current, source = host.current, view = viewRef.current;
    if (!sizing || !panel || !text || !source || !view || (props.readOnly && !props.fitWidth)) return;
    const gutter = view.dom.querySelector<HTMLElement>(".cm-gutters");
    let frame = 0;
    const measure = () => {
      cancelAnimationFrame(frame);
      frame = requestAnimationFrame(() => {
        const panelWidth = panel.getBoundingClientRect().width;
        if (!panelWidth || !source.clientWidth || !gutter) return;
        sizing.measure({ width: text.getBoundingClientRect().width + gutter.getBoundingClientRect().width + panelWidth - source.clientWidth + 2,
          language: props.language ?? "java", source, editing: editing.current });
      });
    };
    measure();
    const observer = new ResizeObserver(measure);
    [text, source, panel, view.contentDOM].forEach((element) => observer.observe(element));
    if (gutter) observer.observe(gutter);
    document.fonts?.addEventListener("loadingdone", measure);
    window.addEventListener("resize", measure);
    return () => { cancelAnimationFrame(frame); observer.disconnect(); document.fonts?.removeEventListener("loadingdone", measure); window.removeEventListener("resize", measure); };
  }, [sizing, props.value, props.language, props.readOnly, props.fitWidth]);

  return <div ref={host} className={`source-editor${props.autoHeight ? " source-editor--auto" : ""}`} data-language={props.language ?? "java"}
    onBlur={() => { leaveWithTab.current = false; props.onBlur?.(); }} onKeyDownCapture={(event) => {
      if (event.nativeEvent.isComposing) return;
      if (event.key === "Escape") {
        event.preventDefault(); event.stopPropagation(); leaveWithTab.current = true; return;
      }
      if (event.key === "Tab" && leaveWithTab.current) event.stopPropagation();
      leaveWithTab.current = false;
    }}>
    <span id={keyboardHelp} hidden>Press Escape then Tab to leave the code editor.</span>
    {sizing && (!props.readOnly || props.fitWidth) && <pre ref={measureRef} aria-hidden="true" className="code-editor__measure">{props.value || " "}</pre>}
  </div>;
}
