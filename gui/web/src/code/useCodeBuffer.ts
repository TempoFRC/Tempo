import type { QuantityText } from "../units/measurements";
// The document holds the parsed model; the buffer keeps the typed code.
// A language change or an edit from the list or canvas regenerates the region
// from the document. Parsing a code edit updates the document on success and
// preserves the typed calls, regenerating setup when needed. On failure, the
// error names its line, the document retains its last valid state, and the
// buffer retains the typed code.
import { useCallback, useEffect, useMemo, useRef, useState } from "react";
import type { Lang } from "../planner/types";
import { practiceCodeDraft, rememberPracticeCode } from "../tutorial/codeDrafts";
import { practiceSignal } from "../tutorial/signals";
import { canSaveWorkspaceEdits } from "../features/bindings/bindingsStore";

export interface LineRange { from: number; to: number }
export interface BufferRegion { kind: "scaffold" | "authored"; text: string; lines?: Record<string, LineRange> }
export type BufferParse<T> =
  | { ok: true; doc: T; lines: Record<string, LineRange>; authored?: string }
  | { ok: false; line: number; message: QuantityText; unsupported?: boolean };

export interface CodeBuffer {
  authored: string;
  setAuthored: (text: string) => void;
  regions: BufferRegion[] | null;
  error: { line: number; message: QuantityText } | null;
  /** node id -> line range within the authored region, from the last good parse or the emitter. */
  lines: Record<string, LineRange>;
  valid: boolean;
  pending: boolean;
  unsupported: boolean;
}

const PARSE_DEBOUNCE_MS = 120;
const flushers = new Set<() => void>();

/** Settle code edits before a session captures its documents. */
export function flushCodeBuffers(): void {
  for (const flush of flushers) flush();
}

/** why an editor holds an action while a draft does not parse: the action
 *  would emit the code again from the document over the user's text. */
export const DRAFT_HOLD = {
  undo: "Fix the code before undoing",
  redo: "Fix the code before redoing",
  /** the inspector's settings. */
  edit: "Fix the code before editing",
  /** Field notice; selection, panning and zooming remain available. */
  field: "Fix the code before editing on the field",
  /** Settings, which opens over an editor. */
  settings: "Fix the code before changing settings",
} as const;

export function useCodeBuffer<T>(opts: {
  active: boolean;
  /** anything that should re-emit: the document revision plus the language. */
  emitKey: string;
  emit: () => { regions: BufferRegion[] } | null;
  parse: (text: string) => BufferParse<T>;
  apply: (doc: T) => void;
  /** Save the current document after pending code has settled on exit. */
  onFlush?: () => void;
  practice?: { document: string; language: Lang };
}): CodeBuffer {
  const { active, emitKey, emit, parse, apply } = opts;
  const emitted = useMemo(() => (active ? emit() : null), [active, emitKey]); // eslint-disable-line react-hooks/exhaustive-deps
  const emittedAuthored = emitted?.regions.find((r) => r.kind === "authored");
  const [authored, setBuffer] = useState(emittedAuthored?.text ?? "");
  const [error, setError] = useState<{ line: number; message: QuantityText; unsupported?: boolean } | null>(null);
  const [parsedLines, setParsedLines] = useState<Record<string, LineRange> | null>(null);
  const [pending, setPending] = useState(false);
  const applying = useRef(false);
  const latestKey = useRef(emitKey);
  latestKey.current = emitKey;
  const timer = useRef<ReturnType<typeof setTimeout> | null>(null);
  const queued = useRef<(() => void) | null>(null);
  const restored = useRef(new Set<string>());
  const armedAtKey = useRef<string | null>(null);
  const bufferedKey = useRef<string | null>(null);
  const onFlush = useRef(opts.onFlush);
  onFlush.current = opts.onFlush;
  const cancel = useCallback(() => {
    if (timer.current) clearTimeout(timer.current);
    timer.current = null;
    queued.current = null;
  }, []);
  const flush = useCallback(() => {
    const work = queued.current;
    cancel();
    if (!canSaveWorkspaceEdits()) return;
    work?.();
    onFlush.current?.();
  }, [cancel]);
  const commit = useCallback((text: string) => {
    const outcome = parse(text);
    setPending(false);
    if (outcome.ok) {
      setError(null);
      setParsedLines(outcome.lines);
      if (outcome.authored !== undefined) setBuffer(outcome.authored);
      applying.current = true;
      armedAtKey.current = latestKey.current;
      apply(outcome.doc);
    } else {
      setError({ line: outcome.line, message: outcome.message, unsupported: outcome.unsupported });
    }
    if (opts.practice) {
      const draft = { ...opts.practice, text, valid: outcome.ok };
      rememberPracticeCode(draft);
      practiceSignal({ kind: "code", draft });
    }
  }, [parse, apply, opts.practice?.document, opts.practice?.language]);

  // Tab switches preserve drafts. Document revisions replace valid buffers
  // with current editable source, including values that fail export validation.
  useEffect(() => {
    if (applying.current) { applying.current = false; bufferedKey.current = emitKey; return; }
    if (!active) { if (queued.current) flush(); return; }
    if (error) return;
    if (bufferedKey.current === emitKey) return;
    bufferedKey.current = emitKey;
    cancel();
    setPending(false);
    const restoreKey = opts.practice ? `${opts.practice.document}:${opts.practice.language}` : "";
    const draft = !restored.current.has(restoreKey) && opts.practice ? practiceCodeDraft(opts.practice.document, opts.practice.language) : undefined;
    restored.current.add(restoreKey);
    setBuffer(draft?.text ?? emittedAuthored?.text ?? "");
    setError(null);
    setParsedLines(null);
    if (draft) commit(draft.text);
  }, [active, emitKey]); // eslint-disable-line react-hooks/exhaustive-deps

  // a parse whose document the store did not take (or took without a new
  // revision) never moves emitKey, so the guard above would swallow the next
  // outside edit instead. The first render after apply shows which happened.
  useEffect(() => {
    if (applying.current && armedAtKey.current === emitKey) applying.current = false;
  });

  useEffect(() => {
    flushers.add(flush);
    window.addEventListener("pagehide", flush);
    return () => {
      flushers.delete(flush);
      window.removeEventListener("pagehide", flush);
      flush();
    };
  }, [flush]);

  const setAuthored = useCallback((text: string) => {
    setBuffer(text);
    setPending(true);
    if (opts.practice) {
      const draft = { ...opts.practice, text, valid: false, pending: true };
      rememberPracticeCode(draft); practiceSignal({ kind: "code", draft });
    }
    cancel();
    queued.current = () => commit(text);
    timer.current = setTimeout(() => {
      const work = queued.current;
      timer.current = null;
      queued.current = null;
      work?.();
    }, PARSE_DEBOUNCE_MS);
  }, [cancel, commit, opts.practice?.document, opts.practice?.language]);

  return {
    authored,
    setAuthored,
    regions: emitted?.regions ?? null,
    error: error ? { line: error.line, message: error.message } : null,
    lines: parsedLines ?? emittedAuthored?.lines ?? {},
    valid: error == null,
    pending,
    unsupported: error?.unsupported === true,
  };
}
