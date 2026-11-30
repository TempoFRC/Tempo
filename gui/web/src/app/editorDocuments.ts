// the editor documents on screen, a path and an auto, and the one window key
// listener they share. With a path edited beside its auto both are on one
// page, and each key reaches exactly one of them: the document whose region
// (an element carrying data-editor-document) holds the key's target, else the
// document last pressed or focused in, else the one registered last. The
// header's Undo and Redo act on that last choice.
import { useCallback, useLayoutEffect, useMemo, useRef, useSyncExternalStore } from "react";
import { isTyping } from "./typingTarget";
import { commandIn } from "../features/keybinds/keybindStore";

export type DocumentKind = "path" | "auto";

/** the attribute on a document's region; its value is the document's kind. */
export const DOCUMENT_ATTRIBUTE = "data-editor-document";

export interface DocumentHistory {
  canUndo: boolean;
  canRedo: boolean;
  /** why undo and redo are unavailable, as EditorHeader's historyHold takes it. */
  hold?: { undo: string; redo: string };
}

export interface EditorDocument {
  undo(): void;
  redo(): void;
  /** Read the document's current history from its store for the header. */
  history(): DocumentHistory;
  /** calls `listener` whenever `history()` may have changed. */
  subscribe(listener: () => void): () => void;
  /** every other key that reaches this document; undo and redo never do. */
  onKey?(event: KeyboardEvent): void;
}

const documents = new Map<DocumentKind, EditorDocument>();
let active: DocumentKind | null = null;
const listeners = new Set<() => void>();
const changed = () => listeners.forEach((listener) => listener());

function regionOf(target: EventTarget | null): DocumentKind | null {
  if (!(target instanceof Element)) return null;
  const kind = target.closest(`[${DOCUMENT_ATTRIBUTE}]`)?.getAttribute(DOCUMENT_ATTRIBUTE);
  return kind === "path" || kind === "auto" ? kind : null;
}

/** the document a key with this target reaches, if any document is on screen. */
export function documentFor(target: EventTarget | null): DocumentKind | null {
  const region = regionOf(target);
  if (region && documents.has(region)) return region;
  if (active && documents.has(active)) return active;
  return [...documents.keys()].at(-1) ?? null;
}

/** the document the header's Undo and Redo act on. */
export function activeDocument(): DocumentKind | null {
  return documentFor(null);
}

/** make `kind` the active document, as a press inside its region does. */
export function activateDocument(kind: DocumentKind): void {
  if (kind === active || !documents.has(kind)) return;
  active = kind;
  changed();
}

/** undo in `kind`, or in the active document. */
export function undoDocument(kind: DocumentKind | null = activeDocument()): void {
  if (kind) documents.get(kind)?.undo();
}

/** redo in `kind`, or in the active document. */
export function redoDocument(kind: DocumentKind | null = activeDocument()): void {
  if (kind) documents.get(kind)?.redo();
}

/**
 * the history command a key press runs in a `kind` document: Undo or Redo
 * when it matches one of them more exactly than any of the page's own
 * commands.
 */
export function historyCommand(event: KeyboardEvent, kind: DocumentKind = "path"): "undo" | "redo" | null {
  const command = commandIn(event, kind === "path" ? "paths" : "autos");
  return command === "undo" || command === "redo" ? command : null;
}

function onKeyDown(event: KeyboardEvent) {
  const kind = documentFor(event.target);
  const doc = kind ? documents.get(kind) : undefined;
  if (!doc) return;
  const command = historyCommand(event, kind!);
  if (command) {
    // a text field keeps its own undo.
    if (isTyping(event.target as HTMLElement | null)) return;
    event.preventDefault();
    if (command === "redo") doc.redo();
    else doc.undo();
    return;
  }
  doc.onKey?.(event);
}

/** a press or focus inside a document's region makes it the active one. */
function onEngage(event: Event) {
  const region = regionOf(event.target);
  if (region) activateDocument(region);
}

function register(kind: DocumentKind, doc: EditorDocument): () => void {
  if (documents.size === 0) {
    window.addEventListener("keydown", onKeyDown);
    document.addEventListener("pointerdown", onEngage, true);
    document.addEventListener("focusin", onEngage, true);
  }
  documents.delete(kind);
  documents.set(kind, doc);
  changed();
  return () => {
    if (documents.get(kind) !== doc) return;
    documents.delete(kind);
    if (active === kind) active = null;
    if (documents.size === 0) {
      window.removeEventListener("keydown", onKeyDown);
      document.removeEventListener("pointerdown", onEngage, true);
      document.removeEventListener("focusin", onEngage, true);
    }
    changed();
  };
}

/**
 * Register `doc` as `kind` while the component is mounted. Registration uses a
 * layout effect, so the key listener runs before window listeners from passive
 * effects, such as drawer Escape; those observe any cancelled keys. Child
 * layout-effect listeners, such as field pan Escape, run first. Nested
 * documents register before their parents.
 */
export function useEditorDocument(kind: DocumentKind, doc: EditorDocument): void {
  useLayoutEffect(() => register(kind, doc), [kind, doc]);
}

export interface HeaderHistory {
  onUndo: () => void;
  onRedo: () => void;
  canUndo: boolean;
  canRedo: boolean;
  historyHold?: { undo: string; redo: string };
}

/** calls `listener` when the documents on screen change or any of their histories, `own`'s included, may have. */
function subscribeHistory(listener: () => void, own: EditorDocument): () => void {
  let stops: (() => void)[] = [];
  const follow = () => {
    stops.forEach((stop) => stop());
    stops = [...new Set([own, ...documents.values()])].map((doc) => doc.subscribe(listener));
  };
  const onChange = () => { follow(); listener(); };
  follow();
  listeners.add(onChange);
  return () => { listeners.delete(onChange); stops.forEach((stop) => stop()); };
}

/**
 * the header's Undo and Redo: the active document's history and actions. The
 * page's `own` document stands in until a document is on screen, so a header
 * shows its history from the first frame.
 */
export function useHeaderHistory(own: EditorDocument): HeaderHistory {
  const last = useRef<(DocumentHistory & { doc: EditorDocument }) | null>(null);
  const subscribe = useCallback((listener: () => void) => subscribeHistory(listener, own), [own]);
  const read = useCallback(() => {
    const kind = activeDocument();
    const doc = kind ? documents.get(kind)! : own;
    const next = doc.history();
    const previous = last.current;
    if (previous && previous.doc === doc && previous.canUndo === next.canUndo && previous.canRedo === next.canRedo
      && previous.hold === next.hold) return previous;
    last.current = { doc, canUndo: next.canUndo, canRedo: next.canRedo, hold: next.hold };
    return last.current;
  }, [own]);
  const current = useSyncExternalStore(subscribe, read);
  return useMemo(() => ({
    onUndo: () => current.doc.undo(),
    onRedo: () => current.doc.redo(),
    canUndo: current.canUndo, canRedo: current.canRedo, historyHold: current.hold,
  }), [current]);
}

function subscribeDocuments(listener: () => void): () => void {
  listeners.add(listener);
  return () => { listeners.delete(listener); };
}

/** the active document, re-rendering when it changes. */
export function useActiveDocument(): DocumentKind | null {
  return useSyncExternalStore(subscribeDocuments, activeDocument);
}
