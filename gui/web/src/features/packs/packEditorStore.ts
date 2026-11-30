import { create } from "zustand";
import { usePackStore, type FieldImage, type PackDoc , type PackTags } from "./packStore";
import { blockAtLine, locateError, tomlBlocks, type TomlBlock } from "./toml/tomlSyntax";
import type { PackResult } from "../../planner/types";
import { quantizeImageEdit, quantizePackEdits } from "./toml/editPrecision";
import { isCompletePackToml } from "./toml/tomlDocument";
import { packView } from "./packDoc";
import type { FieldOrigin } from "../../canvas/view/transform";

export interface PackEditToken { id: string | null; revision: number }
export interface PackParseToken extends PackEditToken { toml: string }
export type PackShapeRef = Pick<PackResult["shapes"][number], "id" | "cat" | "alliance">;

export function samePackShape(a: PackShapeRef | null, b: PackShapeRef | null): boolean {
  return a !== null && b !== null && a.id === b.id && a.cat === b.cat
    && (a.alliance ?? "neutral").toLowerCase() === (b.alliance ?? "neutral").toLowerCase();
}

function blockShape(block: TomlBlock, id = block.id): PackShapeRef | null {
  const cat = block.table === "obstacles" ? "obstacle" : block.table === "terrain" ? "terrain"
    : block.table === "regions" ? block.effect === "avoid" ? "avoid" : "zone" : null;
  return id && cat ? { id, cat, alliance: block.alliance ?? "blue" } : null;
}

interface PackDocumentSnapshot {
  committedToml: string;
  toml: string;
  fieldImage: FieldImage | null;
  tags: PackTags | null;
}

interface PackGesture { before: PackDocumentSnapshot; depth: number }

const HISTORY_LIMIT = 80;
const TYPING_COALESCE_MS = 500;
let nextGestureId = 0;

/**
 * the pack being edited. `toml` is the document; `derived` is what the core
 * made of it. There is no third representation, so the text and the field
 * cannot disagree: the field is only ever a picture of the last text that
 * parsed.
 */
interface PackEditorState {
  committedToml: string;
  id: string | null;
  toml: string;
  fieldImage: FieldImage | null;
  /** the core's reading of the last TOML that parsed. Survives a broken edit. */
  derived: PackResult | null;
  /** the TOML that produced `derived`, so the render can say it is behind. */
  derivedToml: string | null;
  parseError: string | null;
  /** where the error points, and whether the position is certain. */
  errorLine: number | null;
  errorExact: boolean;
  /** shape id under the pointer, from either pane. */
  hoveredShapeId: string | null;
  /** surveyed points from the attached layout, drawn over the field. */
  tags: PackTags | null;
  /** which field dimension the pointer is over, so the canvas can show it. */
  hoveredDimension: "length" | "width" | null;
  /** while true, dragging the field moves the backdrop instead of selecting. */
  alignBackdrop: boolean;
  /** names are unique only within a category and alliance. */
  selectedShape: PackShapeRef | null;
  /** caret line, for the block highlight and the field selection. */
  cursorLine: number;
  snap: boolean;
  gridM: number;
  past: PackDocumentSnapshot[];
  future: PackDocumentSnapshot[];
  revision: number;
  imageRevision: number;
  parseRevision: number;
  restoreRevision: number;
  gestureId: number | null;
  _gesture: PackGesture | null;
  _lastEditKey: string | null;
  _lastEditAt: number;
  load: (doc: PackDoc) => void;
  editDocument: (patch: Partial<PackDocumentSnapshot>, coalesceKey?: string) => void;
  setToml: (toml: string) => void;
  setFieldImage: (image: FieldImage | null) => void;
  beginImageEdit: () => void;
  applyMetadataImage: (image: FieldImage | null, token: PackEditToken) => void;
  undo: () => void;
  redo: () => void;
  beginGesture: () => number;
  endGesture: (id?: number) => void;
  setDerived: (d: PackResult | null, forToml: string, token?: PackParseToken) => void;
  setParseError: (message: string | null, token?: PackParseToken) => void;
  hoverShape: (id: string | null) => void;
  setTags: (tags: PackTags | null) => void;
  hoverDimension: (which: "length" | "width" | null) => void;
  setAlignBackdrop: (on: boolean) => void;
  selectShape: (shape: PackShapeRef | null) => void;
  setCursorLine: (line: number) => void;
  setSnap: (b: boolean) => void;
  save: (commit?: boolean) => void;
}

const initial = {
  id: null as string | null,
  toml: "",
  committedToml: "",
  fieldImage: null as FieldImage | null,
  derived: null as PackResult | null,
  derivedToml: null as string | null,
  parseError: null as string | null,
  errorLine: null as number | null,
  errorExact: true,
  hoveredShapeId: null as string | null,
  tags: null as PackTags | null,
  hoveredDimension: null as "length" | "width" | null,
  alignBackdrop: false,
  selectedShape: null as PackShapeRef | null,
  cursorLine: 0,
  snap: true,
  gridM: 0.5,
  past: [] as PackDocumentSnapshot[],
  future: [] as PackDocumentSnapshot[],
  revision: 0,
  imageRevision: 0,
  parseRevision: 0,
  restoreRevision: 0,
  gestureId: null as number | null,
  _gesture: null as PackGesture | null,
  _lastEditKey: null as string | null,
  _lastEditAt: 0,
};

const snapshot = (state: PackDocumentSnapshot): PackDocumentSnapshot => ({
  committedToml: state.committedToml, toml: state.toml, fieldImage: state.fieldImage, tags: state.tags,
});

function sameImage(a: FieldImage | null, b: FieldImage | null): boolean {
  return a === b || (a !== null && b !== null && a.dataUrl === b.dataUrl && a.opacity === b.opacity
    && a.locked === b.locked && a.align.p0[0] === b.align.p0[0] && a.align.p0[1] === b.align.p0[1]
    && a.align.p1[0] === b.align.p1[0] && a.align.p1[1] === b.align.p1[1]);
}

function sameTags(a: PackTags | null, b: PackTags | null): boolean {
  return a === b || (a !== null && b !== null && a.source === b.source && a.fieldLen === b.fieldLen
    && a.fieldWid === b.fieldWid && a.points.length === b.points.length
    && a.points.every((point, index) => point.id === b.points[index].id && point.x === b.points[index].x && point.y === b.points[index].y));
}

const sameDocument = (a: PackDocumentSnapshot, b: PackDocumentSnapshot): boolean =>
  a.toml === b.toml && sameImage(a.fieldImage, b.fieldImage) && sameTags(a.tags, b.tags);

const currentParse = (state: PackEditorState, token: PackParseToken | undefined): boolean =>
  token === undefined || (token.id === state.id && token.toml === state.toml && token.revision === state.parseRevision);

const clearedDiagnostic = { parseError: null, errorLine: null, errorExact: true };

export const usePackEditorStore = create<PackEditorState>((set, get) => {
  const editDocument = (patch: Partial<PackDocumentSnapshot>, coalesceKey?: string, recordHistory = true) => {
    const state = get();
    const toml = patch.toml === undefined ? state.toml : coalesceKey === "toml" ? patch.toml : quantizePackEdits(patch.toml, state.committedToml);
    const next: PackDocumentSnapshot = {
      toml, committedToml: patch.committedToml ?? (patch.toml !== undefined && coalesceKey !== "toml" ? toml : state.committedToml),
      fieldImage: patch.fieldImage === undefined ? state.fieldImage : patch.fieldImage,
      tags: patch.tags === undefined ? state.tags : patch.tags,
    };
    if (sameDocument(state, next)) {
      if (next.committedToml !== state.committedToml) set({ committedToml: next.committedToml });
      return;
    }
    const now = Date.now();
    const coalesced = coalesceKey !== undefined && coalesceKey === state._lastEditKey
      && now - state._lastEditAt < TYPING_COALESCE_MS && state.past.length > 0 && state.future.length === 0;
    const record = recordHistory && state._gesture === null;
    const textChanged = next.toml !== state.toml;
    set({
      ...next,
      revision: state.revision + 1,
      imageRevision: state.imageRevision + (recordHistory && patch.fieldImage !== undefined ? 1 : 0),
      parseRevision: state.parseRevision + (textChanged ? 1 : 0),
      ...(textChanged ? clearedDiagnostic : {}),
      ...(next.fieldImage === null ? { alignBackdrop: false } : {}),
      ...(record ? {
        past: coalesced ? state.past : [...state.past, snapshot(state)].slice(-HISTORY_LIMIT),
        future: [], _lastEditKey: coalesceKey ?? null, _lastEditAt: now,
      } : {}),
    });
  };
  const endGesture = (id?: number, force = false) => {
    const state = get();
    const gesture = state._gesture;
    if (!gesture || (id !== undefined && id !== state.gestureId)) return;
    if (!force && gesture.depth > 1) {
      set({ _gesture: { ...gesture, depth: gesture.depth - 1 } });
      return;
    }
    const changed = !sameDocument(gesture.before, state);
    set({
      _gesture: null, gestureId: null, _lastEditKey: null, _lastEditAt: 0,
      ...(changed ? { past: [...state.past, gesture.before].slice(-HISTORY_LIMIT), future: [] } : {}),
    });
  };
  const restore = (next: PackDocumentSnapshot, past: PackDocumentSnapshot[], future: PackDocumentSnapshot[]) => {
    const state = get();
    set({
      ...next, past, future, revision: state.revision + 1, parseRevision: state.parseRevision + 1,
      restoreRevision: state.restoreRevision + 1,
      imageRevision: state.imageRevision + 1,
      ...clearedDiagnostic, hoveredShapeId: null, hoveredDimension: null, selectedShape: null,
      cursorLine: Math.min(state.cursorLine, Math.max(0, next.toml.split("\n").length - 1)),
      alignBackdrop: next.fieldImage !== null && state.alignBackdrop,
      _lastEditKey: null, _lastEditAt: 0,
    });
  };
  return {
  ...initial,
  load: (doc) => set((state) => ({
    ...initial, id: doc.id, toml: doc.toml, committedToml: doc.toml, fieldImage: doc.fieldImage ?? null, tags: doc.tags ?? null,
    revision: state.revision + 1, parseRevision: state.parseRevision + 1, restoreRevision: state.restoreRevision + 1,
    imageRevision: state.imageRevision + 1,
  })),
  editDocument,
  setToml: (toml) => editDocument({ toml }, "toml"),
  setFieldImage: (fieldImage) => editDocument({ fieldImage: quantizeImageEdit(fieldImage, get().fieldImage) }),
  beginImageEdit: () => set((state) => ({ revision: state.revision + 1, imageRevision: state.imageRevision + 1 })),
  // A metadata image belongs to the TOML edit that requested its load.
  applyMetadataImage: (fieldImage, token) => {
    const state = get();
    if (token.id === state.id && token.revision === state.revision) editDocument({ fieldImage }, undefined, false);
  },
  beginGesture: () => {
    const state = get();
    if (state._gesture) {
      set({ _gesture: { ...state._gesture, depth: state._gesture.depth + 1 } });
      return state.gestureId!;
    }
    const gestureId = ++nextGestureId;
    set({ gestureId, _gesture: { before: snapshot(state), depth: 1 }, _lastEditKey: null, _lastEditAt: 0 });
    return gestureId;
  },
  endGesture,
  undo: () => {
    endGesture(undefined, true);
    const state = get();
    const next = state.past.at(-1);
    if (next) restore(next, state.past.slice(0, -1), [...state.future, snapshot(state)].slice(-HISTORY_LIMIT));
  },
  redo: () => {
    endGesture(undefined, true);
    const state = get();
    const next = state.future.at(-1);
    if (next) restore(next, [...state.past, snapshot(state)].slice(-HISTORY_LIMIT), state.future.slice(0, -1));
  },
  setDerived: (derived, forToml, token) => set((state) =>
    forToml === state.toml && currentParse(state, token)
      ? { derived, derivedToml: forToml, ...clearedDiagnostic } : state),
  setParseError: (message, token) => set((st) => {
    if (!currentParse(st, token)) return st;
    if (!message) return { parseError: null, errorLine: null, errorExact: true };
    const at = locateError(st.toml, message);
    return { parseError: message, errorLine: at.line, errorExact: at.exact };
  }),
  hoverShape: (hoveredShapeId) => set({ hoveredShapeId }),
  setTags: (tags) => editDocument({ tags }),
  hoverDimension: (hoveredDimension) => set({ hoveredDimension }),
  setAlignBackdrop: (alignBackdrop) => set({ alignBackdrop }),
  selectShape: (shape) => set({ selectedShape: shape ? { id: shape.id, cat: shape.cat, alliance: shape.alliance } : null, hoveredShapeId: null }),
  setCursorLine: (cursorLine) => set((st) => {
    const block = blockAtLine(tomlBlocks(st.toml), cursorLine);
    const selectedShape = block ? blockShape(block, block.mirrorHLine === cursorLine ? block.mirrorH : block.id) : null;
    if (cursorLine === st.cursorLine && (samePackShape(selectedShape, st.selectedShape) || selectedShape === st.selectedShape)) return st;
    return { cursorLine, selectedShape };
  }),
  setSnap: (snap) => set({ snap }),
  save: (commit = true) => {
    if (commit) editDocument({ toml: get().toml });
    const { id, toml, fieldImage, tags } = get();
    if (!id) return;
    const store = usePackStore.getState();
    store.setPackToml(id, toml, !commit || !isCompletePackToml(toml));
    store.setFieldImage(id, fieldImage);
    store.setPackTags(id, tags);
  },
  };
});

/** blocks of the current document, for the editor's active-block tint. */
export const selectBlocks = (st: Pick<PackEditorState, "toml">): TomlBlock[] => tomlBlocks(st.toml);

/** the line range of a shape id, for scrolling the caret to a clicked shape. */
export function blockLinesForShape(toml: string, shape: PackShapeRef | string | null): { from: number; to: number } | null {
  if (!shape) return null;
  const id = typeof shape === "string" ? shape : shape.id;
  const blocks = tomlBlocks(toml);
  const candidates = [...blocks.filter((x) => x.id === id), ...blocks.filter((x) => x.mirrorH === id)];
  const b = typeof shape === "string" ? candidates[0]
    : candidates.find((block) => samePackShape(blockShape(block, id), shape))
      ?? (shape.alliance?.toLowerCase() === "red"
        ? candidates.find((block) => samePackShape(blockShape(block, id), { ...shape, alliance: "blue" })) : undefined);
  return b ? { from: b.startLine, to: b.endLine } : null;
}

/** the coordinate origin of the TOML that produced `derived`; a corner origin until one parses. */
export const selectDerivedOrigin = (st: Pick<PackEditorState, "derivedToml">): FieldOrigin =>
  (st.derivedToml !== null ? packView(st.derivedToml)?.origin : undefined) ?? "alwaysBlue";

/** the `[meta]` year of the TOML that produced `derived`, once one parses. */
export const selectDerivedYear = (st: Pick<PackEditorState, "derivedToml">): number | undefined =>
  st.derivedToml !== null ? packView(st.derivedToml)?.year : undefined;

/** true when the drawn field is behind the text (the current TOML has not parsed). */
export const selectStale = (st: Pick<PackEditorState, "toml" | "derivedToml">): boolean =>
  st.derivedToml !== null && st.derivedToml !== st.toml;
