/** undo history for a document store: snapshots of the undoable slice. */
export interface History<S> { past: S[]; future: S[] }

export const HISTORY_LIMIT = 100;

export const emptyHistory = <S,>(): History<S> => ({ past: [], future: [] });

/** call before a mutation with the pre-mutation snapshot. */
export function record<S>(h: History<S>, snapshot: S, limit = HISTORY_LIMIT): History<S> {
  return { past: [...h.past, snapshot].slice(-limit), future: [] };
}

export function undo<S>(h: History<S>, current: S): { state: S; history: History<S> } | null {
  if (h.past.length === 0) return null;
  const state = h.past[h.past.length - 1];
  return { state, history: { past: h.past.slice(0, -1), future: [...h.future, current] } };
}

export function redo<S>(h: History<S>, current: S): { state: S; history: History<S> } | null {
  if (h.future.length === 0) return null;
  const state = h.future[h.future.length - 1];
  return { state, history: { past: [...h.past, current], future: h.future.slice(0, -1) } };
}
