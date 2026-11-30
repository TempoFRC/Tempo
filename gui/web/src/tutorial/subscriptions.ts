import type { StoreApi } from "zustand/vanilla";

/** Equality runs on store updates without constructing a projected object. */
export function fieldsEqual<S>(fields: readonly (keyof S)[], next: S, previous: S): boolean {
  for (const field of fields) if (!Object.is(next[field], previous[field])) return false;
  return true;
}

export function observeFields<S>(store: StoreApi<S>, fields: readonly (keyof S)[], changed: (next: S, previous: S) => void): () => void {
  return store.subscribe((next, previous) => {
    if (!fieldsEqual(fields, next, previous)) changed(next, previous);
  });
}

export function observeSlice<S, T>(store: StoreApi<S>, select: (state: S) => T, changed: () => void,
  equal: (next: T, previous: T) => boolean = Object.is): () => void {
  return store.subscribe((next, previous) => {
    if (!equal(select(next), select(previous))) changed();
  });
}
