import { create, type StateCreator, type StoreApi } from "zustand";
import { quantizeDocument } from "./documentPrecision";

/** Actions, hydration, undo, and external setState publish the same authored precision. */
export function createQuantizedStore<T>(fields: readonly (keyof T)[], initialize: StateCreator<T>, options: { draftText?: boolean } = {}) {
  const normalize = <S extends Partial<T>>(state: S): S => {
    let next = state;
    for (const key of fields) {
      if (!Object.hasOwn(state, key)) continue;
      const value = quantizeDocument(state[key], String(key), !options.draftText);
      if (!Object.is(value, state[key])) {
        if (next === state) next = { ...state };
        next[key] = value;
      }
    }
    return next;
  };
  return create<T>((set, get, api) => {
    const commit: StoreApi<T>["setState"] = (patch, replace) => set((state) =>
      normalize(typeof patch === "function" ? (patch as (state: T) => T | Partial<T>)(state) : patch), replace);
    api.setState = commit;
    return normalize(initialize(commit, get, api));
  });
}
