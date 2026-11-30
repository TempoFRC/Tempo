import { create } from "zustand";

export type BindingKind = "command" | "sensor" | "extension";

/** unsaved creation state is local to the current editing session. */
export const useBindingEditorStore = create<{
  creating: BindingKind | null;
  draftLabel: string;
  draftCode: string;
  /** the name a new draft starts with, such as a path's unlinked command name. */
  seed: string;
  start: (kind: BindingKind, seed?: string) => void;
  finish: () => void;
}>((set) => ({
  creating: null,
  draftLabel: "",
  draftCode: "",
  seed: "",
  start: (creating, seed = "") => set({ creating, draftLabel: seed, draftCode: "", seed }),
  finish: () => set({ creating: null, draftLabel: "", draftCode: "", seed: "" }),
}));
