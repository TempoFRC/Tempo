import { createQuantizedStore } from "../../units/quantizedStore";
import { loadPersistedChecked, persistChecked } from "../../workspace/persist";
import { practiceRealm } from "../../workspace/activity";
import { BindingsBoundaryError, EMPTY_WORKSPACE_BINDINGS, parseWorkspaceBindings, type WorkspaceBindings } from "./bindingsModel";
import { withDerivedCodeNames } from "./codeNames";
import { quantizeDocument } from "../../units/documentPrecision";

/** the registry as the editor holds it: parsed, with each blank code name spelled from its name. */
const normalized = (raw: unknown, previous?: WorkspaceBindings): WorkspaceBindings =>
  parseWorkspaceBindings(withDerivedCodeNames(parseWorkspaceBindings(raw), previous));

export const BINDINGS_STORAGE_KEY = "tempo.bindings.v1";
export const BINDINGS_STORAGE_FILE = "tempo-bindings-v1.json";

export const loadBindings = (): Promise<unknown | undefined> => loadPersistedChecked(BINDINGS_STORAGE_KEY, BINDINGS_STORAGE_FILE);

let persistence: Promise<void> = Promise.resolve();

export function enqueueBindingsPersistence(operation: () => Promise<void>): Promise<void> {
  const next = persistence.catch(() => {}).then(operation);
  persistence = next;
  return next;
}

let replacements = 0;
export function beginBindingsReplacement(): void {
  replacements++;
  useBindingsStore.setState({ replacementPending: true });
}

export function endBindingsReplacement(): void {
  replacements--;
  useBindingsStore.setState({ replacementPending: replacements > 0 });
}

/** Closing editors cannot write their old documents during replacement or recovery. */
export function canSaveWorkspaceEdits(): boolean {
  const state = useBindingsStore.getState();
  return !state.replacementPending && !state.recoveryRequired;
}

export function assertBindingsEditable(): void {
  const state = useBindingsStore.getState();
  if (state.replacementPending || state.recoveryRequired) {
    const message = state.recoveryRequired
      ? "Workspace recovery is required before editing. Retry the import or reload to complete it."
      : "Workspace replacement is in progress. Try the edit again after it finishes.";
    useBindingsStore.setState({ migrationError: message });
    throw new BindingsBoundaryError(message);
  }
}

/** registry writes complete before migrated documents can be published. */
export function persistBindings(bindings: WorkspaceBindings): Promise<void> {
  const validated = parseWorkspaceBindings(bindings);
  if (practiceRealm()) return Promise.resolve();
  return enqueueBindingsPersistence(() => persistChecked(BINDINGS_STORAGE_KEY, BINDINGS_STORAGE_FILE, validated));
}

interface BindingsStoreState {
  bindings: WorkspaceBindings;
  hydrated: boolean;
  migrationError: string | null;
  replacementPending: boolean;
  recoveryRequired: boolean;
  setBindings: (patch: Partial<WorkspaceBindings> | ((bindings: WorkspaceBindings) => WorkspaceBindings)) => void;
  replaceAll: (bindings: WorkspaceBindings) => void;
  hydrate: () => Promise<void>;
}

export const useBindingsStore = createQuantizedStore<BindingsStoreState>(["bindings"], (set, get) => ({
  bindings: structuredClone(EMPTY_WORKSPACE_BINDINGS), hydrated: false, migrationError: null, replacementPending: false, recoveryRequired: false,
  setBindings: patch => {
    assertBindingsEditable();
    const previous = structuredClone(get().bindings);
    const bindings = normalized(typeof patch === "function" ? patch(structuredClone(previous)) : { ...previous, ...patch }, previous);
    set({ bindings, migrationError: null });
    void persistBindings(bindings).catch(error => set({ migrationError: error instanceof Error ? error.message : "Bindings could not be saved" }));
  },
  replaceAll: bindings => set({ bindings: normalized(bindings), migrationError: null, hydrated: true }),
  hydrate: async () => {
    try {
      const raw = await loadBindings();
      const bindings = raw === undefined ? structuredClone(EMPTY_WORKSPACE_BINDINGS) : normalized(raw);
      if (raw !== undefined && quantizeDocument(raw) !== raw) await persistBindings(bindings);
      set({ bindings, hydrated: true, migrationError: null });
    } catch (error) {
      set({ hydrated: true, migrationError: error instanceof Error ? error.message : "Bindings could not be loaded" });
    }
  },
}));
