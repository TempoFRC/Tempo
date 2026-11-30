import { assertBindingsPlainData, BindingsBoundaryError, parseWorkspaceBindings, type WorkspaceBindings } from "../features/bindings/bindingsModel";
import { migrateWorkspaceBindings } from "../features/bindings/migration";
import {
  BINDINGS_STORAGE_FILE, BINDINGS_STORAGE_KEY, enqueueBindingsPersistence, loadBindings, persistBindings, useBindingsStore,
} from "../features/bindings/bindingsStore";
import { loadPersistedChecked, persistChecked } from "./persist";
import { useRobotStore } from "../features/robot/robotStore";

/**
 * A registry write interrupted before it finished leaves its bindings here. The
 * journal's `fsms` member holds definitions the editor does not load and is not read.
 */
export const BINDINGS_JOURNAL_KEY = "tempo.bindings-fsms-journal.v1";
export const BINDINGS_JOURNAL_FILE = "tempo-bindings-fsms-journal-v1.json";

function journalBindings(raw: unknown): WorkspaceBindings {
  assertBindingsPlainData(raw);
  if (raw === null || typeof raw !== "object" || Array.isArray(raw)) throw new BindingsBoundaryError("Invalid bindings journal");
  const value = raw as Record<string, unknown>;
  if (value.version !== 1) throw new BindingsBoundaryError("Unsupported bindings journal version");
  return parseWorkspaceBindings(value.bindings);
}

/** finish an interrupted registry write, then publish the registry before any document reads it. */
export async function hydrateBindings(): Promise<void> {
  try {
    const pending = await loadPersistedChecked(BINDINGS_JOURNAL_KEY, BINDINGS_JOURNAL_FILE);
    if (pending !== undefined && pending !== null) {
      const bindings = journalBindings(pending);
      await enqueueBindingsPersistence(async () => {
        await persistChecked(BINDINGS_STORAGE_KEY, BINDINGS_STORAGE_FILE, bindings);
        await persistChecked(BINDINGS_JOURNAL_KEY, BINDINGS_JOURNAL_FILE, null);
      });
    }
    const migrated = migrateWorkspaceBindings(await loadBindings(), useRobotStore.getState().config);
    if (migrated.changed) await persistBindings(migrated.bindings);
    useBindingsStore.getState().replaceAll(migrated.bindings);
    const { commands: _commands, ...robot } = useRobotStore.getState().config;
    useRobotStore.setState({ config: robot });
  } catch (error) {
    useBindingsStore.setState({ migrationError: error instanceof Error ? error.message : String(error), hydrated: true });
  }
}
