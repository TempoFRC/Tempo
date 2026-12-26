import { assertBindingsPlainData, BindingsBoundaryError, parseWorkspaceBindings, type WorkspaceBindings } from "../features/bindings/bindingsModel";
import { migrateWorkspaceBindings } from "../features/bindings/migration";
import {
  BINDINGS_STORAGE_FILE, BINDINGS_STORAGE_KEY, enqueueBindingsPersistence, loadBindings, persistBindings, useBindingsStore,
} from "../features/bindings/bindingsStore";
import { loadPersistedChecked, persistChecked, RecordAccessError, StoredRecordError } from "./persist";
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

/** save the record in `file`; a failure names that record and is tried again, with nothing set aside. */
async function saving(key: string, file: string, save: () => Promise<void>): Promise<void> {
  try { await save(); } catch (error) { throw new RecordAccessError(key, file, error); }
}

/**
 * finish an interrupted registry write, then publish the registry before any document reads it.
 * Resolves to what stopped it, or null once the registry is published: a StoredRecordError for a
 * journal or registry that cannot be read as one, which can be set aside, and a RecordAccessError
 * for a write that failed, which leaves both records as they are for another try.
 */
export async function hydrateBindings(): Promise<StoredRecordError | RecordAccessError | null> {
  let record = { key: BINDINGS_JOURNAL_KEY, file: BINDINGS_JOURNAL_FILE };
  try {
    const pending = await loadPersistedChecked(BINDINGS_JOURNAL_KEY, BINDINGS_JOURNAL_FILE);
    if (pending !== undefined && pending !== null) {
      const bindings = journalBindings(pending);
      await enqueueBindingsPersistence(async () => {
        await saving(BINDINGS_STORAGE_KEY, BINDINGS_STORAGE_FILE, () => persistChecked(BINDINGS_STORAGE_KEY, BINDINGS_STORAGE_FILE, bindings));
        await saving(BINDINGS_JOURNAL_KEY, BINDINGS_JOURNAL_FILE, () => persistChecked(BINDINGS_JOURNAL_KEY, BINDINGS_JOURNAL_FILE, null));
      });
    }
    record = { key: BINDINGS_STORAGE_KEY, file: BINDINGS_STORAGE_FILE };
    const migrated = migrateWorkspaceBindings(await loadBindings(), useRobotStore.getState().config);
    if (migrated.changed) await saving(BINDINGS_STORAGE_KEY, BINDINGS_STORAGE_FILE, () => persistBindings(migrated.bindings));
    useBindingsStore.getState().replaceAll(migrated.bindings);
    const { commands: _commands, ...robot } = useRobotStore.getState().config;
    useRobotStore.setState({ config: robot });
    return null;
  } catch (error) {
    const failure = error instanceof RecordAccessError ? error : new StoredRecordError(record.key, record.file, error);
    useBindingsStore.setState({ migrationError: failure.message, hydrated: true });
    return failure;
  }
}
