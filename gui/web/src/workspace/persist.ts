import { isTauri, writeFile, readFile } from "../platform/tauriBridge";
import { practiceRealm, workspaceCurrent, workspaceGeneration, workspaceWritable } from "./activity";

let fileWrites: Promise<void> = Promise.resolve();

function writeOrdered(file: string, json: string): Promise<void> {
  // Saves accepted by the workspace remain durable across activity changes.
  const next = fileWrites.catch(() => {}).then(() => writeFile(file, json));
  fileWrites = next;
  return next;
}

export async function settleWorkspaceWrites(): Promise<void> {
  let pending;
  do {
    pending = fileWrites;
    await pending.catch(() => {});
  } while (pending !== fileWrites);
}

/** A stored record the workspace could not load or finish. `file` names it in the app data folder, `key` in browser storage. */
export class StoredRecordError extends Error {
  constructor(readonly key: string, readonly file: string, cause: unknown) {
    super(cause instanceof Error ? cause.message : String(cause));
    this.name = "StoredRecordError";
  }
}

/**
 * A record file a load or a save could not get through: a write that failed, or a file
 * another record's save has to read first. The record it belongs to may be sound, so
 * nothing is set aside. `file` names what to look at, and the step is tried again.
 */
export class RecordAccessError extends Error {
  constructor(readonly key: string, readonly file: string, cause: unknown) {
    super(cause instanceof Error ? cause.message : String(cause));
    this.name = "RecordAccessError";
  }
}

/** a file a write left with nothing in it: empty, or only whitespace or NUL bytes. */
const holdsNothing = (text: string) => /^[\s\0]*$/.test(text);

const notFound = (error: unknown) => /\(os error (?:2|3)\)/.test(String(error));

/** the name a copy of `file` is kept under beside it, as `tempo-paths-v2.damaged-<ms>.json`. */
function besideName(file: string, kind: "damaged" | "set-aside" | "browser-copy"): string {
  return `${file.replace(/\.json$/, "")}.${kind}-${Date.now()}.json`;
}

/**
 * the browser copy of a record whose desktop file was written. A copy the
 * browser has no room for is removed, so a later fallback never loads an older
 * version than the file holds.
 */
function keepRecoveryCopy(key: string, json: string): void {
  try { localStorage.setItem(key, json); } catch {
    try { localStorage.removeItem(key); } catch { /* storage unavailable */ }
  }
}

export function loadLocal<T>(key: string): T | null {
  if (!workspaceWritable()) return null;
  try {
    const raw = localStorage.getItem(key);
    return raw ? (JSON.parse(raw) as T) : null;
  } catch {
    return null; // corrupt JSON / private mode
  }
}

export function save(key: string, file: string, value: unknown): void {
  if (!workspaceWritable()) return;
  savePreferences(key, file, value);
}

/** Save an authored document record, reporting both synchronous and desktop failures. */
export function saveProjectRecord(key: string, file: string, value: unknown): void | Promise<void> {
  if (!workspaceWritable()) return;
  const json = JSON.stringify(value);
  if (!isTauri()) {
    localStorage.setItem(key, json);
    return;
  }
  keepRecoveryCopy(key, json);
  return writeOrdered(file, json);
}

/** Parent preferences remain writable while its authored workspace is suspended. */
export function savePreferences(key: string, file: string, value: unknown): void {
  if (practiceRealm()) return;
  const json = JSON.stringify(value);
  if (!isTauri()) {
    try { localStorage.setItem(key, json); } catch { /* private mode */ }
    return;
  }
  keepRecoveryCopy(key, json);
  void writeOrdered(file, json).catch(() => { /* best-effort */ });
}

/**
 * the desktop file's text, or null when there is no file. A file that holds
 * nothing reads as none. Text that is not JSON was left by a write that did not
 * finish; it is kept beside the file under a `damaged` name and reads as none.
 * The file is then emptied, so a later start finds no file and keeps no second
 * copy while the record waits for its next save.
 */
async function desktopRecord(file: string): Promise<{ value: unknown } | null> {
  let raw: unknown;
  try { raw = await readFile(file); } catch (error) {
    if (notFound(error)) return null;
    throw error;
  }
  if (typeof raw !== "string" || holdsNothing(raw)) return null;
  try { return { value: JSON.parse(raw) }; } catch {
    await writeOrdered(besideName(file, "damaged"), raw);
    await writeOrdered(file, "").catch(() => { /* the next start keeps another copy */ });
    return null;
  }
}

/** The desktop file wins; a missing, empty or damaged file falls back to the browser copy. */
export async function loadPersisted<T>(key: string, file: string): Promise<T | null> {
  if (!workspaceWritable()) return null;
  if (isTauri()) {
    try {
      const stored = await desktopRecord(file);
      if (stored) return stored.value as T;
    } catch { /* fall through to localStorage */ }
  }
  return loadLocal<T>(key);
}

/**
 * As `loadPersisted`, for records whose contents are validated by the caller.
 * A file that cannot be read, or a damaged one that cannot be kept aside,
 * throws instead of falling back, so fallback data never replaces it.
 */
export async function loadPersistedChecked(key: string, file: string): Promise<unknown | undefined> {
  if (!workspaceWritable()) return undefined;
  if (isTauri()) {
    const stored = await desktopRecord(file);
    if (stored) return stored.value;
  }
  const raw = localStorage.getItem(key);
  return raw === null ? undefined : JSON.parse(raw);
}

/** desktop data is durable before its browser recovery copy is updated. */
export async function persistChecked(key: string, file: string, value: unknown): Promise<void> {
  if (!workspaceWritable()) throw new Error("Workspace persistence is suspended during practice.");
  const generation = workspaceGeneration();
  const json = JSON.stringify(value);
  if (isTauri()) await writeOrdered(file, json);
  if (!workspaceCurrent(generation)) throw new Error("Workspace persistence was suspended.");
  // on desktop the file is the record; in the browser the browser copy is.
  if (isTauri()) keepRecoveryCopy(key, json);
  else localStorage.setItem(key, json);
}

/**
 * Moves a record that stops the workspace from loading out of the way: the
 * desktop file's text and a differing browser copy are kept beside the file
 * under `set-aside` and `browser-copy` names (in the browser, under
 * `<key>.set-aside`), and the record then loads as absent. Other records are
 * not touched.
 */
export async function setAsideRecord(key: string, file: string): Promise<void> {
  const local = localStorage.getItem(key);
  if (isTauri()) {
    let raw: string | null = null;
    try { raw = await readFile(file); } catch (error) {
      if (!notFound(error)) throw error;
    }
    if (raw !== null && !holdsNothing(raw)) await writeOrdered(besideName(file, "set-aside"), raw);
    if (local !== null && local !== raw && !holdsNothing(local)) await writeOrdered(besideName(file, "browser-copy"), local);
    if (raw !== null) await writeOrdered(file, "");
  } else if (local !== null) {
    localStorage.setItem(`${key}.set-aside`, local);
  }
  localStorage.removeItem(key);
}
