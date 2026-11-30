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

/** Parent preferences remain writable while its authored workspace is suspended. */
export function savePreferences(key: string, file: string, value: unknown): void {
  if (practiceRealm()) return;
  const json = JSON.stringify(value);
  try { localStorage.setItem(key, json); } catch { /* private mode */ }
  if (isTauri()) void writeOrdered(file, json).catch(() => { /* best-effort */ });
}

export async function loadPersisted<T>(key: string, file: string): Promise<T | null> {
  if (!workspaceWritable()) return null;
  if (isTauri()) {
    try {
      const raw = await readFile(file);
      if (raw) return JSON.parse(raw) as T;
    } catch { /* fall through to localStorage */ }
  }
  return loadLocal<T>(key);
}

/** existing malformed or unreadable files must not be replaced by fallback data. */
export async function loadPersistedChecked(key: string, file: string): Promise<unknown | undefined> {
  if (!workspaceWritable()) return undefined;
  let raw: string | null = null;
  if (isTauri()) {
    try { raw = await readFile(file); } catch (error) {
      if (!/\(os error (?:2|3)\)/.test(String(error))) throw error;
    }
  }
  if (raw === null) raw = localStorage.getItem(key);
  return raw === null ? undefined : JSON.parse(raw);
}

/** desktop data is durable before its browser recovery copy is updated. */
export async function persistChecked(key: string, file: string, value: unknown): Promise<void> {
  if (!workspaceWritable()) throw new Error("Workspace persistence is suspended during practice.");
  const generation = workspaceGeneration();
  const json = JSON.stringify(value);
  if (isTauri()) await writeOrdered(file, json);
  if (!workspaceCurrent(generation)) throw new Error("Workspace persistence was suspended.");
  localStorage.setItem(key, json);
}
