import { create } from "zustand";
import { readPreference, writePreference } from "../workspace/preferences";

/** the documents the Paths, Autos and Field tabs open, and the quick switch lists as Recent. */
export type DocumentKind = "path" | "auto" | "pack";
type Recent = Record<DocumentKind, readonly string[]>;

const KEY = "tempo-recent-documents";
/** how many documents each Recent list keeps, most recent first. */
export const RECENT_LIMIT = 5;
const EMPTY: Recent = { path: [], auto: [], pack: [] };

function load(): Recent {
  try {
    const raw: unknown = JSON.parse(readPreference(KEY) ?? "null");
    if (!raw || typeof raw !== "object") return EMPTY;
    const ids = (value: unknown) => Array.isArray(value)
      ? value.filter((id): id is string => typeof id === "string" && id.length > 0).slice(0, RECENT_LIMIT) : [];
    const record = raw as Record<string, unknown>;
    return { path: ids(record.path), auto: ids(record.auto), pack: ids(record.pack) };
  } catch { return EMPTY; }
}

interface RecentState {
  recent: Recent;
  /** moves `id` to the front of its kind's list. */
  opened: (kind: DocumentKind, id: string) => void;
  /** reads the stored lists again, as a new workspace realm starts. */
  reload: () => void;
}

export const useRecentDocuments = create<RecentState>((set, get) => ({
  recent: load(),
  opened: (kind, id) => {
    const current = get().recent;
    if (current[kind][0] === id) return;
    const recent = { ...current, [kind]: [id, ...current[kind].filter((entry) => entry !== id)].slice(0, RECENT_LIMIT) };
    set({ recent });
    try { writePreference(KEY, JSON.stringify(recent)); } catch { /* kept for this session. */ }
  },
  reload: () => set({ recent: load() }),
}));

/** the Recent list of a kind, without documents that no longer exist. */
export function recentIds(recent: readonly string[], exists: (id: string) => boolean): string[] {
  return recent.filter(exists);
}
