import { practiceRealm, workspaceWritable } from "./activity";

const practice = new Map<string, string>();

/** `keep` names keys that survive, such as the records of files a practice lesson wrote. */
export function resetPracticePreferences(keep: readonly string[] = []): void {
  if (!practiceRealm()) return;
  for (const key of [...practice.keys()]) if (!keep.some((name) => key.endsWith(`:${name}`))) practice.delete(key);
}

/** Practice layout preferences live only in the current editor realm. */
export function readPreference(key: string, session = false): string | null {
  if (practiceRealm()) return practice.get(`${session}:${key}`) ?? null;
  try { return (session ? sessionStorage : localStorage).getItem(key); } catch { return null; }
}
export function writePreference(key: string, value: string, session = false): void {
  if (practiceRealm()) { practice.set(`${session}:${key}`, value); return; }
  if (!workspaceWritable()) return;
  (session ? sessionStorage : localStorage).setItem(key, value);
}
export function removePreference(key: string, session = false): void {
  if (practiceRealm()) { practice.delete(`${session}:${key}`); return; }
  if (!workspaceWritable()) return;
  (session ? sessionStorage : localStorage).removeItem(key);
}
