import type { PracticeCodeDraft } from "./codeDrafts";
import { decodePractice, practiceSettingKeys, type PracticeWorkspace } from "./practiceWorkspace";

export interface StepSnapshot {
  workspace: PracticeWorkspace;
  codeDrafts: Record<string, PracticeCodeDraft>;
  document: string | null;
  selected: number | null;
}
interface Change { path: string[]; value?: unknown }
export interface StepUndo { id: string; changes: Change[] }
export interface StepStart { id: string; snapshot: StepSnapshot }
const copy = <T,>(value: T): T => JSON.parse(JSON.stringify(value));
const object = (value: unknown): value is Record<string, unknown> => !!value && typeof value === "object" && !Array.isArray(value);
const safe = (key: string) => !["__proto__", "constructor", "prototype"].includes(key);

function difference(from: unknown, to: unknown, path: string[] = []): Change[] {
  if (JSON.stringify(from) === JSON.stringify(to)) return [];
  if (object(from) && object(to)) return [...new Set([...Object.keys(from), ...Object.keys(to)])]
    .flatMap((key) => difference(from[key], to[key], [...path, key]));
  return [{ path, ...(to === undefined ? {} : { value: to }) }];
}

const practiceSetting = (key: string) => (practiceSettingKeys as readonly string[]).includes(key);
const practiceSettings = (value: Record<string, unknown>) => Object.fromEntries(Object.entries(value).filter(([key]) => practiceSetting(key)));

function practiceChange(change: Change): Change[] {
  const { path, value } = change;
  if (path[0] !== "workspace") return [change];
  if (path[1] === "settings") {
    if (path.length > 2 && !practiceSetting(path[2])) return [];
    if (path.length === 2 && object(value)) return [{ path, value: practiceSettings(value) }];
  }
  if (path.length === 1 && object(value) && object(value.settings))
    return [{ path, value: { ...value, settings: practiceSettings(value.settings) } }];
  return [change];
}

/** Adjacent step starts share unchanged documents; only reverse edits are persisted. */
export function encodeStarts(starts: StepStart[], current: StepSnapshot): StepUndo[] {
  let next = copy(current);
  return [...starts].reverse().map(({ id, snapshot }) => {
    const previous = copy(snapshot), changes = difference(next, previous);
    next = previous;
    return { id, changes };
  }).reverse();
}

export function decodeUndo(value: unknown, ids: readonly string[]): StepUndo[] {
  if (!Array.isArray(value) || value.length > ids.length) return [];
  let index = -1;
  for (const entry of value) {
    const next = ids.indexOf(entry?.id);
    if (next <= index || !Array.isArray(entry?.changes) || entry.changes.length > 2000) return [];
    index = next;
    for (const change of entry.changes) {
      if (!Array.isArray(change?.path) || !change.path.length || change.path.length > 32
        || !change.path.every((key: unknown) => typeof key === "string" && safe(key))) return [];
    }
  }
  return (value as StepUndo[]).map(({ id, changes }) => ({ id, changes: changes.flatMap(practiceChange) }));
}

export function restoreStarts(entries: StepUndo[], current: StepSnapshot): StepStart[] {
  try {
    let next = copy(current);
    return [...entries].reverse().map(({ id, changes }) => {
      const previous = copy(next);
      for (const { path, value } of changes) {
        let target = previous as unknown as Record<string, unknown>;
        for (const key of path.slice(0, -1)) {
          if (!safe(key) || !Object.hasOwn(target, key) || !object(target[key])) throw new Error("Invalid step history.");
          target = target[key];
        }
        const key = path.at(-1)!;
        if (!safe(key)) throw new Error("Invalid step history.");
        if (value === undefined) delete target[key]; else target[key] = copy(value);
      }
      const workspace = decodePractice(previous.workspace);
      if (!workspace || previous.document !== null && !workspace.bundle.paths[previous.document]
        || previous.selected !== null && (!Number.isSafeInteger(previous.selected) || previous.selected < 0 || previous.selected > 127)
        || !object(previous.codeDrafts) || Object.entries(previous.codeDrafts).some(([key, draft]) => !draft
          || !["java", "python", "cpp"].includes(draft.language) || typeof draft.document !== "string"
          || key !== `${draft.document}:${draft.language}` || typeof draft.text !== "string" || draft.text.length > 32_000
          || typeof draft.valid !== "boolean")) throw new Error("Invalid step snapshot.");
      next = previous;
      return { id, snapshot: { ...previous, workspace } };
    }).reverse();
  } catch { return []; }
}
