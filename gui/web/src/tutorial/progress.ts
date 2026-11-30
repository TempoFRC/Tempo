import type { Lang } from "../planner/types";
import type { PathProject } from "../workspace/projectStore";
import { parseWorkspace } from "../workspace/workspace";
import { LESSONS, lessonById, seedPath, type Lesson } from "./lessons";
import { decodePractice, type PracticeWorkspace } from "./practiceWorkspace";
import type { PracticeCodeDraft } from "./codeDrafts";
import { decodeUndo, encodeStarts, restoreStarts, type StepUndo } from "./stepHistory";
import { completedQuantities, type QuantityEvidence } from "./quantityEvidence";

export const PROGRESS_KEY = "tempo-tutorial-progress:v1";
const MAX_PROGRESS_CHARS = 256_000;
export interface LessonRecord {
  version: number;
  stepId: string;
  attempt: number;
  attemptId: string;
  revision: number;
  completed: boolean;
  checkpoints: Record<string, "passed" | "skipped">;
  quantities?: QuantityEvidence;
  checkpointRevisions?: Record<string, number>;
  checkpointEpoch?: number;
  draft: PathProject;
  workspace?: PracticeWorkspace;
  codeDrafts?: Record<string, PracticeCodeDraft>;
  stepUndo?: StepUndo[];
  selected: number | null;
  cursorT: number;
  hints: number;
  saved?: { revision: number; writer: string };
}
export interface Progress {
  schema: 1;
  courseVersion: 1;
  language: Lang;
  location: string | null;
  lessons: Record<string, LessonRecord>;
}
type StoragePort = Pick<Storage, "getItem" | "setItem">;

export function freshRecord(lesson: Lesson): LessonRecord {
  return { version: lesson.version, stepId: lesson.steps[0].id, attempt: 0, attemptId: crypto.randomUUID(), revision: 0, completed: false,
    checkpoints: {}, draft: seedPath(lesson.id), selected: null, cursorT: 0, hints: 0 };
}
const emptyProgress = (): Progress => ({ schema: 1, courseVersion: 1, language: "java", location: null, lessons: {} });
const integer = (value: unknown): value is number => Number.isSafeInteger(value) && (value as number) >= 0;

export function attemptCompleted(lesson: Lesson, record?: LessonRecord): boolean {
  return record?.version === lesson.version && lesson.steps.every((step) => record.checkpoints[step.id] === "passed");
}

/** Step, checkpoint and draft share one bounded write, so a reload cannot pair different revisions. */
export function decodeProgress(raw: string): Progress {
  if (raw.length > MAX_PROGRESS_CHARS) throw new Error("Saved practice exceeds the size limit.");
  const value = JSON.parse(raw);
  if (value?.schema !== 1 || value.courseVersion !== 1 || !value.lessons || typeof value.lessons !== "object") {
    throw new Error("Saved practice uses an unsupported format.");
  }
  const progress = emptyProgress();
  if (["java", "python", "cpp"].includes(value.language)) progress.language = value.language;
  for (const lesson of LESSONS) {
    const record = value.lessons[lesson.id];
    if (!record || !integer(record.version)) continue;
    const changed = record.version !== lesson.version;
    if ((!changed && !lesson.steps.some((step) => step.id === record.stepId)) || !integer(record.attempt) || !integer(record.revision)
      || !integer(record.hints) || record.hints > 3 || !Number.isFinite(record.cursorT) || record.cursorT < 0) continue;
    const parsed = parseWorkspace(JSON.stringify({ format: "tempo-workspace", version: 1,
      paths: { "tutorial-route": record.draft } }));
    if (!parsed.ok) continue;
    const draft = parsed.bundle.paths["tutorial-route"];
    if (!draft || draft.id !== "tutorial-route" || draft.waypoints.length > 128) continue;
    const checkpoints: LessonRecord["checkpoints"] = {};
    const workspace = decodePractice(record.workspace);
    if (record.workspace && !workspace) continue;
    const codeDrafts: Record<string, PracticeCodeDraft> = {};
    if (record.codeDrafts && typeof record.codeDrafts === "object") {
      for (const [key, candidate] of Object.entries(record.codeDrafts)) {
        const item = candidate as PracticeCodeDraft;
        if (item && ["java", "python", "cpp"].includes(item.language) && typeof item.document === "string"
          && typeof item.text === "string" && item.text.length < 32_000 && typeof item.valid === "boolean"
          && key === `${item.document}:${item.language}`) codeDrafts[key] = item;
      }
    }
    for (const step of lesson.steps) {
      const result = record.checkpoints?.[step.id];
      if (!changed && (result === "passed" || result === "skipped")) checkpoints[step.id] = result;
    }
    const selected = integer(record.selected) && record.selected < draft.waypoints.length ? record.selected : null;
    const current = workspace && { workspace, codeDrafts, document: "tutorial-route", selected };
    const undo = decodeUndo(record.stepUndo, lesson.steps.map((step) => step.id));
    const starts = current ? restoreStarts(undo, current) : [];
    progress.lessons[lesson.id] = { version: lesson.version, stepId: changed ? lesson.steps[0].id : record.stepId, attempt: record.attempt,
      attemptId: typeof record.attemptId === "string" && record.attemptId.length > 0 && record.attemptId.length <= 80
        ? record.attemptId : `legacy:${record.attempt}`,
      completed: !changed && (record.completed === true || lesson.steps.every((step) => checkpoints[step.id] === "passed")),
      revision: record.revision, checkpoints, checkpointEpoch: integer(record.checkpointEpoch) ? record.checkpointEpoch : 0,
      quantities: completedQuantities(lesson, checkpoints, record.quantities, workspace, starts),
      checkpointRevisions: Object.fromEntries(lesson.steps.flatMap((step) =>
        integer(record.checkpointRevisions?.[step.id]) ? [[step.id, record.checkpointRevisions[step.id]]] : [])),
      draft: changed ? seedPath(lesson.id) : draft, workspace: changed ? undefined : workspace, codeDrafts: changed ? {} : codeDrafts,
      stepUndo: !changed && current ? encodeStarts(starts, current) : [],
      hints: changed ? 0 : record.hints, cursorT: record.cursorT,
      saved: integer(record.saved?.revision) && typeof record.saved?.writer === "string" && record.saved.writer.length <= 80
        ? { revision: record.saved.revision, writer: record.saved.writer } : undefined,
      selected };
  }
  progress.location = typeof value.location === "string" && lessonById(value.location) && progress.lessons[value.location]
    ? value.location : null;
  return progress;
}

const canonical = (value: unknown): string => JSON.stringify(value, (_key, item) => item && typeof item === "object" && !Array.isArray(item)
  ? Object.fromEntries(Object.entries(item).sort(([a], [b]) => a.localeCompare(b))) : item);
const content = (record: LessonRecord | undefined) => canonical(record && { ...record, saved: undefined });
const order = (a?: LessonRecord, b?: LessonRecord) => (a?.saved?.revision ?? 0) - (b?.saved?.revision ?? 0)
  || (a?.checkpointEpoch ?? 0) - (b?.checkpointEpoch ?? 0)
  || (a?.saved?.writer ?? "").localeCompare(b?.saved?.writer ?? "");

function checkpoints(a: LessonRecord, b?: LessonRecord): LessonRecord["checkpoints"] {
  const merged = { ...a.checkpoints };
  if (a.version === b?.version && a.attemptId === b.attemptId && a.revision === b.revision
    && (a.checkpointEpoch ?? 0) === (b.checkpointEpoch ?? 0) && canonical(a.draft) === canonical(b.draft)
    && canonical(a.workspace) === canonical(b.workspace) && canonical(a.codeDrafts) === canonical(b.codeDrafts)
    && canonical(a.quantities ?? {}) === canonical(b.quantities ?? {})
    && canonical(a.stepUndo) === canonical(b.stepUndo)) {
    for (const [step, result] of Object.entries(b.checkpoints)) {
      if (result === "passed" || !merged[step]) merged[step] = result;
    }
  }
  return merged;
}

/** Completion survives a new attempt; its checkpoints belong to one attempt and document revision. */
function mergeChecks(lesson: Lesson, record: LessonRecord, other?: LessonRecord): LessonRecord {
  const merged = { ...record, checkpoints: checkpoints(record, other) };
  const completion = record.version === other?.version && other.completed && (record.attemptId !== other.attemptId
    || (record.checkpointEpoch ?? 0) === (other.checkpointEpoch ?? 0));
  merged.completed = record.completed || completion || attemptCompleted(lesson, merged);
  return merged;
}

/** A saved revision orders each lesson independently; concurrent revisions use a stable writer tie-break. */
function mergeLesson(lesson: Lesson, a?: LessonRecord, b?: LessonRecord): LessonRecord | undefined {
  if (!a) return b && mergeChecks(lesson, b);
  if (!b) return mergeChecks(lesson, a);
  const latest = order(a, b) > 0 ? a : b;
  return mergeChecks(lesson, latest, latest === a ? b : a);
}

export class TutorialProgress {
  value = emptyProgress();
  sessionOnly = false;
  notice: string | null = null;
  private storage: StoragePort | null;
  private baseline = emptyProgress();
  private readonly writer = crypto.randomUUID();
  private listeners = new Set<(changedLessons: string[]) => void>();

  constructor(storage: () => StoragePort = () => localStorage) {
    try {
      this.storage = storage();
      const raw = this.storage.getItem(PROGRESS_KEY);
      if (raw) this.value = decodeProgress(raw);
      else {
        const language = this.storage.getItem("tempo-lang");
        if (language === "java" || language === "python" || language === "cpp") this.value.language = language;
      }
    } catch {
      this.storage = null;
      this.sessionOnly = true;
      this.notice = "Saved practice is unavailable. Progress stays in this session; Download practice keeps a copy.";
    }
    this.baseline = structuredClone(this.value);
  }

  save(): void {
    if (!this.storage) return;
    try {
      const raw = this.storage.getItem(PROGRESS_KEY);
      const remote = raw ? decodeProgress(raw) : emptyProgress();
      const next: Progress = { ...remote, lessons: { ...remote.lessons } };
      const changed: string[] = [];
      for (const lesson of LESSONS) {
        const id = lesson.id, base = this.baseline.lessons[id], theirs = remote.lessons[id];
        let ours = this.value.lessons[id];
        if (ours) {
          if (ours.attemptId === base?.attemptId) {
            // Removing or replacing a receipt prevents older snapshots from restoring it.
            const revoked = Object.entries(base.checkpoints).some(([step, result]) => ours!.checkpoints[step] !== result);
            ours = { ...ours, checkpointEpoch: (base.checkpointEpoch ?? 0) + Number(revoked) };
          }
          ours = { ...mergeChecks(lesson, ours, base), saved: base?.saved };
          if (order(theirs, base) === 0 && content(ours) !== content(base)) {
            ours.saved = { revision: (base?.saved?.revision ?? 0) + 1, writer: this.writer };
          }
        }
        const merged = mergeLesson(lesson, ours, theirs);
        if (merged) next.lessons[id] = merged;
        if (order(theirs, base) !== 0 && content(merged) !== content(this.value.lessons[id])) changed.push(id);
      }
      if (!raw || this.value.language !== this.baseline.language) next.language = this.value.language;
      if (this.value.location !== this.baseline.location) next.location = this.value.location;
      this.commit(next, raw, changed);
    } catch {
      this.sessionOnly = true;
      this.storage = null;
      this.notice = "Storage is unavailable. Progress stays in this session; Download practice keeps a copy.";
      this.listeners.forEach((listener) => listener([]));
    }
  }

  private commit(next: Progress, stored: string | null, changed: string[]): void {
    const raw = canonical(next);
    if (raw.length > MAX_PROGRESS_CHARS) throw new Error("Practice is too large.");
    if (raw !== stored) this.storage!.setItem(PROGRESS_KEY, raw);
    this.value = next;
    this.baseline = structuredClone(next);
    if (changed.length) this.listeners.forEach((listener) => listener(changed));
  }

  private onStorage = (event: StorageEvent): void => {
    if (!this.storage || event.key !== PROGRESS_KEY || !event.newValue || event.storageArea && event.storageArea !== this.storage) return;
    try {
      const raw = this.storage.getItem(PROGRESS_KEY);
      if (!raw) return;
      const remote = decodeProgress(raw), incoming = decodeProgress(event.newValue);
      const next: Progress = { ...remote, lessons: { ...remote.lessons } };
      const changed: string[] = [];
      for (const lesson of LESSONS) {
        const id = lesson.id;
        const merged = mergeLesson(lesson, mergeLesson(lesson, this.value.lessons[id], incoming.lessons[id]), remote.lessons[id]);
        if (merged) next.lessons[id] = merged;
        if (content(merged) !== content(this.value.lessons[id])) changed.push(id);
      }
      this.commit(next, raw, changed);
    } catch {
      this.sessionOnly = true;
      this.storage = null;
      this.notice = "Saved practice changed to an unreadable format. Download practice keeps this session's copy.";
      this.listeners.forEach((listener) => listener([]));
    }
  };

  subscribe(listener: (changedLessons: string[]) => void): () => void {
    if (!this.listeners.size) window.addEventListener("storage", this.onStorage);
    this.listeners.add(listener);
    return () => {
      this.listeners.delete(listener);
      if (!this.listeners.size) window.removeEventListener("storage", this.onStorage);
    };
  }
}
