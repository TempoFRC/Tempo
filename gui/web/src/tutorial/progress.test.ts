import { beforeEach, expect, it, vi } from "vitest";
import { decodeProgress, freshRecord, PROGRESS_KEY, TutorialProgress } from "./progress";
import { LESSONS } from "./lessons";

beforeEach(() => localStorage.clear());
it("writes the unfinished step and its draft together without touching normal preferences", () => {
  localStorage.setItem("tempo-lang", "python");
  localStorage.setItem("tempo.settings.v2", "normal preferences");
  const progress = new TutorialProgress();
  const record = freshRecord(LESSONS[1]);
  record.draft.waypoints[1].x = 3;
  progress.value.lessons[LESSONS[1].id] = record;
  progress.value.location = LESSONS[1].id;
  progress.save();
  expect(new TutorialProgress().value).toMatchObject({ language: "python", location: "draw-route",
    lessons: { "draw-route": { stepId: "open-tutorial-route", draft: { waypoints: [{ x: 2.4 }, { x: 3 }] } } } });
  expect(localStorage.getItem("tempo-lang")).toBe("python");
  expect(localStorage.getItem("tempo.settings.v2")).toBe("normal preferences");
  expect(localStorage.length).toBe(3);
});

it.each(["access", "read", "write"])("falls back to session-only after a storage %s failure", (failure) => {
  const storage = { getItem: vi.fn(() => null), setItem: vi.fn() };
  if (failure === "read") storage.getItem.mockImplementation(() => { throw new Error("Blocked"); });
  if (failure === "write") storage.setItem.mockImplementation(() => { throw new Error("Quota"); });
  const progress = new TutorialProgress(() => { if (failure === "access") throw new Error("Blocked"); return storage; });
  progress.value.lessons[LESSONS[0].id] = freshRecord(LESSONS[0]);
  progress.save();
  expect(progress.sessionOnly).toBe(true);
  expect(progress.value.lessons[LESSONS[0].id].stepId).toBe("open-tutorial-route");
  expect(progress.notice).toContain("Download practice");
  expect(decodeProgress(JSON.stringify(progress.value)).lessons[LESSONS[0].id]).toBeDefined();
});

it("replaces an obsolete introductory seed and preserves unrelated lessons", () => {
  const progress = new TutorialProgress();
  for (const lesson of LESSONS) progress.value.lessons[lesson.id] = freshRecord(lesson);
  progress.value.lessons[LESSONS[0].id].version = 0;
  progress.value.lessons[LESSONS[0].id].completed = true;
  progress.value.lessons[LESSONS[0].id].checkpoints["play-route"] = "passed";
  progress.value.lessons[LESSONS[0].id].draft.waypoints[1].x = 2.8;
  progress.value.lessons[LESSONS[1].id].checkpoints["add-point"] = "passed";
  progress.save();
  expect(new TutorialProgress().value.lessons[LESSONS[0].id]).toMatchObject({ version: LESSONS[0].version, stepId: "open-tutorial-route", completed: false, checkpoints: {},
    draft: { waypoints: [{ x: 2.4 }, { x: 13.7 }] } });
  expect(new TutorialProgress().value.lessons[LESSONS[1].id].checkpoints).toEqual({ "add-point": "passed" });
});

it.each([
  { name: "malformed JSON", raw: "{bad" }, { name: "unknown schema", raw: JSON.stringify({ schema: 2 }) },
  { name: "oversized input", raw: "x".repeat(256_001) },
])("preserves $name without overwriting it", ({ raw }) => {
  localStorage.setItem(PROGRESS_KEY, raw);
  const progress = new TutorialProgress();
  expect(progress.sessionOnly).toBe(true);
  progress.save();
  expect(localStorage.getItem(PROGRESS_KEY)).toBe(raw);
});

it("rejects malformed coordinates, unknown steps and unbounded waypoint drafts", () => {
  const progress = new TutorialProgress();
  const record = freshRecord(LESSONS[0]);
  progress.value.lessons[LESSONS[0].id] = record;
  const decoded = () => decodeProgress(JSON.stringify(progress.value)).lessons[LESSONS[0].id];
  record.draft.waypoints[1].x = NaN;
  expect(decoded()).toBeUndefined();
  record.draft.waypoints[1].x = 2.2;
  record.stepId = "missing";
  expect(decoded()).toBeUndefined();
  record.stepId = "play-route";
  record.draft.waypoints = Array.from({ length: 129 }, () => record.draft.waypoints[0]);
  expect(decoded()).toBeUndefined();
});

it("preserves a newer draft and unrelated lessons without merging checks from different routes", () => {
  const first = new TutorialProgress();
  first.value.lessons["first-motion"] = freshRecord(LESSONS[0]);
  first.save();
  const stale = new TutorialProgress();
  const current = first.value.lessons["first-motion"];
  current.draft.waypoints[1].x = 2.8;
  current.stepId = "pause";
  current.checkpoints["play-route"] = "passed";
  first.save();
  stale.value.lessons["first-motion"].draft.waypoints[1].x = 2.4;
  stale.value.lessons["first-motion"].checkpoints["pause"] = "passed";
  stale.value.lessons["draw-route"] = freshRecord(LESSONS[1]);
  stale.value.lessons["draw-route"].draft.waypoints[1].y = 5.6;
  stale.save();
  const saved = new TutorialProgress().value.lessons;
  expect(saved["first-motion"]).toMatchObject({ stepId: "pause",
    draft: { waypoints: [{ x: 2.4 }, { x: 2.8 }] }, checkpoints: { "play-route": "passed" } });
  expect(saved["draw-route"].draft.waypoints[1].y).toBe(5.6);
  first.save();
  expect(new TutorialProgress().value.lessons["draw-route"].draft.waypoints[1].y).toBe(5.6);
});

it("observes storage events and ignores an older event arriving after the latest save", () => {
  const first = new TutorialProgress(), second = new TutorialProgress();
  const changed = vi.fn();
  const unsubscribe = second.subscribe(changed);
  try {
    first.value.lessons["draw-route"] = freshRecord(LESSONS[1]);
    first.save();
    const older = localStorage.getItem(PROGRESS_KEY);
    first.value.lessons["draw-route"].draft.waypoints[1].x = 3;
    first.save();
    window.dispatchEvent(new StorageEvent("storage", { key: PROGRESS_KEY, newValue: localStorage.getItem(PROGRESS_KEY) }));
    expect(changed).toHaveBeenCalled();
    expect(second.value.lessons["draw-route"].draft.waypoints[1].x).toBe(3);
    window.dispatchEvent(new StorageEvent("storage", { key: PROGRESS_KEY, newValue: older }));
    second.save();
    expect(new TutorialProgress().value.lessons["draw-route"].draft.waypoints[1].x).toBe(3);
  } finally { unsubscribe(); }
});

it("repairs overlapping writes from the storage event without dropping either lesson", () => {
  const port = { getItem: vi.fn((key: string) => localStorage.getItem(key)),
    setItem: (key: string, value: string) => localStorage.setItem(key, value) };
  const first = new TutorialProgress(), second = new TutorialProgress(() => port);
  const unsubscribe = first.subscribe(() => {});
  try {
    first.value.lessons["first-motion"] = freshRecord(LESSONS[0]);
    first.value.lessons["first-motion"].checkpoints["play-route"] = "passed";
    first.save();
    // Both tabs can read before either tab's write becomes visible.
    port.getItem.mockReturnValueOnce(null);
    second.value.lessons["draw-route"] = freshRecord(LESSONS[1]);
    second.value.lessons["draw-route"].draft.waypoints[1].x = 3;
    second.save();
    window.dispatchEvent(new StorageEvent("storage", { key: PROGRESS_KEY, newValue: localStorage.getItem(PROGRESS_KEY) }));
    const saved = new TutorialProgress().value.lessons;
    expect(saved["first-motion"].checkpoints["play-route"]).toBe("passed");
    expect(saved["draw-route"].draft.waypoints[1].x).toBe(3);
  } finally { unsubscribe(); }
});

it("keeps reset checkpoints empty after a stale save and a delayed storage event", () => {
  const progress = new TutorialProgress();
  const id = LESSONS[1].id;
  progress.value.lessons[id] = freshRecord(LESSONS[1]);
  progress.value.lessons[id].attempt = 1;
  progress.value.lessons[id].completed = true;
  progress.value.lessons[id].checkpoints["add-point"] = "passed";
  progress.save();
  const completed = localStorage.getItem(PROGRESS_KEY);
  const stale = new TutorialProgress();
  const unsubscribe = progress.subscribe(() => {});
  try {
    progress.value.lessons[id] = freshRecord(LESSONS[1]);
    progress.value.lessons[id].attempt = 1;
    progress.value.lessons[id].draft.waypoints[1].x = 3;
    progress.save();
    expect(progress.value.lessons[id].checkpoints).toEqual({});
    stale.save();
    window.dispatchEvent(new StorageEvent("storage", { key: PROGRESS_KEY, newValue: completed }));
    expect(new TutorialProgress().value.lessons[id]).toMatchObject({ completed: true, checkpoints: {},
      draft: { waypoints: [{ x: 2.4 }, { x: 3 }] } });
  } finally { unsubscribe(); }
});

it("merges completed checkpoints only within the same attempt and document revision", () => {
  const first = new TutorialProgress();
  const id = LESSONS[0].id;
  first.value.lessons[id] = freshRecord(LESSONS[0]);
  first.save();
  const second = new TutorialProgress();
  first.value.lessons[id].checkpoints["play-route"] = "passed";
  first.save();
  for (const step of LESSONS[0].steps.filter((step) => step.id !== "play-route")) second.value.lessons[id].checkpoints[step.id] = "passed";
  second.save();
  expect(new TutorialProgress().value.lessons[id]).toMatchObject({ completed: true,
    checkpoints: { "play-route": "passed", "pause": "passed", "select-leg": "passed" } });
});

it.each(["removal", "skip"])("keeps a checkpoint %s authoritative when another tab finishes the obsolete attempt", (change) => {
  const first = new TutorialProgress();
  const id = LESSONS[0].id;
  first.value.lessons[id] = freshRecord(LESSONS[0]);
  first.value.lessons[id].checkpoints = { "play-route": "passed", "pause": "passed" };
  first.save();
  const stale = new TutorialProgress();
  if (change === "removal") delete first.value.lessons[id].checkpoints["pause"];
  else first.value.lessons[id].checkpoints["pause"] = "skipped";
  first.save();
  stale.value.lessons[id].checkpoints["select-leg"] = "passed";
  stale.value.lessons[id].completed = true;
  stale.save();
  const record = new TutorialProgress().value.lessons[id];
  expect(record.completed).toBe(false);
  expect(record.checkpoints["pause"]).toBe(change === "removal" ? undefined : "skipped");
  expect(record.checkpoints["select-leg"]).toBeUndefined();
});

it("keeps an edited revision's checkpoints clear when its coordinates match an earlier revision", () => {
  const progress = new TutorialProgress();
  const id = LESSONS[0].id;
  progress.value.lessons[id] = freshRecord(LESSONS[0]);
  progress.value.lessons[id].checkpoints["play-route"] = "passed";
  progress.save();
  const previous = localStorage.getItem(PROGRESS_KEY);
  const unsubscribe = progress.subscribe(() => {});
  try {
    progress.value.lessons[id].revision++;
    progress.value.lessons[id].checkpoints = {};
    progress.save();
    window.dispatchEvent(new StorageEvent("storage", { key: PROGRESS_KEY, newValue: previous }));
    expect(new TutorialProgress().value.lessons[id]).toMatchObject({ completed: false, revision: 1, checkpoints: {} });
  } finally { unsubscribe(); }
});

it("reads completion from legacy checkpoints and gives the persisted attempt a stable identity", () => {
  const progress = new TutorialProgress();
  const record = freshRecord(LESSONS[1]);
  record.checkpoints = Object.fromEntries(LESSONS[1].steps.map((step) => [step.id, "passed"]));
  progress.value.lessons[LESSONS[1].id] = record;
  const raw = JSON.stringify(progress.value, (key, value) => ["completed", "attemptId"].includes(key) ? undefined : value);
  const decoded = () => decodeProgress(raw).lessons[LESSONS[1].id];
  expect(decoded()).toMatchObject({ completed: true, checkpoints: { "add-point": "passed" } });
  expect(decoded().attemptId).toBe(decoded().attemptId);
});
