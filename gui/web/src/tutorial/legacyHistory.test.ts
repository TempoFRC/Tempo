import { afterEach, beforeEach, expect, it, vi } from "vitest";
import { useEditorStore } from "../features/paths/pathEditorStore";
import { useSettingsStore } from "../features/settings/settingsStore";
import { ALL_ROBOT_UNIT_CHOICES, ALL_UNIT_CHOICES, SCOPED_UNIT_CHOICES } from "../test/quantityDrafts";
import { setWorkspaceActivity } from "../workspace/activity";
import { captureCodeDrafts } from "./codeDrafts";
import { lessonById, seedPath } from "./lessons";
import { applyPracticePreferences, practicePreferencesQuery } from "./practicePreferences";
import { capturePractice, decodePractice, seedPractice } from "./practiceWorkspace";
import { decodeProgress, freshRecord, PROGRESS_KEY, TutorialProgress } from "./progress";
import { TutorialRuntime } from "./runtime";
import { decodeUndo, encodeStarts, restoreStarts, type StepSnapshot, type StepStart } from "./stepHistory";

const lesson = lessonById("draw-route")!;
const ids = lesson.steps.map((step) => step.id);
const displayKeys = ["units", "angularUnit", "massUnit", "speedUnit", "accelerationUnit", "robotUnits", "simpleNames", "packEditorUnit"];
const planner = { init: vi.fn(), parsePack: vi.fn(), loadPack: vi.fn(), planPreview: vi.fn(), planRouted: vi.fn() };
const copy = <T,>(value: T): T => JSON.parse(JSON.stringify(value));
const normalized = (snapshot: StepSnapshot): StepSnapshot => ({ ...copy(snapshot), workspace: decodePractice(snapshot.workspace)! });

beforeEach(() => {
  localStorage.clear(); setWorkspaceActivity("practice");
  useEditorStore.setState(useEditorStore.getInitialState(), true);
  useSettingsStore.setState(useSettingsStore.getInitialState(), true);
  seedPractice(seedPath(lesson.id), lesson.id);
});
afterEach(() => setWorkspaceActivity("workspace"));

function saved(starts: StepStart[], current: StepSnapshot) {
  const record = { ...freshRecord(lesson), revision: 20, stepId: starts.at(-1)!.id,
    checkpoints: Object.fromEntries(starts.slice(0, -1).map(({ id }) => [id, "passed"])),
    checkpointRevisions: Object.fromEntries(starts.slice(0, -1).map(({ id }) => [id, 20])),
    draft: current.workspace.bundle.paths["tutorial-route"], workspace: current.workspace,
    codeDrafts: current.codeDrafts, selected: current.selected, stepUndo: encodeStarts(starts, current) };
  return { schema: 1, courseVersion: 1, language: "java", location: lesson.id, lessons: { [lesson.id]: record } };
}

function withoutPreferences(record: unknown) {
  for (const key of displayKeys) expect(JSON.stringify(record)).not.toContain(`"${key}"`);
}

it("keeps all four earlier starts when separate robot length units changed in a legacy save", () => {
  const first: StepSnapshot = { workspace: capturePractice(), codeDrafts: {}, document: "tutorial-route", selected: 1 };
  const starts = ids.slice(0, 4).map((id, index) => {
    const snapshot = copy(first);
    snapshot.workspace.bundle.paths["tutorial-route"].waypoints[1].x = 8 + index / 10;
    Object.assign(snapshot.workspace.settings, { robotUnits: { units: "m", angularUnit: "rad", massUnit: "kg" } });
    return { id, snapshot };
  });
  const current = copy(starts.at(-1)!.snapshot);
  Object.assign(current.workspace.settings, { robotUnits: { units: "in", angularUnit: "rad", massUnit: "kg" } });
  const legacy = saved(starts, current);
  const migrated = decodeProgress(JSON.stringify(legacy)).lessons[lesson.id];
  expect(migrated.stepUndo).toHaveLength(4);
  expect(restoreStarts(migrated.stepUndo!, { ...current, workspace: migrated.workspace! }))
    .toEqual(starts.map((start) => ({ ...start, snapshot: normalized(start.snapshot) })));
  withoutPreferences(migrated);
  localStorage.setItem(PROGRESS_KEY, JSON.stringify(legacy));
  const runtime = new TutorialRuntime(planner);
  try {
    runtime.open(lesson.id); runtime.back();
    expect(runtime.state.getState().record?.stepId).toBe(ids[2]);
    expect(Object.keys(runtime.state.getState().record!.checkpoints)).toEqual(ids.slice(0, 2));
    expect(useEditorStore.getState().waypoints[1].x).toBe(8.2);
  } finally { runtime.dispose(); }
});

it.each(Array.from({ length: 64 }, (_, index) => index + 1))("preserves authored history through legacy migration, resume and Back with seed %i", (seed) => {
  let state = seed;
  const random = () => { state = (Math.imul(state, 1664525) + 1013904223) >>> 0; return state >>> 8; };
  const count = 4 + random() % 2;
  let snapshot: StepSnapshot = { workspace: capturePractice(), codeDrafts: {}, document: "tutorial-route", selected: null };
  const starts: StepStart[] = [];
  for (let index = 0; index <= count; index++) {
    snapshot = copy(snapshot);
    if (index % 3 !== 1) {
      const path = snapshot.workspace.bundle.paths["tutorial-route"];
      path.name = `Route ${random()}`;
      path.waypoints[1].x = 8 + random() % 100 / 100;
      snapshot.workspace.bundle.robot.drivetrain.length = `${0.6 + random() % 10 / 100} m`;
      snapshot.workspace.settings.defaultLang = (["java", "python", "cpp"] as const)[random() % 3];
      snapshot.workspace.settings.maxV = 2 + random() % 20 / 10;
      const autoPathLimits = { maxV: !!(random() % 2), maxA: false, maxC: false };
      snapshot.workspace.settings.autoPathLimits = autoPathLimits;
      snapshot.workspace.bundle.pathLimits = { maxV: snapshot.workspace.settings.maxV, maxA: snapshot.workspace.settings.maxA,
        maxC: snapshot.workspace.settings.maxC, autoPathLimits: copy(autoPathLimits) };
      snapshot.codeDrafts["tutorial-route:java"] = { document: "tutorial-route", language: "java", text: `draft ${random()}`, valid: false };
      snapshot.selected = random() % 2;
    }
    starts.push({ id: ids[index], snapshot: normalized(snapshot) });
  }
  const current = copy(starts.at(-1)!.snapshot);
  current.workspace.bundle.paths["tutorial-route"].name = `Current ${seed}`;
  const legacyStarts = copy(starts), legacyCurrent = copy(current);
  for (const item of [...legacyStarts.map((start) => start.snapshot), legacyCurrent]) {
    const robot = copy(ALL_ROBOT_UNIT_CHOICES[random() % ALL_ROBOT_UNIT_CHOICES.length]);
    if (random() % 2) delete robot.speedUnit;
    if (random() % 2) delete robot.accelerationUnit;
    Object.assign(item.workspace.settings, { ...ALL_UNIT_CHOICES[random() % ALL_UNIT_CHOICES.length],
      robotUnits: random() % 4 ? robot : "editor", simpleNames: !!(random() % 2), packEditorUnit: random() % 2 ? "in" : "m" });
    if (random() % 2) delete (item.workspace.settings as Record<string, unknown>).speedUnit;
  }
  const robot = ALL_ROBOT_UNIT_CHOICES[random() % ALL_ROBOT_UNIT_CHOICES.length];
  Object.assign(legacyStarts.at(-1)!.snapshot.workspace.settings, { robotUnits: { ...robot, units: "m" } });
  Object.assign(legacyCurrent.workspace.settings, { robotUnits: { ...robot, units: "in" } });
  const legacy = saved(legacyStarts, legacyCurrent);
  const replacement = legacy.lessons[lesson.id].stepUndo[1];
  if (seed % 3 === 0) {
    replacement.changes = replacement.changes.filter(({ path }) => path[0] !== "workspace" || path[1] !== "settings");
    replacement.changes.push({ path: ["workspace", "settings"], value: legacyStarts[1].snapshot.workspace.settings });
  } else if (seed % 3 === 1) {
    replacement.changes = replacement.changes.filter(({ path }) => path[0] !== "workspace");
    replacement.changes.push({ path: ["workspace"], value: legacyStarts[1].snapshot.workspace });
  }
  const raw = JSON.stringify(legacy), before = copy(legacy);
  const undo = decodeUndo(legacy.lessons[lesson.id].stepUndo, ids);
  withoutPreferences(undo);
  expect(restoreStarts(undo, current)).toEqual(starts);
  expect(legacy).toEqual(before);
  const migrated = decodeProgress(raw).lessons[lesson.id];
  expect(migrated.checkpoints).toEqual(legacy.lessons[lesson.id].checkpoints);
  expect(migrated.checkpointRevisions).toEqual(legacy.lessons[lesson.id].checkpointRevisions);
  expect(migrated.stepUndo?.map(({ id }) => id)).toEqual(starts.map(({ id }) => id));
  expect(restoreStarts(migrated.stepUndo!, current)).toEqual(starts);
  withoutPreferences(migrated);
  expect(decodeProgress(JSON.stringify(decodeProgress(raw)))).toEqual(decodeProgress(raw));
  localStorage.setItem(PROGRESS_KEY, raw);
  let runtime = new TutorialRuntime(planner, new TutorialProgress());
  try {
    for (let index = count; index >= 0; index--) {
      const preferences = { ...SCOPED_UNIT_CHOICES[random() % SCOPED_UNIT_CHOICES.length], simpleNames: !!(random() % 2) };
      applyPracticePreferences(practicePreferencesQuery(preferences));
      runtime.open(lesson.id);
      const expected = index === count ? current : starts[index].snapshot;
      const record = runtime.state.getState().record!;
      expect(record.stepId).toBe(ids[index]);
      expect(record.attemptId).toBe(legacy.lessons[lesson.id].attemptId);
      expect(Object.keys(record.checkpoints)).toEqual(ids.slice(0, index));
      expect(record.stepUndo?.map(({ id }) => id)).toEqual(ids.slice(0, index + 1));
      expect(decodePractice(capturePractice())).toEqual(expected.workspace);
      expect(captureCodeDrafts()).toEqual(expected.codeDrafts);
      expect(useEditorStore.getState().selected).toBe(expected.selected);
      expect(useSettingsStore.getState()).toMatchObject(preferences);
      withoutPreferences(JSON.parse(localStorage.getItem(PROGRESS_KEY)!));
      if (index) runtime.back();
      runtime.dispose(); runtime = new TutorialRuntime(planner);
    }
  } finally { runtime.dispose(); }
});
