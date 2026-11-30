import { useSettingsStore } from "../features/settings/settingsStore";
import * as codeBuffers from "../code/useCodeBuffer";
import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";
import { currentEditorPlanStamp, useEditorStore } from "../features/paths/pathEditorStore";
import { useProjectStore } from "../workspace/projectStore";
import { useRobotStore } from "../features/robot/robotStore";
import { usePackStore } from "../features/packs/packStore";
import { setWorkspaceActivity } from "../workspace/activity";
import type { PlannerService, PlanResult } from "../planner/types";
import { TutorialRuntime } from "./runtime";
import { PROGRESS_KEY, TutorialProgress } from "./progress";
import { LESSONS, seedPath } from "./lessons";
import { practiceGeneration, practiceSignal, practiceState } from "./signals";

const backend = (): PlannerService => ({ init: vi.fn(), parsePack: vi.fn(), planPreview: vi.fn(), loadPack: vi.fn(), planRouted: vi.fn() });
let runtime: TutorialRuntime;
beforeEach(() => {
  useSettingsStore.setState({ units: "m", angularUnit: "deg", massUnit: "kg", speedUnit: undefined, accelerationUnit: undefined, robotUnits: "editor" });
  localStorage.clear(); setWorkspaceActivity("practice");
  useEditorStore.setState(useEditorStore.getInitialState(), true);
  useProjectStore.setState(useProjectStore.getInitialState(), true);
  usePackStore.setState(usePackStore.getInitialState(), true);
  runtime = new TutorialRuntime(backend());
});
afterEach(() => { runtime.dispose(); setWorkspaceActivity("workspace"); });
function at(id = "first-motion", stepId = "play-route") {
  runtime.open(id);
  expect(LESSONS.find((lesson) => lesson.id === id)?.steps.some((step) => step.id === stepId)).toBe(true);
  runtime.state.setState((state) => ({ record: { ...state.record!, stepId } }));
}
/** Production usePathEditing installs the plan and its stamp before reporting it. */
function ready(routed = true) {
  const waypoints = useEditorStore.getState().waypoints;
  const start = waypoints[0], end = waypoints.at(-1)!;
  const plan: PlanResult = { count: 3, stride: 5, duration: 2,
    samples: new Float64Array([0, start.x, start.y, 0, 0, 1, end.x, end.y, 0, 1, 2, end.x, end.y, 0, 0]) };
  const stamp = currentEditorPlanStamp();
  useEditorStore.setState({ plan, planStamp: stamp });
  practiceSignal({ kind: "plan", generation: practiceGeneration(), stamp, plan, routed });
  return plan;
}
function perform() {
  const id = runtime.state.getState().record!.stepId;
  if (id === "open-tutorial-route") useEditorStore.getState().setScreen({ view: "path", id: "tutorial-route" });
  if (id === "open-robot") useEditorStore.getState().setScreen({ view: "robot" });
  runtime.evaluate();
}
function play(to = 2) {
  useEditorStore.getState().setPlaying(true); perform();
  useEditorStore.getState().setCursorT(to);
}

it("keeps the current accepted plan when an older request reports late", () => {
  at(); ready();
  const old = practiceState.getState().plan!;
  useEditorStore.getState().moveWaypoint(1, 13.6, 5.8);
  ready(); useEditorStore.getState().setPlaying(true);
  expect(runtime.state.getState().passed).toBe(true);
  practiceSignal(old);
  expect(runtime.state.getState().passed).toBe(true);
});

describe("current-state goals", () => {
  it("accepts current playback without a widget receipt or a complete run", () => {
    at(); ready();
    useEditorStore.getState().setPlaying(true);
    expect(runtime.state.getState().passed).toBe(true);
    useEditorStore.setState({ playing: false, cursorT: 2 });
    expect(runtime.state.getState().passed).toBe(true);
  });
  it("accepts an authored goal that is already satisfied", () => {
    at("draw-route", "place-y");
    useEditorStore.getState().addWaypoint(9.5, 6);
    expect(runtime.state.getState().passed).toBe(true);
    useEditorStore.getState().moveWaypoint(2, 9.5, 3);
    expect(runtime.state.getState().passed).toBe(false);
  });
  it("reads Pause and leg selection independently of earlier playback", () => {
    at(); ready(); play(0.5); runtime.advance();
    expect(runtime.state.getState().record?.stepId).toBe("pause");
    expect(useEditorStore.getState().playing).toBe(true);
    useEditorStore.getState().setPlaying(false); runtime.advance();
    expect(runtime.state.getState().record?.stepId).toBe("select-leg");
    expect(runtime.state.getState().passed).toBe(false);
    useEditorStore.getState().select(1);
    expect(runtime.state.getState().passed).toBe(true);
  });
  it.each(["edit", "undo", "redo", "retry"])("invalidates stale plans after %s even with restored coordinates", (action) => {
    at("draw-route", "replay-route");
    const editor = useEditorStore.getState(); editor.addWaypoint(9.5, 6);
    if (action === "redo") { editor.moveWaypoint(2, 9.6, 6); editor.undo(); }
    ready(); play(); expect(runtime.state.getState().passed).toBe(true);
    if (action === "edit") editor.moveWaypoint(2, 9.6, 6);
    if (action === "undo") { editor.moveWaypoint(2, 9.6, 6); editor.undo(); }
    if (action === "redo") editor.redo();
    if (action === "retry") runtime.retry();
    expect(runtime.state.getState().passed).toBe(false);
    ready(); expect(runtime.state.getState().passed).toBe(false);
    play(); expect(runtime.state.getState().passed).toBe(true);
  });
  it("rejects wrong geometry, invalid code and unrouted motion", () => {
    at("draw-route", "replay-route"); useEditorStore.getState().addWaypoint(8.5, 6); ready(); play();
    expect(runtime.state.getState().passed).toBe(false);
    useEditorStore.getState().moveWaypoint(2, 9.5, 6); ready(false); play();
    expect(runtime.state.getState().passed).toBe(false);
    runtime.retry(); ready(); play(); expect(runtime.state.getState().passed).toBe(true);
    useEditorStore.setState({ codeBlocked: true }); expect(runtime.state.getState().passed).toBe(false);
    useEditorStore.setState({ codeBlocked: false }); expect(runtime.state.getState().passed).toBe(true);
    play(); expect(runtime.state.getState().passed).toBe(true);
  });
  it.each(["reset", "exit", "lesson change", "edit"])("ignores late results after %s", (action) => {
    at(); const old = ready(); const generation = practiceGeneration(), stamp = currentEditorPlanStamp();
    if (action === "reset") runtime.open("first-motion", true);
    if (action === "exit") runtime.picker();
    if (action === "lesson change") runtime.open("draw-route");
    if (action === "edit") useEditorStore.getState().moveWaypoint(1, 13.6, 5.8);
    practiceSignal({ kind: "plan", generation, stamp, plan: old, routed: true });
    if (runtime.state.getState().record) {
      runtime.state.setState((state) => ({ record: { ...state.record!, stepId: state.lesson!.steps.find((step) => step.action.kind === "play")!.id } }));
      play();
    }
    expect(runtime.state.getState().passed).toBe(false);
  });
  it("rejects a replaced plan object with the same stamp", () => {
    at(); const plan = ready(); useEditorStore.setState({ plan: { ...plan } });
    play(); expect(runtime.state.getState().passed).toBe(false);
  });
  it("does not open a page or change selection when advancing or going Back", () => {
    runtime.open("robot-settings");
    runtime.advance(true); runtime.back();
    expect(useEditorStore.getState().screen).toEqual({ view: "home" });
    expect(useEditorStore.getState().selected).toBeNull();
    expect(runtime.state.getState().record?.checkpoints).toEqual({});
  });
});

describe("durable attempts", () => {
  it("resumes the exact unfinished step and draft with fresh playback required", () => {
    at("draw-route", "replay-route"); useEditorStore.getState().addWaypoint(9.5, 6);
    ready(); play(); runtime.dispose(); runtime = new TutorialRuntime(backend()); runtime.open("draw-route");
    expect(runtime.state.getState().record?.stepId).toBe("replay-route");
    expect(useEditorStore.getState().waypoints[2]).toMatchObject({ x: 9.5, y: 6 });
    expect(useEditorStore.getState().screen).toEqual({ view: "home" });
    ready(); expect(runtime.state.getState().passed).toBe(false);
    play(); expect(runtime.state.getState().passed).toBe(true);
  });
  it("keeps Back and Skip separate from completion across stale saves", () => {
    runtime.open("first-motion"); perform(); runtime.advance(); ready(); play(); runtime.advance();
    const stale = new TutorialProgress(); runtime.back(); runtime.advance(true); stale.save();
    const saved = new TutorialProgress().value.lessons["first-motion"];
    expect(saved.checkpoints["play-route"]).toBe("skipped");
    expect(saved.checkpoints["open-tutorial-route"]).toBe("passed");
    expect(saved.completed).toBe(false);
  });
  it.each(["storage event", "next save"])("stops an active stale lesson on %s without losing the newer draft", (notification) => {
    runtime.open("draw-route");
    const other = new TutorialProgress(); other.value.lessons["draw-route"].draft.waypoints[1].x = 8.2; other.save();
    if (notification === "storage event") window.dispatchEvent(new StorageEvent("storage", { key: PROGRESS_KEY, newValue: localStorage.getItem(PROGRESS_KEY) }));
    else runtime.hint();
    expect(runtime.state.getState().lesson).toBeNull();
    expect(runtime.progress.notice).toMatch(/another tab/i);
    runtime.dispose(); expect(new TutorialProgress().value.lessons["draw-route"].draft.waypoints[1].x).toBe(8.2);
  });
  it("resets only the active lesson and clears history", () => {
    runtime.open("first-motion"); runtime.advance(true);
    runtime.open("draw-route"); useEditorStore.getState().addWaypoint(9.5, 6); runtime.open("draw-route", true);
    expect(useEditorStore.getState().waypoints).toEqual(seedPath("draw-route").waypoints);
    expect(useEditorStore.getState().past).toEqual([]);
    expect(runtime.progress.value.lessons["first-motion"].checkpoints["open-tutorial-route"]).toBe("skipped");
  });
});

it("counts an odometry edit before autosave without counting the save as another edit", () => {
  at("alliance-and-origin", "odometry");
  const editor = useEditorStore.getState();
  const before = runtime.state.getState().record!.revision;
  editor.setPathResetOdometry(false);
  expect(runtime.state.getState().record!.revision).toBe(before + 1);
  perform(); runtime.advance();
  expect(runtime.state.getState().record?.stepId).toBe("code");
  editor.saveProject();
  expect(runtime.state.getState().passed).toBe(false);
  expect(runtime.state.getState().record!.revision).toBe(before + 1);
});

it("resumes an uncommitted numeric entry at its typing action", () => {
  at("draw-route", "place-x");
  useEditorStore.getState().addWaypoint(7, 4);
  perform(); runtime.advance();
  expect(runtime.state.getState().record?.stepId).toBe("place-x");
  runtime.picker(); runtime.open("draw-route");
  expect(runtime.state.getState().record?.stepId).toBe("place-x");
  expect(runtime.state.getState().record?.checkpoints["place-x"]).toBeUndefined();
  expect(useEditorStore.getState().screen).toEqual({ view: "home" });
});

it.each([
  ["packs-and-zones", "avoid-max-y", "avoid"],
  ["save-and-deploy", "folder-create", "organize"],
  ["robot-actions", "extension-menu", "effect-menu"],
  ["robot-actions", "extension", "effect-menu"],
  ["editor-tools", "redo", "nudge"],
  ["editor-tools", "record-chord", "search"],
])("resumes transient %s/%s from %s", (lesson, step, restart) => {
  at(lesson, step); runtime.picker(); runtime.open(lesson);
  expect(runtime.state.getState().record?.stepId).toBe(restart);
  expect(runtime.state.getState().record?.checkpoints[restart]).toBeUndefined();
  expect(useEditorStore.getState().screen).toEqual({ view: "home" });
});


it.each([false, true])("restores Add waypoint's starting document before Back and redo (reload %s)", (reload) => {
  runtime.open("draw-route"); perform(); runtime.advance();
  expect(runtime.state.getState().record?.stepId).toBe("add-point");
  useEditorStore.getState().addWaypoint(9.5, 6); perform(); runtime.advance();
  expect(useEditorStore.getState().waypoints).toHaveLength(3);
  const revision = runtime.state.getState().record!.revision;
  if (reload) { runtime.dispose(); runtime = new TutorialRuntime(backend()); runtime.open("draw-route"); }
  runtime.back();
  expect(runtime.state.getState().record?.stepId).toBe("add-point");
  expect(runtime.state.getState().record!.revision).toBeGreaterThan(revision);
  expect(useEditorStore.getState().waypoints).toHaveLength(2);
  expect(runtime.state.getState().passed).toBe(false);
  useEditorStore.getState().addWaypoint(9.5, 6); perform(); runtime.advance();
  expect(useEditorStore.getState().waypoints).toHaveLength(3);
  expect(runtime.state.getState().record?.stepId).toBe("select-2");
  useEditorStore.getState().select(2); perform(); runtime.advance();
  for (let remaining = 100; runtime.state.getState().record?.stepId !== "place-y" && remaining > 0; remaining--) runtime.advance(true);
  perform();
  expect(runtime.state.getState().passed).toBe(true);
});

it("restores earlier step starts repeatedly and discards unfinished edits", () => {
  runtime.open("draw-route"); perform(); runtime.advance();
  useEditorStore.getState().addWaypoint(9.5, 6); perform(); runtime.advance();
  useEditorStore.getState().select(2); perform(); runtime.advance();
  useEditorStore.getState().moveWaypoint(2, 12, 2);
  runtime.back();
  expect(useEditorStore.getState().waypoints[2]).toMatchObject({ x: 9.5, y: 6 });
  runtime.back();
  expect(runtime.state.getState().record?.stepId).toBe("add-point");
  expect(useEditorStore.getState().waypoints).toHaveLength(2);
  runtime.dispose(); runtime = new TutorialRuntime(backend()); runtime.open("draw-route");
  runtime.back();
  expect(runtime.state.getState().record?.stepId).toBe("open-tutorial-route");
  expect(useEditorStore.getState().waypoints).toEqual(seedPath("draw-route").waypoints);
});


it("restores robot edits and pending entry prerequisites when going Back", () => {
  runtime.open("robot-settings");
  for (let remaining = 100; runtime.state.getState().record?.stepId !== "length" && remaining > 0; remaining--) runtime.advance(true);
  const before = structuredClone(useRobotStore.getState().config);
  useRobotStore.setState({ config: { ...before, drivetrain: { ...before.drivetrain, length: "0.7 m" } } });
  runtime.evaluate(); runtime.advance();
  expect(runtime.state.getState().record?.stepId).toBe("mass");
  runtime.back();
  expect(runtime.state.getState().record?.stepId).toBe("length");
  expect(useRobotStore.getState().config.drivetrain).toEqual(before.drivetrain);
});

it("requires a fresh routed plan after Back", () => {
  runtime.open("first-motion"); perform(); runtime.advance();
  const old = ready(), generation = practiceGeneration(), stamp = currentEditorPlanStamp();
  play(); runtime.advance(); runtime.back();
  practiceSignal({ kind: "plan", generation, stamp, plan: old, routed: true });
  perform();
  expect(runtime.state.getState().passed).toBe(false);
  ready(); play(0);
  expect(runtime.state.getState().passed).toBe(true);
  useEditorStore.getState().setCursorT(2);
  expect(runtime.state.getState().passed).toBe(true);
});


it("restarts a saved attempt at its seed when no earlier step snapshot exists", () => {
  runtime.open("draw-route"); runtime.advance(true);
  useEditorStore.getState().addWaypoint(9.5, 6); runtime.advance(true);
  runtime.dispose();
  const progress = new TutorialProgress();
  delete progress.value.lessons["draw-route"].stepUndo;
  progress.save();
  runtime = new TutorialRuntime(backend()); runtime.open("draw-route"); runtime.back();
  expect(runtime.state.getState().record?.stepId).toBe("open-tutorial-route");
  expect(useEditorStore.getState().waypoints).toEqual(seedPath("draw-route").waypoints);
});


it("keeps the revision monotonic when Back settles multiple pending code edits", () => {
  runtime.open("draw-route"); perform(); runtime.advance();
  const revision = runtime.state.getState().record!.revision;
  const flush = vi.spyOn(codeBuffers, "flushCodeBuffers").mockImplementationOnce(() => {
    useEditorStore.getState().moveWaypoint(1, 8.2, 4);
    useEditorStore.getState().moveWaypoint(1, 8.3, 4);
  });
  try {
    runtime.back();
    expect(runtime.state.getState().record!.revision).toBeGreaterThan(revision + 2);
    expect(useEditorStore.getState().waypoints).toEqual(seedPath("draw-route").waypoints);
  } finally { flush.mockRestore(); }
});

it("projects playback state exhaustively after a missed step without transport events", () => {
  at("code-round-trip", "java");
  runtime.advance(true);
  at();
  const plan = ready(), accepted = practiceState.getState().plan!;
  for (const routed of [false, true]) for (const stale of [false, true])
    for (const playing of [false, true]) for (const blocked of [false, true]) for (const cursorT of [0, 0.5, 2]) {
      practiceState.setState({ plan: { ...accepted, routed, generation: accepted.generation - Number(stale) } });
      useEditorStore.setState({ plan, playing, cursorT, codeBlocked: blocked });
      expect(runtime.state.getState().passed, JSON.stringify({ routed, stale, playing, blocked, cursorT }))
        .toBe(routed && !stale && !blocked && (playing || cursorT >= plan.duration));
    }
});

it("recomputes code goals across randomized document changes without widget events", () => {
  at("code-round-trip", "java");
  let seed = 4129;
  for (let index = 0; index < 80; index++) {
    seed = (Math.imul(seed, 1664525) + 1013904223) >>> 0;
    const x = seed & 1 ? 8.5 : 8, y = seed & 2 ? 4 : 3, codeBlocked = !!(seed & 4);
    useEditorStore.getState().moveWaypoint(1, x, y);
    useEditorStore.setState({ codeBlocked });
    expect(runtime.state.getState().passed, JSON.stringify({ x, y, codeBlocked })).toBe(x === 8.5 && y === 4 && !codeBlocked);
  }
});
