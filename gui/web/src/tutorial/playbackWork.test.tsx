import { Profiler } from "react";
import { act, cleanup, render } from "@testing-library/react";
import { afterEach, beforeEach, expect, it, vi } from "vitest";
import { PlaybackBar } from "../features/paths/PlaybackBar";
import { currentEditorPlanStamp, useEditorStore } from "../features/paths/pathEditorStore";
import { useAutoEditorStore } from "../features/autos/autoEditorStore";
import type { PlanResult } from "../planner/types";
import { setWorkspaceActivity } from "../workspace/activity";
import { Coach } from "./Coach";
import { availableLessons } from "./lessons";
import { TutorialRuntime } from "./runtime";
import { practiceGeneration, practiceSignal } from "./signals";

let runtime: TutorialRuntime;
beforeEach(() => {
  vi.useFakeTimers(); localStorage.clear(); setWorkspaceActivity("practice");
  useEditorStore.setState(useEditorStore.getInitialState(), true);
  runtime = new TutorialRuntime({ init: vi.fn(), parsePack: vi.fn(), loadPack: vi.fn(), planPreview: vi.fn(), planRouted: vi.fn() });
  vi.spyOn(Element.prototype, "getBoundingClientRect").mockReturnValue(new DOMRect(500, 400, 100, 30));
  Element.prototype.scrollIntoView = vi.fn();
});
afterEach(() => { cleanup(); runtime.dispose(); setWorkspaceActivity("workspace"); vi.restoreAllMocks(); vi.useRealTimers(); });

function ready() {
  const points = useEditorStore.getState().waypoints;
  const plan: PlanResult = { count: points.length, stride: 5, duration: 10,
    waypointTimes: Float64Array.from(points.map((_, i) => i * 10 / (points.length - 1))),
    samples: Float64Array.from(points.flatMap((point, i) => [i * 10 / (points.length - 1), point.x, point.y, 0, i === points.length - 1 ? 0 : 1])) };
  const stamp = currentEditorPlanStamp();
  useEditorStore.setState({ plan, planStamp: stamp });
  practiceSignal({ kind: "plan", generation: practiceGeneration(), stamp, plan, routed: true });
  return plan;
}

it.each([1, 60, 600])("keeps goals, coach commits and target reads constant over %i rendered playback frames", async (frames) => {
  runtime.open("first-motion");
  runtime.state.setState((state) => ({ record: { ...state.record!, stepId: "select-leg" } }));
  useEditorStore.setState({ screen: { view: "path", id: "tutorial-route" }, playing: true });
  ready(); runtime.evaluate();
  const commits = vi.fn();
  render(<><PlaybackBar /><Profiler id="coach" onRender={commits}><Coach runtime={runtime} /></Profiler></>);
  for (let frame = 0; frame < 40; frame++) await act(async () => { await vi.advanceTimersByTimeAsync(16); });
  commits.mockClear();
  const evaluate = vi.spyOn(runtime, "evaluate");
  const project = vi.spyOn(useEditorStore.getState(), "currentProject");
  const reads = vi.mocked(Element.prototype.getBoundingClientRect); reads.mockClear();
  const send = vi.spyOn(window, "postMessage");
  for (let frame = 1; frame <= frames; frame++) {
    await act(async () => { useEditorStore.getState().setCursorT(9 * frame / frames); });
  }
  await act(async () => { await vi.advanceTimersByTimeAsync(1000); });
  expect(evaluate).not.toHaveBeenCalled();
  expect(project).not.toHaveBeenCalled();
  expect(commits).not.toHaveBeenCalled();
  expect(reads).not.toHaveBeenCalled();
  expect(send).not.toHaveBeenCalled();
});

it("bounds cursor-driven evaluation for every authored step independently of frame count", () => {
  const evaluate = vi.spyOn(runtime, "evaluate");
  for (const lesson of availableLessons()) {
    runtime.open(lesson.id); ready();
    useAutoEditorStore.setState({ timeline: { ...useAutoEditorStore.getState().timeline, totalS: 10 } });
    for (const step of lesson.steps) for (const frames of [1, 60, 600]) {
      runtime.state.setState((state) => ({ record: { ...state.record!, stepId: step.id } }));
      useEditorStore.setState({ cursorT: 0 }); useAutoEditorStore.setState({ cursorS: 0 });
      runtime.evaluate(); evaluate.mockClear();
      for (let frame = 1; frame <= frames; frame++) {
        useEditorStore.setState({ cursorT: 12 * frame / frames });
        useAutoEditorStore.setState({ cursorS: 12 * frame / frames });
      }
      expect(evaluate.mock.calls.length, `${lesson.id}/${step.id}, ${frames} frames`)
        .toBeLessThanOrEqual(step.action.kind === "play" ? 1 : 0);
    }
  }
});

it.each([1, 60, 600])("checks a playback goal only when %i ticks cross its threshold in either direction", (frames) => {
  runtime.open("arrivals");
  runtime.state.setState((state) => ({ record: { ...state.record!, stepId: "through" } }));
  ready();
  useEditorStore.setState({ playing: true });
  expect(runtime.state.getState().passed).toBe(false);
  const evaluate = vi.spyOn(runtime, "evaluate");
  for (let frame = 1; frame <= frames; frame++) useEditorStore.setState({ cursorT: 4.99 * frame / frames });
  expect(evaluate).not.toHaveBeenCalled();
  useEditorStore.setState({ cursorT: 5 });
  expect(runtime.state.getState().passed).toBe(true);
  expect(evaluate).toHaveBeenCalledTimes(1);
  for (let frame = 1; frame <= frames; frame++) useEditorStore.setState({ cursorT: 5 + 4 * frame / frames });
  expect(evaluate).toHaveBeenCalledTimes(1);
  useEditorStore.setState({ cursorT: 4.99 });
  expect(runtime.state.getState().passed).toBe(false);
  expect(evaluate).toHaveBeenCalledTimes(2);
});

it("refreshes playback thresholds when the step, waypoints or accepted plan changes", () => {
  runtime.open("arrivals"); ready();
  runtime.state.setState((state) => ({ record: { ...state.record!, stepId: "through" } }));
  useEditorStore.setState({ cursorT: 5 });
  expect(runtime.state.getState().passed).toBe(true);
  runtime.state.setState((state) => ({ record: { ...state.record!, stepId: "select-1" } }));
  runtime.evaluate();
  runtime.state.setState((state) => ({ record: { ...state.record!, stepId: "through" } }));
  useEditorStore.setState({ cursorT: 4 });
  expect(runtime.state.getState().passed).toBe(false);
  const plan = { ...ready(), waypointTimes: new Float64Array([0, 7, 10]) };
  const stamp = currentEditorPlanStamp();
  useEditorStore.setState({ plan, planStamp: stamp });
  practiceSignal({ kind: "plan", generation: practiceGeneration(), stamp, plan, routed: true });
  useEditorStore.setState({ cursorT: 6 });
  expect(runtime.state.getState().passed).toBe(false);
  useEditorStore.setState({ cursorT: 7 });
  expect(runtime.state.getState().passed).toBe(true);
  useEditorStore.getState().moveWaypoint(1, 8.6, 6);
  useEditorStore.setState({ cursorT: 8 });
  expect(runtime.state.getState().passed).toBe(false);
});
