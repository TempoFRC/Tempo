import { act, cleanup, fireEvent, render, screen } from "@testing-library/react";
import { afterEach, beforeEach, expect, it, vi } from "vitest";
import { NumberField } from "../components/form/NumberField";
import { currentEditorPlanStamp, useEditorStore } from "../features/paths/pathEditorStore";
import { useSettingsStore } from "../features/settings/settingsStore";
import type { PlanResult } from "../planner/types";
import { SCOPED_UNIT_CHOICES } from "../test/quantityDrafts";
import { setWorkspaceActivity } from "../workspace/activity";
import { PROGRESS_KEY, TutorialProgress } from "./progress";
import { TutorialRuntime } from "./runtime";
import { practiceGeneration, practiceSignal } from "./signals";
import { stepInUnits } from "./stepModel";

const backend = () => ({ init: vi.fn(), parsePack: vi.fn(), loadPack: vi.fn(), planPreview: vi.fn(), planRouted: vi.fn() });
let runtime: TutorialRuntime;
beforeEach(() => {
  localStorage.clear(); setWorkspaceActivity("practice");
  runtime = new TutorialRuntime(backend());
});
afterEach(() => { cleanup(); runtime.dispose(); setWorkspaceActivity("workspace"); });

function Fields() {
  const point = useEditorStore((state) => state.waypoints[2]);
  return <>{(["x", "y"] as const).map((axis) => <NumberField key={axis} ariaLabel={`waypoint ${axis}`} si="m" value={point[axis]}
    onChange={(value) => useEditorStore.getState().updateWaypoint(2, { [axis]: value })} />)}</>;
}
function advance() {
  runtime.evaluate();
  expect(runtime.state.getState().passed, runtime.state.getState().record?.stepId).toBe(true);
  runtime.advance();
}
async function enter(axis: "x" | "y") {
  const { lesson, record } = runtime.state.getState();
  const action = stepInUnits(lesson!.steps.find((step) => step.id === record!.stepId)!, useSettingsStore.getState()).action;
  if (action.kind !== "type") throw new Error("Expected a typed step.");
  await act(async () => { fireEvent.change(screen.getByRole("textbox", { name: `waypoint ${axis}` }), { target: { value: action.value } }); });
  advance();
}
async function atY() {
  runtime.open("draw-route");
  useEditorStore.setState({ screen: { view: "path", id: "tutorial-route" } }); advance();
  useEditorStore.getState().addWaypoint(8, 4); advance();
  useEditorStore.getState().select(2); advance();
  render(<Fields />);
  await enter("x");
}
function finish() {
  const points = useEditorStore.getState().waypoints;
  const plan: PlanResult = { count: points.length, stride: 5, duration: 2,
    samples: Float64Array.from(points.flatMap((point, index) => [index, point.x, point.y, 0, 0])) };
  const stamp = currentEditorPlanStamp();
  useEditorStore.setState({ plan, planStamp: stamp });
  practiceSignal({ kind: "plan", generation: practiceGeneration(), stamp, plan, routed: true });
  useEditorStore.setState({ playing: true }); advance(); advance();
  const saved = new TutorialProgress().value.lessons["draw-route"];
  expect(saved.completed).toBe(true);
  expect(Object.values(saved.checkpoints)).toEqual(Array(7).fill("passed"));
}

const pairs = SCOPED_UNIT_CHOICES.flatMap((from, index) => {
  const to = SCOPED_UNIT_CHOICES[SCOPED_UNIT_CHOICES.length - index - 1];
  return [{ from, to, simpleNames: true }, { from: to, to: from, simpleNames: false }];
});
it.each(pairs)("keeps entered X through every unit pair, naming change and resume: %j", async ({ from, to, simpleNames }) => {
  useSettingsStore.setState({ ...from, simpleNames: !simpleNames });
  await atY();
  const entered = useEditorStore.getState().waypoints[2].x;
  const completed = { ...runtime.state.getState().record!.checkpoints };
  await act(async () => { useSettingsStore.setState({ ...to, simpleNames }); });
  expect(runtime.state.getState().record!.checkpoints).toEqual(completed);
  cleanup(); runtime.dispose();
  runtime = new TutorialRuntime(backend()); runtime.open("draw-route");
  expect(runtime.state.getState().record!.checkpoints).toEqual(completed);
  expect(useEditorStore.getState().waypoints[2].x).toBe(entered);
  expect(useSettingsStore.getState()).toMatchObject({ ...to, simpleNames });
  render(<Fields />);
  await enter("y");
  expect(useEditorStore.getState().waypoints[2].x).toBe(entered);
  cleanup(); finish();
});

it("recovers a legacy 375-inch X target, rejects unrelated edits and removes its receipt on Back", async () => {
  useSettingsStore.setState({ units: "in", angularUnit: "deg", robotUnits: "editor" });
  await atY();
  cleanup(); runtime.dispose();
  const old = JSON.parse(localStorage.getItem(PROGRESS_KEY)!);
  delete old.lessons["draw-route"].quantities;
  localStorage.setItem(PROGRESS_KEY, JSON.stringify(old));
  useSettingsStore.setState({ units: "m", angularUnit: "rad" });
  runtime = new TutorialRuntime(backend()); runtime.open("draw-route");
  expect(runtime.state.getState().record!.quantities).toEqual({ "place-x": { value: 9.525, unit: "m" } });
  useEditorStore.getState().updateWaypoint(2, { y: 6, x: 9.6 });
  expect(runtime.state.getState().passed).toBe(false);
  expect(runtime.state.getState().feedback).not.toEqual("");
  useEditorStore.getState().updateWaypoint(2, { x: 9.525 });
  expect(runtime.state.getState().passed).toBe(true);
  runtime.back();
  expect(runtime.state.getState().record!.quantities).toEqual({});
  expect(runtime.state.getState().record!.checkpoints["place-x"]).toBeUndefined();
  render(<Fields />);
  await enter("x"); await enter("y"); cleanup(); finish();
});
