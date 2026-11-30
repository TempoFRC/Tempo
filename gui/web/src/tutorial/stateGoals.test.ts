import { useSettingsStore } from "../features/settings/settingsStore";
import { afterEach, beforeEach, expect, it, vi } from "vitest";
import { currentEditorPlanStamp, useEditorStore } from "../features/paths/pathEditorStore";
import { setWorkspaceActivity } from "../workspace/activity";
import { TutorialRuntime } from "./runtime";
import { practiceGeneration, practiceSignal } from "./signals";
import type { PlanResult } from "../planner/types";

let runtime: TutorialRuntime;
beforeEach(() => {
  useSettingsStore.setState({ units: "m", angularUnit: "deg", massUnit: "kg", speedUnit: undefined, accelerationUnit: undefined, robotUnits: "editor" });
  localStorage.clear(); setWorkspaceActivity("practice");
  useEditorStore.setState(useEditorStore.getInitialState(), true);
  runtime = new TutorialRuntime({ init: vi.fn(), parsePack: vi.fn(), loadPack: vi.fn(), planPreview: vi.fn(), planRouted: vi.fn() });
});
afterEach(() => { runtime.dispose(); setWorkspaceActivity("workspace"); });

function at(lesson: string, stepId: string) {
  runtime.open(lesson);
  runtime.state.setState((state) => ({ record: { ...state.record!, stepId } }));
}

it("detects a later goal after a missed action without a widget receipt", () => {
  at("first-motion", "play-route");
  runtime.advance(true);
  runtime.advance(true);
  runtime.state.setState((state) => ({ record: { ...state.record!, stepId: "select-leg" } }));
  useEditorStore.getState().select(1);
  expect(runtime.state.getState().passed).toBe(true);
});

it("accepts an already satisfied input from the document", () => {
  at("draw-route", "place-y");
  useEditorStore.getState().addWaypoint(9.5, 6);
  expect(runtime.state.getState().passed).toBe(true);
});

it("allows continuing immediately after a current routed playback starts", () => {
  at("first-motion", "play-route");
  const [start, end] = useEditorStore.getState().waypoints;
  const plan: PlanResult = { count: 3, stride: 5, duration: 5,
    samples: new Float64Array([0, start.x, start.y, 0, 0, 2, 8, 4, 0, 4.5, 5, end.x, end.y, 0, 0]) };
  const stamp = currentEditorPlanStamp();
  useEditorStore.setState({ plan, planStamp: stamp });
  practiceSignal({ kind: "plan", generation: practiceGeneration(), stamp, plan, routed: true });
  useEditorStore.getState().setPlaying(true);
  expect(runtime.state.getState().passed).toBe(true);
  expect(useEditorStore.getState().cursorT).toBe(0);
});
