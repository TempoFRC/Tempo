import { StrictMode } from "react";
import { afterEach, beforeEach, expect, test, vi } from "vitest";
import { act, cleanup, render } from "@testing-library/react";
import { PathScreen } from "./PathScreen";
import { PlannerContext } from "../../planner/plannerContext";
import { currentEditorPlanStamp, useEditorStore } from "./pathEditorStore";
import { useProjectStore, type PathProject } from "../../workspace/projectStore";
import { packDocFromGamePack, usePackStore } from "../packs/packStore";
import { useRobotStore } from "../robot/robotStore";
import { useSettingsStore } from "../settings/settingsStore";
import { useBindingsStore } from "../bindings/bindingsStore";
import { planPreviewRouted, type RoutedPreviewResult } from "../../planner/routedPreviewCache";
import type { PlannerService } from "../../planner/types";
import { PRESETS } from "../packs/presets";

vi.mock("../../canvas/CanvasStage", () => ({ CanvasStage: () => null }));
vi.mock("./PathCodeMode", () => ({ PathCodeMode: () => null }));
// the preview's next-task dispatch, run by hand.
const tasks = vi.hoisted(() => ({ queue: new Map<number, () => void>(), next: 0 }));
vi.mock("../../planner/nextTask", () => ({
  nextTask: (run: () => void) => {
    const id = ++tasks.next;
    tasks.queue.set(id, run);
    return () => { tasks.queue.delete(id); };
  },
}));
vi.mock("../../planner/routedPreviewCache", async (original) => ({
  ...await original<typeof import("../../planner/routedPreviewCache")>(),
  planPreviewRouted: vi.fn(),
}));

const project: PathProject = {
  id: "p1", name: "Route", createdAt: 0, updatedAt: 0,
  waypoints: [{ id: "start", x: 2, y: 2, heading: { fixedRad: 0 } }, { id: "end", x: 8, y: 6, heading: "any" }],
  fieldLen: 16.541, fieldWid: 8.069, maxV: 4.5, maxA: 3, maxC: 8.1,
};
const planner = {} as PlannerService;
const preview = vi.mocked(planPreviewRouted);

function result(x = 8): RoutedPreviewResult {
  return { routed: true, plan: { samples: new Float64Array([0, 2, 2, 0, 0, 1, x, 6, 0, 0]),
    stride: 5, count: 2, duration: 1, waypointTimes: new Float64Array([0, 1]) } };
}

function deferred() {
  let resolve!: (value: RoutedPreviewResult) => void;
  let reject!: (error: Error) => void;
  const promise = new Promise<RoutedPreviewResult>((yes, no) => { resolve = yes; reject = no; });
  return { promise, resolve, reject };
}

/** run the tasks queued so far, as the browser runs the next task. */
async function task() {
  const ready = [...tasks.queue];
  await act(async () => {
    for (const [id, run] of ready) if (tasks.queue.delete(id)) run();
  });
}

const mount = () => render(<StrictMode><PlannerContext.Provider value={planner}><PathScreen /></PlannerContext.Provider></StrictMode>);
const move = (x: number) => act(() => useEditorStore.getState().moveWaypoint(1, x, 6));

beforeEach(() => {
  vi.useFakeTimers();
  tasks.queue.clear(); tasks.next = 0;
  localStorage.clear();
  useEditorStore.setState(useEditorStore.getInitialState(), true);
  useProjectStore.setState({ paths: { p1: structuredClone(project) }, autos: {}, hydrated: true });
  usePackStore.setState(usePackStore.getInitialState(), true);
  useRobotStore.setState(useRobotStore.getInitialState(), true);
  useSettingsStore.setState(useSettingsStore.getInitialState(), true);
  useBindingsStore.setState(useBindingsStore.getInitialState(), true);
  useEditorStore.getState().setScreen({ view: "path", id: "p1" });
  preview.mockReset(); preview.mockResolvedValue(result());
});

afterEach(() => {
  cleanup();
  vi.unstubAllGlobals();
  vi.useRealTimers();
});

test("an edit before a scheduled task updates its inputs without postponing the task", async () => {
  mount();
  const pending = [...tasks.queue.keys()];
  move(9);
  expect([...tasks.queue.keys()]).toEqual(pending);
  await task();
  expect(preview).toHaveBeenCalledTimes(1);
  expect(preview.mock.lastCall?.[1].waypoints[1].x).toBe(9);
});

test("continuous edits, one a task, produce previews before movement ends", async () => {
  mount();
  for (let i = 0; i < 5; i++) {
    move(8.5 + i);
    const ready = [...tasks.queue];
    move(9 + i);
    await act(async () => {
      for (const [id, run] of ready) {
        if (tasks.queue.delete(id)) run();
      }
    });
  }
  expect(preview).toHaveBeenCalledTimes(5);
  expect(useEditorStore.getState().planStamp).toBe(currentEditorPlanStamp());
});

test("a busy planner retains only the latest waiting edit and publishes progress with its original stamp", async () => {
  const first = deferred(), last = deferred();
  preview.mockReturnValueOnce(first.promise).mockReturnValueOnce(last.promise);
  mount();
  await task();
  const firstStamp = currentEditorPlanStamp();
  for (const x of [9, 10, 11]) { move(x); await task(); }
  expect(preview).toHaveBeenCalledTimes(1);
  await act(async () => first.resolve(result(8)));
  expect(useEditorStore.getState().plan?.samples[6]).toBe(8);
  expect(useEditorStore.getState().planStamp).toBe(firstStamp);
  expect(firstStamp).not.toBe(currentEditorPlanStamp());
  await task();
  expect(preview).toHaveBeenCalledTimes(2);
  expect(preview.mock.lastCall?.[1].waypoints[1].x).toBe(11);
  await act(async () => last.resolve(result(11)));
  expect(useEditorStore.getState().plan?.samples[6]).toBe(11);
  expect(useEditorStore.getState().planStamp).toBe(currentEditorPlanStamp());
});

test.each(["alliance", "pack", "robot", "angular limits", "drivetrain", "topology", "document", "mirror", "waypoint mirror"])("a result from an old %s context is discarded", async (kind) => {
  const first = deferred();
  preview.mockReturnValueOnce(first.promise);
  mount(); await task();
  act(() => {
    if (kind === "mirror") useEditorStore.getState().mirrorPath();
    if (kind === "waypoint mirror") useEditorStore.getState().mirrorWaypoints([1]);
    if (kind === "alliance") useProjectStore.getState().updatePath("p1", { origin: "red" });
    if (kind === "pack") {
      const pack = packDocFromGamePack(structuredClone(PRESETS[0]));
      usePackStore.setState({ packs: { [pack.id]: pack }, activePackId: pack.id });
    }
    if (kind === "robot") useRobotStore.getState().setRobot({ drivetrain: { length: "30 in", width: "30 in" } });
    if (kind === "angular limits") useRobotStore.getState().setRobot({ maxAngularAccelerationRadS2: 3 });
    if (kind === "drivetrain") useRobotStore.getState().setRobot({ drivetrainType: "differential" });
    if (kind === "topology") useEditorStore.getState().addWaypoint(12, 6);
    if (kind === "document") {
      useProjectStore.setState({ paths: { p1: project, p2: { ...project, id: "p2" } } });
      useEditorStore.getState().setScreen({ view: "path", id: "p2" });
    }
  });
  await act(async () => first.resolve(result(8)));
  expect(useEditorStore.getState().plan).toBeNull();
  await task();
  expect(preview).toHaveBeenCalledTimes(2);
});

test("deleting the last leg clears the preview without waiting for a running plan", async () => {
  const first = deferred();
  preview.mockReturnValueOnce(first.promise);
  mount(); await task();
  act(() => useEditorStore.getState().deleteWaypoint(1));
  await task();
  expect(useEditorStore.getState().plan).toBeNull();
  await act(async () => first.resolve(result()));
  expect(useEditorStore.getState().plan).toBeNull();
  expect(preview).toHaveBeenCalledTimes(1);
});

test("unmount cancels pending work and prevents a running plan from publishing", async () => {
  const first = deferred();
  preview.mockReturnValueOnce(first.promise);
  const view = mount(); await task(); move(9);
  view.unmount();
  await act(async () => first.resolve(result()));
  await task();
  expect(useEditorStore.getState().plan).toBeNull();
  expect(preview).toHaveBeenCalledTimes(1);
  expect(tasks.queue.size).toBe(0);
});

test("an obsolete failure leaves the visible preview intact and releases the latest waiting edit", async () => {
  const failed = deferred();
  preview.mockResolvedValueOnce(result()).mockReturnValueOnce(failed.promise);
  mount(); await task();
  const before = useEditorStore.getState().plan;
  move(9); await task(); move(10);
  await act(async () => failed.reject(new Error("old point is blocked")));
  expect(useEditorStore.getState().plan).toBe(before);
  await task();
  expect(preview).toHaveBeenCalledTimes(3);
  expect(preview.mock.lastCall?.[1].waypoints[1].x).toBe(10);
});
