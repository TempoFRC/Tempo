import { StrictMode } from "react";
import { afterEach, beforeEach, expect, test, vi } from "vitest";
import { act, cleanup, render } from "@testing-library/react";
import { AUTOSAVE_MS, usePathEditing, type PathEditing } from "./usePathEditing";
import { PlannerContext } from "../../planner/plannerContext";
import { isPathOpen, useEditorStore } from "./pathEditorStore";
import { useProjectStore, type PathProject } from "../../workspace/projectStore";
import { usePackStore } from "../packs/packStore";
import { useRobotStore } from "../robot/robotStore";
import { useSettingsStore } from "../settings/settingsStore";
import { useBindingsStore } from "../bindings/bindingsStore";
import { planPreviewRouted, type RoutedPreviewResult } from "../../planner/routedPreviewCache";
import type { PlannerService } from "../../planner/types";
import { draftHeld } from "../sync/draftHold";
import { setWorkspaceActivity } from "../../workspace/activity";
import { TutorialRuntime } from "../../tutorial/runtime";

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
const preview = vi.mocked(planPreviewRouted);
let editing: PathEditing;

function result(x = 8): RoutedPreviewResult {
  return { routed: true, plan: { samples: new Float64Array([0, 2, 2, 0, 0, 1, x, 6, 0, 0]),
    stride: 5, count: 2, duration: 1, waypointTimes: new Float64Array([0, 1]) } };
}

/** run the tasks queued so far, as the browser runs the next task. */
async function task() {
  const ready = [...tasks.queue];
  await act(async () => {
    for (const [id, run] of ready) if (tasks.queue.delete(id)) run();
  });
}

/** a view other than the Paths page that edits a path in place. */
function Host({ id }: { id: string | null }) {
  editing = usePathEditing(id);
  return null;
}
const mount = (id: string | null = "p1") => render(<StrictMode><PlannerContext.Provider value={{} as PlannerService}>
  <Host id={id} /></PlannerContext.Provider></StrictMode>);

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
  // the auto screen, not the Paths page.
  useEditorStore.getState().setScreen({ view: "auto", id: "a1" });
  preview.mockReset(); preview.mockResolvedValue(result());
});

afterEach(() => {
  cleanup();
  setWorkspaceActivity("workspace");
  vi.unstubAllGlobals();
  vi.useRealTimers();
});

test("loads the path and holds it open while mounted, off the Paths page", () => {
  const view = mount();
  const st = useEditorStore.getState();
  expect(st).toMatchObject({ pathId: "p1", openPathId: "p1", pathName: "Route", dirty: false });
  expect(st.waypoints.map((w) => w.x)).toEqual([2, 8]);
  expect(isPathOpen(st)).toBe(true);
  view.unmount();
  expect(useEditorStore.getState().openPathId).toBeNull();
  expect(isPathOpen(useEditorStore.getState())).toBe(false);
});

test("plans on the next task and reports the plan's state", async () => {
  mount();
  expect(preview).not.toHaveBeenCalled();
  await task();
  expect(preview).toHaveBeenCalledTimes(1);
  expect(preview.mock.lastCall?.[1].waypoints.map((w) => w.x)).toEqual([2, 8]);
  expect(useEditorStore.getState().plan?.count).toBe(2);
  expect(editing).toMatchObject({ planning: false, stale: false, unrouted: false, blockedReason: undefined });
  act(() => useEditorStore.getState().moveWaypoint(1, 9, 6));
  expect(editing.stale).toBe(true);
  expect(editing.planning).toBe(true);
  preview.mockResolvedValueOnce(result(9));
  await task();
  // an edit's request shows through the stale plan, not a flag of its own.
  expect(editing.busy).toBe(false);
  expect(preview.mock.lastCall?.[1].waypoints[1].x).toBe(9);
  expect(editing).toMatchObject({ planning: false, stale: false });
});

test("a failed plan reports why, and retry plans again", async () => {
  preview.mockRejectedValueOnce(new Error("no route"));
  mount();
  await task();
  expect(editing.blockedReason).toBe("no route");
  expect(useEditorStore.getState().plan).toBeNull();
  act(() => editing.retry());
  await task();
  expect(preview).toHaveBeenCalledTimes(2);
  expect(editing.blockedReason).toBeUndefined();
});

test("tutorial Retry plan reloads a failed pack through the editor's production retry", async () => {
  const actual = await vi.importActual<typeof import("../../planner/routedPreviewCache")>("../../planner/routedPreviewCache");
  preview.mockImplementation(actual.planPreviewRouted);
  const planner: PlannerService = { init: vi.fn(), parsePack: vi.fn(), planPreview: vi.fn(),
    loadPack: vi.fn().mockRejectedValueOnce(new Error("Temporary pack failure")).mockResolvedValue(undefined),
    planRouted: vi.fn().mockResolvedValue(result().plan) };
  setWorkspaceActivity("practice");
  const runtime = new TutorialRuntime(planner);
  runtime.open("first-motion");
  const view = render(<PlannerContext.Provider value={planner}><Host id="tutorial-route" /></PlannerContext.Provider>);
  try {
    await task();
    expect(runtime.state.getState().error).toContain("Temporary pack failure");
    expect(planner.loadPack).toHaveBeenCalledOnce();
    act(() => runtime.retry());
    await task();
    expect(planner.loadPack).toHaveBeenCalledTimes(2);
    expect(planner.planRouted).toHaveBeenCalledOnce();
    expect(runtime.state.getState()).toMatchObject({ error: null, planning: false, passed: false });
    expect(editing.blockedReason).toBeUndefined();
  } finally { view.unmount(); runtime.dispose(); }
});

test("writes settled edits to the workspace after the autosave delay", () => {
  mount();
  act(() => useEditorStore.getState().moveWaypoint(1, 9, 6));
  expect(editing.dirty).toBe(true);
  act(() => { vi.advanceTimersByTime(AUTOSAVE_MS - 1); });
  expect(useProjectStore.getState().paths.p1.waypoints[1].x).toBe(8);
  act(() => { vi.advanceTimersByTime(1); });
  expect(useProjectStore.getState().paths.p1.waypoints[1].x).toBe(9);
  expect(editing.dirty).toBe(false);
});

test("unmounting drops the pending autosave, and save writes edits at once", () => {
  const view = mount();
  act(() => useEditorStore.getState().moveWaypoint(1, 9, 6));
  act(() => editing.save());
  expect(useProjectStore.getState().paths.p1.waypoints[1].x).toBe(9);
  act(() => useEditorStore.getState().moveWaypoint(1, 10, 6));
  view.unmount();
  act(() => { vi.advanceTimersByTime(AUTOSAVE_MS * 2); });
  expect(useProjectStore.getState().paths.p1.waypoints[1].x).toBe(9);
});

test("a draft in the open path's code holds background updates until the path closes", () => {
  const view = mount();
  act(() => useEditorStore.getState().setCodeBlocked(true));
  expect(draftHeld()).toBe(true);
  view.unmount();
  expect(draftHeld()).toBe(false);
});

test("a missing path is neither loaded nor held open", () => {
  mount("gone");
  expect(useEditorStore.getState()).toMatchObject({ openPathId: null, pathId: null });
  expect(isPathOpen(useEditorStore.getState())).toBe(false);
});

test("loads the path again from a replaced workspace without unmounting, dropping the old copy's edits", () => {
  mount();
  act(() => useEditorStore.getState().moveWaypoint(1, 9, 6));
  const imported = { ...structuredClone(project), waypoints: [project.waypoints[0], { ...project.waypoints[1], x: 12 }] };
  act(() => useProjectStore.setState((s) => ({ paths: { p1: imported }, generation: s.generation + 1 })));
  expect(useEditorStore.getState()).toMatchObject({ openPathId: "p1", dirty: false, past: [] });
  expect(useEditorStore.getState().waypoints[1].x).toBe(12);
  act(() => { vi.advanceTimersByTime(AUTOSAVE_MS * 2); });
  expect(useProjectStore.getState().paths.p1.waypoints[1].x).toBe(12);
  // a workspace without the path: the old copy is no longer open.
  act(() => useProjectStore.setState((s) => ({ paths: {}, generation: s.generation + 1 })));
  expect(useEditorStore.getState().openPathId).toBeNull();
});

test("a waypoint drag plans on every move", async () => {
  mount();
  await task();
  expect(preview).toHaveBeenCalledTimes(1);
  act(() => useEditorStore.getState().beginGesture());
  for (let k = 1; k <= 3; k++) {
    act(() => useEditorStore.getState().moveWaypoint(1, 8 + k * 0.05, 6));
    await task();
    expect(preview).toHaveBeenCalledTimes(1 + k);
    expect(preview.mock.lastCall?.[1].waypoints[1].x).toBeCloseTo(8 + k * 0.05, 9);
  }
  act(() => useEditorStore.getState().endGesture());
});

test("a bias handle drag plans on every move, so the field always shows the real plan", async () => {
  mount();
  await task();
  expect(preview).toHaveBeenCalledTimes(1);
  act(() => useEditorStore.getState().beginGesture());
  for (let k = 1; k <= 3; k++) {
    act(() => useEditorStore.getState().updateWaypoint(1, { bias: { dirRad: k / 10, reachM: 1 } }));
    await task();
    expect(preview).toHaveBeenCalledTimes(1 + k);
    expect(preview.mock.lastCall?.[1].waypoints[1].bias!.dirRad).toBeCloseTo(k / 10, 4);
  }
  act(() => useEditorStore.getState().endGesture());
});
