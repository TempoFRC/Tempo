import { StrictMode } from "react";
import { afterEach, beforeEach, expect, test, vi } from "vitest";
import { act, cleanup, render } from "@testing-library/react";
import { AUTOSAVE_MS, usePathEditing, type PathEditing } from "./usePathEditing";
import { PlannerContext } from "../../planner/plannerContext";
import { isPathOpen, useEditorStore } from "./pathEditorStore";
import { applyWorkspace, buildWorkspace } from "../../workspace/workspace";
import { useProjectStore, type PathProject } from "../../workspace/projectStore";
import { usePackStore } from "../packs/packStore";
import { useRobotStore } from "../robot/robotStore";
import { setProjectWpilib } from "../robot/deriveConstraints";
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
  setProjectWpilib(null);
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

test.each([
  ["the preferred obstacle gap", () => useRobotStore.getState().setRobot({ obstacleMarginM: 0.5 })],
  ["a measured limit", () => useRobotStore.getState().setRobot({ tuning: { measured: { maxVelocity: 2 } } })],
  ["a default path limit", () => useSettingsStore.getState().update({ maxV: 2 })],
  ["the connected project's WPILib release", () => setProjectWpilib("2027.0.0-alpha-8")],
])("plans again when %s changes while the path is open", async (_name, change) => {
  // robot code read back from disk changes these under an open path
  mount();
  await task();
  expect(preview).toHaveBeenCalledTimes(1);
  expect(editing.stale).toBe(false);
  act(() => { change(); });
  expect(editing.stale).toBe(true);
  await task();
  expect(preview).toHaveBeenCalledTimes(2);
  expect(editing.stale).toBe(false);
  expect(editing.planning).toBe(false);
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

test.each(["matching preview", "another edit", "closed path", "workspace replacement"] as const)(
  "handles a late thumbnail after autosave: %s", async (outcome) => {
    const view = mount();
    await task();
    let finish!: (value: RoutedPreviewResult) => void;
    preview.mockImplementationOnce(() => new Promise((resolve) => { finish = resolve; }));
    act(() => useEditorStore.getState().moveWaypoint(1, 9, 6));
    await task();
    act(() => vi.advanceTimersByTime(AUTOSAVE_MS));
    expect(useProjectStore.getState().paths.p1).toMatchObject({ thumb: null, waypoints: [{ x: 2 }, { x: 9 }] });
    expect(useEditorStore.getState().dirty).toBe(false);
    const beforePreview = useProjectStore.getState().paths.p1;
    act(() => vi.advanceTimersByTime(20));
    if (outcome === "another edit") act(() => useEditorStore.getState().moveWaypoint(1, 10, 6));
    if (outcome === "closed path") view.unmount();
    if (outcome === "workspace replacement") {
      const bundle = buildWorkspace(1);
      const edited = bundle.paths.p1;
      await act(async () => { await applyWorkspace({ ...bundle, paths: {
        p1: { ...edited, waypoints: [edited.waypoints[0], { ...edited.waypoints[1], x: 10 }] },
      } }); });
    }
    await act(async () => finish(result(9)));
    const saved = useProjectStore.getState().paths.p1;
    expect(saved.waypoints[1].x).toBe(outcome === "workspace replacement" ? 10 : 9);
    expect(saved.thumb?.samples ?? null).toEqual(outcome === "matching preview" ? Array.from(result(9).plan!.samples) : null);
    if (outcome === "matching preview") {
      expect({ ...saved, thumb: null }).toEqual(beforePreview);
      expect(saved.updatedAt).toBe(beforePreview.updatedAt);
      expect(saved.waypoints).toBe(beforePreview.waypoints);
    }
    expect(useEditorStore.getState().dirty).toBe(outcome === "another edit");
  },
);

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

test("writes an edit made inside the autosave delay when the page closes", () => {
  mount();
  act(() => useEditorStore.getState().moveWaypoint(1, 9, 6));
  act(() => { vi.advanceTimersByTime(AUTOSAVE_MS / 2); });
  act(() => { window.dispatchEvent(new Event("pagehide")); });
  expect(JSON.parse(localStorage.getItem("tempo.paths.v2")!).p1.waypoints[1].x).toBe(9);
  expect(editing.dirty).toBe(false);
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
