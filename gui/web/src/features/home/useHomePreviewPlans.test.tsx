import type { ReactNode } from "react";
import { act, cleanup, renderHook, waitFor } from "@testing-library/react";
import { afterEach, beforeEach, expect, test, vi } from "vitest";
import type { PackReceipt, PlanResult, PlannerService } from "../../planner/types";
import { PlannerContext } from "../../planner/plannerContext";
import { useBindingsStore } from "../bindings/bindingsStore";
import { packDocFromGamePack, usePackStore } from "../packs/packStore";
import { useProjectStore, type PathProject } from "../../workspace/projectStore";
import { useRobotStore } from "../robot/robotStore";
import type { HomePreview } from "./homePreview";
import { collectHomePreview } from "./homePreview";
import { useHomePreviewPlans } from "./useHomePreviewPlans";

let planner: PlannerService;
const wrapper = ({ children }: { children: ReactNode }) => <PlannerContext.Provider value={planner}>{children}</PlannerContext.Provider>;
const plan = (bendY = 4): PlanResult => ({
  samples: new Float64Array([0, 1, 1, 0, 0, 1, 3, bendY, 0, 2, 2, 5, 1, 0, 0]),
  stride: 5, count: 3, duration: 2, waypointTimes: new Float64Array([0, 2]),
});
const path = (): PathProject => ({
  id: "path", name: "Route", createdAt: 0, updatedAt: 0, fieldLen: 16, fieldWid: 8,
  maxV: 4, maxA: 3, maxC: 8, origin: "blue",
  waypoints: [{ x: 1, y: 1, heading: "any" }, { x: 5, y: 1, heading: "any" }],
  thumb: { samples: [0, 1, 1, 0, 0, 1, 3, 7, 0, 0, 2, 5, 1, 0, 0] },
});
const preview = (route: PathProject): Map<string, HomePreview> => new Map([
  ["card", { routes: [{ path: route }] }],
]);
const deferred = <T,>() => {
  let resolve!: (value: T) => void;
  let reject!: (error: Error) => void;
  const promise = new Promise<T>((yes, no) => { resolve = yes; reject = no; });
  return { promise, resolve, reject };
};

beforeEach(() => {
  localStorage.clear();
  useBindingsStore.setState(useBindingsStore.getInitialState(), true);
  useRobotStore.setState(useRobotStore.getInitialState(), true);
  useProjectStore.setState(useProjectStore.getInitialState(), true);
  usePackStore.setState(usePackStore.getInitialState(), true);
  const pack = packDocFromGamePack({
    id: "field", name: "Field", year: 2026, version: 1, fieldLen: 16, fieldWid: 8,
    origin: "alwaysBlue", symmetry: "none", shapes: [], createdAt: 0, updatedAt: 0,
  });
  usePackStore.setState({ activePackId: pack.id, packs: { [pack.id]: pack } });
  planner = {
    init: vi.fn(async () => {}),
    planPreview: vi.fn(async () => plan()),
    planRouted: vi.fn(async () => plan()),
    loadPack: vi.fn(async () => ({ length: 16, width: 8, fieldCenter: [8, 4] as [number, number], symmetry: 0, shapes: [] })),
    parsePack: vi.fn(async () => ({ length: 16, width: 8, shapes: [] })),
  };
});
afterEach(() => { cleanup(); vi.restoreAllMocks(); });

test("unusable limits leave a waypoint thumbnail and recover without crashing Home", async () => {
  const route = { ...path(), maxA: 0 };
  const { result, rerender } = renderHook(({ previews }) => useHomePreviewPlans(previews), {
    wrapper, initialProps: { previews: preview(route) },
  });
  expect(result.current.get("card")![0].samples).toBeNull();
  // a route the preview refuses has no duration to show.
  expect(result.current.get("card")![0].duration).toBeNull();
  expect(planner.planRouted).not.toHaveBeenCalled();
  rerender({ previews: preview({ ...route, maxA: 3 }) });
  await waitFor(() => expect(result.current.get("card")![0].samples).toEqual(Array.from(plan().samples)));
  expect(result.current.get("card")![0].duration).toBe(plan().duration);
});

test.each(["maxAngularVelocityRadS", "maxAngularAccelerationRadS2"] as const)("invalid persisted %s leaves Home usable and recovers after correction", async (field) => {
  for (const value of [-1, null, "invalid", NaN, Infinity]) {
    localStorage.setItem("tempo.robot.v3", JSON.stringify({ ...useRobotStore.getInitialState().config, [field]: value }));
    await useRobotStore.getState().hydrate();
    vi.mocked(planner.planRouted).mockClear();
    const previews = preview(path());
    const { result, unmount } = renderHook(() => useHomePreviewPlans(previews), { wrapper });
    expect(result.current.get("card")![0]).toMatchObject({ samples: null, connectWaypoints: false });
    expect(planner.planRouted).not.toHaveBeenCalled();
    expect(planner.planPreview).not.toHaveBeenCalled();
    act(() => useRobotStore.getState().setRobot({ [field]: 3 }));
    await waitFor(() => expect(result.current.get("card")![0].samples).toEqual(Array.from(plan().samples)));
    const requestField = field === "maxAngularVelocityRadS" ? "max_angular_velocity_rad_s" : "max_angular_acceleration_rad_s2";
    expect(vi.mocked(planner.planRouted).mock.lastCall![0][requestField]).toBe(3);
    unmount();
  }
});

test("invalid angular edits hide a completed Home preview until configuration is corrected", async () => {
  const previews = preview(path());
  const { result } = renderHook(() => useHomePreviewPlans(previews), { wrapper });
  await waitFor(() => expect(result.current.get("card")![0].samples).not.toBeNull());
  act(() => useRobotStore.getState().setRobot({ maxAngularAccelerationRadS2: -1 }));
  expect(result.current.get("card")![0].samples).toBeNull();
  expect(planner.planRouted).toHaveBeenCalledOnce();
  act(() => useRobotStore.getState().setRobot({ maxAngularAccelerationRadS2: 2 }));
  await waitFor(() => expect(result.current.get("card")![0].samples).not.toBeNull());
  expect(planner.planRouted).toHaveBeenCalledTimes(2);
});

test("path and auto cards share one current routed result without persisting thumbnails", async () => {
  const update = vi.spyOn(useProjectStore.getState(), "updatePath");
  const route = path();
  const previews = new Map<string, HomePreview>([
    ["path", { routes: [{ path: route }] }],
    ["auto", { routes: [{ path: route }] }],
  ]);
  const { result } = renderHook(() => useHomePreviewPlans(previews), { wrapper });
  expect(result.current.get("path")![0].samples).toBeNull();
  await waitFor(() => expect(result.current.get("path")![0].samples).toEqual(Array.from(plan().samples)));
  expect(planner.loadPack).toHaveBeenCalledOnce();
  expect(planner.planRouted).toHaveBeenCalledOnce();
  expect(planner.planPreview).not.toHaveBeenCalled();
  expect(vi.mocked(planner.planRouted).mock.calls[0][0].samples).toBe(240);
  expect(result.current.get("auto")![0].samples).toBe(result.current.get("path")![0].samples);
  expect(update).not.toHaveBeenCalled();
});

test("a mixed-alliance auto plans its opposite-alliance path in the first path's frame", async () => {
  const blue = path();
  const red = { ...path(), id: "red", origin: "red" as const, waypoints: [
    { x: 11, y: 7, heading: { fixedRad: Math.PI } }, { x: 10, y: 7, heading: { fixedRad: Math.PI } },
  ] };
  const sources = { paths: { path: blue, red }, autos: {} };
  const auto = { id: "auto", name: "Auto", createdAt: 0, updatedAt: 0, root: {
    kind: "group" as const, id: "root", type: "sequence" as const, children: [
      { kind: "composer" as const, id: "blue-step", composerId: "path" },
      { kind: "composer" as const, id: "red-step", composerId: "red" },
    ],
  } };
  const collection = new Map([["auto", collectHomePreview(auto, sources)]]);
  const { result } = renderHook(() => useHomePreviewPlans(collection), { wrapper });
  await waitFor(() => expect(result.current.get("auto")![1].samples).not.toBeNull());
  expect(planner.planRouted).toHaveBeenCalledTimes(2);
  const requests = vi.mocked(planner.planRouted).mock.calls.map(([request]) => request);
  expect(requests.map((request) => request.alliance)).toEqual([0, 0]);
  expect(requests[1]).toMatchObject({ start: { x: 5, y: 1 }, targets: [{ x: 6, y: 1 }] });
  expect(requests[1].start.heading).toBeCloseTo(0);
  expect(result.current.get("auto")![1].waypoints).toMatchObject([{ x: 5, y: 1 }, { x: 6, y: 1 }]);
  expect(red.waypoints).toMatchObject([{ x: 11, y: 7 }, { x: 10, y: 7 }]);
});

test("route edits immediately hide the old plan while the replacement is pending", async () => {
  const next = deferred<PlanResult>();
  const route = path();
  const { result, rerender } = renderHook(({ previews }) => useHomePreviewPlans(previews), {
    wrapper, initialProps: { previews: preview(route) },
  });
  await waitFor(() => expect(result.current.get("card")![0].samples).not.toBeNull());
  vi.mocked(planner.planRouted).mockReturnValueOnce(next.promise);
  rerender({ previews: preview({ ...route, waypoints: [route.waypoints[0], { ...route.waypoints[1], y: 2 }] }) });
  expect(result.current.get("card")![0].samples).toBeNull();
  expect(result.current.get("card")![0].connectWaypoints).toBe(false);
  await waitFor(() => expect(planner.planRouted).toHaveBeenCalledTimes(2));
  await act(async () => next.resolve(plan(6)));
  expect(result.current.get("card")![0].samples).toEqual(Array.from(plan(6).samples));
});

test("a delayed result for an old pack cannot replace the current field's route", async () => {
  const first = deferred<PlanResult>();
  const second = deferred<PlanResult>();
  vi.mocked(planner.planRouted).mockReturnValueOnce(first.promise).mockReturnValueOnce(second.promise);
  const previews = preview(path());
  const { result } = renderHook(() => useHomePreviewPlans(previews), { wrapper });
  await waitFor(() => expect(planner.planRouted).toHaveBeenCalledOnce());
  act(() => usePackStore.setState((store) => ({ packs: { field: { ...store.packs.field, updatedAt: 1 } } })));
  await waitFor(() => expect(planner.planRouted).toHaveBeenCalledTimes(2));
  await act(async () => second.resolve(plan(6)));
  expect(result.current.get("card")![0].samples).toEqual(Array.from(plan(6).samples));
  await act(async () => first.resolve(plan(2)));
  expect(result.current.get("card")![0].samples).toEqual(Array.from(plan(6).samples));
});

test("returning to a pack while loads are pending requests a fresh route for that pack", async () => {
  const firstPack = usePackStore.getState().packs.field;
  const secondPack = { ...firstPack, id: "second-field", toml: firstPack.toml.replace('"Field"', '"Second field"') };
  usePackStore.setState({ packs: { field: firstPack, [secondPack.id]: secondPack } });
  const loads: ReturnType<typeof deferred<PackReceipt>>[] = [];
  let workerPack = "";
  vi.mocked(planner.loadPack).mockImplementation((toml) => {
    workerPack = toml;
    const load = deferred<PackReceipt>();
    loads.push(load);
    return load.promise;
  });
  vi.mocked(planner.planRouted).mockImplementation(async () => plan(workerPack === firstPack.toml ? 2 : 6));
  const previews = preview(path());
  const { result } = renderHook(() => useHomePreviewPlans(previews), { wrapper });
  await waitFor(() => expect(loads).toHaveLength(1));
  act(() => usePackStore.setState({ activePackId: secondPack.id }));
  await waitFor(() => expect(loads).toHaveLength(2));
  act(() => usePackStore.setState({ activePackId: firstPack.id }));
  await waitFor(() => expect(loads).toHaveLength(3));
  await act(async () => {
    for (const load of loads) load.resolve({ length: 16, width: 8, fieldCenter: [8, 4], symmetry: 0, shapes: [] });
  });
  expect(result.current.get("card")![0].samples).toEqual(Array.from(plan(2).samples));
  expect(planner.planRouted).toHaveBeenCalledOnce();
  expect(planner.planPreview).not.toHaveBeenCalled();
});

test("path renames and duplicate card references reuse in-flight and completed results", async () => {
  const first = deferred<PlanResult>();
  vi.mocked(planner.planRouted).mockReturnValueOnce(first.promise);
  const route = path();
  const { result, rerender } = renderHook(({ previews }) => useHomePreviewPlans(previews), {
    wrapper, initialProps: { previews: preview(route) },
  });
  await waitFor(() => expect(planner.planRouted).toHaveBeenCalledOnce());
  rerender({ previews: preview({ ...route, name: "Renamed", updatedAt: 1 }) });
  await act(async () => first.resolve(plan()));
  expect(result.current.get("card")![0].samples).not.toBeNull();
  rerender({ previews: new Map([
    ["card", { routes: [{ path: route }] }],
    ["second", { routes: [{ path: route }] }],
  ]) });
  await act(async () => {});
  expect(planner.planRouted).toHaveBeenCalledOnce();
  expect(result.current.get("second")![0].samples).toBe(result.current.get("card")![0].samples);
});

test("identical routes referenced twice in one card draw only once", async () => {
  const route = path();
  const previews = new Map<string, HomePreview>([["card", { routes: [
    { path: route }, { path: route },
  ] }]]);
  const { result } = renderHook(() => useHomePreviewPlans(previews), { wrapper });
  await waitFor(() => expect(result.current.get("card")![0].samples).not.toBeNull());
  expect(result.current.get("card")).toHaveLength(1);
  expect(planner.planRouted).toHaveBeenCalledOnce();
});

test("replacing the planner does not reuse another worker's plans or pending requests", async () => {
  const first = deferred<PlanResult>();
  vi.mocked(planner.planRouted).mockReturnValueOnce(first.promise);
  const previews = preview(path());
  const { result, rerender } = renderHook(() => useHomePreviewPlans(previews), { wrapper });
  await waitFor(() => expect(planner.planRouted).toHaveBeenCalledOnce());
  planner = { ...planner, planRouted: vi.fn(async () => plan(6)) };
  rerender();
  expect(result.current.get("card")![0].samples).toBeNull();
  await waitFor(() => expect(result.current.get("card")![0].samples).toEqual(Array.from(plan(6).samples)));
  await act(async () => first.resolve(plan(2)));
  expect(result.current.get("card")![0].samples).toEqual(Array.from(plan(6).samples));
  expect(planner.planRouted).toHaveBeenCalledOnce();
});

test("path event names resolve command footprints by name, not by stable ID", async () => {
  useBindingsStore.getState().setBindings({ commands: [
    { id: "cmd-123", name: "deploy", label: "Deploy", driveOwnership: "none", codeRefs: { java: "deploy", python: "deploy", cpp: "makeDeploy" },
      effect: { kind: "set", target: { inline: { frontM: 0.6, backM: 0, leftM: 0, rightM: 0 } } } },
    { id: "other", name: "cmd-123", label: "Deploy back", driveOwnership: "none", codeRefs: { java: "deployBack", python: "deploy_back", cpp: "makeDeployBack" },
      effect: { kind: "set", target: { inline: { frontM: 0, backM: 0.4, leftM: 0, rightM: 0 } } } },
  ] });
  const route = path();
  route.waypoints[1].events = [{ id: "marker", name: "cmd-123", phase: "before" }];
  const previews = preview(route);
  renderHook(() => useHomePreviewPlans(previews), { wrapper });
  await waitFor(() => expect(planner.planRouted).toHaveBeenCalledOnce());
  expect(vi.mocked(planner.planRouted).mock.calls.map(([request]) => request.footprint?.extension)).toEqual([
    { front_m: 0, back_m: 0.4, left_m: 0, right_m: 0 },
  ]);
});

test("robot, path limits, alliance, rotation, and extension effects invalidate the current route", async () => {
  const route = path();
  route.waypoints[1].events = [{ id: "marker", name: "deploy", phase: "before" }];
  const { result, rerender } = renderHook(({ previews }) => useHomePreviewPlans(previews), {
    wrapper, initialProps: { previews: preview(route) },
  });
  await waitFor(() => expect(result.current.get("card")![0].samples).not.toBeNull());
  act(() => useRobotStore.getState().setRobot((robot) => ({ ...robot, drivetrain: { ...robot.drivetrain, width: "40 in" } })));
  expect(result.current.get("card")![0].samples).toBeNull();
  await waitFor(() => expect(planner.planRouted).toHaveBeenCalledTimes(2));
  rerender({ previews: preview({ ...route, origin: "red", maxV: 1.5, maxA: 1.2, maxC: 2,
    rotTargets: [{ id: "turn", kind: "angle", segment: 1, at: 0.5, rad: 90 * (Math.PI / 180) }],
  }) });
  await waitFor(() => expect(planner.planRouted).toHaveBeenCalledTimes(3));
  act(() => useBindingsStore.getState().setBindings({ commands: [{
    id: "cmd-123", name: "deploy", label: "Deploy", driveOwnership: "none", codeRefs: { java: "deploy", python: "deploy", cpp: "makeDeploy" },
    effect: { kind: "set", target: { inline: { frontM: 0.7, backM: 0, leftM: 0, rightM: 0 } } },
  }] }));
  await waitFor(() => expect(planner.planRouted).toHaveBeenCalledTimes(4));
  expect(vi.mocked(planner.planRouted).mock.calls.at(-1)![0]).toMatchObject({
    alliance: 1, constraints: { max_velocity_mps: 1.5, max_acceleration_mps2: 1.2, max_centripetal_mps2: 2 },
    keyframes: [{ angle: Math.PI / 2 }], footprint: { extension: { front_m: 0.7 } },
  });
});

test("a failed routed preview shows waypoint dots without a geometry-only substitute", async () => {
  vi.mocked(planner.planRouted).mockRejectedValue(new Error("No route"));
  const previews = preview(path());
  const { result } = renderHook(() => useHomePreviewPlans(previews), { wrapper });
  await waitFor(() => expect(planner.planRouted).toHaveBeenCalledOnce());
  expect(planner.planPreview).not.toHaveBeenCalled();
  expect(result.current.get("card")![0]).toMatchObject({ samples: null, connectWaypoints: false });
});

test("a required terrain target never produces a substitute route after routing fails", async () => {
  vi.mocked(planner.planRouted).mockRejectedValue(new Error("No terrain target"));
  const route = path();
  route.waypoints[1].crossings = [{ terrainId: "bump", allowanceM: 0, target: { xM: 3, yM: 4 } }];
  const previews = preview(route);
  const { result } = renderHook(() => useHomePreviewPlans(previews), { wrapper });
  await waitFor(() => expect(planner.planRouted).toHaveBeenCalledOnce());
  await act(async () => {});
  expect(result.current.get("card")![0].samples).toBeNull();
  expect(planner.planPreview).not.toHaveBeenCalled();
});

test("a packless tank workspace can preview geometry without a field route", async () => {
  useRobotStore.getState().setRobot({ drivetrainType: "differential" });
  usePackStore.setState({ activePackId: null });
  const previews = preview(path());
  const { result } = renderHook(() => useHomePreviewPlans(previews), { wrapper });
  await waitFor(() => expect(result.current.get("card")![0].samples).not.toBeNull());
  expect(planner.planPreview).toHaveBeenCalledOnce();
  expect(planner.planRouted).not.toHaveBeenCalled();
});

test("a packless swerve workspace previews on an empty field, under the robot's angular limits", async () => {
  // a custom angular limit left blank is not stated in code, and the robot takes the limit it derives
  useRobotStore.getState().setRobot({ autoAngularLimits: { velocity: false, acceleration: false },
    maxAngularVelocityRadS: 0, maxAngularAccelerationRadS2: 0 });
  usePackStore.setState({ activePackId: null });
  const previews = preview(path());
  const { result } = renderHook(() => useHomePreviewPlans(previews), { wrapper });
  await waitFor(() => expect(result.current.get("card")![0].samples).not.toBeNull());
  expect(planner.planRouted).toHaveBeenCalledOnce();
  expect(planner.planPreview).not.toHaveBeenCalled();
  expect(vi.mocked(planner.loadPack).mock.calls[0][0]).toContain('name = "Preview"');
  expect(vi.mocked(planner.planRouted).mock.calls[0][0]).toMatchObject({ max_angular_velocity_rad_s: 12.7776, max_angular_acceleration_rad_s2: 30.6012 });
});

test("removing a visible route cancels its queued work and discards its delayed result", async () => {
  const first = deferred<PlanResult>();
  vi.mocked(planner.planRouted).mockReturnValueOnce(first.promise);
  const route = path();
  const second = { ...route, id: "second", maxV: 2 };
  const { result, rerender } = renderHook(({ previews }) => useHomePreviewPlans(previews), {
    wrapper, initialProps: { previews: new Map<string, HomePreview>([["card", { routes: [{ path: route }, { path: second }] }]]) },
  });
  await waitFor(() => expect(planner.planRouted).toHaveBeenCalledOnce());
  rerender({ previews: new Map([["card", { routes: [] }]]) });
  expect(result.current.get("card")).toEqual([]);
  await act(async () => first.resolve(plan()));
  expect(result.current.get("card")).toEqual([]);
  expect(planner.planRouted).toHaveBeenCalledOnce();
});

test("a card's routes keep their identity while another card's plan arrives", async () => {
  const routes = Array.from({ length: 3 }, (_, index) => ({
    ...path(), id: `path-${index}`,
    waypoints: [{ x: 1, y: 1, heading: "any" as const }, { x: 2 + index, y: 3, heading: "any" as const }],
  }));
  const pending = routes.map(() => deferred<PlanResult>());
  let call = 0;
  planner.planRouted = vi.fn(() => pending[call++].promise);
  const previews = new Map<string, HomePreview>(routes.map((route, index) =>
    [`card-${index}`, { routes: [{ path: route }] }]));
  const { result } = renderHook(({ input }) => useHomePreviewPlans(input), { wrapper, initialProps: { input: previews } });
  const untouched = result.current.get("card-2");
  await act(async () => { pending[0].resolve(plan()); });
  await waitFor(() => expect(result.current.get("card-0")![0].samples).not.toBeNull());
  // the card still waiting keeps the array its thumbnail already drew.
  expect(result.current.get("card-2")).toBe(untouched);
  await act(async () => { pending[1].resolve(plan()); });
  await waitFor(() => expect(result.current.get("card-1")![0].samples).not.toBeNull());
  expect(result.current.get("card-2")).toBe(untouched);
  pending[2].resolve(plan());
});
