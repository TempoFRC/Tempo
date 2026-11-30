import { beforeEach, expect, test } from "vitest";
import { authoredLegLimits, pathLegLimits } from "./pathLimits";
import { useEditorStore, currentEditorPlanStamp, type Waypoint } from "./pathEditorStore";
import { useProjectStore, type PathProject } from "../../workspace/projectStore";
import { buildWorkspace, parseWorkspace, serializeWorkspace } from "../../workspace/workspace";
import { buildRoutedPlanRequest } from "../../planner/buildRoutedPlanRequest";

const point = (x: number, options: Partial<Waypoint> = {}): Waypoint => ({
  x, y: 1, heading: "any", ...options,
});
const document = (waypoints: Waypoint[]): PathProject => ({
  id: "limits", name: "Limits", createdAt: 0, updatedAt: 0, fieldLen: 16, fieldWid: 8,
  maxV: 5, maxA: 8, maxC: 10, waypoints: waypoints.map((w, index) => index === 0 ? { ...w, heading: { fixedRad: 0 } } : w),
});

beforeEach(() => {
  useEditorStore.setState(useEditorStore.getInitialState(), true);
  useProjectStore.setState(useProjectStore.getInitialState(), true);
});

test("limits persist until an explicit change, without changing the preceding leg", () => {
  const path = document([point(0), point(1, { maxVel: 3, maxAccel: 4 }),
    point(2, { inheritLimits: true }), point(3, { maxVel: 2, maxCentripetal: 6 }), point(4, { inheritLimits: true })]);
  expect(pathLegLimits(path).map(({ maxV, maxA, maxC }) => [maxV, maxA, maxC]))
    .toEqual([[5, 8, 10], [3, 4, 10], [3, 4, 10], [2, 8, 6], [2, 8, 6]]);
  expect(buildRoutedPlanRequest(path).targets.map((target) => target.constraints?.max_velocity_mps))
    .toEqual([3, 3, 2, 2]);
});

test("legacy per-leg resets keep their path defaults", () => {
  const path = document([point(0), point(1, { maxVel: 2 }), point(2), point(3, { inheritLimits: true })]);
  expect(pathLegLimits(path).map((limits) => limits.maxV)).toEqual([5, 2, 5, 5]);
});

test("zone caps and end speed do not become inherited driving limits", () => {
  const path = { ...document([point(0), point(1, { maxVel: 3, endVel: 1 }),
    point(2, { inheritLimits: true }), point(3, { inheritLimits: true })]),
    constraintZones: [{ id: "slow", name: "Slow", startT: 0, endT: 1 / 3, maxVel: 1, maxAccel: 2 }] };
  expect(pathLegLimits(path).map(({ maxV, maxA, endVel }) => [maxV, maxA, endVel]))
    .toEqual([[5, 8, 0], [1, 2, 1], [3, 8, 0], [3, 8, 0]]);
  expect(authoredLegLimits(path)[2]).toMatchObject({ maxV: 3, maxA: 8, sourceIndex: 1 });
});

test("inherited presets preserve their hardware source and ignore start waypoint limits", () => {
  const path = document([point(0, { maxVel: 1 }), point(1, { inheritLimits: true }),
    point(2, { preset: "HALF" }), point(3, { inheritLimits: true })]);
  const limits = authoredLegLimits(path, { maxV: 5, maxA: 10, maxC: 10 });
  expect(limits[1]).toMatchObject({ maxV: 5, maxA: 8, sourceIndex: 0 });
  expect(limits[3]).toEqual(limits[2]);
  expect(limits[3]).toMatchObject({ maxV: 2.5, maxA: 5, maxC: 5, preset: "HALF", sourceIndex: 2 });
});

test("new and inserted waypoints inherit; undo and plan stamps retain the setting", () => {
  const store = useEditorStore.getState();
  store.addWaypoint(0, 1);
  store.addWaypoint(1, 1);
  store.updateWaypoint(1, { maxVel: 2 });
  store.addWaypoint(3, 1);
  store.insertWaypoint(1, 2, 1);
  expect(useEditorStore.getState().waypoints.map((w) => w.inheritLimits)).toEqual([true, false, true, true]);
  const inheritedStamp = currentEditorPlanStamp();
  store.updateWaypoint(2, { inheritLimits: false });
  expect(currentEditorPlanStamp()).not.toBe(inheritedStamp);
  store.undo();
  expect(currentEditorPlanStamp()).toBe(inheritedStamp);
  expect(pathLegLimits(useEditorStore.getState()).map((limits) => limits.maxV)).toEqual([4.5, 2, 2, 2]);
});

test("workspace files retain leg inheritance and reject malformed flags", () => {
  const path = document([point(0), point(1, { maxVel: 2 }), point(2, { inheritLimits: true })]);
  useProjectStore.setState({ paths: { limits: path } });
  const restored = parseWorkspace(serializeWorkspace(0));
  expect(restored.ok).toBe(true);
  if (restored.ok) expect(restored.bundle.paths.limits).toEqual(path);
  for (const flag of ["true", 1, null]) {
    const invalid = { ...path, waypoints: path.waypoints.map((w, i) => i === 2 ? { ...w, inheritLimits: flag } : w) };
    expect(parseWorkspace(JSON.stringify({ ...buildWorkspace(0), paths: { limits: invalid } })).ok).toBe(false);
  }
});
