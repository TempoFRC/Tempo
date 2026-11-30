import { quantizeDocument } from "../../units/documentPrecision";
import { beforeEach, expect, test } from "vitest";
import { useEditorStore } from "./pathEditorStore";
import { useProjectStore, type PathProject } from "../../workspace/projectStore";
import { usePoseStore } from "../poses/poseStore";
import { usePackStore } from "../packs/packStore";

const path: PathProject = {
  id: "route", name: "Route", createdAt: 0, updatedAt: 0, origin: "red",
  fieldLen: 16, fieldWid: 8, maxV: 4, maxA: 3, maxC: 8,
  waypoints: [
    { id: "start", x: 12, y: 2, heading: { fixedRad: 0.5 }, poseId: "shared" },
    { id: "end", x: 10, y: 3, heading: "any", timeout: 2,
      extension: { frontM: 0.1, backM: 0, leftM: 0.2, rightM: 0 },
      events: [{ id: "event", name: "Shoot", phase: "during", fraction: 0.4 }] },
  ],
  rotTargets: [{ id: "aim", kind: "angle", segment: 1, at: 0.6, rad: 45 * (Math.PI / 180) }],
  constraintZones: [{ id: "slow", name: "Slow", startT: 0.2, endT: 0.8, maxVel: 2 }],
  avoidZones: [{ kind: "circle", cx: 8, cy: 2, r: 0.5 }],
};

beforeEach(() => {
  localStorage.clear();
  useEditorStore.setState(useEditorStore.getInitialState(), true);
  usePackStore.setState(usePackStore.getInitialState(), true);
  useProjectStore.setState({ paths: { route: structuredClone(path), other: { ...structuredClone(path), id: "other" } }, autos: {}, hydrated: true });
  usePoseStore.setState({ poses: { shared: { id: "shared", name: "Shared", kind: "waypoint", x: 12, y: 2, headingRad: 0.5, createdAt: 0, updatedAt: 0 } }, hydrated: true });
  useEditorStore.getState().loadProject(useProjectStore.getState().paths.route);
});

test("mirror is one undoable edit and clears the old preview without changing alliance or limits", () => {
  const store = () => useEditorStore.getState();
  store().select(1);
  const original = store().currentProject()!;
  useEditorStore.setState({ playing: true, cursorT: 1, planStamp: "old",
    plan: { samples: new Float64Array(10), stride: 5, count: 2, duration: 1 } });
  store().mirrorPath();
  expect(store().past).toHaveLength(1);
  expect(store().waypoints[0]).toMatchObject({ x: 12, y: 6, heading: { fixedRad: -0.5 } });
  expect(store().waypoints[1]).toMatchObject({ x: 10, y: 5, extension: path.waypoints[1].extension, events: path.waypoints[1].events, timeout: 2 });
  expect(store().rotTargets[0]).toMatchObject(quantizeDocument({ segment: 1, at: 0.6, rad: -45 * (Math.PI / 180) }));
  expect(store().constraintZones).toEqual(path.constraintZones);
  expect(store().avoidZones).toEqual([{ kind: "circle", cx: 8, cy: 6, r: 0.5 }]);
  expect(store()).toMatchObject({ selected: 1, playing: false, cursorT: 0, plan: null, planStamp: null, dirty: true, maxV: 4, maxA: 3, maxC: 8 });
  expect(store().currentProject()?.origin).toBe("red");
  const mirrored = store().currentProject();
  store().undo();
  expect(store().currentProject()).toEqual(original);
  store().redo();
  expect(store().currentProject()).toEqual(mirrored);
});

test("mirror detaches shared waypoints, leaves other paths untouched and persists through reload", () => {
  const other = structuredClone(useProjectStore.getState().paths.other);
  const poses = structuredClone(usePoseStore.getState().poses);
  useEditorStore.getState().mirrorPath();
  expect(useEditorStore.getState().waypoints[0].poseId).toBeFalsy();
  useEditorStore.getState().saveProject();
  expect(useProjectStore.getState().paths.route.waypoints[0].y).toBe(6);
  expect(useProjectStore.getState().paths.other).toEqual(other);
  expect(usePoseStore.getState().poses).toEqual(poses);
  useEditorStore.getState().loadProject(useProjectStore.getState().paths.route);
  expect(useEditorStore.getState().waypoints[0]).toMatchObject({ x: 12, y: 6 });
  expect(useEditorStore.getState().waypoints[0].poseId).toBeFalsy();
});

test("mirroring twice restores geometry and gives each action its own undo step", () => {
  const original = useEditorStore.getState().waypoints;
  useEditorStore.getState().mirrorPath();
  const mirrored = useEditorStore.getState().waypoints;
  useEditorStore.getState().mirrorPath();
  expect(useEditorStore.getState().past).toHaveLength(2);
  useEditorStore.getState().waypoints.forEach((point, index) => {
    expect(point.x).toBe(original[index].x);
    expect(point.y).toBeCloseTo(original[index].y);
    expect(point.heading).toEqual(original[index].heading);
  });
  useEditorStore.getState().undo();
  expect(useEditorStore.getState().waypoints).toEqual(mirrored);
  useEditorStore.getState().undo();
  expect(useEditorStore.getState().waypoints).toEqual(original);
});

test("unresolved crossings fail atomically without creating history or losing the existing preview", () => {
  useEditorStore.getState().updateWaypoint(1, { crossings: [{ terrainId: "missing", allowanceM: 0.5 }] });
  const before = useEditorStore.getState();
  expect(() => before.mirrorPath()).toThrow();
  expect(useEditorStore.getState()).toBe(before);
});

test.each(["codeBlocked", "_gesture"] as const)("mirror does not modify a document while %s", (flag) => {
  useEditorStore.setState({ [flag]: true });
  const before = useEditorStore.getState();
  before.mirrorPath();
  expect(useEditorStore.getState()).toBe(before);
});

test("one waypoint mirrors independently and detaches only its own saved pose", () => {
  const store = () => useEditorStore.getState();
  store().updateWaypoint(1, { poseId: "shared", crossings: [{ terrainId: "unavailable", allowanceM: 1 }] });
  store().select(0);
  const before = store().currentProject()!;
  const past = store().past.length;
  const poses = structuredClone(usePoseStore.getState().poses);
  const other = structuredClone(useProjectStore.getState().paths.other);
  store().mirrorWaypoints([0]);
  expect(store().past).toHaveLength(past + 1);
  expect(store().waypoints[0]).toMatchObject({ x: 12, y: 6, heading: { fixedRad: -0.5 }, poseId: null });
  expect(store().waypoints[1]).toEqual(before.waypoints[1]);
  expect(store().rotTargets).toEqual(before.rotTargets);
  expect(store().avoidZones).toEqual(before.avoidZones);
  expect(store().constraintZones).toEqual(before.constraintZones);
  expect(usePoseStore.getState().poses).toEqual(poses);
  expect(useProjectStore.getState().paths.other).toEqual(other);
  const mirrored = store().currentProject();
  store().undo();
  expect(store().currentProject()).toEqual(before);
  store().redo();
  expect(store().currentProject()).toEqual(mirrored);
  store().saveProject();
  store().loadProject(useProjectStore.getState().paths.route);
  expect(store().waypoints[0]).toMatchObject({ y: 6, poseId: null });
  expect(store().waypoints[1]).toEqual(before.waypoints[1]);
});

test("multi-waypoint mirroring is atomic and preserves selected indices", () => {
  const store = () => useEditorStore.getState();
  store().select(0);
  store().toggleMulti(1);
  const before = store().waypoints;
  store().mirrorWaypoints([0, 1, 0]);
  expect(store().past).toHaveLength(1);
  expect(store().waypoints.map((point) => point.y)).toEqual([6, 5]);
  expect(store()).toMatchObject({ selected: 0, multi: [1], plan: null, playing: false });
  store().undo();
  expect(store().waypoints).toEqual(before);
});

test("invalid waypoint selections do not add history or clear playback", () => {
  useEditorStore.setState({ playing: true, cursorT: 1 });
  const before = useEditorStore.getState();
  before.mirrorWaypoints([-1, 2, 0.5, NaN]);
  expect(useEditorStore.getState()).toBe(before);
  before.mirrorWaypoints([]);
  expect(useEditorStore.getState()).toBe(before);
});

test.each(["codeBlocked", "_gesture"] as const)("individual mirroring leaves a document unchanged while %s", (flag) => {
  useEditorStore.setState({ [flag]: true });
  const before = useEditorStore.getState();
  before.mirrorWaypoints([0]);
  expect(useEditorStore.getState()).toBe(before);
});
