import { afterEach, beforeEach, expect, it, vi } from "vitest";
import { usePoseStore } from "./poseStore";
import { usePoseEditorStore } from "./poseEditorStore";
import { beginPoseGesture, cancelPoseGesture, endPoseGesture, movePoseLive, redoPose, trackPoseHistory, undoPose, usePoseHistoryStore } from "./poseHistory";
import { useProjectStore, type PathProject } from "../../workspace/projectStore";
import { useEditorStore } from "../paths/pathEditorStore";

let stop = () => {};
const past = () => usePoseHistoryStore.getState().past;
const store = () => usePoseStore.getState();

beforeEach(() => {
  vi.useFakeTimers();
  localStorage.clear();
  usePoseStore.setState({ poses: {}, hydrated: true });
  usePoseEditorStore.setState({ selectedId: null, hoverId: null });
  useProjectStore.setState({ paths: {}, autos: {}, hydrated: true });
  useEditorStore.setState(useEditorStore.getInitialState(), true);
  stop = trackPoseHistory();
});
afterEach(() => { stop(); vi.useRealTimers(); });

it("records each edit as a step, a quick run on one entry as one", () => {
  const pose = store().newPose("Depot", { x: 1, y: 1 });
  expect(past()).toHaveLength(1);
  store().updatePose(pose.id, { x: 2 });
  store().updatePose(pose.id, { x: 3 });
  expect(past()).toHaveLength(2);
  vi.advanceTimersByTime(1000);
  store().updatePose(pose.id, { x: 4 });
  expect(past()).toHaveLength(3);
  undoPose();
  expect(store().poses[pose.id].x).toBe(3);
  undoPose();
  expect(store().poses[pose.id].x).toBe(1);
  undoPose();
  expect(store().poses[pose.id]).toBeUndefined();
  redoPose(); redoPose(); redoPose();
  expect(store().poses[pose.id].x).toBe(4);
});

const linkedPath = (poseId: string): PathProject => ({ id: "a", name: "A", createdAt: 0, updatedAt: 0, fieldLen: 16, fieldWid: 8, maxV: 3, maxA: 2, maxC: 2,
  waypoints: [{ x: 1, y: 1, heading: "any", poseId }, { x: 5, y: 1, heading: "any",
    crossings: [{ terrainId: "bump", allowanceM: 0, target: { xM: 1, yM: 1, poseId, usePoseHeading: true } }] }] } as PathProject);

it("makes a drag one step, saved once, drops an empty one and puts a cancelled one back with its linked paths", () => {
  const pose = store().newPose("Shot", { x: 1, y: 1 });
  useProjectStore.setState({ paths: { a: linkedPath(pose.id) } });
  const before = past().length;
  beginPoseGesture(pose.id); endPoseGesture();
  expect(past()).toHaveLength(before);

  beginPoseGesture(pose.id);
  for (const x of [2, 3, 4]) { movePoseLive({ x }); vi.advanceTimersByTime(2000); }
  expect(useProjectStore.getState().paths.a.waypoints[0].x).toBe(4);
  cancelPoseGesture();
  expect(store().poses[pose.id].x).toBe(1);
  expect(useProjectStore.getState().paths.a.waypoints[0].x).toBe(1);
  expect(past()).toHaveLength(before);

  const writes = vi.spyOn(Storage.prototype, "setItem");
  const record = vi.spyOn(useEditorStore.getState(), "recordPoseChange");
  beginPoseGesture(pose.id);
  for (const x of [2, 3, 4]) { movePoseLive({ x }); vi.advanceTimersByTime(2000); }
  // the drag lives in memory: nothing is written and the path editor records nothing yet.
  expect(writes).not.toHaveBeenCalled();
  expect(record).not.toHaveBeenCalled();
  endPoseGesture();
  expect(writes.mock.calls.filter(([key]) => key === "tempo.poses.v1")).toHaveLength(1);
  expect(record).toHaveBeenCalledOnce();
  expect(JSON.parse(localStorage.getItem("tempo.poses.v1")!)[pose.id].x).toBe(4);
  expect(past()).toHaveLength(before + 1);
  undoPose();
  expect(useProjectStore.getState().paths.a.waypoints[0].x).toBe(1);
});

it("links the paths again when a delete is undone, and detaches them again on redo", () => {
  const pose = store().newPose("Shot", { x: 1, y: 1, headingRad: 0.5 });
  useProjectStore.setState({ paths: { a: linkedPath(pose.id) } });
  useEditorStore.setState({ waypoints: linkedPath(pose.id).waypoints });
  store().deletePose(pose.id);
  const unlinked = (waypoints: PathProject["waypoints"]) => [waypoints[0].poseId ?? null, waypoints[1].crossings![0].target!.poseId ?? null];
  expect(unlinked(useProjectStore.getState().paths.a.waypoints)).toEqual([null, null]);
  expect(unlinked(useEditorStore.getState().waypoints)).toEqual([null, null]);
  undoPose();
  expect(unlinked(useProjectStore.getState().paths.a.waypoints)).toEqual([pose.id, pose.id]);
  expect(useProjectStore.getState().paths.a.waypoints[1].crossings![0].target!.usePoseHeading).toBe(true);
  expect(unlinked(useEditorStore.getState().waypoints)).toEqual([pose.id, pose.id]);
  redoPose();
  expect(store().poses[pose.id]).toBeUndefined();
  expect(unlinked(useProjectStore.getState().paths.a.waypoints)).toEqual([null, null]);
  undoPose();
  expect(unlinked(useProjectStore.getState().paths.a.waypoints)).toEqual([pose.id, pose.id]);
});

it("records a step in the path editor's history before undo moves its linked path", () => {
  const pose = store().newPose("Shot", { x: 1, y: 1 });
  useEditorStore.setState({ waypoints: linkedPath(pose.id).waypoints });
  vi.advanceTimersByTime(2000);
  store().updatePose(pose.id, { x: 3 });
  const record = vi.spyOn(useEditorStore.getState(), "recordPoseChange");
  undoPose();
  expect(record).toHaveBeenCalledWith(pose.id);
  expect(useEditorStore.getState().waypoints[0].x).toBe(1);
});

it("records no step for a replacement that is not an edit, and then undo clears the history instead of restoring", () => {
  const pose = store().newPose("Depot", { x: 1, y: 1 });
  usePoseStore.setState({ poses: { other: { id: "other", name: "Imported", kind: "waypoint", x: 9, y: 9, headingRad: 0, createdAt: 0, updatedAt: 0 } } });
  expect(past()).toHaveLength(1);
  undoPose();
  expect(Object.keys(store().poses)).toEqual(["other"]);
  expect(store().poses[pose.id]).toBeUndefined();
  expect(past()).toHaveLength(0);
});

it("holds undo while a gesture is open, and clears the selection of an entry undo removes", () => {
  const pose = store().newPose("Depot");
  usePoseEditorStore.getState().select(pose.id);
  beginPoseGesture(pose.id);
  undoPose();
  expect(store().poses[pose.id]).toBeDefined();
  endPoseGesture();
  undoPose();
  expect(store().poses[pose.id]).toBeUndefined();
  expect(usePoseEditorStore.getState().selectedId).toBeNull();
});

it("forgets the history and stops recording when tracking stops", () => {
  store().newPose("Depot");
  stop();
  expect(past()).toHaveLength(0);
  store().newPose("Tower");
  expect(past()).toHaveLength(0);
  stop = trackPoseHistory();
});
