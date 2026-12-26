import { beforeEach, describe, expect, it } from "vitest";
import { useEditorStore } from "./pathEditorStore";
import { pathLegLimits } from "./pathLimits";
import { speedZoneLegs, writeSpeedLegs } from "./zoneEdits";
import { useProjectStore, type PathProject } from "../../workspace/projectStore";
import { usePoseStore } from "../poses/poseStore";

const state = () => useEditorStore.getState();
const path = (xs: number[]): PathProject => ({ id: "p", name: "P", createdAt: 0, updatedAt: 0, fieldLen: 16, fieldWid: 8, maxV: 4, maxA: 3, maxC: 8,
  waypoints: xs.map((x, i) => ({ id: `w${i}`, x, y: 2, heading: i === 0 ? { fixedRad: 0 } : "any" })) });

/** a 1 m/s speed zone over legs `first` to `last`, as the field's grips set it. */
function slowZone(first: number, last: number): string {
  state().addZone();
  const id = state().selectedZone!;
  state().updateZone(id, { maxVel: 1 });
  writeSpeedLegs(id, first, last);
  return id;
}
const legs = (id: string) => speedZoneLegs(state(), id);
const speeds = () => pathLegLimits(state()).map((limits) => limits.maxV);

beforeEach(() => {
  useEditorStore.setState(useEditorStore.getInitialState(), true);
  useProjectStore.setState(useProjectStore.getInitialState(), true);
  usePoseStore.setState(usePoseStore.getInitialState(), true);
  state().loadProject(path([2, 4, 6, 8]));
});

describe("a speed zone keeps its legs through waypoint edits", () => {
  it("stays on leg 2 when the last waypoint is dragged farther, and the code slows leg 2", () => {
    const id = slowZone(2, 2);
    expect(speeds()).toEqual([4, 4, 1, 4]);
    for (const x of [9, 11, 14]) state().moveWaypoint(3, x, 2);
    expect(legs(id)).toEqual([2, 2]);
    expect(speeds()).toEqual([4, 4, 1, 4]);
  });

  it("keeps a zone's ends at the same place along their legs", () => {
    const id = slowZone(2, 2);
    state().updateZone(id, { startT: 0.5, endT: 0.6 });
    state().moveWaypoint(3, 14, 2);
    // leg 2 runs from 2 m to 4 m of a 12 m path: half and 0.8 of the way along it.
    expect(state().constraintZones[0]).toMatchObject({ startT: 0.25, endT: 0.3 });
  });

  it("stays on its legs when waypoints are added, nudged, reordered or moved by a saved waypoint", () => {
    const id = slowZone(1, 2);
    state().addWaypoint(15, 2);
    expect(legs(id)).toEqual([1, 2]);
    state().select(0);
    state().nudgeSelection(-1.5, 0);
    expect(legs(id)).toEqual([1, 2]);
    state().reorderWaypoint(3, 1);
    expect(legs(id)).toEqual([1, 2]);
    const pose = usePoseStore.getState().newPose("Far", { x: 4, y: 2 });
    state().updateWaypoint(4, { poseId: pose.id });
    usePoseStore.getState().updatePose(pose.id, { x: 15.5, y: 6 });
    expect(state().waypoints[4]).toMatchObject({ x: 15.5, y: 6 });
    expect(legs(id)).toEqual([1, 2]);
  });

  it("covers both halves of a leg a waypoint splits, and the legs after it renumber", () => {
    const split = slowZone(2, 2);
    const after = slowZone(3, 3);
    state().insertWaypoint(1, 5, 3);
    expect(legs(split)).toEqual([2, 3]);
    expect(legs(after)).toEqual([4, 4]);
  });

  it("covers the merged leg when a waypoint inside it is removed, and moves off a removed end leg", () => {
    const merged = slowZone(2, 2);
    const last = slowZone(3, 3);
    state().deleteWaypoint(2);
    expect(legs(merged)).toEqual([2, 2]);
    expect(legs(last)).toEqual([2, 2]);
    state().undo();
    state().select(3);
    state().deleteSelection();
    expect(legs(merged)).toEqual([2, 2]);
    expect(legs(last)).toEqual([2, 2]);
  });

  it("goes back with the waypoint on undo", () => {
    const id = slowZone(2, 2);
    const before = state().constraintZones;
    state().moveWaypoint(3, 14, 2);
    state().undo();
    expect(state().constraintZones).toEqual(before);
    expect(legs(id)).toEqual([2, 2]);
  });
});

it("a saved path's speed zone keeps its legs when a saved waypoint it links to moves", () => {
  const pose = usePoseStore.getState().newPose("End", { x: 8, y: 2 });
  useProjectStore.getState().addPath({ ...path([2, 4, 6, 8]), id: "s",
    waypoints: path([2, 4, 6, 8]).waypoints.map((w, i) => i === 3 ? { ...w, poseId: pose.id } : w),
    constraintZones: [{ id: "z", name: "Slow", startT: 0.3334, endT: 0.6666, maxVel: 1 }] });
  usePoseStore.getState().updatePose(pose.id, { x: 14, y: 2 });
  const after = useProjectStore.getState().paths.s;
  expect(after.waypoints[3].x).toBe(14);
  expect(pathLegLimits(after).map((limits) => limits.maxV)).toEqual([4, 4, 1, 4]);
});
