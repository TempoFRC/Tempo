import { describe, it, expect, beforeEach } from "vitest";
import { useEditorStore } from "./pathEditorStore";

// A rotation target names the waypoint its leg ends at, so any edit that
// renumbers waypoints has to carry its targets along. Without that, inserting
// a waypoint near the start leaves every later target pointing at the
// neighbouring leg: the robot turns in the wrong place, and the UI says
// nothing.
function fourWaypointPath() {
  const s = useEditorStore.getState();
  s.addWaypoint(0, 0);
  s.addWaypoint(1, 0);
  s.addWaypoint(2, 0);
  s.addWaypoint(3, 0);
}

const segments = () => useEditorStore.getState().rotTargets.map((r) => r.segment);

describe("rotation targets follow their leg", () => {
  beforeEach(() => {
    useEditorStore.setState(useEditorStore.getInitialState(), true);
  });

  it("shifts targets past an inserted waypoint", () => {
    fourWaypointPath();
    useEditorStore.getState().addRotTarget(3, 0.5, Math.PI / 2);
    useEditorStore.getState().insertWaypoint(0, 0.5, 0);
    expect(segments()).toEqual([4]);
  });

  it("leaves targets before the insert alone", () => {
    fourWaypointPath();
    useEditorStore.getState().addRotTarget(1, 0.5, Math.PI / 2);
    useEditorStore.getState().insertWaypoint(2, 2.5, 0);
    expect(segments()).toEqual([1]);
  });

  it("keeps a target on the split leg's first half", () => {
    fourWaypointPath();
    useEditorStore.getState().addRotTarget(2, 0.5, Math.PI / 2);
    useEditorStore.getState().insertWaypoint(1, 1.5, 0);
    expect(segments()).toEqual([2]);
  });

  it("renumbers targets after a deleted waypoint", () => {
    fourWaypointPath();
    useEditorStore.getState().addRotTarget(3, 0.5, Math.PI / 2);
    useEditorStore.getState().select(1);
    useEditorStore.getState().deleteSelection();
    expect(segments()).toEqual([2]);
  });

  it("drops a target whose leg was deleted", () => {
    fourWaypointPath();
    useEditorStore.getState().addRotTarget(2, 0.5, Math.PI / 2);
    useEditorStore.getState().select(2);
    useEditorStore.getState().deleteSelection();
    expect(segments()).toEqual([]);
  });

  it("swaps targets with their waypoints on reorder", () => {
    fourWaypointPath();
    useEditorStore.getState().addRotTarget(2, 0.5, Math.PI / 2);
    useEditorStore.getState().reorderWaypoint(2, 1);
    expect(segments()).toEqual([3]);
  });
});
