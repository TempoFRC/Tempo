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

  it("keeps a target at the new waypoint on the split leg's first half", () => {
    fourWaypointPath();
    useEditorStore.getState().addRotTarget(2, 0.5, Math.PI / 2);
    useEditorStore.getState().insertWaypoint(1, 1.5, 0);
    expect(segments()).toEqual([2]);
    expect(useEditorStore.getState().rotTargets[0].at).toBe(1);
  });

  // where a marker sits on the field: x along a path on the x axis.
  const placeOf = (id: string) => {
    const s = useEditorStore.getState();
    const r = s.rotTargets.find((target) => target.id === id)!;
    const from = s.waypoints[r.segment - 1], to = s.waypoints[r.segment];
    const at = (fraction: number) => from.x + fraction * (to.x - from.x);
    return r.kind === "aim" ? [r.segment, at(r.at), at(r.until)] : [r.segment, at(r.at)];
  };

  it("keeps every marker on the split leg where it was on the field", () => {
    const s = useEditorStore.getState();
    s.addWaypoint(2, 2);
    s.addWaypoint(12, 2);
    s.addRotTarget(1, 0.8, Math.PI / 2);
    const target = useEditorStore.getState().selectedRot!;
    s.addLockMarker(1, 0.2, "lock");
    const lock = useEditorStore.getState().selectedRot!;
    s.addRotTarget(1, 0.6, 0);
    const aim = useEditorStore.getState().selectedRot!;
    s.setRotTargetKind(aim, "aim");
    s.updateRotTarget(aim, { at: 0.6, until: 0.9 });
    useEditorStore.getState().insertWaypoint(0, 7, 2);
    expect(placeOf(target)).toEqual([2, 10]);
    expect(placeOf(lock)).toEqual([1, 4]);
    expect(placeOf(aim)).toEqual([2, 8, 11]);
  });

  it("splits an aim window that spans the new waypoint into one on each half", () => {
    const s = useEditorStore.getState();
    s.addWaypoint(2, 2);
    s.addWaypoint(12, 2);
    s.addRotTarget(1, 0.2, 0);
    const aim = useEditorStore.getState().selectedRot!;
    s.setRotTargetKind(aim, "aim");
    s.updateRotTarget(aim, { until: 0.9, aimX: 8, aimY: 6, poseId: "hub" });
    useEditorStore.getState().insertWaypoint(0, 7, 2);
    const aims = useEditorStore.getState().rotTargets;
    expect(aims).toHaveLength(2);
    expect(placeOf(aim)).toEqual([1, 4, 7]);
    const rest = aims.find((target) => target.id !== aim)!;
    expect(placeOf(rest.id)).toEqual([2, 7, 11]);
    expect(rest).toMatchObject({ kind: "aim", aimX: 8, aimY: 6, poseId: "hub" });
  });

  it("keeps a Lock and the Key that releases it where they were, holding the same stretch", () => {
    const s = useEditorStore.getState();
    s.addWaypoint(2, 2);
    s.addWaypoint(12, 2);
    s.addLockMarker(1, 0.2, "lock");
    const lock = useEditorStore.getState().selectedRot!;
    s.addLockMarker(1, 0.9, "key");
    const key = useEditorStore.getState().selectedRot!;
    useEditorStore.getState().insertWaypoint(0, 7, 2);
    expect(placeOf(lock)).toEqual([1, 4]);
    expect(placeOf(key)).toEqual([2, 11]);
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
