import { beforeEach, expect, test } from "vitest";
import { useEditorStore } from "./pathEditorStore";

beforeEach(() => useEditorStore.setState(useEditorStore.getInitialState(), true));

test("undo restores the previous waypoint set; redo reapplies", () => {
  const s = () => useEditorStore.getState();
  s().addWaypoint(1, 1);
  s().addWaypoint(2, 2);
  expect(s().waypoints).toHaveLength(2);

  s().undo();
  expect(s().waypoints).toHaveLength(1);
  s().undo();
  expect(s().waypoints).toHaveLength(0);

  s().redo();
  expect(s().waypoints).toHaveLength(1);
  s().redo();
  expect(s().waypoints).toHaveLength(2);
});

test("a rapid drag (same-index moves) collapses into ONE undo step", () => {
  const s = () => useEditorStore.getState();
  s().addWaypoint(0, 0);            // history: [ [] ]
  s().moveWaypoint(0, 1, 1);        // first move records pre-move snapshot
  s().moveWaypoint(0, 2, 2);        // coalesced (same key, <500ms)
  s().moveWaypoint(0, 3, 3);        // coalesced
  expect(s().waypoints[0]).toMatchObject({ x: 3, y: 3 });

  s().undo();                       // undoes the whole drag at once -> back to (0,0)
  expect(s().waypoints[0]).toMatchObject({ x: 0, y: 0 });
});

test("undo and redo do nothing while the code is blocked", () => {
  const s = () => useEditorStore.getState();
  s().addWaypoint(1, 1);
  s().addWaypoint(2, 2);
  s().undo();
  const held = s().waypoints;
  s().setCodeBlocked(true);
  s().undo();
  s().redo();
  expect(s().waypoints).toBe(held);
  expect([s().past.length, s().future.length]).toEqual([1, 1]);
  s().setCodeBlocked(false);
  s().redo();
  expect(s().waypoints).toHaveLength(2);
  s().undo();
  s().undo();
  expect(s().waypoints).toHaveLength(0);
});

test("undo/redo are no-ops at the ends of the stack", () => {
  const s = () => useEditorStore.getState();
  s().redo();
  expect(s().waypoints).toHaveLength(0);
  s().addWaypoint(1, 1);
  s().undo();
  s().undo(); // already empty
  expect(s().waypoints).toHaveLength(0);
});

test.each(["maxV", "maxA", "maxC", "endVel"] as const)("undo and redo restore the path's %s limit", (limit) => {
  const s = () => useEditorStore.getState();
  s().addWaypoint(1, 1);
  s().select(0);
  const previous = s()[limit];
  s().setConstraints({ [limit]: 1.25 });
  s().undo();
  expect(s()[limit]).toBe(previous);
  expect(s().selected).toBe(0);
  expect(s().waypoints[0]).toMatchObject({ x: 1, y: 1 });
  s().redo();
  expect(s()[limit]).toBe(1.25);
  s().moveWaypoint(0, 2, 2);
  s().undo();
  expect(s()[limit]).toBe(1.25);
  expect(s().waypoints[0]).toMatchObject({ x: 1, y: 1 });
});

test("loadProject clears history", () => {
  const s = () => useEditorStore.getState();
  s().addWaypoint(1, 1);
  expect(s().past.length).toBeGreaterThan(0);
  s().loadProject({ id: "p", name: "P", createdAt: 0, updatedAt: 0, waypoints: [], rotTargets: [], fieldLen: 16, fieldWid: 8, maxV: 4, maxA: 3, maxC: 8, thumb: null });
  expect(s().past).toHaveLength(0);
  expect(s().future).toHaveLength(0);
});
