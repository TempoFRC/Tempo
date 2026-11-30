import { makeTransform } from "../view/transform";
import { hitTestWaypoint, hitTestSegment, hitTestRotMarker } from "./hitTest";
import { resolvePointerDown, type Hits } from "./interaction";
import type { Waypoint } from "../../features/paths/pathEditorStore";

const T = makeTransform(800, 400, 16, 8, 16);
const WPS: Waypoint[] = [
  { x: 2, y: 2, heading: "any" },
  { x: 8, y: 6, heading: "any" },
];

const T2 = makeTransform(800, 400, 16, 8, 16);
const LINE: Waypoint[] = [
  { x: 2, y: 4, heading: "any" }, { x: 8, y: 4, heading: "any" }, { x: 14, y: 4, heading: "any" },
];

test("hitTestWaypoint returns the index within radius, null outside", () => {
  const [px, py] = T.fieldToPx(8, 6);
  expect(hitTestWaypoint(WPS, T, px, py, 10)).toBe(1);
  expect(hitTestWaypoint(WPS, T, px + 100, py, 10)).toBeNull();
});

test("hitTestWaypoint picks the nearest when two are within radius", () => {
  const [px, py] = T.fieldToPx(2, 2);
  // nudge a few px toward wp0; wp0 wins
  expect(hitTestWaypoint(WPS, T, px + 2, py, 1000)).toBe(0);
});

test("hitTestSegment returns the bracketing segment index for a click on the chord", () => {
  const [px, py] = T2.fieldToPx(5, 4); // midway between wp0 and wp1
  expect(hitTestSegment(LINE, T2, px, py, 10)).toBe(0);
  const [qx, qy] = T2.fieldToPx(11, 4); // between wp1 and wp2
  expect(hitTestSegment(LINE, T2, qx, qy, 10)).toBe(1);
  expect(hitTestSegment(LINE, T2, px, py - 200, 10)).toBeNull(); // far off the line
});

test("hitTestRotMarker returns the nearest marker id within radius", () => {
  const markers = [{ id: "a", x: 4, y: 4 }, { id: "b", x: 12, y: 4 }];
  const [px, py] = T2.fieldToPx(12, 4);
  expect(hitTestRotMarker(markers, T2, px, py, 8)).toBe("b");
  expect(hitTestRotMarker(markers, T2, px, py + 60, 8)).toBeNull();
});

test("resolvePointerDown: direct-manip prioritizes waypoint, then rot, then segment-insert, else add", () => {
  // Clicking empty field space adds a waypoint; clicking a segment inserts one.
  expect(resolvePointerDown({ waypoint: 2, rot: "r", segment: 1 } as Hits)).toEqual({ kind: "select", index: 2 });
  expect(resolvePointerDown({ waypoint: null, rot: "r", segment: 1 } as Hits)).toEqual({ kind: "select-rot", id: "r" });
  expect(resolvePointerDown({ waypoint: null, rot: null, segment: 1 } as Hits)).toEqual({ kind: "insert", afterIndex: 1 });
  expect(resolvePointerDown({ waypoint: null, rot: null, segment: null } as Hits)).toEqual({ kind: "add" });
});
