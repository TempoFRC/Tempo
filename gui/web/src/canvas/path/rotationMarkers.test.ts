import { describe, expect, it } from "vitest";
import { hitTestAimWindow, rotationMarkersForPlan, rotationTargetAtPoint, waypointSamples } from "./rotationMarkers";
import { makeTransform } from "../view/transform";
import type { PlanResult } from "../../planner/types";
import type { RotTarget, Waypoint } from "../../features/paths/pathEditorStore";

const plan: PlanResult = {
  samples: new Float64Array([
    0, 0, 0, 0, 0,
    1, 5, 0, 0, 0.5,
    2, 10, 0, 0, 1,
  ]),
  stride: 5,
  count: 3,
  duration: 2,
};

const waypoints: Waypoint[] = [
  { x: 0, y: 0, heading: { fixedRad: 0 } },
  { x: 10, y: 0, heading: "any" },
];

describe("rotationMarkersForPlan", () => {
  it("returns the same markers while the plan, waypoints and targets are the same objects", () => {
    const targets: RotTarget[] = [{ id: "r", kind: "angle", segment: 1, at: 0.25, rad: 90 * (Math.PI / 180) }];
    const markers = rotationMarkersForPlan(plan, waypoints, targets);
    expect(rotationMarkersForPlan(plan, waypoints, targets)).toBe(markers);
    expect(markers).toEqual([{ id: "r", kind: "angle", x: 2.5, y: 0, headingRad: Math.PI / 2 }]);
    const moved = rotationMarkersForPlan(plan, waypoints, [{ ...targets[0], at: 0.5 }]);
    expect(moved).not.toBe(markers);
    expect(moved[0]).toMatchObject({ x: 5 });
    expect(rotationMarkersForPlan(plan, [...waypoints], targets)).toEqual(markers);
    expect(rotationMarkersForPlan(plan, waypoints, [])).toEqual([]);
  });

  it("projects onto the routed leg, clamps endpoints, and rejects invalid legs", () => {
    expect(rotationTargetAtPoint(plan, waypoints, 1, 7.5, 3)).toBeCloseTo(0.75);
    expect(rotationTargetAtPoint(plan, waypoints, 1, -5, 3)).toBe(0);
    expect(rotationTargetAtPoint(plan, waypoints, 1, 15, 3)).toBe(1);
    expect(rotationTargetAtPoint(plan, waypoints, 0, 5, 0)).toBeNull();
    expect(rotationTargetAtPoint(plan, waypoints, 2, 5, 0)).toBeNull();
  });

  it("does not project onto a different leg at a repeated visit", () => {
    const repeated: PlanResult = { stride: 5, count: 6, duration: 5,
      samples: new Float64Array([[0, 0], [2, 0], [4, 0], [4, 3], [2, 3], [0, 3]].flatMap(([x, y], i) => [i, x, y, 0, 1])),
      waypointTimes: new Float64Array([0, 2, 5]) };
    const points = [{ x: 0, y: 0, heading: "any" }, { x: 4, y: 0, heading: "any" }, { x: 0, y: 3, heading: "any" }] as Waypoint[];
    const at = rotationTargetAtPoint(repeated, points, 1, 2, 3)!;
    expect(at).toBeCloseTo(0.5);
    expect(rotationMarkersForPlan(repeated, points, [{ id: "r", kind: "angle", segment: 1, at, rad: 0 }])[0]).toMatchObject({ x: 2, y: 0 });
  });

  it("excludes waypoint waits and interpolates nonuniform sample times", () => {
    const held = { ...plan, count: 5, duration: 6,
      samples: new Float64Array([0, 0, 0, 0, 0, 1, 1, 0, 0, 0, 3, 1, 0, 0, 0, 4, 2, 0, 0, 1, 6, 4, 0, 0, 0]),
      waypointTimes: new Float64Array([0, 1, 6]), waypointDepartures: new Float64Array([0, 3, 6]) };
    const points = [{ x: 0, y: 0, heading: "any" }, { x: 1, y: 0, heading: "any" }, { x: 4, y: 0, heading: "any" }] as Waypoint[];
    expect(rotationTargetAtPoint(held, points, 2, 1, 0)).toBe(0);
    expect(rotationTargetAtPoint(held, points, 2, 2.5, 2)).toBeCloseTo(0.5);
  });

  it("uses the nearest existing fraction to resolve an overlapping leg", () => {
    const overlap = { ...plan, count: 5, duration: 4,
      samples: new Float64Array([[0, 0], [5, 0], [0, 0], [5, 0], [10, 0]].flatMap(([x, y], i) => [i, x, y, 0, 1])) };
    expect(rotationTargetAtPoint(overlap, waypoints, 1, 2.5, 0, 0.6)).toBeCloseTo(0.625);
  });
  it("places fixed-angle markers at the authored segment fraction", () => {
    const markers = rotationMarkersForPlan(plan, waypoints, [{ id: "rt", kind: "angle", segment: 1, at: 0.5, rad: 90 * (Math.PI / 180) }]);
    expect(markers).toHaveLength(1);
    expect(markers[0].x).toBeCloseTo(5);
    expect(markers[0].y).toBeCloseTo(0);
    expect(markers[0].headingRad).toBeCloseTo(Math.PI / 2);
  });

  it("places an aim at its window's start, facing its point, with the window's end and the path between", () => {
    const target: RotTarget = { id: "face", segment: 1, at: 0.5, kind: "aim", until: 0.8, aimX: 5, aimY: 5 };
    const [marker] = rotationMarkersForPlan(plan, waypoints, [target]);
    expect(marker.headingRad).toBeCloseTo(Math.PI / 2);
    if (marker.kind !== "aim") throw new Error("an aim marker");
    expect(marker).toMatchObject({ x: 5, y: 0, end: { x: expect.closeTo(8), y: 0 }, aim: { x: 5, y: 5 } });
    expect(marker.path[0]).toEqual([5, 0]);
    expect(marker.path.at(-1)![0]).toBeCloseTo(8);
    expect(marker.path.every(([x]) => x >= 5 - 1e-9 && x <= 8 + 1e-9)).toBe(true);
  });

  it("hits an aim window's handles before its bar, and never a rotation target", () => {
    const t = makeTransform(800, 400, 16, 8, 16);
    const markers = rotationMarkersForPlan(plan, waypoints, [
      { id: "aim", kind: "aim", segment: 1, at: 0.2, until: 0.6, aimX: 5, aimY: 5 },
      { id: "turn", kind: "angle", segment: 1, at: 0.9, rad: 0 },
    ]);
    const at = (x: number, y: number) => { const [px, py] = t.fieldToPx(x, y); return hitTestAimWindow(markers, t, px, py, 10, 6); };
    expect(at(2, 0)).toEqual({ id: "aim", end: "start" });
    expect(at(6, 0)).toEqual({ id: "aim", end: "end" });
    expect(at(4, 0)).toEqual({ id: "aim", end: null });
    expect(at(4, 2)).toBeNull();
    expect(at(9, 0)).toBeNull();
    // the nearer handle wins when the window is short enough for both to reach.
    const short = rotationMarkersForPlan(plan, waypoints, [{ id: "aim", kind: "aim", segment: 1, at: 0.5, until: 0.51, aimX: 5, aimY: 5 }]);
    const [px, py] = t.fieldToPx(5.08, 0);
    expect(hitTestAimWindow(short, t, px, py, 10, 6)).toEqual({ id: "aim", end: "end" });
  });

  it("places a return-leg marker on the return side of a closed path", () => {
    const loop: PlanResult = {
      samples: new Float64Array([
        0, 1, 4, 0, 0,
        1, 4, 6, 0, 2,
        2, 8, 4, 0, 0,
        3, 4, 2, 0, 2,
        4, 1, 4, 0, 0,
      ]),
      stride: 5, count: 5, duration: 4,
    };
    const points: Waypoint[] = [
      { x: 1, y: 4, heading: "any" },
      { x: 8, y: 4, heading: "any" },
      { x: 1, y: 4, heading: "any" },
    ];
    expect(waypointSamples(loop, points)).toEqual([0, 2, 4]);
    const [marker] = rotationMarkersForPlan(loop, points, [{ id: "return", kind: "angle", segment: 2, at: 0.5, rad: 90 * (Math.PI / 180) }]);
    // halfway along the return leg's path: (8, 4) -> (4, 2) -> (1, 4).
    const u = (Math.hypot(4, 2) + Math.hypot(3, 2)) / 2 / Math.hypot(4, 2);
    expect(marker.x).toBeCloseTo(8 - 4 * u, 12);
    expect(marker.y).toBeCloseTo(4 - 2 * u, 12);
    expect(marker.headingRad).toBe(Math.PI / 2);
  });

  it("keeps separate visits to an interior waypoint in authored order", () => {
    const positions = [[1, 4], [4, 6], [8, 4], [4, 2], [1, 4], [4, 6], [8, 4], [11, 6], [14, 4]];
    const repeated: PlanResult = {
      samples: new Float64Array(positions.flatMap(([x, y], i) => [i, x, y, 0, 1])),
      stride: 5, count: positions.length, duration: positions.length - 1,
    };
    const points: Waypoint[] = [
      { x: 1, y: 4, heading: "any" },
      { x: 8, y: 4, heading: "any" },
      { x: 1, y: 4, heading: "any" },
      { x: 8, y: 4, heading: "any" },
      { x: 14, y: 4, heading: "any" },
    ];
    expect(waypointSamples(repeated, points)).toEqual([0, 2, 4, 6, 8]);
    const [marker] = rotationMarkersForPlan(repeated, points, [{ id: "last", kind: "angle", segment: 4, at: 0.5, rad: 0 }]);
    expect(marker.x).toBe(11);
    expect(marker.y).toBe(6);
  });

  it("uses native occurrence times when the path passes a target before its authored visit", () => {
    const positions = [[0, 0], [2, 0], [4, 0], [2, 2], [2, 0], [6, 0]];
    const marked: PlanResult = {
      samples: new Float64Array(positions.flatMap(([x, y], i) => [i, x, y, 0, 1])),
      stride: 5, count: positions.length, duration: 5,
      waypointTimes: new Float64Array([0, 4, 5]),
    };
    const points: Waypoint[] = [
      { x: 0, y: 0, heading: "any" },
      { x: 2, y: 0, heading: "any" },
      { x: 6, y: 0, heading: "any" },
    ];
    const [marker] = rotationMarkersForPlan(marked, points, [{ id: "visit", kind: "angle", segment: 1, at: 0.75, rad: 0 }]);
    // three quarters of the leg's 4 + 2 * sqrt(2) + 2 m path lands on the
    // stretch from (4, 0) to (2, 2), past the first pass through (2, 0).
    const u = (0.75 * (6 + 2 * Math.SQRT2) - 4) / (2 * Math.SQRT2);
    expect(marker.x).toBeCloseTo(4 - 2 * u, 12);
    expect(marker.y).toBeCloseTo(2 * u, 12);
  });

  it("interpolates within a leg after its starting waypoint's wait", () => {
    const held: PlanResult = {
      samples: new Float64Array([
        0, 0, 0, 0, 0,
        1, 1, 0, 0, 0,
        2, 1, 0, 0, 0,
        3, 2, 0, 0, 1,
        4, 3, 0, 0, 0,
      ]),
      stride: 5, count: 5, duration: 4,
      waypointTimes: new Float64Array([0, 1, 4]),
      waypointDepartures: new Float64Array([0, 2, 4]),
    };
    const points: Waypoint[] = [
      { x: 0, y: 0, heading: "any" },
      { x: 1, y: 0, heading: "any" },
      { x: 3, y: 0, heading: "any" },
    ];
    const [marker] = rotationMarkersForPlan(held, points, [{ id: "after-wait", kind: "angle", segment: 2, at: 0.5, rad: 0 }]);
    expect(marker.x).toBe(2);
    expect(marker.y).toBe(0);
  });
});
