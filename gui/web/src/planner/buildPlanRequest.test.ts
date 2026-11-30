import { buildPlanRequest } from "./buildPlanRequest";
import type { Waypoint } from "../features/paths/pathEditorStore";

const wps: Waypoint[] = [
  { x: 1, y: 2, heading: "any" },
  { x: 3, y: 4, heading: "any", curve: "straight" },
  { x: 5, y: 6, heading: "any" },
];

test("rejects zero acceleration before the basic preview request", () => {
  expect(() => buildPlanRequest({ waypoints: wps, maxV: 3, maxA: 0, maxC: 2 }))
    .toThrow(/acceleration.*greater than zero/i);
});

test("maps coords, samples, and constraints", () => {
  const r = buildPlanRequest({ waypoints: wps, maxV: 4.5, maxA: 3, maxC: 8.1 });
  expect(r.xs).toEqual([1, 3, 5]);
  expect(r.ys).toEqual([2, 4, 6]);
  expect(r.maxV).toBe(4.5);
  expect(r.samples).toBe(240);
});

test("modes are per-segment (n-1): straight -> 1, smooth -> 0", () => {
  const r = buildPlanRequest({ waypoints: wps, maxV: 1, maxA: 1, maxC: 1 });
  // segment 0 leads into wp1 (straight)->1; segment 1 leads into wp2 (smooth)->0
  expect(r.modes).toEqual([1, 0]);
});

test("with no bias, tx/ty are empty (wasm auto-tangent)", () => {
  const r = buildPlanRequest({ waypoints: wps, maxV: 1, maxA: 1, maxC: 1 });
  expect(r.tx).toEqual([]);
  expect(r.ty).toEqual([]);
});

test("a bias sets that waypoint's tangent, three reaches long, the start's too, and NaN leaves the others automatic", () => {
  const biased: Waypoint[] = [
    { x: 1, y: 2, heading: "any", bias: { dirRad: 0, reachM: 2 } },
    { x: 3, y: 4, heading: "any", bias: { dirRad: Math.PI / 6, reachM: 0.8 } },
    { x: 5, y: 6, heading: "any" },
  ];
  const r = buildPlanRequest({ waypoints: biased, maxV: 1, maxA: 1, maxC: 1 });
  // a cubic's control point sits a third of its end tangent in, so the tangent is three times the handle.
  expect(r.tx).toHaveLength(3);
  expect(r.tx[0]).toBe(6);
  expect(r.ty[0]).toBe(0);
  expect(r.tx[1]).toBeCloseTo(3 * 0.692820323027551, 12);
  expect(r.ty[1]).toBeCloseTo(3 * 0.4, 12);
  expect(r.tx[2]).toBeNaN();
  expect(r.ty[2]).toBeNaN();
});
