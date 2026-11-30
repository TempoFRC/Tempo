import { makeTransform } from "../view/transform";
import { pointRadiusPx, hitRadiusPx, ringRadiusPx } from "./canvasMetrics";

const T = makeTransform(1600, 800, 16, 8, 16);

test("the hit radius is never smaller than the drawn radius", () => {
  // every drawn point must fit inside its clickable area.
  for (const kind of ["waypoint", "rotMarker", "commandMarker", "segment"] as const) {
    expect(hitRadiusPx(kind, T)).toBeGreaterThanOrEqual(pointRadiusPx(kind, T));
  }
});

test("radii scale with the canvas, so handles keep their field-relative size", () => {
  const small = makeTransform(400, 200, 16, 8, 8);
  const large = makeTransform(3200, 1600, 16, 8, 32);
  expect(pointRadiusPx("waypoint", large)).toBeGreaterThan(pointRadiusPx("waypoint", small));
});

test("radii stay inside usable pixel bounds at absurd canvas sizes", () => {
  const tiny = makeTransform(60, 30, 16, 8, 1);
  const huge = makeTransform(20000, 10000, 16, 8, 16);
  expect(pointRadiusPx("waypoint", tiny)).toBeGreaterThanOrEqual(7);
  expect(pointRadiusPx("waypoint", huge)).toBeLessThanOrEqual(16);
});

test("dpr widens the clamp window rather than double-scaling the radius", () => {
  // the transform is built from DPR-scaled canvas dimensions, so t.scale is
  // already device px per metre; dpr only converts the CSS-px clamp bounds.
  // unclamped, the radius is the same at any dpr...
  expect(pointRadiusPx("waypoint", T, 2)).toBeCloseTo(pointRadiusPx("waypoint", T, 1), 5);
  // ...but a tiny canvas hits the floor, which does scale with dpr.
  const tiny = makeTransform(60, 30, 16, 8, 1);
  expect(pointRadiusPx("waypoint", tiny, 2)).toBeCloseTo(pointRadiusPx("waypoint", tiny, 1) * 2, 5);
});

test("a coarse pointer gets a forgiving target without changing the drawing", () => {
  expect(hitRadiusPx("waypoint", T, 1, true)).toBeGreaterThan(hitRadiusPx("waypoint", T, 1, false));
  expect(pointRadiusPx("waypoint", T, 1)).toBe(pointRadiusPx("waypoint", T, 1));
});

test("the selection ring sits outside the dot", () => {
  expect(ringRadiusPx("waypoint", T)).toBeGreaterThan(pointRadiusPx("waypoint", T));
});
