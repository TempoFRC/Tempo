import { snapPoint, pointInShape, shapeAnchorPoints, shapeBounds } from "./geometry";

test("shape bounds include circle radii and every polygon vertex in field coordinates", () => {
  expect(shapeBounds({ kind: "rect", minM: [4, 1], maxM: [5, 3] })).toEqual({ min: [4, 1], max: [5, 3] });
  expect(shapeBounds({ kind: "circle", centerM: [-2, 3], radiusM: 0.5 })).toEqual({ min: [-2.5, 2.5], max: [-1.5, 3.5] });
  expect(shapeBounds({ kind: "poly", verticesM: [[1, 2], [3, 4], [2, 5], [-1, 3]] })).toEqual({ min: [-1, 2], max: [3, 5] });
});

test("unavailable or nonfinite geometry has no dimension readout", () => {
  expect(shapeBounds({ kind: "poly", verticesM: [] })).toBeNull();
  expect(shapeBounds({ kind: "poly", verticesM: [[NaN, 2]] })).toBeNull();
  expect(shapeBounds({ kind: "circle", centerM: [0, 1], radiusM: Infinity })).toBeNull();
});

test("snapPoint snaps to the grid then to a nearer anchor point", () => {
  expect(snapPoint(1.04, 2.03, { gridM: 0.5, tolM: 0.1 })).toEqual([1.0, 2.0]);
  // an anchor point at (1.2,2.0) within tol wins over the grid
  expect(snapPoint(1.18, 2.01, { gridM: 0.5, points: [[1.2, 2.0]], tolM: 0.1 })).toEqual([1.2, 2.0]);
});

test("pointInShape for rect/circle/poly", () => {
  expect(pointInShape({ kind: "rect", minM: [0, 0], maxM: [2, 2] }, 1, 1)).toBe(true);
  expect(pointInShape({ kind: "rect", minM: [0, 0], maxM: [2, 2] }, 3, 1)).toBe(false);
  expect(pointInShape({ kind: "circle", centerM: [0, 0], radiusM: 1 }, 0.5, 0)).toBe(true);
  expect(pointInShape({ kind: "circle", centerM: [0, 0], radiusM: 1 }, 2, 0)).toBe(false);
  expect(pointInShape({ kind: "poly", verticesM: [[0, 0], [2, 0], [1, 2]] }, 1, 0.5)).toBe(true);
});

test("shapeAnchorPoints gives rect corners + center", () => {
  const pts = shapeAnchorPoints({ kind: "rect", minM: [0, 0], maxM: [2, 2] });
  expect(pts).toContainEqual([0, 0]);
  expect(pts).toContainEqual([2, 2]);
  expect(pts).toContainEqual([1, 1]);
});
