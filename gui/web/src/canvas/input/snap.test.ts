import { snapToCandidates, shouldSnap, SNAP_TOLERANCE_M } from "./snap";

const CANDIDATES = [
  { x: 2, y: 2 },
  { x: 8, y: 6 },
];

test("a near-aligned x snaps and reports the guide it locked onto", () => {
  const r = snapToCandidates(8.04, 3, CANDIDATES);
  expect(r.x).toBe(8);
  expect(r.y).toBe(3); // y was not near anything, so it is untouched
  expect(r.guides).toHaveLength(1);
  expect(r.guides[0]).toMatchObject({ axis: "x", at: 8, throughX: 8, throughY: 6 });
});

test("x and y snap independently, so a drag can land on an intersection", () => {
  const r = snapToCandidates(2.03, 6.02, CANDIDATES);
  expect(r.x).toBe(2);
  expect(r.y).toBe(6);
  // two guides from two different reference points.
  expect(r.guides.map((g) => g.axis).sort()).toEqual(["x", "y"]);
});

test("outside the tolerance nothing moves and no guide is drawn", () => {
  const far = SNAP_TOLERANCE_M * 3;
  const r = snapToCandidates(8 + far, 6 + far, CANDIDATES);
  expect(r.x).toBeCloseTo(8 + far, 6);
  expect(r.y).toBeCloseTo(6 + far, 6);
  expect(r.guides).toEqual([]);
});

test("the nearest candidate wins when several are in range", () => {
  const near = [{ x: 5, y: 0 }, { x: 5.08, y: 0 }];
  expect(snapToCandidates(5.07, 3, near).x).toBe(5.08);
});

test("an empty candidate list is a no-op", () => {
  const r = snapToCandidates(1, 2, []);
  expect([r.x, r.y, r.guides.length]).toEqual([1, 2, 0]);
});

test("ctrl inverts the snap setting in both directions", () => {
  expect(shouldSnap(true, false)).toBe(true);   // on, unmodified
  expect(shouldSnap(true, true)).toBe(false);   // on, held -> off
  expect(shouldSnap(false, false)).toBe(false); // off, unmodified
  expect(shouldSnap(false, true)).toBe(true);   // off, held -> on
});

test("a field line snaps like a point but names no point to bracket", () => {
  const r = snapToCandidates(5.05, 3.98, [], SNAP_TOLERANCE_M, [{ axis: "x", at: 5 }, { axis: "y", at: 4 }]);
  expect(r).toMatchObject({ x: 5, y: 4 });
  expect(r.guides).toEqual([
    { axis: "x", at: 5, throughX: 5, throughY: 3.98, line: true },
    { axis: "y", at: 4, throughX: 5.05, throughY: 4, line: true },
  ]);
});

test("a point at the same distance as a line wins, so the guide names the position", () => {
  const r = snapToCandidates(5.05, 1, [{ x: 5, y: 7 }], SNAP_TOLERANCE_M, [{ axis: "x", at: 5 }]);
  expect(r.guides).toEqual([{ axis: "x", at: 5, throughX: 5, throughY: 7 }]);
});
