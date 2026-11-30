import { makeTransform } from "./transform";

test("pxToField inverts fieldToPx (round-trip)", () => {
  const t = makeTransform(800, 400, 16, 8, 16);
  for (const [fx, fy] of [[0, 0], [16, 8], [4.2, 5.7], [16, 0]] as const) {
    const [px, py] = t.fieldToPx(fx, fy);
    const [bx, by] = t.pxToField(px, py);
    expect(bx).toBeCloseTo(fx, 6);
    expect(by).toBeCloseTo(fy, 6);
  }
});

test("field origin (0,0) maps to lower-left, y grows upward", () => {
  const t = makeTransform(800, 400, 16, 8, 0);
  const [, oy] = t.fieldToPx(0, 0);
  const [, ty] = t.fieldToPx(0, 8);
  expect(ty).toBeLessThan(oy); // higher field-y -> smaller canvas-y (up)
});

test("fieldCenter origin maps zero to the field center", () => {
  const t = makeTransform(800, 400, 16, 8, 16, "fieldCenter");
  const [cx, cy] = t.fieldToPx(0, 0);
  const [lx, by] = t.fieldToPx(-8, -4);
  const [rx, ty] = t.fieldToPx(8, 4);
  expect(cx).toBeCloseTo((lx + rx) / 2, 6);
  expect(cy).toBeCloseTo((by + ty) / 2, 6);
  const [fx, fy] = t.pxToField(cx, cy);
  expect(fx).toBeCloseTo(0, 6);
  expect(fy).toBeCloseTo(0, 6);
});

test("scale fits the field within the margin and preserves aspect", () => {
  // 16x8 field into 800x400 with margin 16: limiting axis gives equal scale
  const t = makeTransform(800, 400, 16, 8, 16);
  expect(t.scale).toBeCloseTo(Math.min((800 - 32) / 16, (400 - 32) / 8), 6);
});

test("degenerate dims do not produce a non-finite transform", () => {
  const t = makeTransform(10, 10, 16, 8, 16); // margin exceeds canvas -> clamped scale
  const [px, py] = t.fieldToPx(8, 4);
  expect(Number.isFinite(px)).toBe(true);
  expect(Number.isFinite(py)).toBe(true);
  const [fx, fy] = t.pxToField(px, py);
  expect(Number.isFinite(fx)).toBe(true);
  expect(Number.isFinite(fy)).toBe(true);
});
