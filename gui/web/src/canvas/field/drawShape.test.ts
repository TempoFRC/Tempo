import { drawShape } from "./drawShape";
import { makeTransform } from "../view/transform";

test("drawShape strokes each geometry kind without throwing", () => {
  const calls: string[] = [];
  const ctx = new Proxy({} as CanvasRenderingContext2D, {
    get: (_t, p) => (typeof p === "string" && !["fillStyle", "strokeStyle", "lineWidth", "globalAlpha"].includes(p) ? (..._a: unknown[]) => calls.push(p) : undefined),
    set: () => true,
  });
  const t = makeTransform(800, 400, 16, 8, 16);
  drawShape(ctx, t, { kind: "rect", minM: [0, 0], maxM: [2, 2] }, { stroke: "#fff", dpr: 1 });
  drawShape(ctx, t, { kind: "circle", centerM: [4, 4], radiusM: 1 }, { stroke: "#fff", dpr: 1 });
  drawShape(ctx, t, { kind: "poly", verticesM: [[0, 0], [2, 0], [1, 2]] }, { stroke: "#fff", dpr: 1 });
  expect(calls).toContain("stroke");
  expect(calls).toContain("arc");
  expect(calls).toContain("moveTo");
});
