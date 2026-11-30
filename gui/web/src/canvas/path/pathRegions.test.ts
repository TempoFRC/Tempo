import { expect, test, vi } from "vitest";
import { drawPathRegions } from "./pathRegions";
import { makeTransform } from "../view/transform";
import { packView } from "../../features/packs/packDoc";

function context() {
  return { save: vi.fn(), restore: vi.fn(), beginPath: vi.fn(), rect: vi.fn(), arc: vi.fn(),
    setLineDash: vi.fn(), fill: vi.fn(), stroke: vi.fn(), fillRect: vi.fn(), fillText: vi.fn(),
    measureText: vi.fn(() => ({ width: 50 })) } as unknown as CanvasRenderingContext2D;
}

test("all custom zones render at field coordinates without requiring waypoint selection", () => {
  const ctx = context(), transform = makeTransform(1600, 800, 16, 8, 0);
  drawPathRegions(ctx, transform, [{ kind: "rect", minX: 2, minY: 1, maxX: 4, maxY: 3 },
    { kind: "circle", cx: 8, cy: 4, r: 1 }, { kind: "square", cx: 12, cy: 4, side: 2 }], [
    { x: 0, y: 0, heading: "any" },
    { x: 3, y: 2, heading: "any", keepIn: { kind: "rect", minX: 0, minY: 0, maxX: 5, maxY: 4 } },
    { x: 5, y: 2, heading: "any", keepIn: { kind: "circle", cx: 4, cy: 3, r: 3 } },
  ], 2);
  expect(ctx.rect).toHaveBeenCalledWith(200, 500, 200, 200);
  expect(ctx.rect).toHaveBeenCalledWith(1100, 300, 200, 200);
  expect(ctx.arc).toHaveBeenCalledWith(800, 400, 100, 0, Math.PI * 2);
  expect(ctx.arc).toHaveBeenCalledWith(400, 500, 300, 0, Math.PI * 2);
  expect(vi.mocked(ctx.fillText).mock.calls.map(([label]) => label)).toEqual(["Avoid 1", "Avoid 2", "Avoid 3", "Stay within 1", "Stay within 2"]);
  expect(ctx.save).toHaveBeenCalledTimes(5);
  expect(ctx.restore).toHaveBeenCalledTimes(5);
});

test("changed dimensions move the outline and invalid regions cannot poison the canvas", () => {
  const ctx = context(), transform = makeTransform(160, 80, 16, 8, 0);
  drawPathRegions(ctx, transform, [{ kind: "circle", cx: 2, cy: 3, r: 1 }], [], 1);
  drawPathRegions(ctx, transform, [{ kind: "circle", cx: 4, cy: 3, r: 2 }], [], 1);
  expect(ctx.arc).toHaveBeenNthCalledWith(1, 20, 50, 10, 0, Math.PI * 2);
  expect(ctx.arc).toHaveBeenNthCalledWith(2, 40, 50, 20, 0, Math.PI * 2);
  drawPathRegions(ctx, transform, [{ kind: "circle", cx: NaN, cy: 3, r: 1 },
    { kind: "circle", cx: 4, cy: 3, r: -1 }, { kind: "rect", minX: 3, minY: 2, maxX: 1, maxY: 4 }], [], 1);
  expect(ctx.stroke).toHaveBeenCalledTimes(2);
});

test("named keep-in and avoid outlines use the resolved mirrorH bounds and labels", () => {
  const pack = packView(`[meta]\nname = "Zones"\nyear = 2026\nversion = 1\n[field]\nlengthM = 16\nwidthM = 8\norigin = "alwaysBlue"\nsymmetry = "none"\n[[regions]]\nid = "left"\nmirrorH = "right"\nshape = "rectangle"\nminM = [2, 5]\nmaxM = [4, 7]\n`);
  const ctx = context(), transform = makeTransform(1600, 800, 16, 8, 0);
  drawPathRegions(ctx, transform, [{ kind: "zone", id: "right" }], [
    { x: 0, y: 0, heading: "any" }, { x: 3, y: 2, heading: "any", keepIn: { kind: "zone", id: "right" } },
  ], 1, pack);
  expect(ctx.rect).toHaveBeenCalledWith(200, 500, 200, 200);
  expect(ctx.stroke).toHaveBeenCalledTimes(2);
  expect(vi.mocked(ctx.fillText).mock.calls.map(([label]) => label)).toEqual(["Avoid · right", "Stay within 1 · right"]);
});
