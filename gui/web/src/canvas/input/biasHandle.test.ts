import { describe, expect, it } from "vitest";
import { makeTransform } from "../view/transform";
import type { BiasSides } from "../../features/paths/bias";
import { biasHandleAt, biasHandleWins, biasHint, biasUnusedAt, drawBiasHandles } from "./biasHandle";
import { rotationHandleDistance } from "./rotationHandle";

describe("bias handle hit competition", () => {
  it("the nearest grabbable thing wins, and a tie goes to the arc or waypoint", () => {
    expect(biasHandleWins(3, [null, null])).toBe(true);
    expect(biasHandleWins(3, [4, null])).toBe(true);
    expect(biasHandleWins(3, [2, null])).toBe(false);
    expect(biasHandleWins(3, [null, 3])).toBe(false);
    expect(biasHandleWins(3, [3, 9])).toBe(false);
  });

  it("reports the handle end and its distance", () => {
    const t = makeTransform(800, 400, 16, 8, 16);
    const [hx, hy] = t.fieldToPx(10, 4);
    const hit = biasHandleAt({ x: 8, y: 4 }, { dirRad: 0, reachM: 2 }, t, hx + 2, hy, 10);
    expect(hit).toEqual({ end: "ahead", distancePx: 2 });
    expect(biasHandleAt({ x: 8, y: 4 }, { dirRad: 0, reachM: 2 }, t, hx + 20, hy, 10)).toBeNull();
  });

  it("measures the rotation arc's distance only on the arc", () => {
    const handle = { x: 100, y: 100, radius: 40, angle: 0 };
    expect(rotationHandleDistance(handle, 143, 100, 1)).toBeCloseTo(3);
    expect(rotationHandleDistance(handle, 100, 143, 1)).toBeNull();
    expect(rotationHandleDistance(handle, 160, 100, 1)).toBeNull();
  });

  it("hits only the ends a start or last waypoint shows", () => {
    const t = makeTransform(800, 400, 16, 8, 16);
    const w = { x: 8, y: 4 }, bias = { dirRad: 0, reachM: 2 };
    const [ax, ay] = t.fieldToPx(10, 4), [bx, by] = t.fieldToPx(6, 4);
    expect(biasHandleAt(w, bias, t, ax, ay, 10, "ahead")?.end).toBe("ahead");
    expect(biasHandleAt(w, bias, t, bx, by, 10, "ahead")).toBeNull();
    expect(biasHandleAt(w, bias, t, bx, by, 10, "behind")?.end).toBe("behind");
    expect(biasHandleAt(w, bias, t, ax, ay, 10, "behind")).toBeNull();
    expect(biasHandleAt(w, bias, t, bx, by, 10)?.end).toBe("behind");
  });

  it("names the handle as the curve's control point", () => {
    expect(biasHint(true)).toMatch(/^Drag to move the curve's control point: the direction the path passes through this waypoint and how far its control point sits from it\. /);
    expect(biasHint(true)).toMatch(/Double-click clears/);
    expect(biasHint(false)).toMatch(/^Drag to add a .+ by moving the curve's control point: /);
  });

  it("finds the pointer over the dashed part a plan left unused, and not over the used part", () => {
    const t = makeTransform(800, 400, 16, 8, 16);
    const w = { x: 8, y: 4 }, bias = { dirRad: 0, reachM: 2 };
    const half = { usedM: 0.5, reason: "" };
    const at = (x: number, y = 4, ends: "both" | "ahead" = "both", use: BiasSides = { ahead: half, behind: half }) =>
      biasUnusedAt(w, bias, use, t, ...t.fieldToPx(x, y), 4, ends);
    expect(at(9.5)).toBe("ahead");
    expect(at(8.3)).toBeNull();
    expect(at(6.5)).toBe("behind");
    expect(at(6.5, 4, "ahead")).toBeNull();
    expect(at(9.5, 5)).toBeNull();
    // an end its leg used whole has no dashed part
    expect(at(9.5, 4, "both", { ahead: null, behind: half })).toBeNull();
  });
});

describe("drawing a bias the plan used less of", () => {
  /** each stroked line, its ends in field meters and whether it was dashed. */
  function strokes(use: BiasSides | null, ends: "both" | "ahead" = "both") {
    const t = makeTransform(800, 400, 16, 8, 16);
    const out: { from: number[]; to: number[]; dashed: boolean }[] = [];
    let dash: number[] = [], path: number[][] = [];
    const ctx = {
      save() {}, restore() {}, setLineDash(d: number[]) { dash = d; }, beginPath() { path = []; },
      moveTo(x: number, y: number) { path.push(t.pxToField(x, y)); }, lineTo(x: number, y: number) { path.push(t.pxToField(x, y)); },
      stroke() { if (path.length === 2) out.push({ from: path[0].map((v) => Math.round(v * 100) / 100), to: path[1].map((v) => Math.round(v * 100) / 100), dashed: dash.length > 0 }); },
      arc() {}, fill() {}, fillRect() {}, fillText() {}, measureText: () => ({ width: 10 }),
    } as unknown as CanvasRenderingContext2D;
    drawBiasHandles(ctx, { x: 8, y: 4 }, { dirRad: 0, reachM: 2 }, t, 1, "#fff", "#000", false, false, ends, use);
    return out;
  }

  it("draws each line solid to the used reach and dashed on to the stored one", () => {
    const hub = { usedM: 0.5, reason: "would hit the hub" };
    expect(strokes({ ahead: hub, behind: hub })).toEqual([
      { from: [8, 4], to: [7.5, 4], dashed: false }, { from: [7.5, 4], to: [6, 4], dashed: true },
      { from: [8, 4], to: [8.5, 4], dashed: false }, { from: [8.5, 4], to: [10, 4], dashed: true },
    ]);
  });

  it("marks each end by its own leg's reach", () => {
    expect(strokes({ ahead: null, behind: { usedM: 1, reason: "" } })).toEqual([
      { from: [8, 4], to: [7, 4], dashed: false }, { from: [7, 4], to: [6, 4], dashed: true },
      { from: [8, 4], to: [10, 4], dashed: false },
    ]);
  });

  it("draws a dropped bias all dashed, and a kept one all solid", () => {
    expect(strokes({ ahead: { usedM: 0, reason: "" }, behind: null }, "ahead")).toEqual([{ from: [8, 4], to: [10, 4], dashed: true }]);
    expect(strokes(null, "ahead")).toEqual([{ from: [8, 4], to: [10, 4], dashed: false }]);
  });
});
