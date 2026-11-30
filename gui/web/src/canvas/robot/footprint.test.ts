import { describe, it, expect } from "vitest";
import { footprintRectPx, drawFootprint } from "./footprint";

describe("footprint geometry", () => {
  it("converts metres dims to half-extents in px via the transform scale", () => {
    const t = { scale: 100 } as any;     // 100 px / m
    expect(footprintRectPx(t, { lenM: 0.8, widM: 0.6 })).toEqual({ halfLenPx: 40, halfWidPx: 30 });
  });

  it("wraps the draw in save/restore", () => {
    const calls: string[] = [];
    const ctx = new Proxy({} as any, {
      get: (_t, p) => (typeof p === "string" ? (..._a: unknown[]) => { calls.push(p); return undefined; } : undefined),
      set: () => true,
    });
    const t = { scale: 100, fieldToPx: () => [0, 0] } as any;
    drawFootprint(ctx, t, 0, 0, 0, { lenM: 0.8, widM: 0.6 });
    expect(calls[0]).toBe("save");
    expect(calls[calls.length - 1]).toBe("restore");
  });
  it("insets the stroke so the drawn outer edge is the real robot size", () => {
    // canvas centres strokes: without an inset a 2px outline draws a box 2px
    // wider than the robot, and clearance judged against an obstacle is wrong.
    const rects: number[][] = [];
    let lineWidth = 0;
    const ctx = new Proxy({} as any, {
      get: (_t, p) => {
        if (p === "lineWidth") return lineWidth;
        if (p === "rect") return (...a: number[]) => { rects.push(a); };
        return typeof p === "string" ? () => undefined : undefined;
      },
      set: (_t, p, v) => { if (p === "lineWidth") lineWidth = v as number; return true; },
    });
    const t = { scale: 100, fieldToPx: () => [0, 0] } as any;
    drawFootprint(ctx, t, 0, 0, 0, { lenM: 0.8, widM: 0.6 }, { dpr: 1 });
    const [x, y, w, h] = rects[0];
    // half-extents 40 x 30, stroke 1px each side -> path is 78 x 58, so the
    // stroked outer edge lands exactly on 80 x 60.
    expect(w + lineWidth).toBeCloseTo(80);
    expect(h + lineWidth).toBeCloseTo(60);
    expect(x).toBeCloseTo(-(w / 2));
    expect(y).toBeCloseTo(-(h / 2));
  });
});
