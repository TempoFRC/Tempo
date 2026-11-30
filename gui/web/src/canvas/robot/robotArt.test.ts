import { describe, it, expect } from "vitest";
import { parse, modScreen, draw } from "./robotArt";

const cfg: any = {
  drivetrain: { length: "26 in", width: "26 in" },
  modules: [{ id: "FL", x: "11 in", y: "11 in", motor: "Kraken X60 (FOC)", gearing: "6.12", wheel: "2 in" }],
  bumper: { front: "3.25 in", back: "3.25 in", left: "3.25 in", right: "3.25 in", style: "square", radius: "1 in", chamfer: "1 in", perCorner: false, corners: { fl: "square", fr: "square", bl: "square", br: "square" } },
  mass: "54 kg", maxV: "4.5 m/s", cof: "1.1", slip: "80",
};

describe("robotArt", () => {
  it("uses the same unit spellings as configuration validation and code generation", () => {
    const alternate = structuredClone(cfg);
    alternate.drivetrain.length = '26"';
    alternate.drivetrain.width = "26 IN";
    alternate.modules[0].wheel = "2 IN";
    alternate.bumper.front = '3.25"';
    expect(parse(alternate)).toEqual(parse(cfg));
  });
  it("parse converts cfg to a metres snapshot", () => {
    const R = parse(cfg);
    expect(R.driveLenM).toBeCloseTo(0.6604, 4);
    expect(R.bumper.front).toBeCloseTo(0.08255, 4);
    expect(R.modules[0].xM).toBeCloseTo(0.2794, 4);
    expect(R.modules[0].wheelDiameterM).toBeCloseTo(0.1016, 4);
  });
  it("parse returns one snapshot per config object", () => {
    const snap = parse(cfg);
    expect(parse(cfg)).toBe(snap);
    expect(parse(structuredClone(cfg))).not.toBe(snap);
    expect(parse(structuredClone(cfg))).toEqual(snap);
  });
  it("modScreen rotates module offsets with the heading, +y left of the robot mapping to screen up", () => {
    // heading pi/2: robot +x points to screen up, so a module at (+x, +y) lands above and left of center.
    const [x, y] = modScreen(100, 100, 50, Math.PI / 2, 0.2, 0.1);
    expect(x).toBeCloseTo(100 - 0.1 * 50);
    expect(y).toBeCloseTo(100 - 0.2 * 50);
    expect(modScreen(100, 100, 50, 0, 0.2, 0.1)).toEqual([110, 95]);
    expect(modScreen(100, 100, 50, Math.PI, 0.2, 0.1).map(Math.round)).toEqual([90, 105]);
  });
  it("draw issues canvas calls without throwing (fake ctx)", () => {
    const calls: string[] = [];
    const ctx = new Proxy({} as any, { get: (_t, p) => {
      if (p === "measureText") return () => ({ width: 0 });
      return typeof p === "string" ? (..._a: unknown[]) => { calls.push(p); return undefined; } : undefined;
    }, set: () => true });
    draw(ctx, 200, 200, 50, Math.PI / 2, parse(cfg), { team: "10219", selId: "FL", accent: "#ffc544" });
    expect(calls).toContain("fill");
    expect(calls).toContain("stroke");
  });
  it("the field footprint omits team numbers and a separate frame outline", () => {
    const track = () => {
      const calls: string[] = [];
      const ctx = new Proxy({} as any, { get: (_t, p) => {
        if (p === "measureText") return () => ({ width: 0 });
        return typeof p === "string" ? (..._a: unknown[]) => { calls.push(p); return undefined; } : undefined;
      }, set: () => true });
      return { ctx, calls };
    };
    const withB = track();
    draw(withB.ctx, 200, 200, 50, Math.PI / 2, parse(cfg), { team: "10219" });
    const noB = track();
    draw(noB.ctx, 200, 200, 50, Math.PI / 2, parse(cfg), { team: "10219", view: "footprint" });
    expect(noB.calls).toContain("fill");
    expect(noB.calls).toContain("stroke");
    expect(noB.calls.length).toBeLessThan(withB.calls.length);
    expect(noB.calls.filter((c) => c === "fillText").length).toBe(0);
  });
  it("leaves caller opacity alone for faded preview robots", () => {
    const calls: string[] = [];
    const alphaSets: number[] = [];
    const state: { globalAlpha: number } = { globalAlpha: 0.42 };
    const ctx = new Proxy(state as any, {
      get: (t, p) => {
        if (p === "measureText") return () => ({ width: 0 });
        if (p === "globalAlpha") return t.globalAlpha;
        return typeof p === "string" ? (..._a: unknown[]) => { calls.push(p); return undefined; } : undefined;
      },
      set: (t, p, v) => {
        if (p === "globalAlpha") alphaSets.push(v as number);
        t[p as keyof typeof t] = v as never;
        return true;
      },
    });
    draw(ctx, 200, 200, 50, Math.PI / 2, parse(cfg), {
      view: "footprint",
      chassisFill: "rgba(255,197,68,0.14)",
      front: true,
    });
    expect(alphaSets).toEqual([]);
    expect(state.globalAlpha).toBeCloseTo(0.42);
  });
  it("draws extension previews only on the specified sides", () => {
    const calls: string[] = [];
    const rects: unknown[][] = [];
    const ctx = new Proxy({} as any, {
      get: (_t, p) => {
        if (p === "measureText") return () => ({ width: 0 });
        if (p === "rect") return (...args: unknown[]) => { calls.push("rect"); rects.push(args); return undefined; };
        return typeof p === "string" ? (..._a: unknown[]) => { calls.push(p); return undefined; } : undefined;
      },
      set: () => true,
    });
    draw(ctx, 200, 200, 50, 0, parse(cfg), {
      view: "footprint",
      extension: { frontM: 0.45, backM: 0, leftM: 0, rightM: 0 },
    });
    expect(calls.filter((c) => c === "rect").length).toBe(1);
    expect(rects[0][2]).toBeGreaterThan(0);
  });
  it("front extension respects chamfered side length", () => {
    const chamfered = parse({ ...cfg, bumper: { ...cfg.bumper, style: "chamfer", chamfer: "3 in" } });
    const rects: number[][] = [];
    const ctx = new Proxy({} as any, {
      get: (_t, p) => {
        if (p === "measureText") return () => ({ width: 0 });
        if (p === "rect") return (...args: number[]) => { rects.push(args); return undefined; };
        return typeof p === "string" ? () => undefined : undefined;
      },
      set: () => true,
    });
    draw(ctx, 200, 200, 100, 0, chamfered, {
      view: "diagram",
      extension: { frontM: 0.3, backM: 0, leftM: 0, rightM: 0 },
    });
    const outerHeight = (chamfered.driveWidM + chamfered.bumper.left + chamfered.bumper.right) * 100;
    expect(rects).toHaveLength(1);
    expect(rects[0][3]).toBeLessThan(outerHeight);
  });
});
