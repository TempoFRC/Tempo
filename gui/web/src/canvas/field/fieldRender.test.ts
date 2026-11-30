import { describe, it, expect, beforeEach, vi } from "vitest";
import { FIELD, mir, speedColor, drawFieldBackdrop, drawPackGeometry, ensureImage } from "./fieldRender";
import { resolvedPackShapes } from "../../features/packs/resolveShapes";
import { usePackStore, type GamePack, packDocFromGamePack } from "../../features/packs/packStore";
import { useSettingsStore } from "../../features/settings/settingsStore";

const fakeT = () => ({ scale: 50, minX: 0, maxX: FIELD.L, minY: 0, maxY: FIELD.W, fieldToPx: (fx: number, fy: number) => [fx * 50, (FIELD.W - fy) * 50] as [number, number], pxToField: (x: number, y: number) => [x / 50, FIELD.W - y / 50] as [number, number] });

const recordingCtx = () => {
  const calls: string[] = [];
  const ctx = new Proxy({} as any, { get: (_t, p) => p === "measureText" ? () => ({ width: 0 }) : typeof p === "string" ? (..._a: unknown[]) => { calls.push(p); return undefined; } : undefined, set: () => true });
  return { calls, ctx };
};

const pack = (over: Partial<GamePack> = {}): GamePack => ({
  id: "p", name: "P", year: 2026, version: 1,
  fieldLen: 16.541, fieldWid: 8.069, origin: "alwaysBlue", symmetry: "rotational",
  fieldCenter: [16.541 / 2, 8.069 / 2],
  shapes: [
    { id: "hub", bucket: "obstacle", alliance: "blue", geom: { kind: "rect", minM: [4, 3.4], maxM: [5.2, 4.6] } },
    { id: "bump", bucket: "terrain", alliance: "blue", geom: { kind: "rect", minM: [3.9, 4.6], maxM: [5.2, 6.5] } },
    { id: "zone", bucket: "region", alliance: "neutral", geom: { kind: "rect", minM: [5.2, 0], maxM: [11.3, 8.069] } },
  ],
  createdAt: 0, updatedAt: 0,
  ...over,
});

beforeEach(() => {
  usePackStore.setState(usePackStore.getInitialState(), true);
  useSettingsStore.setState(useSettingsStore.getInitialState(), true);
});

describe("fieldRender", () => {
  it("mir is 180° rotational symmetry about field center", () => {
    const p: [number, number] = [4, 3];
    const m = mir(p);
    expect(m[0] + p[0]).toBeCloseTo(FIELD.L, 6);
    expect(m[1] + p[1]).toBeCloseTo(FIELD.W, 6);
  });
  it("speedColor goes from red (slow) to green (fast), clamped", () => {
    expect(speedColor(0)).toMatch(/207|cf|rgb/i);    // reddish
    expect(speedColor(1)).toMatch(/76|4c|rgb/i);     // greenish
    expect(speedColor(-5)).toBe(speedColor(0));
    expect(speedColor(9)).toBe(speedColor(1));
  });
  it("drawFieldBackdrop issues fills+strokes (fake ctx); draws the pack's shapes, skips them packless", () => {
    const withPack = recordingCtx();
    drawFieldBackdrop(withPack.ctx, fakeT() as any, { fieldLen: 16.541, fieldWid: 8.069, pack: pack() });
    expect(withPack.calls).toContain("fill");
    expect(withPack.calls).toContain("stroke");
    expect(withPack.calls).toContain("setLineDash"); // terrain outline is dashed
    const packless = recordingCtx();
    drawFieldBackdrop(packless.ctx, fakeT() as any, { fieldLen: 16.541, fieldWid: 8.069, pack: null });   // no pack -> no structures
    expect(packless.calls.length).toBeLessThan(withPack.calls.length);
    expect(packless.calls).not.toContain("setLineDash");
  });
  it("drawFieldBackdrop with pack UNSET renders the ACTIVE pack from the store", () => {
    usePackStore.setState({ packs: { p: packDocFromGamePack(pack()) }, activePackId: "p" });
    const active = recordingCtx();
    drawFieldBackdrop(active.ctx, fakeT() as any, { fieldLen: 16.541, fieldWid: 8.069 });
    expect(active.calls).toContain("setLineDash"); // the active pack's terrain drew
    usePackStore.setState({ activePackId: null });
    const none = recordingCtx();
    drawFieldBackdrop(none.ctx, fakeT() as any, { fieldLen: 16.541, fieldWid: 8.069 });
    expect(none.calls).not.toContain("setLineDash");
  });
  it("resolvedPackShapes derives symmetry twins: rotational flips both axes, alliance flips, neutral and mirror:false stay single", () => {
    const p = pack({
      shapes: [
        { id: "hub", bucket: "obstacle", alliance: "blue", geom: { kind: "rect", minM: [4, 3.4], maxM: [5.2, 4.6] } },
        { id: "capRed", bucket: "obstacle", alliance: "red", mirror: false, geom: { kind: "rect", minM: [11, 1], maxM: [12, 2] } },
        { id: "zone", bucket: "region", alliance: "neutral", geom: { kind: "rect", minM: [5.2, 0], maxM: [11.3, 8.069] } },
      ],
    });
    const shapes = resolvedPackShapes(p);
    expect(shapes.map((s) => s.id).sort()).toEqual(["capRed", "hub", "hub", "zone"]);
    const twin = shapes.find((s) => s.id === "hub" && s.alliance === "red")!;
    expect(twin.alliance).toBe("red");
    const g = twin.geom as { kind: "rect"; minM: [number, number]; maxM: [number, number] };
    // 180° rotation about field center: hub max maps to twin min.
    expect(g.minM[0]).toBeCloseTo(16.541 - 5.2, 6);
    expect(g.minM[1]).toBeCloseTo(8.069 - 4.6, 6);
    expect(g.maxM[0]).toBeCloseTo(16.541 - 4, 6);
    expect(g.maxM[1]).toBeCloseTo(8.069 - 3.4, 6);
  });
  it("resolvedPackShapes under mirror symmetry flips x only; symmetry none derives nothing", () => {
    const m = resolvedPackShapes(pack({ symmetry: "mirror" }));
    const twin = m.find((s) => s.id === "hub" && s.alliance === "red")!;
    const g = twin.geom as { kind: "rect"; minM: [number, number]; maxM: [number, number] };
    expect(g.minM[0]).toBeCloseTo(16.541 - 5.2, 6);
    expect(g.minM[1]).toBeCloseTo(3.4, 6); // y unchanged
    expect(resolvedPackShapes(pack({ symmetry: "none" })).map((s) => s.id)).toEqual(["hub", "bump", "zone"]);
  });
  it("drawPackGeometry draws one path per rendered shape (incl. twins)", () => {
    const { calls, ctx } = recordingCtx();
    drawPackGeometry(ctx, fakeT() as any, pack(), 1);
    // hub + hub-twin + bump + bump-twin + zone = 5 rect paths
    expect(calls.filter((c) => c === "rect").length).toBe(5);
    expect(calls.filter((c) => c === "setLineDash").length).toBe(2); // both terrain shapes dashed
  });
  it("hiding game-pack overlays keeps the background image and perimeter", () => {
    let loaded: (() => void) | null = null;
    vi.stubGlobal("Image", class {
      naturalWidth = 1600;
      naturalHeight = 800;
      onload: (() => void) | null = null;
      set src(_src: string) { loaded = this.onload; }
    });
    try {
      const field = pack({ fieldImage: { dataUrl: "/visibility-test.png", opacity: 0.6, locked: false,
        align: { p0: [0, 0], p1: [16.541, 8.069] } } });
      drawFieldBackdrop(recordingCtx().ctx, fakeT(), { pack: field });
      loaded!();
      useSettingsStore.setState({ showFieldOverlays: false });
      const hidden = recordingCtx();
      drawFieldBackdrop(hidden.ctx, fakeT(), { pack: field });
      expect(hidden.calls).toContain("drawImage");
      expect(hidden.calls).toContain("stroke");
      expect(hidden.calls).not.toContain("setLineDash");
      expect(hidden.calls).not.toContain("rect");
      const explicit = recordingCtx();
      drawFieldBackdrop(explicit.ctx, fakeT(), { pack: field, showOverlays: true });
      expect(explicit.calls).toContain("setLineDash");
      expect(explicit.calls).toContain("rect");
    } finally { vi.unstubAllGlobals(); }
  });
  it("dims the field image to 40% while routes are drawn over it", () => {
    let loaded: (() => void) | null = null;
    vi.stubGlobal("Image", class {
      naturalWidth = 1600;
      naturalHeight = 800;
      onload: (() => void) | null = null;
      set src(_src: string) { loaded = this.onload; }
    });
    try {
      const field = pack({ fieldImage: { dataUrl: "/dim-test.png", opacity: 0.6, locked: false, align: { p0: [0, 0], p1: [16.541, 8.069] } } });
      drawFieldBackdrop(recordingCtx().ctx, fakeT(), { pack: field });
      loaded!();
      const alphaAtImage = (dimImage: boolean) => {
        let alpha = 1, seen: number | null = null;
        const ctx = new Proxy({} as Record<string, unknown>, {
          get: (_t, p) => p === "drawImage" ? () => { seen = alpha; } : p === "measureText" ? () => ({ width: 0 }) : () => undefined,
          set: (_t, p, value) => { if (p === "globalAlpha") alpha = value as number; return true; },
        });
        drawFieldBackdrop(ctx as unknown as CanvasRenderingContext2D, fakeT(), { pack: field, dimImage });
        return seen;
      };
      expect(alphaAtImage(false)).toBeCloseTo(0.6, 9);
      expect(alphaAtImage(true)).toBeCloseTo(0.4, 9);
    } finally { vi.unstubAllGlobals(); }
  });
  it("notifies every thumbnail waiting for the same field image", () => {
    let loaded: (() => void) | null = null;
    vi.stubGlobal("Image", class {
      onload: (() => void) | null = null;
      set src(_src: string) { loaded = this.onload; }
    });
    try {
      const first = vi.fn(), second = vi.fn();
      expect(ensureImage("/shared-thumbnail-test.png", first)).toBeNull();
      expect(ensureImage("/shared-thumbnail-test.png", second)).toBeNull();
      ensureImage("/shared-thumbnail-test.png", second);
      loaded!();
      expect(first).toHaveBeenCalledOnce();
      expect(second).toHaveBeenCalledOnce();
      expect(ensureImage("/shared-thumbnail-test.png")).not.toBeNull();
    } finally { vi.unstubAllGlobals(); }
  });
});

describe("construction geometry for a regular polygon", () => {
  const hex = (regular: boolean): GamePack => pack({
    symmetry: "none",
    shapes: [{
      id: "hexHub", bucket: "obstacle", alliance: "blue",
      geom: regular
        ? {
            kind: "poly",
            verticesM: [[7.1, 4.0], [7.7, 3.0], [8.9, 3.0], [9.5, 4.0], [8.9, 5.0], [7.7, 5.0]],
            authored: { as: "regular" as const, sides: 6, centerM: [8.27, 4.03] as [number, number], diameterM: 2.4, rotationDeg: 30 },
          }
        : {
            kind: "poly",
            verticesM: [[7.1, 4.0], [7.7, 3.0], [8.9, 3.0], [9.5, 4.0], [8.9, 5.0], [7.7, 5.0]],
          },
    }],
  });

  it("draws the circle a regular polygon was dimensioned by", () => {
    // the dimension overlay draws the circle selected by the polygon's sizing mode.
    const { calls, ctx } = recordingCtx();
    drawPackGeometry(ctx, fakeT() as any, hex(true), 1);
    expect(calls.filter((c) => c === "arc")).toHaveLength(1);
  });

  it("draws no circle for the same outline spelled out as corners", () => {
    const { calls, ctx } = recordingCtx();
    drawPackGeometry(ctx, fakeT() as any, hex(false), 1);
    expect(calls).not.toContain("arc");
  });

  it("leaves it off a thumbnail, where it would only be noise", () => {
    const { calls, ctx } = recordingCtx();
    drawPackGeometry(ctx, fakeT() as any, hex(true), 1, "thumb");
    expect(calls).not.toContain("arc");
  });
});

describe("colours", () => {
  const styles = () => {
    const fills: string[] = [], strokes: string[] = [];
    const ctx = new Proxy({} as any, {
      get: (_t, p) => p === "measureText" ? () => ({ width: 0 }) : typeof p === "string" ? () => undefined : undefined,
      set: (_t, p, v) => { if (p === "fillStyle") fills.push(v); if (p === "strokeStyle") strokes.push(v); return true; },
    });
    return { ctx, fills, strokes };
  };

  it("tints the alliance halves, obstacles, terrain and regions from the active theme", async () => {
    const { useColorStore } = await import("../../features/colors/colorStore");
    const draw = () => { const s = styles(); drawFieldBackdrop(s.ctx, fakeT() as never, { pack: pack(), showOverlays: true }); return s; };
    const master = draw();
    expect(master.fills).toEqual(expect.arrayContaining(["#4a90d916", "#cf667916", "rgba(74,144,217,0.18)", "rgba(232,131,74,0.08)", "rgba(74,144,217,0.05)"]));
    expect(master.strokes).toEqual(expect.arrayContaining(["rgba(74,144,217,0.85)", "#e8834a", "rgba(74,144,217,0.22)"]));
    try {
      useColorStore.getState().choose("tritanopia");
      const { colors } = useColorStore.getState().theme;
      const themed = draw();
      expect(themed.fills).toEqual(expect.arrayContaining([`${colors.allianceBlue}16`, `${colors.allianceRed}16`]));
      expect(themed.strokes).toContain(colors.robot);
      expect(themed.fills).not.toContain("rgba(232,131,74,0.08)");
    } finally { useColorStore.getState().choose("default"); }
  });

  describe("on a center-origin pack", () => {
    // records each fillRect with the fill style it was drawn in, and each line drawn.
    const recorder = () => {
      const rects: { style: string; x: number; w: number }[] = [], lines: [number, number][] = [];
      let style = "", perimeter: number[] | null = null;
      const ctx = new Proxy({} as any, {
        get: (_t, p) => {
          if (p === "measureText") return () => ({ width: 0 });
          if (p === "fillRect") return (x: number, _y: number, w: number) => { rects.push({ style, x, w }); };
          if (p === "moveTo") return (x: number, y: number) => { lines.push([x, y]); };
          if (p === "roundRect") return (...a: number[]) => { perimeter ??= a; };
          return typeof p === "string" ? () => undefined : undefined;
        },
        set: (_t, p, v) => { if (p === "fillStyle") style = v; return true; },
      });
      return { ctx, rects, lines, perimeter: () => perimeter };
    };
    const t = (minX: number, minY: number) => ({ scale: 10, minX, maxX: minX + 16, minY, maxY: minY + 8,
      fieldToPx: (x: number, y: number) => [(x - minX) * 10, (8 - (y - minY)) * 10] as [number, number],
      pxToField: (px: number, py: number) => [minX + px / 10, minY + 8 - py / 10] as [number, number] });
    const blueHub = (cx: number, cy: number) => ({ id: "hub", bucket: "obstacle" as const, alliance: "blue" as const,
      geom: { kind: "rect" as const, minM: [cx - 0.5, cy - 0.5] as [number, number], maxM: [cx + 0.5, cy + 0.5] as [number, number] } });

    it("draws the field, its grid and its centerline from the transform's bounds", () => {
      const corner = recorder(), center = recorder();
      drawFieldBackdrop(corner.ctx, t(0, 0) as any, { fieldLen: 16, fieldWid: 8, pack: pack({ fieldLen: 16, fieldWid: 8, fieldCenter: [8, 4], shapes: [blueHub(4, 4)] }) });
      drawFieldBackdrop(center.ctx, t(-8, -4) as any, { fieldLen: 16, fieldWid: 8, pack: pack({ fieldLen: 16, fieldWid: 8, origin: "fieldCenter", fieldCenter: [0, 0], shapes: [blueHub(-4, 0)] }) });
      // the same field in either frame paints the same pixels.
      expect(center.rects).toEqual(corner.rects);
      expect(center.lines).toEqual(corner.lines);
      // the carpet starts at the field's corner, and the centerline is at x = 80 px.
      expect(center.rects[0]).toEqual({ style: expect.any(String), x: 0, w: 80 });
      expect(center.lines).toContainEqual([80, 0]);
      for (let m = 1; m < 16; m++) expect(center.lines).toContainEqual([m * 10, 0]);
    });

    it("tints the half its blue shapes are on blue", () => {
      const lowBlue = recorder(), highBlue = recorder();
      drawFieldBackdrop(lowBlue.ctx, t(-8, -4) as any, { fieldLen: 16, fieldWid: 8, pack: pack({ fieldLen: 16, fieldWid: 8, origin: "fieldCenter", fieldCenter: [0, 0], shapes: [blueHub(-4, 0)] }) });
      drawFieldBackdrop(highBlue.ctx, t(-8, -4) as any, { fieldLen: 16, fieldWid: 8, pack: pack({ fieldLen: 16, fieldWid: 8, origin: "fieldCenter", fieldCenter: [0, 0], shapes: [blueHub(4, 0)] }) });
      const halves = (r: ReturnType<typeof recorder>) => r.rects.filter((rect) => rect.style.endsWith("16")).map((rect) => [rect.x, rect.style]);
      const [[, lowLeft], [, lowRight]] = halves(lowBlue);
      expect(halves(highBlue)).toEqual([[0, lowRight], [80, lowLeft]]);
      expect(lowLeft).toMatch(/^#4a90d9/i);
    });
  });
});
