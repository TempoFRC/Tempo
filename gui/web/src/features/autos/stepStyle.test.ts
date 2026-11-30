import { commandColor } from "../bindings/commandColor";
import { describe, expect, it } from "vitest";
import { STEP_NEUTRAL, STEP_PALETTE, firstDriveStepId, hoverRingColor, startingStepId, stepStyles } from "./stepStyle";
import type { PathProject } from "../../workspace/projectStore";
import type { SetlistNode } from "./tree";
import { inkOn } from "../../canvas/stepMarkerArt";

const drive = (id: string): SetlistNode => ({ kind: "composer", id, composerId: `path-${id}` });
const cmd = (id: string): SetlistNode => ({ kind: "command", id, commandId: "intake" });
const wait = (id: string): SetlistNode => ({ kind: "wait", id, seconds: 1 });
const group = (id: string, children: SetlistNode[]): SetlistNode => ({ kind: "group", id, type: "parallel", children });
const seq = (children: SetlistNode[]): SetlistNode => ({ kind: "group", id: "root", type: "sequence", children });

describe("step styles", () => {
  it("numbers every leaf step in list order and skips groups", () => {
    const s = stepStyles(seq([drive("a"), group("g", [cmd("b"), wait("c")]), drive("d")]));
    expect(s.order).toEqual(["a", "b", "c", "d"]);
    expect([...s.byId.entries()].map(([id, v]) => [id, v.number])).toEqual([["a", 1], ["b", 2], ["c", 3], ["d", 4]]);
    expect(s.byId.has("g")).toBe(false);
  });
  it("gives the starting path the first color, commands their own colors, and waits the neutral one", () => {
    const s = stepStyles(seq([cmd("x"), drive("a"), wait("w"), drive("b")]));
    expect(s.byId.get("a")!.color).toBe(STEP_PALETTE[0]);
    expect(s.byId.get("x")!.color).toBe(commandColor("intake"));
    expect(s.byId.get("w")!.color).toBe(STEP_NEUTRAL);
    expect(s.byId.get("b")!.color).toBe(STEP_PALETTE[1]);
    expect(firstDriveStepId(seq([cmd("x"), group("g", [drive("a")])]))).toBe("a");
  });
  it("keeps four drives in a row apart, cycles the other colors after that, and never reuses the starting color", () => {
    const steps = [drive("a"), ...Array.from({ length: 9 }, (_, i) => drive(`d${i}`))];
    const s = stepStyles(seq(steps));
    const colors = steps.map((n) => s.byId.get(n.id)!.color);
    expect(new Set(colors.slice(0, 4)).size).toBe(4);
    expect(colors.slice(1)).not.toContain(STEP_PALETTE[0]);
    expect(colors[1]).toBe(STEP_PALETTE[1]);
    expect(colors[4]).toBe(STEP_PALETTE[1]);
    // no two drives in a row share a color.
    for (let i = 1; i < colors.length; i++) expect(colors[i]).not.toBe(colors[i - 1]);
  });
  it("colors an auto a step runs as a drive only when that auto drives", () => {
    const autos: Record<string, SetlistNode> = { moves: seq([cmd("c"), drive("p")]), still: seq([wait("w")]), loop: seq([{ kind: "setlist", id: "l", setlistId: "loop" }]) };
    const nested = (id: string, setlistId: string): SetlistNode => ({ kind: "setlist", id, setlistId });
    const s = stepStyles(seq([drive("a"), nested("n1", "still"), nested("n2", "moves"), nested("n3", "loop")]), "a", (id) => autos[id]);
    expect(s.byId.get("n1")!.color).toBe(STEP_NEUTRAL);
    expect(s.byId.get("n2")!.color).toBe(STEP_PALETTE[1]);
    // an auto that runs itself is not entered again.
    expect(s.byId.get("n3")!.color).toBe(STEP_NEUTRAL);
  });
  it("keeps 25 degrees of hue and 15 CIEDE2000 from every hue the editor gives a meaning", () => {
    for (const color of STEP_PALETTE) for (const meaning of MEANINGS) {
      expect(hueGap(color, meaning), `${color} beside ${meaning}`).toBeGreaterThanOrEqual(25);
      expect(deltaE2000(lab(color), lab(meaning)), `${color} beside ${meaning}`).toBeGreaterThanOrEqual(15);
    }
  });
  it("keeps every drive color apart, and apart from the grey of a step that does not drive, under each color vision", () => {
    const colors = [...STEP_PALETTE, STEP_NEUTRAL];
    for (const vision of VISIONS) for (let i = 0; i < colors.length; i++) for (let j = i + 1; j < colors.length; j++) {
      const gap = deltaE2000(lab(colors[i], vision), lab(colors[j], vision));
      expect(gap, `${colors[i]} beside ${colors[j]}, ${vision}`).toBeGreaterThanOrEqual(15);
    }
  });
  it("finds the starting step the way the start spot is found: through nested autos, past unusable paths", () => {
    const usable = { waypoints: [{ x: 0, y: 0 }, { x: 1, y: 0 }] } as unknown as PathProject;
    const empty = { waypoints: [] } as unknown as PathProject;
    const lookups = (paths: Record<string, PathProject>, autos: Record<string, SetlistNode> = {}) =>
      ({ pathById: (id: string) => paths[id], setlistRoot: (id: string) => autos[id] });
    const nested: SetlistNode = { kind: "setlist", id: "n", setlistId: "preload" };
    const withNested = seq([nested, drive("a")]);
    const start = startingStepId(withNested, lookups({ "path-a": usable, "path-p": usable }, { preload: seq([drive("p")]) }));
    expect(start).toBe("n");
    expect(stepStyles(withNested, start).byId.get("n")!.color).toBe(STEP_PALETTE[0]);
    expect(stepStyles(withNested, start).byId.get("a")!.color).not.toBe(STEP_PALETTE[0]);
    expect(startingStepId(seq([drive("x"), drive("a")]), lookups({ "path-x": empty, "path-a": usable }))).toBe("a");
    expect(startingStepId(seq([cmd("c")]), lookups({}))).toBeNull();
  });
});

/** trajectory blue, robot orange, success green, obstacle red, command purple, rotation teal, selection gold. */
const MEANINGS = ["#4a90d9", "#e8834a", "#4caf7d", "#cf6679", "#9b72cf", "#2dd4bf", "#ffc544"];

const hueOf = (hex: string) => {
  const n = Number.parseInt(hex.slice(1), 16);
  const r = (n >> 16) & 255, g = (n >> 8) & 255, b = n & 255;
  return (Math.atan2(Math.sqrt(3) * (g - b), 2 * r - g - b) * 180 / Math.PI + 360) % 360;
};
const hueGap = (a: string, b: string) => { const d = Math.abs(hueOf(a) - hueOf(b)) % 360; return Math.min(d, 360 - d); };

/**
 * color vision deficiency at full severity as linear-sRGB matrices (Machado,
 * Oliveira and Fernandes 2009, "A Physiologically-based Model for Simulation
 * of Color Vision Deficiency").
 */
const VISION_MATRIX = {
  normal: [[1, 0, 0], [0, 1, 0], [0, 0, 1]],
  protanopia: [[0.152286, 1.052583, -0.204868], [0.114503, 0.786281, 0.099216], [-0.003882, -0.048116, 1.051998]],
  deuteranopia: [[0.367322, 0.860646, -0.227968], [0.280085, 0.672501, 0.047413], [-0.01182, 0.04294, 0.968881]],
  tritanopia: [[1.255528, -0.076749, -0.178779], [-0.078411, 0.930809, 0.147602], [0.004733, 0.691367, 0.3039]],
} as const;
type Vision = keyof typeof VISION_MATRIX;
const VISIONS = Object.keys(VISION_MATRIX) as Vision[];

/** CIELAB (D65) of a #rrggbb color as seen with `vision`. */
function lab(hex: string, vision: Vision = "normal"): [number, number, number] {
  const n = Number.parseInt(hex.slice(1), 16);
  const linear = (v: number) => { const c = v / 255; return c <= 0.04045 ? c / 12.92 : ((c + 0.055) / 1.055) ** 2.4; };
  const rgb = [linear((n >> 16) & 255), linear((n >> 8) & 255), linear(n & 255)];
  const [r, g, b] = VISION_MATRIX[vision].map((row) => Math.min(1, Math.max(0, row[0] * rgb[0] + row[1] * rgb[1] + row[2] * rgb[2])));
  const xyz = [(0.4124564 * r + 0.3575761 * g + 0.1804375 * b) / 0.95047, 0.2126729 * r + 0.7151522 * g + 0.072175 * b,
    (0.0193339 * r + 0.119192 * g + 0.9503041 * b) / 1.08883];
  const f = xyz.map((t) => t > (6 / 29) ** 3 ? Math.cbrt(t) : t / (3 * (6 / 29) ** 2) + 4 / 29);
  return [116 * f[1] - 16, 500 * (f[0] - f[1]), 200 * (f[1] - f[2])];
}

/** CIEDE2000 color difference (Sharma, Wu and Dalal 2005). */
function deltaE2000([l1, a1, b1]: number[], [l2, a2, b2]: number[]): number {
  const rad = Math.PI / 180;
  const cBar = (Math.hypot(a1, b1) + Math.hypot(a2, b2)) / 2;
  const g = 0.5 * (1 - Math.sqrt(cBar ** 7 / (cBar ** 7 + 25 ** 7)));
  const a1p = (1 + g) * a1, a2p = (1 + g) * a2;
  const c1 = Math.hypot(a1p, b1), c2 = Math.hypot(a2p, b2);
  const h1 = (Math.atan2(b1, a1p) / rad + 360) % 360, h2 = (Math.atan2(b2, a2p) / rad + 360) % 360;
  let dh = c1 * c2 === 0 ? 0 : h2 - h1;
  if (dh > 180) dh -= 360; else if (dh < -180) dh += 360;
  const dH = 2 * Math.sqrt(c1 * c2) * Math.sin(dh * rad / 2);
  const lBar = (l1 + l2) / 2, cpBar = (c1 + c2) / 2;
  const hBar = c1 * c2 === 0 ? h1 + h2 : Math.abs(h1 - h2) <= 180 ? (h1 + h2) / 2 : h1 + h2 < 360 ? (h1 + h2 + 360) / 2 : (h1 + h2 - 360) / 2;
  const t = 1 - 0.17 * Math.cos((hBar - 30) * rad) + 0.24 * Math.cos(2 * hBar * rad) + 0.32 * Math.cos((3 * hBar + 6) * rad) - 0.2 * Math.cos((4 * hBar - 63) * rad);
  const sl = 1 + 0.015 * (lBar - 50) ** 2 / Math.sqrt(20 + (lBar - 50) ** 2), sc = 1 + 0.045 * cpBar, sh = 1 + 0.015 * cpBar * t;
  const rt = -Math.sin(2 * 30 * Math.exp(-(((hBar - 275) / 25) ** 2)) * rad) * 2 * Math.sqrt(cpBar ** 7 / (cpBar ** 7 + 25 ** 7));
  return Math.sqrt(((l2 - l1) / sl) ** 2 + ((c2 - c1) / sc) ** 2 + (dH / sh) ** 2 + rt * ((c2 - c1) / sc) * (dH / sh));
}



describe("hover rings", () => {
  const colors = [...STEP_PALETTE, STEP_NEUTRAL];
  it("are the step's own color, so a ring never reads as another step's", () => {
    for (const color of colors) expect(hoverRingColor(color)).toBe(color);
    // a shade would not do: a darker lime is the olive, a lighter olive the lime.
    for (const color of STEP_PALETTE) for (const other of STEP_PALETTE) {
      if (color !== other) expect(deltaE2000(lab(hoverRingColor(color)), lab(other)), `${color} beside ${other}`).toBeGreaterThanOrEqual(15);
    }
  });
  it("never take a hue the editor gives a meaning, nor the selected step's white", () => {
    for (const color of colors) {
      const ring = hoverRingColor(color);
      for (const meaning of MEANINGS) expect(deltaE2000(lab(ring), lab(meaning)), `${ring} beside ${meaning}`).toBeGreaterThanOrEqual(15);
      expect(deltaE2000(lab(ring), lab("#ffffff")), `${ring} beside white`).toBeGreaterThanOrEqual(15);
    }
  });
  it("hold 4.5:1 contrast against the field floor", () => {
    const luminance = (hex: string) => {
      const n = Number.parseInt(hex.slice(1), 16);
      const linear = (v: number) => { const c = v / 255; return c <= 0.03928 ? c / 12.92 : ((c + 0.055) / 1.055) ** 2.4; };
      return 0.2126 * linear((n >> 16) & 255) + 0.7152 * linear((n >> 8) & 255) + 0.0722 * linear(n & 255);
    };
    const field = luminance("#151b23");
    for (const color of colors) {
      expect((luminance(hoverRingColor(color)) + 0.05) / (field + 0.05)).toBeGreaterThanOrEqual(4.5);
    }
  });
  it("carry a drive's number on a dot of their own color at 4.5:1 or more, in the ink that reads best on it", () => {
    const luminance = (hex: string) => {
      const n = Number.parseInt(hex.slice(1), 16);
      const linear = (v: number) => { const c = v / 255; return c <= 0.03928 ? c / 12.92 : ((c + 0.055) / 1.055) ** 2.4; };
      return 0.2126 * linear((n >> 16) & 255) + 0.7152 * linear((n >> 8) & 255) + 0.0722 * linear(n & 255);
    };
    const contrast = (a: string, b: string) => {
      const [hi, lo] = [luminance(a), luminance(b)].sort((x, y) => y - x);
      return (hi + 0.05) / (lo + 0.05);
    };
    for (const color of colors) {
      const ink = inkOn(color);
      expect(contrast(ink, color), `${ink} on ${color}`).toBeGreaterThanOrEqual(4.5);
      // the other ink never reads better.
      expect(contrast(ink, color)).toBeGreaterThanOrEqual(contrast(ink === "#ffffff" ? "#0b0d12" : "#ffffff", color));
    }
  });
  it("ring a color that does not parse as the grey of a step that does not drive", () => {
    expect(hoverRingColor("var(--tempo-muted)")).toBe(hoverRingColor(STEP_NEUTRAL));
  });
});
