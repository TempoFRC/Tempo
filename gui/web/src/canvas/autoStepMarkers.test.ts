import { commandColor } from "../features/bindings/commandColor";
import { describe, expect, it } from "vitest";
import { coverage, fanOut, startSpot, stepMarkers, stepsUnder } from "./autoStepMarkers";
import { buildTimeline } from "../features/autos/playbackTimeline";
import { scheduleLanes } from "../features/autos/timelineLanes";
import { stepStyles } from "../features/autos/stepStyle";
import { toLegacyAutoNode, type SetlistNode } from "../features/autos/tree";
import type { PlanResult } from "../planner/types";

// a straight plan along y = `y` from x0, one metre per second, one sample per second.
const line = (x0: number, x1: number, y = 0): PlanResult => {
  const n = Math.abs(x1 - x0) + 1, dir = Math.sign(x1 - x0);
  const samples = Array.from({ length: n }, (_, i) => [i, x0 + dir * i, y, 0, 1]).flat();
  return { samples: new Float64Array(samples), count: n, stride: 5, duration: n - 1 };
};
const PLANS: Record<string, PlanResult> = { a: line(0, 4), b: line(10, 14, 2) };
const drive = (id: string, pathId: string): SetlistNode => ({ kind: "composer", id, composerId: pathId });
const cmd = (id: string, estDurationS?: number): SetlistNode => ({ kind: "command", id, commandId: "x", ...(estDurationS == null ? {} : { estDurationS }) });
const wait = (id: string, seconds: number): SetlistNode => ({ kind: "wait", id, seconds });
const group = (id: string, type: "sequence" | "parallel" | "race" | "deadline", children: SetlistNode[]): SetlistNode =>
  ({ kind: "group", id, type, children });

function scene(root: SetlistNode, autos: Record<string, SetlistNode> = {}, start: { x: number; y: number } | null = null) {
  const timeline = buildTimeline(toLegacyAutoNode(root), {
    plan: (id) => PLANS[id], autoRoot: (id) => autos[id] ? toLegacyAutoNode(autos[id]) : undefined,
  });
  const schedule = scheduleLanes(root, { pathDuration: (id) => PLANS[id]?.duration, autoRoot: (id) => autos[id] });
  const styles = stepStyles(root);
  const markers = stepMarkers(schedule, timeline, styles, start);
  return { timeline, markers, at: (id: string) => markers.find((m) => m.stepId === id) };
}

describe("step markers", () => {
  it("puts a command after a drive where that drive ends, in its command color", () => {
    const { at } = scene(group("r", "sequence", [drive("d", "a"), cmd("c", 1)]));
    expect(at("c")).toMatchObject({ kind: "command", number: 2, color: commandColor("x"), startS: 4, x: 4, y: 0 });
  });

  it("gives a drive step no marker: its route in its step color stands for it", () => {
    const { at, markers } = scene(group("r", "sequence", [drive("d", "a"), cmd("c", 1)]));
    expect(at("d")).toBeUndefined();
    expect(markers.map((m) => m.stepId)).toEqual(["c"]);
  });

  it("puts a step in a group with a drive where the drive is when the step starts", () => {
    const { at } = scene(group("r", "sequence", [
      drive("d1", "a"),
      group("g", "deadline", [drive("d2", "b"), group("q", "sequence", [wait("w", 1.5), cmd("c")])]),
    ]));
    expect(at("w")).toMatchObject({ startS: 4, x: 10, y: 2 });
    expect(at("c")).toMatchObject({ startS: 5.5, x: 11.5, y: 2 });
  });

  it("marks no drive", () => {
    const root = group("r", "sequence", [drive("d", "a"), cmd("c", 1)]);
    const timeline = buildTimeline(toLegacyAutoNode(root), { plan: (id) => PLANS[id], autoRoot: () => undefined });
    const schedule = scheduleLanes(root, { pathDuration: (id) => PLANS[id]?.duration, autoRoot: () => undefined });
    const markers = stepMarkers(schedule, timeline, stepStyles(root), null);
    expect(markers.map((m) => [m.stepId, m.kind, m.number, m.x, m.y])).toEqual([["c", "command", 2, 4, 0]]);
  });

  it("uses the playback pose before the first drive and falls back only without a plan", () => {
    const root = group("r", "sequence", [cmd("c", 1), drive("d", "a")]);
    expect(scene(root, {}, { x: 7, y: 7 }).at("c")).toMatchObject({ x: 0, y: 0 });
    expect(scene(root).at("c")).toMatchObject({ x: 0, y: 0 });
    const stationary = group("r", "sequence", [cmd("c", 1)]);
    expect(scene(stationary, {}, { x: 7, y: 7 }).at("c")).toMatchObject({ x: 7, y: 7 });
    expect(scene(stationary).at("c")).toBeUndefined();
  });

  it("marks a nested auto at its start and gives its drives the nested step's id", () => {
    const { at, timeline } = scene(group("r", "sequence", [drive("d", "a"), { kind: "setlist", id: "n", setlistId: "inner" }]),
      { inner: group("ir", "sequence", [drive("inner-d", "b")]) });
    expect(at("n")).toMatchObject({ kind: "auto", number: 2, startS: 4, x: 10, y: 2 });
    expect(at("inner-d")).toBeUndefined();
    expect(timeline.drives.map((d) => [d.nodeId, d.stepId])).toEqual([["d", "d"], ["inner-d", "n"]]);
  });

  it("names each marker's kind, which its icon on the field shows", () => {
    const { markers } = scene(group("r", "sequence", [drive("d", "a"), cmd("c", 1), wait("w", 0.5)]));
    expect(markers.map((m) => [m.stepId, m.kind])).toEqual([["c", "command"], ["w", "wait"]]);
  });

  it("lists markers in step-number order", () => {
    const { markers } = scene(group("r", "parallel", [cmd("c1"), drive("d", "a"), wait("w", 1)]), {}, { x: 0, y: 0 });
    expect(markers.map((m) => m.number)).toEqual([1, 3]);
  });
});

describe("start spot", () => {
  const timeline = buildTimeline(toLegacyAutoNode(group("r", "sequence", [drive("d", "b")])), {
    plan: (id) => PLANS[id], autoRoot: () => undefined,
  });
  it("comes from the first path's first sample", () => {
    expect(startSpot("b", timeline.drives)).toMatchObject({ x: 10, y: 2, headingRad: 0, drive: timeline.drives[0] });
  });
  it("waits for the first path's plan", () => {
    expect(startSpot("a", timeline.drives)).toBeNull();
  });
});

describe("steps under a node", () => {
  it("expands a group to its leaf steps and ignores unknown ids", () => {
    const root = group("r", "sequence", [drive("d", "a"), group("g", "parallel", [cmd("c"), group("q", "sequence", [wait("w", 1)])])]);
    expect([...stepsUnder(root, ["g", null, "gone"])].sort()).toEqual(["c", "w"]);
    expect([...stepsUnder(root, ["d"])]).toEqual(["d"]);
  });
});

describe("fan out", () => {
  it("leaves markers that do not overlap where they are", () => {
    const { items, leaders } = fanOut([[0, 0], [100, 0]], 24);
    expect(items).toEqual([{ anchor: 0, dx: 0, dy: 0 }, { anchor: 1, dx: 0, dy: 0 }]);
    expect(leaders).toEqual([]);
  });

  it("lays markers at one point out in a row in input order", () => {
    const { items } = fanOut([[50, 50], [50, 50], [50, 50]], 24);
    expect(items.map((f) => [f.anchor, f.dx, f.dy])).toEqual([[0, -24, 0], [0, 0, 0], [0, 24, 0]]);
  });

  it("wraps a large cluster into rows", () => {
    const { items } = fanOut(Array.from({ length: 9 }, () => [0, 0] as const), 24, { maxCols: 4 });
    expect(new Set(items.map((f) => f.dy))).toEqual(new Set([-24, 0, 24]));
    expect(items.slice(8).map((f) => f.dx)).toEqual([0]);
  });

  it("lays the steps at one place out as one plate, six to a row in step order, the plate the cluster's box", () => {
    const points = Array.from({ length: 8 }, () => [100, 100] as const);
    const { items, clusters } = fanOut(points, 20, { maxCols: 6 });
    expect(clusters).toHaveLength(1);
    const spots = items.map((f) => [points[f.anchor][0] + f.dx, points[f.anchor][1] + f.dy]);
    // the first row holds six, the second the last two, each read left to right.
    expect(spots.slice(0, 6).map(([x, y]) => [x - 100, y - 100])).toEqual([[-50, -10], [-30, -10], [-10, -10], [10, -10], [30, -10], [50, -10]]);
    expect(spots.slice(6).map(([x, y]) => [x - 100, y - 100])).toEqual([[-10, 10], [10, 10]]);
    expect(clusters[0].box).toEqual({ x0: 40, y0: 80, x1: 160, y1: 120 });
  });

  it("merges clusters whose grids would overlap", () => {
    const points = [[0, 0], [0, 0], [30, 0]] as const;
    const { items } = fanOut(points, 24);
    expect(new Set(items.map((f) => f.anchor))).toEqual(new Set([0]));
    const xs = items.map((f) => points[f.anchor][0] + f.dx);
    expect(xs).toEqual([-14, 10, 34]);
  });

  const boxOf = ([x, y]: readonly [number, number], half: number) => ({ x0: x - half, y0: y - half, x1: x + half, y1: y + half });
  const overlaps = (a: ReturnType<typeof boxOf>, b: ReturnType<typeof boxOf>) =>
    a.x0 < b.x1 && b.x0 < a.x1 && a.y0 < b.y1 && b.y0 < a.y1;
  const spotsOf = (points: readonly (readonly [number, number])[], items: ReturnType<typeof fanOut>["items"]) =>
    items.map((f) => [points[f.anchor][0] + f.dx, points[f.anchor][1] + f.dy] as const);

  it("keeps a grid clear of the start robot and its flag, with a leader back to its point", () => {
    const points = Array.from({ length: 8 }, () => [200, 200] as const);
    const robot = { x0: 170, y0: 170, x1: 230, y1: 230 };
    const flag = { x0: 228, y0: 152, x1: 244, y1: 170 };
    const { items, leaders } = fanOut(points, 24, { obstacles: [robot, flag], bounds: { x0: 0, y0: 0, x1: 800, y1: 600 } });
    for (const spot of spotsOf(points, items)) {
      expect(overlaps(boxOf(spot, 12), robot)).toBe(false);
      expect(overlaps(boxOf(spot, 12), flag)).toBe(false);
    }
    expect(leaders).toHaveLength(1);
    expect(leaders[0].slice(0, 2)).toEqual([200, 200]);
  });

  it("moves a single marker off an obstacle but leaves one on a clear route point", () => {
    const points = [[50, 50], [200, 50]] as const;
    const obstacle = { x0: 38, y0: 38, x1: 62, y1: 62 };
    const { items, leaders } = fanOut(points, 24, { obstacles: [obstacle], avoid: [[200, 50], [210, 50]] });
    expect(overlaps(boxOf(spotsOf(points, items)[0], 12), obstacle)).toBe(false);
    expect(items[1]).toEqual({ anchor: 1, dx: 0, dy: 0 });
    expect(leaders).toHaveLength(1);
  });

  it("keeps a moved marker inside the bounds", () => {
    const points = [[25, 25]] as const;
    const { items } = fanOut(points, 24, { obstacles: [{ x0: 10, y0: 10, x1: 40, y1: 40 }], bounds: { x0: 10, y0: 10, x1: 110, y1: 110 } });
    const [[x, y]] = spotsOf(points, items);
    expect(Math.min(x, y) - 12).toBeGreaterThanOrEqual(10);
    expect(Math.max(x, y) + 12).toBeLessThanOrEqual(110);
  });

  it("moves a cluster off the route it would cover, with a leader back to its point", () => {
    const route = Array.from({ length: 21 }, (_, i) => [i * 5 - 50, 0] as const);
    const { items, leaders } = fanOut([[0, 0], [0, 0]], 24, { avoid: route });
    expect(items.every((f) => f.dy !== 0)).toBe(true);
    expect(leaders).toHaveLength(1);
    expect(leaders[0].slice(0, 2)).toEqual([0, 0]);
  });
});

describe("fan-out coverage", () => {
  // the count every spot's scan of the whole route gives.
  const scan = (avoid: readonly (readonly [number, number])[], half: number, spots: readonly (readonly [number, number])[]) =>
    avoid.filter(([x, y]) => spots.some(([sx, sy]) => Math.abs(x - sx) <= half && Math.abs(y - sy) <= half)).length;
  // a fixed-seed generator, so a failure repeats.
  const random = (seed: number) => () => { seed = (seed * 1664525 + 1013904223) % 4294967296; return seed / 4294967296; };

  it("counts what a scan of every route point counts, on and off cell edges", () => {
    const next = random(7);
    for (let round = 0; round < 200; round++) {
      const half = [12, 7.5, 0.1 + next() * 30, 1 / 3][round % 4];
      // route points along lines, some on exact multiples of the half spacing, and spots near and on them.
      const avoid = Array.from({ length: 300 }, (_, i) => {
        const onEdge = i % 3 === 0;
        const x = onEdge ? Math.round(next() * 40) * half : next() * 1200 - 100;
        const y = onEdge ? Math.round(next() * 30) * half : next() * 800 - 100;
        return [x, y] as const;
      });
      const spots = Array.from({ length: 1 + (round % 9) }, (_, i) => {
        const [ax, ay] = avoid[Math.floor(next() * avoid.length)];
        const off = [0, half, -half, next() * 2 * half - half][i % 4];
        return [ax + off, ay - off] as const;
      });
      expect(coverage(avoid, half)(spots)).toBe(scan(avoid, half, spots));
    }
  });

  it("counts a point two spots cover once", () => {
    expect(coverage([[0, 0], [100, 100]], 12)([[0, 5], [5, 0]])).toBe(1);
  });
});

describe("fan-out clusters", () => {
  it("names each cluster's members, the middle of its grid and its extent, and the leader of one that moved", () => {
    const { clusters } = fanOut([[0, 0], [2, 0], [300, 300]], 24, { obstacles: [{ x0: -30, y0: -30, x1: 30, y1: 30 }] });
    expect(clusters.map((cluster) => cluster.members)).toEqual([[0, 1], [2]]);
    const [pair, lone] = clusters;
    expect(pair.mean).toEqual([1, 0]);
    // the pair moved off the obstacle over its points, so a leader runs back to them.
    expect(pair.leader?.slice(0, 2)).toEqual([1, 0]);
    expect(pair.box.x1 - pair.box.x0).toBeCloseTo(48, 5);
    expect(pair.box.y1 - pair.box.y0).toBeCloseTo(24, 5);
    expect(pair.center).toEqual([(pair.box.x0 + pair.box.x1) / 2, (pair.box.y0 + pair.box.y1) / 2]);
    expect(lone).toMatchObject({ members: [2], mean: [300, 300], center: [300, 300], leader: null });
  });
});
