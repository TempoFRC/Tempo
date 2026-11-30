import { describe, expect, it } from "vitest";
import { connector, distanceTo, draggedKeys, layoutKeys, layoutStepCanvas, prunedLayout, readStepLayout } from "./stepCanvasLayout";
import { layoutStepGraph } from "./stepGraph";
import type { GroupNode, SetlistNode } from "./tree";

const wait = (id: string): SetlistNode => ({ kind: "wait", id, seconds: 1 });
const root = (...children: SetlistNode[]): GroupNode => ({ kind: "group", id: "root", type: "sequence", children });
const options = { branch: () => "yes" as const, groupLabel: (node: GroupNode) => node.type };
const AUTO = root(wait("a"), { kind: "group", id: "g", type: "parallel", children: [wait("b"), wait("c")] }, wait("d"));

describe("the step canvas layout", () => {
  it("stands every node where the step graph puts it while no offset is stored", () => {
    const graph = layoutStepGraph(AUTO, options);
    const canvas = layoutStepCanvas(AUTO, options);
    expect(canvas.pinned).toBe(false);
    expect(canvas.nodes.map(({ id, x, y }) => ({ id, x, y }))).toEqual(graph.nodes.map(({ id, x, y }) => ({ id, x, y })));
    const box = canvas.boxes.find((candidate) => candidate.id === "g")!;
    const graphBox = graph.boxes.find((candidate) => candidate.id === "g")!;
    expect({ x: box.x, y: box.y, w: box.w, h: box.h }).toEqual({ x: graphBox.x, y: graphBox.y, w: graphBox.w, h: graphBox.h });
  });

  it("joins the steps in run order, each connector carrying the place a step dropped on it takes", () => {
    const canvas = layoutStepCanvas(AUTO, options);
    expect(canvas.edges.map((edge) => [edge.key, edge.slot])).toEqual([
      ["start>a", { kind: "group", groupId: "root", index: 0 }],
      ["a>g:0", { kind: "group", groupId: "root", index: 1 }],
      ["g>d:0", { kind: "group", groupId: "root", index: 2 }],
      ["d>end:0", { kind: "group", groupId: "root", index: 3 }],
    ]);
    expect(canvas.end.slot).toEqual({ kind: "group", groupId: "root", index: 3 });
  });

  it("moves a node by its offset, its group's box around it and its connectors with it", () => {
    const moved = layoutStepCanvas(AUTO, options, { c: { x: 40, y: 200 } });
    const plain = layoutStepCanvas(AUTO, options);
    const at = (layout: typeof plain, id: string) => layout.nodes.find((node) => node.id === id)!;
    expect(moved.pinned).toBe(true);
    expect(at(moved, "c")).toMatchObject({ x: at(plain, "c").x + 40, y: at(plain, "c").y + 200 });
    expect(at(moved, "b")).toMatchObject({ x: at(plain, "b").x, y: at(plain, "b").y });
    const box = moved.boxes.find((candidate) => candidate.id === "g")!;
    expect(box.y + box.h).toBeGreaterThanOrEqual(at(moved, "c").y + at(moved, "c").h);
    expect(box.x + box.w).toBeGreaterThanOrEqual(at(moved, "c").x + at(moved, "c").w);
    // a box leaves a loose member out, so it stays put while that member is dragged.
    const loose = layoutStepCanvas(AUTO, options, { c: { x: 40, y: 200 } }, new Set(["c"]));
    expect(loose.boxes.find((candidate) => candidate.id === "g")!.h).toBeLessThan(box.h);
  });

  it("reflows the steps after one added in the middle, each keeping its offset", () => {
    const before = layoutStepCanvas(AUTO, options, { d: { x: 0, y: 64 } });
    const after = layoutStepCanvas(root(wait("a"), wait("new"), ...AUTO.children.slice(1)), options, { d: { x: 0, y: 64 } });
    const d = (layout: typeof before) => layout.nodes.find((node) => node.id === "d")!;
    expect(d(after).x).toBeGreaterThan(d(before).x);
    expect(d(after).y).toBe(d(before).y);
  });

  it("forks a Check's sides with Yes and No connectors that add to that side", () => {
    const auto = root({ kind: "check", id: "k", condition: { kind: "matchTime", seconds: 5 }, yes: wait("y") as never, no: null }, wait("after"));
    const canvas = layoutStepCanvas(auto, options);
    expect(canvas.labels.map((label) => label.text)).toEqual(["yes", "no"]);
    expect(canvas.edges.find((edge) => edge.key === "k:yes>y")?.slot).toEqual({ kind: "lane", checkId: "k", lane: "yes", index: 0 });
    expect(canvas.edges.find((edge) => edge.key === "k>no")?.slot).toEqual({ kind: "lane", checkId: "k", lane: "no", index: 0 });
    // both sides join the step after the Check.
    expect(canvas.edges.filter((edge) => edge.key.startsWith("k>after")).map((edge) => edge.slot))
      .toEqual([{ kind: "group", groupId: "root", index: 1 }, { kind: "group", groupId: "root", index: 1 }]);
  });

  it("finds the connector under a point", () => {
    const curve = connector({ x: 0, y: 0 }, { x: 200, y: 100 });
    const edge = { key: "e", d: curve.d, mid: curve.mid, samples: curve.samples, slot: null, dimmed: false };
    expect(curve.mid).toEqual({ x: 100, y: 50 });
    expect(distanceTo(edge, curve.mid)).toBeCloseTo(0);
    expect(distanceTo(edge, { x: 100, y: 80 })).toBeGreaterThan(14);
  });

  it("keeps the offsets of steps the auto still has, and reads stored offsets defensively", () => {
    expect(layoutKeys(AUTO)).toEqual(new Set(["start", "root", "root:empty", "a", "g", "g:empty", "b", "c", "d"]));
    expect(prunedLayout({ a: { x: 8, y: 0 }, gone: { x: 8, y: 8 }, b: { x: 0, y: 0 } }, AUTO)).toEqual({ a: { x: 8, y: 0 } });
    expect(prunedLayout({ gone: { x: 8, y: 8 } }, AUTO)).toBeUndefined();
    expect(readStepLayout({ a: { x: 1, y: 2 }, b: { x: "1", y: 2 }, c: null, d: { x: Infinity, y: 0 } })).toEqual({ a: { x: 1, y: 2 } });
    expect(readStepLayout([1, 2])).toBeUndefined();
    expect(readStepLayout(undefined)).toBeUndefined();
  });

  it("drags a group with every node inside it", () => {
    expect(draggedKeys(AUTO, "g")).toEqual(["g", "b", "c"]);
    expect(draggedKeys(root({ kind: "group", id: "e", type: "race", children: [] }), "e")).toEqual(["e", "e:empty"]);
    expect(draggedKeys(AUTO, "start")).toEqual(["start"]);
  });
});
