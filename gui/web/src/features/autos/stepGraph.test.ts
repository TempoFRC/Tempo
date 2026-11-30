import { describe, expect, it } from "vitest";
import { GAP_X, GRAPH_PAD_X, NODE_H, NODE_W, START_W, layoutStepGraph, type StepGraphLayout } from "./stepGraph";
import type { CheckLane, SetlistNode } from "./tree";

const drive = (id: string): Extract<SetlistNode, { kind: "composer" }> => ({ kind: "composer", id, composerId: `path-${id}` });
const command = (id: string): SetlistNode => ({ kind: "command", id, commandId: "shoot" });
const wait = (id: string): SetlistNode => ({ kind: "wait", id, seconds: 1 });
const root = (...children: SetlistNode[]): SetlistNode => ({ kind: "group", id: "root", type: "sequence", children });
const layout = (tree: SetlistNode, branches: Record<string, CheckLane> = {}): StepGraphLayout =>
  layoutStepGraph(tree, { branch: (id) => branches[id] ?? "yes", groupLabel: (node) => node.type });
const at = (graph: StepGraphLayout, id: string) => graph.nodes.find((node) => node.id === id)!;
const center = (graph: StepGraphLayout, id: string) => at(graph, id).y + NODE_H / 2;

describe("layoutStepGraph", () => {
  it("runs a sequence left to right from Start, ending in the add button", () => {
    const graph = layout(root(drive("a"), command("b")));
    expect(graph.nodes.map((node) => node.id)).toEqual(["start", "a", "b"]);
    expect(at(graph, "start").x).toBe(GRAPH_PAD_X);
    expect(at(graph, "a").x).toBe(GRAPH_PAD_X + START_W + GAP_X);
    expect(at(graph, "b").x).toBe(at(graph, "a").x + NODE_W + GAP_X);
    expect(center(graph, "a")).toBe(center(graph, "b"));
    expect(graph.add.x).toBe(at(graph, "b").x + NODE_W + GAP_X);
    expect(graph.add.after?.id).toBe("b");
    // Start -> a -> b -> add
    expect(graph.edges).toHaveLength(3);
  });

  it("has only Start and the add button for an empty auto", () => {
    const graph = layout(root());
    expect(graph.nodes.map((node) => node.id)).toEqual(["start"]);
    expect(graph.add.after).toBeNull();
  });

  it("stacks a deadline's members in a labelled box centered on the line", () => {
    const graph = layout(root(drive("a"), { kind: "group", id: "g", type: "deadline", children: [drive("lead"), command("intake")] }));
    const box = graph.boxes.find((candidate) => candidate.id === "g")!;
    expect(box.label).toBe("deadline");
    expect(at(graph, "lead").x).toBe(at(graph, "intake").x);
    expect(at(graph, "intake").y).toBeGreaterThan(at(graph, "lead").y);
    expect(box.y + box.h / 2).toBe(center(graph, "a"));
    expect(at(graph, "lead").y).toBeGreaterThan(box.y);
    expect(at(graph, "intake").y + NODE_H).toBeLessThan(box.y + box.h);
  });

  it("forks a Check into a Yes row above and a No row below, each side a row of its steps", () => {
    const check: SetlistNode = { kind: "check", id: "c", condition: { kind: "sensor", sensorId: "s" },
      yes: { kind: "group", id: "y", type: "sequence", children: [drive("y1"), command("y2")] }, no: drive("n1") };
    const graph = layout(root(drive("a"), check));
    expect(center(graph, "y1")).toBeLessThan(center(graph, "c"));
    expect(center(graph, "n1")).toBeGreaterThan(center(graph, "c"));
    expect(center(graph, "y1")).toBe(center(graph, "y2"));
    expect(at(graph, "y2").x).toBe(at(graph, "y1").x + NODE_W + GAP_X);
    // the side's own sequence group draws no box.
    expect(graph.boxes).toHaveLength(0);
    expect(graph.labels.map((label) => label.text)).toEqual(["yes", "no"]);
  });

  it("dims the side the step bar does not preview", () => {
    const check: SetlistNode = { kind: "check", id: "c", condition: { kind: "sensor", sensorId: "s" }, yes: drive("y1"), no: drive("n1") };
    const yes = layout(root(check));
    expect(at(yes, "y1").dimmed).toBe(false);
    expect(at(yes, "n1").dimmed).toBe(true);
    const no = layout(root(check), { c: "no" });
    expect(at(no, "y1").dimmed).toBe(true);
    expect(at(no, "n1").dimmed).toBe(false);
    expect(no.labels.find((label) => label.text === "no")?.dimmed).toBe(false);
  });

  it("closes a Check that ends a side before the outer sides meet", () => {
    const inner: SetlistNode = { kind: "check", id: "i", condition: { kind: "sensor", sensorId: "s" }, yes: drive("iy"), no: drive("in") };
    const outer: SetlistNode = { kind: "check", id: "o", condition: { kind: "sensor", sensorId: "s" },
      yes: { kind: "group", id: "ys", type: "sequence", children: [drive("y1"), inner] }, no: drive("n1") };
    const graph = layout(root(outer, drive("after")));
    // each fork rises and falls (2 curves) and closes back (2 curves): the inner one on its side, the outer one before "after".
    expect(graph.edges.filter((edge) => edge.d.includes("C"))).toHaveLength(8);
    const ends = graph.edges.filter((edge) => edge.d.includes("C")).map((edge) => edge.d.split(" ").slice(-2).map(Number));
    // the Yes row's center line, where the inner Check sits: the outer fork rises to it and both inner sides close on it.
    expect(ends.filter(([, y]) => y === center(graph, "i"))).toHaveLength(3);
    expect(center(graph, "after")).toBe(center(graph, "o"));
  });

  it("shows an empty side as a placeholder and brings both sides back before the next step", () => {
    const check: SetlistNode = { kind: "check", id: "c", condition: { kind: "matchTime", seconds: 10 }, yes: { kind: "group", id: "ws", type: "sequence", children: [wait("w")] }, no: null };
    const graph = layout(root(check, drive("after")));
    expect(at(graph, "c:no").kind).toBe("empty");
    expect(center(graph, "after")).toBe(center(graph, "c"));
    // the check's own fork (2), the merge back (2), check -> ... edges along the line, then after -> add.
    expect(graph.edges.filter((edge) => edge.d.includes("C")).length).toBe(4);
    expect(at(graph, "after").x).toBeGreaterThan(at(graph, "w").x + NODE_W);
  });
});
