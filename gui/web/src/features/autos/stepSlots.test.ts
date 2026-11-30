import { describe, expect, it } from "vitest";
import { insertAtSlot, moveToSlot, slotOf } from "./stepSlots";
import type { LaneNode, SetlistNode } from "./tree";

const wait = (id: string): SetlistNode => ({ kind: "wait", id, seconds: 1 });
const drive = (id: string): LaneNode => ({ kind: "composer", id, composerId: "p" });
const shape = (node: SetlistNode | null): string => {
  if (node == null) return "-";
  if (node.kind === "group") return `${node.type}(${node.children.map(shape).join(" ")})`;
  if (node.kind === "check") return `${node.id}?[${shape(node.yes)}|${shape(node.no)}]`;
  return node.id;
};
const root = (...children: SetlistNode[]): SetlistNode => ({ kind: "group", id: "root", type: "sequence", children });

describe("step slots", () => {
  it("puts a new step at a place in a group, or among a Check side's steps", () => {
    const auto = root(wait("a"), { kind: "group", id: "g", type: "parallel", children: [wait("b")] },
      { kind: "check", id: "k", condition: { kind: "matchTime", seconds: 5 }, yes: drive("y"), no: null });
    expect(shape(insertAtSlot(auto, wait("n"), { kind: "group", groupId: "root", index: 0 }))).toBe("sequence(n a parallel(b) k?[y|-])");
    expect(shape(insertAtSlot(auto, wait("n"), { kind: "group", groupId: "root", index: 3 }))).toBe("sequence(a parallel(b) k?[y|-] n)");
    expect(shape(insertAtSlot(auto, wait("n"), { kind: "group", groupId: "g", index: 1 }))).toBe("sequence(a parallel(b n) k?[y|-])");
    // a side of one drive takes a step before it as a sequence of both.
    expect(shape(insertAtSlot(auto, wait("n"), { kind: "lane", checkId: "k", lane: "yes", index: 0 }))).toBe("sequence(a parallel(b) k?[sequence(n y)|-])");
    // an empty side of one lane step is that step alone.
    expect(shape(insertAtSlot(auto, drive("n"), { kind: "lane", checkId: "k", lane: "no", index: 0 }))).toBe("sequence(a parallel(b) k?[y|n])");
    expect(insertAtSlot(auto, wait("n"), { kind: "group", groupId: "missing", index: 0 })).toBe(auto);
  });

  it("names where a step is now", () => {
    const auto = root(wait("a"), { kind: "group", id: "g", type: "parallel", children: [wait("b"), wait("c")] },
      { kind: "check", id: "k", condition: { kind: "matchTime", seconds: 5 }, yes: drive("y"),
        no: { kind: "group", id: "side", type: "sequence", children: [wait("n1"), wait("n2")] } });
    expect(slotOf(auto, "a")).toEqual({ kind: "group", groupId: "root", index: 0 });
    expect(slotOf(auto, "c")).toEqual({ kind: "group", groupId: "g", index: 1 });
    expect(slotOf(auto, "y")).toEqual({ kind: "lane", checkId: "k", lane: "yes", index: 0 });
    expect(slotOf(auto, "n2")).toEqual({ kind: "lane", checkId: "k", lane: "no", index: 1 });
    expect(slotOf(auto, "root")).toBeNull();
  });

  it("moves a step to a place counted before the move, into and out of groups and Check sides", () => {
    const auto = root(wait("a"), wait("b"), { kind: "group", id: "g", type: "parallel", children: [wait("c")] }, wait("d"));
    // after a later step: the place counts the step's own slot.
    expect(shape(moveToSlot(auto, "a", { kind: "group", groupId: "root", index: 2 }))).toBe("sequence(b a parallel(c) d)");
    expect(shape(moveToSlot(auto, "d", { kind: "group", groupId: "root", index: 0 }))).toBe("sequence(d a b parallel(c))");
    expect(shape(moveToSlot(auto, "b", { kind: "group", groupId: "g", index: 1 }))).toBe("sequence(a parallel(c b) d)");
    expect(shape(moveToSlot(auto, "c", { kind: "group", groupId: "root", index: 4 }))).toBe("sequence(a b parallel() d c)");
    // where it already is, and into itself, change nothing.
    expect(moveToSlot(auto, "a", { kind: "group", groupId: "root", index: 1 })).toBe(auto);
    expect(moveToSlot(auto, "g", { kind: "group", groupId: "g", index: 0 })).toBe(auto);
    const checked = root(wait("a"), { kind: "check", id: "k", condition: { kind: "matchTime", seconds: 5 },
      yes: { kind: "group", id: "side", type: "sequence", children: [drive("y1"), drive("y2")] }, no: null });
    expect(shape(moveToSlot(checked, "a", { kind: "lane", checkId: "k", lane: "no", index: 0 }))).toBe("sequence(k?[sequence(y1 y2)|sequence(a)])");
    // a side left with one lane step is that step.
    expect(shape(moveToSlot(checked, "y2", { kind: "group", groupId: "root", index: 0 }))).toBe("sequence(y2 a k?[y1|-])");
  });
});
