import { describe, it, expect } from "vitest";
import { isLinearAuto, flattenLinear, referenceCycle, type AutoLookup } from "./linearize";
import { type AutoNode } from "./tree";

const seq = (...children: AutoNode[]): AutoNode => ({ kind: "group", id: "g", type: "sequential", children });
const p = (pathId: string): AutoNode => ({ kind: "path", id: pathId + "n", pathId });
const w = (s: number): AutoNode => ({ kind: "wait", id: "w" + s, seconds: s });

describe("linearize", () => {
  it("isLinearAuto true for sequential path/wait, false for concurrent or command", () => {
    expect(isLinearAuto(seq(p("a"), w(1), p("b")), { autoRoot: () => undefined })).toBe(true);
    const race: AutoNode = { kind: "group", id: "r", type: "race", children: [p("a")] };
    expect(isLinearAuto(seq(race), { autoRoot: () => undefined })).toBe(false);
    const cmd: AutoNode = { kind: "command", id: "c", name: "x" };
    expect(isLinearAuto(seq(p("a"), cmd), { autoRoot: () => undefined })).toBe(false);
  });

  it("flattenLinear inlines nested linear autos in order", () => {
    const look: AutoLookup = { autoRoot: (id) => (id === "inner" ? seq(p("b"), p("c")) : undefined) };
    const root = seq(p("a"), { kind: "auto", id: "an", autoId: "inner" }, w(2));
    expect(flattenLinear(root, look)).toEqual([
      { kind: "path", pathId: "a" }, { kind: "path", pathId: "b" },
      { kind: "path", pathId: "c" }, { kind: "wait", seconds: 2 },
    ]);
  });

  it("referenceCycle detects direct and transitive cycles", () => {
    const roots: Record<string, AutoNode> = {
      A: seq({ kind: "auto", id: "x", autoId: "B" }),
      B: seq({ kind: "auto", id: "y", autoId: "A" }),
    };
    const look: AutoLookup = { autoRoot: (id) => roots[id] };
    expect(referenceCycle("A", "A", look)).toBe(true);   // self
    expect(referenceCycle("A", "B", look)).toBe(true);   // B already references A
    expect(referenceCycle("A", "C", look)).toBe(false);  // unknown, no cycle
  });

  it("referenceCycle follows an auto run from either side of a check", () => {
    const roots: Record<string, AutoNode> = {
      B: seq({ kind: "check", id: "k", yes: null, no: { kind: "auto", id: "n", autoId: "A" } }),
    };
    expect(referenceCycle("A", "B", { autoRoot: (id) => roots[id] })).toBe(true);
  });

  it("flattenLinear yields no steps for a non-sequential root", () => {
    const race: AutoNode = { kind: "group", id: "r", type: "race",
      children: [{ kind: "path", id: "p", pathId: "a" }] };
    expect(flattenLinear(race, { autoRoot: () => undefined })).toEqual([]);
  });
});
