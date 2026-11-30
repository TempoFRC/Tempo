import { describe, expect, it } from "vitest";
import { diffCounts, lineDiff } from "./lineDiff";

describe("lineDiff", () => {
  it("keeps equal texts as one run of same lines", () => {
    const ops = lineDiff(["a", "b"], ["a", "b"]);
    expect(ops).toEqual([{ kind: "same", from: 0, to: 0 }, { kind: "same", from: 1, to: 1 }]);
    expect(diffCounts(ops)).toEqual({ added: 0, removed: 0 });
  });

  it("puts a changed line's removal before its addition", () => {
    const ops = lineDiff(["a", "old", "c"], ["a", "new", "extra", "c"]);
    expect(ops.map((op) => op.kind)).toEqual(["same", "removed", "added", "added", "same"]);
    expect(ops[1]).toEqual({ kind: "removed", from: 1, text: "old" });
    expect(ops[2]).toEqual({ kind: "added", to: 1, text: "new" });
    expect(diffCounts(ops)).toEqual({ added: 2, removed: 1 });
  });

  it("reads an empty old text as every line added, and an empty new text as every line removed", () => {
    expect(lineDiff([], ["x", "y"]).map((op) => op.kind)).toEqual(["added", "added"]);
    expect(lineDiff(["x", "y"], []).map((op) => op.kind)).toEqual(["removed", "removed"]);
  });

  it("matches lines with the given comparison", () => {
    const ops = lineDiff(["    .to(1, 2)"], [".to(1, 2)"], (a, b) => a.trim() === b.trim());
    expect(ops).toEqual([{ kind: "same", from: 0, to: 0 }]);
  });
});
