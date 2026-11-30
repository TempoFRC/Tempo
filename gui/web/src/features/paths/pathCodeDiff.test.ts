import { describe, expect, it } from "vitest";
import { pathCodeDiff } from "./pathCodeDiff";

const authored = [
  "Composer depotRun = Composer",
  "    .startAt(new Pose2d(1, 2, new Rotation2d(0)))",
  "    .to(3, 4)",
  "    .to(5, 6);",
].join("\n");

describe("pathCodeDiff", () => {
  it("shows no diff where the file cannot be read", () => {
    expect(pathCodeDiff(authored, null, "java")).toBeNull();
  });

  it("reads a definition the file lacks as all added lines", () => {
    const diff = pathCodeDiff(authored, new Map(), "java")!;
    expect(diff.added).toEqual([0, 1, 2, 3]);
    expect(diff.removed).toEqual([]);
    expect(diff.counts).toEqual({ added: 4, removed: 0 });
  });

  it("compares lines without their indentation, and draws removed lines in the code's indentation above what replaces them", () => {
    const file = new Map([["depotRun", { text: [
      "Composer depotRun = Composer",
      "            .startAt(new Pose2d(1, 2, new Rotation2d(0)))",
      "            .to(3, 9)",
      "            .to(5, 6);",
    ].join("\n") }]]);
    const diff = pathCodeDiff(authored, file, "java")!;
    expect(diff.added).toEqual([2]);
    expect(diff.removed).toEqual([{ before: 2, lines: ["    .to(3, 9)"] }]);
    expect(diff.counts).toEqual({ added: 1, removed: 1 });
  });

  it("places lines removed from the end after the last line", () => {
    const file = new Map([["depotRun", { text: `${authored}\n    .extra();` }]]);
    const diff = pathCodeDiff(authored, file, "java")!;
    expect(diff.removed).toEqual([{ before: 4, lines: ["    .extra();"] }]);
  });

  it("keeps an identical definition free of marks", () => {
    const diff = pathCodeDiff(authored, new Map([["depotRun", { text: authored }]]), "java")!;
    expect(diff).toEqual({ added: [], removed: [], counts: { added: 0, removed: 0 } });
  });
});
