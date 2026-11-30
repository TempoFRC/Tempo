import { QuantityError } from "../units/measurements";
// a path edited in its Code view keeps each waypoint's id with its pose, so an
// auto command stored on a leg by the waypoint that ends it stays on that leg
// when a `.to(...)` is added, deleted or moved.
import { describe, expect, it } from "vitest";
import { authoredRegion, emitDocumentCode } from "./emit";
import { parsePathCode } from "./lowerComposer";
import { generateRoutineSource } from "./codegen";
import { COMMANDS, EFFECTS } from "./testFixtures";
import type { AutoProject, PathProject } from "../workspace/projectStore";

const PATH: PathProject = {
  id: "p", name: "Pickup", createdAt: 0, updatedAt: 0, thumb: null, resetOdometry: true,
  fieldLen: 16.541, fieldWid: 8.069, maxV: 4.5, maxA: 3, maxC: 8.1,
  waypoints: [
    { id: "w0", x: 1, y: 1, heading: { fixedRad: 0 } },
    { id: "w1", x: 3, y: 1, heading: "any" },
    { id: "w2", x: 5, y: 2, heading: "any" },
    { id: "w3", x: 6, y: 4, heading: "any" },
  ],
};

const text = emitDocumentCode("path", PATH, "java", { effects: EFFECTS });
if (!text.ok) throw new Error("path did not emit");
const code = authoredRegion(text.regions).text;

function edited(change: (lines: string[]) => string[]): PathProject {
  const parsed = parsePathCode(change(code.split("\n")).join("\n"), "java", { current: PATH, effects: EFFECTS });
  if (!parsed.ok) throw new QuantityError(parsed.message);
  return parsed.doc;
}
const toLine = (lines: string[], x: number) => lines.findIndex((line) => line.includes(`.to(${x}, `));
const ids = (path: PathProject) => path.waypoints.map((waypoint) => waypoint.id);

describe("waypoint ids through a path's Code view", () => {
  it("keeps every id when a .to(...) is added before a waypoint, and gives the new one its own", () => {
    const path = edited((lines) => { lines.splice(toLine(lines, 5), 0, "    .to(4, 3)"); return lines; });
    expect(ids(path).slice(0, 2)).toEqual(["w0", "w1"]);
    expect(ids(path).slice(3)).toEqual(["w2", "w3"]);
    expect(ids(path)[2]).toMatch(/^wp/);
    expect(path.waypoints[2]).toMatchObject({ x: 4, y: 3 });
  });

  it("drops the id of a deleted waypoint and keeps the rest", () => {
    const path = edited((lines) => lines.filter((_line, index) => index !== toLine(lines, 3)));
    expect(ids(path)).toEqual(["w0", "w2", "w3"]);
  });

  it("moves each id with its waypoint when two .to(...) change places", () => {
    const path = edited((lines) => {
      const a = toLine(lines, 3), b = toLine(lines, 5);
      [lines[a], lines[b]] = [lines[b], lines[a]];
      return lines;
    });
    expect(ids(path)).toEqual(["w0", "w2", "w1", "w3"]);
  });

  it("keeps the id of a waypoint whose coordinates change", () => {
    const path = edited((lines) => lines.map((line) => line.replace(".to(5, 2)", ".to(5.5, 2.5)")));
    expect(ids(path)).toEqual(["w0", "w1", "w2", "w3"]);
  });

  it("follows a waypoint command to the waypoint's new number, and loses it with its waypoint", () => {
    const auto: AutoProject = { id: "a", name: "Pickup Auto", createdAt: 0, updatedAt: 0, startPose: null,
      root: { kind: "group", id: "r", type: "sequence", children: [
        { kind: "composer", id: "d", composerId: "p", commands: [{ id: "c", leg: "w2", phase: "during", commandId: "cmd-aim" }] },
      ] } };
    const exported = (path: PathProject) => generateRoutineSource(auto, "java", { composer: () => path, setlist: () => undefined, namedCommands: COMMANDS });
    const before = exported(PATH);
    expect(before.ok && before.value.source).toContain(".at(2)");
    const inserted = exported(edited((lines) => { lines.splice(toLine(lines, 5), 0, "    .to(4, 3)"); return lines; }));
    expect(inserted.ok && inserted.value.source).toContain(".at(3)");
    const deleted = exported(edited((lines) => lines.filter((_line, index) => index !== toLine(lines, 5))));
    expect(deleted.ok).toBe(false);
    if (!deleted.ok) expect(deleted.issues.map((issue) => issue.code)).toContain("missing_leg");
  });
});
