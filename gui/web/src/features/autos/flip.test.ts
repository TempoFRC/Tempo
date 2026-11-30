import { describe, expect, it } from "vitest";
import { planFlip, type FlipInput } from "./flip";
import type { GroupNode, SetlistNode } from "./tree";
import type { PathProject } from "../../workspace/projectStore";

const path = (id: string, name: string, y: number, extra: Partial<PathProject> = {}): PathProject => ({
  id, name, createdAt: 0, updatedAt: 0, fieldLen: 16.541, fieldWid: 8.069, maxV: 4, maxA: 3, maxC: 8,
  waypoints: [{ x: 1, y, heading: { fixedRad: 0.5 } }, { x: 3, y, heading: { fixedRad: 0.5 } }], ...extra,
} as PathProject);
const drive = (id: string, pathId: string): SetlistNode => ({ kind: "composer", id, composerId: pathId });
const root = (children: SetlistNode[]): GroupNode => ({ kind: "group", id: "root", type: "sequence", children });

let n = 0;
const input = (r: GroupNode, paths: Record<string, PathProject>): FlipInput => ({
  root: r, paths, pack: null, now: 42, newId: () => `copy-${++n}`,
});

describe("flipping drive steps", () => {
  it("points a flipped step at a mirrored copy and leaves the original path alone", () => {
    n = 0;
    const paths = { a: path("a", "Collect", 1), b: path("b", "Score", 2) };
    const r = root([drive("s1", "a"), { kind: "command", id: "c", commandId: "intake" }, drive("s2", "b")]);
    const result = planFlip(input(r, paths), "s1");
    expect(result.flipped).toBe(1);
    expect(result.created).toHaveLength(1);
    const copy = result.created[0];
    expect(copy).toMatchObject({ id: "copy-1", name: "Collect (mirrored)", mirrorOf: "a", createdAt: 42 });
    // a copy has an id on every waypoint, even of a path without them.
    expect(copy.waypoints.map((waypoint) => waypoint.id)).toEqual(["copy-2", "copy-3"]);
    expect(copy.waypoints[0].y).toBeCloseTo(8.069 - 1);
    expect(copy.waypoints[0].heading).toEqual({ fixedRad: -0.5 });
    expect(paths.a.waypoints[0].y).toBe(1);
    const steps = result.root.children as SetlistNode[];
    expect(steps[0]).toMatchObject({ composerId: "copy-1" });
    expect(steps[2]).toMatchObject({ composerId: "b" });
  });
  it("flips back to the original and reuses a copy only while it still mirrors the original", () => {
    n = 0;
    const paths: Record<string, PathProject> = { a: path("a", "Collect", 1) };
    const first = planFlip(input(root([drive("s1", "a")]), paths), null);
    const copy = first.created[0];
    paths[copy.id] = copy;
    const back = planFlip(input(root([drive("s1", copy.id)]), paths), null);
    expect(back.created).toEqual([]);
    expect(back.root.children[0]).toMatchObject({ composerId: "a" });
    const again = planFlip(input(root([drive("s2", "a")]), paths), null);
    expect(again.created).toEqual([]);
    expect(again.root.children[0]).toMatchObject({ composerId: copy.id });
    paths.a = { ...paths.a, waypoints: [...paths.a.waypoints, { x: 5, y: 2, heading: { fixedRad: 0 } }] };
    const stale = planFlip(input(root([drive("s3", "a")]), paths), null);
    expect(stale.created).toHaveLength(1);
    expect(stale.created[0]).toMatchObject({ name: "Collect (mirrored) 2", mirrorOf: "a" });
    expect(stale.created[0].waypoints).toHaveLength(3);
  });
  it("lists a copy it flips back from once the copy no longer mirrors its original", () => {
    n = 0;
    const paths: Record<string, PathProject> = { a: path("a", "Collect", 1) };
    const copy = planFlip(input(root([drive("s1", "a")]), paths), null).created[0];
    paths[copy.id] = copy;
    expect(planFlip(input(root([drive("s1", copy.id)]), paths), null).changedCopies).toEqual([]);
    // an edit to the copy, or to the original since the copy was made.
    for (const changed of [{ [copy.id]: { ...copy, waypoints: [copy.waypoints[0], { ...copy.waypoints[1], x: 4 }] } }, { a: { ...paths.a, maxV: 2 } }]) {
      const back = planFlip(input(root([drive("s1", copy.id), drive("s2", copy.id)]), { ...paths, ...changed }), null);
      expect(back.changedCopies).toEqual([copy.id]);
      expect(back.root.children.map((step) => step.kind === "composer" && step.composerId)).toEqual(["a", "a"]);
    }
  });
  it("flips a copy whose original was deleted to a mirror named after the original", () => {
    n = 0;
    const orphan = path("m", "Collect (mirrored)", 7.069, { mirrorOf: "gone" });
    const result = planFlip(input(root([drive("s1", "m")]), { m: orphan }), null);
    expect(result.created[0]).toMatchObject({ name: "Collect", mirrorOf: "m" });
    expect(result.created[0].waypoints[0].y).toBeCloseTo(1);
    const paths = { m: orphan, [result.created[0].id]: result.created[0] };
    const back = planFlip(input(root([drive("s1", result.created[0].id)]), paths), null);
    expect(back.root.children[0]).toMatchObject({ composerId: "m" });
  });
  it("flips every drive in a group, makes one copy for a path used twice, and skips nested autos", () => {
    n = 0;
    const paths = { a: path("a", "Collect", 1) };
    const group: SetlistNode = { kind: "group", id: "g", type: "parallel", children: [drive("s1", "a"), drive("s2", "a"), { kind: "setlist", id: "n", setlistId: "other" }] };
    const result = planFlip(input(root([group, drive("s3", "a")]), paths), "g");
    expect(result.flipped).toBe(2);
    expect(result.created).toHaveLength(1);
    const children = (result.root.children[0] as GroupNode).children;
    expect(children.map((c) => c.kind === "composer" ? c.composerId : c.kind)).toEqual(["copy-1", "copy-1", "setlist"]);
    expect(result.root.children[1]).toMatchObject({ composerId: "a" });
  });
  it("keeps a run's leg commands through a flip onto a path without waypoint ids and back", () => {
    n = 0;
    const original = path("o", "Collect", 1);
    const mirrored = { ...planFlip(input(root([drive("s", "o")]), { o: original }), null).created[0], id: "m" };
    const copy: PathProject = { ...mirrored, waypoints: mirrored.waypoints.map((waypoint, index) => ({ ...waypoint, id: `m${index}` })) };
    const step: SetlistNode = { kind: "composer", id: "s", composerId: "m", commands: [{ id: "c", leg: "m1", phase: "during", commandId: "aim" }] };
    const there = planFlip(input(root([step]), { o: original, m: copy }), null);
    expect(there.created).toEqual([]);
    expect(there.withIds.map((given) => [given.id, given.waypoints.map((waypoint) => waypoint.id)])).toEqual([["o", ["m0", "m1"]]]);
    expect(there.root.children[0]).toMatchObject({ composerId: "o", commands: [{ leg: "m1" }] });
    const back = planFlip(input(there.root, { o: there.withIds[0], m: copy }), null);
    expect(back.created).toEqual([]);
    expect(back.withIds).toEqual([]);
    expect(back.root.children[0]).toEqual(step);
  });
  it("keeps copy names unique", () => {
    n = 0;
    const paths = { a: path("a", "Collect", 1), x: path("x", "Collect (mirrored)", 3) };
    expect(planFlip(input(root([drive("s1", "a")]), paths), null).created[0].name).toBe("Collect (mirrored) 2");
  });
});
