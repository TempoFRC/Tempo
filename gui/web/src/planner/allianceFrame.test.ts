import { readFileSync } from "node:fs";
import { resolve } from "node:path";
import { describe, expect, it } from "vitest";
import { repoRoot } from "../test/paths";
import type { PathProject } from "../workspace/projectStore";
import type { SetlistNode } from "../features/autos/tree";
import { autoPreviewAlliance, firstAutoPath, headingInAlliance, pathInAlliance, planInAlliance, wrapPi } from "./allianceFrame";
import type { PlanResult } from "./types";

const path = (id: string, origin: PathProject["origin"] = "blue"): PathProject => ({
  id, name: id, origin, createdAt: 0, updatedAt: 0, fieldLen: 16, fieldWid: 8, maxV: 3, maxA: 2, maxC: 3,
  waypoints: [{ x: 1, y: 2, heading: { fixedRad: 0.25 } }, { x: 3, y: 4, heading: "any" }],
});
describe("alliance preview frames", () => {
  it("mirrors custom avoidance and resolves named mirrorH keep-in bounds before changing alliance", () => {
    const source = path("blue");
    source.avoidZones = [{ kind: "rect", minX: 2, minY: 1, maxX: 4, maxY: 3 },
      { kind: "circle", cx: 6, cy: 2, r: 1 }, { kind: "square", cx: 7, cy: 4, side: 2 }, { kind: "zone", id: "right" }];
    source.waypoints[1].keepIn = { kind: "zone", id: "right" };
    const mirrored = pathInAlliance(source, "red", { fieldLen: 16, fieldWid: 8, symmetry: "rotational", shapes: [
      { id: "left", mirrorH: "right", bucket: "region", alliance: "blue", geom: { kind: "rect", minM: [0, 4], maxM: [6, 8] } },
    ] });
    expect(mirrored.waypoints[1].keepIn).toEqual({ kind: "rect", minX: 10, minY: 4, maxX: 16, maxY: 8 });
    expect(mirrored.avoidZones).toEqual([{ kind: "rect", minX: 12, minY: 5, maxX: 14, maxY: 7 },
      { kind: "circle", cx: 10, cy: 6, r: 1 }, { kind: "square", cx: 9, cy: 4, side: 2 }, { kind: "rect", minX: 10, minY: 4, maxX: 16, maxY: 8 }]);
    expect(source.waypoints[1].keepIn).toEqual({ kind: "zone", id: "right" });
  });
  it.each(["rotational", "mirror", "none"] as const)("transforms %s route geometry without changing its stored definition", (symmetry) => {
    const source = path("red", "red");
    source.waypoints[1] = { ...source.waypoints[1], heading: { facePoint: { x: 4, y: 5 } },
      crossings: [{ terrainId: "bump", allowanceM: 0, target: { xM: 2, yM: 3, headingRad: 0.6 } }] };
    source.rotTargets = [
      { id: "angle", kind: "angle", segment: 1, at: 0.5, rad: 30 * (Math.PI / 180) },
      { id: "face", segment: 1, at: 0.6, kind: "aim", until: 1, aimX: 5, aimY: 4 },
    ];
    const before = structuredClone(source);
    const geometry = { fieldLen: 16, fieldWid: 8, fieldCenter: [7, 3] as const, symmetry };
    const mirrored = pathInAlliance(source, "blue", geometry);
    const y = (value: number) => symmetry === "mirror" ? value : 6 - value;
    const angle = (value: number) => wrapPi(Math.PI + (symmetry === "mirror" ? -value : value));
    expect(mirrored).toMatchObject({ origin: "blue", waypoints: [
      { x: 13, y: y(2), heading: { fixedRad: angle(0.25) } },
      { x: 11, y: y(4), heading: { facePoint: { x: 10, y: y(5) } },
        crossings: [{ terrainId: "bump", target: { xM: 12, yM: y(3), headingRad: angle(0.6) } }] },
    ] });
    expect(mirrored.rotTargets![0]).toMatchObject({ kind: "angle", rad: expect.closeTo(angle(Math.PI / 6)) });
    expect(mirrored.rotTargets![1]).toMatchObject({ aimX: 9, aimY: y(4) });
    expect(source).toEqual(before);
    const restored = pathInAlliance(mirrored, "red", geometry);
    expect(restored.waypoints[0].x).toBe(source.waypoints[0].x);
    expect(restored.waypoints[0].y).toBe(source.waypoints[0].y);
    expect((restored.waypoints[0].heading as { fixedRad: number }).fixedRad).toBeCloseTo(0.25);
  });

  it("retains unresolved zone references for planner validation without breaking frame rendering", () => {
    const source = path("blue");
    source.avoidZones = [{ kind: "zone", id: "missing" }];
    source.waypoints[1].keepIn = { kind: "zone", id: "missing" };
    for (const geometry of [source, { fieldLen: 16, fieldWid: 8, shapes: [] }]) {
      const mirrored = pathInAlliance(source, "red", geometry);
      expect(mirrored.avoidZones).toEqual(source.avoidZones);
      expect(mirrored.waypoints[1].keepIn).toEqual(source.waypoints[1].keepIn);
    }
  });

  it("keeps neutral coordinates fixed and uses the resolved runtime for planning", () => {
    const source = path("fixed", "neutral");
    const result = pathInAlliance(source, "red");
    expect(result.waypoints).toBe(source.waypoints);
    expect(result.origin).toBe("red");
    expect(pathInAlliance(path("blue"), "neutral").origin).toBe("blue");
  });

  it("mirrors the implicit zero start heading while retaining hold on later waypoints", () => {
    const source = path("red", "red");
    source.waypoints[0].heading = "any";
    expect(pathInAlliance(source, "blue").waypoints.map((waypoint) => waypoint.heading)).toEqual([{ fixedRad: Math.PI }, "any"]);
  });

  it("uses nested auto execution order and terminates cyclic references", () => {
    const blue = path("blue"), red = path("red", "red");
    const root: SetlistNode = { kind: "group", id: "root", type: "sequence", children: [
      { kind: "setlist", id: "nested", setlistId: "child" }, { kind: "composer", id: "blue-step", composerId: "blue" },
    ] };
    const child: SetlistNode = { kind: "group", id: "child", type: "sequence", children: [
      { kind: "setlist", id: "cycle", setlistId: "child" }, { kind: "composer", id: "red-step", composerId: "red" },
    ] };
    const lookups = { pathById: (id: string) => id === "blue" ? blue : id === "red" ? red : undefined,
      setlistRoot: (id: string) => id === "child" ? child : undefined };
    expect(firstAutoPath(root, lookups)).toBe(red);
    expect(autoPreviewAlliance(root, lookups)).toBe("red");
  });

  it.each(["rotational", "mirror"] as const)("moves a %s plan's samples as the path's waypoints move, and back", (symmetry) => {
    const source = path("red", "red");
    const geometry = { fieldLen: 16, fieldWid: 8, fieldCenter: [7, 3] as const, symmetry };
    const plan: PlanResult = { samples: new Float64Array([0, 1, 2, 0.25, 0, 1.5, 3, 4, 1, 2.5]), stride: 5, count: 2, duration: 1.5 };
    const moved = planInAlliance(plan, "red", "blue", geometry);
    const waypoints = pathInAlliance(source, "blue", geometry).waypoints;
    expect([moved.samples[1], moved.samples[2]]).toEqual([waypoints[0].x, waypoints[0].y]);
    expect([moved.samples[6], moved.samples[7]]).toEqual([waypoints[1].x, waypoints[1].y]);
    expect(moved.samples[3]).toBeCloseTo((waypoints[0].heading as { fixedRad: number }).fixedRad);
    // times, speeds and the stored plan stay.
    expect([moved.samples[0], moved.samples[4], moved.samples[5], moved.samples[9], moved.duration]).toEqual([0, 0, 1.5, 2.5, 1.5]);
    expect(plan.samples[1]).toBe(1);
    const back = planInAlliance(moved, "blue", "red", geometry);
    back.samples.forEach((value, index) => expect(value).toBeCloseTo(plan.samples[index]));
    expect(planInAlliance(plan, "red", "red", geometry)).toBe(plan);
    expect(planInAlliance(plan, "red", "neutral", geometry)).toBe(plan);
  });
});

describe("mirrored headings: tests/fixtures/api/mirroredHeadings.json", () => {
  const view = new DataView(new ArrayBuffer(8));
  const fromBits = (hex: string): number => { view.setBigUint64(0, BigInt(`0x${hex}`)); return view.getFloat64(0); };
  const fixture = JSON.parse(readFileSync(resolve(repoRoot, "tests/fixtures/api/mirroredHeadings.json"), "utf8")) as {
    cases: { symmetry: 0 | 1; headingBits: string; flippedBits: string }[];
  };
  const geometry = (symmetry: 0 | 1) => ({ fieldLen: 16, fieldWid: 8, symmetry: symmetry === 1 ? "mirror" as const : "rotational" as const });

  it("flips every shared case to the bits the core and the libraries return", () => {
    expect(fixture.cases.length).toBeGreaterThan(0);
    for (const c of fixture.cases) {
      const flipped = headingInAlliance(fromBits(c.headingBits), "blue", "red", geometry(c.symmetry));
      view.setFloat64(0, flipped);
      expect(view.getBigUint64(0).toString(16).padStart(16, "0")).toBe(c.flippedBits);
    }
  });

  it("wraps as the core does", () => {
    expect(wrapPi(0.1)).toBe(0.1);
    expect(wrapPi(Math.PI)).toBe(Math.PI);
    expect(wrapPi(-Math.PI)).toBe(-Math.PI);
    expect(wrapPi(3 * Math.PI / 2)).toBeCloseTo(-Math.PI / 2, 15);
    expect(wrapPi(NaN)).toBeNaN();
    expect(wrapPi(Infinity)).toBeNaN();
  });
});
