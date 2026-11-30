import { describe, expect, it } from "vitest";
import type { GamePack } from "../packs/packStore";
import type { WaypointPose } from "../poses/poseStore";
import { PRESETS } from "../packs/presets";
import { eligibleCrossingPoses, targetInsideTerrain, targetOnFartherCopy, terrainCenter } from "./terrainCrossingTargets";

const pack: GamePack = {
  id: "field", name: "Field", year: 2026, version: 1, fieldLen: 16, fieldWid: 8,
  origin: "alwaysBlue", symmetry: "rotational", createdAt: 0, updatedAt: 0,
  shapes: [{ id: "bump", bucket: "terrain", alliance: "blue", geom: { kind: "rect", minM: [3, 1], maxM: [5, 3] } }],
};
const pose = (id: string, x: number, y: number): WaypointPose => ({ id, name: id, kind: "waypoint", x, y, headingRad: 2, createdAt: 0, updatedAt: 0 });

describe("crossing target eligibility", () => {
  it("resolves mirrorH centers and poses on both alliances without including the source terrain", () => {
    const mirrored: GamePack = { ...pack, shapes: [{ ...pack.shapes[0], mirrorH: "otherBump" }] };
    const poses = [pose("blue", 4, 6), pose("red", 12, 2), pose("source", 4, 2), pose("gap", 8, 4)];
    expect(eligibleCrossingPoses(mirrored, "otherBump", poses).map((p) => p.id)).toEqual(["blue", "red"]);
    expect(terrainCenter(mirrored, "otherBump", { x: 3, y: 6 }, { x: 3, y: 6 })).toEqual({ xM: 4, yM: 6 });
    expect(terrainCenter(mirrored, "otherBump", { x: 13, y: 2 }, { x: 13, y: 2 })).toEqual({ xM: 12, yM: 2 });
    expect(targetInsideTerrain(mirrored, "otherBump", { xM: 4, yM: 2 })).toBe(false);
  });

  it("keeps mirrorH when alliance mirroring is disabled", () => {
    for (const mirrored of [
      { ...pack, symmetry: "none" as const, shapes: [{ ...pack.shapes[0], mirrorH: "otherBump" }] },
      { ...pack, shapes: [{ ...pack.shapes[0], mirrorH: "otherBump", mirror: false }] },
    ]) {
      const poses = [pose("blue", 4, 6), pose("red", 12, 2), pose("source", 4, 2)];
      expect(eligibleCrossingPoses(mirrored, "otherBump", poses).map((p) => p.id)).toEqual(["blue"]);
    }
  });

  it("uses explicit red geometry for a generated name without removing its blue copy", () => {
    const mirrored: GamePack = { ...pack, shapes: [
      { ...pack.shapes[0], mirrorH: "otherBump" },
      { id: "otherBump", bucket: "terrain", alliance: "red", geom: { kind: "circle", centerM: [10, 2], radiusM: 0.5 } },
    ] };
    expect(eligibleCrossingPoses(mirrored, "otherBump", [pose("blue", 4, 6), pose("red", 10, 2), pose("derived", 12, 2)])
      .map((p) => p.id)).toEqual(["blue", "red"]);
  });

  it("offers poses on authored and mirrored terrain, without accepting the gap between copies", () => {
    const poses = [pose("blue", 4, 2), pose("red", 12, 6), pose("gap", 8, 4)];
    expect(eligibleCrossingPoses(pack, "bump", poses).map((p) => p.id)).toEqual(["blue", "red"]);
    expect(eligibleCrossingPoses(pack, "missing", poses)).toEqual([]);
    expect(terrainCenter(pack, "bump", { x: 14, y: 6 }, { x: 14, y: 6 })).toEqual({ xM: 12, yM: 6 });
  });

  it("uses the true polygon instead of its bounding box", () => {
    const triangle: GamePack = { ...pack, symmetry: "none", shapes: [{ ...pack.shapes[0], geom: { kind: "poly", verticesM: [[0, 0], [4, 0], [0, 4]] } }] };
    expect(targetInsideTerrain(triangle, "bump", { xM: 3, yM: 3 })).toBe(false);
    expect(targetInsideTerrain(triangle, "bump", { xM: 1, yM: 1 })).toBe(true);
  });

  it("does not offer a concave polygon's exterior centroid as a center", () => {
    const concave: GamePack = { ...pack, symmetry: "none", shapes: [{ ...pack.shapes[0], geom: { kind: "poly", verticesM: [[0, 0], [4, 0], [4, 1], [1, 1], [1, 4], [0, 4]] } }] };
    expect(terrainCenter(concave, "bump", { x: 0, y: 0 }, { x: 0, y: 0 })).toBeUndefined();
  });

  it("respects mirror:false and mirror symmetry's unchanged y coordinate", () => {
    expect(eligibleCrossingPoses({ ...pack, symmetry: "mirror" }, "bump", [pose("red", 12, 2)]).map((p) => p.id)).toEqual(["red"]);
    expect(eligibleCrossingPoses({ ...pack, shapes: [{ ...pack.shapes[0], mirror: false }] }, "bump", [pose("red", 12, 6)])).toEqual([]);
  });

  it("uses an explicit red shape instead of the derived copy", () => {
    const overridden: GamePack = { ...pack, shapes: [pack.shapes[0], {
      ...pack.shapes[0], alliance: "red", geom: { kind: "circle", centerM: [10, 6], radiusM: 0.5 },
    }] };
    const poses = [pose("blue", 4, 2), pose("red", 10, 6), pose("derived", 12, 6), pose("reverse", 6, 2)];
    expect(eligibleCrossingPoses(overridden, "bump", poses).map((p) => p.id)).toEqual(["blue", "red"]);
    expect(terrainCenter(overridden, "bump", { x: 14, y: 6 }, { x: 14, y: 6 })).toEqual({ xM: 10, yM: 6 });
  });

  it("does not derive a blue copy from an authored red shape", () => {
    const redOnly: GamePack = { ...pack, shapes: [{ ...pack.shapes[0], alliance: "red" }] };
    expect(eligibleCrossingPoses(redOnly, "bump", [pose("red", 4, 2), pose("derived", 12, 6)]).map((p) => p.id)).toEqual(["red"]);
  });

  it("centers on the REBUILT bump copy the leg drives through, not the copy nearest its start", () => {
    const rebuilt = PRESETS.find((p) => p.name === "REBUILT 2026")!;
    const from = { x: 10.276, y: 5.553 }, to = { x: 3.419, y: 2.612 };
    const center = terrainCenter(rebuilt, "bumpRight", from, to)!;
    expect(center.xM).toBeCloseTo(4.6255, 3);
    expect(center.yM).toBeCloseTo(2.51, 2);
    expect(targetOnFartherCopy(rebuilt, "bumpRight", center, from, to)).toBe(false);
    expect(targetOnFartherCopy(rebuilt, "bumpRight", { xM: 11.916, yM: 5.559 }, from, to)).toBe(true);
  });

  it("orders copies the leg passes through by distance along the leg", () => {
    expect(terrainCenter(pack, "bump", { x: 0, y: 2 }, { x: 16, y: 6 })).toEqual({ xM: 4, yM: 2 });
    expect(terrainCenter(pack, "bump", { x: 16, y: 6 }, { x: 0, y: 2 })).toEqual({ xM: 12, yM: 6 });
    expect(targetOnFartherCopy(pack, "bump", { xM: 12, yM: 6 }, { x: 0, y: 2 }, { x: 16, y: 6 })).toBe(false);
    expect(terrainCenter(pack, "bump", { x: 1, y: 7 }, { x: 15, y: 1 })).toEqual({ xM: 4, yM: 2 });
    expect(targetOnFartherCopy(pack, "bump", { xM: 12, yM: 6 }, { x: 1, y: 7 }, { x: 15, y: 1 })).toBe(false);
  });
});
