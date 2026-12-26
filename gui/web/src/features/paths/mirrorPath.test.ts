import { describe, expect, it } from "vitest";
import type { PathProject } from "../../workspace/projectStore";
import type { GamePack, Geom, PackShape } from "../packs/packStore";
import { mirrorPath, mirrorWaypoints } from "./mirrorPath";

const path = (overrides: Partial<PathProject> = {}): PathProject => ({
  id: "path", name: "Path", createdAt: 0, updatedAt: 0, fieldLen: 16, fieldWid: 8,
  maxV: 5, maxA: 9, maxC: 11, origin: "blue", resetOdometry: true,
  waypoints: [{ id: "start", x: 1, y: 1, heading: { fixedRad: 0.4 } }, { id: "end", x: 6, y: 3, heading: "any" }],
  ...overrides,
});
const pack = (shapes: PackShape[] = [], overrides: Partial<GamePack> = {}): GamePack => ({
  id: "pack", name: "Pack", year: 2026, version: 1, createdAt: 0, updatedAt: 0,
  fieldLen: 16, fieldWid: 8, origin: "alwaysBlue", symmetry: "rotational", shapes, ...overrides,
});
const terrain = (overrides: Partial<PackShape> = {}): PackShape => ({
  id: "left", bucket: "terrain", alliance: "blue", mirrorH: "right",
  geom: { kind: "rect", minM: [4, 5], maxM: [5, 7] }, ...overrides,
});

describe("mirrorWaypoints", () => {
  it.each(["blue", "red", "neutral"] as const)("reflects one %s pose without changing the other waypoint or path settings", (origin) => {
    const original = path({ origin, codeName: "score", thumb: { samples: [0, 1, 1, 0, 0] } });
    const before = structuredClone(original);
    const mirrored = mirrorWaypoints(original, [0]);
    expect(mirrored).toEqual({ ...original, thumb: null,
      waypoints: [{ ...original.waypoints[0], y: 7, heading: { fixedRad: -0.4 } }, original.waypoints[1]],
    });
    expect(mirrored.waypoints[1]).toBe(original.waypoints[1]);
    expect(original).toEqual(before);
  });

  it("reflects selected fixed, facing and held headings", () => {
    const original = path({ waypoints: [
      { x: 1, y: 1, heading: { fixedRad: 0 } },
      { x: 2, y: 2, heading: { fixedRad: Math.PI } },
      { x: 3, y: 3, heading: { facePoint: { x: 8, y: 6 } } },
      { x: 4, y: 4, heading: "any" },
      { x: 5, y: 5, heading: { facePoint: { x: 2, y: 3 } } },
    ] });
    const mirrored = mirrorWaypoints(original, [3, 1, 2, 0]);
    expect(mirrored.waypoints).toEqual([
      { x: 1, y: 7, heading: { fixedRad: 0 } },
      { x: 2, y: 6, heading: { fixedRad: -Math.PI } },
      { x: 3, y: 5, heading: { facePoint: { x: 8, y: 2 } } },
      { x: 4, y: 4, heading: "any" },
      original.waypoints[4],
    ]);
    expect(mirrored.waypoints[4]).toBe(original.waypoints[4]);
    expect(original.waypoints[2].heading).toEqual({ facePoint: { x: 8, y: 6 } });
  });

  it("detaches only selected saved poses, including repeated references", () => {
    const original = path({ waypoints: [
      { x: 1, y: 2, heading: "any", poseId: "shared" },
      { x: 1, y: 2, heading: "any", poseId: "shared" },
      { x: 3, y: 4, heading: "any" },
      { x: 5, y: 6, heading: "any", poseId: null },
    ] });
    const mirrored = mirrorWaypoints(original, [0, 2, 3]);
    expect(mirrored.waypoints.map((waypoint) => waypoint.poseId)).toEqual([null, "shared", undefined, null]);
    expect(mirrored.waypoints[1]).toBe(original.waypoints[1]);
    expect(mirrored.waypoints[2]).not.toHaveProperty("poseId");
    expect(original.waypoints[0].poseId).toBe("shared");
  });

  it("preserves leg rules, terrain targets, events, extensions and all path-wide geometry by reference", () => {
    const original = path({
      avoidZones: [{ kind: "zone", id: "unknownZone" }], disableZones: ["unknownDisabled"], enableZones: ["unknownEnabled"],
      rotTargets: [{ id: "aim", segment: 1, at: 0.3, kind: "aim", until: 1, aimX: 2, aimY: 3 }],
      constraintZones: [{ id: "slow", name: "Slow", startT: 0.2, endT: 0.7, maxVel: 2, maxAccel: 4, maxAngVel: 3 }],
      waypoints: [
        { x: 1, y: 2, heading: "any", curve: "straight", maxVel: 4, maxAccel: 7, maxCentripetal: 9, endVel: 2,
          junction: { type: "wait", seconds: 0.3 }, timeout: 2, until: "Ready", failCase: { timeoutSec: 1, command: "Recover" },
          tolerance: { transM: 0.04, rotRad: 3 * (Math.PI / 180) }, events: [{ id: "deploy", name: "Deploy", phase: "at", fraction: 0.6 }],
          extensionMode: "custom", extension: { frontM: 0.1, backM: 0.2, leftM: 0.3, rightM: 0.4 },
          keepIn: { kind: "near", id: "unknownRegion", distM: 1 },
          crossings: [{ terrainId: "unknownTerrain", allowanceM: 0.4,
            target: { xM: 4, yM: 5, headingRad: 0.7, poseId: "savedTarget", usePoseHeading: true } }],
        },
        { x: 3, y: 4, heading: "any", keepIn: { kind: "zone", id: "anotherUnknownZone" } },
      ],
    });
    const mirrored = mirrorWaypoints(original, [0]);
    expect(mirrored).toEqual({ ...original, thumb: null, waypoints: [{ ...original.waypoints[0], y: 6 }, original.waypoints[1]] });
    for (const key of ["avoidZones", "disableZones", "enableZones", "rotTargets", "constraintZones"] as const) {
      expect(mirrored[key]).toBe(original[key]);
    }
    for (const key of ["crossings", "keepIn", "events", "extension", "junction", "failCase", "tolerance"] as const) {
      expect(mirrored.waypoints[0][key]).toBe(original.waypoints[0][key]);
    }
    expect(mirrorWaypoints(original, [0], pack())).toEqual(mirrored);
  });

  it("ignores duplicate, non-integer and out-of-bounds indices", () => {
    const original = path();
    expect(mirrorWaypoints(original, [1, -1, 1, 0.5, Number.NaN, Number.POSITIVE_INFINITY, 2]))
      .toEqual(mirrorWaypoints(original, [1]));
  });

  it.each([{ indices: [] }, { indices: [-1, 2, 0.5, Number.NaN, Number.POSITIVE_INFINITY] }])("returns the original path for an empty valid selection: $indices", ({ indices }) => {
    const original = path({ fieldWid: Number.NaN, thumb: { samples: [0, 1, 1, 0, 0] } });
    expect(mirrorWaypoints(original, indices)).toBe(original);
  });

  it("returns the original empty path", () => {
    const original = path({ waypoints: [] });
    expect(mirrorWaypoints(original, [0])).toBe(original);
  });

  it("uses the pack width or explicit center for selected poses and facing points", () => {
    const original = path({ waypoints: [{ x: 1, y: 2, heading: { facePoint: { x: 3, y: 4 } } }] });
    expect(mirrorWaypoints(original, [0], pack([], { fieldWid: 10 })).waypoints[0])
      .toEqual({ x: 1, y: 8, heading: { facePoint: { x: 3, y: 6 } } });
    expect(mirrorWaypoints(original, [0], pack([], { fieldCenter: [20, 12] })).waypoints[0])
      .toEqual({ x: 1, y: 22, heading: { facePoint: { x: 3, y: 20 } } });
    expect(mirrorWaypoints(original, [0], pack([], { origin: "fieldCenter", fieldCenter: [20, 12] })).waypoints[0])
      .toEqual({ x: 1, y: -2, heading: { facePoint: { x: 3, y: -4 } } });
  });

  it("restores selected geometry after two reflections without reattaching saved poses", () => {
    const original = path({ waypoints: [
      { x: 1, y: 2, heading: { fixedRad: 0.4 }, poseId: "saved" },
      { x: 3, y: 4, heading: { facePoint: { x: 5, y: 6 } } },
    ] });
    const mirrored = mirrorWaypoints(mirrorWaypoints(original, [0, 1]), [0, 1]);
    expect(mirrored).toEqual({ ...original, thumb: null, waypoints: [{ ...original.waypoints[0], poseId: null }, original.waypoints[1]] });
  });

  it("rejects nonfinite field centers before changing a selected pose", () => {
    const original = path();
    expect(() => mirrorWaypoints(original, [0], pack([], { fieldCenter: [0, Number.NaN] })))
      .toThrow(/field center must be finite/);
    expect(original.waypoints[0].y).toBe(1);
  });
});

describe("mirrorPath", () => {
  it.each(["blue", "red", "neutral"] as const)("reflects %s paths without changing alliance or path identity", (origin) => {
    const original = path({ origin, codeName: "score", folder: "Autos", thumb: { samples: [0, 1, 1, 0, 0] } });
    const before = structuredClone(original);
    const mirrored = mirrorPath(original);
    expect(mirrored).toMatchObject({ id: original.id, name: original.name, codeName: "score", folder: "Autos", origin,
      resetOdometry: true, maxV: 5, maxA: 9, maxC: 11, thumb: null,
      waypoints: [{ id: "start", x: 1, y: 7, heading: { fixedRad: -0.4 } }, { id: "end", x: 6, y: 5, heading: "any" }],
    });
    expect(original).toEqual(before);
  });

  it("uses the active pack width and custom field center", () => {
    expect(mirrorPath(path(), pack([], { fieldWid: 10 })).waypoints[0].y).toBe(9);
    expect(mirrorPath(path(), pack([], { fieldCenter: [20, 12] })).waypoints[0].y).toBe(23);
  });

  it("uses zero for a field-center origin even when an explicit center is present", () => {
    expect(mirrorPath(path(), pack([], { origin: "fieldCenter", fieldCenter: [20, 12] })).waypoints[0].y).toBe(-1);
  });

  it("reflects headings, facing points and rotation targets without moving their progress positions", () => {
    const mirrored = mirrorPath(path({ waypoints: [
      { x: 1, y: 1, heading: { fixedRad: 0 } },
      { x: 4, y: 3, heading: { facePoint: { x: 8, y: 6 } } },
    ], rotTargets: [
      { id: "turn", kind: "angle", segment: 1, at: 0.3, rad: 270 * (Math.PI / 180), turnRateRadPerSec: 90 * (Math.PI / 180) },
      { id: "aim", segment: 1, at: 0.8, kind: "aim", until: 1, aimX: 7, aimY: 2 },
      { id: "window", segment: 1, at: 0.4, kind: "aim", until: 0.6, aimX: 0, aimY: 0, poseId: "speaker" },
    ] }));
    expect(mirrored.waypoints[0].heading).toEqual({ fixedRad: 0 });
    expect(mirrored.waypoints[1].heading).toEqual({ facePoint: { x: 8, y: 2 } });
    expect(mirrored.rotTargets).toEqual([
      { id: "turn", kind: "angle", segment: 1, at: 0.3, rad: -270 * (Math.PI / 180), turnRateRadPerSec: 90 * (Math.PI / 180) },
      { id: "aim", segment: 1, at: 0.8, kind: "aim", until: 1, aimX: 7, aimY: 6 },
      { id: "window", segment: 1, at: 0.4, kind: "aim", until: 0.6, aimX: 0, aimY: 8, poseId: null },
    ]);
  });

  it("preserves commands, body-local extensions, limits, speed zones and leg settings", () => {
    const original = path({ robotLimits: true, constraintZones: [{ id: "slow", name: "Slow", startT: 0.2, endT: 0.7, maxVel: 2, maxAccel: 4, maxAngVel: 3 }],
      waypoints: [{ x: 1, y: 2, heading: "any", curve: "straight", maxVel: 4, maxAccel: 7, maxCentripetal: 9, endVel: 2,
        junction: { type: "wait", seconds: 0.3 }, timeout: 2, until: "Ready", failCase: { timeoutSec: 1, command: "Recover" },
        tolerance: { transM: 0.04, rotRad: 3 * (Math.PI / 180) }, events: [{ id: "deploy", name: "Deploy", phase: "at", fraction: 0.6 }],
        extensionMode: "custom", extension: { frontM: 0.1, backM: 0.2, leftM: 0.3, rightM: 0.4 },
      }] });
    const mirrored = mirrorPath(original);
    expect(mirrored).toEqual({ ...original, thumb: null, waypoints: [{ ...original.waypoints[0], y: 6 }] });
  });

  it("detaches saved waypoint and terrain-target references without mutating their source", () => {
    const original = path({ waypoints: [{ x: 4.5, y: 6, heading: { fixedRad: 0.4 }, poseId: "saved", crossings: [
      { terrainId: "left", allowanceM: 0, target: { xM: 4.5, yM: 6, headingRad: 0.7, poseId: "target", usePoseHeading: true } },
    ] }] });
    const mirrored = mirrorPath(original, pack([terrain()]));
    expect(mirrored.waypoints[0].poseId).toBeNull();
    expect(mirrored.waypoints[0].crossings?.[0]).toEqual({ terrainId: "right", allowanceM: 0,
      target: { xM: 4.5, yM: 2, headingRad: -0.7, poseId: null },
    });
    expect(original.waypoints[0].poseId).toBe("saved");
    expect(original.waypoints[0].crossings?.[0].target?.usePoseHeading).toBe(true);
  });

  it("mirrors rectangles, circles, squares and per-leg keep-in areas", () => {
    const mirrored = mirrorPath(path({ avoidZones: [
      { kind: "rect", minX: 2, minY: 1, maxX: 4, maxY: 3 },
      { kind: "circle", cx: 6, cy: 2, r: 0.4 },
      { kind: "square", cx: 8, cy: 3, side: 0.8 },
    ], waypoints: [
      { x: 1, y: 1, heading: "any", keepIn: { kind: "rect", minX: 0, minY: 0, maxX: 8, maxY: 4 } },
      { x: 4, y: 2, heading: "any", keepIn: { kind: "circle", cx: 3, cy: 3, r: 2 } },
    ] }));
    expect(mirrored.avoidZones).toEqual([
      { kind: "rect", minX: 2, minY: 5, maxX: 4, maxY: 7 },
      { kind: "circle", cx: 6, cy: 6, r: 0.4 },
      { kind: "square", cx: 8, cy: 5, side: 0.8 },
    ]);
    expect(mirrored.waypoints.map((waypoint) => waypoint.keepIn)).toEqual([
      { kind: "rect", minX: 0, minY: 4, maxX: 8, maxY: 8 },
      { kind: "circle", cx: 3, cy: 5, r: 2 },
    ]);
  });

  it.each(["rotational", "mirror", "none"] as const)("resolves mirrorH terrain names in both directions with %s alliance symmetry", (symmetry) => {
    const original = path({ waypoints: [{ x: 3, y: 6, heading: "any", crossings: [{ terrainId: "left", allowanceM: 0.4 }] }] });
    const gamePack = pack([terrain()], { symmetry });
    const mirrored = mirrorPath(original, gamePack);
    expect(mirrored.waypoints[0].crossings?.[0]).toEqual({ terrainId: "right", allowanceM: 0.4 });
    expect(mirrorPath(mirrored, gamePack)).toEqual({ ...original, thumb: null });
  });

  it("reflects red-alliance targeted crossings without changing alliance", () => {
    const mirrored = mirrorPath(path({ origin: "red", waypoints: [{ x: 10, y: 2, heading: "any", crossings: [
      { terrainId: "left", allowanceM: 0, target: { xM: 11.5, yM: 2, headingRad: Math.PI / 2 } },
    ] }] }), pack([terrain()]));
    expect(mirrored.origin).toBe("red");
    expect(mirrored.waypoints[0].crossings?.[0]).toEqual({ terrainId: "right", allowanceM: 0,
      target: { xM: 11.5, yM: 6, headingRad: -Math.PI / 2 },
    });
  });

  it("matches explicit terrain geometry without guessing from names", () => {
    const mirrored = mirrorPath(path({ waypoints: [{ x: 3, y: 6, heading: "any", crossings: [{ terrainId: "upper", allowanceM: 0.4 }] }] }), pack([
      terrain({ id: "upper", mirrorH: undefined }),
      terrain({ id: "lower", mirrorH: undefined, geom: { kind: "rect", minM: [4, 1], maxM: [5, 3] } }),
    ]));
    expect(mirrored.waypoints[0].crossings?.[0].terrainId).toBe("lower");
  });

  it.each<Geom>([
    { kind: "circle", centerM: [4, 6], radiusM: 0.5 },
    { kind: "poly", verticesM: [[3, 5], [5, 5], [4, 7]] },
  ])("matches mirrored $kind terrain", (geom) => {
    const mirrored = mirrorPath(path({ waypoints: [{ x: 3, y: 6, heading: "any", crossings: [{ terrainId: "left", allowanceM: 0.4 }] }] }), pack([terrain({ geom })]));
    expect(mirrored.waypoints[0].crossings?.[0].terrainId).toBe("right");
  });

  it("recognizes polygon copies with shifted vertex order and opposite winding", () => {
    const gamePack = pack([
      terrain({ id: "upper", mirrorH: undefined, geom: { kind: "poly", verticesM: [[3, 5], [5, 5], [4, 7]] } }),
      terrain({ id: "lower", mirrorH: undefined, geom: { kind: "poly", verticesM: [[5, 3], [4, 1], [3, 3]] } }),
    ]);
    const mirrored = mirrorPath(path({ waypoints: [{ x: 2, y: 6, heading: "any", crossings: [{ terrainId: "upper", allowanceM: 0.4 }] }] }), gamePack);
    expect(mirrored.waypoints[0].crossings?.[0].terrainId).toBe("lower");
  });

  it("matches equivalent rectangular terrain authored as a closed polygon", () => {
    const mirrored = mirrorPath(path({ waypoints: [{ x: 2, y: 6, heading: "any", crossings: [{ terrainId: "upper", allowanceM: 0.4 }] }] }), pack([
      terrain({ id: "upper", mirrorH: undefined }),
      terrain({ id: "lower", mirrorH: undefined, geom: { kind: "poly", verticesM: [[4, 1], [5, 1], [5, 3], [4, 3], [4, 1]] } }),
    ]));
    expect(mirrored.waypoints[0].crossings?.[0].terrainId).toBe("lower");
  });

  it("accepts a required crossing target on a polygon edge", () => {
    const mirrored = mirrorPath(path({ waypoints: [{ x: 2, y: 6, heading: "any", crossings: [
      { terrainId: "left", allowanceM: 0, target: { xM: 4, yM: 7 } },
    ] }] }), pack([terrain({ geom: { kind: "poly", verticesM: [[3, 5], [5, 5], [4, 7]] } })]));
    expect(mirrored.waypoints[0].crossings?.[0]).toEqual({ terrainId: "right", allowanceM: 0, target: { xM: 4, yM: 1 } });
  });

  it("keeps a self-symmetric terrain name", () => {
    const mirrored = mirrorPath(path({ waypoints: [{ x: 3, y: 4, heading: "any", crossings: [{ terrainId: "center", allowanceM: 0.4 }] }] }), pack([
      terrain({ id: "center", mirrorH: undefined, geom: { kind: "rect", minM: [4, 3], maxM: [5, 5] } }),
    ]));
    expect(mirrored.waypoints[0].crossings?.[0].terrainId).toBe("center");
  });

  it("allows an exact targeted copy despite unrelated asymmetric red overrides", () => {
    const gamePack = pack([terrain(), terrain({ alliance: "red", mirrorH: undefined,
      geom: { kind: "rect", minM: [11, 1], maxM: [12, 2] } })]);
    const original = path({ waypoints: [{ x: 3, y: 6, heading: "any", crossings: [
      { terrainId: "left", allowanceM: 0, target: { xM: 4.5, yM: 6 } },
    ] }] });
    expect(mirrorPath(original, gamePack).waypoints[0].crossings?.[0].terrainId).toBe("right");
    original.waypoints[0].crossings![0] = { terrainId: "left", allowanceM: 0.4 };
    expect(() => mirrorPath(original, gamePack)).toThrow(/no matching left\/right copy/);
  });

  it("retains named zone links where their resolved bounds reflect exactly", () => {
    const mirrored = mirrorPath(path({ avoidZones: [{ kind: "zone", id: "left" }],
      waypoints: [{ x: 4, y: 6, heading: "any", keepIn: { kind: "zone", id: "right" } }],
    }), pack([terrain({ bucket: "region" })]));
    expect(mirrored.avoidZones).toEqual([{ kind: "zone", id: "right" }]);
    expect(mirrored.waypoints[0].keepIn).toEqual({ kind: "zone", id: "left" });
  });

  it("converts an unpaired named region to its exact reflected native bounds", () => {
    const mirrored = mirrorPath(path({ avoidZones: [{ kind: "zone", id: "unpaired" }],
      waypoints: [{ x: 3, y: 6, heading: "any", keepIn: { kind: "zone", id: "unpaired" } }],
    }), pack([terrain({ id: "unpaired", bucket: "region", mirrorH: undefined,
      geom: { kind: "circle", centerM: [4, 6], radiusM: 0.5 } })]));
    const reflected = { kind: "rect", minX: 3.5, minY: 1.5, maxX: 4.5, maxY: 2.5 };
    expect(mirrored.avoidZones).toEqual([reflected]);
    expect(mirrored.waypoints[0].keepIn).toEqual(reflected);
  });

  it("uses native named-element precedence when IDs overlap across buckets", () => {
    const mirrored = mirrorPath(path({ avoidZones: [{ kind: "zone", id: "left" }] }), pack([
      terrain({ bucket: "region" }),
      terrain({ bucket: "obstacle", mirrorH: undefined, geom: { kind: "rect", minM: [1, 5], maxM: [2, 6] } }),
    ]));
    expect(mirrored.avoidZones).toEqual([{ kind: "rect", minX: 1, minY: 2, maxX: 2, maxY: 3 }]);
  });

  it("mirrors named enable and disable rules without changing their order", () => {
    const gamePack = pack([terrain({ bucket: "region", region: { effect: "avoid", enabled: true } }),
      terrain({ id: "wall", mirrorH: "otherWall", bucket: "obstacle" })]);
    expect(mirrorPath(path({ enableZones: ["left", "wall"], disableZones: ["right"] }), gamePack)).toMatchObject({
      enableZones: ["right", "otherWall"], disableZones: ["left"],
    });
  });

  it.each(["alwaysBlue", "fieldCenter"] as const)("points a command's region and element conditions at their left/right copies with %s coordinates", (origin) => {
    const y = origin === "alwaysBlue" ? 6 : 2;
    const gamePack = pack([
      terrain({ id: "upper", bucket: "region", mirrorH: "lower", geom: { kind: "rect", minM: [2, y - 1], maxM: [4, y + 1] } }),
      terrain({ id: "hub", bucket: "obstacle", mirrorH: undefined, geom: { kind: "circle", centerM: [8, origin === "alwaysBlue" ? 4 : 0], radiusM: 0.5 } }),
    ], { origin });
    const events: NonNullable<PathProject["waypoints"][number]["events"]> = [
      { id: "in", name: "Intake", phase: "at", condition: { kind: "entered", name: "upper" } },
      { id: "out", name: "Stow", phase: "at", condition: { kind: "exited", name: "upper" } },
      { id: "hold", name: "Hold", phase: "during", condition: { kind: "inside", name: "upper" } },
      { id: "pass", name: "Shoot", phase: "at", condition: { kind: "passed", name: "hub" } },
      { id: "late", name: "Score", phase: "at", condition: { kind: "remaining", value: 0.4 } },
    ];
    const mirrored = mirrorPath(path({ waypoints: [{ x: 1, y, heading: { fixedRad: 0 } }, { x: 6, y, heading: "any", events }] }), gamePack);
    expect(mirrored.waypoints[1].events!.map((event) => event.condition)).toEqual([
      { kind: "entered", name: "lower" }, { kind: "exited", name: "lower" }, { kind: "inside", name: "lower" },
      { kind: "passed", name: "hub" }, { kind: "remaining", value: 0.4 },
    ]);
  });

  it("rejects a command condition on a region with no left/right copy", () => {
    const original = path({ waypoints: [{ x: 1, y: 6, heading: "any", events: [
      { id: "in", name: "Intake", phase: "at", condition: { kind: "entered", name: "left" } }] }] });
    expect(() => mirrorPath(original)).toThrow(/Load the game pack/);
    expect(() => mirrorPath(original, pack([terrain({ bucket: "region", mirrorH: undefined })]))).toThrow(/condition on 'left' has no matching left\/right copy/);
  });

  it.each(["before", "during", "after"] as const)("mirrors a %s command that keeps a condition it does not run on, with or without its copy", (phase) => {
    const original = path({ waypoints: [{ x: 1, y: 6, heading: "any", events: [
      { id: "in", name: "Intake", phase, condition: { kind: "entered", name: "left" } }] }] });
    expect(mirrorPath(original).waypoints[0].events![0].condition).toEqual({ kind: "entered", name: "left" });
    expect(mirrorPath(original, pack([terrain({ bucket: "region", mirrorH: undefined })])).waypoints[0].events![0].condition)
      .toEqual({ kind: "entered", name: "left" });
    expect(mirrorPath(original, pack([terrain({ bucket: "region" })])).waypoints[0].events![0].condition).toEqual({ kind: "entered", name: "right" });
  });

  it("restores all unlinked geometry after mirroring twice", () => {
    const original = path({ avoidZones: [{ kind: "circle", cx: 3, cy: 2, r: 0.5 }], rotTargets: [
      { id: "aim", segment: 1, at: 0.2, kind: "aim", until: 1, aimX: 6, aimY: 1 },
    ], waypoints: [{ x: 3, y: 6, heading: { fixedRad: Math.PI }, crossings: [
      { terrainId: "left", allowanceM: 0, target: { xM: 4.5, yM: 6, headingRad: -0.4 } },
    ] }] });
    const gamePack = pack([terrain()]);
    expect(mirrorPath(mirrorPath(original, gamePack), gamePack)).toEqual({ ...original, thumb: null });
  });

  it("rejects missing packs, unknown names, invalid targets and unpaired terrain", () => {
    const crossing = path({ waypoints: [{ x: 3, y: 6, heading: "any", crossings: [{ terrainId: "left", allowanceM: 0.4 }] }] });
    expect(() => mirrorPath(crossing)).toThrow(/Load the game pack/);
    expect(() => mirrorPath(crossing, pack())).toThrow(/Terrain 'left' is missing/);
    expect(() => mirrorPath(crossing, pack([terrain({ mirrorH: undefined })]))).toThrow(/no matching left\/right copy/);
    crossing.waypoints[0].crossings![0].target = { xM: 1, yM: 1 };
    expect(() => mirrorPath(crossing, pack([terrain()]))).toThrow(/target is outside 'left'/);
    expect(() => mirrorPath(path({ avoidZones: [{ kind: "zone", id: "unknown" }] }), pack())).toThrow(/Zone 'unknown' is missing/);
  });

  it("rejects unmatched rules and unsupported near-zone constraints atomically", () => {
    const original = path({ disableZones: ["left"] });
    const before = structuredClone(original);
    expect(() => mirrorPath(original, pack([terrain({ mirrorH: undefined })]))).toThrow(/Field rule 'left'/);
    expect(original).toEqual(before);
    expect(() => mirrorPath(path({ waypoints: [{ x: 1, y: 2, heading: "any", keepIn: { kind: "near", id: "left", distM: 1 } }] }), pack([terrain()])))
      .toThrow(/Change it to a rectangle/);
    expect(() => mirrorPath(path({ fieldWid: Number.NaN }))).toThrow(/field center must be finite/);
  });
});
