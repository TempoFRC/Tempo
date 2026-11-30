import { QuantityError } from "../../units/measurements";
import { readFileSync } from "node:fs";
import { resolve } from "node:path";
import { beforeAll, expect, test } from "vitest";
import { generatePathCode } from "../../code/codegen";
import { parsePathCode } from "../../code/lowerComposer";
import { buildRoutedPlanRequest } from "../../planner/buildRoutedPlanRequest";
import { PREVIEW_STRIDE } from "../../planner/types";
import { wasmPackageDir } from "../../test/paths";
import type { PathProject } from "../../workspace/projectStore";
import { parsePackToml } from "../packs/toml/parseToml";
import { mirrorPath } from "./mirrorPath";

const TOML = `[meta]
name = "Crossing reflection"
year = 2026
version = 1
[field]
lengthM = 16
widthM = 8
origin = "alwaysBlue"
symmetry = "rotational"
[[terrain]]
id = "bumpLeft"
shape = "rectangle"
minM = [4, 5]
maxM = [5, 7]
mirrorH = "bumpRight"
`;
const pack = parsePackToml(TOML);

beforeAll(async () => {
  const generated = await import("@pkg/wasm.js");
  generated.initSync({ module: readFileSync(resolve(wasmPackageDir, "wasm_bg.wasm")) });
});

function crossingPath(origin: "blue" | "red"): PathProject {
  const blue = origin === "blue";
  return {
    id: "crossing", name: "Crossing", createdAt: 0, updatedAt: 0,
    fieldLen: 16, fieldWid: 8, maxV: 2, maxA: 2, maxC: 2, origin,
    waypoints: [
      { x: blue ? 3 : 13, y: blue ? 5.7 : 2.3, heading: { fixedRad: 0.2 } },
      { x: blue ? 6 : 10, y: blue ? 6.3 : 1.7, heading: { fixedRad: 0.4 },
        crossings: [{ terrainId: "bumpLeft", allowanceM: 0,
          target: { xM: blue ? 4.5 : 11.5, yM: blue ? 6 : 2, headingRad: 0.3 },
        }],
      },
    ],
  };
}

test.each(["blue", "red"] as const)("%s crossings plan through the reflected terrain on the same alliance", async (origin) => {
  const original = crossingPath(origin);
  const mirrored = mirrorPath(original, pack);
  expect(mirrored.origin).toBe(origin);
  expect(mirrored.waypoints[1].crossings?.[0]).toMatchObject({ terrainId: "bumpRight",
    target: { xM: origin === "blue" ? 4.5 : 11.5, yM: origin === "blue" ? 2 : 6, headingRad: -0.3 },
  });

  const generated = await import("@pkg/wasm.js");
  const handle = new generated.PackHandle(TOML, 0.15);
  try {
    for (const path of [original, mirrored]) {
      const request = buildRoutedPlanRequest(path, 1200);
      const samples = generated.plan_preview_routed(handle, JSON.stringify(request));
      expect(samples.length).toBeGreaterThan(PREVIEW_STRIDE);
      expect(samples.length % PREVIEW_STRIDE).toBe(0);
      expect([...samples].every(Number.isFinite)).toBe(true);
      const target = path.waypoints[1].crossings![0].target!;
      let nearest = Infinity;
      for (let i = 0; i < samples.length; i += PREVIEW_STRIDE) {
        nearest = Math.min(nearest, Math.hypot(samples[i + 1] - target.xM, samples[i + 2] - target.yM));
      }
      expect(nearest).toBeLessThan(0.01);
      expect(samples[1]).toBeCloseTo(path.waypoints[0].x, 6);
      expect(samples[2]).toBeCloseTo(path.waypoints[0].y, 6);
      const last = samples.length - PREVIEW_STRIDE;
      expect(samples[last + 1]).toBeCloseTo(path.waypoints[1].x, 6);
      expect(samples[last + 2]).toBeCloseTo(path.waypoints[1].y, 6);
      expect(samples[last + 3]).toBeCloseTo(path === original ? 0.4 : -0.4, 6);
      expect(samples[last]).toBeGreaterThan(0);
    }
  } finally {
    handle.free();
  }
});

test.each(["java", "python", "cpp"] as const)("%s source round-trips mirrored geometry and crossing intent", (language) => {
  for (const origin of ["blue", "red"] as const) {
    const original = crossingPath(origin);
    original.waypoints[1].keepIn = { kind: "rect", minX: 0.5, minY: 0.5, maxX: 15.5, maxY: 7 };
    original.avoidZones = [{ kind: "circle", cx: 8, cy: 1, r: 0.2 }];
    original.rotTargets = [{ id: "angle", kind: "angle", segment: 1, at: 0.2, rad: 30 * (Math.PI / 180) },
      { id: "aim", segment: 1, at: 0.8, kind: "aim", until: 1, aimX: 8, aimY: 3 }];
    const mirrored = mirrorPath(original, pack);
    const code = generatePathCode(mirrored, language);
    const parsed = parsePathCode(code, language, {
      current: { ...mirrored, waypoints: [], rotTargets: [], avoidZones: [] }, effects: new Map(),
    });
    expect(parsed.ok, JSON.stringify(parsed)).toBe(true);
    if (!parsed.ok) throw new QuantityError(parsed.message);
    expect(parsed.doc.origin).toBe(origin);
    expect(parsed.doc.waypoints).toHaveLength(mirrored.waypoints.length);
    parsed.doc.waypoints.forEach((waypoint, index) => {
      expect(waypoint.x).toBeCloseTo(mirrored.waypoints[index].x, 6);
      expect(waypoint.y).toBeCloseTo(mirrored.waypoints[index].y, 6);
      expect(waypoint.heading).toEqual(mirrored.waypoints[index].heading);
    });
    expect(parsed.doc.waypoints[1].crossings).toEqual(mirrored.waypoints[1].crossings);
    expect(parsed.doc.waypoints[1].keepIn).toEqual(mirrored.waypoints[1].keepIn);
    expect(parsed.doc.avoidZones).toEqual(mirrored.avoidZones);
    expect(parsed.doc.rotTargets).toHaveLength(2);
    expect(parsed.doc.rotTargets?.[0]).toMatchObject({ kind: "angle", rad: expect.closeTo(-Math.PI / 6, 4) });
    expect(parsed.doc.rotTargets?.[1]).toMatchObject({ segment: 1, at: 0.8, kind: "aim", until: 1, aimX: 8, aimY: 5 });
  }
});
