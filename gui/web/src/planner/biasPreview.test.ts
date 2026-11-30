// a waypoint's bias against the real wasm pipeline: the routed and the plain
// preview both pass through the waypoint along the bias direction, and the
// waypoint itself stays where it is.
import { beforeAll, describe, expect, test } from "vitest";
import { readFileSync } from "node:fs";
import { resolve } from "node:path";
import { repoRoot, wasmPackageDir } from "../test/paths";
import { buildRoutedPlanRequest } from "./buildRoutedPlanRequest";
import { buildPlanRequest } from "./buildPlanRequest";
import type { Waypoint } from "../features/paths/pathEditorStore";
import { legPoint, previewLegs } from "../features/paths/biasPreview";

const PACK = `[meta]\nname = "Preview"\nyear = 0\nversion = 1\n[field]\nlengthM = 128\nwidthM = 128\norigin = "fieldCenter"\nsymmetry = "rotational"`;
const route = (bias?: Waypoint["bias"], startBias?: Waypoint["bias"]): Waypoint[] => [
  { x: 0, y: 0, heading: { fixedRad: 0 }, ...(startBias ? { bias: startBias } : {}) },
  { x: 4, y: 0, heading: "any", ...(bias ? { bias } : {}) },
  { x: 8, y: 0, heading: "any" },
];
const limits = { maxV: 3, maxA: 3, maxC: 8, angularLimits: { maxAngularVelocityRadS: 0, maxAngularAccelerationRadS2: 0 } };

/** the largest |y| the samples reach. */
function peak(samples: Float64Array, stride: number): number {
  let most = 0;
  for (let i = 0; i < samples.length / stride; i++) most = Math.max(most, Math.abs(samples[i * stride + 2]));
  return most;
}

/** the largest |y| the editor's Bezier preview of the legs beside waypoint 1 reaches. */
function previewPeak(waypoints: Waypoint[]): number {
  let most = 0;
  for (const leg of previewLegs(waypoints, 1)) for (let i = 0; i <= 300; i++) most = Math.max(most, Math.abs(legPoint(leg, i / 300).y));
  return most;
}

/** the travel direction where the samples pass nearest (x, y), and how near they pass. */
function directionAt(samples: Float64Array, stride: number, x: number, y: number): { miss: number; direction: number } {
  const count = samples.length / stride;
  let best = 0, miss = Infinity;
  for (let i = 0; i < count; i++) {
    const d = Math.hypot(samples[i * stride + 1] - x, samples[i * stride + 2] - y);
    if (d < miss) { miss = d; best = i; }
  }
  const a = Math.max(0, best - 1), b = Math.min(count - 1, best + 1);
  return { miss, direction: Math.atan2(samples[b * stride + 2] - samples[a * stride + 2], samples[b * stride + 1] - samples[a * stride + 1]) };
}

describe("bias in the preview (real wasm)", () => {
  let wasm: typeof import("@pkg/wasm.js");
  beforeAll(async () => {
    wasm = await import("@pkg/wasm.js");
    wasm.initSync({ module: readFileSync(resolve(wasmPackageDir, "wasm_bg.wasm")) });
  });

  test("the routed preview crosses the waypoint along its bias", () => {
    const pack = new wasm.PackHandle(PACK, 0.5);
    try {
      const plan = (bias?: Waypoint["bias"]) => {
        const result = wasm.plan_preview_routed_with_waypoints(pack, JSON.stringify(buildRoutedPlanRequest({ waypoints: route(bias), ...limits })));
        const samples = result.take_samples();
        result.free();
        return samples;
      };
      const straight = directionAt(plan(), 5, 4, 0);
      expect(straight.direction).toBeCloseTo(0, 2);
      const biased = directionAt(plan({ dirRad: Math.PI / 4, reachM: 2 }), 5, 4, 0);
      expect(biased.miss).toBeLessThan(0.05);
      expect(Math.abs(biased.direction - Math.PI / 4)).toBeLessThan(0.1);
    } finally { pack.free(); }
  });

  test("the plain preview reads the bias as that waypoint's tangent", () => {
    const plan = (bias?: Waypoint["bias"]) => {
      const r = buildPlanRequest({ waypoints: route(bias), maxV: 3, maxA: 3, maxC: 8 });
      return wasm.plan_preview(new Float64Array(r.xs), new Float64Array(r.ys), r.maxV, r.maxA, r.maxC, r.samples, new Uint8Array(r.modes),
        new Float64Array(r.tx), new Float64Array(r.ty), r.startHeadingRad, r.startVel, r.endVel, r.drivetrain, r.trackM,
        new Uint32Array(r.kfSeg), new Float64Array(r.kfAt), new Float64Array(r.kfAngle), new Float64Array(r.kfTurn),
        new Uint8Array(r.kfIsFacing), new Float64Array(r.kfAimX), new Float64Array(r.kfAimY));
    };
    const biased = directionAt(plan({ dirRad: -Math.PI / 4, reachM: 2 }), 5, 4, 0);
    expect(biased.miss).toBeLessThan(0.05);
    expect(Math.abs(biased.direction + Math.PI / 4)).toBeLessThan(0.1);
  });
  test("a handle's tip is the curve's control point: the routed preview peaks where the editor's Bezier does", () => {
    const pack = new wasm.PackHandle(PACK, 0.5);
    try {
      for (const reachM of [0.5, 1, 2]) {
        const waypoints = route({ dirRad: Math.PI / 2, reachM });
        const result = wasm.plan_preview_routed_with_waypoints(pack, JSON.stringify(buildRoutedPlanRequest({ waypoints, ...limits })));
        const samples = result.take_samples();
        result.free();
        // two cubic legs whose inner control points sit one reach off the line peak 4/9 of the reach off it
        expect(previewPeak(waypoints)).toBeCloseTo(4 / 9 * reachM, 3);
        expect(Math.abs(peak(samples, 5) - previewPeak(waypoints))).toBeLessThan(0.03);
      }
    } finally { pack.free(); }
  });

  test("a start bias sets the direction the routed preview leaves the start", () => {
    const pack = new wasm.PackHandle(PACK, 0.5);
    try {
      const request = buildRoutedPlanRequest({ waypoints: route(undefined, { dirRad: Math.PI / 4, reachM: 1 }), ...limits });
      expect(request.start.bias![0]).toBeCloseTo(Math.SQRT1_2, 12);
      const result = wasm.plan_preview_routed_with_waypoints(pack, JSON.stringify(request));
      const samples = result.take_samples();
      result.free();
      const leaving = directionAt(samples, 5, 0, 0);
      expect(leaving.miss).toBeLessThan(1e-6);
      expect(Math.abs(leaving.direction - Math.PI / 4)).toBeLessThan(0.1);
    } finally { pack.free(); }
  });

  test("the plain preview peaks where the editor's Bezier does", () => {
    const waypoints = route({ dirRad: Math.PI / 2, reachM: 1 });
    const r = buildPlanRequest({ waypoints, maxV: 3, maxA: 3, maxC: 8 });
    const samples = wasm.plan_preview(new Float64Array(r.xs), new Float64Array(r.ys), r.maxV, r.maxA, r.maxC, r.samples, new Uint8Array(r.modes),
      new Float64Array(r.tx), new Float64Array(r.ty), r.startHeadingRad, r.startVel, r.endVel, r.drivetrain, r.trackM,
      new Uint32Array(r.kfSeg), new Float64Array(r.kfAt), new Float64Array(r.kfAngle), new Float64Array(r.kfTurn),
      new Uint8Array(r.kfIsFacing), new Float64Array(r.kfAimX), new Float64Array(r.kfAimY));
    expect(Math.abs(peak(samples, 5) - previewPeak(waypoints))).toBeLessThan(0.03);
  });
  test("the routed preview reports the reach it used by waypoint, start first", () => {
    const pack = new wasm.PackHandle(PACK, 0.5);
    try {
      const request = buildRoutedPlanRequest({ waypoints: route({ dirRad: Math.PI / 2, reachM: 0.75 }, { dirRad: 0, reachM: 0.5 }), ...limits });
      const result = wasm.plan_preview_routed_with_waypoints(pack, JSON.stringify(request));
      const reaches = Array.from(result.take_bias_reaches());
      const reasons = result.take_bias_reasons();
      result.free();
      // nothing used less, so no reason anywhere
      expect(reasons).toEqual(["", "", ""]);
      // an open field keeps every bias whole; the last waypoint has none
      expect(reaches.slice(0, 2)).toEqual([0.5, 0.75]);
      expect(reaches[2]).toBeNaN();
    } finally { pack.free(); }
  });
  test("each side of a bias is judged against the leg it shapes: the next leg's detour never shortens the leaving side", () => {
    // REBUILT 2026: right of the lower trench, biased up and to the right; the leg after the
    // next waypoint routes around the upper trench
    const rebuilt = readFileSync(resolve(repoRoot, "assets/fields/rebuilt-2026.toml"), "utf8");
    const pack = new wasm.PackHandle(rebuilt, 0.41);
    try {
      const dir = 71.6 * Math.PI / 180;
      const waypoints: Waypoint[] = [
        { x: 2.5, y: 1.2, heading: { fixedRad: 0 } },
        { x: 5.7, y: 1.3, heading: "any", bias: { dirRad: dir, reachM: 1.6 } },
        { x: 5.6, y: 7.0, heading: "any" },
        { x: 3.4, y: 6.4, heading: "any" },
      ];
      const result = wasm.plan_preview_routed_with_waypoints(pack, JSON.stringify(buildRoutedPlanRequest({ waypoints, ...limits })));
      const sides = Array.from(result.take_bias_side_reaches());
      const reasons = result.take_bias_side_reasons();
      result.free();
      expect(sides[3]).toBeCloseTo(1.6, 9);
      expect(reasons[3]).toBe("");
    } finally { pack.free(); }
  });
});
