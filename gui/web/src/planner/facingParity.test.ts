import { readFileSync } from "node:fs";
import { resolve } from "node:path";
import { beforeAll, expect, test } from "vitest";
import * as wasm from "@pkg/wasm.js";
import { wasmPackageDir } from "../test/paths";
import { buildRoutedPlanRequest, type RoutedPlanInputs } from "./buildRoutedPlanRequest";
import { buildPlanRequest } from "./buildPlanRequest";
import { toPlanResult } from "./types";
import { withJunctionHolds } from "./junctionHolds";
import { interpAtTime } from "../canvas/path/trajectory";

beforeAll(() => wasm.initSync({ module: readFileSync(resolve(wasmPackageDir, "wasm_bg.wasm")) }));

const pack = `[meta]
name = "Facing"
year = 2026
version = 1
[field]
lengthM = 20.0
widthM = 20.0
origin = "alwaysBlue"
symmetry = "none"
`;
const path: RoutedPlanInputs = {
  waypoints: [{ x: 2, y: 2, heading: { fixedRad: 0.3 } },
    { x: 8, y: 3, heading: { facePoint: { x: 10, y: 8 } }, junction: { type: "stop" } }],
  maxV: 3, maxA: 2, maxC: 2, robotLimits: false, angularLimits: { maxAngularVelocityRadS: 0, maxAngularAccelerationRadS2: 0 },
};

function preview(input: RoutedPlanInputs, samples = 241) {
  const handle = new wasm.PackHandle(pack, 0.3);
  try { return wasm.plan_preview_routed(handle, JSON.stringify(buildRoutedPlanRequest(input, samples))); }
  finally { handle.free(); }
}

function expectBearing(samples: Float64Array, x: number, y: number) {
  for (let i = 0; i < samples.length; i += 5) {
    expect(samples[i + 3]).toBeCloseTo(Math.atan2(y - samples[i + 2], x - samples[i + 1]), 12);
  }
}

test("Face point stays aimed along the whole leg in the editor's wasm preview", () => {
  expectBearing(preview(path), 10, 8);
  expect(buildRoutedPlanRequest(path).keyframes).toEqual([{ seg: 1, at: 0, aim: [10, 8] }]);
  expect(buildPlanRequest(path).kfAt).toEqual([0]);
});

test("an intermediate Aim activates by distance progress and supersedes the whole-leg aim", () => {
  const input = { ...path, rotTargets: [{ id: "aim", segment: 1, at: 0.4, kind: "aim" as const, until: 1, aimX: 1, aimY: 8 }] };
  const samples = preview(input);
  for (let i = 0; i < samples.length; i += 5) {
    const progress = Math.hypot(samples[i + 1] - 2, samples[i + 2] - 2) / Math.hypot(6, 1);
    const x = progress >= 0.4 ? 1 : 10;
    expect(samples[i + 3]).toBeCloseTo(Math.atan2(8 - samples[i + 2], x - samples[i + 1]), 12);
  }
});

test("an aim window retires at its end and the whole-leg aim it interrupted resumes", () => {
  const input = { ...path, rotTargets: [{ id: "aim", segment: 1, at: 0.4, kind: "aim" as const, until: 0.7, aimX: 1, aimY: 8 }] };
  expect(buildRoutedPlanRequest(input).keyframes).toContainEqual({ seg: 1, at: 0.4, aim: [1, 8], until: 0.7 });
  const samples = preview(input);
  let windowed = 0, after = 0;
  for (let i = 0; i < samples.length; i += 5) {
    const progress = Math.hypot(samples[i + 1] - 2, samples[i + 2] - 2) / Math.hypot(6, 1);
    if (Math.abs(progress - 0.4) < 0.01 || Math.abs(progress - 0.7) < 0.01) continue;
    const inside = progress > 0.4 && progress < 0.7;
    if (inside) windowed++; else if (progress > 0.7) after++;
    const x = inside ? 1 : 10;
    expect(samples[i + 3]).toBeCloseTo(Math.atan2(8 - samples[i + 2], x - samples[i + 1]), 12);
  }
  expect(windowed).toBeGreaterThan(10);
  expect(after).toBeGreaterThan(10);
});

test("Keep carries the point-facing exit heading into the next leg", () => {
  const samples = preview({ ...path, waypoints: [...path.waypoints, { x: 12, y: 3, heading: "any" }] });
  let held = 0;
  for (let i = 0; i < samples.length; i += 5) {
    if (samples[i + 1] > 8) {
      expect(samples[i + 3]).toBeCloseTo(Math.atan2(5, 2), 12);
      held++;
    }
  }
  expect(held).toBeGreaterThan(20);
});

test("capped Aim samples are independent of display density", () => {
  const input: RoutedPlanInputs = { ...path,
    rotTargets: [{ id: "aim", segment: 1, at: 0.25, kind: "aim", until: 1, aimX: 5, aimY: 3, turnRateRadPerSec: 10 * (Math.PI / 180) }] };
  const sparse = preview(input, 61), dense = preview(input, 241);
  for (let i = 0; i < sparse.length / 5; i++) expect(sparse[5 * i + 3]).toBeCloseTo(dense[20 * i + 3], 12);
});

test("the free-spline preview uses the same continuous point aim", () => {
  const r = buildPlanRequest(path);
  const f = (values: number[]) => new Float64Array(values);
  const samples = wasm.plan_preview(f(r.xs), f(r.ys), r.maxV, r.maxA, r.maxC, r.samples,
    new Uint8Array(r.modes), f(r.tx), f(r.ty), r.startHeadingRad, r.startVel, r.endVel,
    r.drivetrain, r.trackM, new Uint32Array(r.kfSeg), f(r.kfAt), f(r.kfAngle), f(r.kfTurn),
    new Uint8Array(r.kfIsFacing), f(r.kfAimX), f(r.kfAimY));
  expectBearing(samples, 10, 8);
});

test("the free-spline preview slews an aim in at the robot's angular limit, lowered by the path's", () => {
  const input = { ...path, rotTargets: [{ id: "aim", segment: 1, at: 0.4, kind: "aim" as const, until: 1, aimX: 1, aimY: 8 }] };
  const limited = buildPlanRequest({ ...input, maxOmega: 0.5, angularLimits: { maxAngularVelocityRadS: 1, maxAngularAccelerationRadS2: 0 } });
  expect(limited.maxAngularVelRadS).toBe(0.5);
  expect(buildPlanRequest({ ...input, angularLimits: { maxAngularVelocityRadS: 1, maxAngularAccelerationRadS2: 0 } }).maxAngularVelRadS).toBe(1);
  expect(buildPlanRequest({ ...input, angularLimits: { maxAngularVelocityRadS: 0, maxAngularAccelerationRadS2: 0 } }).maxAngularVelRadS).toBeNaN();
  expect(buildPlanRequest({ ...input, drivetrain: 1, angularLimits: { maxAngularVelocityRadS: 1, maxAngularAccelerationRadS2: 0 } }).maxAngularVelRadS).toBeNaN();
  const run = (r: ReturnType<typeof buildPlanRequest>) => {
    const f = (values: number[]) => new Float64Array(values);
    const plan = wasm.plan_preview_with_waypoints(f(r.xs), f(r.ys), r.maxV, r.maxA, r.maxC, r.samples,
      new Uint8Array(r.modes), f(r.tx), f(r.ty), r.startHeadingRad, r.startVel, r.endVel,
      r.drivetrain, r.trackM, new Uint32Array(r.kfSeg), f(r.kfAt), f(r.kfAngle), f(r.kfTurn),
      new Uint8Array(r.kfIsFacing), f(r.kfAimX), f(r.kfAimY), r.maxAngularVelRadS);
    try { return plan.take_samples(); } finally { plan.free(); }
  };
  // the first sample past the aim's start: snapped onto its point with no limit, still turning with one.
  const offset = (samples: Float64Array) => {
    for (let i = 0; i < samples.length; i += 5) {
      if (Math.hypot(samples[i + 1] - 2, samples[i + 2] - 2) / Math.hypot(6, 1) <= 0.41) continue;
      const bearing = Math.atan2(8 - samples[i + 2], 1 - samples[i + 1]);
      return Math.abs(Math.atan2(Math.sin(samples[i + 3] - bearing), Math.cos(samples[i + 3] - bearing)));
    }
    throw new Error("the aim starts on the leg");
  };
  expect(offset(run({ ...limited, maxAngularVelRadS: NaN }))).toBeLessThan(1e-9);
  expect(offset(run(limited))).toBeGreaterThan(0.1);
});

test("continuous point facing crosses the angle wrap", () => {
  const samples = preview({ ...path, waypoints: [path.waypoints[0],
    { ...path.waypoints[1], heading: { facePoint: { x: 0, y: 2.5 } } }] });
  expectBearing(samples, 0, 2.5);
  const headings = samples.filter((_, index) => index % 5 === 3);
  expect(headings.some((heading) => heading > 3)).toBe(true);
  expect(headings.some((heading) => heading < -3)).toBe(true);
});

test("a two-second junction wait holds the incoming aim before the next aim activates", () => {
  const input: RoutedPlanInputs = { ...path, waypoints: [path.waypoints[0],
    { x: 8, y: 3, heading: { facePoint: { x: 8, y: 8 } }, junction: { type: "wait", seconds: 2 } },
    { x: 12, y: 3, heading: { facePoint: { x: 8, y: -2 } } }] };
  const handle = new wasm.PackHandle(pack, 0.3);
  const receipt = wasm.plan_preview_routed_with_waypoints(handle, JSON.stringify(buildRoutedPlanRequest(input, 240)));
  try {
    const plan = toPlanResult(receipt.take_samples(), 5, receipt.take_waypoint_times(), receipt.take_waypoint_headings());
    const arrival = plan.waypointTimes![1];
    expect(plan.waypointHeadings![1]).toBeCloseTo(Math.PI / 2, 12);
    const held = withJunctionHolds(plan, input.waypoints);
    for (let tick = 0; tick <= 100; tick++) {
      expect(interpAtTime(held, arrival + tick * 0.02).heading).toBeCloseTo(Math.PI / 2, 12);
    }
    expect(interpAtTime(held, held.duration).heading).toBeCloseTo(Math.atan2(-5, -4), 12);
  } finally { receipt.free(); handle.free(); }
});
