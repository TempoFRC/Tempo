import { progressTime } from "./commandTiming";
import { afterEach, beforeAll, describe, expect, it } from "vitest";
import { readFileSync } from "node:fs";
import { resolve } from "node:path";
import { wasmPackageDir } from "../test/paths";
import { createPlanWorkerController } from "./plannerWorker";
import { WasmWorkerBackend } from "./WasmWorkerBackend";
import { buildPlanRequest } from "./buildPlanRequest";
import { buildRoutedPlanRequest } from "./buildRoutedPlanRequest";
import { withJunctionHolds } from "./junctionHolds";
import { waypointTimesFor } from "./waypointTiming";
import { interpAtTime } from "../canvas/path/trajectory";
import { rotationMarkersForPlan } from "../canvas/path/rotationMarkers";
import { legBarsFor } from "../features/paths/legBars";
import type { RotTarget, Waypoint } from "../features/paths/pathEditorStore";

let wasm: typeof import("@pkg/wasm.js");
const controllers: ReturnType<typeof createPlanWorkerController>[] = [];
const packToml = '[meta]\nname = "Waypoint visits"\nyear = 2026\nversion = 1\n[field]\nlengthM = 20\nwidthM = 20\norigin = "alwaysBlue"\nsymmetry = "none"\n';

beforeAll(async () => {
  wasm = await import("@pkg/wasm.js");
  wasm.initSync({ module: readFileSync(resolve(wasmPackageDir, "wasm_bg.wasm")) });
});

afterEach(() => {
  for (const controller of controllers.splice(0)) controller.destroy();
});

async function backend() {
  let legacySamples: Float64Array = new Float64Array();
  const controller = createPlanWorkerController({
    planPreview: (...args) => {
      // the legacy export has no angular limit argument.
      legacySamples = wasm.plan_preview(...(args.slice(0, 21) as Parameters<typeof wasm.plan_preview>));
      return wasm.plan_preview_with_waypoints(...args);
    },
    parsePack: wasm.parse_pack,
    makePackHandle: (toml, radius) => new wasm.PackHandle(toml, radius),
    planRouted: (handle, request) => {
      const pack = handle as InstanceType<typeof wasm.PackHandle>;
      legacySamples = wasm.plan_preview_routed(pack, request);
      return wasm.plan_preview_routed_with_waypoints(pack, request);
    },
  });
  controllers.push(controller);
  const worker = {
    onmessage: null as ((message: MessageEvent) => void) | null,
    onerror: null as ((error: ErrorEvent) => void) | null,
    postMessage({ id, op, payload }: { id: number; op: string; payload: unknown }) {
      queueMicrotask(() => {
        try {
          const result = controller.handle(op, payload);
          worker.onmessage?.({ data: { id, ok: true, result } } as MessageEvent);
        } catch (error) {
          worker.onmessage?.({ data: { id, ok: false, error: String(error) } } as MessageEvent);
        }
      });
    },
  };
  const planner = new WasmWorkerBackend(() => worker as unknown as Worker);
  await planner.init();
  await planner.loadPack(packToml, 0.25);
  return { planner, legacy: () => legacySamples };
}

const repeatedPoints: Waypoint[] = [[1, 4], [4, 6], [8, 4], [4, 6], [10, 4]].map(([x, y]) => ({ x, y, heading: "any" }));

it("places a routed closed-loop marker on its return curve, excluding routing vias from waypoint metadata", async () => {
  const { planner, legacy } = await backend();
  const plan = await planner.planRouted({
    alliance: 0, start: { x: 1, y: 4, heading: 0 },
    targets: [{ x: 8, y: 4, vias: [[4, 6]] }, { x: 1, y: 4, vias: [[4, 2]] }],
    constraints: { max_velocity_mps: 3, max_acceleration_mps2: 2, max_centripetal_mps2: 2 },
    samples: 241,
  });
  expect(plan.samples).toEqual(legacy());
  expect(plan.waypointTimes).toHaveLength(3);
  expect(plan.waypointTimes![1]).toBeGreaterThan(0);
  expect(plan.waypointTimes![2]).toBeGreaterThan(plan.waypointTimes![1]);
  const waypoints: Waypoint[] = [[1, 4], [8, 4], [1, 4]].map(([x, y]) => ({ x, y, heading: "any" }));
  const [marker] = rotationMarkersForPlan(plan, waypoints, [{ id: "return", kind: "angle", segment: 2, at: 0.5, rad: 90 * (Math.PI / 180) }]);
  expect(marker.y).toBeLessThan(3);
  expect(marker.x).toBeGreaterThan(1);
  expect(marker.x).toBeLessThan(8);
});

describe.each(["raw", "routed"] as const)("%s waypoint metadata through real wasm and the worker protocol", (kind) => {
  it.each([2, 3, 241])("preserves ordered interior visits with %i display samples", async (samples) => {
    const { planner, legacy } = await backend();
    const input = { waypoints: repeatedPoints, maxV: 3, maxA: 2, maxC: 2 };
    const plan = kind === "raw"
      ? await planner.planPreview(buildPlanRequest(input, samples))
      : await planner.planRouted(buildRoutedPlanRequest(input, samples));
    expect(plan.samples).toEqual(legacy());
    expect(plan.count).toBe(samples);
    const times = waypointTimesFor(plan, repeatedPoints);
    expect(times).toHaveLength(repeatedPoints.length);
    expect(times[0]).toBe(0);
    expect(times.at(-1)).toBeCloseTo(plan.duration, 10);
    for (let i = 1; i < times.length; i++) expect(times[i]).toBeGreaterThan(times[i - 1]);
    const bars = legBarsFor(plan, repeatedPoints);
    expect(bars[2].endS).toBe(times[3]);
    expect(bars[2].endS).toBeGreaterThan(bars[2].startS);
  });

  it("keeps a later-visit rotation and its marker on the same leg", async () => {
    const { planner } = await backend();
    const targets: RotTarget[] = [{ id: "before", kind: "angle", segment: 2, at: 1, rad: 0 }, { id: "return", kind: "angle", segment: 3, at: 0.6, rad: 90 * (Math.PI / 180) }];
    const input = { waypoints: repeatedPoints, rotTargets: targets, maxV: 3, maxA: 2, maxC: 2 };
    const plan = kind === "raw"
      ? await planner.planPreview(buildPlanRequest(input, 1001))
      : await planner.planRouted(buildRoutedPlanRequest(input, 1001));
    const times = waypointTimesFor(plan, repeatedPoints);
    // 60% of the leg's path distance: where the wasm preview turns and the marker sits.
    const keyframeTime = progressTime(plan, times[2], times[3], 0.6);
    expect(Math.abs(interpAtTime(plan, times[2]).heading)).toBeLessThan(0.02);
    expect(interpAtTime(plan, keyframeTime).heading).toBeCloseTo(Math.PI / 2, 2);
    const marker = rotationMarkersForPlan(plan, repeatedPoints, targets)[1];
    const pose = interpAtTime(plan, keyframeTime);
    expect(marker.x).toBeCloseTo(pose.x, 10);
    expect(marker.y).toBeCloseTo(pose.y, 10);
    expect(marker.headingRad).toBeCloseTo(pose.heading, 2);
  });

  it("retains later-visit timing through a junction wait", async () => {
    const { planner } = await backend();
    const waypoints = repeatedPoints.map((point, i) => i === 3 ? { ...point, junction: { type: "wait" as const, seconds: 2 } } : point);
    const input = { waypoints, maxV: 3, maxA: 2, maxC: 2 };
    const source = kind === "raw"
      ? await planner.planPreview(buildPlanRequest(input, 241))
      : await planner.planRouted(buildRoutedPlanRequest(input, 241));
    const times = waypointTimesFor(source, waypoints);
    const held = withJunctionHolds(source, waypoints);
    expect(held.waypointTimes![1]).toBe(times[1]);
    expect(held.waypointTimes![3]).toBe(times[3]);
    expect(held.waypointDepartures![3]).toBe(times[3] + 2);
    expect(held.duration).toBeCloseTo(source.duration + 2, 10);
    const stopped = interpAtTime(held, times[3] + 1);
    expect(stopped.x).toBeCloseTo(waypoints[3].x, 10);
    expect(stopped.y).toBeCloseTo(waypoints[3].y, 10);
    expect(stopped.speed).toBe(0);
  });
});
