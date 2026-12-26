import { QuantityError } from "../units/measurements";
import { beforeAll, describe, expect, test, vi } from "vitest";
import { readFileSync } from "node:fs";
import { resolve } from "node:path";
import { configuredAngularLimits } from "../features/robot/angularLimits";
import { deriveConstraints } from "../features/robot/deriveConstraints";
import { planningFootprint } from "../features/robot/planningFootprint";
import { wasmPackageDir, bundledFieldPath, repoRoot } from "../test/paths";
import { createPlanWorkerController, RoutedPlanCancelled, ROUTED_STEP_WORK, WARM_UP_REQUEST, type PackHandleLike, type PlanWasmApi, type RoutedJobLike } from "./plannerWorker";
import { buildRoutedPlanRequest } from "./buildRoutedPlanRequest";
import { PREVIEW_STRIDE, toPlanResult, type PlanWorkerResult, type PlannerService, type PackReceipt } from "./types";
import { usePackStore } from "../features/packs/packStore";
import { DEFAULT_ROBOT, useRobotStore } from "../features/robot/robotStore";
import { previewFootprint, robotPlanningRadiusM, planPreviewRouted } from "./routedPreviewCache";
import { parsePathCode } from "../code";
import { interpAtTime } from "../canvas/path/trajectory";
import { parsePackToml } from "../features/packs/toml/parseToml";
import { resolvedPackShapes } from "../features/packs/resolveShapes";
import { useSettingsStore } from "../features/settings/settingsStore";

function fakeApi(overrides: Partial<PlanWasmApi> = {}): PlanWasmApi & { freed: string[] } {
  const freed: string[] = [];
  let n = 0;
  return {
    freed,
    planPreview: vi.fn(() => ({
      take_samples: () => new Float64Array([0, 0, 0, 0, 0]),
      take_waypoint_times: () => new Float64Array([0, 0]),
      free: vi.fn(),
    })),
    parsePack: vi.fn(() => JSON.stringify({ length: 16, width: 8, shapes: [] })),
    makePackHandle: vi.fn((packToml: string): PackHandleLike => {
      const id = `handle-${++n}:${packToml}`;
      return {
        free: () => freed.push(id),
        overlay_json: () => JSON.stringify({ length: 16, width: 8, fieldCenter: [8, 4], symmetry: 0, shapes: [] }),
      };
    }),
    planRouted: vi.fn(() => ({
      take_samples: () => new Float64Array([0, 1, 2, 0, 0]),
      take_waypoint_times: () => new Float64Array([0, 0]),
      free: vi.fn(),
    })),
    ...overrides,
  };
}

describe("plan worker controller (routed protocol)", () => {
  test("packLoad stores the handle under its token and returns the parsed overlay receipt", () => {
    const api = fakeApi();
    const c = createPlanWorkerController(api);
    const receipt = c.handle("packLoad", { token: "t1", packToml: "[meta]", robotRadiusM: 0.4 });
    expect(receipt).toEqual({ length: 16, width: 8, fieldCenter: [8, 4], symmetry: 0, shapes: [] });
    expect(api.makePackHandle).toHaveBeenCalledWith("[meta]", 0.4);
    expect(api.freed).toEqual([]); // nothing evicted on first load
  });

  test("reloading a token frees the handle it replaces; a failed load keeps the old handle", () => {
    const api = fakeApi();
    const c = createPlanWorkerController(api);
    c.handle("packLoad", { token: "t1", packToml: "a", robotRadiusM: 0.4 });
    c.handle("packLoad", { token: "t1", packToml: "b", robotRadiusM: 0.4 });
    expect(api.freed).toEqual(["handle-1:a"]);

    (api.makePackHandle as ReturnType<typeof vi.fn>).mockImplementationOnce(() => { throw new Error("bad TOML"); });
    expect(() => c.handle("packLoad", { token: "t1", packToml: "broken", robotRadiusM: 0.4 })).toThrow("bad TOML");
    // the slot still holds handle b; planRouted keeps working.
    expect(() => c.handle("planRouted", { token: "t1", requestJson: "{}" })).not.toThrow();
  });

  test("a warm-up plans on a handle of its own and frees it, leaving the page's slots alone", () => {
    const api = fakeApi();
    const c = createPlanWorkerController(api);
    c.handle("packLoad", { token: "t1", packToml: "page", robotRadiusM: 0.4 });
    expect(c.handle("warmUp", null)).toBeNull();
    expect(api.planRouted).toHaveBeenCalledOnce();
    expect(api.freed).toEqual([expect.stringMatching(/^handle-2:/)]);
    expect(() => c.handle("planRouted", { token: "t1", requestJson: "{}" })).not.toThrow();
  });

  test("planRouted without a loaded pack throws; unknown ops throw", () => {
    const c = createPlanWorkerController(fakeApi());
    expect(() => c.handle("planRouted", { token: "nope", requestJson: "{}" })).toThrow(/no pack loaded/);
    expect(() => c.handle("wat", null)).toThrow(/unknown op/);
  });

  test("old ops still work: plan delegates to planPreview with typed arrays, pack normalizes parse_pack", () => {
    const api = fakeApi();
    const c = createPlanWorkerController(api);
    const req = {
      xs: [0, 1], ys: [0, 1], maxV: 4, maxA: 3, maxC: 3, samples: 2, modes: [1], tx: [], ty: [],
      startHeadingRad: 0.5, startVel: 0, endVel: 0, drivetrain: 0, trackM: 0,
      kfSeg: [], kfAt: [], kfAngle: [], kfTurn: [], kfIsFacing: [], kfAimX: [], kfAimY: [],
    };
    c.handle("plan", req);
    const args = (api.planPreview as ReturnType<typeof vi.fn>).mock.calls[0];
    expect(args[0]).toEqual(new Float64Array([0, 1]));
    expect(args[6]).toEqual(new Uint8Array([1]));
    expect(args[9]).toBe(0.5);
    expect(c.handle("pack", "[meta]")).toEqual({ length: 16, width: 8, shapes: [] });
  });

  test("destroy frees every stored handle", () => {
    const api = fakeApi();
    const c = createPlanWorkerController(api);
    c.handle("packLoad", { token: "a", packToml: "a", robotRadiusM: 0.4 });
    c.handle("packLoad", { token: "b", packToml: "b", robotRadiusM: 0.4 });
    c.destroy();
    expect(api.freed.sort()).toEqual(["handle-1:a", "handle-2:b"]);
    expect(() => c.handle("planRouted", { token: "a", requestJson: "{}" })).toThrow(/no pack loaded/);
  });

  test("planning returns samples, arrival times and incoming headings and releases the native receipt", () => {
    const samples = new Float64Array([0, 1, 2, 0, 0, 3, 5, 2, 0, 0]);
    const waypointTimes = new Float64Array([0, 1, 2, 3]);
    const waypointHeadings = new Float64Array([0, Math.PI / 2, -Math.PI / 2, 0]);
    const free = vi.fn();
    const controller = createPlanWorkerController(fakeApi({ planRouted: () => ({
      take_samples: () => samples, take_waypoint_times: () => waypointTimes, take_waypoint_headings: () => waypointHeadings, free,
    }) }));
    controller.handle("packLoad", { token: "receipt", packToml: "pack", robotRadiusM: 0.4 });
    expect(controller.handle("planRouted", { token: "receipt", requestJson: "{}" })).toEqual({ samples, waypointTimes, waypointHeadings });
    expect(free).toHaveBeenCalledOnce();
    controller.destroy();
  });

  /** a stepped routed plan that finishes on step `steps`, recording each step's work */
  function steppedApi(steps: number) {
    const work: number[] = [];
    const freed = vi.fn();
    const samples = new Float64Array([0, 1, 2, 0, 0]);
    const job: RoutedJobLike = {
      step: (units) => { work.push(units); return work.length >= steps; },
      take: () => ({ take_samples: () => samples, take_waypoint_times: () => new Float64Array([0, 0]), free: vi.fn() }),
      free: freed,
    };
    const startRouted = vi.fn(() => job);
    return { api: fakeApi({ startRouted }), work, freed, samples, startRouted };
  }

  test("a routed plan runs in steps, yielding between them, and frees its job", async () => {
    const { api, work, freed, samples } = steppedApi(3);
    const c = createPlanWorkerController(api);
    c.handle("packLoad", { token: "t", packToml: "pack", robotRadiusM: 0.4 });
    const yields = vi.fn(async () => {});
    await expect(c.run("planRouted", { token: "t", requestJson: "{}" }, 1, yields)).resolves.toEqual({
      samples, waypointTimes: new Float64Array([0, 0]),
    });
    expect(work).toEqual([ROUTED_STEP_WORK, ROUTED_STEP_WORK, ROUTED_STEP_WORK]);
    expect(yields).toHaveBeenCalledTimes(2);
    expect(freed).toHaveBeenCalledOnce();
  });

  test("a cancel between steps drops the routed plan and frees its job", async () => {
    const { api, work, freed } = steppedApi(10);
    const c = createPlanWorkerController(api);
    c.handle("packLoad", { token: "t", packToml: "pack", robotRadiusM: 0.4 });
    const running = c.run("planRouted", { token: "t", requestJson: "{}" }, 7, async () => { if (work.length === 2) c.cancel(7); });
    await expect(running).rejects.toBeInstanceOf(RoutedPlanCancelled);
    expect(work).toHaveLength(2);
    expect(freed).toHaveBeenCalledOnce();
  });

  test("a cancel for a queued routed plan drops it before it starts; one for an answered plan is ignored", async () => {
    const { api, startRouted } = steppedApi(1);
    const c = createPlanWorkerController(api);
    c.handle("packLoad", { token: "t", packToml: "pack", robotRadiusM: 0.4 });
    c.track(3);
    c.cancel(3);
    await expect(c.run("planRouted", { token: "t", requestJson: "{}" }, 3)).rejects.toBeInstanceOf(RoutedPlanCancelled);
    expect(startRouted).not.toHaveBeenCalled();
    await c.run("planRouted", { token: "t", requestJson: "{}" }, 4);
    c.cancel(4);
    await expect(c.run("planRouted", { token: "t", requestJson: "{}" }, 5)).resolves.toBeTruthy();
    expect(startRouted).toHaveBeenCalledTimes(2);
  });

  test("a failed receipt read still releases its native allocation", () => {
    const free = vi.fn();
    const controller = createPlanWorkerController(fakeApi({ planRouted: () => ({
      take_samples: () => new Float64Array(),
      take_waypoint_times: () => { throw new Error("receipt read failed"); },
      free,
    }) }));
    controller.handle("packLoad", { token: "receipt", packToml: "pack", robotRadiusM: 0.4 });
    expect(() => controller.handle("planRouted", { token: "receipt", requestJson: "{}" })).toThrow("receipt read failed");
    expect(free).toHaveBeenCalledOnce();
    controller.destroy();
  });
});

// the product guarantee, against the real wasm pipeline: load the builtin
// REBUILT 2026 pack (the exact TOML the store emits for the active pack) and
// verify the routed preview between two points separated by the hub does not
// pass through the hub's bounding box.
describe("routed preview smoke (real wasm)", () => {
  let generated: typeof import("@pkg/wasm.js");
  beforeAll(async () => {
    generated = await import("@pkg/wasm.js");
    generated.initSync({ module: readFileSync(resolve(wasmPackageDir, "wasm_bg.wasm")) });
  });

  test("the default robot can hold through the top lane and receives the core warning", async () => {
    const fixture = JSON.parse(readFileSync(resolve(repoRoot, "tests/fixtures/planning/narrowTurns/topLane.json"), "utf8"));
    const footprint = planningFootprint(DEFAULT_ROBOT)!;
    const angular = configuredAngularLimits(DEFAULT_ROBOT);
    const limits = deriveConstraints(DEFAULT_ROBOT);
    expect(Math.abs(footprint.radiusM - fixture.robot_radius_m)).toBeLessThan(0.001);
    for (const [index, vertex] of footprint.vertices.entries()) {
      expect(Math.abs(vertex.x_m - fixture.request.footprint.vertices[index][0])).toBeLessThan(0.0005);
      expect(Math.abs(vertex.y_m - fixture.request.footprint.vertices[index][1])).toBeLessThan(0.0005);
    }
    fixture.request.footprint.vertices = footprint.vertices.map(({ x_m, y_m }) => [x_m, y_m]);
    fixture.request.constraints.max_angular_velocity_rad_s = angular.maxAngularVelocityRadS;
    fixture.request.constraints.max_angular_acceleration_rad_s2 = angular.maxAngularAccelerationRadS2;
    fixture.request.constraints.max_velocity_mps = Number(limits.maxVelocityMps.toFixed(3));
    const c = createPlanWorkerController({
      planPreview: generated.plan_preview_with_waypoints,
      planRouted: (handle, request) => generated.plan_preview_routed_with_waypoints(handle as InstanceType<typeof generated.PackHandle>, request),
      startRouted: (handle, request) => generated.start_routed_preview(handle as InstanceType<typeof generated.PackHandle>, request),
      parsePack: generated.parse_pack,
      makePackHandle: (pack, radius) => new generated.PackHandle(pack, radius),
    });
    try {
      c.handle("packLoad", { token: "top", packToml: readFileSync(bundledFieldPath, "utf8"), robotRadiusM: footprint.radiusM });
      const result = await c.run("planRouted", { token: "top", requestJson: JSON.stringify(fixture.request) }, 1) as PlanWorkerResult;
      expect(result.warnings).toEqual([fixture.warning]);
      expect(result.samples.at(-2)).toBeCloseTo(-1.11, 10);
      fixture.request.targets[0].no_narrow_turns = false;
      const ordinary = c.handle("planRouted", { token: "top", requestJson: JSON.stringify(fixture.request) }) as PlanWorkerResult;
      expect(ordinary.warnings).toBeUndefined();
    } finally { c.destroy(); }
  });

  test("a Rotation Lock across a waypoint holds the heading and its warnings come back", async () => {
    const pack = readFileSync(bundledFieldPath, "utf8");
    const radius = Math.hypot(0.41275, 0.41275);
    const request = buildRoutedPlanRequest({
      waypoints: [
        { x: 2, y: 4, heading: { fixedRad: 0 } }, { x: 3.5, y: 4, heading: { fixedRad: 1.2 } },
        { x: 3.5, y: 5.5, heading: "any" }, { x: 2, y: 5.5, heading: { fixedRad: 1.5 } },
      ],
      maxV: 2, maxA: 2, maxC: 4,
      rotTargets: [
        { id: "early", kind: "angle", segment: 1, at: 0.2, rad: 0.6 },
        { id: "lock", segment: 1, at: 0.5, kind: "lock" },
        { id: "key", segment: 3, at: 0.5, kind: "key" },
      ],
      angularLimits: { maxAngularVelocityRadS: 3, maxAngularAccelerationRadS2: 6 },
      obstacleMarginM: 0,
    }, 400);
    const handle = new generated.PackHandle(pack, radius);
    try {
      const preview = generated.plan_preview_routed_with_waypoints(handle, JSON.stringify(request));
      const texts = JSON.parse(readFileSync(resolve(repoRoot, "tests/fixtures/api/rotationLocks.json"), "utf8")).warnings;
      expect(preview.take_warnings()).toEqual([texts.headingInLock.replace("{leg}", "1")]);
      const samples = preview.take_samples();
      const held: number[] = [];
      for (let i = 0; i + 4 < samples.length; i += 5) {
        const [x, y, heading] = [samples[i + 1], samples[i + 2], samples[i + 3]];
        // from the lock, halfway along leg 1, to the key, halfway along leg 3
        if ((y < 4.01 && x > 2.8) || (x > 3.49 && y < 5.49) || (y > 5.49 && x > 2.8)) held.push(heading);
      }
      expect(held.length).toBeGreaterThan(20);
      for (const heading of held) expect(heading).toBeCloseTo(0.6, 9);
      expect(samples[samples.length - 2]).toBeCloseTo(1.5, 9);
      preview.free();
    } finally { handle.free(); }
  });

  test("a routed plan made in steps is the plan made whole, to the bit, however small its steps", async () => {
    const pack = readFileSync(bundledFieldPath, "utf8");
    const radius = Math.hypot(0.41275, 0.41275);
    const request = JSON.stringify({ ...WARM_UP_REQUEST, targets: [{ x: 7.5, y: 4.0, speed_cap_mps: 1.5 }, { x: 6.0, y: 6.8 }, { x: 2.5, y: 6.0 }],
      keyframes: [{ seg: 1, at: 1, angle: Math.PI }, { seg: 3, at: 1, aim: [4.6, 4.0] }] });
    const whole = new generated.PackHandle(pack, radius);
    const stepped = new generated.PackHandle(pack, radius);
    try {
      // the bits of each value, so -0 and NaN payloads count
      const bits = (values: Float64Array) => Array.from(new BigUint64Array(values.buffer, values.byteOffset, values.length));
      const plan = generated.plan_preview_routed_with_waypoints(whole, request);
      const expected = [bits(plan.take_samples()), bits(plan.take_waypoint_times())];
      plan.free();
      for (const work of [1, 50, ROUTED_STEP_WORK]) {
        const job = generated.start_routed_preview(stepped, request);
        let steps = 1;
        while (!job.step(work)) steps += 1;
        const done = job.take();
        expect([bits(done.take_samples()), bits(done.take_waypoint_times())]).toEqual(expected);
        done.free();
        job.free();
        if (work === 1) expect(steps).toBeGreaterThan(1);
      }
    } finally {
      whole.free();
      stepped.free();
    }
  });

  test("the warm-up plan routes around the hub on the shipped field", () => {
    const handle = new generated.PackHandle(readFileSync(bundledFieldPath, "utf8"), Math.hypot(0.41275, 0.41275));
    try {
      const plan = generated.plan_preview_routed_with_waypoints(handle, JSON.stringify(WARM_UP_REQUEST));
      const samples = plan.take_samples();
      plan.free();
      const result = toPlanResult(samples);
      expect(result.count).toBe(240);
      expect(Array.from(samples).every(Number.isFinite)).toBe(true);
      expect(result.samples[(result.count - 1) * result.stride + 1]).toBeCloseTo(7.5, 3);
    } finally {
      handle.free();
    }
  });

  test.each([false, true])("fixed headings around the upper bump plan with calculated robot limits (rounded: %s)", async (rounded) => {
    const previousRobot = useRobotStore.getState().config;
    const previousPack = usePackStore.getState();
    const previousSettings = useSettingsStore.getState();
    const controller = createPlanWorkerController({
      planPreview: generated.plan_preview_with_waypoints, parsePack: generated.parse_pack,
      makePackHandle: (toml, radius) => new generated.PackHandle(toml, radius),
      planRouted: (handle, request) => generated.plan_preview_routed_with_waypoints(handle as InstanceType<typeof generated.PackHandle>, request),
    });
    const planner: PlannerService = {
      init: async () => {}, parsePack: async () => ({ length: 16.541, width: 8.0693, shapes: [] }),
      loadPack: async (packToml, robotRadiusM) => controller.handle("packLoad", { token: "headings", packToml, robotRadiusM }) as PackReceipt,
      planPreview: async () => { throw new Error("The selected field requires routed planning"); },
      planRouted: async (request) => {
        const result = controller.handle("planRouted", { token: "headings", requestJson: JSON.stringify(request) }) as PlanWorkerResult;
        return toPlanResult(result.samples, PREVIEW_STRIDE, result.waypointTimes);
      },
    };
    try {
      useRobotStore.setState({ config: { ...structuredClone(DEFAULT_ROBOT), mass: "125 lb", cof: "2.255", slip: "120",
        driveSpeedAt12V: "5.45 m/s", wheelTread: null, autoCof: false,
        bumper: { ...DEFAULT_ROBOT.bumper, front: "0.0826 m", back: "0.0826 m", left: "0.0826 m", right: "0.0826 m" },
        modules: DEFAULT_ROBOT.modules.map((module) => ({ ...module, motor: "Kraken X60", gearing: "5.27" })),
      } });
      useSettingsStore.setState({ autoPathLimits: { maxV: true, maxA: true, maxC: true } });
      usePackStore.setState({ hydrated: true, activePackId: "rebuilt", packs: {
        rebuilt: { id: "rebuilt", toml: readFileSync(bundledFieldPath, "utf8"), fieldImage: null, createdAt: 0, updatedAt: 0 },
      } });
      const points = [
        [2.2832429966909435, 5.629882843309074, 0],
        [7.2917284898095325, 5.629882843309074, 1.548756480385779],
        [8.788705839210726, 3.306793342470525, 0.5897498882056572],
        [10.308131266173742, 7.332141432963882, -1.8444045237549127],
        [7.81414513083435, 6.9282259545159945, -2.7229649587493925],
      ].map((point) => point.map((value) => rounded ? Number(value.toFixed(3)) : value));
      const [start, ...targets] = points;
      const parsed = parsePathCode(`Composer route = Composer
        .startAt(new Pose2d(${start.join(", ")}))
        .resetOdometry(true)
        .originAlliance(Alliance.BLUE)
        ${targets.map(([x, y, angle]) => `.to(${x}, ${y}, new Rotation2d(${angle}))`).join("\n")};`, "java", { current: {
        id: "headings", name: "Path", createdAt: 0, updatedAt: 0, fieldLen: 16.541, fieldWid: 8.0693,
        maxV: 5.45, maxA: 11.56030548349672, maxC: 22.12155, robotLimits: true, waypoints: [],
      }, effects: new Map() });
      expect(parsed.ok).toBe(true);
      if (!parsed.ok) throw new QuantityError(parsed.message);
      const { plan, routed } = await planPreviewRouted(planner, parsed.doc, 4000);
      expect(routed).toBe(true);
      expect(plan.waypointTimes).toHaveLength(points.length);
      expect(plan.duration).toBeGreaterThan(0);
      expect(Array.from(plan.samples).every(Number.isFinite)).toBe(true);
      points.forEach(([x, y, heading], index) => {
        const sample = interpAtTime(plan, plan.waypointTimes![index]);
        expect(Math.hypot(sample.x - x, sample.y - y)).toBeLessThan(0.002);
        expect(Math.abs(Math.atan2(Math.sin(sample.heading - heading), Math.cos(sample.heading - heading)))).toBeLessThan(0.002);
      });
    } finally {
      controller.destroy();
      useRobotStore.setState({ config: previousRobot });
      usePackStore.setState(previousPack);
      useSettingsStore.setState(previousSettings);
    }
  });

  test("robot angular limits bound real preview motion without a game pack", async () => {
    const previousRobot = useRobotStore.getState().config;
    const previousPack = usePackStore.getState();
    usePackStore.setState({ activePackId: null, packs: {}, hydrated: true });
    useRobotStore.setState({ config: structuredClone(DEFAULT_ROBOT) });
    const controller = createPlanWorkerController({
      planPreview: generated.plan_preview_with_waypoints, parsePack: generated.parse_pack,
      makePackHandle: (toml, radius) => new generated.PackHandle(toml, radius),
      planRouted: (handle, request) => generated.plan_preview_routed_with_waypoints(handle as InstanceType<typeof generated.PackHandle>, request),
    });
    const planner: PlannerService = {
      init: async () => {}, parsePack: async () => ({ length: 16, width: 8, shapes: [] }),
      loadPack: async (packToml, robotRadiusM) => controller.handle("packLoad", { token: "angular", packToml, robotRadiusM }) as PackReceipt,
      planPreview: async () => { throw new Error("Explicit limits require routed planning"); },
      planRouted: async (request) => {
        const result = controller.handle("planRouted", { token: "angular", requestJson: JSON.stringify(request) }) as PlanWorkerResult;
        return toPlanResult(result.samples, PREVIEW_STRIDE, result.waypointTimes);
      },
    };
    const input = { waypoints: [
      { x: 2, y: 2, heading: { fixedRad: 0 } },
      { x: 4, y: 2, heading: { fixedRad: 1.5 }, maxVel: 4.5 },
    ], maxV: 4.5, maxA: 3, maxC: 8.1 };
    try {
      const normal = await planPreviewRouted(planner, input, 1001);
      useRobotStore.getState().setRobot({ maxAngularVelocityRadS: 0.6, maxAngularAccelerationRadS2: 0.3 });
      const limited = await planPreviewRouted(planner, input, 1001);
      expect(limited.plan.duration).toBeGreaterThan(normal.plan.duration + 1);
      const { samples, stride, count } = limited.plan;
      let previousOmega = 0;
      for (let i = 1; i < count; i++) {
        const dt = samples[i * stride] - samples[(i - 1) * stride];
        const omega = (samples[i * stride + 3] - samples[(i - 1) * stride + 3]) / dt;
        expect(Math.abs(omega)).toBeLessThanOrEqual(0.6 + 1e-6);
        if (i > 1) expect(Math.abs(omega - previousOmega) / dt).toBeLessThanOrEqual(0.3 + 1e-5);
        previousOmega = omega;
      }
      expect(samples[(count - 1) * stride + 3]).toBeCloseTo(1.5, 7);
      useRobotStore.getState().setRobot({ maxAngularVelocityRadS: 0, maxAngularAccelerationRadS2: 0 });
      const unlimited = await planPreviewRouted(planner, input, 1001);
      expect(unlimited.plan.duration).toBeLessThan(limited.plan.duration);
      useRobotStore.getState().setRobot({ autoAngularLimits: { velocity: true, acceleration: true } });
      const calculated = await planPreviewRouted(planner, input, 1001);
      expect(calculated.plan.samples).toEqual(normal.plan.samples);
    } finally {
      controller.destroy();
      useRobotStore.setState({ config: previousRobot });
      usePackStore.setState(previousPack);
    }
  });

  test("speed zones change real timing and sampled speed with no selected game pack", async () => {
    usePackStore.setState({ activePackId: null, packs: {}, hydrated: true });
    useRobotStore.setState({ config: structuredClone(DEFAULT_ROBOT) });
    const controller = createPlanWorkerController({
      planPreview: generated.plan_preview_with_waypoints, parsePack: generated.parse_pack,
      makePackHandle: (toml, radius) => new generated.PackHandle(toml, radius),
      planRouted: (handle, request) => generated.plan_preview_routed_with_waypoints(handle as InstanceType<typeof generated.PackHandle>, request),
    });
    const planner: PlannerService = {
      init: async () => {}, parsePack: async () => ({ length: 16, width: 8, shapes: [] }),
      loadPack: async (packToml, robotRadiusM) => controller.handle("packLoad", { token: "limits", packToml, robotRadiusM }) as PackReceipt,
      planPreview: async () => { throw new Error("Leg limits need the routed pipeline"); },
      planRouted: async (request) => {
        const result = controller.handle("planRouted", { token: "limits", requestJson: JSON.stringify(request) }) as PlanWorkerResult;
        return toPlanResult(result.samples, PREVIEW_STRIDE, result.waypointTimes);
      },
    };
    const input = { waypoints: [{ x: -3, y: 2, heading: { fixedRad: 0 } },
      { x: 1, y: 2, heading: "any" as const, maxVel: 4.5, junction: { type: "smooth" as const, fraction: 1 } },
      { x: 5, y: 2, heading: "any" as const, junction: { type: "smooth" as const, fraction: 1 } },
      { x: 9, y: 2, heading: "any" as const }],
      maxV: 4.5, maxA: 3, maxC: 8.1 };
    try {
      const normal = await planPreviewRouted(planner, input, 2001);
      const limited = await planPreviewRouted(planner, { ...input, constraintZones: [
        { id: "slow", name: "Slow", startT: 1 / 3, endT: 2 / 3, maxVel: 1, maxAccel: 0.5 },
      ] }, 2001);
      expect(limited).toMatchObject({ routed: false, reason: "No game pack selected." });
      expect(limited.plan.duration).toBeGreaterThan(normal.plan.duration + 1);
      const [lo, hi] = [limited.plan.waypointTimes![1], limited.plan.waypointTimes![2]];
      for (let i = 0; i < limited.plan.count; i++) {
        const sample = limited.plan.samples.subarray(i * 5, i * 5 + 5);
        if (sample[0] >= lo && sample[0] <= hi) {
          expect(sample[4]).toBeLessThanOrEqual(1 + 1e-9);
          expect(sample[4]).toBeGreaterThan(0.9);
        }
      }
    } finally { controller.destroy(); }
  });
  test.each([false, true])("the five-leg Composer route flows through both corners and previews the heading seam (timeout: %s)", async (hasTimeout) => {
    const parsed = parsePathCode(`Composer newPath = Composer
    .startAt(new Pose2d(6.483, 6.243, 0.028))
    .resetOdometry(true)
    .originAlliance(Alliance.BLUE)
    .limits(new TrajectoryConstraints(5.45, 8.847, 11.772, 0, 5))
    .to(8.463, 3.196, new Rotation2d(-0.847))
    .limits(5.45, 8.847, 11.772)
    .to(1.874, 2.606)
        ${hasTimeout ? ".giveUpAfter(Seconds.of(0.01))" : ""}
    .to(2.693, 6.8, new Rotation2d(-3.139))
        .rotationTarget(0.485, 1.571)
    .to(9.421, 7.25)
    .to(13.07, 2.606);`, "java", { current: {
      id: "waypoint-handoffs", name: "Path", createdAt: 0, updatedAt: 0,
      fieldLen: 16.541, fieldWid: 8.0693, maxV: 5.45, maxA: 8.847, maxC: 11.772, waypoints: [],
    }, effects: new Map() });
    expect(parsed.ok).toBe(true);
    if (!parsed.ok) throw new QuantityError(parsed.message);
    const previous = useRobotStore.getState().config;
    let handle: InstanceType<typeof generated.PackHandle> | undefined;
    try {
      useRobotStore.setState({ config: structuredClone(DEFAULT_ROBOT) });
      const doc = parsed.doc;
      expect(doc.waypoints[2].timeout ?? null).toBe(hasTimeout ? 0.01 : null);
      const request = buildRoutedPlanRequest({ ...doc, footprint: previewFootprint(doc.waypoints) }, 4001);
      expect(request.targets[0].constraints?.end_velocity_mps).toBe(5);
      handle = new generated.PackHandle(readFileSync(bundledFieldPath, "utf8"), robotPlanningRadiusM());
      const receipt = generated.plan_preview_routed_with_waypoints(handle, JSON.stringify(request));
      try {
        const samples = receipt.take_samples(), times = receipt.take_waypoint_times();
        expect(times).toHaveLength(doc.waypoints.length);
        expect(Array.from(samples).every(Number.isFinite)).toBe(true);
        const plan = toPlanResult(samples, PREVIEW_STRIDE, times);
        for (let index = 0; index < times.length; index++) {
          const pose = interpAtTime(plan, times[index]);
          expect(Math.hypot(pose.x - doc.waypoints[index].x, pose.y - doc.waypoints[index].y)).toBeLessThan(0.01);
        }
        expect(interpAtTime(plan, times[2]).speed).toBeGreaterThan(0.1);
        const firstTime = times[1];
        const before = interpAtTime(plan, firstTime - 0.01);
        const at = interpAtTime(plan, firstTime);
        const after = interpAtTime(plan, firstTime + 0.01);
        for (const pose of [before, at, after]) expect(pose.speed).toBeGreaterThan(1.5);
        const incoming = [at.x - before.x, at.y - before.y];
        const outgoing = [after.x - at.x, after.y - at.y];
        const turnCosine = (incoming[0] * outgoing[0] + incoming[1] * outgoing[1])
          / (Math.hypot(...incoming) * Math.hypot(...outgoing));
        expect(turnCosine).toBeGreaterThan(0.99);
        let cornerSamples = 0, seams = 0;
        for (let offset = 0; offset < samples.length; offset += PREVIEW_STRIDE) {
          if (Math.abs(samples[offset] - times[2]) < 0.01) {
            cornerSamples++;
            expect(samples[offset + 4], `corner speed at ${samples[offset]}`).toBeGreaterThan(0.1);
          }
          if (offset === 0 || samples[offset] < times[2] || samples[offset] > times[3]) continue;
          const previousOffset = offset - PREVIEW_STRIDE;
          if (Math.abs(samples[offset + 3] - samples[previousOffset + 3]) <= Math.PI) continue;
          const middle = interpAtTime(plan, (samples[offset] + samples[previousOffset]) / 2);
          expect(Math.cos(middle.heading)).toBeLessThan(-0.999);
          seams++;
        }
        expect(cornerSamples).toBeGreaterThan(0);
        expect(seams).toBeGreaterThan(0);
      } finally { receipt.free(); }
    } finally {
      handle?.free();
      useRobotStore.setState({ config: previous });
    }
  });

  test.each([1, 0.99, 0.5])("a point aim at %s plans on a leg that crosses terrain at a target", (at) => {
    const parsed = parsePathCode(`Composer newPath = Composer
    .startAt(new Pose2d(12.262, 0.778, new Rotation2d(0)))
    .resetOdometry(true)
    .originAlliance(Alliance.BLUE)
    .to(9.302, 1.217, new Rotation2d(0.0026), Bias.toward(2.3009, 0.81))
    .to(8.786, 4.159)
    .to(10.276, 5.553)
    .to(3.419, 2.612, new Rotation2d(0.1602))
        .rotationTarget(0.7, -0.0022)
        .aimTarget(${at}, new Translation2d(4.64, 4.01))
        .cross(Terrain.named("bumpRight").target(11.916, 5.559));`, "java", { current: {
      id: "aim-crossing", name: "Path", createdAt: 0, updatedAt: 0,
      fieldLen: 16.541, fieldWid: 8.0693, maxV: 4.5, maxA: 3, maxC: 8.1, robotLimits: true, waypoints: [],
    }, effects: new Map() });
    expect(parsed.ok).toBe(true);
    if (!parsed.ok) throw new QuantityError(parsed.message);
    const previous = useRobotStore.getState().config;
    let handle: InstanceType<typeof generated.PackHandle> | undefined;
    try {
      useRobotStore.setState({ config: structuredClone(DEFAULT_ROBOT) });
      const request = buildRoutedPlanRequest({ ...parsed.doc, footprint: previewFootprint(parsed.doc.waypoints) }, 400);
      expect(request.keyframes).toContainEqual({ seg: 4, at, aim: [4.64, 4.01] });
      expect(request.targets[3].cross).toEqual([{ id: "bumpRight", allowance_m: 0, target: { xM: 11.916, yM: 5.559 } }]);
      handle = new generated.PackHandle(readFileSync(bundledFieldPath, "utf8"), robotPlanningRadiusM());
      const receipt = generated.plan_preview_routed_with_waypoints(handle, JSON.stringify(request));
      try {
        const samples = receipt.take_samples();
        expect(samples.length).toBeGreaterThan(0);
        expect(Array.from(samples).every(Number.isFinite)).toBe(true);
      } finally { receipt.free(); }
    } finally {
      handle?.free();
      useRobotStore.setState({ config: previous });
    }
  });

  test("the neutralZone Composer route rejects conflicting destinations", async () => {
    const parsed = parsePathCode(`Composer newPath = Composer
    .startAt(new Pose2d(1.628, 7.098, 0))
    .resetOdometry(true)
    .originAlliance(Alliance.BLUE)
    .limits(new TrajectoryConstraints(4.5, 12, 8.1, 0, 0))
    .avoid(Region.zone(Zone.named("neutralZone")))
    .to(2.126, 4.893, new Rotation2d(-0.003))
    .to(1.628, 0.823)
    .to(5.614, 0.971)
    .to(5.614, 4.015, new Rotation2d(-3.139));`, "java", { current: {
      id: "avoid", name: "Path", createdAt: 0, updatedAt: 0,
      fieldLen: 16.541, fieldWid: 8.0693, maxV: 4.5, maxA: 3, maxC: 8.1, waypoints: [],
    }, effects: new Map() });
    expect(parsed.ok).toBe(true);
    if (!parsed.ok) throw new QuantityError(parsed.message);
    const footprint = { vertices: [[-0.4, -0.4], [0.4, -0.4], [0.4, 0.4], [-0.4, 0.4]] as [number, number][] };
    const request = buildRoutedPlanRequest({ ...parsed.doc, footprint }, 1501);
    expect(request.avoid_regions).toEqual([{ kind: "zone", id: "neutralZone" }]);
    // the bundled pack defines neutralZone over the same rectangle, so appending a
    // second one is a duplicate id rather than the region this route avoids.
    const pack = readFileSync(bundledFieldPath, "utf8");
    const handle = new generated.PackHandle(pack, 0.4 * Math.SQRT2);
    try {
      expect(() => {
        const receipt = generated.plan_preview_routed_with_waypoints(handle, JSON.stringify(request));
        receipt.free();
      }).toThrow(/no route/);
      request.targets.splice(2);
      request.keyframes = request.keyframes?.filter(frame => frame.seg <= 2);
      const receipt = generated.plan_preview_routed_with_waypoints(handle, JSON.stringify(request));
      try { expect(receipt.take_waypoint_times()).toHaveLength(3); }
      finally { receipt.free(); }
    } finally { handle.free(); }
  });

  test("a small rotation with a front extension routes the complete Composer path", async () => {
    const parsed = parsePathCode(`Composer newPath = Composer
    .startAt(new Pose2d(1.628, 7.098, 0))
    .resetOdometry(true)
    .originAlliance(Alliance.BLUE)
    .limits(new TrajectoryConstraints(4.5, 12, 8.1, 0, 0))
    .to(2.126, 4.893, new Rotation2d(-0.003))
        .extension(RobotExtension.rect(0.1, 0, 0, 0))
    .to(1.628, 0.483)
    .to(7.216, 1.069)
    .to(7.492, 2.902)
    .to(9.038, 1.389)
    .to(1.628, 0.483);`, "java", { current: {
      id: "extension", name: "Path", createdAt: 0, updatedAt: 0,
      fieldLen: 16.541, fieldWid: 8.0693, maxV: 4.5, maxA: 3, maxC: 8.1, waypoints: [],
    }, effects: new Map() });
    expect(parsed.ok).toBe(true);
    if (!parsed.ok) throw new QuantityError(parsed.message);
    expect(parsed.doc.waypoints.filter((waypoint) => waypoint.extensionMode === "custom")).toHaveLength(1);
    const previous = useRobotStore.getState().config;
    let handle: InstanceType<typeof generated.PackHandle> | undefined;
    try {
      useRobotStore.setState({ config: { ...structuredClone(DEFAULT_ROBOT),
        drivetrain: { length: "30 in", width: "30 in" },
        bumper: { ...DEFAULT_ROBOT.bumper, front: "3.25 in", back: "3.25 in", left: "3.25 in", right: "3.25 in" },
      } });
    const doc = parsed.doc, footprint = previewFootprint(doc.waypoints);
      const request = buildRoutedPlanRequest({ ...doc, footprint }, 1501);
      expect(request.footprint?.extension?.front_m).toBe(0.1);
      expect(footprint.legExtensions?.every((extension) => extension?.frontM === 0.1)).toBe(true);
      expect(request.keyframes).toEqual([{ seg: 1, at: 1, angle: -0.003 }]);
      const toml = readFileSync(bundledFieldPath, "utf8");
      handle = new generated.PackHandle(toml, robotPlanningRadiusM());
      const receipt = generated.plan_preview_routed_with_waypoints(handle, JSON.stringify(request));
      try {
        const samples = receipt.take_samples(), times = receipt.take_waypoint_times();
        expect(times).toHaveLength(doc.waypoints.length);
        expect(Array.from(samples).every(Number.isFinite)).toBe(true);
        const plan = toPlanResult(samples, PREVIEW_STRIDE, times);
        for (let index = 0; index < times.length; index++) {
          const pose = interpAtTime(plan, times[index]);
          expect(Math.hypot(pose.x - doc.waypoints[index].x, pose.y - doc.waypoints[index].y)).toBeLessThan(0.01);
        }
        expect(samples[samples.length - 2]).toBeCloseTo(-0.003, 10);
        const trenchSamples = [];
        for (let offset = 0; offset < samples.length; offset += PREVIEW_STRIDE) {
          if (samples[offset + 1] >= 4.03 && samples[offset + 1] <= 5.26) trenchSamples.push(samples[offset + 2]);
        }
        expect(trenchSamples.length).toBeGreaterThan(10);
        expect(Math.max(...trenchSamples)).toBeLessThan(1.3 - 0.46355);
      } finally { receipt.free(); }
    } finally {
      handle?.free();
      useRobotStore.setState({ config: previous });
    }
  });

  test.each([0, 1])("only the selected leg becomes straight (drivetrain %i)", async (drivetrain) => {
    const handle = new generated.PackHandle(`
[meta]
name = "Mixed curves"
year = 2026
version = 1
[field]
lengthM = 16
widthM = 8
origin = "alwaysBlue"
symmetry = "none"
`, 0.3);
    try {
      const request = buildRoutedPlanRequest({
        waypoints: [
          { x: 2, y: 2, heading: { fixedRad: 0 } },
          { x: 6, y: 2, heading: "any", curve: "smooth" },
          { x: 6, y: 6, heading: "any", curve: "straight" },
          { x: 10, y: 6, heading: "any", curve: "smooth" },
        ], maxV: 3, maxA: 2, maxC: 2, drivetrain, trackM: 0.6,
      }, 4000);
      expect(request.targets.map(target => !!target.straight)).toEqual([false, true, false]);
      const receipt = generated.plan_preview_routed_with_waypoints(handle, JSON.stringify(request));
      try {
        const samples = receipt.take_samples(), times = receipt.take_waypoint_times();
        expect(times).toHaveLength(4);
        const deviations = [0, 0, 0];
        for (let i = 0; i < samples.length; i += PREVIEW_STRIDE) {
          const time = samples[i], x = samples[i + 1], y = samples[i + 2];
          const leg = time < times[1] ? 0 : time < times[2] ? 1 : 2;
          const deviation = leg === 1 ? Math.abs(x - 6) : Math.abs(y - (leg === 0 ? 2 : 6));
          deviations[leg] = Math.max(deviations[leg], deviation);
        }
        expect(deviations[0]).toBeGreaterThan(0.1);
        expect(deviations[1]).toBeLessThan(1e-9);
        expect(deviations[2]).toBeGreaterThan(0.1);
      } finally {
        receipt.free();
      }
    } finally {
      handle.free();
    }
  });

  test.each(["blue", "red"] as const)("targeted bump crossing keeps moving with full bumpers (%s)", async (origin) => {
    const toml = readFileSync(bundledFieldPath, "utf8");
    const previous = useRobotStore.getState().config;
    let handle: InstanceType<typeof generated.PackHandle> | undefined;
    try {
      useRobotStore.setState({ config: {
        ...structuredClone(DEFAULT_ROBOT),
        drivetrain: { length: "30 in", width: "30 in" },
        bumper: { ...DEFAULT_ROBOT.bumper, front: "3.25 in", back: "3.25 in", left: "3.25 in", right: "3.25 in" },
      } });
      const transform = (x: number, y: number) => origin === "red" ? { x: 16.541 - x, y: 8.0693 - y } : { x, y };
      const start = transform(15.477, 2.053), goal = transform(8.721, 3.801), target = transform(11.901, 2.519);
      const waypoints = [
        { ...start, heading: { fixedRad: 0 } },
        { ...goal, heading: "any" as const, crossings: [
          { terrainId: "bumpLeft", allowanceM: 0, target: { xM: target.x, yM: target.y } },
        ] },
      ];
      handle = new generated.PackHandle(toml, robotPlanningRadiusM());
      const request = buildRoutedPlanRequest({ waypoints, origin, footprint: previewFootprint(waypoints), maxV: 3, maxA: 3, maxC: 3 }, 4000);
      const samples = generated.plan_preview_routed(handle, JSON.stringify(request));
      let nearest = Infinity;
      for (let i = 0; i < samples.length; i += PREVIEW_STRIDE) {
        const x = samples[i + 1], y = samples[i + 2];
        nearest = Math.min(nearest, Math.hypot(x - target.x, y - target.y));
        expect(samples[i + 3]).toBeCloseTo(0, 10);
        if (Math.hypot(x - start.x, y - start.y) > 0.25 && Math.hypot(x - goal.x, y - goal.y) > 0.25) {
          expect(samples[i + 4], `automatic stop at (${x}, ${y})`).toBeGreaterThan(0.1);
        }
      }
      expect(nearest).toBeLessThan(0.005);
    } finally {
      handle?.free();
      useRobotStore.setState({ config: previous });
    }
  });

  test.each(["blue", "red"] as const)("endpoint bumper contact does not ripple through the trench (%s)", async (origin) => {
    const toml = readFileSync(bundledFieldPath, "utf8");
    const previous = useRobotStore.getState().config;
    let handle: InstanceType<typeof generated.PackHandle> | undefined;
    try {
      useRobotStore.setState({ config: structuredClone(DEFAULT_ROBOT) });
      handle = new generated.PackHandle(toml, robotPlanningRadiusM());
      const transform = (p: { x: number; y: number }) => origin === "red"
        ? { x: 16.541 - p.x, y: 8.0693 - p.y } : p;
      for (const reversed of [false, true]) {
        const endpoints = [
          transform({ x: 1.647236514522822, y: 4.008761929460581 }),
          transform({ x: 6.048446576763485, y: 4.008761929460581 }),
        ];
        if (reversed) endpoints.reverse();
        const waypoints = [
          { ...endpoints[0], heading: { fixedRad: 0 } },
          { ...endpoints[1], heading: "any" as const },
        ];
        const request = buildRoutedPlanRequest({
          waypoints, origin, footprint: previewFootprint(waypoints), maxV: 4.5, maxA: 3, maxC: 8.1,
        }, 4000);
        const receipt = generated.plan_preview_routed_with_waypoints(handle, JSON.stringify(request));
        try {
          const samples = receipt.take_samples();
          const times = receipt.take_waypoint_times();
          expect(times).toHaveLength(2);
          expect(times[0]).toBe(0);
          expect(times[1]).toBeCloseTo(samples[samples.length - PREVIEW_STRIDE], 10);
          // the drive swings wide of the trench at its far end to enter it faster, then
          // holds a line through it: the stock curve takes 4.077 s and drifts 4 cm there
          expect(times[1]).toBeLessThan(4.03);
          const trenchY: number[] = [];
          let farthestX = -Infinity;
          for (let i = 0; i < samples.length; i += PREVIEW_STRIDE) {
            const p = transform({ x: samples[i + 1], y: samples[i + 2] });
            farthestX = Math.max(farthestX, p.x);
            if (p.x >= 4.05 && p.x <= 5.26 && p.y < 1.3) trenchY.push(p.y);
            expect(samples[i + 3]).toBeCloseTo(0, 10);
          }
          expect(trenchY.length).toBeGreaterThan(0);
          expect(Math.max(...trenchY) - Math.min(...trenchY), `reversed=${reversed}`).toBeLessThan(0.025);
          expect(farthestX, `reversed=${reversed}`).toBeLessThan(6.048446576763485 + 0.6);
          expect(samples[1]).toBeCloseTo(endpoints[0].x, 10);
          expect(samples[2]).toBeCloseTo(endpoints[0].y, 10);
          expect(samples[samples.length - 4]).toBeCloseTo(endpoints[1].x, 10);
          expect(samples[samples.length - 3]).toBeCloseTo(endpoints[1].y, 10);
        } finally {
          receipt.free();
        }
      }
    } finally {
      handle?.free();
      useRobotStore.setState({ config: previous });
    }
  });

  test.each(["blue", "red"] as const)("final bumper contact does not add a wave to the first leg (%s)", async (origin) => {
    const toml = readFileSync(bundledFieldPath, "utf8");
    const previous = useRobotStore.getState().config;
    let handle: InstanceType<typeof generated.PackHandle> | undefined;
    try {
      useRobotStore.setState({ config: structuredClone(DEFAULT_ROBOT) });
      handle = new generated.PackHandle(toml, robotPlanningRadiusM());
      const transform = (p: { x: number; y: number }) => origin === "red"
        ? { x: 16.541 - p.x, y: 8.0693 - p.y } : p;
      for (const goalX of [3.55, 3.63, 3.64, 3.6548060165975107]) {
        for (const reverse of [false, true]) {
          const points = [
            { x: 6.065605290456432, y: 4.017341286307055 },
            { x: 3.2344175311203323, y: 0.5255430497925313 },
            { x: 2.5223309128630707, y: 5.527308091286308 },
            { x: goalX, y: 6.290870850622407 },
          ].map(transform);
          if (reverse) points.reverse();
          const waypoints = points.map((p, i) => ({ ...p, heading: i === 0 ? { fixedRad: 0 } : "any" as const }));
          const request = buildRoutedPlanRequest({
            waypoints, origin, footprint: previewFootprint(waypoints), maxV: 4.5, maxA: 3, maxC: 8.1,
          }, 4000);
          const receipt = generated.plan_preview_routed_with_waypoints(handle, JSON.stringify(request));
          try {
            const samples = receipt.take_samples();
            const times = receipt.take_waypoint_times();
            expect(times).toHaveLength(4);
            expect(times[0]).toBe(0);
            expect(times[3]).toBeCloseTo(samples[samples.length - PREVIEW_STRIDE], 10);
            let previousY = 4.017341286307055;
            let rising = false;
            for (let n = 0; n < samples.length / PREVIEW_STRIDE; n++) {
              const i = reverse ? samples.length - (n + 1) * PREVIEW_STRIDE : n * PREVIEW_STRIDE;
              if (reverse ? samples[i] < times[2] : samples[i] > times[1]) break;
              const p = transform({ x: samples[i + 1], y: samples[i + 2] });
              if (rising) expect(p.y, `goalX=${goalX}, reverse=${reverse}, sample=${n}`).toBeGreaterThanOrEqual(previousY - 1e-9);
              rising ||= p.y > previousY + 1e-9;
              previousY = p.y;
              expect(samples[i + 3]).toBeCloseTo(0, 10);
            }
            for (const point of points) {
              let nearest = Infinity;
              for (let i = 0; i < samples.length; i += PREVIEW_STRIDE) {
                nearest = Math.min(nearest, Math.hypot(samples[i + 1] - point.x, samples[i + 2] - point.y));
              }
              expect(nearest).toBeLessThan(0.005);
            }
          } finally {
            receipt.free();
          }
        }
      }
    } finally {
      handle?.free();
      useRobotStore.setState({ config: previous });
    }
  });

  test.each(["blue", "red"] as const)("intermediate bumper contact does not reshape earlier legs (%s)", async (origin) => {
    const toml = readFileSync(bundledFieldPath, "utf8");
    const previous = useRobotStore.getState().config;
    let handle: InstanceType<typeof generated.PackHandle> | undefined;
    try {
      useRobotStore.setState({ config: structuredClone(DEFAULT_ROBOT) });
      handle = new generated.PackHandle(toml, robotPlanningRadiusM());
      const transform = (p: { x: number; y: number }) => origin === "red"
        ? { x: 16.541 - p.x, y: 8.0693 - p.y } : p;
      for (const reverse of [false, true]) {
        for (const viaY of [7.5, 7.3, 7.1628, 7.1627, 7.120507462686568]) {
          const points = [
            { x: 2.5223309128630707, y: 4.25052052238806 },
            { x: 13.1258184079602, y: 2.635509950248757 },
            { x: 4.5364309701492544, y: viaY },
            { x: 2.99342723880597, y: 6.688466417910448 },
          ].map(transform);
          if (reverse) points.reverse();
          const waypoints = points.map((p, i) => ({
            ...p, heading: i === 0 ? { fixedRad: 0 } : "any" as const,
            follow: i === (reverse ? 3 : 1) ? "purePursuit" as const : undefined,
          }));
          const request = buildRoutedPlanRequest({
            waypoints, origin, footprint: previewFootprint(waypoints), maxV: 4.5, maxA: 3, maxC: 8.1,
          }, 4000);
          const receipt = generated.plan_preview_routed_with_waypoints(handle, JSON.stringify(request));
          try {
            const samples = receipt.take_samples();
            const times = receipt.take_waypoint_times();
            expect(times).toHaveLength(4);
            expect(times[0]).toBe(0);
            expect(times[3]).toBeCloseTo(samples[samples.length - PREVIEW_STRIDE], 10);
            let previousY = 4.25052052238806;
            let rising = false;
            for (let n = 0; n < samples.length / PREVIEW_STRIDE; n++) {
              const i = reverse ? samples.length - (n + 1) * PREVIEW_STRIDE : n * PREVIEW_STRIDE;
              if (reverse ? samples[i] < times[2] : samples[i] > times[1]) break;
              const p = transform({ x: samples[i + 1], y: samples[i + 2] });
              if (rising) expect(p.y, `viaY=${viaY}, reverse=${reverse}, sample=${n}`).toBeGreaterThanOrEqual(previousY - 1e-9);
              rising ||= p.y > previousY + 1e-9;
              previousY = p.y;
              expect(samples[i + 3]).toBeCloseTo(0, 10);
            }
            for (const point of points) {
              let nearest = Infinity;
              for (let i = 0; i < samples.length; i += PREVIEW_STRIDE) {
                nearest = Math.min(nearest, Math.hypot(samples[i + 1] - point.x, samples[i + 2] - point.y));
              }
              expect(nearest).toBeLessThan(0.005);
            }
          } finally { receipt.free(); }
        }
      }
    } finally {
      handle?.free();
      useRobotStore.setState({ config: previous });
    }
  });

  test.each(["blue", "red"] as const)("field wall endpoints do not add a wave to the trench approach (%s)", async (origin) => {
    const toml = readFileSync(bundledFieldPath, "utf8");
    const previous = useRobotStore.getState().config;
    let handle: InstanceType<typeof generated.PackHandle> | undefined;
    try {
      useRobotStore.setState({ config: structuredClone(DEFAULT_ROBOT) });
      handle = new generated.PackHandle(toml, robotPlanningRadiusM());
      const transform = (p: { x: number; y: number }) => origin === "red"
        ? { x: 16.541 - p.x, y: 8.0693 - p.y } : p;
      for (const startY of [7.6565, 7.6566, 8.0693, 8.786951492537312, 9.7]) {
        for (const reverse of [false, true]) {
          const points = [
            { x: 9.227162313432835, y: startY },
            { x: 3.2344175311203323, y: 0.5255430497925313 },
            { x: 2.5223309128630707, y: 5.527308091286308 },
            { x: 2.99342723880597, y: 6.688466417910448 },
          ].map(transform);
          if (reverse) points.reverse();
          const waypoints = points.map((p, i) => ({ ...p, heading: i === 0 ? { fixedRad: 0 } : "any" as const }));
          const request = buildRoutedPlanRequest({
            waypoints, origin, footprint: previewFootprint(waypoints), maxV: 4.5, maxA: 3, maxC: 8.1,
          }, 4000);
          const receipt = generated.plan_preview_routed_with_waypoints(handle, JSON.stringify(request));
          try {
            const samples = receipt.take_samples();
            const times = receipt.take_waypoint_times();
            expect(times).toHaveLength(4);
            expect(times[0]).toBe(0);
            expect(times[3]).toBeCloseTo(samples[samples.length - PREVIEW_STRIDE], 10);
            let previousY = startY;
            let rising = false;
            for (let n = 0; n < samples.length / PREVIEW_STRIDE; n++) {
              const i = reverse ? samples.length - (n + 1) * PREVIEW_STRIDE : n * PREVIEW_STRIDE;
              if (reverse ? samples[i] < times[2] : samples[i] > times[1]) break;
              const p = transform({ x: samples[i + 1], y: samples[i + 2] });
              if (rising) expect(p.y, `startY=${startY}, reverse=${reverse}, sample=${n}`).toBeGreaterThanOrEqual(previousY - 1e-9);
              rising ||= p.y > previousY + 1e-9;
              previousY = p.y;
              expect(samples[i + 3]).toBeCloseTo(0, 10);
            }
            for (const point of points) {
              let nearest = Infinity;
              for (let i = 0; i < samples.length; i += PREVIEW_STRIDE) {
                nearest = Math.min(nearest, Math.hypot(samples[i + 1] - point.x, samples[i + 2] - point.y));
              }
              expect(nearest).toBeLessThan(0.005);
            }
          } finally {
            receipt.free();
          }
        }
      }
    } finally {
      handle?.free();
      useRobotStore.setState({ config: previous });
    }
  });

  test.each(["blue", "red"] as const)("a long following leg swings wide of the trench only where that is faster (%s)", async (origin) => {
    const toml = readFileSync(bundledFieldPath, "utf8");
    const previous = useRobotStore.getState().config;
    let handle: InstanceType<typeof generated.PackHandle> | undefined;
    try {
      useRobotStore.setState({ config: structuredClone(DEFAULT_ROBOT) });
      handle = new generated.PackHandle(toml, robotPlanningRadiusM());
      const transform = (p: { x: number; y: number }) => origin === "red"
        ? { x: 16.541 - p.x, y: 8.0693 - p.y } : p;
      // with the time each takes on the stock curves, forward and reversed
      for (const { firstVia, stockS } of [
        { firstVia: { x: 2.5137515560165973, y: 1.1439396766169159 }, stockS: [5.956, 6.023] },
        { firstVia: { x: 1.6252972636815928, y: 0.8250522388059705 }, stockS: [6.601, 6.658] },
        { firstVia: { x: 1.6252972636815928, y: 1.1439396766169159 }, stockS: [6.221, 6.242] },
        { firstVia: { x: 2.5137515560165973, y: 0.8250522388059705 }, stockS: [6.399, 6.43] },
      ]) {
        for (const reverse of [false, true]) {
          const points = [
            { x: 6.03128786307054, y: 2.8677074688796687 },
            firstVia,
            { x: 2.5137515560165973, y: 6.908584543568465 },
            { x: 4.015139004149377, y: 7.517718879668051 },
          ].map(transform);
          if (reverse) points.reverse();
          const waypoints = points.map((p, i) => ({ ...p, heading: i === 0 ? { fixedRad: 0 } : "any" as const }));
          const request = buildRoutedPlanRequest({
            waypoints, origin, footprint: previewFootprint(waypoints), maxV: 4.5, maxA: 3, maxC: 8.1,
          }, 4000);
          const receipt = generated.plan_preview_routed_with_waypoints(handle, JSON.stringify(request));
          try {
            const samples = receipt.take_samples();
            const times = receipt.take_waypoint_times();
            expect(times).toHaveLength(4);
            expect(times[0]).toBe(0);
            expect(times[3]).toBeCloseTo(samples[samples.length - PREVIEW_STRIDE], 10);
            const startX = 6.03128786307054;
            const trenchY: number[] = [];
            let farthestX = startX;
            let nearestX = startX;
            for (let n = 0; n < samples.length / PREVIEW_STRIDE; n++) {
              const i = reverse ? samples.length - (n + 1) * PREVIEW_STRIDE : n * PREVIEW_STRIDE;
              if (reverse ? samples[i] < times[2] : samples[i] > times[1]) break;
              const p = transform({ x: samples[i + 1], y: samples[i + 2] });
              // it leaves away from the trench at most once, and never turns back out
              if (p.x > farthestX) {
                expect(nearestX, `reverse=${reverse}, sample=${n}`).toBeGreaterThanOrEqual(startX - 1e-9);
                farthestX = p.x;
              }
              nearestX = Math.min(nearestX, p.x);
              expect(p.x - Math.min(nearestX, startX), `reverse=${reverse}, sample=${n}`).toBeLessThan(
                nearestX < startX - 1e-9 ? 0.005 : 0.4);
              if (p.x >= 4.05 && p.x <= 5.26 && p.y < 1.3) trenchY.push(p.y);
              expect(samples[i + 3]).toBeCloseTo(0, 10);
            }
            expect(trenchY.length).toBeGreaterThan(0);
            expect(Math.max(...trenchY) - Math.min(...trenchY)).toBeLessThan(0.04);
            const drive = `reverse=${reverse}, via=(${firstVia.x}, ${firstVia.y})`;
            if (farthestX > startX + 0.005) expect(times[3], drive).toBeLessThan(stockS[reverse ? 1 : 0] - 0.4);
            else expect(times[3], drive).toBeLessThan(stockS[reverse ? 1 : 0] + 0.01);
            let finalY = 6.908584543568465;
            for (let n = 0; n < samples.length / PREVIEW_STRIDE; n++) {
              const i = reverse ? samples.length - (n + 1) * PREVIEW_STRIDE : n * PREVIEW_STRIDE;
              if (reverse ? samples[i] > times[1] : samples[i] < times[2]) continue;
              const p = transform({ x: samples[i + 1], y: samples[i + 2] });
              expect(p.y, drive).toBeGreaterThanOrEqual(finalY - 0.02);
              finalY = Math.max(finalY, p.y);
            }
            for (let i = 0; i < points.length; i++) {
              let nearest = Infinity;
              for (let j = 0; j < samples.length; j += PREVIEW_STRIDE) {
                nearest = Math.min(nearest, Math.hypot(samples[j + 1] - points[i].x, samples[j + 2] - points[i].y));
              }
              expect(nearest).toBeLessThan(0.005);
            }
          } finally {
            receipt.free();
          }
        }
      }
    } finally {
      handle?.free();
      useRobotStore.setState({ config: previous });
    }
  });

  test.each(([
    { origin: "blue", trenchToTrench: false },
    { origin: "red", trenchToTrench: false },
    { origin: "blue", trenchToTrench: true },
    { origin: "red", trenchToTrench: true },
  ] as const).flatMap((route) => [0, 0.10].map((obstacleMarginM) => ({ ...route, obstacleMarginM }))))("right trench routes use nearby exits ($origin, across=$trenchToTrench, margin=$obstacleMarginM)", async ({ origin, trenchToTrench, obstacleMarginM }) => {
    const toml = readFileSync(bundledFieldPath, "utf8");
    const previous = useRobotStore.getState().config;
    let handle: InstanceType<typeof generated.PackHandle> | undefined;
    try {
      useRobotStore.setState({ config: {
        ...structuredClone(DEFAULT_ROBOT),
        drivetrain: { length: "30 in", width: "30 in" },
        bumper: { ...DEFAULT_ROBOT.bumper, front: "3.25 in", back: "3.25 in", left: "3.25 in", right: "3.25 in" },
      } });
      const mirror = (p: { x: number; y: number }) => ({ x: 16.541 - p.x, y: 8.0693 - p.y });
      const trench = resolvedPackShapes(parsePackToml(toml))
        .find((s) => s.id === "trenchRight" && s.alliance === "blue");
      if (!trench || trench.geom.kind !== "rect") throw new Error("Missing blue trench cap");
      // center the start between the field wall and the current trench cap.
      const blueStart = { x: 4.522, y: trench.geom.minM[1] * 0.5 };
      const blueGoal = trenchToTrench ? mirror(blueStart) : { x: 6.125, y: 2.682 };
      const start = origin === "red" ? mirror(blueStart) : blueStart;
      const goal = origin === "red" ? mirror(blueGoal) : blueGoal;
      const waypoints = [
        { ...start, heading: { fixedRad: 0 } },
        { ...goal, heading: "any" as const },
      ];
      const footprint = previewFootprint(waypoints);
      expect(robotPlanningRadiusM()).toBeCloseTo(Math.SQRT2 * 0.464, 12);
      handle = new generated.PackHandle(toml, robotPlanningRadiusM());
      const request = buildRoutedPlanRequest({ waypoints, origin, footprint, obstacleMarginM, maxV: 3, maxA: 3, maxC: 3 }, 1000);
      let first: Float64Array | undefined;
      for (let attempt = 0; attempt < 2; attempt++) {
        const samples = generated.plan_preview_routed(handle, JSON.stringify(request));
        if (first) expect(samples).toEqual(first);
        first = samples;
        let distance = 0;
        for (let offset = 0; offset < samples.length; offset += PREVIEW_STRIDE) {
          const x = samples[offset + 1], y = samples[offset + 2];
          expect(samples[offset + 3]).toBeCloseTo(0, 10);
          const roundingBand = Math.max(0.02, obstacleMarginM);
          expect(y).toBeGreaterThanOrEqual(Math.min(start.y, goal.y) - roundingBand);
          expect(y).toBeLessThanOrEqual(Math.max(start.y, goal.y) + roundingBand);
          if (offset > 0) distance += Math.hypot(x - samples[offset - 4], y - samples[offset - 3]);
          for (const [fx, fy] of footprint.vertices) {
            expect(x + fx).toBeGreaterThanOrEqual(obstacleMarginM - 1e-7);
            expect(x + fx).toBeLessThanOrEqual(16.541 - obstacleMarginM + 1e-7);
            expect(y + fy).toBeGreaterThanOrEqual(obstacleMarginM - 1e-7);
            expect(y + fy).toBeLessThanOrEqual(8.0693 - obstacleMarginM + 1e-7);
          }
        }
        expect(distance).toBeLessThan(trenchToTrench ? 12 : 4);
        expect(samples[1]).toBeCloseTo(start.x, 9);
        expect(samples[2]).toBeCloseTo(start.y, 9);
        expect(samples[samples.length - 4]).toBeCloseTo(goal.x, 9);
        expect(samples[samples.length - 3]).toBeCloseTo(goal.y, 9);
      }
    } finally {
      handle?.free();
      useRobotStore.setState({ config: previous });
    }
  });

  test.each([
    ["front", 0], ["back", Math.PI], ["left", -Math.PI / 2], ["right", Math.PI / 2],
  ] as const)("the %s bumper changes the route and clears a wall", async (side, heading) => {
    const toml = `[meta]
name="bumper clearance"
year=2026
version=1
[field]
lengthM=12.0
widthM=12.0
origin="alwaysBlue"
symmetry="none"
[[obstacles]]
id="wall"
shape="rectangle"
minM=[5.6,4.0]
maxM=[6.6,6.0]
`;
    const previous = useRobotStore.getState().config;
    try {
      for (const thickness of [0, 0.4]) {
        useRobotStore.setState({ config: { ...structuredClone(DEFAULT_ROBOT),
          drivetrain: { length: "0.6 m", width: "0.6 m" },
          bumper: { ...DEFAULT_ROBOT.bumper, front: "0 m", back: "0 m", left: "0 m", right: "0 m", [side]: `${thickness} m` },
        } });
        const waypoints = [{ x: 5, y: 2, heading: { fixedRad: heading } }, { x: 5, y: 8, heading: "any" as const }];
        const handle = new generated.PackHandle(toml, robotPlanningRadiusM());
        try {
          const request = buildRoutedPlanRequest({ waypoints, maxV: 2, maxA: 2, maxC: 2, footprint: previewFootprint(waypoints) }, 1000);
          const samples = generated.plan_preview_routed(handle, JSON.stringify(request));
          expect(samples.length).toBe(5000);
          let detour = 0;
          for (let offset = 0; offset < samples.length; offset += 5) {
            const x = samples[offset + 1], y = samples[offset + 2];
            expect(samples[offset + 3]).toBeCloseTo(heading, 8);
            const overlaps = x + 0.3 + thickness > 5.6 + 1e-7 && x - 0.3 < 6.6 - 1e-7
              && y + 0.3 > 4 + 1e-7 && y - 0.3 < 6 - 1e-7;
            expect(overlaps, `bumper contact at ${x}, ${y}`).toBe(false);
            detour = Math.max(detour, Math.abs(x - 5));
          }
          if (thickness === 0) expect(detour).toBeLessThan(1e-7);
          else expect(detour).toBeGreaterThan(0.09);
          expect(samples[samples.length - 4]).toBeCloseTo(5, 4);
          expect(samples[samples.length - 3]).toBeCloseTo(8, 4);
        } finally { handle.free(); }
      }
    } finally { useRobotStore.setState({ config: previous }); }
  });

  test("a targeted crossing reaches the required point and preserves or explicitly changes facing", async () => {
    const toml = '[meta]\nname = "Crossing targets"\nyear = 2026\nversion = 1\n[field]\nlengthM = 20\nwidthM = 20\norigin = "alwaysBlue"\nsymmetry = "none"\n[[terrain]]\nid = "bump"\nshape = "rectangle"\nminM = [9, 1]\nmaxM = [10, 6]\nalliance = "neutral"\n';
    const handle = new generated.PackHandle(toml, 0.3);
    try {
      for (const required of [undefined, 0, -0.9]) {
        const request = buildRoutedPlanRequest({
          waypoints: [{ x: 2, y: 2, heading: { fixedRad: 0.7 } }, { x: 18, y: 2, heading: "any", crossings: [
            { terrainId: "bump", allowanceM: 0, target: { xM: 9.5, yM: 3.5, ...(required !== undefined ? { headingRad: required } : {}), poseId: "center" } },
          ] }], maxV: 3, maxA: 2, maxC: 2,
        }, 400);
        const flat = generated.plan_preview_routed(handle, JSON.stringify(request));
        let closest = Infinity, crossings = 0;
        for (let offset = 0; offset < flat.length; offset += PREVIEW_STRIDE) {
          const x = flat[offset + 1], y = flat[offset + 2], heading = flat[offset + 3];
          closest = Math.min(closest, Math.hypot(x - 9.5, y - 3.5));
          if (x >= 9 && x <= 10) {
            crossings += 1;
            expect(heading).toBeCloseTo(required ?? 0.7, 8);
          }
        }
        expect(closest).toBeLessThan(0.04);
        expect(crossings).toBeGreaterThan(0);
        request.targets[0].cross = [{ id: "bump", target: { xM: 8, yM: 3.5 } }];
        expect(() => generated.plan_preview_routed(handle, JSON.stringify(request))).toThrow();
      }
    } finally {
      handle.free();
    }
  });

  test("builtin pack + two points across the hub -> non-empty plan that avoids the hub bbox", async () => {

    // the builtin pack TOML, exactly as the app supplies it: hydrate-time
    // default active pack (REBUILT 2026) -> getActivePackToml().
    localStorage.clear();
    usePackStore.setState(usePackStore.getInitialState(), true);
    await usePackStore.getState().hydrate();
    expect(usePackStore.getState().activePackId).toBe("preset-rebuilt-2026");
    const toml = usePackStore.getState().getActivePackToml();
    expect(toml).toBeTruthy();

    const controller = createPlanWorkerController({
      planPreview: generated.plan_preview_with_waypoints,
      parsePack: generated.parse_pack,
      makePackHandle: (packToml, robotRadiusM) => new generated.PackHandle(packToml, robotRadiusM),
      planRouted: (handle, requestJson) =>
        generated.plan_preview_routed_with_waypoints(handle as Parameters<typeof generated.plan_preview_routed>[0], requestJson),
    });
    try {
      const receipt = controller.handle("packLoad", { token: "smoke", packToml: toml!, robotRadiusM: 0.45 }) as {
        length: number; width: number; shapes: unknown[];
      };
      expect(receipt.length).toBeCloseTo(16.541, 3);
      expect(receipt.width).toBeCloseTo(8.0693, 3);
      expect(receipt.shapes.length).toBeGreaterThan(0);

      // start left of the hub, target right of it; the straight line passes
      // clean through the hub obstacle ([4.0005,3.4312]..[5.2292,4.638]).
      const request = buildRoutedPlanRequest({
        waypoints: [
          { x: 2.0, y: 4.0, heading: { fixedRad: 0 } },
          { x: 8.0, y: 4.0, heading: "any" },
        ],
        maxV: 4, maxA: 3, maxC: 3,
      }, 240);
      const result = controller.handle("planRouted", { token: "smoke", requestJson: JSON.stringify(request) }) as PlanWorkerResult;
      const flat = result.samples;

      const plan = toPlanResult(flat, PREVIEW_STRIDE, result.waypointTimes);
      expect(plan.stride).toBe(PREVIEW_STRIDE);
      expect(plan.count).toBe(240);
      expect(plan.duration).toBeGreaterThan(0);

      const point = (i: number): [number, number] => [flat[i * 5 + 1], flat[i * 5 + 2]];
      const [sx, sy] = point(0);
      const [ex, ey] = point(plan.count - 1);
      expect(sx).toBeCloseTo(2.0, 6);
      expect(sy).toBeCloseTo(4.0, 6);
      expect(ex).toBeCloseTo(8.0, 3);
      expect(ey).toBeCloseTo(4.0, 3);

      // the guarantee: the polyline never enters the hub's bounding box.
      const HUB = { minX: 4.0005, minY: 3.4312, maxX: 5.2292, maxY: 4.638 };
      const insideHub = (x: number, y: number) =>
        x > HUB.minX && x < HUB.maxX && y > HUB.minY && y < HUB.maxY;
      for (let i = 0; i < plan.count; i++) {
        const [x, y] = point(i);
        expect(insideHub(x, y), `sample ${i} (${x}, ${y}) is inside the hub bbox`).toBe(false);
        if (i > 0) {
          const [px, py] = point(i - 1);
          const mx = (px + x) / 2, my = (py + y) / 2;
          expect(insideHub(mx, my), `midpoint before sample ${i} (${mx}, ${my}) is inside the hub bbox`).toBe(false);
        }
      }
    } finally {
      controller.destroy();
    }
  }, 30000);

  // the request carries the leg's crossing, so the drawn route enters the same
  // terrain the generated source drives through.
  test("a leg marked .cross(bumpLeft) draws a route that enters bumpLeft", async () => {
    localStorage.clear();
    usePackStore.setState(usePackStore.getInitialState(), true);
    await usePackStore.getState().hydrate();
    const toml = usePackStore.getState().getActivePackToml()!;

    const controller = createPlanWorkerController({
      planPreview: generated.plan_preview_with_waypoints,
      parsePack: generated.parse_pack,
      makePackHandle: (packToml, robotRadiusM) => new generated.PackHandle(packToml, robotRadiusM),
      planRouted: (handle, requestJson) =>
        generated.plan_preview_routed_with_waypoints(handle as Parameters<typeof generated.plan_preview_routed>[0], requestJson),
    });
    try {
      controller.handle("packLoad", { token: "x", packToml: toml, robotRadiusM: 0.45 });
      const BUMP_LEFT = { minX: 4.1, minY: 4.65, maxX: 5.18, maxY: 6.45 };
      const inBump = (x: number, y: number) =>
        x >= BUMP_LEFT.minX && x <= BUMP_LEFT.maxX && y >= BUMP_LEFT.minY && y <= BUMP_LEFT.maxY;

      const plan = (cross: boolean) => {
        const req = buildRoutedPlanRequest({
          waypoints: [
            { x: 2.6, y: 2.5, heading: { fixedRad: 0 } },
            { x: 8.0, y: 5.5, heading: "any",
              ...(cross ? { crossings: [{ terrainId: "bumpLeft", allowanceM: 0 }] } : {}) },
          ],
          maxV: 4, maxA: 3, maxC: 3,
        }, 240);
        const { samples: flat } = controller.handle("planRouted", { token: "x", requestJson: JSON.stringify(req) }) as PlanWorkerResult;
        let hits = 0;
        for (let i = 0; i < 240; i++) if (inBump(flat[i * 5 + 1], flat[i * 5 + 2])) hits++;
        return hits;
      };

      // the request is what changed: without the crossing the planner has no
      // reason to enter the bump, with it the route must.
      expect(plan(true)).toBeGreaterThan(0);
      expect(plan(false)).toBe(0);
    } finally {
      controller.destroy();
    }
  }, 30000);

  // A crossing belongs to the leg that reaches its target. Threaded ahead of
  // every waypoint instead, the route reaches the terrain first and comes back
  // for the waypoint it skipped.
  test("a crossing on the last leg is driven after the earlier waypoint, not before it", async () => {
    localStorage.clear();
    usePackStore.setState(usePackStore.getInitialState(), true);
    await usePackStore.getState().hydrate();
    const toml = usePackStore.getState().getActivePackToml()!;

    const controller = createPlanWorkerController({
      planPreview: generated.plan_preview_with_waypoints,
      parsePack: generated.parse_pack,
      makePackHandle: (packToml, robotRadiusM) => new generated.PackHandle(packToml, robotRadiusM),
      planRouted: (handle, requestJson) =>
        generated.plan_preview_routed_with_waypoints(handle as Parameters<typeof generated.plan_preview_routed>[0], requestJson),
    });
    try {
      controller.handle("packLoad", { token: "y", packToml: toml, robotRadiusM: 0.45 });
      const MID = { x: 2.0, y: 7.0 };
      const req = buildRoutedPlanRequest({
        waypoints: [
          { x: 2.6, y: 2.5, heading: { fixedRad: 0 } },
          { x: MID.x, y: MID.y, heading: "any" },
          { x: 8.0, y: 5.5, heading: "any", crossings: [{ terrainId: "bumpLeft", allowanceM: 0 }] },
        ],
        maxV: 4, maxA: 3, maxC: 3,
      }, 300);
      const { samples: flat } = controller.handle("planRouted", { token: "y", requestJson: JSON.stringify(req) }) as PlanWorkerResult;

      const BUMP_LEFT = { minX: 4.1, minY: 4.65, maxX: 5.18, maxY: 6.45 };
      let firstInBump = -1, reachedMid = -1;
      for (let i = 0; i < 300; i++) {
        const x = flat[i * 5 + 1], y = flat[i * 5 + 2];
        if (reachedMid < 0 && Math.hypot(x - MID.x, y - MID.y) < 0.4) reachedMid = i;
        if (firstInBump < 0 && x >= BUMP_LEFT.minX && x <= BUMP_LEFT.maxX
            && y >= BUMP_LEFT.minY && y <= BUMP_LEFT.maxY) firstInBump = i;
      }
      expect(reachedMid, "route never reached the middle waypoint").toBeGreaterThan(-1);
      expect(firstInBump, "route never crossed the terrain it was told to").toBeGreaterThan(-1);
      expect(firstInBump).toBeGreaterThan(reachedMid);
    } finally {
      controller.destroy();
    }
  }, 30000);
});
