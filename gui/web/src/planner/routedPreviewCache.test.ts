import { beforeEach, expect, test, vi } from "vitest";
import { ensureActivePackLoaded, invalidateActivePackLoad, planPreviewRouted, previewFootprint, robotPlanningRadiusM, TerrainTargetPreviewError } from "./routedPreviewCache";
import { buildRoutedPlanRequest } from "./buildRoutedPlanRequest";
import { usePackStore, packDocFromGamePack } from "../features/packs/packStore";
import { useRobotStore, DEFAULT_ROBOT } from "../features/robot/robotStore";
import { useSettingsStore } from "../features/settings/settingsStore";
import { PRESETS } from "../features/packs/presets";
import type { PackReceipt, PlannerService, PlanResult, RoutedPlanRequest } from "./types";
import type { Waypoint } from "../features/paths/pathEditorStore";

const plan = (dur: number): PlanResult => ({ samples: new Float64Array([0, 0, 0, 0, 0, dur, 1, 1, 0, 0]), stride: 5, count: 2, duration: dur });

function mockPlanner(over: Partial<PlannerService> = {}): PlannerService & { loadPack: ReturnType<typeof vi.fn>; planRouted: ReturnType<typeof vi.fn>; planPreview: ReturnType<typeof vi.fn> } {
  return {
    init: async () => {},
    parsePack: async () => ({ length: 16, width: 8, shapes: [] }),
    planPreview: vi.fn(async () => plan(1)),
    loadPack: vi.fn(async () => ({ length: 16.541, width: 8.0693, fieldCenter: [8.2705, 4.03465] as [number, number], symmetry: 0, shapes: [] })),
    planRouted: vi.fn(async () => plan(2)),
    ...over,
  } as PlannerService & { loadPack: ReturnType<typeof vi.fn>; planRouted: ReturnType<typeof vi.fn>; planPreview: ReturnType<typeof vi.fn> };
}

const WPS = [
  { x: 2, y: 4, heading: { fixedRad: 0 } as const },
  { x: 8, y: 4, heading: "any" as const },
];
const INPUTS = { waypoints: WPS, maxV: 4, maxA: 3, maxC: 3 };

test.each([false, true])("robot angular limits reach the routed planner with a pack=%s", async (withPack) => {
  if (withPack) activatePack();
  useRobotStore.getState().setRobot({ maxAngularVelocityRadS: 2, maxAngularAccelerationRadS2: 4 });
  const planner = mockPlanner();
  await planPreviewRouted(planner, { ...INPUTS, robotLimits: false });
  expect(planner.planPreview).not.toHaveBeenCalled();
  expect(planner.planRouted.mock.calls[0][0]).toMatchObject({ max_angular_velocity_rad_s: 2, max_angular_acceleration_rad_s2: 4 });
  // a custom limit left blank is not stated in code, and the robot takes the limit its drivetrain gives
  useRobotStore.getState().setRobot({ maxAngularVelocityRadS: 0, maxAngularAccelerationRadS2: 0 });
  await planPreviewRouted(planner, INPUTS);
  expect(planner.planPreview).not.toHaveBeenCalled();
  expect(planner.planRouted.mock.lastCall![0]).toMatchObject({ max_angular_velocity_rad_s: 12.7776, max_angular_acceleration_rad_s2: 30.6012 });
});

test("the robot's Speed.FULL lowers the limits a path asks for, and a path on robot defaults takes it", async () => {
  // a 3 m/s default velocity is the robot's Speed.FULL velocity, which robot code lowers every leg to
  useSettingsStore.setState({ maxV: 3, autoPathLimits: { maxV: false, maxA: true, maxC: true } });
  const planner = mockPlanner();
  await planPreviewRouted(planner, { ...INPUTS, maxV: 4.5, maxA: 3, maxC: 8.1,
    waypoints: [WPS[0], { x: 5, y: 4, heading: "any", maxVel: 4 }, { x: 8, y: 4, heading: "any", preset: "FULL" }] });
  const own = planner.planRouted.mock.lastCall![0] as RoutedPlanRequest;
  expect(own.constraints).toMatchObject({ max_velocity_mps: 3, max_acceleration_mps2: 3, max_centripetal_mps2: 8.1 });
  expect(own.targets[0].constraints).toBeUndefined();
  expect(own.targets[1].constraints).toMatchObject({ max_velocity_mps: 3, max_acceleration_mps2: 8.819, max_centripetal_mps2: 8.819 });
  // a stale snapshot of the defaults in a path that follows them is not planned with
  await planPreviewRouted(planner, { ...INPUTS, maxV: 4.5, maxA: 3, maxC: 8.1, robotLimits: true });
  expect((planner.planRouted.mock.lastCall![0] as RoutedPlanRequest).constraints)
    .toMatchObject({ max_velocity_mps: 3, max_acceleration_mps2: 8.819, max_centripetal_mps2: 8.819 });
  // and the robot turns at that velocity over its module radius
  expect(planner.planRouted.mock.lastCall![0]).toMatchObject({ max_angular_velocity_rad_s: 7.6033, max_angular_acceleration_rad_s2: 30.6012 });
});

test("measured limits lower the preview as they lower the robot's Speed.FULL", async () => {
  useRobotStore.getState().setRobot({ tuning: { measured: { maxVelocity: 1.5, maxAcceleration: 1 } } });
  const planner = mockPlanner();
  await planPreviewRouted(planner, { ...INPUTS, robotLimits: true });
  expect((planner.planRouted.mock.lastCall![0] as RoutedPlanRequest).constraints)
    .toMatchObject({ max_velocity_mps: 1.5, max_acceleration_mps2: 1, max_centripetal_mps2: 8.819 });
  await planPreviewRouted(planner, { ...INPUTS, maxV: 4.5, maxA: 3, maxC: 8.1 });
  expect((planner.planRouted.mock.lastCall![0] as RoutedPlanRequest).constraints)
    .toMatchObject({ max_velocity_mps: 1.5, max_acceleration_mps2: 1, max_centripetal_mps2: 8.1 });
});

test("angular limits are captured before the pack load awaits", async () => {
  useRobotStore.getState().setRobot({ maxAngularAccelerationRadS2: 4 });
  let release!: () => void;
  const loading = new Promise<void>((resolve) => { release = resolve; });
  const planner = mockPlanner({ loadPack: vi.fn(async () => {
    await loading;
    return { length: 20, width: 10, fieldCenter: [10, 5], symmetry: 0, shapes: [] } as PackReceipt;
  }) });
  const request = planPreviewRouted(planner, INPUTS);
  useRobotStore.getState().setRobot({ maxAngularAccelerationRadS2: 8 });
  release();
  await request;
  expect(planner.planRouted.mock.calls[0][0].max_angular_acceleration_rad_s2).toBe(4);
});

test("invalid or unplannable angular limits never fall back to unlimited geometry", async () => {
  const planner = mockPlanner({ planRouted: vi.fn(async () => { throw new Error("turn cannot be planned"); }) });
  useRobotStore.getState().setRobot({ maxAngularAccelerationRadS2: 4 });
  await expect(planPreviewRouted(planner, INPUTS)).rejects.toThrow("turn cannot be planned");
  useRobotStore.getState().setRobot({ maxAngularAccelerationRadS2: -1 });
  await expect(planPreviewRouted(planner, INPUTS)).rejects.toThrow("Angular acceleration");
  expect(planner.planPreview).not.toHaveBeenCalled();
});

test("speed zones without a game pack still use the core's per-leg limits", async () => {
  const planner = mockPlanner();
  const inputs = { ...INPUTS, constraintZones: [{ id: "slow", name: "Slow", startT: 0, endT: 1, maxVel: 1, maxAccel: 0.5 }] };
  const result = await planPreviewRouted(planner, inputs);
  expect(result).toMatchObject({ routed: false, reason: "No game pack selected." });
  expect(planner.planPreview).not.toHaveBeenCalled();
  expect(planner.planRouted.mock.calls[0][0].targets[0].constraints).toMatchObject({ max_velocity_mps: 1, max_acceleration_mps2: 0.5 });
  expect(planner.loadPack.mock.calls[0][0]).toContain('origin = "fieldCenter"');
  await planPreviewRouted(planner, inputs);
  expect(planner.loadPack).toHaveBeenCalledTimes(1);
  activatePack();
  await planPreviewRouted(planner, inputs);
  expect(planner.loadPack).toHaveBeenCalledTimes(2);
  expect(planner.loadPack.mock.calls[1][0]).toContain("REBUILT 2026");
});

test("an empty-field limit failure is not replaced by an unlimited preview", async () => {
  const planner = mockPlanner({ planRouted: vi.fn(async () => { throw new Error("invalid leg limit"); }) });
  await expect(planPreviewRouted(planner, { ...INPUTS,
    waypoints: [WPS[0], { ...WPS[1], maxVel: 0 }],
  })).rejects.toThrow("invalid leg limit");
  expect(planner.planPreview).not.toHaveBeenCalled();
});

function activatePack(updatedAt = 0) {
  const p = structuredClone(PRESETS[0]);
  p.updatedAt = updatedAt;
  usePackStore.setState({ packs: { [p.id]: packDocFromGamePack(p) }, activePackId: p.id });
}

beforeEach(() => {
  usePackStore.setState(usePackStore.getInitialState(), true);
  useRobotStore.setState({ config: structuredClone(DEFAULT_ROBOT), hydrated: true });
  useSettingsStore.setState({ maxV: 4.5, maxA: 3, maxC: 8.1, autoPathLimits: { maxV: true, maxA: true, maxC: true } });
});

test("an avoided waypoint identifies the zone and never dispatches a preview", async () => {
  const pack = structuredClone(PRESETS[0]);
  pack.shapes.push({
    id: "neutralZone", bucket: "region", alliance: "neutral",
    geom: { kind: "rect", minM: [5.2291, 0], maxM: [11.3119, 8.0693] },
  });
  usePackStore.setState({ packs: { [pack.id]: packDocFromGamePack(pack) }, activePackId: pack.id });
  const planner = mockPlanner();
  await expect(planPreviewRouted(planner, { ...INPUTS,
    waypoints: [WPS[0], { x: 2, y: 2, heading: "any" }, { x: 5.614, y: 0.971, heading: "any" }],
    avoidZones: [{ kind: "zone", id: "neutralZone" }],
  })).rejects.toThrow('Waypoint 2 is inside avoided zone "neutralZone". Move the waypoint or remove this avoidance.');
  expect(planner.planRouted).not.toHaveBeenCalled();
  expect(planner.planPreview).not.toHaveBeenCalled();
});

test.each([
  { kind: "circle" as const, cx: 2, cy: 4, r: 1 },
  { kind: "square" as const, cx: 2, cy: 4, side: 2 },
  { kind: "rect" as const, minX: 1, minY: 3, maxX: 3, maxY: 5 },
])("custom $kind avoidance distinguishes starting inside from targeting inside", async (region) => {
  activatePack();
  const planner = mockPlanner();
  await expect(planPreviewRouted(planner, { ...INPUTS, avoidZones: [region] })).resolves.toMatchObject({ routed: true });
  await expect(planPreviewRouted(planner, { ...INPUTS, waypoints: [...WPS].reverse(), avoidZones: [region] })).rejects.toThrow('Waypoint 1 is inside avoided zone 1.');
  expect(planner.planRouted).toHaveBeenCalledTimes(1);
});

test("named avoidance validation follows mirrorH bounds", async () => {
  const pack = structuredClone(PRESETS[0]);
  pack.shapes = [{ id: "left", bucket: "region", alliance: "neutral", mirrorH: "right",
    geom: { kind: "rect", minM: [2, 5], maxM: [4, 6] } }];
  usePackStore.setState({ packs: { [pack.id]: packDocFromGamePack(pack) }, activePackId: pack.id });
  const planner = mockPlanner();
  await expect(planPreviewRouted(planner, { ...INPUTS,
    waypoints: [WPS[0], { x: 3, y: pack.fieldWid - 5.5, heading: "any" }],
    avoidZones: [{ kind: "zone", id: "right" }],
  })).rejects.toThrow('Waypoint 1 is inside avoided zone "right"');
  expect(planner.planRouted).not.toHaveBeenCalled();
});

test("zone constraints fail visibly instead of falling back to unconstrained geometry", async () => {
  activatePack();
  const planner = mockPlanner({ planRouted: vi.fn(async () => { throw new Error("region is unreachable"); }) });
  for (const extra of [
    { avoidZones: [{ kind: "circle" as const, cx: 5, cy: 4, r: 1 }] },
    { disableZones: ["protected"] }, { enableZones: ["protected"] },
    { waypoints: WPS.map((waypoint, i) => i === 1 ? { ...waypoint, keepIn: { kind: "zone" as const, id: "driveArea" } } : waypoint) },
  ]) await expect(planPreviewRouted(planner, { ...INPUTS, ...extra })).rejects.toThrow(/region is unreachable/);
  expect(planner.planPreview).not.toHaveBeenCalled();
});

test.each(["purePursuit", "regulatedPursuit", "stanley", "adaptive", "decoupled", "governed", "learning", "selfTuning", "advanced"])(
  "a saved %s control cannot produce a substituted planner preview", async (follow) => {
    activatePack();
    const planner = mockPlanner();
    for (const index of [0, 1]) {
      const waypoints = WPS.map((waypoint, i) => i === index ? { ...waypoint, follow } : waypoint);
      await expect(planPreviewRouted(planner, { ...INPUTS, waypoints })).rejects.toThrow("Use standard control");
    }
    expect(planner.planRouted).not.toHaveBeenCalled();
    expect(planner.planPreview).not.toHaveBeenCalled();
  },
);

test("robotPlanningRadiusM is the bumper-inclusive footprint half-diagonal", () => {
  // DEFAULT_ROBOT: 26 in frame + 3.25 in bumpers per side -> 0.8255 m square.
  const r = robotPlanningRadiusM();
  expect(r).toBeGreaterThan(0.4);
  expect(r).toBeLessThan(1.0);
});

test("asymmetric bumpers retain their distance from the drivetrain origin", () => {
  useRobotStore.setState({ config: { ...structuredClone(DEFAULT_ROBOT),
    drivetrain: { length: "0.6 m", width: "0.6 m" },
    bumper: { ...DEFAULT_ROBOT.bumper, front: "0.4 m", back: "0 m", left: "0.1 m", right: "0 m" },
  } });
  const request = buildRoutedPlanRequest({ ...INPUTS, footprint: previewFootprint(WPS) });
  expect(Math.max(...request.footprint!.vertices.map(([x]) => x))).toBeCloseTo(0.7);
  expect(Math.min(...request.footprint!.vertices.map(([x]) => x))).toBeCloseTo(-0.3);
  expect(Math.max(...request.footprint!.vertices.map(([, y]) => y))).toBeCloseTo(0.4);
  expect(Math.min(...request.footprint!.vertices.map(([, y]) => y))).toBeCloseTo(-0.3);
  expect(robotPlanningRadiusM()).toBeCloseTo(Math.hypot(0.7, 0.4), 12);
  const before = JSON.stringify(previewFootprint(WPS));
  useRobotStore.setState(({ config }) => ({ config: { ...config, bumper: { ...config.bumper, front: "0 m", back: "0.4 m" } } }));
  expect(JSON.stringify(previewFootprint(WPS))).not.toBe(before);
});

test("extension assignments stay on their legs and persist until retracted", () => {
  const extension = { frontM: 0.1, backM: 0, leftM: 0, rightM: 0 };
  const waypoints: Waypoint[] = [WPS[0], WPS[1],
    { x: 9, y: 4, heading: "any", extensionMode: "custom", extension },
    { x: 10, y: 4, heading: "any" },
    { x: 11, y: 4, heading: "any", extensionMode: "none" },
  ];
  const request = buildRoutedPlanRequest({ ...INPUTS, waypoints, footprint: previewFootprint(waypoints) });
  expect(request.footprint?.extension?.front_m).toBe(0.1);
  expect(request.targets.map((target) => target.extension)).toEqual([null, undefined, undefined, null]);
  const moved = waypoints.map((waypoint, i) => i === 1 ? { ...waypoint, extensionMode: "custom" as const, extension }
    : i === 2 ? { ...waypoint, extensionMode: undefined, extension: undefined } : waypoint);
  const next = buildRoutedPlanRequest({ ...INPUTS, waypoints: moved, footprint: previewFootprint(moved) });
  expect(next.targets.map((target) => target.extension)).toEqual([undefined, undefined, undefined, null]);
});

test("command-derived extensions change only the affected legs", () => {
  const extension = { frontM: 0.3, backM: 0, leftM: 0, rightM: 0 };
  const waypoints: Waypoint[] = [WPS[0], WPS[1],
    { x: 9, y: 4, heading: "any", events: [{ id: "set", name: "Intake", phase: "before" }] },
    { x: 10, y: 4, heading: "any", events: [{ id: "clear", name: "Retract", phase: "before" }] },
  ];
  const footprint = previewFootprint(waypoints, new Map([
    ["Intake", { kind: "set", ext: extension }], ["Retract", { kind: "clear", ext: null }],
  ]));
  const request = buildRoutedPlanRequest({ ...INPUTS, waypoints, footprint });
  expect(request.targets.map((target) => target.extension)).toEqual([null, undefined, null]);
});

test.each(["-0.1 m", "bad", "Infinity m"])("invalid bumper thickness %s cannot produce a checked route", async (front) => {
  activatePack();
  useRobotStore.setState({ config: { ...structuredClone(DEFAULT_ROBOT), bumper: { ...DEFAULT_ROBOT.bumper, front } } });
  const planner = mockPlanner();
  await expect(planPreviewRouted(planner, INPUTS)).rejects.toThrow(/bumper/i);
  expect(planner.planRouted).not.toHaveBeenCalled();
  expect(planner.planPreview).not.toHaveBeenCalled();
});

test("ensureActivePackLoaded loads once per (pack, revision, radius) and memoizes per planner", async () => {
  activatePack(100);
  const planner = mockPlanner();
  await expect(ensureActivePackLoaded(planner)).resolves.toBe(true);
  await expect(ensureActivePackLoaded(planner)).resolves.toBe(true);
  expect(planner.loadPack).toHaveBeenCalledTimes(1);
  const [toml, radius] = planner.loadPack.mock.calls[0];
  expect(toml).toContain("REBUILT 2026"); // the store-emitted TOML for the active pack
  expect(radius).toBeCloseTo(robotPlanningRadiusM(), 12);

  // A pack revision bump reloads.
  activatePack(200);
  await expect(ensureActivePackLoaded(planner)).resolves.toBe(true);
  expect(planner.loadPack).toHaveBeenCalledTimes(2);
});

test("replacing pack contents at the same revision reloads the worker's pack", async () => {
  activatePack(100);
  const planner = mockPlanner();
  await ensureActivePackLoaded(planner);
  usePackStore.setState((state) => ({ packs: Object.fromEntries(Object.entries(state.packs).map(([id, pack]) => [
    id, { ...pack, toml: pack.toml.replace('"REBUILT 2026"', '"Replacement field"') },
  ])) }));
  await ensureActivePackLoaded(planner);
  expect(planner.loadPack).toHaveBeenCalledTimes(2);
  expect(planner.loadPack.mock.calls[1][0]).toContain("Replacement field");
});

test("a superseded pack load cannot dispatch a route against its replacement", async () => {
  const loadResolvers: ((receipt: PackReceipt) => void)[] = [];
  let workerRevision = 0;
  const planner = mockPlanner({
    loadPack: vi.fn(() => {
      workerRevision += 1;
      return new Promise<PackReceipt>((resolve) => loadResolvers.push(resolve));
    }),
    planRouted: vi.fn(async () => plan(workerRevision)),
  });
  activatePack(1);
  const oldRequest = planPreviewRouted(planner, INPUTS);
  const rejected = expect(oldRequest).rejects.toThrow("Game pack changed while the preview was loading");
  activatePack(2);
  const currentRequest = planPreviewRouted(planner, INPUTS);
  for (const resolve of loadResolvers) resolve({ length: 16, width: 8, fieldCenter: [8, 4], symmetry: 0, shapes: [] });
  await rejected;
  expect((await currentRequest).plan.duration).toBe(2);
  expect(planner.planRouted).toHaveBeenCalledTimes(1);
  expect(planner.planPreview).not.toHaveBeenCalled();
});

test("an empty-field preview rejects a non-finite waypoint before loading anything", async () => {
  const planner = mockPlanner();
  const inputs = { ...INPUTS, waypoints: [WPS[0], { ...WPS[1], x: NaN, maxVel: 1 }] };
  await expect(planPreviewRouted(planner, inputs)).rejects.toThrow("Waypoint 1 has an invalid position.");
  expect(planner.loadPack).not.toHaveBeenCalled();
  expect(planner.planRouted).not.toHaveBeenCalled();
});

test("ensureActivePackLoaded: no active pack gives false without calling loadPack; a failed load stays false until the pack changes", async () => {
  const planner = mockPlanner();
  await expect(ensureActivePackLoaded(planner)).resolves.toBe(false);
  expect(planner.loadPack).not.toHaveBeenCalled();

  activatePack(1);
  planner.loadPack.mockRejectedValueOnce(new Error("bad TOML"));
  await expect(ensureActivePackLoaded(planner)).resolves.toBe(false);
  await expect(ensureActivePackLoaded(planner)).resolves.toBe(false); // memoized failure, no retry storm
  expect(planner.loadPack).toHaveBeenCalledTimes(1);
  activatePack(2);
  await expect(ensureActivePackLoaded(planner)).resolves.toBe(true);
});

test("planPreviewRouted plans routed against the loaded pack (planPreview untouched)", async () => {
  activatePack();
  const planner = mockPlanner();
  const res = await planPreviewRouted(planner, INPUTS);
  expect(res.routed).toBe(true);
  expect(res.plan.duration).toBe(2);
  expect(planner.planPreview).not.toHaveBeenCalled();
  const req = planner.planRouted.mock.calls[0][0] as RoutedPlanRequest;
  expect(req.start).toEqual({ x: 2, y: 4, heading: 0 });
  expect(req.targets).toEqual([{ x: 8, y: 4, free_heading: true }]);
});

test("a failed obstacle-aware route cannot become an unchecked curve", async () => {
  activatePack();
  const planner = mockPlanner();
  planner.planRouted.mockRejectedValueOnce(new Error("no path exists"));
  await expect(planPreviewRouted(planner, INPUTS)).rejects.toThrow("no path exists");
  expect(planner.planPreview).not.toHaveBeenCalled();
});

test("a selected pack that cannot load blocks the preview", async () => {
  activatePack();
  const planner = mockPlanner();
  planner.loadPack.mockRejectedValue(new Error("worker died"));
  await expect(planPreviewRouted(planner, INPUTS)).rejects.toThrow("Game pack could not be loaded: worker died");
  expect(planner.planRouted).not.toHaveBeenCalled();
  expect(planner.planPreview).not.toHaveBeenCalled();
});

test("a tank path without a selected pack can still preview geometry", async () => {
  const planner = mockPlanner();
  const result = await planPreviewRouted(planner, { ...INPUTS, drivetrain: 1, trackM: 0.6, endVel: 1.5 });
  expect(result.routed).toBe(false);
  expect(result.reason).toBe("No game pack selected.");
  expect(planner.planPreview).toHaveBeenCalledTimes(1);
  expect(planner.planRouted).not.toHaveBeenCalled();
  // the path's finishing speed is the plain preview's too
  expect(planner.planPreview.mock.lastCall![0]).toMatchObject({ endVel: 1.5 });
});

test.each([
  ["a Stop", { junction: { type: "stop" as const } }],
  ["a pause", { junction: { type: "wait" as const, seconds: 0.5 } }],
  ["a slower arrival", { junction: { type: "smooth" as const, fraction: 0.5 } }],
  ["a speed to pass at", { endVel: 1 }],
  ["a command its leg ends with", { arriveWith: { command: "align" } }],
])("a tank path without a pack plans %s at a waypoint with the routed planner", async (_name, arrival) => {
  // the plain preview plans one profile from start to end and drives through the waypoint
  const planner = mockPlanner();
  const waypoints = [WPS[0], { x: 5, y: 4, heading: "any" as const, ...arrival }, { x: 8, y: 4, heading: "any" as const }];
  const result = await planPreviewRouted(planner, { ...INPUTS, waypoints, drivetrain: 1, trackM: 0.6 });
  expect(planner.planPreview).not.toHaveBeenCalled();
  expect(planner.planRouted).toHaveBeenCalledOnce();
  expect(result.routed).toBe(false);
  expect(result.reason).toBe("No game pack selected.");
});

test("an explicit retry reloads a failed pack without retrying each edit", async () => {
  activatePack();
  const planner = mockPlanner();
  planner.loadPack.mockRejectedValueOnce(new Error("temporary failure"));
  await expect(ensureActivePackLoaded(planner)).resolves.toBe(false);
  await expect(ensureActivePackLoaded(planner)).resolves.toBe(false);
  expect(planner.loadPack).toHaveBeenCalledTimes(1);
  invalidateActivePackLoad(planner);
  await expect(ensureActivePackLoaded(planner)).resolves.toBe(true);
  expect(planner.loadPack).toHaveBeenCalledTimes(2);
});

test.each(["route", "pack", "missing pack"])("required crossing targets fail closed after %s failure", async (failure) => {
  if (failure !== "missing pack") activatePack();
  const planner = mockPlanner();
  if (failure === "route") planner.planRouted.mockRejectedValue(new Error("target blocked"));
  if (failure === "pack") planner.loadPack.mockRejectedValue(new Error("bad pack"));
  const inputs = { ...INPUTS, waypoints: [WPS[0], { ...WPS[1], crossings: [
    { terrainId: "bump", allowanceM: 0, target: { xM: 4, yM: 2 } },
  ] }] };
  await expect(planPreviewRouted(planner, inputs)).rejects.toBeInstanceOf(TerrainTargetPreviewError);
  expect(planner.planPreview).not.toHaveBeenCalled();
});

test.each(["route", "pack"])("Rotation Locks fail closed after %s failure", async (failure) => {
  activatePack();
  const planner = mockPlanner();
  if (failure === "route") planner.planRouted.mockRejectedValue(new Error("target blocked"));
  if (failure === "pack") planner.loadPack.mockRejectedValue(new Error("bad pack"));
  const inputs = { ...INPUTS, rotTargets: [{ id: "l", segment: 1, at: 0.5, rad: 0, kind: "lock" as const }] };
  await expect(planPreviewRouted(planner, inputs)).rejects.toThrow(/^Rotation Locks could not be planned: /);
  expect(planner.planPreview).not.toHaveBeenCalled();
});

test("Rotation Locks plan on an empty field without a pack", async () => {
  useRobotStore.getState().setRobot({ maxAngularVelocityRadS: 0, maxAngularAccelerationRadS2: 0,
    autoAngularLimits: { velocity: false, acceleration: false } });
  const planner = mockPlanner();
  const inputs = { ...INPUTS, rotTargets: [{ id: "l", segment: 1, at: 0.5, rad: 0, kind: "lock" as const }] };
  await planPreviewRouted(planner, inputs);
  expect(planner.planPreview).not.toHaveBeenCalled();
  expect(planner.planRouted.mock.calls[0][0].targets[0].rotation_locks).toEqual([{ at: 0.5, kind: "lock" }]);
});

test("waypoints with heading Any before a fixed heading plan on an empty field without a pack", async () => {
  useRobotStore.getState().setRobot({ maxAngularVelocityRadS: 0, maxAngularAccelerationRadS2: 0,
    autoAngularLimits: { velocity: false, acceleration: false } });
  const planner = mockPlanner();
  const inputs = { ...INPUTS, waypoints: [WPS[0], { ...WPS[1], heading: "any" as const },
    { ...WPS[1], x: WPS[1].x + 1, heading: { fixedRad: 1 } }] };
  await planPreviewRouted(planner, inputs);
  expect(planner.planPreview).not.toHaveBeenCalled();
  expect(planner.planRouted.mock.calls[0][0].targets[0].free_heading).toBe(true);
});
