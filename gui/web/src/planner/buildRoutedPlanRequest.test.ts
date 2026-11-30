import { pathInAlliance } from "./allianceFrame";
import { buildRoutedPlanRequest } from "./buildRoutedPlanRequest";
import type { Waypoint } from "../features/paths/pathEditorStore";
import { DEFAULT_ROBOT, useRobotStore } from "../features/robot/robotStore";
import { configuredAngularLimits } from "../features/robot/angularLimits";
import { drivetrainPlanInputs, drivetrainPlanStamp } from "../features/robot/mecanum";

const wp = (x: number, y: number, extra: Partial<Waypoint> = {}): Waypoint => ({ x, y, heading: "any", ...extra });

test("robot angular limits apply independently of linear inheritance and disappear on tank requests", () => {
  const original = useRobotStore.getState().config;
  const input = { waypoints: [wp(1, 1), wp(4, 4)], maxV: 3, maxA: 2, maxC: 2, robotLimits: false };
  try {
    useRobotStore.setState({ config: { ...structuredClone(DEFAULT_ROBOT), maxAngularVelocityRadS: 2, maxAngularAccelerationRadS2: 6 } });
    expect(buildRoutedPlanRequest(input)).toMatchObject({ max_angular_velocity_rad_s: 2, max_angular_acceleration_rad_s2: 6 });
    const tank = buildRoutedPlanRequest({ ...input, drivetrain: 1, trackM: 0.6 });
    expect(tank).not.toHaveProperty("max_angular_velocity_rad_s");
    expect(tank).not.toHaveProperty("max_angular_acceleration_rad_s2");
  } finally { useRobotStore.setState({ config: original }); }
});

test("implicit and explicit THROUGH arrivals keep full speed while authored caps win", () => {
  const request = buildRoutedPlanRequest({
    waypoints: [wp(0, 1), wp(3, 1), wp(6, 1, { junction: { type: "smooth" } }),
      wp(9, 1, { junction: { type: "smooth", fraction: 0.7 } }),
      wp(12, 1, { junction: { type: "stop" } }),
      wp(15, 1, { junction: { type: "wait", seconds: 1 } }), wp(18, 1)],
    maxV: 4, maxA: 3, maxC: 8,
  });
  expect(request.targets.map((target) => target.speed_cap_mps)).toEqual([undefined, undefined, 2.8, 0, 0, undefined]);
});

test("intermediate arrival velocities survive lowering independently of the route end", () => {
  const request = buildRoutedPlanRequest({
    waypoints: [wp(0, 1), wp(3, 1, { endVel: 5 }), wp(6, 1), wp(9, 1, { endVel: 1 })],
    maxV: 5.45, maxA: 8.847, maxC: 11.772,
  });
  expect(request.targets[0].constraints).toMatchObject({ end_velocity_mps: 5 });
  expect(request.targets[1].constraints?.end_velocity_mps ?? 0).toBe(0);
  expect(request.constraints.end_velocity_mps).toBe(1);
  const shared = buildRoutedPlanRequest({
    waypoints: [wp(0, 1), wp(3, 1, { endVel: 1 }), wp(6, 1, { endVel: 1 })],
    maxV: 4, maxA: 3, maxC: 8,
  });
  expect(shared.targets[0].constraints?.end_velocity_mps).toBe(1);
});

test("rejects zero acceleration before the preview can clamp it to a usable limit", () => {
  expect(() => buildRoutedPlanRequest({ waypoints: [wp(1, 1), wp(4, 4)], maxV: 3, maxA: 0, maxC: 2 }))
    .toThrow(/acceleration.*greater than zero/i);
});

test("rejects zero-net robot and preset limits, then recovers with valid current", () => {
  const original = useRobotStore.getState().config;
  const config = { ...structuredClone(DEFAULT_ROBOT), driveSpeedAt12V: "4", slip: "24",
    modules: DEFAULT_ROBOT.modules.map((m) => ({ ...m, motor: "NEO", gearing: "6", wheel: "0.05 m" })) };
  const input = { waypoints: [wp(1, 1), wp(4, 4, { preset: "CAREFUL" })], maxV: 3, maxA: 2, maxC: 2 };
  try {
    useRobotStore.setState({ config });
    expect(() => buildRoutedPlanRequest(input)).toThrow(/Waypoint 1:.*current.*drivetrain losses/i);
    useRobotStore.setState({ config: { ...config, slip: "10" } });
    expect(() => buildRoutedPlanRequest({ ...input, robotLimits: true })).toThrow(/current.*drivetrain losses/i);
    useRobotStore.setState({ config: { ...config, slip: "80" } });
    expect(buildRoutedPlanRequest(input).targets[0].constraints?.max_acceleration_mps2).toBeGreaterThan(0);
  } finally {
    useRobotStore.setState({ config: original });
  }
});

test("keep-in restrictions are sent on their own leg", () => {
  const keepIn = { kind: "rect" as const, minX: 0, minY: 0, maxX: 5, maxY: 5 };
  const request = buildRoutedPlanRequest({ waypoints: [wp(1, 1), wp(4, 4, { keepIn }), wp(8, 4)], maxV: 3, maxA: 2, maxC: 2 });
  expect(request.targets[0]).toHaveProperty("keep_in", keepIn);
  expect(request.targets[1]).not.toHaveProperty("keep_in");
});

test("crossing targets preserve resolved headings without leaking pose links or heading provenance", () => {
  const request = buildRoutedPlanRequest({
    waypoints: [wp(1, 2, { heading: { fixedRad: 0.7 } }), wp(9, 2, { crossings: [
      { terrainId: "bump", allowanceM: 0, target: { xM: 4, yM: 2, poseId: "center" } },
      { terrainId: "ramp", allowanceM: 0, target: { xM: 7, yM: 2, headingRad: 0, poseId: "ramp-center", usePoseHeading: false } },
      { terrainId: "ramp", allowanceM: 0, target: { xM: 8, yM: 2, headingRad: 1.7, poseId: "other-center", usePoseHeading: true } },
    ] })], maxV: 3, maxA: 2, maxC: 2,
  });
  expect(request.targets[0].cross).toEqual([
    { id: "bump", allowance_m: 0, target: { xM: 4, yM: 2 } },
    { id: "ramp", allowance_m: 0, target: { xM: 7, yM: 2, headingRad: 0 } },
    { id: "ramp", allowance_m: 0, target: { xM: 8, yM: 2, headingRad: 1.7 } },
  ]);
  expect(request.start.heading).toBe(0.7);
  expect(request.keyframes).toBeUndefined();
});

test("targeted transport clears ignored legacy depth while automatic crossings keep exact wire amounts", () => {
  const crossings = [
    { terrainId: "bump", allowanceM: 0.123456789 },
    { terrainId: "ramp", allowanceM: 0.0004, target: { xM: 4, yM: 2, headingRad: 0, poseId: "center", usePoseHeading: true } },
  ];
  const request = buildRoutedPlanRequest({ waypoints: [wp(1, 2), wp(9, 2, { crossings })], maxV: 3, maxA: 2, maxC: 2 });
  expect(request.targets[0].cross).toEqual([
    { id: "bump", allowance_m: 0.123456789 },
    { id: "ramp", allowance_m: 0, target: { xM: 4, yM: 2, headingRad: 0 } },
  ]);
  expect(crossings[1].allowanceM).toBe(0.0004);
});

test("two waypoints lower to start + one target with blue defaults", () => {
  const r = buildRoutedPlanRequest({
    waypoints: [wp(2, 4, { heading: { fixedRad: 0.5 } }), wp(8, 4, { endVel: 1.5 })],
    maxV: 4, maxA: 3, maxC: 2.5,
  });
  expect(r).toEqual({
    obstacle_margin_m: 0.10,
    alliance: 0,
    start: { x: 2, y: 4, heading: 0.5 },
    targets: [{ x: 8, y: 4, free_heading: true }],
    constraints: {
      max_velocity_mps: 4, max_acceleration_mps2: 3, max_centripetal_mps2: 2.5,
      start_velocity_mps: 0, end_velocity_mps: 1.5,
    },
    drivetrain: 0,
    track_m: 0,
    samples: 240,
    max_angular_velocity_rad_s: configuredAngularLimits(useRobotStore.getState().config).maxAngularVelocityRadS,
    max_angular_acceleration_rad_s2: configuredAngularLimits(useRobotStore.getState().config).maxAngularAccelerationRadS2,
  });
  expect(r.keyframes).toBeUndefined(); // Any headings emit no keyframes
});

test("origin maps to the wasm alliance code (blue 0 / red 1 / neutral 2, blue default)", () => {
  const waypoints = [wp(0, 0), wp(1, 1)];
  const base = { waypoints, maxV: 4, maxA: 3, maxC: 3 };
  expect(buildRoutedPlanRequest(base).alliance).toBe(0);
  expect(buildRoutedPlanRequest({ ...base, origin: "blue" }).alliance).toBe(0);
  expect(buildRoutedPlanRequest({ ...base, origin: "red" }).alliance).toBe(1);
  expect(buildRoutedPlanRequest({ ...base, origin: "neutral" }).alliance).toBe(2);
  expect(buildRoutedPlanRequest({ ...base, origin: null }).alliance).toBe(0);
});

test("every waypoint after the first becomes an ordered target; drivetrain/track pass through", () => {
  const r = buildRoutedPlanRequest({
    waypoints: [wp(0, 0), wp(3, 1), wp(6, 2), wp(9, 0)],
    maxV: 4, maxA: 3, maxC: 3,
    drivetrain: 1, trackM: 0.62,
  }, 100);
  expect(r.targets).toEqual([{ x: 3, y: 1 }, { x: 6, y: 2 }, { x: 9, y: 0 }]);
  expect(r.drivetrain).toBe(1);
  expect(r.track_m).toBe(0.62);
  expect(r.samples).toBe(100);
});

test("rotation targets and fixed/face end-headings lower to routed keyframes", () => {
  const r = buildRoutedPlanRequest({
    waypoints: [
      wp(0, 0, { heading: { fixedRad: 0.1 } }),
      wp(3, 0, { heading: { fixedRad: 1.25 } }),
      wp(6, 0, { heading: { facePoint: { x: 8.2, y: 4.1 } } }),
    ],
    maxV: 4, maxA: 3, maxC: 3,
    rotTargets: [
      { id: "a", kind: "angle", segment: 1, at: 0.5, rad: 90 * (Math.PI / 180), turnRateRadPerSec: 180 * (Math.PI / 180) },
      { id: "b", segment: 2, at: 0.25, kind: "aim", until: 1, aimX: 1.5, aimY: 2.5 },
      { id: "stale", kind: "angle", segment: 9, at: 0.5, rad: 45 * (Math.PI / 180) }, // beyond the last target: dropped
    ],
  });
  expect(r.keyframes).toEqual([
    { seg: 1, at: 0.5, angle: Math.PI / 2, turn_rate: Math.PI },
    { seg: 2, at: 0.25, aim: [1.5, 2.5] },
    { seg: 1, at: 1, angle: 1.25 },
    { seg: 2, at: 0, aim: [8.2, 4.1] },
  ]);
});

test("an aim window that ends before its leg does sends its end as until", () => {
  const r = buildRoutedPlanRequest({
    waypoints: [wp(0, 0), wp(3, 0)],
    maxV: 4, maxA: 3, maxC: 3,
    rotTargets: [
      { id: "w", kind: "aim", segment: 1, at: 0.2, until: 0.6, aimX: 1, aimY: 2, turnRateRadPerSec: 2 },
      { id: "o", kind: "aim", segment: 1, at: 0.7, until: 1, aimX: 3, aimY: 4 },
    ],
  });
  expect(r.keyframes).toEqual([
    { seg: 1, at: 0.2, aim: [1, 2], until: 0.6, turn_rate: 2 },
    { seg: 1, at: 0.7, aim: [3, 4] },
  ]);
});

test("non-positive turn rates are omitted (routed schema treats missing as uncapped)", () => {
  const r = buildRoutedPlanRequest({
    waypoints: [wp(0, 0), wp(3, 0)],
    maxV: 4, maxA: 3, maxC: 3,
    rotTargets: [{ id: "a", kind: "angle", segment: 1, at: 0.5, rad: 10 * (Math.PI / 180), turnRateRadPerSec: 0 }],
  });
  expect(r.keyframes).toEqual([{ seg: 1, at: 0.5, angle: 10 * (Math.PI / 180) }]);
});

test("fewer than two waypoints throws", () => {
  expect(() => buildRoutedPlanRequest({ waypoints: [wp(1, 1)], maxV: 4, maxA: 3, maxC: 3 })).toThrow(/at least one target/);
  expect(() => buildRoutedPlanRequest({ waypoints: [], maxV: 4, maxA: 3, maxC: 3 })).toThrow(/at least one target/);
});

test.each([
  { timeout: 2 }, { until: "isReady" }, { tolerance: { transM: 0.1, rotRad: 2 * (Math.PI / 180) } },
  { failCase: { timeoutSec: 2, command: "recover" } },
  { events: [{ id: "fire", name: "score", phase: "at" as const, fraction: 0.5 }] },
])("completion and progress callbacks isolate their own leg: %j", (extra) => {
  const request = buildRoutedPlanRequest({
    waypoints: [wp(0, 0), wp(2, 0), wp(4, 0, extra), wp(6, 0), wp(8, 0)],
    maxV: 3, maxA: 2, maxC: 2,
  });
  expect(request.targets.map((target) => target.break_before)).toEqual([undefined, true, true, undefined]);
  expect(request.targets.map((target) => target.speed_cap_mps)).toEqual([undefined, undefined, undefined, undefined]);
});

test.each(["before", "during", "after"] as const)("command phase %s preserves runtime planning boundaries", (phase) => {
  const request = buildRoutedPlanRequest({
    waypoints: [wp(0, 0), wp(2, 0), wp(4, 0, { events: [{ id: "fire", name: "score", phase }] }), wp(6, 0)],
    maxV: 3, maxA: 2, maxC: 2,
  });
  expect(request.targets.map((target) => target.break_before)).toEqual([
    undefined, phase === "before" ? true : undefined, phase === "after" ? true : undefined,
  ]);
  expect(request.targets[0].speed_cap_mps).toBe(phase === "before" ? 0 : undefined);
});

test("an arriveWith waypoint ends its own plan stopped, as the robot starts the next leg from rest", () => {
  for (const arriveWith of [{ command: "align" }, { command: "align", fraction: 0.85 }]) {
    const request = buildRoutedPlanRequest({
      waypoints: [wp(0, 0), wp(2, 0), wp(4, 0, { arriveWith }), wp(6, 0)],
      maxV: 3, maxA: 2, maxC: 2,
    });
    expect(request.targets.map((target) => target.break_before)).toEqual([undefined, true, true]);
    expect(request.targets.map((target) => target.speed_cap_mps)).toEqual([undefined, 0, undefined]);
  }
  const draft = buildRoutedPlanRequest({
    waypoints: [wp(0, 0), wp(2, 0, { arriveWith: { command: " " } }), wp(4, 0)], maxV: 3, maxA: 2, maxC: 2,
  });
  expect(draft.targets.every((target) => target.break_before === undefined && target.speed_cap_mps === undefined)).toBe(true);
});

test("empty command and predicate drafts do not divide plans", () => {
  const request = buildRoutedPlanRequest({
    waypoints: [wp(0, 0), wp(2, 0, { until: "  ", failCase: { timeoutSec: 2, command: "" },
      events: [{ id: "empty", name: " ", phase: "at" }] }), wp(4, 0)], maxV: 3, maxA: 2, maxC: 2,
  });
  expect(request.targets.every((target) => target.break_before === undefined)).toBe(true);
});

describe("per-leg curve, junction speed and footprint", () => {
  const base = { maxV: 4, maxA: 3, maxC: 8 };
  const wp = (x: number, extra: Partial<Waypoint> = {}): Waypoint => ({ x, y: 1, heading: "any", ...extra });

  it("marks a straight leg and leaves smooth legs unmarked", () => {
    const r = buildRoutedPlanRequest({ ...base, waypoints: [wp(0), wp(4, { curve: "straight" }), wp(8)] });
    expect(r.targets[0].straight).toBe(true);
    expect(r.targets[1].straight).toBeUndefined();
  });

  it("turns junctions into speed caps: stop and wait stop the robot, a partial smooth carries a fraction", () => {
    const r = buildRoutedPlanRequest({ ...base, waypoints: [
      wp(0), wp(2, { junction: { type: "stop" } }), wp(4, { junction: { type: "wait", seconds: 2 } }),
      wp(6, { junction: { type: "smooth", fraction: 0.5 } }), wp(8, { junction: { type: "smooth" } }), wp(10),
    ] });
    expect(r.targets.map((t) => t.speed_cap_mps)).toEqual([0, 0, 2, undefined, undefined]);
  });

  it("an explicit final stop takes precedence over a stored end-speed override", () => {
    const r = buildRoutedPlanRequest({ ...base, waypoints: [wp(0), wp(4, { junction: { type: "stop" }, endVel: 1 })] });
    expect(r.targets[0].speed_cap_mps).toBe(0);
    expect(r.constraints.end_velocity_mps).toBe(1);
  });

  it("carries the robot's body and its widest extension", () => {
    const r = buildRoutedPlanRequest({ ...base, waypoints: [wp(0), wp(4)],
      footprint: { vertices: [[-0.4, -0.3], [0.4, -0.3], [0.4, 0.3], [-0.4, 0.3]], extension: { frontM: 0.3, backM: 0, leftM: 0, rightM: 0 } } });
    expect(r.footprint?.vertices).toEqual([[-0.4, -0.3], [0.4, -0.3], [0.4, 0.3], [-0.4, 0.3]]);
    expect(r.footprint?.extension).toEqual({ front_m: 0.3, back_m: 0, left_m: 0, right_m: 0 });
    const plain = buildRoutedPlanRequest({ ...base, waypoints: [wp(0), wp(4)] });
    expect(plain.footprint).toBeUndefined();
  });

  it("overrides the default extension per target, including a retracted leg", () => {
    const front = { frontM: 0.3, backM: 0, leftM: 0, rightM: 0 };
    const r = buildRoutedPlanRequest({ ...base, waypoints: [wp(0), wp(2), wp(4), wp(6)],
      footprint: { vertices: [[-0.4, -0.3], [0.4, -0.3], [0.4, 0.3], [-0.4, 0.3]],
        extension: front, legExtensions: [null, front, { ...front, frontM: 0.1 }] } });
    expect(r.targets.map((target) => target.extension)).toEqual([
      null, undefined, { front_m: 0.1, back_m: 0, left_m: 0, right_m: 0 },
    ]);
  });
});

test("a mirrored rotation target reaches the planner with the core's bits", () => {
  // 3 degrees under mirror symmetry: the core computes wrap_pi(pi - 3 * (pi / 180)); a round trip
  // through degrees lands an ulp higher
  const path = pathInAlliance({
    id: "p", name: "p", origin: "blue", createdAt: 0, updatedAt: 0, fieldLen: 16, fieldWid: 8, maxV: 3, maxA: 2, maxC: 3,
    waypoints: [wp(1, 1), wp(4, 4)],
    rotTargets: [{ id: "r", kind: "angle", segment: 1, at: 0.5, rad: 3 * (Math.PI / 180) }],
  }, "red", { fieldLen: 16, fieldWid: 8, symmetry: "mirror" });
  const request = buildRoutedPlanRequest({ waypoints: path.waypoints, rotTargets: path.rotTargets,
    maxV: path.maxV, maxA: path.maxA, maxC: path.maxC });
  const angle = (request.keyframes ?? []).find((k) => "angle" in k && k.at === 0.5);
  expect(angle && "angle" in angle ? angle.angle : NaN).toBe(Math.PI - 3 * (Math.PI / 180));
  const view = new DataView(new ArrayBuffer(8));
  view.setFloat64(0, (angle as { angle: number }).angle);
  expect(view.getBigUint64(0).toString(16)).toBe("4008b6bfac763d69");
});


test("safety margin defaults and overrides reach routed planning without changing the footprint", () => {
  const original = useRobotStore.getState().config;
  const input = { waypoints: [wp(2, 2), wp(8, 6)], maxV: 4, maxA: 3, maxC: 5 };
  try {
    useRobotStore.setState({ config: { ...structuredClone(DEFAULT_ROBOT), obstacleMarginM: undefined } });
    expect(buildRoutedPlanRequest(input).obstacle_margin_m).toBe(0.10);
    useRobotStore.getState().setRobot({ obstacleMarginM: 0.12 });
    expect(buildRoutedPlanRequest(input).obstacle_margin_m).toBe(0.12);
    expect(buildRoutedPlanRequest({ ...input, obstacleMarginM: 0 }).obstacle_margin_m).toBe(0);
    for (const obstacleMarginM of [-0.1, NaN, Infinity]) {
      expect(() => buildRoutedPlanRequest({ ...input, obstacleMarginM })).toThrow(/margin/i);
    }
  } finally { useRobotStore.setState({ config: original }); }
});

test("a mecanum robot adds strafe efficiency and its wheel lever arm with the holonomic drivetrain code", () => {
  const original = useRobotStore.getState().config;
  try {
    const robot = { ...structuredClone(DEFAULT_ROBOT), drivetrainType: "mecanum" as const, strafeEfficiency: "0.75", mecanumWheelOffsets: true,
      modules: DEFAULT_ROBOT.modules.map((wheel, index) => ({ ...wheel, x: index < 2 ? "0.3 m" : "-0.25 m", y: index % 2 ? "-0.2 m" : "0.2 m" })) };
    useRobotStore.setState({ config: robot });
    const inputs = drivetrainPlanInputs(robot);
    expect(inputs).toEqual({ drivetrain: 0, trackM: expect.any(Number), mecanum: { strafeEfficiency: 0.75, turnRadiusM: 0.5, mecanumMargin: 0 } });
    const request = buildRoutedPlanRequest({ waypoints: [wp(1, 1), wp(4, 4)], maxV: 3, maxA: 2, maxC: 2, ...inputs });
    expect(request).toMatchObject({ drivetrain: 0, mecanum: { strafe_efficiency: 0.75, turn_radius_m: 0.5 } });
    expect(request).toHaveProperty("max_angular_velocity_rad_s");
    expect(drivetrainPlanStamp(robot)).not.toBe(drivetrainPlanStamp({ ...robot, strafeEfficiency: "0.7" }));
    expect(drivetrainPlanStamp(robot)).not.toBe(drivetrainPlanStamp({ ...robot, modules: robot.modules.map((wheel) => ({ ...wheel, x: "0.31 m" })) }));
  } finally { useRobotStore.setState({ config: original }); }
});

test("swerve and differential requests carry no mecanum key", () => {
  for (const drivetrainType of ["swerve", "differential"] as const) {
    const inputs = drivetrainPlanInputs({ ...structuredClone(DEFAULT_ROBOT), drivetrainType });
    expect(inputs).not.toHaveProperty("mecanum");
    expect(buildRoutedPlanRequest({ waypoints: [wp(1, 1), wp(4, 4)], maxV: 3, maxA: 2, maxC: 2, ...inputs })).not.toHaveProperty("mecanum");
  }
});

test("mecanum wheels without parsable positions fall back to the square bumper outline's half length plus half width", () => {
  const robot = { ...structuredClone(DEFAULT_ROBOT), drivetrainType: "mecanum" as const, drivetrain: { length: "0.7 m", width: "0.5 m" },
    bumper: { ...structuredClone(DEFAULT_ROBOT.bumper), front: "0.1 m", back: "0.1 m", left: "0.05 m", right: "0.05 m" },
    modules: DEFAULT_ROBOT.modules.map((wheel) => ({ ...wheel, x: "", y: "" })) };
  expect(drivetrainPlanInputs(robot).mecanum!.turnRadiusM).toBeCloseTo(0.75, 12);
});

test("mecanum wheels without stated offsets take the bumper footprint's lever arm, as the core does", () => {
  const robot = { ...structuredClone(DEFAULT_ROBOT), drivetrainType: "mecanum" as const, drivetrain: { length: "0.7 m", width: "0.5 m" },
    bumper: { ...structuredClone(DEFAULT_ROBOT.bumper), front: "0.1 m", back: "0.1 m", left: "0.05 m", right: "0.05 m" },
    modules: DEFAULT_ROBOT.modules.map((wheel, index) => ({ ...wheel, x: index < 2 ? "0.3 m" : "-0.25 m", y: index % 2 ? "-0.2 m" : "0.2 m" })) };
  expect(drivetrainPlanInputs(robot).mecanum!.turnRadiusM).toBeCloseTo(0.75, 12);
  expect(drivetrainPlanInputs({ ...robot, mecanumWheelOffsets: true }).mecanum!.turnRadiusM).toBeCloseTo(0.5, 12);
  expect(drivetrainPlanStamp(robot)).not.toBe(drivetrainPlanStamp({ ...robot, mecanumWheelOffsets: true }));
});

test("mecanum k without wheel offsets is the largest |x| + |y| over the bumper outline, under the rectangle's at rounded or chamfered corners", () => {
  // a 0.9 m x 0.6 m footprint. A 0.1 m corner radius centers each arc at (0.35, 0.2), so the
  // arc's 45 degree point gives 0.55 + 0.1 sqrt(2); a 0.1 m chamfer cuts each corner to 0.65.
  const robot = { ...structuredClone(DEFAULT_ROBOT), drivetrainType: "mecanum" as const, drivetrain: { length: "0.7 m", width: "0.5 m" },
    bumper: { ...structuredClone(DEFAULT_ROBOT.bumper), front: "0.1 m", back: "0.1 m", left: "0.05 m", right: "0.05 m", radius: "0.1 m", chamfer: "0.1 m" } };
  expect(drivetrainPlanInputs(robot).mecanum!.turnRadiusM).toBeCloseTo(0.75, 12);
  expect(drivetrainPlanInputs({ ...robot, bumper: { ...robot.bumper, style: "round" } }).mecanum!.turnRadiusM).toBeCloseTo(0.55 + 0.1 * Math.SQRT2, 12);
  expect(drivetrainPlanInputs({ ...robot, bumper: { ...robot.bumper, style: "chamfer" } }).mecanum!.turnRadiusM).toBeCloseTo(0.65, 12);
});

test("leg arrival tolerances reach the reactive preview", () => {
  const request = buildRoutedPlanRequest({
    waypoints: [wp(1, 1), wp(4, 4, { tolerance: { transM: 0.2, rotRad: 0.005 } })],
    maxV: 3, maxA: 2, maxC: 2,
  });
  expect(request.targets[0].tolerance).toEqual({ translation_m: 0.2, rotation_rad: 0.005 });
});

test("an Any heading frees its target's heading for the planner; fixed, face point and differential targets carry no flag", () => {
  const waypoints = [wp(0, 1, { heading: { fixedRad: 0 } }), wp(3, 1), wp(6, 1, { heading: { fixedRad: 1 } }),
    wp(9, 1, { heading: { facePoint: { x: 9, y: 5 } } }), wp(12, 1)];
  const holonomic = buildRoutedPlanRequest({ waypoints, maxV: 4, maxA: 3, maxC: 8 });
  expect(holonomic.targets.map((target) => target.free_heading)).toEqual([true, undefined, undefined, true]);
  expect(holonomic.targets[1]).not.toHaveProperty("free_heading");
  expect(holonomic.targets[2]).not.toHaveProperty("free_heading");
  const tank = buildRoutedPlanRequest({ waypoints, maxV: 4, maxA: 3, maxC: 8, drivetrain: 1, trackM: 0.6 });
  for (const target of tank.targets) expect(target).not.toHaveProperty("free_heading");
});
