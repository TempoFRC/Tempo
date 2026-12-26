import { planStampOf, isPlanStale, type PlanInputs } from "./planStamp";
import type { Waypoint } from "../features/paths/pathEditorStore";
import { useRobotStore, DEFAULT_ROBOT } from "../features/robot/robotStore";

const WPS: Waypoint[] = [
  { x: 2, y: 2, heading: { fixedRad: 0 } },
  { x: 8, y: 6, heading: "any" },
];

const BASE: PlanInputs = {
  waypoints: WPS,
  rotTargets: [],
  maxV: 4.5, maxA: 3, maxC: 8.1,
  packStamp: "pack-a:1",
  footprintStamp: "0.7|0.7|0.09|0.09|0.09|0.09",
  drivetrain: "swerve:0.6",
};

test("angular robot limits invalidate every path, including custom linear limits", () => {
  const original = useRobotStore.getState().config;
  try {
    useRobotStore.setState({ config: structuredClone(DEFAULT_ROBOT) });
    const baseline = planStampOf(BASE);
    useRobotStore.getState().setRobot({ maxAngularVelocityRadS: 2 });
    const velocity = planStampOf(BASE);
    expect(velocity).not.toBe(baseline);
    useRobotStore.getState().setRobot({ maxAngularAccelerationRadS2: 4 });
    expect(planStampOf(BASE)).not.toBe(velocity);
    // a custom limit left blank plans at the limit the robot calculates, as a calculated one does
    useRobotStore.getState().setRobot({ maxAngularVelocityRadS: 0, maxAngularAccelerationRadS2: 0 });
    expect(planStampOf(BASE)).toBe(baseline);
    useRobotStore.getState().setRobot({ autoAngularLimits: { velocity: true, acceleration: true } });
    expect(planStampOf(BASE)).toBe(baseline);
  } finally { useRobotStore.setState({ config: original }); }
});

test("identical inputs produce an identical stamp", () => {
  expect(planStampOf(BASE)).toBe(planStampOf({ ...BASE, waypoints: [...WPS] }));
});

test("moving a waypoint makes the plan stale", () => {
  const moved = { ...BASE, waypoints: [WPS[0], { ...WPS[1], x: 8.5 }] };
  expect(isPlanStale(planStampOf(BASE), planStampOf(moved))).toBe(true);
});

test("a changed robot footprint or pack invalidates the plan", () => {
  expect(isPlanStale(planStampOf(BASE), planStampOf({ ...BASE, footprintStamp: "0.8|0.7|0.09|0.09|0.09|0.09" }))).toBe(true);
  expect(isPlanStale(planStampOf(BASE), planStampOf({ ...BASE, packStamp: "pack-a:2" }))).toBe(true);
  expect(isPlanStale(planStampOf(BASE), planStampOf({ ...BASE, drivetrain: "differential:0.6" }))).toBe(true);
});

test.each(["aimX", "aimY"] as const)("a changed facing-target %s invalidates the plan", (coordinate) => {
  const before: PlanInputs = { ...BASE, rotTargets: [{
    id: "face", segment: 1, at: 0.5, kind: "aim", until: 1, aimX: 3, aimY: 4,
  }] };
  const after = { ...before, rotTargets: [{ ...before.rotTargets[0], [coordinate]: 9 }] };
  expect(isPlanStale(planStampOf(before), planStampOf(after))).toBe(true);
});

test("undoing back to the planned inputs un-stales without replanning", () => {
  const stamp = planStampOf(BASE);
  const edited = planStampOf({ ...BASE, maxV: 3 });
  expect(isPlanStale(stamp, edited)).toBe(true);
  // the edit is undone: the live inputs match the stamp again.
  expect(isPlanStale(stamp, planStampOf(BASE))).toBe(false);
});

test("floating-point noise below a tenth of a millimetre is not a change", () => {
  const jittered = { ...BASE, waypoints: [WPS[0], { ...WPS[1], x: 8 + 1e-9 }] };
  expect(isPlanStale(planStampOf(BASE), planStampOf(jittered))).toBe(false);
});

test("with no plan yet nothing is stale", () => {
  expect(isPlanStale(null, planStampOf(BASE))).toBe(false);
});

test("robot speed changes invalidate calculated angular limits on every swerve path", () => {
  useRobotStore.setState({ config: structuredClone(DEFAULT_ROBOT) });
  const withPreset = { ...BASE, waypoints: [WPS[0], { ...WPS[1], preset: "CAREFUL" as const }] };
  const presetStamp = planStampOf(withPreset), explicitStamp = planStampOf(BASE);
  useRobotStore.setState({ config: { ...DEFAULT_ROBOT, driveSpeedAt12V: "4.8 m/s" } });
  expect(planStampOf(withPreset)).not.toBe(presetStamp);
  expect(planStampOf(BASE)).not.toBe(explicitStamp);
  useRobotStore.setState({ config: structuredClone(DEFAULT_ROBOT) });
});

test("changing the obstacle margin invalidates the preview and undo restores it", () => {
  const original = useRobotStore.getState().config;
  try {
    useRobotStore.setState({ config: structuredClone(DEFAULT_ROBOT) });
    const before = planStampOf(BASE);
    useRobotStore.getState().setRobot({ obstacleMarginM: 0 });
    expect(planStampOf(BASE)).not.toBe(before);
    useRobotStore.getState().setRobot({ obstacleMarginM: 0.10 });
    expect(planStampOf(BASE)).toBe(before);
  } finally { useRobotStore.setState({ config: original }); }
});
