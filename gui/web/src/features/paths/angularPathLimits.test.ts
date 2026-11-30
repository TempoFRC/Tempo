import { afterEach, beforeEach, describe, expect, it } from "vitest";
import { pathLegLimits, effectiveAngularLimits, resolvedPathLimits } from "./pathLimits";
import { DEFAULT_ROBOT, useRobotStore } from "../robot/robotStore";
import { useEditorStore } from "./pathEditorStore";
import { useProjectStore, type PathProject } from "../../workspace/projectStore";
import { buildRoutedPlanRequest } from "../../planner/buildRoutedPlanRequest";
import { planStampOf } from "../../planner/planStamp";
import { generatePathCode } from "../../code/codegen";
import { parsePathCode } from "../../code";

const route = (): PathProject => ({
  id: "angular", name: "Angular", createdAt: 0, updatedAt: 0, fieldLen: 20, fieldWid: 10,
  maxV: 4, maxA: 3, maxC: 8,
  waypoints: [0, 3, 6, 9, 12].map((x) => ({ x, y: 2, heading: "any" })),
});
const angular = (path: PathProject) => pathLegLimits(path).slice(1).map((limits) => effectiveAngularLimits(limits));

beforeEach(() => useRobotStore.setState({ config: { ...structuredClone(DEFAULT_ROBOT),
  maxAngularVelocityRadS: 6, maxAngularAccelerationRadS2: 12,
  autoAngularLimits: { velocity: false, acceleration: false } } }));
afterEach(() => {
  useEditorStore.setState(useEditorStore.getInitialState(), true);
  useRobotStore.setState({ config: structuredClone(DEFAULT_ROBOT) });
});

it("distinguishes path inheritance, sticky legs, explicit zero resets and hardware ceilings", () => {
  const path = { ...route(), maxOmega: 3, maxAlpha: 8 };
  path.waypoints[1] = { ...path.waypoints[1], maxAngVel: 2, maxAngAccel: 4 };
  path.waypoints[2] = { ...path.waypoints[2], inheritLimits: true };
  path.waypoints[3] = { ...path.waypoints[3], maxAngVel: 0, maxAngAccel: 0 };
  expect(angular(path)).toEqual([
    { maxOmega: 2, maxAlpha: 4 }, { maxOmega: 2, maxAlpha: 4 },
    { maxOmega: 6, maxAlpha: 12 }, { maxOmega: 3, maxAlpha: 8 },
  ]);
  expect(resolvedPathLimits({ ...path, maxOmega: 60, maxAlpha: 120 })).toMatchObject({ maxOmega: 6, maxAlpha: 12 });
  // CRAWL is a quarter of every FULL limit, so it takes a quarter of the robot's angular caps.
  path.waypoints[1] = { ...path.waypoints[1], preset: "CRAWL" };
  expect(angular(path)[0]).toEqual({ maxOmega: 1.5, maxAlpha: 3 });
  path.waypoints[1] = { ...path.waypoints[1], preset: "CAREFUL" };
  expect(angular(path)[0]).toEqual({ maxOmega: 6, maxAlpha: 12 });
});

it("combines angular-only speed zones with authored limits and caps only intersected legs", () => {
  const path: PathProject = { ...route(), maxOmega: 4, maxAlpha: 10, constraintZones: [
    { id: "a", name: "A", startT: 0, endT: 0.5, maxAngVel: 2, maxAngAccel: 7 },
    { id: "b", name: "B", startT: 0.25, endT: 0.75, maxAngVel: 3, maxAngAccel: 5 },
  ] };
  expect(angular(path)).toEqual([
    { maxOmega: 2, maxAlpha: 7 }, { maxOmega: 2, maxAlpha: 5 },
    { maxOmega: 3, maxAlpha: 5 }, { maxOmega: 4, maxAlpha: 10 },
  ]);
});

it("sends authored angular limits separately from robot caps and uses captured hardware limits", () => {
  const path = { ...route(), maxOmega: 3, maxAlpha: 8 };
  path.waypoints[1] = { ...path.waypoints[1], maxAngVel: 0, maxAngAccel: 0 };
  path.waypoints[2] = { ...path.waypoints[2], maxAngVel: 100, maxAngAccel: 100 };
  const request = buildRoutedPlanRequest({ ...path, angularLimits: { maxAngularVelocityRadS: 5, maxAngularAccelerationRadS2: 9 } });
  expect(request).toMatchObject({ max_angular_velocity_rad_s: 5, max_angular_acceleration_rad_s2: 9 });
  expect(request.constraints).toMatchObject({ max_angular_velocity_rad_s: 3, max_angular_acceleration_rad_s2: 8 });
  expect(request.targets[0].constraints).toMatchObject({ max_angular_velocity_rad_s: 0, max_angular_acceleration_rad_s2: 0 });
  expect(request.targets[1].constraints).toMatchObject({ max_angular_velocity_rad_s: 5, max_angular_acceleration_rad_s2: 9 });
  const tank = buildRoutedPlanRequest({ ...path, drivetrain: 1 });
  expect(tank.constraints).not.toHaveProperty("max_angular_velocity_rad_s");
  expect(tank.targets[0].constraints).toBeUndefined();
});

it.each([-1, Infinity, NaN])("rejects invalid authored angular limits (%s) before clamping", (value) => {
  expect(() => buildRoutedPlanRequest({ ...route(), maxOmega: value })).toThrow(/Angular limits/);
  const path = route();
  path.waypoints[1].maxAngAccel = value;
  expect(() => buildRoutedPlanRequest(path)).toThrow(/Angular limits/);
});

it("retains authored values across save, reload and undo without replacing them with hardware caps", () => {
  const path = { ...route(), maxOmega: 30, maxAlpha: 40 };
  useProjectStore.setState({ paths: { angular: path } });
  useEditorStore.getState().loadProject(path);
  expect(useEditorStore.getState()).toMatchObject({ maxOmega: 30, maxAlpha: 40 });
  useEditorStore.getState().setConstraints({ maxOmega: 2 });
  useEditorStore.getState().saveProject();
  expect(useProjectStore.getState().paths.angular).toMatchObject({ maxOmega: 2, maxAlpha: 40 });
  useEditorStore.getState().undo();
  expect(useEditorStore.getState().currentProject()).toMatchObject({ maxOmega: 30, maxAlpha: 40 });
  useEditorStore.getState().useRobotLimits();
  expect(useEditorStore.getState().maxOmega).toBeUndefined();
});

it("invalidates preview identity for path, leg and zone angular edits including explicit reset", () => {
  const base = { ...route(), rotTargets: [], packStamp: "none", footprintStamp: "none", drivetrain: "swerve" };
  const stamp = planStampOf(base);
  expect(planStampOf({ ...base, maxOmega: 2 })).not.toBe(stamp);
  expect(planStampOf({ ...base, maxAlpha: 4 })).not.toBe(stamp);
  expect(planStampOf({ ...base, waypoints: base.waypoints.map((w, index) => index === 1 ? { ...w, maxAngVel: 0 } : w) })).not.toBe(stamp);
  expect(planStampOf({ ...base, constraintZones: [{ id: "z", name: "Z", startT: 0, endT: 1, maxAngAccel: 2 }] })).not.toBe(stamp);
});

describe.each(["java", "python", "cpp"] as const)("angular Composer limits in %s", (language) => {
  it("round-trips compact angular limits, sticky legs and a three-argument robot reset", () => {
    const path = { ...route(), maxOmega: 3, maxAlpha: 8 };
    path.waypoints[1] = { ...path.waypoints[1], maxAngVel: 2, maxAngAccel: 4 };
    path.waypoints[2] = { ...path.waypoints[2], inheritLimits: true };
    path.waypoints[3] = { ...path.waypoints[3], maxAngVel: 0, maxAngAccel: 0 };
    const source = generatePathCode(path, language);
    expect(source).toContain(".limits(4, 3, 8, 2, 4)");
    expect(source).toContain(".limits(4, 3, 8)");
    const parsed = parsePathCode(source, language, { current: path, effects: new Map() });
    expect(parsed.ok).toBe(true);
    if (!parsed.ok) return;
    expect(angular(parsed.doc)).toEqual(angular(path));
    expect(generatePathCode(parsed.doc, language)).toBe(source);
    const changed = parsePathCode(source.replace(".limits(4, 3, 8, 2, 4)", ".limits(4, 3, 8, 1, 2)"), language, { current: path, effects: new Map() });
    expect(changed.ok).toBe(true);
    if (changed.ok) expect(angular(changed.doc).slice(0, 2)).toEqual([{ maxOmega: 1, maxAlpha: 2 }, { maxOmega: 1, maxAlpha: 2 }]);
  });

  it("preserves boundary speed with the full eight-field constructor and keeps legacy code compact", () => {
    const path = { ...route(), maxOmega: 2, maxAlpha: 4, endVel: 1.5 };
    const source = generatePathCode(path, language);
    expect(source).toContain("4, 3, 8, 0, 1.5, 0, 2, 4");
    const parsed = parsePathCode(source, language, { current: path, effects: new Map() });
    expect(parsed.ok).toBe(true);
    if (parsed.ok) expect(pathLegLimits(parsed.doc)).toEqual(pathLegLimits(path));
    expect(generatePathCode(route(), language)).toContain(".limits(4, 3, 8)");
    expect(generatePathCode(route(), language)).not.toContain("TrajectoryConstraints");
  });
});
