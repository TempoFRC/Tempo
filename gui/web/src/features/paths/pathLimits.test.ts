import { afterEach, describe, expect, test } from "vitest";
import { configuredRobotLimits, pathLegLimits, presetLimits, resolvedPathLimits, zoneLegs, zonedLegs, visibleZoneRanges } from "./pathLimits";
import { DEFAULT_ROBOT, useRobotStore } from "../robot/robotStore";
import { useEditorStore } from "./pathEditorStore";
import { useProjectStore } from "../../workspace/projectStore";
import { useSettingsStore } from "../settings/settingsStore";
import { buildRoutedPlanRequest } from "../../planner/buildRoutedPlanRequest";
import { generatePathCode } from "../../code/codegen";
import { parsePathCode } from "../../code";
import type { PathProject } from "../../workspace/projectStore";

const path: PathProject = {
  id: "p", name: "Limits", createdAt: 0, updatedAt: 0, fieldLen: 20, fieldWid: 10,
  maxV: 4.5, maxA: 3, maxC: 8.1,
  waypoints: [{ x: 1, y: 2, heading: { fixedRad: 0 } },
    { x: 5, y: 2, heading: "any" }, { x: 9, y: 2, heading: "any" }, { x: 13, y: 2, heading: "any" }],
};

afterEach(() => {
  useEditorStore.setState(useEditorStore.getInitialState(), true);
  useSettingsStore.setState(useSettingsStore.getInitialState(), true);
  useRobotStore.setState({ config: structuredClone(DEFAULT_ROBOT) });
});

describe("leg limits", () => {
  test("pound-based robot mass reaches default paths, presets and inherited code limits", () => {
    const robot = { ...structuredClone(DEFAULT_ROBOT), mass: "135 lbs", slip: "120", cof: "1.2",
      maxV: "5.86 m/s", modules: DEFAULT_ROBOT.modules.map((module) => ({ ...module, gearing: "5.27" })) };
    useRobotStore.setState({ config: robot });
    useSettingsStore.setState({ autoPathLimits: true });
    const doc = { ...path, robotLimits: true };
    expect(buildRoutedPlanRequest(doc).constraints.max_acceleration_mps2).toBeCloseTo(11.772, 10);
    const half = { ...doc, waypoints: doc.waypoints.map((w, index) => index === 1 ? { ...w, preset: "HALF" as const } : w) };
    expect(buildRoutedPlanRequest(half).targets[0].constraints?.max_acceleration_mps2).toBe(5.886);
    for (const language of ["java", "python", "cpp"] as const) {
      expect(generatePathCode(doc, language)).not.toContain(".limits(");
      expect(generatePathCode({ ...doc, robotLimits: false, maxV: 5.832, maxA: 11.772, maxC: 11.772 }, language))
        .toContain(".limits(5.832, 11.772, 11.772)");
    }
    expect(useRobotStore.getState().config.mass).toBe("61.235 kg");
  });
  test("hardware presets resolve current and grip before capping acceleration", () => {
    const robot = { ...structuredClone(DEFAULT_ROBOT), maxV: "5.5", mass: "55 kg", slip: "80", cof: "1.1" };
    const careful = presetLimits("CAREFUL", configuredRobotLimits(robot));
    expect(careful.maxV).toBe(4.79);
    expect(careful.maxA).toBe(9.712);
    expect(careful.maxC).toBe(9.712);
    const weak = configuredRobotLimits({ ...robot, slip: "10" });
    expect(presetLimits("CAREFUL", weak).maxA).toBeCloseTo(weak.maxA * (8.5 - 0.15 * 2) / (10 - 0.15 * 2));
    const half = presetLimits("HALF", weak);
    expect(half.maxV).toBeCloseTo(weak.maxV / 2, 2);
    expect(half.maxA).toBeCloseTo(weak.maxA / 2, 2);
    expect(half.maxC).toBeCloseTo(weak.maxC / 2, 2);
    const heavy = configuredRobotLimits({ ...robot, slip: "10", mass: "110 kg" });
    expect(presetLimits("CAREFUL", heavy).maxA).toBeCloseTo(presetLimits("CAREFUL", weak).maxA / 2);
  });
  test("new paths follow robot limits; preview, code, custom edits and undo agree", () => {
    const originalRobot = useRobotStore.getState().config;
    useRobotStore.setState({ config: { ...structuredClone(DEFAULT_ROBOT), maxV: "5.5" } });
    useSettingsStore.setState({ maxV: 4.5, maxA: 3, maxC: 8.1, autoPathLimits: true });
    const doc = useProjectStore.getState().newPath("Hardware limits");
    useEditorStore.getState().loadProject({ ...doc, waypoints: path.waypoints });
    expect(doc.robotLimits).toBe(true);
    expect(useEditorStore.getState().maxA).toBeGreaterThan(8);
    useRobotStore.setState({ config: { ...useRobotStore.getState().config, driveSpeedAt12V: "4.8" } });
    expect(useEditorStore.getState().maxV).toBe(4.8);
    const current = useEditorStore.getState().currentProject()!;
    expect(buildRoutedPlanRequest(current).constraints.max_velocity_mps).toBe(4.8);
    for (const lang of ["java", "cpp", "python"] as const) {
      const source = generatePathCode(current, lang);
      expect(source).not.toContain(".limits(");
      const parsed = parsePathCode(source, lang, { current, effects: new Map() });
      expect(parsed.ok && parsed.doc.robotLimits).toBe(true);
    }
    useEditorStore.getState().setConstraints({ maxA: 12 });
    expect(useEditorStore.getState().robotLimits).toBe(false);
    useRobotStore.setState({ config: { ...useRobotStore.getState().config, driveSpeedAt12V: "4" } });
    expect(useEditorStore.getState().maxV).toBe(4.8);
    useEditorStore.getState().undo();
    expect(useEditorStore.getState()).toMatchObject({ maxV: 4, robotLimits: true });
    useEditorStore.setState(useEditorStore.getInitialState(), true);
    useRobotStore.setState({ config: originalRobot });
  });
  test("measured drive speed constrains hardware presets", () => {
    expect(configuredRobotLimits({ ...DEFAULT_ROBOT, driveSpeedAt12V: "3 m/s" }).maxV).toBe(3);
  });
  test("configured default edits propagate to default paths, but preserve custom path limits", () => {
    const doc = useProjectStore.getState().newPath("Defaults");
    useEditorStore.getState().loadProject({ ...doc, waypoints: path.waypoints });
    const originalV = useEditorStore.getState().maxV;
    useSettingsStore.getState().update({ maxA: 6 });
    expect(useSettingsStore.getState()).toMatchObject({ autoPathLimits: { maxV: true, maxA: false, maxC: true }, maxA: 6 });
    expect(useEditorStore.getState()).toMatchObject({ robotLimits: true, maxV: originalV, maxA: 6 });
    expect(buildRoutedPlanRequest({ ...doc, waypoints: path.waypoints }).constraints.max_acceleration_mps2).toBe(6);
    expect(generatePathCode({ ...doc, waypoints: path.waypoints }, "java")).not.toContain(".limits(");
    useEditorStore.getState().setConstraints({ maxA: 5 });
    useSettingsStore.getState().update({ maxA: 7 });
    expect(useEditorStore.getState().maxA).toBe(5);
    useEditorStore.getState().useRobotLimits();
    expect(useEditorStore.getState().maxA).toBe(7);
    useSettingsStore.getState().update({ autoPathLimits: true });
    expect(useEditorStore.getState().maxA).toBeCloseTo(configuredRobotLimits().maxA);
  });
  test("a manual velocity keeps inherited preview limits responsive to hardware acceleration and grip", () => {
    useSettingsStore.setState({ autoPathLimits: true, maxV: 4.5, maxA: 3, maxC: 8.1 });
    const doc = { ...path, robotLimits: true };
    useEditorStore.getState().loadProject(doc);
    useSettingsStore.getState().update({ maxV: 2.25 });
    const before = resolvedPathLimits(doc);
    expect(before.maxV).toBe(2.25);
    useRobotStore.getState().setRobot({ cof: "0.5" });
    const after = resolvedPathLimits(doc);
    expect(after.maxV).toBe(2.25);
    expect(after.maxA).toBeLessThan(before.maxA);
    expect(after.maxC).toBeLessThan(before.maxC);
    expect(useEditorStore.getState()).toMatchObject({ ...after, robotLimits: true });
    expect(buildRoutedPlanRequest(doc).constraints).toMatchObject({
      max_velocity_mps: after.maxV, max_acceleration_mps2: after.maxA, max_centripetal_mps2: after.maxC,
    });
    expect(useSettingsStore.getState()).toMatchObject({ maxV: 2.25, maxA: 3, maxC: 8.1,
      autoPathLimits: { maxV: false, maxA: true, maxC: true } });
  });
  test("preset numbers use the configured robot ceiling", () => {
    expect(presetLimits("CAREFUL", { maxV: 5, maxA: 10, maxC: 10 })).toEqual({ maxV: 4, maxA: 5, maxC: 7.1 });
  });
  test("zones lower velocity and acceleration on exactly the intersected legs", () => {
    const zone = { id: "slow", name: "Slow", startT: 1 / 3, endT: 2 / 3, maxVel: 1, maxAccel: 0.5 };
    const doc = { ...path, constraintZones: [zone] };
    expect(zoneLegs(doc, zone)).toEqual([2]);
    const request = buildRoutedPlanRequest(doc);
    expect(request.targets[0].constraints).toBeUndefined();
    expect(request.targets[1].constraints).toEqual({ max_velocity_mps: 1, max_acceleration_mps2: 0.5, max_centripetal_mps2: 8.1 });
    expect(request.targets[2].constraints).toBeUndefined();
    expect(zoneLegs(doc, { startT: 0.5, endT: 0.5 })).toEqual([]);
    expect(visibleZoneRanges({ ...path, constraintZones: [{ ...zone, startT: 0.4, endT: 0.6 }] }))
      .toEqual([{ ...zone, startT: 1 / 3, endT: 2 / 3 }]);
  });
  test("a zone edge on a waypoint leaves that waypoint's other leg alone", () => {
    // chord fractions of the four-point fixture: 0, 1/3, 2/3, 1.
    expect(zoneLegs(path, { startT: 1 / 3, endT: 0.5 })).toEqual([2]);
    expect(zoneLegs(path, { startT: 0.2, endT: 1 / 3 })).toEqual([1]);
    expect(zoneLegs(path, { startT: 0.2, endT: 0.5 })).toEqual([1, 2]);
    expect(zoneLegs(path, { startT: 0, endT: 1 })).toEqual([1, 2, 3]);
  });
  test("overlapping zones each keep their own whole-leg span", () => {
    const zones = [{ id: "a", name: "A", startT: 0.2, endT: 0.5, maxVel: 1 }, { id: "b", name: "B", startT: 0.4, endT: 0.9, maxVel: 2 }];
    expect(visibleZoneRanges({ ...path, constraintZones: zones }).map((zone) => [zone.id, zone.startT, zone.endT]))
      .toEqual([["a", 0, 2 / 3], ["b", 1 / 3, 1]]);
    expect(pathLegLimits({ ...path, constraintZones: zones }, { maxV: 5, maxA: 10, maxC: 10 }).map((leg) => leg.maxV)).toEqual([4.5, 1, 1, 2]);
  });
  test("coincident waypoints give every zone no legs", () => {
    const flat = { ...path, waypoints: path.waypoints.map((w) => ({ ...w, x: 1, y: 2 })) };
    expect(zoneLegs(flat, { startT: 0, endT: 1 })).toEqual([]);
    expect(visibleZoneRanges({ ...flat, constraintZones: [{ id: "z", name: "Z", startT: 0, endT: 1, maxVel: 1 }] })).toEqual([]);
  });
  test("zonedLegs names only legs under a zone that caps velocity or acceleration", () => {
    const zones = [
      { id: "cap", name: "Cap", startT: 0, endT: 0.4, maxVel: 1 },
      { id: "empty", name: "Empty", startT: 0.5, endT: 0.9 },
      { id: "accel", name: "Accel", startT: 0.9, endT: 1, maxAccel: 0.5 },
    ];
    expect([...zonedLegs({ ...path, constraintZones: zones })].sort()).toEqual([1, 2, 3]);
    expect(zonedLegs({ ...path, constraintZones: [zones[1]] }).size).toBe(0);
    expect(zonedLegs(path).size).toBe(0);
  });
  test("robot limits are derived once per config object", () => {
    const config = { ...structuredClone(DEFAULT_ROBOT), driveSpeedAt12V: "3 m/s" };
    const first = configuredRobotLimits(config);
    expect(configuredRobotLimits(config)).toBe(first);
    const edited = { ...config, driveSpeedAt12V: "2 m/s" };
    expect(configuredRobotLimits(edited)).not.toBe(first);
    expect(configuredRobotLimits(edited).maxV).toBe(2);
    expect(first.maxV).toBe(3);
  });
  test("a preset cannot bypass an overlapping zone", () => {
    const doc = { ...path, waypoints: path.waypoints.map((w) => ({ ...w, preset: "FULL" as const })),
      constraintZones: [{ id: "slow", name: "Slow", startT: 1 / 3, endT: 2 / 3, maxVel: 1, maxAccel: 0.5 }] };
    const limits = pathLegLimits(doc, { maxV: 5, maxA: 10, maxC: 10 });
    expect(limits[1]).toMatchObject({ maxV: 5, preset: "FULL" });
    expect(limits[2]).toMatchObject({ maxV: 1, maxA: 0.5, maxC: 10, preset: null });
    for (const language of ["java", "python", "cpp"] as const) {
      const code = generatePathCode(doc, language);
      expect(code).toContain(".limits(1, 0.5,");
    }
  });
  test("custom velocity, acceleration and centripetal limits survive code edits", () => {
    const doc = { ...path, waypoints: path.waypoints.map((w, i) => i === 1 ? { ...w, maxVel: 2, maxAccel: 1, maxCentripetal: 3 } : w) };
    for (const language of ["java", "python", "cpp"] as const) {
      const source = generatePathCode(doc, language);
      const parsed = parsePathCode(source, language, { current: path, effects: new Map() });
      expect(parsed.ok).toBe(true);
      if (!parsed.ok) continue;
      expect(pathLegLimits(parsed.doc).slice(1)).toEqual(pathLegLimits(doc).slice(1));
      const request = buildRoutedPlanRequest(parsed.doc);
      expect(request.targets.map((target) => target.constraints ?? request.constraints)).toMatchObject([
        { max_velocity_mps: 2, max_acceleration_mps2: 1, max_centripetal_mps2: 3 },
        { max_velocity_mps: 4.5, max_acceleration_mps2: 3, max_centripetal_mps2: 8.1 },
        { max_velocity_mps: 4.5, max_acceleration_mps2: 3, max_centripetal_mps2: 8.1 },
      ]);
    }
  });
});
