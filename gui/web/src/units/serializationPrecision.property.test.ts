import { beforeEach, expect, test } from "vitest";
import { generatePathCode } from "../code/codegen";
import { parsePathCode } from "../code/lowerComposer";
import { EMPTY_WORKSPACE_BINDINGS } from "../features/bindings/bindingsModel";
import { useBindingsStore } from "../features/bindings/bindingsStore";
import { usePackStore, type GamePack } from "../features/packs/packStore";
import { emitPackToml } from "../features/packs/toml/emitToml";
import { parsePackToml } from "../features/packs/toml/parseToml";
import { useEditorStore } from "../features/paths/pathEditorStore";
import { useAutoEditorStore } from "../features/autos/autoEditorStore";
import { poseConstants } from "../features/poses/PoseCodeMode";
import { usePoseStore } from "../features/poses/poseStore";
import { robotConfigCode } from "../features/robot/code/robotCodegen";
import { DEFAULT_ROBOT, useRobotStore } from "../features/robot/robotStore";
import { useSettingsStore } from "../features/settings/settingsStore";
import { autosFileCode } from "../features/sync/syncPayload";
import { robotSetupCode } from "../features/robot/code/robotSetupCode";
import { useProjectStore, type PathProject } from "../workspace/projectStore";
import { parseWorkspace, serializeWorkspace } from "../workspace/workspace";
import { ALL_UNIT_PAIRS, selectedUnit } from "../test/quantityDrafts";
import { parseMeasurementInput, roundCommittedValue, storedNumber } from "./measurements";
import { scopedUnits } from "./preferences";

beforeEach(() => {
  localStorage.clear();
  useEditorStore.setState(useEditorStore.getInitialState(), true);
  useAutoEditorStore.setState(useAutoEditorStore.getInitialState(), true);
  usePackStore.setState(usePackStore.getInitialState(), true);
  useBindingsStore.setState({ bindings: structuredClone(EMPTY_WORKSPACE_BINDINGS) });
});

test("every unit pair emits committed values unchanged in code, exports, sync and copied snippets", () => {
  let seed = 0xdec15;
  const random = () => { seed = (Math.imul(seed, 1664525) + 1013904223) >>> 0; return seed / 0x100000000; };
  for (const settings of ALL_UNIT_PAIRS) {
    useSettingsStore.setState(settings);
    const editor = scopedUnits(settings, "editor"), robot = scopedUnits(settings, "robot");
    const commit = (source: string, value: number, scope = editor) => roundCommittedValue(
      parseMeasurementInput(`${value} ${selectedUnit(source, scope)}`, source, scope)!, source, scope);
    const x = commit("m", 1 + random()), tiny = commit("m", random() * 0.004);
    const speed = commit("m/s", 2 + random()), acceleration = commit("m/s²", 3 + random());
    const rad = commit("rad", random()), mass = commit("kg", 100 + random(), robot);
    const inertia = commit("kg·m²", 1 + random() * 0.001, robot);
    const omega = commit("rad/s", 1 + random(), robot), alpha = commit("rad/s²", 2 + random(), robot);
    const path: PathProject = { id: "route", name: "Route", createdAt: 0, updatedAt: 0, fieldLen: 16, fieldWid: 8,
      maxV: speed, maxA: acceleration, maxC: acceleration, robotLimits: false,
      waypoints: [{ x, y: tiny, heading: { fixedRad: rad } }, { x: 3, y: 2, heading: "any", tolerance: { transM: tiny, rotRad: rad } }],
      rotTargets: [{ id: "turn", kind: "angle", segment: 1, at: 0.5, rad, turnRateRadPerSec: rad }] };
    const config = { ...structuredClone(DEFAULT_ROBOT), mass: `${mass} kg`, driveSpeedAt12V: "4.56789 m/s",
      momentOfInertiaKgM2: inertia, maxAngularVelocityRadS: omega, maxAngularAccelerationRadS2: alpha,
      autoAngularLimits: { velocity: false, acceleration: false }, obstacleMarginM: tiny };
    const pose = { id: "pose", name: "Pickup", kind: "waypoint" as const, x, y: tiny, headingRad: rad, createdAt: 0, updatedAt: 0 };
    const pack: GamePack = { id: "pack", name: "Pack", year: 2026, version: 1, fieldLen: 16, fieldWid: 8,
      origin: "alwaysBlue", symmetry: "none", createdAt: 0, updatedAt: 0,
      shapes: [{ id: "circle", bucket: "obstacle", alliance: "blue", geom: { kind: "circle", centerM: [x, tiny], radiusM: x } }] };
    useProjectStore.setState({ paths: { route: path }, autos: {} });
    useRobotStore.setState({ config });
    usePoseStore.setState({ poses: { pose } });
    const exported = parseWorkspace(serializeWorkspace(0));
    expect(exported.ok).toBe(true);
    if (!exported.ok) throw new Error(exported.error);
    expect(exported.bundle.paths.route.rotTargets).toEqual(path.rotTargets);
    expect(exported.bundle.paths.route.waypoints).toEqual(path.waypoints);
    expect(exported.bundle.robot.mass).toBe(config.mass);
    expect(exported.bundle.robot.momentOfInertiaKgM2).toBe(inertia);
    expect(exported.bundle.robot.maxAngularVelocityRadS).toBe(omega);
    expect(exported.bundle.robot.maxAngularAccelerationRadS2).toBe(alpha);
    expect(exported.bundle.robot.autoAngularLimits).toEqual(config.autoAngularLimits);
    expect(exported.bundle.robot.obstacleMarginM).toBe(tiny);
    expect(exported.bundle.poses?.pose).toEqual(pose);
    const toml = emitPackToml(pack);
    expect(toml).toContain(`centerM = [${x}, ${tiny}]`);
    expect(parsePackToml(toml).shapes[0].geom).toEqual(pack.shapes[0].geom);
    for (const lang of ["java", "python", "cpp"] as const) {
      useSettingsStore.setState({ defaultLang: lang });
      const code = generatePathCode(path, lang);
      // degree mode spells every angle and turn rate in degrees.
      for (const value of [x, tiny, ...(settings.angularUnit === "deg" ? [] : [rad]), speed, acceleration]) expect(code).toContain(storedNumber(value));
      for (const value of [x, tiny, rad]) expect(poseConstants([pose], lang, "2026", { className: "FieldPoses" })).toContain(storedNumber(value));
      expect(robotConfigCode(config, lang)).toContain(lang === "java" ? `.withMass(${mass})` : `.with_mass(${mass})`);
      const synced = autosFileCode(useSettingsStore.getState().defaultLang);
      for (const value of [x, tiny, ...(settings.angularUnit === "deg" ? [] : [rad]), speed, acceleration]) expect(synced.body).toContain(storedNumber(value));
      expect(autosFileCode(lang)).toEqual(synced);
      expect(robotSetupCode(config, lang, "2026").config).toContain(lang === "java" ? `.withMass(${mass})` : `.with_mass(${mass})`);
      const parsed = parsePathCode(code, lang, { current: path, effects: new Map() });
      expect(parsed.ok, JSON.stringify(parsed)).toBe(true);
      if (parsed.ok) {
        expect(parsed.doc.rotTargets).toEqual(path.rotTargets);
        expect(parsed.doc.waypoints).toEqual(path.waypoints);
      }
    }
  }
}, 180000);
