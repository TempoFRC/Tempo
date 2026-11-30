import { beforeEach, expect, test } from "vitest";
import { generatePathCode, generateRoutineSource } from "../code/codegen";
import { emitDocumentCode } from "../code/emit";
import { parsePathCode } from "../code/lowerComposer";
import { parseAutoCode } from "../code/lowerSetlist";
import { buildAutoDefinitionLookup, migratePath, useProjectStore, type PathProject } from "../workspace/projectStore";
import { useEditorStore } from "../features/paths/pathEditorStore";
import { useAutoEditorStore } from "../features/autos/autoEditorStore";
import { usePoseStore } from "../features/poses/poseStore";
import { poseConstants } from "../features/poses/PoseCodeMode";
import { DEFAULT_ROBOT, useRobotStore } from "../features/robot/robotStore";
import { robotConfigCode, footprintConfigCode } from "../features/robot/code/robotCodegen";
import type { RobotPathLimits } from "../features/robot/code/robotCodegen";
import { robotSetupCode } from "../features/robot/code/robotSetupCode";
import { discoverRobotConfig } from "../features/sync/configSource";
import type { Placement } from "../features/robotCode/where";
import { setupFileSource } from "../features/robotCode/projectFiles";
import { autosFileCode } from "../features/sync/syncPayload";
import { useSettingsStore } from "../features/settings/settingsStore";
import { useBindingsStore } from "../features/bindings/bindingsStore";
import { EMPTY_WORKSPACE_BINDINGS } from "../features/bindings/bindingsModel";
import { emitPackToml } from "../features/packs/toml/emitToml";
import { parsePackToml } from "../features/packs/toml/parseToml";
import { PRESETS } from "../features/packs/presets";
import { usePackStore } from "../features/packs/packStore";
import { usePackEditorStore } from "../features/packs/packEditorStore";
import { buildWorkspace, parseWorkspace, serializeWorkspace } from "../workspace/workspace";
import { quantizeDocument } from "./documentPrecision";
import { quantize } from "./precision";
import { bindRobotConstant, robotConstantExpression } from "../features/robot/constantBindings";
import { evaluateConfigNumber } from "../features/sync/configSource";
import { findNode } from "../features/autos/tree";

const LANGUAGES = ["java", "python", "cpp"] as const;
const SETUP_FILE: Placement = { file: "TempoSetup", path: "TempoSetup", spot: "file", className: "TempoSetup", packageName: "frc.robot" };
const editor = () => useEditorStore.getState();
const raw = 1.23456789012345;
const path = (): PathProject => ({ id: "route", name: "Route", createdAt: 0, updatedAt: 0,
  fieldLen: 16.541, fieldWid: 8.069, maxV: 3.345678901, maxA: 4.234567891, maxC: 5.456789012,
  robotLimits: false, maxOmega: 1.345678901, maxAlpha: 2.234567891,
  waypoints: [{ id: "start", x: 13.845332906400213, y: 4.601291056568351, heading: { fixedRad: 0 } },
    { id: "end", x: 8.199865656355444, y: 6.870830637687194, heading: { fixedRad: -0.20802811050411119 },
      tolerance: { transM: 0.123456789, rotRad: 0.23456789 }, endVel: 0.123456789,
      junction: { type: "smooth", fraction: 0.345678901 }, keepIn: { kind: "circle", cx: 8.123456789, cy: 4.234567891, r: 8.123456789 },
      extensionMode: "custom", extension: { frontM: 0.123456789, backM: 0, leftM: 0, rightM: 0 } }],
  rotTargets: [{ id: "rotation", kind: "angle", segment: 1, at: 0.234567891, rad: raw, turnRateRadPerSec: raw }],
  avoidZones: [{ kind: "circle", cx: 0.123456789, cy: 0.123456789, r: 0.0123456789 }],
});

beforeEach(() => {
  localStorage.clear();
  useProjectStore.setState(useProjectStore.getInitialState(), true);
  useEditorStore.setState(useEditorStore.getInitialState(), true);
  useAutoEditorStore.setState(useAutoEditorStore.getInitialState(), true);
  useSettingsStore.setState(useSettingsStore.getInitialState(), true);
  usePoseStore.setState({ poses: {} });
  useBindingsStore.setState({ bindings: structuredClone(EMPTY_WORKSPACE_BINDINGS) });
  usePackStore.setState({ packs: {}, activePackId: null });
  useRobotStore.setState({ config: structuredClone(DEFAULT_ROBOT) });
});

function scan(source: string, label: string) {
  expect(source.match(/(?<![\w.])[-+]?\d+\.\d{5,}(?:[eE][-+]?\d+)?/g), label).toBeNull();
  expect(source.match(/(?<![\w.])-0(?:\.0+)?(?=[,)};\s])/g), label).toBeNull();
}

function grid(value: unknown, key = "") {
  if (typeof value === "number") {
    const angularOrFraction = /(?:Rad|rad|Omega|Alpha|AngVel|AngAccel)$/.test(key)
      || ["fixedRad", "turnRateRadPerSec", "fraction", "at", "startT", "endT"].includes(key);
    const scale = angularOrFraction ? 10000 : 1000;
    expect(Math.abs(value * scale - Math.round(value * scale)), key).toBeLessThan(1e-7);
    expect(Object.is(value, -0), key).toBe(false);
  } else if (Array.isArray(value)) value.forEach((entry) => grid(entry, key));
  else if (value && typeof value === "object") Object.entries(value).forEach(([field, entry]) => grid(entry, field));
}

function roundtrip(document: PathProject) {
  grid(document);
  for (const language of LANGUAGES) {
    const code = generatePathCode(document, language);
    scan(code, `path ${language}`);
    const imported = parsePathCode(code, language, { current: document, effects: new Map() });
    expect(imported.ok, JSON.stringify(imported)).toBe(true);
    if (!imported.ok) throw new Error("Path import failed");
    expect(imported.doc, language).toEqual(document);
    expect(generatePathCode(imported.doc, language)).toBe(code);
    const fresh = parsePathCode(code, language, { current: { ...document, waypoints: [], rotTargets: [] }, effects: new Map() });
    expect(fresh.ok, JSON.stringify(fresh)).toBe(true);
    if (fresh.ok) { grid(fresh.doc); expect(generatePathCode(fresh.doc, language)).toBe(code); }
  }
}

test("random interaction sequences commit quantized geometry and round-trip in every language", () => {
  for (let seed = 1; seed <= 16; seed++) {
    let state = seed;
    const random = () => { state = (Math.imul(state, 1664525) + 1013904223) >>> 0; return state / 2 ** 32; };
    useProjectStore.getState().addPath(path());
    editor().loadProject(useProjectStore.getState().paths.route);
    editor().select(1);
    for (let step = 0; step < 32; step++) {
      const x = 1 + random() * 14, y = 1 + random() * 6, angle = (random() - 0.5) * 6;
      switch (step % 8) {
        case 0: editor().beginGesture(); editor().moveWaypoint(1, x, y); editor().endGesture(); break;
        case 1: editor().nudgeSelection(random() * 0.02, random() * 0.02); break;
        case 2: editor().mirrorPath(); break;
        case 3: editor().updateWaypoint(1, { heading: { fixedRad: angle } }); break;
        case 4: editor().updateRotTarget("rotation", { at: random(), rad: angle, aimX: x, aimY: y }); break;
        case 5: editor().updateWaypoint(1, { heading: { facePoint: { x, y } } }); break;
        case 6: editor().undo(); editor().redo(); break;
        case 7: editor().replaceFromProject({ ...editor().currentProject()!, origin: random() > 0.5 ? "red" : "blue" }); break;
      }
      roundtrip(editor().currentProject()!);
    }
    editor().saveProject();
    grid(useProjectStore.getState().paths.route);
  }
});

test("inverse mirrors, repeated drag samples, and no-op source edits do not drift", () => {
  useProjectStore.getState().addPath(path());
  editor().loadProject(useProjectStore.getState().paths.route);
  editor().moveWaypoint(1, raw, raw);
  const baseline = editor().currentProject()!;
  for (let index = 0; index < 100; index++) {
    editor().moveWaypoint(1, raw, raw);
    editor().mirrorPath(); editor().mirrorPath();
    for (const language of LANGUAGES) {
      const current = editor().currentProject()!;
      const parsed = parsePathCode(generatePathCode(current, language), language, { current, effects: new Map() });
      if (!parsed.ok) throw new Error(JSON.stringify(parsed));
      editor().replaceFromProject(parsed.doc);
    }
  }
  expect(editor().currentProject()!.waypoints).toEqual(baseline.waypoints);
  expect(editor().currentProject()!.rotTargets).toEqual(baseline.rotTargets);
});

test("raw source imports and repeated flips preserve the quantized route", () => {
  for (let seed = 1; seed <= 64; seed++) {
    const x = 1 + (seed * 1.234567891) % 12, y = 1 + (seed * 0.987654321) % 6;
    const document = quantizeDocument(path());
    for (const language of LANGUAGES) {
      const source = generatePathCode(document, language).replace(/\.to\([^,]+, [^,)]+/, `.to(${x}, ${y}`);
      const imported = parsePathCode(source, language, { current: document, effects: new Map() });
      if (!imported.ok) throw new Error(JSON.stringify(imported));
      expect(imported.doc.waypoints[1]).toMatchObject({ x: Number(x.toFixed(3)), y: Number(y.toFixed(3)) });
      roundtrip(imported.doc);
    }
    document.waypoints[1].heading = { fixedRad: seed % 2 ? 3.1416 : -3.1416 };
    useProjectStore.getState().addPath(document);
    const auto = useProjectStore.getState().newAuto(`Flip ${seed}`);
    const store = () => useAutoEditorStore.getState();
    store().loadAuto(auto.id);
    const drive = store().addComposer(auto.root.id, document.id)!;
    for (let repeat = 0; repeat < 4; repeat++) {
      expect(store().flip(drive)).toEqual({ flipped: 1 });
      grid(useProjectStore.getState().paths);
      expect(store().flip(drive)).toEqual({ flipped: 1 });
      expect(findNode(store().auto!.root, drive)).toMatchObject({ composerId: document.id });
      expect(useProjectStore.getState().paths[document.id]).toEqual(document);
    }
  }
});

test("subscribers observe committed precision and integer timestamps remain fixed points", () => {
  let publications = 0;
  const stop = useEditorStore.subscribe((state) => { grid(state.waypoints); publications++; });
  try {
    useEditorStore.setState({ waypoints: path().waypoints });
    editor().moveWaypoint(1, raw, -raw);
    expect(publications).toBeGreaterThan(0);
  } finally { stop(); }
  for (const value of [0, -0, 0.0005, -0.0005, Date.UTC(2026, 9, 13), Number.MAX_SAFE_INTEGER]) {
    const once = quantize(value);
    expect(quantize(once)).toBe(once);
    if (Number.isInteger(value)) expect(once).toBe(value === 0 ? 0 : value);
  }
});

test("all source generators, robot code snippets, sync payloads, and workspace exports bound literals", () => {
  useProjectStore.getState().addPath(path());
  const pose = usePoseStore.getState().newPose("Pickup", { x: raw, y: raw, headingRad: raw });
  grid(pose);
  useRobotStore.getState().setRobot({ mass: "54.123456789 kg", driveSpeedAt12V: "4.9123456789 m/s",
    obstacleMarginM: raw, maxAngularVelocityRadS: raw, maxAngularAccelerationRadS2: raw,
    autoAngularLimits: { velocity: false, acceleration: false } });
  const created = useProjectStore.getState().newAuto("Routine");
  useAutoEditorStore.getState().loadAuto(created.id);
  useAutoEditorStore.getState().addWait(created.root.id, raw);
  const drive = useAutoEditorStore.getState().addComposer(created.root.id, "route")!;
  useAutoEditorStore.getState().flip(drive);
  useAutoEditorStore.getState().save();
  const auto = useProjectStore.getState().autos[created.id];
  const lookup = buildAutoDefinitionLookup();
  for (const language of LANGUAGES) {
    useSettingsStore.setState({ defaultLang: language });
    const document = useProjectStore.getState().paths.route;
    const config = useRobotStore.getState().config;
    const generated = generateRoutineSource(auto, language, lookup);
    if (!generated.ok) throw new Error(JSON.stringify(generated.issues));
    const authored = generated.value.regions.find((region) => region.kind === "authored")!;
    const parsed = parseAutoCode(authored.text, language, { current: auto, paths: useProjectStore.getState().paths,
      autos: useProjectStore.getState().autos, commands: lookup.namedCommands });
    expect(parsed.ok, JSON.stringify(parsed)).toBe(true);
    if (parsed.ok) expect(parsed.doc).toEqual(auto);
    const emitted = emitDocumentCode("path", document, language, { effects: new Map() });
    if (!emitted.ok) throw new Error(JSON.stringify(emitted.issues));
    const setup = robotSetupCode(config, language, "2026");
    for (const [name, source] of Object.entries({ path: generatePathCode(document, language),
      auto: generated.value.source, editable: emitted.full,
      poses: poseConstants([pose], language, "2026", { className: "FieldPoses" }), robot: robotConfigCode(config, language),
      footprint: footprintConfigCode(config, language), setup: JSON.stringify(setup),
      robotPage: JSON.stringify(autosFileCode(language)), export: serializeWorkspace(0) })) scan(source, `${language} ${name}`);
  }
});

test("load migration is idempotent and changes coordinates by at most half a millimeter", async () => {
  const original = path();
  const migrated = migratePath(original);
  expect(migratePath(migrated)).toBe(migrated);
  for (const [index, waypoint] of migrated.waypoints.entries()) {
    expect(Math.abs(waypoint.x - original.waypoints[index].x)).toBeLessThanOrEqual(0.0005);
    expect(Math.abs(waypoint.y - original.waypoints[index].y)).toBeLessThanOrEqual(0.0005);
  }
  localStorage.setItem("tempo.paths.v2", JSON.stringify({ route: original }));
  await useProjectStore.getState().hydrate();
  expect(useProjectStore.getState().paths.route).toEqual(migrated);
  const once = localStorage.getItem("tempo.paths.v2");
  await useProjectStore.getState().hydrate();
  expect(localStorage.getItem("tempo.paths.v2")).toBe(once);
  const exported = parseWorkspace(serializeWorkspace(0));
  expect(exported.ok).toBe(true);
  if (exported.ok) expect(exported.bundle.paths.route).toEqual(buildWorkspace(0).paths.route);
});

test("direct store replacement and pack commits use their quantity precision", () => {
  useProjectStore.setState({ paths: { route: path() } });
  useEditorStore.setState({ waypoints: path().waypoints });
  usePoseStore.setState({ poses: { p: { id: "p", name: "P", kind: "waypoint", x: raw, y: -raw, headingRad: raw, createdAt: 0, updatedAt: 0 } } });
  grid(useProjectStore.getState().paths); grid(editor().waypoints); grid(usePoseStore.getState().poses);
  usePackEditorStore.getState().setToml('[field]\nlengthIn = 651.22123456789 # 1.234567890\nwidthM = 8.123456789\n');
  usePackEditorStore.getState().save();
  expect(usePackEditorStore.getState().toml).toBe('[field]\nlengthM = 16.541 # 1.234567890\nwidthM = 8.1235\n');
  for (const value of [-0, 0.0005, -0.0005, raw, -raw, 1e-8]) {
    expect(quantize(quantize(value))).toBe(quantize(value));
    expect(Object.is(quantize(value), -0)).toBe(false);
  }
  expect(quantizeDocument({ x: 1.001, rad: 1.0001 })).toEqual({ x: 1.001, rad: 1.0001 });
});


test.each(LANGUAGES)("robot configuration re-import and generation are identical in %s", (language) => {
  useRobotStore.getState().setRobot({ mass: "56.123456789 kg", driveSpeedAt12V: "4.9123456789 m/s",
    maxAngularVelocityRadS: 1.23456789, maxAngularAccelerationRadS2: 2.3456789,
    autoAngularLimits: { velocity: false, acceleration: false } });
  const config = useRobotStore.getState().config;
  const defaults = { maxV: 3.123, maxA: 4.234, maxC: 5.345 };
  const generated = robotSetupCode(config, language, "2026", defaults);
  const source = setupFileSource(config, language, "2026", SETUP_FILE, defaults).text;
  const imported = discoverRobotConfig(source, language, config)!;
  expect(imported).not.toBeNull();
  expect(imported.config).toEqual(config);
  expect(imported.defaults).toEqual(defaults);
  expect(robotSetupCode(imported.config, language, "2026", imported.defaults as typeof defaults)).toEqual(generated);
});

test("generated Java constant expressions evaluate to the stored quantity", () => {
  for (let index = 1; index <= 64; index++) {
    const value = 40 + index * 0.123456789;
    const expression = "frc.robot.Constants.mass";
    const config = bindRobotConstant(useRobotStore.getState().config, "mass", { expression, value });
    const generated = robotSetupCode(config, "java", "2026");
    scan(generated.config, "constant configuration");
    const body = /\.withMass\((.+)\)$/m.exec(generated.config)![1];
    expect(evaluateConfigNumber(body, { [expression]: value })).toBe(Number(value.toFixed(3)));
    const source = setupFileSource(config, "java", "2026", SETUP_FILE).text;
    expect(source).toContain(`(double) (${expression})`);
    for (const text of [source, source.replaceAll(`(double) (${expression})`, expression)]) {
      const imported = discoverRobotConfig(text, "java", config, { [expression]: value })!;
      // a respelled reference is kept for the next write; the settings are the same.
      const { writtenCode: _spelling, ...settings } = imported.config;
      expect(settings).toEqual(config);
      expect(robotSetupCode(settings, "java", "2026", imported.defaults as RobotPathLimits)).toEqual(generated);
    }
  }
});


test("constant rounding matches storage at signed midpoints and zero", () => {
  for (let index = 0; index < 256; index++) for (const sign of [-1, 1]) {
    const value = sign * (index / 1000 + 0.0005);
    const expression = "frc.robot.Constants.moduleY";
    const config = bindRobotConstant(useRobotStore.getState().config, "module.FL.y", { expression, value });
    const stored = Number.parseFloat(config.modules[0].y);
    const generated = robotConstantExpression(config, "module.FL.y", "java", String(stored));
    scan(generated, "signed constant");
    expect(evaluateConfigNumber(generated, { [expression]: value })).toBe(stored);
  }
  for (const value of [-0, -1e-8]) {
    const config = bindRobotConstant(useRobotStore.getState().config, "module.FL.y", { expression: "frc.robot.Constants.tiny", value });
    expect(evaluateConfigNumber(robotConstantExpression(config, "module.FL.y", "java", "0"), { "frc.robot.Constants.tiny": value })).toBe(0);
  }
});


test("field pack exports preserve authored precision and regenerate identically", () => {
  for (let index = 1; index <= 32; index++) {
    const pack = { ...PRESETS[0], fieldLen: 16.541, fieldWid: 8.0693,
      shapes: [{ id: "post", bucket: "obstacle" as const, alliance: "blue" as const,
        geom: { kind: "circle" as const, centerM: [index * 0.123456789, index * 0.0987654321] as [number, number], radiusM: 0.123456789 } }] };
    const source = emitPackToml(pack);
    const parsed = parsePackToml(source);
    expect(parsed.shapes).toEqual(pack.shapes);
    expect(emitPackToml(parsed)).toBe(source);
    expect(parsed.fieldCenter).toEqual([parsed.fieldLen / 2, parsed.fieldWid / 2]);
  }
});
