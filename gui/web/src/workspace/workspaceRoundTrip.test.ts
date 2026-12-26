// A workspace file is the team's portable project: exporting one and importing
// it must give back every document field. The documents here are generated from
// a seeded random source and typed with Required<...>, so a field added to a
// document type without a value here fails the type check, and a field the
// import drops fails the comparison.
import { beforeEach, describe, expect, it } from "vitest";
import { quantizeDocument } from "../units/documentPrecision";
import { useProjectStore, type AutoProject, type FoldersRegistry, type PathProject } from "./projectStore";
import { buildWorkspace, applyWorkspace, parseWorkspace, serializeWorkspace } from "./workspace";
import { DEFAULT_ROBOT, migrateRobot, useRobotStore, type RobotConfig } from "../features/robot/robotStore";
import { usePackStore, type PackDoc } from "../features/packs/packStore";
import { usePoseStore, type NamedPose } from "../features/poses/poseStore";
import { useBindingsStore } from "../features/bindings/bindingsStore";
import type { WorkspaceBindings } from "../features/bindings/bindingsModel";
import { useSettingsStore } from "../features/settings/settingsStore";
import type { ConstraintZone, EventMarker, RotTarget, Waypoint } from "../features/paths/pathEditorStore";
import type { RunCommand, SetlistNode } from "../features/autos/tree";
import { SPEED_LEVELS } from "../features/paths/speedLevels";

/** mulberry32: a small seeded source, so a failing seed reproduces. */
function source(seed: number) {
  let state = seed >>> 0;
  const next = () => {
    state = (state + 0x6d2b79f5) >>> 0;
    let t = state;
    t = Math.imul(t ^ (t >>> 15), t | 1);
    t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
  /** a value in [lo, hi) on the 1 mm grid documents are stored to. */
  const num = (lo: number, hi: number) => Math.round((lo + next() * (hi - lo)) * 1000) / 1000;
  const pick = <T,>(values: readonly T[]): T => values[Math.floor(next() * values.length)];
  const bool = () => next() < 0.5;
  return { num, pick, bool };
}
type Source = ReturnType<typeof source>;

/** command names a team gives in Commands may hold spaces; path commands store that name. */
const COMMAND_NAMES = ["intake", "Intake Piece", "shoot", "Stop Intake"] as const;

const CONDITIONS: readonly NonNullable<EventMarker["condition"]>["kind"][] = ["remaining", "matchTime", "passed", "entered", "exited", "inside", "when"];

function events(r: Source, variant: number): EventMarker[] {
  const condition = CONDITIONS[variant % CONDITIONS.length];
  const window: Required<Omit<EventMarker, "fraction" | "condition">> = {
    id: `during-${variant}`, name: r.pick(COMMAND_NAMES), phase: "during", from: r.num(0, 0.4), to: r.num(0.6, 1), onEnd: r.pick(COMMAND_NAMES),
  };
  return [
    { id: `before-${variant}`, name: r.pick(COMMAND_NAMES), phase: "before" },
    window,
    { id: `at-${variant}`, name: r.pick(COMMAND_NAMES), phase: "at", fraction: r.num(0, 1) },
    { id: `when-${variant}`, name: r.pick(COMMAND_NAMES), phase: "at",
      condition: condition === "remaining" || condition === "matchTime" ? { kind: condition, value: r.num(0.1, 10) }
        : condition === "when" ? { kind: condition, name: r.pick(["pieceSeen", "isReady()"]) } : { kind: condition, name: r.pick(["upper", "Blue Hub"]) } },
    { id: `after-${variant}`, name: r.pick(COMMAND_NAMES), phase: "after" },
  ];
}

function waypoint(r: Source, index: number, variant: number): Required<Waypoint> {
  const headings: Waypoint["heading"][] = ["any", { fixedRad: r.num(-3, 3) }, { facePoint: { x: r.num(0, 16), y: r.num(0, 8) } }];
  const junctions: Required<Waypoint>["junction"][] = [{ type: "smooth", fraction: r.num(0.1, 1) }, { type: "stop" }, { type: "wait", seconds: r.num(0.1, 3) }, null];
  const keepIns: Required<Waypoint>["keepIn"][] = [
    { kind: "zone", id: "safe" }, { kind: "near", id: "safe", distM: r.num(0.1, 1) },
    { kind: "rect", minX: r.num(0, 4), minY: r.num(0, 4), maxX: r.num(5, 9), maxY: r.num(5, 8) },
    { kind: "circle", cx: r.num(2, 10), cy: r.num(2, 6), r: r.num(0.5, 2) }, null,
  ];
  const at = variant + index;
  return {
    id: `wp-${index}`,
    x: r.num(0.5, 16), y: r.num(0.5, 8),
    heading: headings[at % headings.length],
    curve: r.pick(["smooth", "straight"] as const),
    follow: r.pick(["trajectory", "purePursuit", "regulatedPursuit", "stanley"]),
    followArg: r.num(0.1, 2),
    junction: junctions[at % junctions.length],
    preset: r.pick([...SPEED_LEVELS, null]),
    inheritLimits: r.bool(),
    maxVel: r.num(0.5, 4), maxAccel: r.num(0.5, 4), maxCentripetal: r.num(0.5, 4), maxAngVel: r.num(0.5, 6), maxAngAccel: r.num(0.5, 6),
    endVel: r.num(0, 1),
    keepIn: keepIns[at % keepIns.length],
    events: events(r, at),
    failCase: { timeoutSec: r.pick([null, r.num(0.5, 4)]), command: r.pick(COMMAND_NAMES) },
    arriveWith: r.pick([{ command: r.pick(COMMAND_NAMES), fraction: r.num(0, 1) }, { command: r.pick(COMMAND_NAMES) }]),
    until: r.pick(["pieceSeen", "isReady()", null]),
    untilSensor: r.pick(["sensor-ready", null]),
    timeout: r.pick([null, r.num(0.5, 5)]),
    tolerance: { transM: r.num(0.01, 0.2), rotRad: r.num(0.01, 0.2) },
    crossings: [
      { terrainId: "bump", allowanceM: r.num(0, 0.3) * 2 },
      { terrainId: "trench", allowanceM: 0, target: { xM: r.num(1, 15), yM: r.num(1, 7), headingRad: r.num(-3, 3), poseId: "pose-wp", usePoseHeading: r.bool() } },
    ],
    extension: { frontM: r.num(0, 0.5), backM: r.num(0, 0.5), leftM: r.num(0, 0.5), rightM: r.num(0, 0.5) },
    extensionMode: r.pick(["auto", "none", "custom"] as const),
    poseId: r.pick(["pose-wp", null]),
    bias: { dirRad: r.num(-3, 3), reachM: r.num(0.1, 2) },
  };
}

function path(r: Source, id: string, variant: number): Required<PathProject> {
  const waypoints = [0, 1, 2].map((index) => waypoint(r, index, variant));
  const rotTargets: RotTarget[] = [
    { id: "angle", kind: "angle", segment: 1, at: r.num(0.1, 0.9), rad: r.num(-3, 3), turnRateRadPerSec: r.pick([null, r.num(0.5, 6)]) },
    { id: "aim", kind: "aim", segment: 2, at: r.num(0, 0.4), until: r.num(0.5, 1), aimX: r.num(0, 16), aimY: r.num(0, 8), poseId: r.pick(["pose-mark", null]) },
    { id: "lock", kind: "lock", segment: 1, at: r.num(0, 0.5) },
    { id: "key", kind: "key", segment: 2, at: r.num(0.5, 1) },
  ];
  const zone: Required<ConstraintZone> = {
    id: "slow", name: "Slow", startT: r.num(0, 0.4), endT: r.num(0.5, 1),
    maxVel: r.num(0.5, 3), maxAccel: r.pick([null, r.num(0.5, 3)]), maxAngVel: r.num(0.5, 6), maxAngAccel: r.num(0.5, 6),
  };
  return {
    id, name: `Path ${variant}`, codeName: `path${variant}`, createdAt: 1000 + variant, updatedAt: 2000 + variant,
    waypoints, fieldLen: 16.541, fieldWid: 8.069,
    maxV: r.num(1, 4), maxA: r.num(1, 4), maxC: r.num(1, 8), maxOmega: r.num(1, 6), maxAlpha: r.num(1, 6),
    robotLimits: r.bool(), lang: r.pick(["java", "python", "cpp"] as const),
    thumb: r.pick([null, { samples: [r.num(0, 1), r.num(0, 1), r.num(0, 1)] }]),
    rotTargets, constraintZones: [zone], endVel: waypoints[2].endVel ?? 0,
    folder: r.pick([null, "Qualification"]), origin: r.pick(["blue", "red", "neutral"] as const),
    resetOdometry: r.bool(), mirrorOf: "original",
    avoidZones: [{ kind: "zone", id: "hub" }, { kind: "rect", minX: 1, minY: 1, maxX: 2, maxY: 2 },
      { kind: "circle", cx: r.num(2, 10), cy: r.num(2, 6), r: r.num(0.5, 2) }, { kind: "square", cx: r.num(2, 10), cy: r.num(2, 6), side: r.num(0.5, 2) }],
    disableZones: ["hub"], enableZones: ["trench"],
  };
}

function poses(r: Source): Record<string, NamedPose> {
  const station: Required<NamedPose> = { id: "pose-wp", name: "Station", kind: "waypoint", x: r.num(0, 16), y: r.num(0, 8), headingRad: r.num(-3, 3), createdAt: 1, updatedAt: 2 };
  const { headingRad: _none, ...hub } = { ...station, id: "pose-mark", name: "Hub", kind: "landmark" as const };
  return { [station.id]: station, [hub.id]: hub };
}

function runCommands(r: Source): RunCommand[] {
  return [
    { id: "rc-before", phase: "before", commandId: "cmd-intake" },
    { id: "rc-during", phase: "during", leg: "wp-1", commandId: "cmd-intake", from: r.num(0, 0.4), to: r.num(0.6, 1), onEnd: "cmd-stop" },
    { id: "rc-at", phase: "at", leg: "wp-2", commandId: "cmd-shoot", at: { kind: "progress", fraction: r.num(0, 1) } },
    { id: "rc-time", phase: "at", commandId: "cmd-shoot", at: { kind: "matchTime", seconds: r.num(1, 14) } },
    { id: "rc-sensor", phase: "at", commandId: "cmd-shoot", at: { kind: "sensor", sensorId: "sensor-ready" } },
    { id: "rc-after", phase: "after", commandId: "cmd-stop" },
    { id: "rc-end", phase: "endWhen", untilSensor: "sensor-ready" },
    { id: "rc-typed", phase: "endWhen", leg: "wp-1", until: "pieceSeen" },
    { id: "rc-give-up", phase: "giveUpAfter", seconds: r.num(1, 5) },
    { id: "rc-fail", phase: "onFailure", commandId: "cmd-stop" },
  ];
}

function auto(r: Source, id: string, pathId: string, nested: string): Required<AutoProject> {
  const root: Extract<SetlistNode, { kind: "group" }> = { kind: "group", id: `${id}-root`, type: "sequence", children: [
    { kind: "composer", id: `${id}-drive`, composerId: pathId, extensionMode: "custom",
      extension: { frontM: r.num(0, 0.5), backM: 0, leftM: r.num(0, 0.5), rightM: 0 }, commands: runCommands(r) },
    { kind: "to", id: `${id}-to`, x: r.num(1, 15), y: r.num(1, 7), headingRad: r.num(-3, 3), bias: { dirRad: r.num(-3, 3), reachM: r.num(0.1, 2) },
      commands: [{ id: "to-at", phase: "at", leg: "target", commandId: "cmd-intake", at: { kind: "progress", fraction: r.num(0, 1) } }] },
    { kind: "to", id: `${id}-linked`, x: 2, y: 3, headingRad: 1.5, poseId: "pose-wp" },
    { kind: "to", id: `${id}-code`, x: r.num(1, 15), y: r.num(1, 7), code: { lang: "java", text: "FieldConstants.STATION" } },
    { kind: "group", id: `${id}-together`, type: r.pick(["parallel", "race", "deadline"] as const), children: [
      { kind: "command", id: `${id}-command`, commandId: "cmd-shoot", estDurationS: r.num(0.1, 3) },
      { kind: "command", id: `${id}-code-only`, commandId: "", code: { lang: "python", text: "spin_up" } },
      { kind: "wait", id: `${id}-wait`, seconds: r.num(0.1, 3) },
    ] },
    { kind: "check", id: `${id}-check`, condition: r.pick([{ kind: "sensor", sensorId: "sensor-ready" }, { kind: "matchTime", seconds: r.num(1, 14) }] as const),
      yes: { kind: "command", id: `${id}-yes`, commandId: "cmd-intake" },
      no: { kind: "group", id: `${id}-no`, type: "sequence", children: [{ kind: "wait", id: `${id}-no-wait`, seconds: 1 }, { kind: "setlist", id: `${id}-nested`, setlistId: nested }] } },
  ] };
  return {
    id, name: `Auto ${id}`, codeName: `auto_${id.replace(/-/g, "_")}`, createdAt: 10, updatedAt: 20, root,
    semanticRevision: 3, startPose: { x: r.num(1, 15), y: r.num(1, 7), headingRad: r.num(-3, 3) }, resetOdometry: r.bool(),
    origin: r.pick(["blue", "red", "neutral"] as const),
    avoidZones: [{ kind: "zone", id: "hub" }, { kind: "circle", cx: r.num(2, 10), cy: r.num(2, 6), r: r.num(0.5, 2) }],
    disableZones: ["hub"], folder: r.pick([null, "Elims"]),
    stepLayout: { start: { x: r.num(1, 50), y: r.num(1, 50) }, [`${id}-check:yes`]: { x: r.num(1, 50), y: 0 } },
  };
}

function bindings(r: Source): WorkspaceBindings {
  return { version: 1, commands: [
    { id: "cmd-intake", label: "Intake Piece", effect: { kind: "set", target: { ref: "intake-ext" } }, driveOwnership: "none",
      codeRefs: { java: "intakePiece()", python: "intake_piece", cpp: "IntakePiece" } },
    { id: "cmd-shoot", label: "Shoot", name: "shoot", effect: { kind: "transient", target: { inline: { frontM: r.num(0, 0.5), backM: 0, leftM: 0, rightM: 0 } } },
      driveOwnership: "unknown", codeRefs: { java: "shoot", python: "shoot", cpp: "Shoot" } },
    { id: "cmd-stop", label: "Stop Intake", effect: { kind: r.pick(["none", "clear"] as const) }, driveOwnership: "drivetrain",
      codeRefs: { java: "stopIntake", python: "stop_intake", cpp: "StopIntake" } },
  ], sensors: [
    { id: "sensor-ready", label: "Ready", codeRefs: { java: "isReady()", python: "is_ready", cpp: "IsReady" },
      legacy: { documentId: "auto", sensorId: "ready", predicate: "isReady", unverified: true } },
  ] };
}

/** the robot as the editor holds it once loaded; the kept and written code of the team's file is never carried by a workspace. */
function robot(r: Source): RobotConfig {
  const mass = r.num(40, 70);
  const complete: Required<Omit<RobotConfig, "commands" | "keptCode" | "writtenCode" | "keptCodeWithheld" | "isRedAllianceWithheld">> = {
    ...structuredClone(DEFAULT_ROBOT) as Required<RobotConfig>,
    constantBindings: { mass: { expression: "Constants.kRobotMass", value: mass } },
    drivetrainType: "swerve", strafeEfficiency: "0.75", mecanumMargin: "0.1", mecanumWheelOffsets: true, trackWidth: "0.55 m",
    swervePreset: { label: "SDS MK4i", ratio: "L2" }, wheelTread: r.pick(["colson", "blackNitrile"] as const),
    extensions: [{ id: "intake-ext", name: "Intake", extension: { frontM: r.num(0, 0.5), backM: 0, leftM: 0, rightM: 0 } }],
    mass: `${mass} kg`, maxV: "4.2 m/s", driveSpeedAt12V: "4.6 m/s",
    maxAngularVelocityRadS: r.num(1, 10), maxAngularAccelerationRadS2: r.num(1, 20), obstacleMarginM: r.num(0, 0.2),
    isRedAlliance: "isRed", isRedAllianceImports: ["import frc.robot.Alliance;"], isRedAllianceRead: "Alliance::isRed",
    autoAngularLimits: { velocity: false, acceleration: false }, momentOfInertiaKgM2: r.num(1, 8),
    autoCof: r.bool(), cof: "1.2", slip: "60", supplyCurrentLimit: "45", wheelPlaces: 4,
    tuning: {
      pid: { translation: { p: 5, i: 0, d: 0.1 }, rotation: { p: 4, i: 0, d: 0 } }, toleranceM: 0.04, toleranceRad: 0.05, lagS: 0.02,
      measured: { maxVelocity: 4.1, maxAcceleration: 6, maxDeceleration: 7, maxAngularVelocity: 9, maxAngularAcceleration: 20,
        acceleration: [{ speed: 0, acceleration: 8 }, { speed: 4, acceleration: 1 }], turning: [{ speed: 0, rate: 9, acceleration: 20 }], lag: 0.03, steeringLag: 0.01 },
      planning: { preplanAhead: 2, inBackground: true, warmWhileDisabled: false },
      replanning: { off: false, drift: "low", rate: 0.5, blend: 0.3, openingFirst: true, mode: "new" },
      terrain: { defaultCap: 1.5, caps: [{ id: "bump", mps: 1 }] },
    },
  };
  return migrateRobot(complete as unknown as Record<string, unknown>);
}

function packs(r: Source): Record<string, PackDoc> {
  const pack: Required<PackDoc> = {
    id: "custom", toml: 'name = "Practice"\n', tomlDraft: r.bool(),
    fieldImage: { dataUrl: "data:image/png;base64,AA==", align: { p0: [0, 0], p1: [r.num(100, 1000), r.num(100, 500)] }, opacity: r.num(0, 1), locked: r.bool() },
    createdAt: 5, updatedAt: 6, presetSource: 'name = "Shipped"\n',
    tags: { source: "layout.json", points: [{ id: 1, x: r.num(0, 16), y: r.num(0, 8) }], fieldLen: 16.541, fieldWid: 8.069 },
  };
  return { [pack.id]: pack };
}

function completeWorkspace(seed: number): void {
  const r = source(seed);
  const paths = Object.fromEntries([0, 1].map((variant) => {
    const id = `path-${seed}-${variant}`;
    return [id, quantizeDocument(path(r, id, seed * 2 + variant))];
  }));
  const pathId = Object.keys(paths)[0];
  const autos = { first: quantizeDocument(auto(r, "first", pathId, "second")), second: quantizeDocument(auto(r, "second", pathId, "first")) };
  const folders: FoldersRegistry = { paths: ["Qualification", "Empty"], autos: ["Elims"] };
  useProjectStore.setState({ paths, autos, folders });
  usePoseStore.setState({ poses: poses(r) });
  useBindingsStore.getState().replaceAll(bindings(r));
  useRobotStore.setState({ config: quantizeDocument(robot(r)) });
  usePackStore.setState({ packs: packs(r), activePackId: "custom" });
  useSettingsStore.setState({ maxV: r.num(1, 4), maxA: r.num(1, 4), maxC: r.num(1, 8), autoPathLimits: { maxV: false, maxA: r.bool(), maxC: false } });
}

function emptyStores(): void {
  useProjectStore.setState(useProjectStore.getInitialState(), true);
  usePackStore.setState({ packs: {}, activePackId: null });
  usePoseStore.setState({ poses: {} });
  useBindingsStore.setState(useBindingsStore.getInitialState(), true);
  useRobotStore.setState({ config: structuredClone(DEFAULT_ROBOT), hydrated: true });
  useSettingsStore.setState(useSettingsStore.getInitialState(), true);
}

beforeEach(() => { localStorage.clear(); emptyStores(); });

describe("exporting a workspace and importing it gives back every document field", () => {
  for (const seed of [1, 2, 3, 4, 5, 6, 7, 8]) {
    it(`seed ${seed}`, async () => {
      completeWorkspace(seed);
      const exported = buildWorkspace(0);
      const file = serializeWorkspace(0);
      emptyStores();
      const parsed = parseWorkspace(file);
      if (!parsed.ok) throw new Error(parsed.error);
      await applyWorkspace(parsed.bundle);
      expect(buildWorkspace(0)).toEqual(exported);
    });
  }
});
