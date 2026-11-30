import { quantizeDocument } from "../units/documentPrecision";
// documents that exercise every field the emitters can express, shared by the
// round-trip and error tests. The seeds mirror projectStore verbatim.
import type { AutoProject, PathProject } from "../workspace/projectStore";
import { DEFAULT_ROBOT, type RobotConfig } from "../features/robot/robotStore";
import { buildNamedCommandLookup, type NamedCommandLookup } from "../features/bindings/commandLookup";
import { buildEffectMap, type EffectMap } from "../features/bindings/extensionResolve";
import type { AutoCodegenLookup } from "./autoIr";

export const ROBOT: RobotConfig = {
  ...structuredClone(DEFAULT_ROBOT),
  extensions: [{ id: "ext-intake", name: "Intake out", extension: { frontM: 0.3, backM: 0, leftM: 0, rightM: 0 } }],
  commands: [
    {
      id: "cmd-intake", label: "Intake", effect: { kind: "none" },
      codeRefs: { java: "intakeCommand", python: "intake_command", cpp: "makeIntakeCommand" }, driveOwnership: "none",
    },
    {
      id: "cmd-shoot", label: "Shoot", effect: { kind: "none" },
      codeRefs: { java: "shootCommand", python: "shoot_command", cpp: "makeShootCommand" }, driveOwnership: "none",
    },
    {
      id: "cmd-aim", label: "Aim", effect: { kind: "none" },
      codeRefs: { java: "aimCommand", python: "aim_command", cpp: "makeAimCommand" }, driveOwnership: "none",
    },
    {
      // named after the path event marker it drives, so the effect map resolves it.
      id: "cmd-deploy", label: "deploy", name: "deploy", effect: { kind: "set", target: { ref: "ext-intake" } },
      codeRefs: { java: "deployCommand", python: "deploy_command", cpp: "makeDeployCommand" }, driveOwnership: "none",
    },
  ],
};

export const COMMANDS: NamedCommandLookup = buildNamedCommandLookup(ROBOT);
export const EFFECTS: EffectMap = buildEffectMap(ROBOT.commands ?? [], ROBOT.extensions ?? []);

const FIELD = { fieldLen: 16.541, fieldWid: 8.069 };

/** projectStore's seed paths. */
export const DEPOT_RUN: PathProject = {
  id: "depot-run", name: "Depot Run", createdAt: 0, updatedAt: 0,
  waypoints: [
    { x: 1.55, y: 6.70, heading: { fixedRad: 0 } },
    { x: 3.45, y: 6.65, heading: { fixedRad: 0 } },
    { x: 4.70, y: 5.05, heading: { fixedRad: -0.70 } },
  ],
  ...FIELD, maxV: 4.5, maxA: 3, maxC: 8.1, thumb: null, resetOdometry: true,
};
export const COLLECT_BALLS: PathProject = {
  id: "collect-balls", name: "Collect Balls", createdAt: 0, updatedAt: 0,
  waypoints: [
    { x: 1.55, y: 6.70, heading: "any" },
    { x: 4.20, y: 6.30, heading: "any" },
    { x: 6.80, y: 5.20, heading: "any" },
    { x: 8.20, y: 3.40, heading: "any" },
  ],
  ...FIELD, maxV: 4.5, maxA: 3, maxC: 8.1, thumb: null, resetOdometry: true,
};
export const BACK_OUT: PathProject = {
  id: "back-out", name: "Back Out", createdAt: 0, updatedAt: 0,
  waypoints: [
    { x: 8.20, y: 3.40, heading: "any" },
    { x: 7.30, y: 3.85, heading: "any" },
    { x: 8.00, y: 2.90, heading: "any" },
  ],
  ...FIELD, maxV: 3.0, maxA: 3, maxC: 8.1, thumb: null, resetOdometry: true,
};

/** every leg option the Composer emitter writes, across four legs. */
export const FEATURED: PathProject = quantizeDocument({
  id: "featured", name: "Featured Route", createdAt: 5, updatedAt: 9, folder: "demo",
  origin: "red", resetOdometry: false, endVel: 0.5,
  ...FIELD, maxV: 4, maxA: 3, maxC: 5,
  waypoints: [
    { id: "wp-0", x: 1, y: 2, heading: { fixedRad: 0.5 } },
    {
      id: "wp-1", x: 3, y: 2, heading: "any", preset: "HALF", curve: "straight",
      junction: { type: "stop" }, keepIn: { kind: "zone", id: "wing" },
      events: [
        { id: "ev-1", name: "intake", phase: "before" },
        { id: "ev-2", name: "rev", phase: "during" },
        { id: "ev-3", name: "ping", phase: "at", fraction: 0.25 },
        { id: "ev-4", name: "shoot", phase: "after" },
      ],
      crossings: [{ terrainId: "bump", allowanceM: 0 }, { terrainId: "cable", allowanceM: 0.15 }],
      extensionMode: "custom", extension: { frontM: 0.2, backM: 0, leftM: 0.1, rightM: 0 },
      poseId: "pose-shared",
    },
    {
      id: "wp-2", x: 5, y: 4, heading: { facePoint: { x: 8, y: 4 } }, maxVel: 2.5, endVel: 1,
      junction: { type: "wait", seconds: 1.5 }, keepIn: { kind: "rect", minX: 0, minY: 0, maxX: 8, maxY: 8 },
      failCase: { timeoutSec: 2, command: "backup" }, until: "hopperFull", timeout: 3,
      tolerance: { transM: 0.05, rotRad: 5 * (Math.PI / 180) }, extensionMode: "none",
    },
    {
      id: "wp-3", x: 7, y: 5, heading: { fixedRad: -1.2 }, junction: { type: "smooth", fraction: 0.6 },
      keepIn: { kind: "circle", cx: 6, cy: 5, r: 2 }, failCase: { timeoutSec: 2.5, command: "recover" },
    },
    {
      id: "wp-4", x: 9, y: 5, heading: "any", junction: { type: "smooth", fraction: 1 },
      events: [{ id: "ev-5", name: "deploy", phase: "during" }],
    },
  ],
  rotTargets: [
    { id: "rt-1", kind: "angle", segment: 1, at: 0.5, rad: 90 * (Math.PI / 180) },
    { id: "rt-2", segment: 2, at: 0.3, rad: 45 * (Math.PI / 180), turnRateRadPerSec: 180 * (Math.PI / 180), kind: "angle" },
    { id: "rt-3", segment: 3, at: 0.7, kind: "aim", until: 1, aimX: 2, aimY: 5, turnRateRadPerSec: 90 * (Math.PI / 180) },
  ],
  constraintZones: [{ id: "cz-1", name: "Slow", startT: 0, endT: 0.3, maxVel: 1.5, maxAccel: 2, maxAngVel: null }],
});

export const PATHS: Record<string, PathProject> = {
  [DEPOT_RUN.id]: DEPOT_RUN, [COLLECT_BALLS.id]: COLLECT_BALLS, [BACK_OUT.id]: BACK_OUT, [FEATURED.id]: FEATURED,
};

/** projectStore's seed auto. */
export const DEPOT_SWEEP: AutoProject = {
  id: "depot-sweep", name: "Depot Sweep", createdAt: 0, updatedAt: 0,
  root: { kind: "group", id: "node-seed-root", type: "sequence",
    children: [{ kind: "composer", id: "node-seed-1", composerId: "depot-run" }] },
  semanticRevision: 0, startPose: null, resetOdometry: true,
};

export const BACK_OUT_AUTO: AutoProject = {
  id: "back-out-auto", name: "Back Out Auto", createdAt: 0, updatedAt: 0, startPose: null, resetOdometry: true,
  root: { kind: "group", id: "n-bo-root", type: "sequence",
    children: [{ kind: "composer", id: "n-bo-1", composerId: "back-out" }] },
};

/** every step kind, every group kind (nested), a wait, and step fields the code never says. */
export const EVERYTHING_AUTO: AutoProject = {
  id: "everything", name: "Everything Auto", createdAt: 1, updatedAt: 2, semanticRevision: 6,
  startPose: { x: 1.55, y: 6.7, headingRad: 0 }, resetOdometry: false, origin: "blue", folder: "demo",
  avoidZones: [{ kind: "circle", cx: 4, cy: 4, r: 1 }], disableZones: ["reef"],
  root: { kind: "group", id: "n-root", type: "sequence", children: [
    { kind: "composer", id: "n-1", composerId: "collect-balls", extensionMode: "custom", extension: { frontM: 0.1, backM: 0, leftM: 0, rightM: 0 } },
    { kind: "setlist", id: "n-2", setlistId: "back-out-auto" },
    { kind: "wait", id: "n-3", seconds: 0.5 },
    { kind: "command", id: "n-4", commandId: "cmd-intake", estDurationS: 1.5 },
    { kind: "group", id: "n-5", type: "parallel", children: [
      { kind: "command", id: "n-5a", commandId: "cmd-shoot" },
      { kind: "wait", id: "n-5b", seconds: 0.25 },
    ] },
    { kind: "group", id: "n-6", type: "race", children: [
      { kind: "wait", id: "n-6a", seconds: 1 },
      { kind: "command", id: "n-6b", commandId: "cmd-aim" },
    ] },
    { kind: "group", id: "n-7", type: "deadline", children: [
      { kind: "command", id: "n-7a", commandId: "cmd-intake" },
      { kind: "group", id: "n-7b", type: "sequence", children: [
        { kind: "wait", id: "n-7b1", seconds: 0.1 },
        { kind: "command", id: "n-7b2", commandId: "cmd-shoot" },
      ] },
    ] },
    { kind: "group", id: "n-9", type: "parallel", children: [
      { kind: "command", id: "n-9a", commandId: "cmd-aim" },
      { kind: "group", id: "n-9b", type: "race", children: [
        { kind: "wait", id: "n-9b1", seconds: 0.2 },
        { kind: "command", id: "n-9b2", commandId: "cmd-shoot" },
      ] },
    ] },
  ] },
};

export const AUTOS: Record<string, AutoProject> = {
  [DEPOT_SWEEP.id]: DEPOT_SWEEP, [BACK_OUT_AUTO.id]: BACK_OUT_AUTO, [EVERYTHING_AUTO.id]: EVERYTHING_AUTO,
};

export const AUTO_LOOKUP: AutoCodegenLookup = {
  composer: (id) => PATHS[id],
  setlist: (id) => AUTOS[id],
  namedCommands: COMMANDS,
};
