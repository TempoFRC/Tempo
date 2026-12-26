import { quantizeDocument } from "../units/documentPrecision";
import { practiceRealm } from "./activity";
// A portable workspace file: everything a user authored (paths, autos, robot, packs)
// in one JSON bundle. Export it to back up or move to another machine; import to
// open it. This module serializes, parses and applies workspace data;
// workspaceIo.ts handles browser file access.
import {
  useProjectStore,
  migrateAutoRecords,
  storedAutos,
  migrateAvoidZones,
  migratePath,
  migrateFolders,
  type PathProject,
  type AutoProject,
  type FoldersRegistry,
} from "./projectStore";
import { normalizeSwervePreset } from "../features/robot/swervePresets";
import { migrateRobot, ROBOT_FILE, ROBOT_KEY, useRobotStore, type CommandEffect, type RobotConfig } from "../features/robot/robotStore";
import { isTypedCondition } from "../features/bindings/sensorLookup";
import { checkedCodeName } from "../code/codeName";

import {
  MAX_FIELD_IMAGE_DATA_URL_LENGTH,
  fieldImageSourceIssue,
  normalizePack,
  packDocFromGamePack,
  usePackStore,
  type FieldImage,
  type GamePack,
  type Geom,
  type PackDoc,
  type PackTags,
} from "../features/packs/packStore";
import type { ConstraintZone, EventMarker, RotTarget, Waypoint } from "../features/paths/pathEditorStore";
import { detachLandmarkLinks, migrateNamedPose, usePoseStore, type NamedPose } from "../features/poses/poseStore";
import {
  beginBindingsReplacement, BINDINGS_STORAGE_FILE, BINDINGS_STORAGE_KEY, endBindingsReplacement,
  enqueueBindingsPersistence, useBindingsStore,
} from "../features/bindings/bindingsStore";
import { BINDINGS_JOURNAL_FILE, BINDINGS_JOURNAL_KEY } from "./hydrateBindings";
import { loadPersistedChecked, persistChecked, RecordAccessError, StoredRecordError } from "./persist";
import { replaceWorkspaceTracking, trackingInWorkspace, validTracking, workspaceTrackingRecord, WORKSPACE_TRACKING_FILE, WORKSPACE_TRACKING_KEY,
  type WrittenFiles } from "../features/robotCode/writtenFiles";
import { migrateWorkspaceBindings } from "../features/bindings/migration";
import type { WorkspaceBindings } from "../features/bindings/bindingsModel";
import { crossingDepthIssue } from "../features/paths/crossingDepth";
import { validBias } from "../features/paths/bias";
import { calculatedPathLimits, migrateDefaultLimits, type PathLimitSources } from "../features/robot/defaultLimits";
import { useSettingsStore } from "../features/settings/settingsStore";
import { BUNDLED_PACKS } from "../features/packs/bundledRegistry";
import { compactTuning, type PidGains, type RobotTuning } from "../features/robot/tuning";
import { collectClosestRemovals } from "./closestRemoval";
import { SPEED_LEVELS, storedSpeedLevel } from "../features/paths/speedLevels";

interface WorkspacePathLimits {
  maxV: number;
  maxA: number;
  maxC: number;
  autoPathLimits: PathLimitSources;
}

export interface WorkspaceBundle {
  format: "tempo-workspace";
  version: 1 | 2;
  exportedAt: number;
  paths: Record<string, PathProject>;
  autos: Record<string, AutoProject>;
  /** `codeBindings` is written for older builds only and ignored on import. */
  robot: RobotConfig & { readonly codeBindings?: unknown };
  /** default motion limits and their calculated sources, independent of UI preferences. */
  pathLimits?: WorkspacePathLimits;
  /** required in version 2; version 1 carries command declarations in the robot record. */
  bindings?: WorkspaceBindings;
  packs: Record<string, PackDoc>;
  /** absent in older files, whose import keeps the current selection. Null means no pack is active. */
  activePackId?: string | null;
  /** project-browser folders, including empty folders. */
  folders?: FoldersRegistry;
  /** named poses. Absent in bundles written before poses existed. */
  poses?: Record<string, NamedPose>;
  /** what Tempo last wrote to robot project files; exported while New code tracking is on. */
  codeTracking?: WrittenFiles;
}

/** snapshot the live stores into a bundle. `now` is injected for deterministic tests. */
export function buildWorkspace(now: number): WorkspaceBundle {
  const { packs, activePackId } = usePackStore.getState();
  return {
    format: "tempo-workspace",
    version: 2,
    exportedAt: now,
    paths: Object.fromEntries(Object.entries(useProjectStore.getState().paths).map(([id, path]) => [id, migratePath(path)])),
    autos: storedAutos(useProjectStore.getState().autos),
    robot: { ...physicalRobot(useRobotStore.getState().config), codeBindings: LEGACY_CODE_BINDINGS },
    pathLimits: currentPathLimits(),
    bindings: useBindingsStore.getState().bindings,
    packs,
    activePackId,
    folders: useProjectStore.getState().folders,
    poses: usePoseStore.getState().poses,
    ...(trackingInWorkspace() ? { codeTracking: workspaceTrackingRecord() } : {}),
  };
}

export function serializeWorkspace(now: number): string {
  return JSON.stringify(buildWorkspace(now), null, 2);
}

// builds before 2026-09-25 reject a workspace whose robot record lacks this
// block, so exports carry it blank. It configures nothing in this build.
const LEGACY_CODE_BINDINGS = Object.freeze({
  conductor: {
    java: { driveSubsystem: "", poseGetter: "", velocityRunner: "" },
    python: { driveSubsystem: "", poseGetter: "", velocityRunner: "" },
    cpp: {
      poseGetter: "", velocityRunner: "", allianceSupplier: "", nowSSource: "",
      isScheduled: "", schedule: "", cancel: "", requirementPointers: [],
    },
  },
});

function physicalRobot(robot: RobotConfig): RobotConfig {
  const { commands: _commands, ...physical } = robot;
  return physical;
}

function currentPathLimits(): WorkspacePathLimits {
  const { maxV, maxA, maxC, autoPathLimits } = useSettingsStore.getState();
  return { maxV, maxA, maxC, autoPathLimits: calculatedPathLimits(autoPathLimits) };
}

function migrateWorkspacePathLimits(value: unknown, robot: RobotConfig): WorkspacePathLimits {
  if (value === undefined) {
    const limits = currentPathLimits();
    if (limits.autoPathLimits.maxV) {
      const legacy = migrateDefaultLimits({ autoPathLimits: true }, robot);
      limits.maxV = legacy.maxV;
      limits.autoPathLimits.maxV = calculatedPathLimits(legacy.autoPathLimits).maxV;
    }
    return limits;
  }
  const limits = record(value, "Workspace path limits");
  const sources = record(limits.autoPathLimits, "Workspace path limit sources");
  const result = {} as WorkspacePathLimits;
  result.autoPathLimits = {} as PathLimitSources;
  for (const key of ["maxV", "maxA", "maxC"] as const) {
    const number = finite(limits[key], `Workspace path limits.${key}`);
    if (number <= 0) throw new WorkspaceBoundaryError(`Workspace path limits.${key} must be positive`);
    if (typeof sources[key] !== "boolean") throw new WorkspaceBoundaryError(`Workspace path limit sources.${key} must be boolean`);
    result[key] = number;
    result.autoPathLimits[key] = sources[key];
  }
  return result;
}

export type ParseResult = { ok: true; bundle: WorkspaceBundle } | { ok: false; error: string };

class WorkspaceBoundaryError extends Error {}

function zoneIds(value: unknown, label: string): string[] {
  if (!Array.isArray(value) || value.length > 64) throw new WorkspaceBoundaryError(`${label} must be an array of at most 64 zone ids`);
  return value.map((id) => text(id, "avoid zone id"));
}

function record(value: unknown, label: string): Record<string, unknown> {
  if (typeof value !== "object" || value === null || Array.isArray(value)) {
    throw new WorkspaceBoundaryError(`${label} must be a plain object`);
  }
  const prototype = Object.getPrototypeOf(value);
  if (prototype !== Object.prototype && prototype !== null) {
    throw new WorkspaceBoundaryError(`${label} has an invalid prototype`);
  }
  const descriptors = Object.getOwnPropertyDescriptors(value);
  if (Object.values(descriptors).some((descriptor) => descriptor.get !== undefined || descriptor.set !== undefined)) {
    throw new WorkspaceBoundaryError(`${label} cannot contain accessor properties`);
  }
  return value as Record<string, unknown>;
}

function assertBoundedPlainData(value: unknown, label: string): void {
  const pending = [{ value, depth: 0 }];
  let nodes = 0;
  while (pending.length > 0) {
    const current = pending.pop()!;
    nodes += 1;
    if (nodes > 16_384 || current.depth > 64) {
      throw new WorkspaceBoundaryError(`${label} exceeds the bounded data graph`);
    }
    if (typeof current.value === "number" && !Number.isFinite(current.value)) {
      throw new WorkspaceBoundaryError(`${label} contains a non-finite number`);
    }
    if (typeof current.value === "string" && current.value.length > MAX_FIELD_IMAGE_DATA_URL_LENGTH) {
      throw new WorkspaceBoundaryError(`${label} contains an oversized string`);
    }
    if (current.value === null || typeof current.value !== "object") continue;
    if (Array.isArray(current.value)) {
      if (current.value.length > 8192) throw new WorkspaceBoundaryError(`${label} contains an oversized array`);
      for (const child of current.value) pending.push({ value: child, depth: current.depth + 1 });
      continue;
    }
    const currentRecord = record(current.value, label);
    for (const child of Object.values(currentRecord)) pending.push({ value: child, depth: current.depth + 1 });
  }
}

function text(value: unknown, label: string): string {
  if (typeof value !== "string" || value.length > 4096) throw new WorkspaceBoundaryError(`${label} must be a bounded string`);
  return value;
}

function finite(value: unknown, label: string): number {
  if (typeof value !== "number" || !Number.isFinite(value)) throw new WorkspaceBoundaryError(`${label} must be finite`);
  return value;
}

function booleanValue(value: unknown, label: string): boolean {
  if (typeof value !== "boolean") throw new WorkspaceBoundaryError(`${label} must be boolean`);
  return value;
}

function enumValue<T extends string>(value: unknown, allowed: readonly T[], label: string): T {
  if (typeof value !== "string" || !allowed.includes(value as T)) {
    throw new WorkspaceBoundaryError(`${label} is invalid`);
  }
  return value as T;
}

function point(value: unknown, label: string): [number, number] {
  if (!Array.isArray(value) || value.length !== 2) throw new WorkspaceBoundaryError(`${label} must be a point`);
  return [finite(value[0], `${label}[0]`), finite(value[1], `${label}[1]`)];
}

/**
 * the command a path names: a Commands entry by its name, which may hold spaces, or a code
 * name. Code generation writes a Commands entry's code name and refuses any other name that
 * is not a plain identifier, so the name itself is only bounded here.
 */
function commandName(value: unknown, label: string): string {
  return text(value, label).trim();
}

/** a typed End when: a plain name, or a method's name() that Java calls through a lambda. */
function typedCondition(value: unknown, label: string): string {
  const candidate = text(value, label).trim();
  if (candidate !== "" && !isTypedCondition(candidate)) {
    throw new WorkspaceBoundaryError(`${label} must be a single predicate identifier, or a method name followed by ()`);
  }
  return candidate;
}

const EVENT_CONDITIONS = ["remaining", "matchTime", "passed", "entered", "exited", "inside", "when"] as const;

/**
 * what starts an at command: a distance left or a match time (`value`), a pack element by id
 * (`name`, written as a string literal), or a typed condition (`name`, written as code, so
 * held to the End when rule).
 */
function eventCondition(value: unknown, label: string): NonNullable<EventMarker["condition"]> {
  const condition = record(value, label);
  const kind = enumValue(condition.kind, EVENT_CONDITIONS, `${label}.kind`);
  return {
    kind,
    ...(condition.value === undefined ? {} : { value: finite(condition.value, `${label}.value`) }),
    ...(condition.name === undefined ? {} : { name: kind === "when" ? typedCondition(condition.name, `${label}.name`) : text(condition.name, `${label}.name`) }),
  };
}

function migrateWaypoint(value: unknown, label: string): Waypoint {
  const waypoint = record(value, label);
  // a stored "hold" is the same translation waypoint as "any".
  let heading: Waypoint["heading"] = "any";
  if (waypoint.heading !== "any" && waypoint.heading !== "hold") {
    const rawHeading = record(waypoint.heading, `${label}.heading`);
    if ("fixedRad" in rawHeading) {
      if ("facePoint" in rawHeading) throw new WorkspaceBoundaryError(`${label}.heading is ambiguous`);
      heading = { fixedRad: finite(rawHeading.fixedRad, `${label}.heading.fixedRad`) };
    }
    else {
      const facing = record(rawHeading.facePoint, `${label}.heading.facePoint`);
      heading = { facePoint: {
        x: finite(facing.x, `${label}.heading.facePoint.x`),
        y: finite(facing.y, `${label}.heading.facePoint.y`),
      } };
    }
  }
  const migrated: Waypoint = {
    x: finite(waypoint.x, `${label}.x`),
    y: finite(waypoint.y, `${label}.y`),
    heading,
  };
  if (waypoint.id !== undefined) migrated.id = text(waypoint.id, `${label}.id`);
  if (waypoint.curve !== undefined) migrated.curve = enumValue(waypoint.curve, ["smooth", "straight"] as const, `${label}.curve`);
  if (waypoint.follow !== undefined) {
    migrated.follow = enumValue(waypoint.follow, ["trajectory", "purePursuit", "regulatedPursuit", "differential", "stanley", "adaptive", "decoupled", "governed", "learning", "selfTuning", "advanced"] as const, `${label}.follow`);
  }
  for (const field of ["followArg", "maxVel", "maxAccel", "maxCentripetal", "maxAngVel", "maxAngAccel", "endVel", "timeout"] as const) {
    if (waypoint[field] !== undefined && waypoint[field] !== null) migrated[field] = finite(waypoint[field], `${label}.${field}`);
    else if (waypoint[field] === null) migrated[field] = null;
  }
  if (waypoint.preset !== undefined) {
    migrated.preset = waypoint.preset === null ? null
      : enumValue(storedSpeedLevel(waypoint.preset), SPEED_LEVELS, `${label}.preset`);
  }
  if (waypoint.extensionMode !== undefined) {
    migrated.extensionMode = enumValue(waypoint.extensionMode, ["auto", "none", "custom"] as const, `${label}.extensionMode`);
  }
  if (waypoint.poseId !== undefined) migrated.poseId = waypoint.poseId === null ? null : text(waypoint.poseId, `${label}.poseId`);
  if (waypoint.until !== undefined) migrated.until = waypoint.until === null ? null : typedCondition(waypoint.until, `${label}.until`);
  // a sensor id that is not bounded, nonblank text names no sensor; it is dropped and the
  // file loads, as it does in builds that read no `untilSensor` at all.
  if (waypoint.untilSensor === null) migrated.untilSensor = null;
  else if (typeof waypoint.untilSensor === "string" && waypoint.untilSensor.trim() && waypoint.untilSensor.length <= 4096) {
    migrated.untilSensor = waypoint.untilSensor.trim();
  }
  // a bias that is not a finite direction with a positive reach shapes nothing; it is dropped and the file loads.
  if (waypoint.bias !== undefined) {
    const bias = validBias(waypoint.bias);
    if (bias) migrated.bias = bias;
  }
  // migration: older workspaces stored a per-waypoint Bézier `tangent`. The planner owns
  // segment geometry, so a stored tangent is discarded rather than read.
  if (waypoint.junction !== undefined) {
    if (waypoint.junction === null) migrated.junction = null;
    else {
      const junction = record(waypoint.junction, `${label}.junction`);
      const type = enumValue(junction.type, ["smooth", "stop", "wait"] as const, `${label}.junction.type`);
      migrated.junction = type === "smooth" ? { type, ...(junction.fraction === undefined ? {} : { fraction: finite(junction.fraction, `${label}.junction.fraction`) }) }
        : type === "wait" ? { type, seconds: finite(junction.seconds, `${label}.junction.seconds`) }
        : { type };
    }
  }
  if (waypoint.keepIn !== undefined) {
    if (waypoint.keepIn === null) migrated.keepIn = null;
    else {
      const keepIn = record(waypoint.keepIn, `${label}.keepIn`);
      if (keepIn.kind === "zone") migrated.keepIn = { kind: "zone", id: text(keepIn.id, `${label}.keepIn.id`) };
      else if (keepIn.kind === "near") migrated.keepIn = { kind: "near", id: text(keepIn.id, `${label}.keepIn.id`), distM: finite(keepIn.distM, `${label}.keepIn.distM`) };
      else if (keepIn.kind === "rect") migrated.keepIn = { kind: "rect", minX: finite(keepIn.minX, `${label}.keepIn.minX`), minY: finite(keepIn.minY, `${label}.keepIn.minY`), maxX: finite(keepIn.maxX, `${label}.keepIn.maxX`), maxY: finite(keepIn.maxY, `${label}.keepIn.maxY`) };
      else if (keepIn.kind === "circle") migrated.keepIn = { kind: "circle", cx: finite(keepIn.cx, `${label}.keepIn.cx`), cy: finite(keepIn.cy, `${label}.keepIn.cy`), r: finite(keepIn.r, `${label}.keepIn.r`) };
      else throw new WorkspaceBoundaryError(`${label}.keepIn.kind is invalid`);
    }
  }
  if (waypoint.events !== undefined) {
    if (!Array.isArray(waypoint.events) || waypoint.events.length > 4096) throw new WorkspaceBoundaryError(`${label}.events must be a bounded array`);
    migrated.events = waypoint.events.map((event, index) => {
      const eventLabel = `${label}.events[${index}]`;
      const item = record(event, eventLabel);
      const phase = enumValue(item.phase, ["before", "during", "after", "at"] as const, `${eventLabel}.phase`);
      return {
        id: text(item.id, `${eventLabel}.id`),
        name: commandName(item.name, `${eventLabel}.name`),
        phase,
        ...(item.fraction === undefined ? {} : { fraction: finite(item.fraction, `${eventLabel}.fraction`) }),
        ...(item.from === undefined ? {} : { from: finite(item.from, `${eventLabel}.from`) }),
        ...(item.to === undefined ? {} : { to: finite(item.to, `${eventLabel}.to`) }),
        ...(item.onEnd === undefined ? {} : { onEnd: commandName(item.onEnd, `${eventLabel}.onEnd`) }),
        ...(item.condition === undefined ? {} : { condition: eventCondition(item.condition, `${eventLabel}.condition`) }),
      };
    });
  }
  if (waypoint.failCase !== undefined) {
    if (waypoint.failCase === null) migrated.failCase = null;
    else {
      const failCase = record(waypoint.failCase, `${label}.failCase`);
      migrated.failCase = {
        timeoutSec: failCase.timeoutSec === null ? null : finite(failCase.timeoutSec, `${label}.failCase.timeoutSec`),
        command: commandName(failCase.command, `${label}.failCase.command`),
      };
    }
  }
  if (waypoint.arriveWith !== undefined) {
    if (waypoint.arriveWith === null) migrated.arriveWith = null;
    else {
      const arriveWith = record(waypoint.arriveWith, `${label}.arriveWith`);
      const fraction = arriveWith.fraction === undefined ? undefined : finite(arriveWith.fraction, `${label}.arriveWith.fraction`);
      if (fraction !== undefined && (fraction < 0 || fraction > 1)) throw new WorkspaceBoundaryError(`${label}.arriveWith.fraction must be between 0 and 1`);
      migrated.arriveWith = {
        command: commandName(arriveWith.command, `${label}.arriveWith.command`),
        ...(fraction === undefined ? {} : { fraction }),
      };
    }
  }
  if (waypoint.tolerance !== undefined) {
    if (waypoint.tolerance === null) migrated.tolerance = null;
    else {
      const tolerance = record(waypoint.tolerance, `${label}.tolerance`);
      migrated.tolerance = { transM: finite(tolerance.transM, `${label}.tolerance.transM`), rotRad: tolerance.rotRad === undefined
        ? finite(tolerance.rotDeg, `${label}.tolerance.rotDeg`) * (Math.PI / 180)
        : finite(tolerance.rotRad, `${label}.tolerance.rotRad`) };
    }
  }
  if (waypoint.crossings !== undefined) {
    if (!Array.isArray(waypoint.crossings) || waypoint.crossings.length > 4096) throw new WorkspaceBoundaryError(`${label}.crossings must be a bounded array`);
    migrated.crossings = waypoint.crossings.map((crossing, index) => {
      const crossingLabel = `${label}.crossings[${index}]`;
      const item = record(crossing, crossingLabel);
      const result: NonNullable<Waypoint["crossings"]>[number] = {
        terrainId: text(item.terrainId, `${crossingLabel}.terrainId`),
        allowanceM: finite(item.allowanceM, `${crossingLabel}.allowanceM`),
      };
      const depthIssue = crossingDepthIssue(result.allowanceM, item.target !== undefined);
      if (depthIssue) throw new WorkspaceBoundaryError(`${crossingLabel}: ${depthIssue}`);
      if (item.target !== undefined) {
        const target = record(item.target, `${crossingLabel}.target`);
        result.target = { xM: finite(target.xM, `${crossingLabel}.target.xM`), yM: finite(target.yM, `${crossingLabel}.target.yM`) };
        if (target.headingRad !== undefined) result.target.headingRad = finite(target.headingRad, `${crossingLabel}.target.headingRad`);
        if (target.poseId !== undefined) result.target.poseId = target.poseId === null ? null : text(target.poseId, `${crossingLabel}.target.poseId`);
        if (target.usePoseHeading !== undefined) {
          if (typeof target.usePoseHeading !== "boolean" || !result.target.poseId || result.target.headingRad === undefined) {
            throw new WorkspaceBoundaryError(`${crossingLabel}.target.usePoseHeading requires a boolean, a linked pose and a resolved heading`);
          }
          result.target.usePoseHeading = target.usePoseHeading;
        }
      }
      return result;
    });
  }
  if (waypoint.extension !== undefined) {
    if (waypoint.extension === null) migrated.extension = null;
    else {
      const extension = record(waypoint.extension, `${label}.extension`);
      migrated.extension = { frontM: finite(extension.frontM, `${label}.extension.frontM`), backM: finite(extension.backM, `${label}.extension.backM`), leftM: finite(extension.leftM, `${label}.extension.leftM`), rightM: finite(extension.rightM, `${label}.extension.rightM`) };
    }
  }
  if (waypoint.inheritLimits !== undefined) migrated.inheritLimits = booleanValue(waypoint.inheritLimits, `${label}.inheritLimits`);
  // closest spot data reaches migratePath, which takes it out and lists it in the load's notice.
  for (const key of ["spots", "spotHeadingRad"] as const) {
    if (waypoint[key] !== undefined) Object.assign(migrated, { [key]: waypoint[key] });
  }
  return migrated;
}

function migratePathRecords(value: unknown): Record<string, PathProject> {
  assertBoundedPlainData(value, "Workspace paths");
  const collection = record(value, "Workspace paths");
  return Object.fromEntries(Object.entries(collection).map(([key, candidate]) => {
    const path = record(candidate, `Path '${key}'`);
    const id = text(path.id, `Path '${key}'.id`);
    if (id !== key) {
      throw new WorkspaceBoundaryError(`Path registry key '${key}' does not match project id '${String(path.id)}'`);
    }
    if (!Array.isArray(path.waypoints) || path.waypoints.length > 4096) {
      throw new WorkspaceBoundaryError(`Path '${key}'.waypoints must be a bounded array`);
    }
    const waypoints = path.waypoints.map((waypoint, index) => migrateWaypoint(waypoint, `Path '${key}'.waypoints[${index}]`));
    if (path.rotTargets !== undefined && (!Array.isArray(path.rotTargets) || path.rotTargets.length > 4096)) {
      throw new WorkspaceBoundaryError(`Path '${key}'.rotTargets must be a bounded array`);
    }
    const rawRotTargets = ((path.rotTargets as unknown[] | undefined) ?? []).map((item, index) => {
      const entry = record(item, `Path '${key}'.rotTargets[${index}]`);
      // a Lock, a Key or a kind this editor does not know is kept as saved.
      if (typeof entry.kind === "string" && !["angle", "facing", "aim"].includes(entry.kind)) {
        text(entry.id, `Path '${key}'.rotTargets[${index}].id`);
        return { ...entry };
      }
      const kind = entry.kind === undefined ? undefined : enumValue(entry.kind, ["angle", "facing", "aim"] as const, `Path '${key}'.rotTargets[${index}].kind`);
      const result: Record<string, unknown> = { id: text(entry.id, `Path '${key}'.rotTargets[${index}].id`) };
      // an aim's heading comes from its point; a stored angle beside it is dropped by migration.
      if (kind !== "aim" || entry.rad !== undefined || entry.deg !== undefined) {
        result.rad = entry.rad === undefined ? finite(entry.deg, `Path '${key}'.rotTargets[${index}].deg`) * (Math.PI / 180)
          : finite(entry.rad, `Path '${key}'.rotTargets[${index}].rad`);
      }
      if (entry.segment !== undefined) {
        const segment = finite(entry.segment, `Path '${key}'.rotTargets[${index}].segment`);
        if (!Number.isSafeInteger(segment) || segment < 1) throw new WorkspaceBoundaryError(`Path '${key}'.rotTargets[${index}].segment is invalid`);
        result.segment = segment;
        result.at = finite(entry.at, `Path '${key}'.rotTargets[${index}].at`);
      } else result.t = finite(entry.t, `Path '${key}'.rotTargets[${index}].t`);
      if (entry.turnRateRadPerSec !== undefined) result.turnRateRadPerSec = entry.turnRateRadPerSec === null ? null : finite(entry.turnRateRadPerSec, `Path '${key}'.rotTargets[${index}].turnRateRadPerSec`);
      if (kind !== undefined) result.kind = kind;
      if (entry.aimX !== undefined) result.aimX = finite(entry.aimX, `Path '${key}'.rotTargets[${index}].aimX`);
      if (entry.aimY !== undefined) result.aimY = finite(entry.aimY, `Path '${key}'.rotTargets[${index}].aimY`);
      if (entry.until !== undefined) result.until = finite(entry.until, `Path '${key}'.rotTargets[${index}].until`);
      if (entry.poseId !== undefined) result.poseId = entry.poseId === null ? null : text(entry.poseId, `Path '${key}'.rotTargets[${index}].poseId`);
      if (entry.turnRateRadPerSec === undefined && entry.turnRateDegPerSec !== undefined) result.turnRateRadPerSec = entry.turnRateDegPerSec === null ? null : finite(entry.turnRateDegPerSec, `Path '${key}'.rotTargets[${index}].turnRateDegPerSec`) * (Math.PI / 180);
      return result;
    });
    if (path.constraintZones !== undefined && (!Array.isArray(path.constraintZones) || path.constraintZones.length > 4096)) {
      throw new WorkspaceBoundaryError(`Path '${key}'.constraintZones must be a bounded array`);
    }
    const constraintZones: ConstraintZone[] = ((path.constraintZones as unknown[] | undefined) ?? []).map((item, index) => {
      const entry = record(item, `Path '${key}'.constraintZones[${index}]`);
      const zone: ConstraintZone = {
        id: text(entry.id, `Path '${key}'.constraintZones[${index}].id`),
        name: text(entry.name, `Path '${key}'.constraintZones[${index}].name`),
        startT: finite(entry.startT, `Path '${key}'.constraintZones[${index}].startT`),
        endT: finite(entry.endT, `Path '${key}'.constraintZones[${index}].endT`),
      };
      for (const field of ["maxVel", "maxAccel", "maxAngVel", "maxAngAccel"] as const) {
        if (entry[field] !== undefined) zone[field] = entry[field] === null ? null : finite(entry[field], `Path '${key}'.constraintZones[${index}].${field}`);
      }
      return zone;
    });
    let thumb: PathProject["thumb"];
    if (path.thumb !== undefined && path.thumb !== null) {
      const rawThumb = record(path.thumb, `Path '${key}'.thumb`);
      if (!Array.isArray(rawThumb.samples) || rawThumb.samples.length > 16384) throw new WorkspaceBoundaryError(`Path '${key}'.thumb.samples must be a bounded array`);
      thumb = { samples: rawThumb.samples.map((sample, index) => finite(sample, `Path '${key}'.thumb.samples[${index}]`)) };
    } else if (path.thumb === null) thumb = null;
    const preMigrated: PathProject = {
      id,
      name: text(path.name, `Path '${key}'.name`),
      ...(path.codeName === undefined ? {} : { codeName: checkedCodeName(path.codeName) }),
      createdAt: finite(path.createdAt, `Path '${key}'.createdAt`),
      updatedAt: finite(path.updatedAt, `Path '${key}'.updatedAt`),
      waypoints,
      fieldLen: finite(path.fieldLen, `Path '${key}'.fieldLen`),
      fieldWid: finite(path.fieldWid, `Path '${key}'.fieldWid`),
      maxV: finite(path.maxV, `Path '${key}'.maxV`),
      maxA: finite(path.maxA, `Path '${key}'.maxA`),
      maxC: finite(path.maxC, `Path '${key}'.maxC`),
      ...(path.maxOmega === undefined ? {} : { maxOmega: finite(path.maxOmega, `Path '${key}'.maxOmega`) }),
      ...(path.maxAlpha === undefined ? {} : { maxAlpha: finite(path.maxAlpha, `Path '${key}'.maxAlpha`) }),
      ...(path.robotLimits === undefined ? {} : { robotLimits: booleanValue(path.robotLimits, `Path '${key}'.robotLimits`) }),
      ...(path.lang === undefined ? {} : { lang: enumValue(path.lang, ["java", "python", "cpp"] as const, `Path '${key}'.lang`) }),
      ...(thumb === undefined ? {} : { thumb }),
      ...(rawRotTargets.length === 0 && path.rotTargets === undefined ? {} : { rotTargets: rawRotTargets as unknown as RotTarget[] }),
      ...(path.constraintZones === undefined ? {} : { constraintZones }),
      ...(path.endVel === undefined ? {} : { endVel: finite(path.endVel, `Path '${key}'.endVel`) }),
      ...(path.avoidZones === undefined ? {} : { avoidZones: migrateAvoidZones(path.avoidZones, `Path '${key}'`) }),
      ...(path.disableZones === undefined ? {} : { disableZones: zoneIds(path.disableZones, `Path '${key}'.disableZones`) }),
      ...(path.enableZones === undefined ? {} : { enableZones: zoneIds(path.enableZones, `Path '${key}'.enableZones`) }),
      ...(path.folder === undefined ? {} : { folder: path.folder === null ? null : text(path.folder, `Path '${key}'.folder`) }),
      ...(path.origin === undefined ? {} : { origin: enumValue(path.origin, ["blue", "red", "neutral"] as const, `Path '${key}'.origin`) }),
      ...(path.resetOdometry === undefined ? {} : { resetOdometry: booleanValue(path.resetOdometry, `Path '${key}'.resetOdometry`) }),
      ...(path.mirrorOf === undefined ? {} : { mirrorOf: text(path.mirrorOf, `Path '${key}'.mirrorOf`) }),
    };
    const migrated = migratePath(preMigrated);
    if (migrated.rotTargets !== undefined) {
      migrated.rotTargets = migrated.rotTargets.map((target, index): RotTarget => {
        const field = (name: string) => `Path '${key}'.rotTargets[${index}].${name}`;
        const base = {
          id: text(target.id, field("id")),
          segment: finite(target.segment, field("segment")),
          at: finite(target.at, field("at")),
          ...(target.turnRateRadPerSec === undefined ? {} : { turnRateRadPerSec: target.turnRateRadPerSec === null ? null : finite(target.turnRateRadPerSec, field("turnRateRadPerSec")) }),
        };
        if (target.kind === "angle") return { ...base, kind: "angle", rad: finite(target.rad, field("rad")) };
        if (target.kind === "lock" || target.kind === "key") return { ...base, kind: target.kind };
        if (target.kind !== "aim") return target;
        return { ...base, kind: "aim", until: finite(target.until, field("until")),
          aimX: finite(target.aimX, field("aimX")), aimY: finite(target.aimY, field("aimY")),
          ...(target.poseId === undefined ? {} : { poseId: target.poseId === null ? null : text(target.poseId, field("poseId")) }) };
      });
    }
    return [key, migrated];
  }));
}

function validateGeom(value: unknown, label: string): Geom {
  const geom = record(value, label);
  if (geom.kind === "rect") return { kind: "rect", minM: point(geom.minM, `${label}.minM`), maxM: point(geom.maxM, `${label}.maxM`) };
  if (geom.kind === "circle") return { kind: "circle", centerM: point(geom.centerM, `${label}.centerM`), radiusM: finite(geom.radiusM, `${label}.radiusM`) };
  if (geom.kind === "poly" && Array.isArray(geom.verticesM) && geom.verticesM.length <= 4096) {
    return { kind: "poly", verticesM: geom.verticesM.map((vertex, index) => point(vertex, `${label}.verticesM[${index}]`)) };
  }
  throw new WorkspaceBoundaryError(`${label} has invalid geometry`);
}

/**
 * packs across the trust boundary.
 *
 * A pack is its TOML, so validating one is checking a bounded string and the
 * editor-only backdrop. Workspaces written before the TOML document carried a
 * shape model instead; those are converted here with the same emitter the
 * export button used, so an old workspace still opens.
 */
const MAX_PACK_TOML_LENGTH = 1024 * 1024;

function boundedPresetSource(value: unknown, key: string): string {
  if (typeof value !== "string") throw new WorkspaceBoundaryError(`Pack '${key}'.presetSource must be a string`);
  if (value.length > MAX_PACK_TOML_LENGTH) {
    throw new WorkspaceBoundaryError(`Pack '${key}'.presetSource exceeds the ${MAX_PACK_TOML_LENGTH}-character limit`);
  }
  return value;
}

/** surveyed points attached to a pack for checking its backdrop against. */
function packTags(value: unknown, label: string): PackTags | null {
  if (value === null) return null;
  const tags = record(value, label);
  if (!Array.isArray(tags.points) || tags.points.length > 4096) throw new WorkspaceBoundaryError(`${label}.points must be a bounded array`);
  return {
    source: text(tags.source, `${label}.source`),
    points: tags.points.map((entry, index) => {
      const tag = record(entry, `${label}.points[${index}]`);
      return { id: finite(tag.id, `${label}.points[${index}].id`), x: finite(tag.x, `${label}.points[${index}].x`), y: finite(tag.y, `${label}.points[${index}].y`) };
    }),
    fieldLen: finite(tags.fieldLen, `${label}.fieldLen`),
    fieldWid: finite(tags.fieldWid, `${label}.fieldWid`),
  };
}

function migratePackRecords(value: unknown): Record<string, PackDoc> {
  assertBoundedPlainData(value, "Workspace packs");
  const collection = record(value, "Workspace packs");
  return Object.fromEntries(Object.entries(collection).map(([key, candidate]) => {
    const pack = record(candidate, `Pack '${key}'`);
    if (text(pack.id, `Pack '${key}'.id`) !== key) {
      throw new WorkspaceBoundaryError(`Pack registry key '${key}' does not match pack id '${String(pack.id)}'`);
    }
    for (const field of ["createdAt", "updatedAt"] as const) finite(pack[field], `Pack '${key}'.${field}`);

    let fieldImage: FieldImage | null | undefined;
    if (pack.fieldImage !== undefined && pack.fieldImage !== null) {
      const image = record(pack.fieldImage, `Pack '${key}'.fieldImage`);
      const imageIssue = fieldImageSourceIssue(image.dataUrl);
      if (imageIssue !== null) throw new WorkspaceBoundaryError(`Pack '${key}'.fieldImage.dataUrl: ${imageIssue}`);
      const align = record(image.align, `Pack '${key}'.fieldImage.align`);
      fieldImage = {
        dataUrl: image.dataUrl as string,
        align: { p0: point(align.p0, `Pack '${key}'.fieldImage.align.p0`), p1: point(align.p1, `Pack '${key}'.fieldImage.align.p1`) },
        ...(image.opacity === undefined ? {} : { opacity: finite(image.opacity, `Pack '${key}'.fieldImage.opacity`) }),
        ...(image.locked === undefined ? {} : { locked: booleanValue(image.locked, `Pack '${key}'.fieldImage.locked`) }),
      };
      if (fieldImage.opacity !== undefined && (fieldImage.opacity < 0 || fieldImage.opacity > 1)) {
        throw new WorkspaceBoundaryError(`Pack '${key}'.fieldImage.opacity must be between 0 and 1`);
      }
    } else if (pack.fieldImage === null) fieldImage = null;

    if (pack.toml !== undefined && typeof pack.toml !== "string") {
      throw new WorkspaceBoundaryError(`Pack '${key}'.toml must be a string`);
    }
    if (typeof pack.toml === "string") {
      if (pack.toml.length > MAX_PACK_TOML_LENGTH) {
        throw new WorkspaceBoundaryError(`Pack '${key}'.toml exceeds the ${MAX_PACK_TOML_LENGTH}-character limit`);
      }
      return [key, {
        id: key,
        toml: pack.toml,
        ...(pack.tomlDraft === undefined ? {} : { tomlDraft: booleanValue(pack.tomlDraft, `Pack '${key}'.tomlDraft`) }),
        ...(fieldImage === undefined ? {} : { fieldImage }),
        // the shipped text a default pack started from; without it, hydrate cannot tell an edited default from an old one.
        ...(pack.presetSource === undefined ? {} : { presetSource: boundedPresetSource(pack.presetSource, key) }),
        ...(pack.tags === undefined ? {} : { tags: packTags(pack.tags, `Pack '${key}'.tags`) }),
        createdAt: finite(pack.createdAt, `Pack '${key}'.createdAt`),
        updatedAt: finite(pack.updatedAt, `Pack '${key}'.updatedAt`),
      } satisfies PackDoc];
    }

    // pre-TOML workspace: rebuild the shape model far enough to emit its TOML.
    text(pack.name, `Pack '${key}'.name`);
    for (const field of ["year", "fieldLen", "fieldWid"] as const) finite(pack[field], `Pack '${key}'.${field}`);
    if (pack.version !== 1 || !["alwaysBlue", "fieldCenter"].includes(String(pack.origin))
      || !["rotational", "mirror", "none"].includes(String(pack.symmetry))) {
      throw new WorkspaceBoundaryError(`Pack '${key}' has invalid version or field policy`);
    }
    if (!Array.isArray(pack.shapes) || pack.shapes.length > 4096) {
      throw new WorkspaceBoundaryError(`Pack '${key}'.shapes must be a bounded array`);
    }
    const shapes = pack.shapes.map((shape, index) => {
      const item = record(shape, `Pack '${key}'.shapes[${index}]`);
      const bucket = enumValue(item.bucket, ["obstacle", "terrain", "region"] as const, `Pack '${key}'.shapes[${index}].bucket`);
      const alliance = enumValue(item.alliance, ["blue", "red", "neutral"] as const, `Pack '${key}'.shapes[${index}].alliance`);
      let region: GamePack["shapes"][number]["region"];
      if (item.region !== undefined) {
        const rawRegion = record(item.region, `Pack '${key}'.shapes[${index}].region`);
        region = rawRegion.effect === undefined ? {}
          : { effect: enumValue(rawRegion.effect, ["avoid"] as const, `Pack '${key}'.shapes[${index}].region.effect`) };
        if (rawRegion.enabled !== undefined) {
          if (bucket !== "region") throw new WorkspaceBoundaryError(`Pack '${key}'.shapes[${index}].region.enabled is only valid for region shapes`);
          region.enabled = booleanValue(rawRegion.enabled, `Pack '${key}'.shapes[${index}].region.enabled`);
        }
      }
      return {
        id: text(item.id, `Pack '${key}'.shapes[${index}].id`),
        bucket,
        alliance,
        ...(item.mirror === undefined ? {} : { mirror: booleanValue(item.mirror, `Pack '${key}'.shapes[${index}].mirror`) }),
        ...(item.mirrorH === undefined ? {} : { mirrorH: text(item.mirrorH, `Pack '${key}'.shapes[${index}].mirrorH`) }),
        geom: validateGeom(item.geom, `Pack '${key}'.shapes[${index}].geom`),
        ...(bucket === "region" && region !== undefined ? { region } : {}),
      };
    });
    const fieldCenter = pack.fieldCenter === undefined ? undefined : point(pack.fieldCenter, `Pack '${key}'.fieldCenter`);
    const legacy: GamePack = {
      id: key,
      name: text(pack.name, `Pack '${key}'.name`),
      year: finite(pack.year, `Pack '${key}'.year`),
      version: 1,
      fieldLen: finite(pack.fieldLen, `Pack '${key}'.fieldLen`),
      fieldWid: finite(pack.fieldWid, `Pack '${key}'.fieldWid`),
      origin: enumValue(pack.origin, ["alwaysBlue", "fieldCenter"] as const, `Pack '${key}'.origin`),
      symmetry: enumValue(pack.symmetry, ["rotational", "mirror", "none"] as const, `Pack '${key}'.symmetry`),
      ...(fieldCenter === undefined ? {} : { fieldCenter }),
      shapes,
      createdAt: finite(pack.createdAt, `Pack '${key}'.createdAt`),
      updatedAt: finite(pack.updatedAt, `Pack '${key}'.updatedAt`),
    };
    const doc = packDocFromGamePack(normalizePack(legacy));
    return [key, { ...doc, ...(fieldImage === undefined ? {} : { fieldImage }) } satisfies PackDoc];
  }));
}

const ALLIANCE_REFERENCE = /^[A-Za-z_$][\w$]*(?:(?:\.|::)[A-Za-z_$][\w$]*)*$/;
const ALLIANCE_IMPORTED_NAME = String.raw`[A-Za-z_]\w*(?:[\t ]+as[\t ]+[A-Za-z_]\w*)?`;
const ALLIANCE_IMPORT = new RegExp(String.raw`^(?:import\s+(?:static\s+)?[\w.$]+(?:\.\*)?;|from\s+[\w.]+\s+import\s+(?:[\w, *]+|\(\s*${ALLIANCE_IMPORTED_NAME}(?:\s*,\s*${ALLIANCE_IMPORTED_NAME})*\s*,?\s*\))|import\s+[\w., ]+|#\s*include\s*(?:"[\w./-]+"|<[\w./-]+>))$`);

/**
 * The `isRedAlliance` a workspace file carries. It is shown in the configure call to copy, so
 * a file from elsewhere carries only a plain method name and plain imports. Other code, and a
 * name with an import that can't be carried, is withheld, and the call to copy leaves it out
 * until the project is read or the code is entered again. `read`, the argument last read from
 * the project, is only compared.
 */
export function workspaceIsRedAlliance(code: unknown, imports: unknown, withheld?: unknown, read?: unknown):
  Pick<RobotConfig, "isRedAlliance" | "isRedAllianceImports" | "isRedAllianceWithheld" | "isRedAllianceRead"> {
  const seen = typeof read === "string" ? { isRedAllianceRead: read } : {};
  if (withheld === true) return { isRedAllianceWithheld: true, ...seen };
  if (typeof code !== "string") return seen;
  if (code.length > 256 || !ALLIANCE_REFERENCE.test(code.trim())) return { isRedAllianceWithheld: true, ...seen };
  const lines: unknown = imports ?? [];
  if (!Array.isArray(lines) || lines.length > 64
    || !lines.every((line) => typeof line === "string" && line.length <= 256 && ALLIANCE_IMPORT.test(line))) return { isRedAllianceWithheld: true, ...seen };
  return { isRedAlliance: code.trim(), ...(lines.length ? { isRedAllianceImports: lines } : {}), ...seen };
}

/**
 * The tuning a workspace file carries, each value checked by type. Generated
 * code writes these values, so a game pack must be a bundled one and every
 * other value a number, flag or named choice.
 */
export function workspaceTuning(value: unknown): RobotTuning | undefined {
  if (value === undefined || value === null) return undefined;
  const tuning = record(value, "Workspace robot tuning");
  const number = (entry: unknown, label: string) => entry === undefined ? undefined : finite(entry, `Workspace robot tuning.${label}`);
  const flag = (entry: unknown, label: string) => entry === undefined ? undefined : booleanValue(entry, `Workspace robot tuning.${label}`);
  const list = (entry: unknown, label: string): unknown[] => {
    if (entry === undefined) return [];
    if (!Array.isArray(entry) || entry.length > 64) throw new WorkspaceBoundaryError(`Workspace robot tuning.${label} must be a bounded array`);
    return entry;
  };
  const gains = (entry: unknown, label: string): PidGains => {
    const axis = record(entry, `Workspace robot tuning.${label}`);
    return { p: finite(axis.p, `Workspace robot tuning.${label}.p`), i: finite(axis.i, `Workspace robot tuning.${label}.i`), d: finite(axis.d, `Workspace robot tuning.${label}.d`) };
  };
  const pid = tuning.pid === undefined ? undefined : record(tuning.pid, "Workspace robot tuning.pid");
  const measured = tuning.measured === undefined ? undefined : record(tuning.measured, "Workspace robot tuning.measured");
  const planning = tuning.planning === undefined ? undefined : record(tuning.planning, "Workspace robot tuning.planning");
  const replanning = tuning.replanning === undefined ? undefined : record(tuning.replanning, "Workspace robot tuning.replanning");
  const terrain = tuning.terrain === undefined ? undefined : record(tuning.terrain, "Workspace robot tuning.terrain");
  const preplan = number(planning?.preplanAhead, "planning.preplanAhead");
  if (preplan !== undefined && (!Number.isInteger(preplan) || preplan < 0)) throw new WorkspaceBoundaryError("Workspace robot tuning.planning.preplanAhead must be a whole number");
  const drift = replanning?.drift;
  return compactTuning({
    pid: pid && { translation: gains(pid.translation, "pid.translation"), rotation: gains(pid.rotation, "pid.rotation") },
    toleranceM: number(tuning.toleranceM, "toleranceM"),
    toleranceRad: number(tuning.toleranceRad, "toleranceRad"),
    lagS: number(tuning.lagS, "lagS"),
    measured: measured && {
      maxVelocity: number(measured.maxVelocity, "measured.maxVelocity"),
      maxAcceleration: number(measured.maxAcceleration, "measured.maxAcceleration"),
      maxDeceleration: number(measured.maxDeceleration, "measured.maxDeceleration"),
      maxAngularVelocity: number(measured.maxAngularVelocity, "measured.maxAngularVelocity"),
      maxAngularAcceleration: number(measured.maxAngularAcceleration, "measured.maxAngularAcceleration"),
      acceleration: list(measured.acceleration, "measured.acceleration").map((entry, index) => {
        const point = record(entry, `Workspace robot tuning.measured.acceleration[${index}]`);
        return { speed: finite(point.speed, "Workspace robot tuning curve speed"), acceleration: finite(point.acceleration, "Workspace robot tuning curve acceleration") };
      }),
      turning: list(measured.turning, "measured.turning").map((entry, index) => {
        const point = record(entry, `Workspace robot tuning.measured.turning[${index}]`);
        return { speed: finite(point.speed, "Workspace robot tuning curve speed"), rate: finite(point.rate, "Workspace robot tuning curve rate"),
          acceleration: finite(point.acceleration, "Workspace robot tuning curve acceleration") };
      }),
      lag: number(measured.lag, "measured.lag"),
      steeringLag: number(measured.steeringLag, "measured.steeringLag"),
    },
    planning: planning && { preplanAhead: preplan, inBackground: flag(planning.inBackground, "planning.inBackground"),
      warmWhileDisabled: flag(planning.warmWhileDisabled, "planning.warmWhileDisabled") },
    replanning: replanning && {
      off: flag(replanning.off, "replanning.off"),
      drift: drift === undefined ? undefined : typeof drift === "number" ? finite(drift, "Workspace robot tuning.replanning.drift")
        : enumValue(drift, ["high", "low"] as const, "Workspace robot tuning.replanning.drift"),
      rate: number(replanning.rate, "replanning.rate"),
      blend: number(replanning.blend, "replanning.blend"),
      openingFirst: flag(replanning.openingFirst, "replanning.openingFirst"),
      mode: replanning.mode === undefined ? undefined : enumValue(replanning.mode, ["rejoin", "new"] as const, "Workspace robot tuning.replanning.mode"),
    },
    terrain: terrain && {
      defaultCap: number(terrain.defaultCap, "terrain.defaultCap"),
      caps: list(terrain.caps, "terrain.caps").map((entry, index) => {
        const cap = record(entry, `Workspace robot tuning.terrain.caps[${index}]`);
        return { id: text(cap.id, `Workspace robot tuning.terrain.caps[${index}].id`), mps: finite(cap.mps, `Workspace robot tuning.terrain.caps[${index}].mps`) };
      }),
    },
    gamePack: typeof tuning.gamePack === "string" && BUNDLED_PACKS.some((pack) => pack.id === tuning.gamePack) ? tuning.gamePack : undefined,
  });
}

/** Whether a workspace file holds kept lines. They are code, so a file from elsewhere never brings them into the robot project. */
const holdsKeptCode = (robot: Record<string, unknown>) => robot.keptCodeWithheld === true
  || [robot.keptCode, robot.writtenCode].some((code) => !!code && typeof code === "object" && Object.keys(code).length > 0);

function migrateWorkspaceRobot(value: unknown): RobotConfig {
  assertBoundedPlainData(value, "Workspace robot");
  const migrated = migrateRobot(record(value, "Workspace robot"));
  const robot = record(migrated, "Workspace robot");
  const drivetrainType = enumValue(robot.drivetrainType, ["swerve", "mecanum", "differential"] as const, "Workspace robot drivetrainType");
  if (!Array.isArray(robot.modules) || robot.modules.length === 0 || robot.modules.length > 64) throw new WorkspaceBoundaryError("Workspace robot modules are invalid");
  const drivetrain = record(robot.drivetrain, "Workspace robot drivetrain");
  const normalizedDrivetrain = {
    length: text(drivetrain.length, "Workspace robot drivetrain.length"),
    width: text(drivetrain.width, "Workspace robot drivetrain.width"),
  };
  const differential = record(robot.differential, "Workspace robot differential");
  const side = (value: unknown, label: string) => {
    const candidate = record(value, label);
    const count = finite(candidate.count, `${label}.count`);
    if (!Number.isSafeInteger(count) || count < 1 || count > 2) {
      throw new WorkspaceBoundaryError(`${label}.count must be an integer from 1 to 2`);
    }
    return {
      motor: text(candidate.motor, `${label}.motor`),
      count,
      gearing: text(candidate.gearing, `${label}.gearing`),
      wheel: text(candidate.wheel, `${label}.wheel`),
    };
  };
  const normalizedDifferential = {
    left: side(differential.left, "Workspace robot differential.left"),
    right: side(differential.right, "Workspace robot differential.right"),
  };
  const bumper = record(robot.bumper, "Workspace robot bumper");
  const cornerStyles = ["square", "chamfer", "round"] as const;
  const corners = record(bumper.corners, "Workspace robot bumper.corners");
  const normalizedBumper = {
    front: text(bumper.front, "Workspace robot bumper.front"),
    back: text(bumper.back, "Workspace robot bumper.back"),
    left: text(bumper.left, "Workspace robot bumper.left"),
    right: text(bumper.right, "Workspace robot bumper.right"),
    style: enumValue(bumper.style, cornerStyles, "Workspace robot bumper.style"),
    radius: text(bumper.radius, "Workspace robot bumper.radius"),
    chamfer: text(bumper.chamfer, "Workspace robot bumper.chamfer"),
    perCorner: booleanValue(bumper.perCorner, "Workspace robot bumper.perCorner"),
    corners: {
      fl: enumValue(corners.fl, cornerStyles, "Workspace robot bumper.corners.fl"),
      fr: enumValue(corners.fr, cornerStyles, "Workspace robot bumper.corners.fr"),
      bl: enumValue(corners.bl, cornerStyles, "Workspace robot bumper.corners.bl"),
      br: enumValue(corners.br, cornerStyles, "Workspace robot bumper.corners.br"),
    },
  };
  const modules = robot.modules.map((module, index) => {
    const item = record(module, `Workspace robot modules[${index}]`);
    return {
      id: text(item.id, `Workspace robot modules[${index}].id`),
      x: text(item.x, `Workspace robot modules[${index}].x`),
      y: text(item.y, `Workspace robot modules[${index}].y`),
      motor: text(item.motor, `Workspace robot modules[${index}].motor`),
      gearing: text(item.gearing, `Workspace robot modules[${index}].gearing`),
      wheel: text(item.wheel, `Workspace robot modules[${index}].wheel`),
    };
  });
  const extension = (value: unknown, label: string) => {
    const candidate = record(value, label);
    return {
      frontM: finite(candidate.frontM, `${label}.frontM`),
      backM: finite(candidate.backM, `${label}.backM`),
      leftM: finite(candidate.leftM, `${label}.leftM`),
      rightM: finite(candidate.rightM, `${label}.rightM`),
    };
  };
  if (!Array.isArray(robot.extensions) || robot.extensions.length > 1024) {
    throw new WorkspaceBoundaryError("Workspace robot extensions must be a bounded array");
  }
  const extensions = robot.extensions.map((item, index) => {
    const candidate = record(item, `Workspace robot extensions[${index}]`);
    return {
      id: text(candidate.id, `Workspace robot extensions[${index}].id`),
      name: text(candidate.name, `Workspace robot extensions[${index}].name`),
      extension: extension(candidate.extension, `Workspace robot extensions[${index}].extension`),
    };
  });
  if (!Array.isArray(robot.commands) || robot.commands.length > 1024) {
    throw new WorkspaceBoundaryError("Workspace robot commands must be a bounded array");
  }
  const commands = robot.commands.map((item, index) => {
    const candidate = record(item, `Workspace robot commands[${index}]`);
    const effect = record(candidate.effect, `Workspace robot commands[${index}].effect`);
    const kind = enumValue(effect.kind, ["none", "set", "clear", "transient"] as const, `Workspace robot commands[${index}].effect.kind`);
    let normalizedEffect: CommandEffect = { kind };
    if (kind === "set" || kind === "transient") {
      const target = record(effect.target, `Workspace robot commands[${index}].effect.target`);
      if (typeof target.ref === "string") {
        normalizedEffect = { kind, target: { ref: text(target.ref, `Workspace robot commands[${index}].effect.target.ref`) } };
      } else {
        normalizedEffect = { kind, target: { inline: extension(target.inline, `Workspace robot commands[${index}].effect.target.inline`) } };
      }
    }
    const refs = record(candidate.codeRefs, `Workspace robot commands[${index}].codeRefs`);
    return {
      id: text(candidate.id, `Workspace robot commands[${index}].id`),
      ...(typeof candidate.name === "string" ? { name: text(candidate.name, `Workspace robot commands[${index}].name`) } : {}),
      label: text(candidate.label, `Workspace robot commands[${index}].label`),
      effect: normalizedEffect,
      codeRefs: {
        java: text(refs.java, `Workspace robot commands[${index}].codeRefs.java`),
        python: text(refs.python, `Workspace robot commands[${index}].codeRefs.python`),
        cpp: text(refs.cpp, `Workspace robot commands[${index}].codeRefs.cpp`),
      },
      driveOwnership: enumValue(candidate.driveOwnership, ["none", "drivetrain", "unknown"] as const, `Workspace robot commands[${index}].driveOwnership`),
    };
  });
  let swervePreset: RobotConfig["swervePreset"] = null;
  if (robot.swervePreset !== null && robot.swervePreset !== undefined) {
    const preset = record(robot.swervePreset, "Workspace robot swervePreset");
    swervePreset = normalizeSwervePreset({
      label: text(preset.label, "Workspace robot swervePreset.label"),
      ratio: preset.ratio === null ? null : text(preset.ratio, "Workspace robot swervePreset.ratio"),
    });
  }
  const tuning = workspaceTuning(robot.tuning);
  return {
    drivetrainType,
    strafeEfficiency: text(robot.strafeEfficiency, "Workspace robot strafeEfficiency"),
    mecanumMargin: text(robot.mecanumMargin ?? "0", "Workspace robot mecanumMargin"),
    mecanumWheelOffsets: booleanValue(robot.mecanumWheelOffsets, "Workspace robot mecanumWheelOffsets"),
    trackWidth: text(robot.trackWidth, "Workspace robot trackWidth"),
    differential: normalizedDifferential,
    drivetrain: normalizedDrivetrain,
    swervePreset,
    extensions,
    commands: commands as NonNullable<RobotConfig["commands"]>,
    modules,
    bumper: normalizedBumper,
    mass: text(robot.mass, "Workspace robot mass"),
    maxV: text(robot.maxV, "Workspace robot maxV"),
    ...(robot.driveSpeedAt12V === undefined ? {} : { driveSpeedAt12V: text(robot.driveSpeedAt12V, "Workspace robot driveSpeedAt12V") }),
    ...Object.fromEntries(["maxAngularVelocityRadS", "maxAngularAccelerationRadS2", "momentOfInertiaKgM2", "obstacleMarginM"]
      .filter((key) => robot[key] !== undefined).map((key) => [key, finite(robot[key], `Workspace robot ${key}`)])),
    ...workspaceIsRedAlliance(robot.isRedAlliance, robot.isRedAllianceImports, robot.isRedAllianceWithheld, robot.isRedAllianceRead),
    ...(robot.autoAngularLimits === undefined ? {} : { autoAngularLimits: {
      velocity: booleanValue(record(robot.autoAngularLimits, "Workspace robot autoAngularLimits").velocity, "Workspace robot autoAngularLimits.velocity"),
      acceleration: booleanValue(record(robot.autoAngularLimits, "Workspace robot autoAngularLimits").acceleration, "Workspace robot autoAngularLimits.acceleration"),
    } }),
    // migrateRobot read the tread as a known tread id or null, and kept only constant bindings whose
    // expression is a plain constant reference that still matches its field.
    ...(robot.wheelTread === undefined ? {} : { wheelTread: robot.wheelTread as RobotConfig["wheelTread"] }),
    ...(robot.autoCof === undefined ? {} : { autoCof: booleanValue(robot.autoCof, "Workspace robot autoCof") }),
    ...(robot.constantBindings === undefined ? {} : { constantBindings: robot.constantBindings as RobotConfig["constantBindings"] }),
    cof: text(robot.cof, "Workspace robot cof"),
    slip: text(robot.slip, "Workspace robot slip"),
    ...(robot.supplyCurrentLimit === undefined ? {} : { supplyCurrentLimit: text(robot.supplyCurrentLimit, "Workspace robot supplyCurrentLimit") }),
    ...(robot.wheelPlaces === undefined ? {} : { wheelPlaces: finite(robot.wheelPlaces, "Workspace robot wheelPlaces") }),
    ...(tuning ? { tuning } : {}),
    ...(holdsKeptCode(robot) ? { keptCodeWithheld: true } : {}),
  };
}

function migratePoseRecords(value: unknown): Record<string, NamedPose> {
  assertBoundedPlainData(value, "Workspace poses");
  const collection = record(value, "Workspace poses");
  const out: Record<string, NamedPose> = {};
  for (const [key, entry] of Object.entries(collection)) {
    const label = `Workspace poses.${key}`;
    const pose = record(entry, label);
    // entries written before landmarks existed carry no kind and are waypoints.
    const kind = pose.kind === undefined ? "waypoint" : enumValue(pose.kind, ["waypoint", "landmark"] as const, `${label}.kind`);
    out[key] = migrateNamedPose({
      id: text(pose.id ?? key, `${label}.id`),
      name: text(pose.name, `${label}.name`),
      kind,
      x: finite(pose.x, `${label}.x`), y: finite(pose.y, `${label}.y`),
      ...(kind === "landmark" ? {} : { headingRad: finite(pose.headingRad ?? 0, `${label}.headingRad`) }),
      createdAt: finite(pose.createdAt ?? 0, `${label}.createdAt`),
      updatedAt: finite(pose.updatedAt ?? 0, `${label}.updatedAt`),
    });
  }
  return out;
}

/** a workspace's sections as they load; what they take out of closest spot is listed only when every section loads. */
function migrateWorkspaceSections(raw: Record<string, unknown>, fallbackRobot: RobotConfig): WorkspaceBundle {
  return collectClosestRemovals(() => quantizeDocument(migrateSections(raw, fallbackRobot)));
}

function migrateSections(raw: Record<string, unknown>, fallbackRobot: RobotConfig): WorkspaceBundle {
  if (raw.version !== 1 && raw.version !== 2) {
    throw new WorkspaceBoundaryError(`Unsupported workspace version '${String(raw.version)}'; expected version 1 or 2`);
  }
  if (raw.version === 2 && raw.bindings === undefined) throw new WorkspaceBoundaryError("Version 2 requires workspace bindings");
  // `fsms` and `fsmMigrationIssues` hold definitions the editor does not load; they are not read.
  const robot = migrateWorkspaceRobot(raw.robot === undefined ? physicalRobot(fallbackRobot) : raw.robot);
  const bindings = migrateWorkspaceBindings(raw.bindings, robot);
  const poses = migratePoseRecords(raw.poses === undefined ? {} : raw.poses);
  const paths = detachLandmarkLinks(migratePathRecords(raw.paths === undefined ? {} : raw.paths), poses);
  const autos = migrateAutoRecords(raw.autos === undefined ? {} : raw.autos);
  const folders = migrateFolders(raw.folders, { paths: Object.values(paths), autos: Object.values(autos) });
  const packs = migratePackRecords(raw.packs === undefined ? {} : raw.packs);
  const activePackId = raw.activePackId == null ? raw.activePackId : text(raw.activePackId, "Active game pack");
  if (activePackId != null && !Object.hasOwn(packs, activePackId)) {
    throw new WorkspaceBoundaryError("The active game pack is missing. Export the workspace again with that pack included");
  }
  return {
    format: "tempo-workspace",
    version: 2,
    exportedAt: typeof raw.exportedAt === "number" && Number.isFinite(raw.exportedAt) ? raw.exportedAt : 0,
    paths,
    autos,
    robot: physicalRobot(robot),
    pathLimits: migrateWorkspacePathLimits(raw.pathLimits, robot),
    bindings: bindings.bindings,
    packs,
    ...(activePackId === undefined ? {} : { activePackId }),
    folders,
    poses,
    ...(raw.codeTracking === undefined ? {} : { codeTracking: validTracking(raw.codeTracking) }),
  };
}

/** parse + validate a workspace file. Absent sections default to empty (robot to current). */
export function parseWorkspace(json: string): ParseResult {
  let raw: unknown;
  try {
    raw = JSON.parse(json);
  } catch {
    return { ok: false, error: "That file isn't valid JSON." };
  }
  if (!raw || typeof raw !== "object" || Array.isArray(raw)) {
    return { ok: false, error: "That file is empty or malformed." };
  }
  const b = raw as Record<string, unknown>;
  if (b.format !== "tempo-workspace") {
    return { ok: false, error: "That isn't a Tempo workspace file." };
  }
  try {
    const bundle = migrateWorkspaceSections(b, useRobotStore.getState().config);
    return { ok: true, bundle };
  } catch (error) {
    const detail = error instanceof Error ? error.message : "definition data is malformed";
    return { ok: false, error: `The workspace data was rejected: ${detail}.` };
  }
}

export interface ApplyCounts {
  paths: number;
  autos: number;
  packs: number;
  poses: number;
}

export const WORKSPACE_JOURNAL_KEY = "tempo.workspace-import.v1";
export const WORKSPACE_JOURNAL_FILE = "tempo-workspace-import-v1.json";

interface WorkspaceJournal {
  version: 1;
  bundle: WorkspaceBundle;
  activePackId: string | null;
}

/** run one step of an import on the record in `file`; a failure names that record. */
async function onRecord<T>(key: string, file: string, step: () => Promise<T>): Promise<T> {
  try { return await step(); } catch (error) {
    throw error instanceof RecordAccessError ? error : new RecordAccessError(key, file, error);
  }
}

async function writeWorkspaceSections(journal: WorkspaceJournal): Promise<void> {
  const { bundle, activePackId } = journal;
  const settings = await onRecord("tempo.settings.v2", "tempo-settings-v2.json", async () => {
    const saved = await loadPersistedChecked("tempo.settings.v2", "tempo-settings-v2.json");
    return saved == null ? {} : record(saved, "Stored settings");
  });
  const entries: [string, string, unknown][] = [
    [BINDINGS_STORAGE_KEY, BINDINGS_STORAGE_FILE, bundle.bindings],
    ["tempo.paths.v2", "tempo-paths-v2.json", bundle.paths],
    ["tempo.autos.v2", "tempo-autos-v2.json", storedAutos(bundle.autos)],
    ["tempo.folders.v1", "tempo-folders-v1.json", bundle.folders ?? migrateFolders(undefined)],
    [ROBOT_KEY, ROBOT_FILE, bundle.robot],
    ["tempo.packs.v3", "tempo-packs-v3.json", bundle.packs],
    ["tempo.packs.active.v1", "tempo-pack-active-v1.json", activePackId],
    ["tempo.poses.v1", "tempo-poses-v1.json", bundle.poses ?? {}],
    ["tempo.settings.v2", "tempo-settings-v2.json", { ...settings, ...bundle.pathLimits }],
    ...bundle.codeTracking ? [[WORKSPACE_TRACKING_KEY, WORKSPACE_TRACKING_FILE, bundle.codeTracking] as [string, string, unknown]] : [],
    [BINDINGS_JOURNAL_KEY, BINDINGS_JOURNAL_FILE, null],
  ];
  for (const [key, file, value] of entries) await onRecord(key, file, () => persistChecked(key, file, value));
}

function persistWorkspaceJournal(journal: WorkspaceJournal): Promise<void> {
  beginBindingsReplacement();
  const writeJournal = (value: WorkspaceJournal | null) => onRecord(WORKSPACE_JOURNAL_KEY, WORKSPACE_JOURNAL_FILE,
    () => persistChecked(WORKSPACE_JOURNAL_KEY, WORKSPACE_JOURNAL_FILE, value));
  return enqueueBindingsPersistence(async () => {
    await writeJournal(journal);
    await writeWorkspaceSections(journal);
    await writeJournal(null);
    useBindingsStore.setState({ recoveryRequired: false });
  }).catch(error => {
    useBindingsStore.setState({ recoveryRequired: true, migrationError: error instanceof Error ? error.message : String(error) });
    throw error;
  }).finally(endBindingsReplacement);
}

/** the import a journal holds, read and validated; null when no import is unfinished. */
async function unfinishedImport(): Promise<WorkspaceJournal | null> {
  const raw = await loadPersistedChecked(WORKSPACE_JOURNAL_KEY, WORKSPACE_JOURNAL_FILE);
  if (raw === undefined || raw === null) return null;
  const journal = record(raw, "Workspace import journal");
  if (journal.version !== 1) throw new WorkspaceBoundaryError("Unsupported workspace import journal version");
  const rawBundle = record(journal.bundle, "Workspace import journal bundle");
  if (rawBundle.format !== "tempo-workspace" || rawBundle.version !== 2) throw new WorkspaceBoundaryError("Invalid workspace import journal bundle");
  const bundle = migrateWorkspaceSections(rawBundle, useRobotStore.getState().config);
  // startup recovery precedes settings hydration; legacy journals retain persisted defaults.
  if (rawBundle.pathLimits === undefined) delete bundle.pathLimits;
  const activePackId = journal.activePackId === null ? null : text(journal.activePackId, "Journal active pack");
  if (activePackId !== null && !Object.hasOwn(bundle.packs, activePackId)) throw new WorkspaceBoundaryError("Journal active pack does not exist");
  if (bundle.activePackId !== undefined && bundle.activePackId !== activePackId) {
    throw new WorkspaceBoundaryError("The journal and workspace name different active game packs");
  }
  return { version: 1, bundle, activePackId };
}

/**
 * complete interrupted imports before any store hydrates from individual files. A journal that
 * cannot be read as an import rejects with a StoredRecordError naming it, so it can be set aside.
 * A journal that reads but cannot be written into the workspace files rejects with a
 * RecordAccessError naming the file that stopped it. Some sections then hold the import and
 * others do not, and only the journal can finish it, so the journal is kept for another try.
 */
export async function recoverWorkspaceImport(): Promise<void> {
  const failed = (error: unknown) => useBindingsStore.setState({ recoveryRequired: true, migrationError: error instanceof Error ? error.message : String(error) });
  let journal: WorkspaceJournal | null;
  try { journal = await unfinishedImport(); } catch (error) {
    failed(error);
    throw new StoredRecordError(WORKSPACE_JOURNAL_KEY, WORKSPACE_JOURNAL_FILE, error);
  }
  if (!journal) return;
  try { await persistWorkspaceJournal(journal); } catch (error) {
    failed(error);
    throw error instanceof RecordAccessError ? error : new RecordAccessError(WORKSPACE_JOURNAL_KEY, WORKSPACE_JOURNAL_FILE, error);
  }
}

/** replace the current workspace with the bundle's contents. */
export async function applyWorkspace(b: WorkspaceBundle): Promise<ApplyCounts> {
  // build every migrated section before publishing the first store. Direct typed callers are
  // treated as untrusted just like parsed JSON, so a late-section failure is failure-atomic.
  const migrated = migrateWorkspaceSections(b as unknown as Record<string, unknown>, useRobotStore.getState().config);
  const choice = migrated.activePackId === undefined ? usePackStore.getState().activePackId : migrated.activePackId;
  const activePackId = choice !== null && Object.hasOwn(migrated.packs, choice) ? choice : null;
  if (!practiceRealm()) await persistWorkspaceJournal({ version: 1, bundle: migrated, activePackId });
  useBindingsStore.getState().replaceAll(migrated.bindings!);
  useProjectStore.setState({ paths: migrated.paths, autos: migrated.autos, folders: migrated.folders ?? migrateFolders(undefined),
    saving: {}, externalPathVersions: {} });
  useRobotStore.setState({ config: migrated.robot });
  useSettingsStore.setState(migrated.pathLimits!);
  usePackStore.setState({ packs: migrated.packs, activePackId });
  usePoseStore.setState({ poses: migrated.poses ?? {} });
  // a workspace without tracking leaves this one's: it still describes the files Tempo wrote.
  if (migrated.codeTracking) replaceWorkspaceTracking(migrated.codeTracking);
  // last, so an editor that reloads on it finds every store holding the new workspace.
  useProjectStore.setState((state) => ({ generation: state.generation + 1 }));
  return {
    paths: Object.keys(migrated.paths).length,
    autos: Object.keys(migrated.autos).length,
    packs: Object.keys(migrated.packs).length,
    poses: Object.keys(migrated.poses ?? {}).length,
  };
}
