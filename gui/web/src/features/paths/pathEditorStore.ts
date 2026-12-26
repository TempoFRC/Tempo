import { canonicalRotation } from "./angleStorage";
import { createQuantizedStore } from "../../units/quantizedStore";
import { migratePath, useProjectStore, type PathProject, type PathAvoidance } from "../../workspace/projectStore";
import { useRobotStore } from "../robot/robotStore";
import { projectWpilibRelease } from "../robot/deriveConstraints";
import { useBindingsStore } from "../bindings/bindingsStore";
import { drivetrainPlanStamp } from "../robot/mecanum";
import { destinationPoses, usePoseStore, type PoseValues } from "../poses/poseStore";
import { usePackStore, selectActivePack } from "../packs/packStore";
import { planStampOf } from "../../planner/planStamp";
import { previewFootprint } from "../../planner/routedPreviewCache";
import type { PlanResult } from "../../planner/types";
import { chordFractions } from "./heading";
import type { SpeedLevel } from "./speedLevels";
import type { SnapGuide } from "../../canvas/input/snap";
import { storedPathLimits } from "./pathLimits";
import { useSettingsStore } from "../settings/settingsStore";
import { mirrorPath, mirrorWaypoints } from "./mirrorPath";
import { insertShare, rotTargetsAfterDelete, rotTargetsAfterInsert, type LockMarkerKind } from "./rotationLocks";
import { zonesAfterEdit, type LegEdit } from "./zoneEdits";
import { quantizeDocument } from "../../units/documentPrecision";

/** what the pointer is over, in the canvas or in the panel. Both panes write
 *  this and both read it, which is what makes them feel like one object. */
export type HoverTarget =
  | { kind: "wp"; index: number }
  | { kind: "rot"; id: string }
  | { kind: "zone"; id: string }
  | { kind: "marker"; index: number; eventId: string }
  | { kind: "crossing"; waypointId: string; index: number }
  | null;

/** A command on the path (an event marker), addressed by the leg it rides on. */
export type SelectedHook = { index: number; eventId: string } | null;

/**
 * a path item the panel edits that has no selection of its own in the store:
 * the game pack's region defaults, an avoid zone, a waypoint's keep-in, one of
 * its terrain crossings, or its extension. Waypoint-bound items name the
 * waypoint by id so the selection follows a reorder.
 */
export type PathItemRef =
  | { kind: "packDefaults" }
  | { kind: "avoid"; index: number }
  | { kind: "keepIn"; waypointId: string }
  | { kind: "crossing"; waypointId: string; index: number }
  | { kind: "extension"; waypointId: string };

/** what the panel edits besides the path and a waypoint: one item on the path. */
export type PathItem =
  | PathItemRef
  | { kind: "rot"; id: string }
  | { kind: "zone"; id: string }
  | { kind: "command"; index: number; eventId: string };

/** the selected path item, whichever of the store's selections holds it. */
export function selectPathItem(s: { selectedRot: string | null; selectedZone: string | null; selectedHook: SelectedHook; selectedItem: PathItemRef | null }): PathItem | null {
  if (s.selectedItem) return s.selectedItem;
  if (s.selectedRot != null) return { kind: "rot", id: s.selectedRot };
  if (s.selectedZone != null) return { kind: "zone", id: s.selectedZone };
  if (s.selectedHook != null) return { kind: "command", index: s.selectedHook.index, eventId: s.selectedHook.eventId };
  return null;
}

/** the field tool: Select edits what is there; each other tool places one item of its kind at a click. */
export type PathTool = "select" | "waypoint" | "avoid" | "keepIn" | "speed" | "crossing" | "aim" | "rotation" | "lock" | "extension";

/** true between beginGesture and endGesture. A view that costs more than a
 *  frame can hold its last answer until the drag ends. */
export function selectDragging(s: { _gesture: boolean }): boolean {
  return s._gesture;
}

/** anchor plus extras, deduped: the set every selection-wide action operates on. */
export function selectionIndices(s: { selected: number | null; multi: number[] }): number[] {
  const out = s.selected == null ? [] : [s.selected];
  for (const i of s.multi) if (!out.includes(i)) out.push(i);
  return out;
}

/** same target? Used to skip no-op hover writes on every pointermove. */
export function sameHover(a: HoverTarget, b: HoverTarget): boolean {
  if (a === null || b === null) return a === b;
  if (a.kind !== b.kind) return false;
  if (a.kind === "wp") return a.index === (b as { index: number }).index;
  if (a.kind === "marker") return a.eventId === (b as { eventId: string }).eventId;
  if (a.kind === "crossing") return a.waypointId === (b as { waypointId: string }).waypointId && a.index === (b as { index: number }).index;
  return (a as { id: string }).id === (b as { id: string }).id;
}

// A waypoint's rotation intent for its incoming segment:
//   "any":       the planner picks the heading fastest for the whole route (default);
//                code form `.to(x, y)`
//   { fixedRad }: reach a fixed angle at the segment end (radians)
//   { facePoint }: face a field point (x, y); aims continuously along the leg
export type Heading = "any" | { fixedRad: number } | { facePoint: { x: number; y: number } };
export interface EventMarker { id: string; name: string; phase: "before" | "during" | "after" | "at"; fraction?: number; from?: number; to?: number; onEnd?: string;
  condition?: { kind: "remaining" | "matchTime" | "passed" | "entered" | "exited" | "inside" | "when"; value?: number; name?: string };
}
/** `timeoutSec` null: no deadline, so only a stall fires the fallback. */
export interface FailCase { timeoutSec: number | null; command: string; }
export interface ArriveWith { command: string; fraction?: number; }
export interface Tolerance { transM: number; rotRad: number; }
export interface RobotExtensionSpec { frontM: number; backM: number; leftM: number; rightM: number; }
export type RobotExtensionMode = "auto" | "none" | "custom";
export interface CrossingTarget {
  xM: number;
  yM: number;
  /** required robot heading in radians; absent preserves the entry heading. */
  headingRad?: number;
  /** A saved pose link; position follows while the link remains set. */
  poseId?: string | null;
  /** true follows pose rotation; false overrides it. Absent keeps stored heading intent. */
  usePoseHeading?: boolean;
}
export interface TerrainCrossing {
  terrainId: string;
  /** native compatibility amount: twice the automatic crossing depth in meters; zero for targets. */
  allowanceM: number;
  target?: CrossingTarget;
}
export interface Waypoint {
  id?: string;
  x: number; y: number;
  heading: Heading;
  curve?: "smooth" | "straight";
  /** Hold heading where this leg lacks clearance for the rotating footprint. */
  /** legacy control selection retained for explicit conversion to standard control. */
  follow?: string;
  /** legacy controller tuning retained until conversion. */
  followArg?: number | null;
  /** arrival at this waypoint. Unset carries speed into the following leg. */
  junction?: { type: "smooth"; fraction?: number } | { type: "stop" } | { type: "wait"; seconds: number } | null;
  /** A named speed preset. When set, it supplies the constraints (maxVel is ignored). */
  preset?: SpeedLevel | null;
  /** use the preceding leg's motion limits; absent preserves per-leg path defaults. */
  inheritLimits?: boolean;
  maxVel?: number | null;
  maxAccel?: number | null;
  maxCentripetal?: number | null;
  maxAngVel?: number | null;
  maxAngAccel?: number | null;
  /** per-segment end velocity (m/s): the speed the robot still carries reaching this waypoint.
   *  matches the API's per-segment TrajectoryConstraints.endVelocityMps. Default (unset) = stop. */
  endVel?: number | null;
  /** per-segment keep-in: constrain this segment inside a pack zone, within a distance of one, or a custom region. */
  keepIn?:
    | { kind: "zone"; id: string }
    | { kind: "near"; id: string; distM: number }
    | { kind: "rect"; minX: number; minY: number; maxX: number; maxY: number }
    | { kind: "circle"; cx: number; cy: number; r: number }
    | null;
  events?: EventMarker[];
  failCase?: FailCase | null;
  /** the team command that performs the arrival here: from `fraction` (0-1) of the way, or at
   *  the waypoint when unset. Its end counts as arriving. */
  arriveWith?: ArriveWith | null;
  /** a code name for the condition this leg ends early on, when the condition is not in Sensors. */
  until?: string | null;
  /** the id of the Sensors entry this leg ends early on. It takes the place of `until`. */
  untilSensor?: string | null;
  timeout?: number | null;
  tolerance?: Tolerance | null;
  /** ordered terrain crossings attached after this segment's `.to(...)`.
   *  each entry permits this segment to drive through the named terrain. */
  crossings?: TerrainCrossing[];
  /** directional robot extension active while driving the segment ending at this waypoint. */
  extension?: RobotExtensionSpec | null;
  extensionMode?: RobotExtensionMode;
  /** shared position link. Moving a linked waypoint updates all of its references. */
  poseId?: string | null;
  /** the direction the path passes through this waypoint, in the path's own field frame,
   *  and how far that direction carries on each side. Shapes the curve only; x and y stay.
   *  Never set on the start waypoint. */
  bias?: Bias;
}

/** `Bias.toward(dirRad, reachM)`: a direction in radians and a positive reach in meters. */
export interface Bias { dirRad: number; reachM: number; }

/** the waypoint moved onto its pose. The heading follows only where it is a
 *  fixed angle; a Hold or Face heading is the leg's own choice. */
export function followPose(w: Waypoint, pose: { x: number; y: number; headingRad: number }): Waypoint {
  const fixed = typeof w.heading === "object" && w.heading !== null && "fixedRad" in w.heading;
  return { ...w, x: pose.x, y: pose.y, heading: fixed ? { fixedRad: pose.headingRad } : w.heading };
}

export function poseReferenceCount(w: Waypoint, poseId: string): number {
  return Number(w.poseId === poseId) + (w.crossings ?? []).filter((c) => c.target?.poseId === poseId).length;
}

/** updates linked positions and the crossings that inherit pose rotation. */
export function followLinkedPose(w: Waypoint, pose: { id: string; x: number; y: number; headingRad: number }): Waypoint {
  const next = w.poseId === pose.id ? followPose(w, pose) : w;
  if (!next.crossings?.some((c) => c.target?.poseId === pose.id)) return next;
  return { ...next, crossings: next.crossings.map((c) => c.target?.poseId === pose.id
    ? { ...c, target: { ...c.target, xM: pose.x, yM: pose.y,
      ...(c.target.usePoseHeading === true ? { headingRad: pose.headingRad } : {}),
    } } : c) };
}

/** deleted pose links retain their last coordinates and crossing requirements. */
export function detachPose(w: Waypoint, poseId: string): Waypoint {
  const next = w.poseId === poseId ? { ...w, poseId: null } : w;
  if (!next.crossings?.some((c) => c.target?.poseId === poseId)) return next;
  return { ...next, crossings: next.crossings.map((c) => {
    if (c.target?.poseId !== poseId) return c;
    const { usePoseHeading: _inherit, ...target } = c.target;
    return { ...c, target: { ...target, poseId: null } };
  }) };
}

/** A PathPlanner-style constraint zone: a region of the path (by waypoint-chord
 *  fraction, the same t as RotTarget) with overridden kinematic limits. Lowers to
 *  per-segment TrajectoryConstraints in codegen (Tempo has no zone API). */
export interface ConstraintZone {
  id: string;
  name: string;
  startT: number; endT: number;
  maxVel?: number | null;
  maxAccel?: number | null;
  maxAngVel?: number | null;
  maxAngAccel?: number | null;
}
/** what every rotation marker on a leg shares. */
interface RotMarkerBase {
  id: string;
  /** index of the waypoint this marker's leg ends at (>= 1); the leg is wp[segment-1] -> wp[segment]. */
  segment: number;
  /** fraction of the leg's path distance, 0..1 (0 = leg start, 1 = leg end). */
  at: number;
  /** Optional cap on rotation speed in rad/s. */
  turnRateRadPerSec?: number | null;
}

/** `.rotationTarget(at, heading[, turnRate])`: a heading the robot turns to by `at`. */
export interface RotationTargetMarker extends RotMarkerBase {
  kind: "angle";
  rad: number;
}

/**
 * `.aimTarget(...)`: the robot faces a field point from `at` until `until`,
 * then the leg's planned heading resumes. `until` is 1 for an aim held to the
 * leg's end. With `poseId` the point follows a saved pose or landmark.
 */
export interface AimMarker extends RotMarkerBase {
  kind: "aim";
  /** window end, a fraction of the leg's path distance in (at, 1]. */
  until: number;
  aimX: number;
  aimY: number;
  poseId?: string | null;
}

/**
 * a Rotation Lock ("lock") or Key ("key"): the heading holds from a Lock until
 * a Key releases it. This model passes them through unchanged; their own
 * editor and code live with the Lock and Key feature.
 */
export interface LockKeyMarker extends RotMarkerBase {
  kind: "lock" | "key";
}

/**
 * a marker placed along one leg that decides where the robot faces,
 * discriminated by `kind`. Code that handles only some kinds tests for them
 * by name and passes every other marker through unchanged, a kind saved by a
 * newer editor included.
 */
export type RotTarget = RotationTargetMarker | AimMarker | LockKeyMarker;
export type RotTargetKind = RotTarget["kind"];
/** the kinds this editor turns into a heading: a rotation target or an aim. */
export type HeadingMarker = RotationTargetMarker | AimMarker;

/** whether `r` is a rotation target or an aim, the markers that set a heading. */
export function isHeadingMarker(r: RotTarget): r is HeadingMarker {
  return r.kind === "angle" || r.kind === "aim";
}

/** fields an edit may change on a marker of either kind; fields of the other kind are ignored. A
 *  Lock or Key may also switch between the two, which no heading marker takes from a patch. */
export type RotTargetPatch = Partial<Omit<RotationTargetMarker, "id" | "kind">> & Partial<Omit<AimMarker, "id" | "kind">>
  & { kind?: LockKeyMarker["kind"] };

/** the shortest window an aim keeps, as a fraction of its leg. */
export const MIN_AIM_WINDOW = 0.01;

/**
 * `target` with `patch` applied, keeping only its own kind's fields and an
 * aim's window open. A marker of any other kind takes the patch as given.
 */
export function patchRotTarget(target: RotTarget, patch: RotTargetPatch): RotTarget {
  if (target.kind === "lock" || target.kind === "key") {
    return { id: target.id, kind: patch.kind ?? target.kind, segment: patch.segment ?? target.segment,
      at: clamp01(patch.at ?? target.at) };
  }
  if (!isHeadingMarker(target)) return { ...target, ...patch } as RotTarget;
  const at = clamp01(patch.at ?? target.at);
  const base = {
    id: target.id, segment: patch.segment ?? target.segment, at,
    ...("turnRateRadPerSec" in patch ? { turnRateRadPerSec: patch.turnRateRadPerSec }
      : target.turnRateRadPerSec !== undefined ? { turnRateRadPerSec: target.turnRateRadPerSec } : {}),
  };
  if (base.turnRateRadPerSec === undefined) delete (base as { turnRateRadPerSec?: unknown }).turnRateRadPerSec;
  if (target.kind === "angle") return { ...base, kind: "angle", rad: patch.rad ?? target.rad };
  const poseId = "poseId" in patch ? patch.poseId : target.poseId;
  return {
    ...base, kind: "aim", until: aimWindowEnd(at, patch.until ?? target.until),
    aimX: patch.aimX ?? target.aimX, aimY: patch.aimY ?? target.aimY,
    ...(poseId !== undefined ? { poseId } : {}),
  };
}

/** an aim's window end for a start of `at`: inside (at, 1], or 1 when the start is the leg's end. */
export function aimWindowEnd(at: number, until: unknown): number {
  const end = typeof until === "number" && Number.isFinite(until) ? Math.min(1, until) : 1;
  return end > at ? end : at >= 1 ? 1 : Math.min(1, at + MIN_AIM_WINDOW);
}

/**
 * `target` turned into a marker of `kind`, at the same place on its leg. An aim
 * made from a rotation target looks at the point 2 m along that heading from
 * the leg's end; a rotation target made from an aim takes the heading from
 * the leg's end toward the point.
 */
export function convertRotTarget(target: RotTarget, kind: HeadingMarker["kind"], end: { x: number; y: number }): RotTarget {
  if (target.kind === kind || !isHeadingMarker(target)) return target;
  const base = { id: target.id, segment: target.segment, at: target.at,
    ...(target.turnRateRadPerSec !== undefined ? { turnRateRadPerSec: target.turnRateRadPerSec } : {}) };
  if (target.kind === "angle") {
    return { ...base, kind: "aim", until: 1, aimX: end.x + 2 * Math.cos(target.rad), aimY: end.y + 2 * Math.sin(target.rad) };
  }
  const dx = target.aimX - end.x, dy = target.aimY - end.y;
  return { ...base, kind: "angle", rad: dx === 0 && dy === 0 ? 0 : Math.atan2(dy, dx) };
}

/** whether `r` is already in the current marker shape, so loading it changes nothing. */
export function isCurrentRotTarget(r: unknown): boolean {
  const o = r as Record<string, unknown>;
  if (o.kind === "lock" || o.kind === "key") {
    return typeof o.segment === "number" && typeof o.at === "number"
      && Object.keys(o).every((field) => ["id", "segment", "at", "kind"].includes(field));
  }
  if (typeof o.kind === "string" && !["angle", "facing", "aim"].includes(o.kind)) return true;
  if (typeof o.segment !== "number" || typeof o.at !== "number" || "deg" in o || "turnRateDegPerSec" in o || "t" in o) return false;
  if (o.kind === "angle") return typeof o.rad === "number" && !("aimX" in o) && !("aimY" in o) && !("until" in o);
  return o.kind === "aim" && typeof o.until === "number" && o.until > o.at && o.until <= 1
    && typeof o.aimX === "number" && typeof o.aimY === "number" && !("rad" in o);
}

let _seq = 0;
export function uid(prefix: string): string {
  return `${prefix}-${Date.now().toString(36)}-${(_seq++).toString(36)}`;
}

/** undoable slice of editor state. */
interface Snapshot extends Required<PathAvoidance> {
  editKey?: string;
  robotLimits?: boolean;
  linkedPoseValues?: Record<string, PoseValues>;
  sourceImport?: Pick<PathProject, "origin" | "fieldLen" | "fieldWid">;
  pathName: string;
  codeName: string | undefined;
  waypoints: Waypoint[];
  rotTargets: RotTarget[];
  constraintZones: ConstraintZone[];
  resetOdometry: boolean;
  maxV: number;
  maxA: number;
  maxC: number;
  maxOmega?: number;
  maxAlpha?: number;
  endVel: number;
  selected: number | null;
  multi: number[];
  selectedRot: string | null;
  selectedZone: string | null;
  selectedHook: SelectedHook;
  selectedItem?: PathItemRef | null;
}
const HISTORY_LIMIT = 80;
const COALESCE_MS = 500;

/** migrate a stored heading to the current model. Any non-object value (stored "hold",
 *  "tangent" or "any") -> "any"; index 0 is always a fixed angle; facePoint passes through. */
function migrateHeading(h: unknown, i: number): Heading {
  if (h && typeof h === "object" && "fixedRad" in h) return { fixedRad: (h as { fixedRad: number }).fixedRad };
  if (h && typeof h === "object" && "facePoint" in h) {
    const fp = (h as { facePoint: { x: number; y: number } }).facePoint;
    return { facePoint: { x: fp.x, y: fp.y } };
  }
  return i === 0 ? { fixedRad: 0 } : "any";
}

/** persisted `extensionMode: "inherit"` is the old name for "auto". Anything unset stays unset. */
function migrateExtensionMode(m: unknown): RobotExtensionMode | undefined {
  if (m === "inherit") return "auto";
  if (m === "auto" || m === "none" || m === "custom") return m;
  return undefined;
}

const clamp01 = (x: number) => (x < 0 ? 0 : x > 1 ? 1 : x);

/**
 * migrate a stored rotation marker to the current model. A legacy global-`t`
 * target maps to the segment its chord-fraction falls in, with an in-segment
 * fraction; per-segment markers keep their positions. Degree fields migrate
 * to radians. A marker with no kind is a rotation target; a `facing` marker
 * is an aim from its fraction to the leg's end. A Lock or Key keeps its id,
 * leg, fraction and kind. A marker of a kind this editor does not know comes
 * back unchanged.
 * Idempotent.
 */
export function migrateRotTarget(old: Record<string, unknown>, waypoints: Waypoint[]): RotTarget {
  if ((old.kind === "lock" || old.kind === "key") && typeof old.segment === "number" && typeof old.at === "number") {
    // a Lock or Key keeps only its place; a heading saved beside one meant nothing.
    return { id: old.id as string, segment: old.segment, at: clamp01(old.at), kind: old.kind };
  }
  if (typeof old.kind === "string" && !["angle", "facing", "aim"].includes(old.kind)) return { ...old } as unknown as RotTarget;
  old = canonicalRotation(old);
  let segment: number, at: number;
  if (typeof old.segment === "number" && typeof old.at === "number") {
    segment = old.segment; at = old.at;
  } else {
    const frac = chordFractions(waypoints);
    const t = clamp01(typeof old.t === "number" ? old.t : 0.5);
    let seg = 1;
    while (seg < waypoints.length - 1 && t > (frac[seg] ?? 1)) seg++;
    const lo = frac[seg - 1] ?? 0, hi = frac[seg] ?? 1;
    segment = Math.max(1, seg); at = clamp01(hi > lo ? (t - lo) / (hi - lo) : 0);
  }
  const base = { id: old.id as string, segment, at,
    ...(old.turnRateRadPerSec !== undefined ? { turnRateRadPerSec: old.turnRateRadPerSec as number | null } : {}) };
  const num = (value: unknown) => (typeof value === "number" && Number.isFinite(value) ? value : 0);
  if (old.kind === "facing" || old.kind === "aim") {
    const poseId = old.poseId as string | null | undefined;
    return { ...base, kind: "aim", until: aimWindowEnd(clamp01(at), old.until), aimX: num(old.aimX), aimY: num(old.aimY),
      ...(poseId !== undefined ? { poseId } : {}) };
  }
  return { ...base, kind: "angle", rad: num(old.rad) };
}

/** the path without the waypoints at `indices`, with the rotation markers and
 *  speed zones on the legs that remain carried along. One deletion at a time,
 *  highest index first: a marker's segment counts waypoints, so each deletion
 *  renumbers the legs after it. */
function withoutWaypoints(s: Pick<EditorState, "waypoints" | "rotTargets" | "constraintZones">, indices: readonly number[]) {
  let waypoints = s.waypoints, rotTargets = s.rotTargets, constraintZones = s.constraintZones;
  for (const j of [...new Set(indices)].sort((a, b) => b - a)) {
    const remaining = waypoints.filter((_, k) => k !== j);
    rotTargets = rotTargetsAfterDelete(rotTargets, waypoints, j);
    constraintZones = zonesAfterEdit(constraintZones, waypoints, remaining, { kind: "delete", index: j });
    waypoints = remaining;
  }
  return { waypoints, rotTargets, constraintZones };
}

/** `waypoints` in place of the path's, as the store keeps them, with each
 *  speed zone placed again on the legs it covered (zonesAfterEdit). */
function reshaped(s: Pick<EditorState, "waypoints" | "constraintZones">, waypoints: Waypoint[], edit?: LegEdit) {
  const next = quantizeDocument(waypoints, "waypoints");
  return { waypoints: next, constraintZones: zonesAfterEdit(s.constraintZones, s.waypoints, next, edit) };
}

/** the aim point follows a moved saved pose or landmark. */
export function followAimPose(targets: RotTarget[], pose: { id: string; x: number; y: number }): RotTarget[] {
  if (!targets.some((r) => r.kind === "aim" && r.poseId === pose.id)) return targets;
  return targets.map((r) => (r.kind === "aim" && r.poseId === pose.id ? { ...r, aimX: pose.x, aimY: pose.y } : r));
}

/** aims at a deleted saved pose keep their last point as a custom one. */
export function detachAimPose(targets: RotTarget[], poseId: string): RotTarget[] {
  if (!targets.some((r) => r.kind === "aim" && r.poseId === poseId)) return targets;
  return targets.map((r) => (r.kind === "aim" && r.poseId === poseId ? { ...r, poseId: null } : r));
}

/** the number of aims in `targets` that point at saved pose `poseId`. */
export function aimReferenceCount(targets: readonly RotTarget[] | undefined, poseId: string): number {
  return (targets ?? []).filter((r) => r.kind === "aim" && r.poseId === poseId).length;
}
export type Screen =
  | { view: "home" }
  | { view: "path"; id: string }
  /** `resume`: the auto keeps the selection and history it had when it opened one of its paths (openPathFromAuto). */
  | { view: "auto"; id: string; resume?: boolean }
  | { view: "robot" }
  | { view: "packs"; id?: string }
  | { view: "poses" }
  /** every piece of generated robot code, open on one section. */
  | { view: "code"; id?: string }
  | { view: "commands" | "sensors" | "extensions"; id?: string };
export type PlanResultRef = PlanResult | null;

export function downsamplePlan(plan: PlanResult | null, maxPoints = 24): number[] {
  if (!plan || plan.count === 0 || !Number.isFinite(maxPoints) || maxPoints < 1) return [];
  const count = Math.min(plan.count, Math.floor(maxPoints));
  const out: number[] = [];
  for (let point = 0; point < count; point++) {
    const i = count === 1 ? 0 : Math.round(point * (plan.count - 1) / (count - 1));
    const k = i * plan.stride;
    for (let j = 0; j < plan.stride; j++) out.push(plan.samples[k + j]);
  }
  return out;
}

/**
 * whether the loaded path is open in an editor on screen (usePathEditing), so
 * its unsaved edits are the path's current state. Code sync and the draft hold
 * read the open path from the editor rather than from the workspace.
 */
export function isPathOpen(s: { openPathId: string | null; pathId: string | null }): boolean {
  return s.openPathId != null && s.openPathId === s.pathId;
}

/** the inputs the last stamp was made from, by identity, and that stamp. */
let stampedFrom: readonly unknown[] = [];
let stamped = "";

/**
 * current inputs used to identify the displayed plan and its saved thumbnail.
 * Stores replace what they change, so inputs of the same identity give the
 * same stamp; a drag frame asks for it several times and makes it once.
 */
export function currentEditorPlanStamp(): string {
  const s = useEditorStore.getState();
  const robot = useRobotStore.getState().config;
  const packs = usePackStore.getState();
  const origin = s.pathId ? useProjectStore.getState().paths[s.pathId]?.origin : undefined;
  // the robot's limits follow the default path limits and the connected project's WPILib release
  const settings = useSettingsStore.getState();
  const from = [s.waypoints, s.rotTargets, s.constraintZones, s.maxV, s.maxA, s.maxC, s.maxOmega, s.maxAlpha, s.endVel,
    s.avoidZones, s.disableZones, s.enableZones, robot, packs, origin, useBindingsStore.getState().bindings.commands,
    settings.maxV, settings.maxA, settings.maxC, settings.autoPathLimits, projectWpilibRelease()];
  if (from.length === stampedFrom.length && from.every((value, i) => Object.is(value, stampedFrom[i]))) return stamped;
  const pack = selectActivePack(packs);
  stamped = planStampOf({
    waypoints: s.waypoints, rotTargets: s.rotTargets, constraintZones: s.constraintZones, maxV: s.maxV, maxA: s.maxA, maxC: s.maxC,
    maxOmega: s.maxOmega, maxAlpha: s.maxAlpha,
    endVel: s.endVel, avoidZones: s.avoidZones, disableZones: s.disableZones, enableZones: s.enableZones,
    packStamp: `${pack ? `${pack.id}:${pack.updatedAt}` : "none"}|${origin ?? "blue"}`,
    footprintStamp: JSON.stringify(previewFootprint(s.waypoints)),
    drivetrain: drivetrainPlanStamp(robot),
  });
  stampedFrom = from;
  return stamped;
}

interface EditorState extends Required<PathAvoidance> {
  screen: Screen;
  /** the path an editor on screen holds open; null while none does. Read it through isPathOpen. */
  openPathId: string | null;
  /** usePathEditing marks its path open while it is mounted. */
  setOpenPath: (id: string | null) => void;
  waypoints: Waypoint[];
  selected: number | null;
  plan: PlanResultRef;
  cursorT: number;
  seekVersion: number;
  dirty: boolean;
  maxV: number; maxA: number; maxC: number;
  maxOmega?: number; maxAlpha?: number;
  robotLimits?: boolean;
  pathId: string | null;
  pathName: string;
  setPathName: (name: string) => void;
  codeName: string | undefined;
  setCodeName: (name: string | undefined) => void;
  /** true while the code buffer waits to parse or does not parse. Edits from the inspector, the field, the
   *  keyboard and the header do nothing then, since each would emit the code again over the user's text. */
  codeBlocked: boolean;
  /** true while the code buffer does not parse, and so `codeBlocked` too. The editor shows the hold only
   *  then, so nothing changes look through the debounce before each parse. */
  codeInvalid: boolean;
  /** `invalid` is `blocked` unless given. */
  setCodeBlocked: (blocked: boolean, invalid?: boolean) => void;
  fieldLen: number; fieldWid: number;
  playing: boolean;
  rotTargets: RotTarget[];
  selectedRot: string | null;
  endVel: number;
  constraintZones: ConstraintZone[];
  selectedZone: string | null;
  /** the command row picked in the document settings; the canvas highlights its dot. */
  selectedHook: SelectedHook;
  resetOdometry: boolean;
  /** extra selected waypoints beyond `selected` (the anchor). */
  multi: number[];
  /** what the pointer is over, in either pane. One treatment, every kind. */
  hover: HoverTarget;
  /** axis-snap setting; a held Ctrl/Cmd inverts it for the current drag. */
  snapEnabled: boolean;
  /** guides to draw for the in-flight drag; empty when nothing is snapped. */
  activeGuides: SnapGuide[];
  /** waypoints on the internal clipboard (Ctrl+C), pasted with an offset. */
  clipboard: Waypoint[];
  /** inputs that produced `plan`; compared against live inputs to detect staleness. */
  planStamp: string | null;
  /** invalidates in-flight previews after a whole-path or selected-pose reflection. */
  planEpoch: number;
  past: Snapshot[];
  future: Snapshot[];
  /** The edit kind restored with this document snapshot. */
  editKey?: string;
  /** The latest document history action; text editors keep separate history. */
  historyAction: { kind: "undo" | "redo" } | null;
  _lastRecKey: string;
  _lastRecAt: number;
  _gesture: boolean;
  /** the redo steps an open gesture's first edit cleared, which cancelGesture puts back; null until that edit. */
  _gestureFuture: Snapshot[] | null;
  /** step the path back; nothing while `codeBlocked`. */
  undo: () => void;
  /** step the path forward; nothing while `codeBlocked`. */
  redo: () => void;
  setHover: (h: HoverTarget) => void;
  setMulti: (idx: number[]) => void;
  toggleMulti: (i: number) => void;
  setSnapEnabled: (b: boolean) => void;
  setActiveGuides: (g: SnapGuide[]) => void;
  beginGesture: () => void;
  endGesture: () => void;
  /** close an open gesture without its edit: the path goes back to where the gesture began, with no undo entry. */
  cancelGesture: () => void;
  nudgeSelection: (dx: number, dy: number) => void;
  copySelection: () => void;
  pasteClipboard: () => void;
  deleteSelection: () => void;
  setPlanStamp: (s: string | null) => void;
  setScreen: (s: Screen) => void;
  setConstraints: (patch: { maxV?: number; maxA?: number; maxC?: number; maxOmega?: number; maxAlpha?: number; endVel?: number }) => void;
  useRobotLimits: () => void;
  setAvoidance: (patch: PathAvoidance) => void;
  setPathResetOdometry: (resetOdometry: boolean) => void;
  addZone: () => void;
  updateZone: (id: string, patch: Partial<ConstraintZone>) => void;
  deleteZone: (id: string) => void;
  selectZone: (id: string | null) => void;
  selectHook: (h: SelectedHook) => void;
  /** the selected item with no selection of its own (PathItemRef). */
  selectedItem: PathItemRef | null;
  /** selects one path item, clearing the waypoint and every other item selection. Null clears them all. */
  selectItem: (item: PathItem | null) => void;
  tool: PathTool;
  setTool: (tool: PathTool) => void;
  /** alliance the path is authored against. Lives on the project record, so it writes through. */
  setPathOrigin: (origin: NonNullable<PathProject["origin"]>) => void;
  addWaypoint: (x: number, y: number, heading?: Heading) => void;
  clearWaypoints: () => void;
  mirrorPath: () => void;
  mirrorWaypoints: (indices: readonly number[]) => void;
  /** selects waypoint `i` (or nothing) and clears every item selection, so the panel shows the waypoint. */
  select: (i: number | null) => void;
  setPlan: (p: PlanResultRef) => void;
  setCursorT: (t: number) => void;
  markClean: () => void;
  setPlaying: (b: boolean) => void;
  moveWaypoint: (i: number, x: number, y: number) => void;
  deleteWaypoint: (i: number) => void;
  /**
   * load `p` into the editor, with no history. usePathEditing loads a saved
   * path with an id on every waypoint (ensureWaypointIds); a waypoint of `p`
   * without one gets one in the editor's copy alone.
   */
  loadProject: (p: PathProject) => void;
  saveProject: () => boolean;
  externalPathVersion: number;
  saveConflict: boolean;
  /** the live path as a PathProject (what saveProject would write), for code emission. */
  currentProject: () => PathProject | null;
  /** replace the live path from a parsed PathProject (the code editor). One undo step. */
  replaceFromProject: (p: PathProject) => void;
  /** apply a durably saved source import without moving shared named poses. */
  applyImportedProject: (p: PathProject, previous: PathProject) => void;
  updateWaypoint: (i: number, patch: Partial<Waypoint>) => void;
  /** A named pose moved: every live waypoint and aim set from it follows. A landmark has no heading and moves aims only. */
  applyPose: (pose: { id: string; x: number; y: number; headingRad?: number }) => void;
  recordPoseChange: (id: string) => void;
  /** A named pose was deleted: waypoints and aims set from it keep their place as custom points. */
  clearPose: (poseId: string) => void;
  insertWaypoint: (afterIndex: number, x: number, y: number) => void;
  reorderWaypoint: (i: number, dir: -1 | 1) => void;
  addRotTarget: (segment: number, at: number, rad: number) => void;
  /** add a Rotation Lock or Key on leg `segment` at fraction `at` and select it. */
  addLockMarker: (segment: number, at: number, kind: LockMarkerKind) => void;
  updateRotTarget: (id: string, patch: RotTargetPatch) => void;
  /** turn a marker into a rotation target or an aim, at the same place on its leg. */
  setRotTargetKind: (id: string, kind: HeadingMarker["kind"]) => void;
  deleteRotTarget: (id: string) => void;
  selectRot: (id: string | null) => void;
  addEvent: (i: number) => void;
  updateEvent: (i: number, eventId: string, patch: Partial<EventMarker>) => void;
  deleteEvent: (i: number, eventId: string) => void;
}

const initial = {
  screen: { view: "home" } as Screen,
  openPathId: null as string | null,
  waypoints: [] as Waypoint[],
  selected: null as number | null,
  plan: null as PlanResultRef,
  cursorT: 0,
  seekVersion: 0,
  dirty: false,
  maxV: 4.5, maxA: 3, maxC: 8.1,
  maxOmega: undefined as number | undefined, maxAlpha: undefined as number | undefined,
  robotLimits: false,
  pathId: null as string | null,
  pathName: "",
  codeName: undefined as string | undefined,
  codeBlocked: false,
  codeInvalid: false,
  fieldLen: 16.541, fieldWid: 8.069,
  playing: false,
  rotTargets: [] as RotTarget[],
  selectedRot: null as string | null,
  endVel: 0,
  avoidZones: [], disableZones: [], enableZones: [],
  constraintZones: [] as ConstraintZone[],
  selectedZone: null as string | null,
  selectedItem: null as PathItemRef | null,
  tool: "select" as PathTool,
  selectedHook: null as SelectedHook,
  resetOdometry: true,
  multi: [] as number[],
  hover: null as HoverTarget,
  snapEnabled: true,
  activeGuides: [] as SnapGuide[],
  clipboard: [] as Waypoint[],
  planStamp: null as string | null,
  planEpoch: 0,
  past: [] as Snapshot[],
  future: [] as Snapshot[],
  editKey: undefined as string | undefined,
  historyAction: null as EditorState["historyAction"],
  externalPathVersion: 0,
  saveConflict: false,
  _lastRecKey: "",
  _lastRecAt: 0,
  _gesture: false,
  _gestureFuture: null as Snapshot[] | null,
};

export const useEditorStore = createQuantizedStore<EditorState>(["waypoints", "rotTargets", "constraintZones", "fieldLen", "fieldWid", "maxV", "maxA", "maxC", "maxOmega", "maxAlpha", "endVel", "avoidZones", "past", "future", "clipboard"], (set, get) => {
  let syncingLinks = false;
  /** snapshot the undoable slice before a mutation. A `key` coalesces rapid
   *  same-kind edits (a drag, a held arrow key, typing in a field) into one
   *  undo step; discrete actions pass no key and always push. */
  const snap = (s: EditorState, sourceImport = false): Snapshot => ({
    ...(sourceImport ? { sourceImport: {
      origin: s.pathId ? useProjectStore.getState().paths[s.pathId]?.origin : undefined,
      fieldLen: s.fieldLen, fieldWid: s.fieldWid,
    } } : {}),
    linkedPoseValues: sourceImport ? undefined : Object.fromEntries(destinationPoses(Object.values(usePoseStore.getState().poses))
      .filter((pose) => s.waypoints.some((w) => poseReferenceCount(w, pose.id) > 0))
      .map(({ id, x, y, headingRad }) => [id, { x, y, headingRad }])),
    editKey: s.editKey,
    pathName: s.pathName,
    codeName: s.codeName,
    waypoints: s.waypoints,
    rotTargets: s.rotTargets,
    constraintZones: s.constraintZones,
    resetOdometry: s.resetOdometry,
    maxV: s.maxV,
    maxA: s.maxA,
    maxC: s.maxC,
    maxOmega: s.maxOmega, maxAlpha: s.maxAlpha,
    robotLimits: s.robotLimits,
    endVel: s.endVel,
    avoidZones: s.avoidZones, disableZones: s.disableZones, enableZones: s.enableZones,
    selected: s.selected,
    multi: s.multi,
    selectedRot: s.selectedRot,
    selectedZone: s.selectedZone,
    selectedHook: s.selectedHook ? { ...s.selectedHook } : null,
    selectedItem: s.selectedItem,
  });
  const record = (key?: string) => {
    const s = get();
    if (syncingLinks) return;
    // inside an explicit gesture the first edit records the step and the rest
    // are suppressed, so a drag of any duration is exactly one undo step and a
    // gesture that edits nothing, such as a click that selects, records none
    // and keeps the redo steps. Outside one, rapid same-key edits still
    // coalesce on a timer.
    if (s._gesture) {
      if (s._gestureFuture !== null) return;
      set({ editKey: undefined, historyAction: null, past: [...s.past, snap(s)].slice(-HISTORY_LIMIT), future: [],
        _gestureFuture: s.future, _lastRecKey: "", _lastRecAt: Date.now() });
      return;
    }
    const now = Date.now();
    set({ editKey: key, historyAction: null });
    if (key && key === s._lastRecKey && now - s._lastRecAt < COALESCE_MS) {
      set({ _lastRecAt: now });
      return;
    }
    set({ past: [...s.past, snap(s)].slice(-HISTORY_LIMIT), future: [], _lastRecKey: key ?? "", _lastRecAt: now });
  };
  const syncLinks = (values: Record<string, Partial<PoseValues>>) => {
    syncingLinks = true;
    try {
      for (const [id, patch] of Object.entries(values)) {
        const pose = usePoseStore.getState().poses[id];
        if (pose && Object.entries(patch).some(([key, value]) => pose[key as keyof PoseValues] !== value)) {
          usePoseStore.getState().updatePose(id, patch);
        }
      }
    } finally { syncingLinks = false; }
  };
  const restore = (snapshot: Snapshot, historyAction?: "undo" | "redo") => {
    const { linkedPoseValues, sourceImport, ...state } = snapshot;
    if (sourceImport) {
      // Imported edits own path geometry; linked poses retain their current shared values.
      for (const pose of destinationPoses(Object.values(usePoseStore.getState().poses))) {
        state.waypoints = state.waypoints.map((waypoint) => followLinkedPose(waypoint, pose));
      }
    }
    set({ ...state, ...storedPathLimits(state), maxOmega: state.maxOmega, maxAlpha: state.maxAlpha, hover: null, dirty: true, _lastRecKey: "", _lastRecAt: 0,
      ...(historyAction ? { historyAction: { kind: historyAction } } : {}),
      ...(sourceImport ? { fieldLen: sourceImport.fieldLen, fieldWid: sourceImport.fieldWid,
        plan: null, planStamp: null, planEpoch: get().planEpoch + 1, playing: false, cursorT: 0 } : {}),
    });
    if (sourceImport && get().pathId) useProjectStore.getState().updatePath(get().pathId!, sourceImport);
    syncLinks(linkedPoseValues ?? {});
  };
  const projectFields = (raw: PathProject, s: EditorState) => {
    const p = migratePath(raw);
    return {
      pathName: p.name,
      codeName: p.codeName,
      waypoints: p.waypoints.map((w, i) => ({ ...w, id: w.id ?? s.waypoints[i]?.id ?? uid("wp") })),
      rotTargets: (p.rotTargets ?? []).map((r) => ({ ...r })),
      constraintZones: (p.constraintZones ?? []).map((z) => ({ ...z })),
      ...storedPathLimits(p), maxOmega: p.maxOmega, maxAlpha: p.maxAlpha, robotLimits: p.robotLimits ?? false, endVel: p.endVel ?? 0,
      avoidZones: p.avoidZones ?? [], disableZones: p.disableZones ?? [], enableZones: p.enableZones ?? [],
      resetOdometry: p.resetOdometry ?? true,
    };
  };

  return {
  ...initial,
  setPathName: (name) => {
    const next = name.trim();
    if (!get().pathId || !next || next === get().pathName || get().codeBlocked) return;
    record();
    set({ pathName: next, dirty: true });
  },
  setCodeBlocked: (codeBlocked, codeInvalid = codeBlocked) => set((s) =>
    s.codeBlocked === codeBlocked && s.codeInvalid === codeInvalid ? s : { codeBlocked, codeInvalid }),
  setCodeName: (codeName) => {
    if (!get().pathId || codeName === get().codeName || get().codeBlocked) return;
    record();
    set({ codeName, dirty: true });
  },
  undo: () => {
    const s = get();
    if (s.codeBlocked || s.past.length === 0) return;
    const prev = s.past[s.past.length - 1];
    set({ past: s.past.slice(0, -1), future: [...s.future, snap(s, !!prev.sourceImport)] });
    restore(prev, "undo");
  },
  redo: () => {
    const s = get();
    if (s.codeBlocked || s.future.length === 0) return;
    const next = s.future[s.future.length - 1];
    set({ future: s.future.slice(0, -1), past: [...s.past, snap(s, !!next.sourceImport)] });
    restore(next, "redo");
  },
  setScreen: (screen) => set({ screen }),
  setOpenPath: (openPathId) => set((s) => s.openPathId === openPathId ? s : { openPathId }),
  setHover: (hover) => { if (!sameHover(get().hover, hover)) set({ hover }); },
  setMulti: (multi) => set({ multi }),
  toggleMulti: (i) => set((s) => ({
    multi: s.multi.includes(i) ? s.multi.filter((n) => n !== i) : [...s.multi, i],
  })),
  setSnapEnabled: (snapEnabled) => set({ snapEnabled }),
  setActiveGuides: (activeGuides) => set({ activeGuides }),
  /** open an atomic edit: one undo entry covers everything until endGesture. */
  beginGesture: () => set({ _gesture: true, _gestureFuture: null }),
  endGesture: () => set({ _gesture: false, _gestureFuture: null, activeGuides: [] }),
  cancelGesture: () => {
    const s = get();
    if (!s._gesture) return;
    const future = s._gestureFuture;
    if (future === null) { set({ _gesture: false, activeGuides: [] }); return; }
    const start = s.past[s.past.length - 1];
    set({ _gesture: false, _gestureFuture: null, activeGuides: [], past: s.past.slice(0, -1), future });
    restore(start);
  },
  /** move every selected waypoint by a field-space delta (keyboard nudge). */
  nudgeSelection: (dx, dy) => {
    const s = get();
    const idx = selectionIndices(s);
    if (idx.length === 0) return;
    record(`nudge-${idx.join(",")}`);
    set((st) => ({
      ...reshaped(st, st.waypoints.map((w, j) => (idx.includes(j) ? { ...w, x: w.x + dx, y: w.y + dy } : w))),
      dirty: true,
    }));
    syncLinks(Object.fromEntries(idx.flatMap((index) => {
      const w = get().waypoints[index];
      return w?.poseId ? [[w.poseId, { x: w.x, y: w.y }]] : [];
    })));
  },
  copySelection: () => {
    const s = get();
    const idx = selectionIndices(s);
    set({ clipboard: idx.map((i) => s.waypoints[i]).filter(Boolean) });
  },
  /** paste the clipboard offset by half a metre, and select what landed. */
  pasteClipboard: () => {
    const s = get();
    if (s.clipboard.length === 0) return;
    record();
    const added = s.clipboard.map((w) => ({ ...w, id: uid("wp"), x: w.x + 0.5, y: w.y + 0.5, poseId: null }));
    const base = s.waypoints.length;
    set((st) => ({
      ...reshaped(st, [...st.waypoints, ...added]),
      selected: base,
      multi: added.slice(1).map((_, k) => base + 1 + k),
      selectedRot: null, selectedZone: null, selectedHook: null, selectedItem: null,
      dirty: true,
    }));
  },
  /** delete the anchor and every extra selection, high index first. */
  deleteSelection: () => {
    const s = get();
    const idx = selectionIndices(s);
    if (idx.length === 0) return;
    record();
    set((st) => ({ ...withoutWaypoints(st, idx), selected: null, multi: [], dirty: true }));
  },
  setPlanStamp: (planStamp) => set({ planStamp }),
  addWaypoint: (x, y, heading) => {
    record();
    set((s) => {
      const h: Heading = heading ?? (s.waypoints.length === 0 ? { fixedRad: 0 } : "any");
      return { ...reshaped(s, [...s.waypoints, { id: uid("wp"), x, y, heading: h, inheritLimits: true }]), dirty: true };
    });
  },
  clearWaypoints: () => { record(); set({ waypoints: [], selected: null, plan: null, dirty: true }); },
  mirrorPath: () => {
    const s = get();
    if (s.codeBlocked || s._gesture || s.waypoints.length === 0) return;
    const path = s.currentProject();
    if (!path) return;
    const mirrored = mirrorPath(path, selectActivePack(usePackStore.getState()));
    record();
    set({
      waypoints: mirrored.waypoints,
      rotTargets: mirrored.rotTargets ?? [],
      avoidZones: mirrored.avoidZones ?? [],
      disableZones: mirrored.disableZones ?? [],
      enableZones: mirrored.enableZones ?? [],
      plan: null, planStamp: null, planEpoch: s.planEpoch + 1, playing: false, cursorT: 0,
      hover: null, activeGuides: [], dirty: true,
    });
  },
  mirrorWaypoints: (indices) => {
    const s = get();
    if (s.codeBlocked || s._gesture) return;
    const path = s.currentProject();
    if (!path) return;
    const mirrored = mirrorWaypoints(path, indices, selectActivePack(usePackStore.getState()));
    if (mirrored === path) return;
    record();
    set({
      ...reshaped(s, mirrored.waypoints),
      plan: null, planStamp: null, planEpoch: s.planEpoch + 1, playing: false, cursorT: 0,
      hover: null, activeGuides: [], dirty: true,
    });
  },
  select: (selected) => set({ selected, multi: [], selectedItem: null, selectedRot: null, selectedZone: null, selectedHook: null }),
  setPlan: (plan) => set({ plan }),
  setCursorT: (cursorT) => set((s) => ({ cursorT, seekVersion: s.seekVersion + 1 })),
  markClean: () => set({ dirty: false }),
  setPlaying: (playing) => set({ playing }),
  moveWaypoint: (i, x, y) => {
    const w = get().waypoints[i];
    record(`move-${i}`);
    set((s) => ({ ...reshaped(s, s.waypoints.map((w, j) => (j === i ? { ...w, x, y } : w))), dirty: true }));
    if (w?.poseId) syncLinks({ [w.poseId]: { x, y } });
  },
  deleteWaypoint: (i) => {
    if (!Number.isInteger(i) || i < 0 || i >= get().waypoints.length) return;
    record();
    set((s) => {
      const after = (index: number) => index === i ? null : index > i ? index - 1 : index;
      const removed = withoutWaypoints(s, [i]);
      const gone = s.waypoints[i].id;
      return { ...removed, selected: s.selected == null ? null : after(s.selected),
        multi: s.multi.flatMap((index) => { const next = after(index); return next == null ? [] : [next]; }),
        selectedHook: s.selectedHook && after(s.selectedHook.index) != null ? { ...s.selectedHook, index: after(s.selectedHook.index)! } : null,
        selectedRot: removed.rotTargets.some((r) => r.id === s.selectedRot) ? s.selectedRot : null,
        selectedItem: s.selectedItem && "waypointId" in s.selectedItem && s.selectedItem.waypointId === gone ? null : s.selectedItem,
        hover: null, dirty: true };
    });
  },
  loadProject: (p) => {
    p = migratePath(p);
    const waypoints = p.waypoints.map((w, i) => ({
      ...w,
      id: w.id ?? uid("wp"),
      heading: migrateHeading(w.heading, i),
      extensionMode: migrateExtensionMode((w as { extensionMode?: unknown }).extensionMode),
    }));
    set({
      pathId: p.id,
      externalPathVersion: useProjectStore.getState().externalPathVersions[p.id] ?? 0,
      saveConflict: false,
      waypoints,
      rotTargets: (p.rotTargets ?? []).map((r) => migrateRotTarget(r as unknown as Record<string, unknown>, waypoints)),
      constraintZones: (p.constraintZones ?? []).map((z) => ({ ...z })),
      selectedRot: null, selectedZone: null, selectedHook: null, selectedItem: null, tool: p.waypoints.length === 0 ? "waypoint" : "select",
      pathName: p.name, codeName: p.codeName, codeBlocked: false, codeInvalid: false,
      fieldLen: p.fieldLen, fieldWid: p.fieldWid,
      ...storedPathLimits(p), maxOmega: p.maxOmega, maxAlpha: p.maxAlpha, robotLimits: p.robotLimits ?? false, endVel: p.endVel ?? 0,
      avoidZones: p.avoidZones ?? [], disableZones: p.disableZones ?? [], enableZones: p.enableZones ?? [],
      resetOdometry: p.resetOdometry ?? true,
      selected: null, plan: null, cursorT: 0, dirty: false, playing: false,
      past: [], future: [], editKey: undefined, historyAction: null, _lastRecKey: "", _lastRecAt: 0,
    });
  },
  currentProject: () => {
    const s = get();
    if (!s.pathId) return null;
    const saved = useProjectStore.getState().paths[s.pathId];
    if (!saved) return null;
    return {
      ...saved,
      name: s.pathName,
      codeName: s.codeName,
      waypoints: s.waypoints.map((w) => ({ ...w })),
      rotTargets: s.rotTargets.map((r) => ({ ...r })),
      constraintZones: s.constraintZones.map((z) => ({ ...z })),
      maxV: s.maxV, maxA: s.maxA, maxC: s.maxC, maxOmega: s.maxOmega, maxAlpha: s.maxAlpha, robotLimits: s.robotLimits, endVel: s.endVel,
      avoidZones: s.avoidZones, disableZones: s.disableZones, enableZones: s.enableZones,
      resetOdometry: s.resetOdometry,
    };
  },
  replaceFromProject: (p) => {
    const s = get();
    if (!s.pathId || p.id !== s.pathId) return;
    record();
    const fields = projectFields(p, s);
    const { waypoints } = fields;
    const selected = s.selected != null && s.selected < waypoints.length ? s.selected : null;
    set({
      ...fields,
      selected,
      multi: [],
      dirty: true,
    });
    syncLinks(Object.fromEntries(waypoints.flatMap((waypoint, index) => {
      const previous = s.waypoints[index];
      if (!waypoint.poseId || waypoint.poseId !== previous?.poseId) return [];
      const values: Partial<PoseValues> = {};
      if (waypoint.x !== previous.x) values.x = waypoint.x;
      if (waypoint.y !== previous.y) values.y = waypoint.y;
      const h = waypoint.heading;
      if (typeof h === "object" && "fixedRad" in h && JSON.stringify(h) !== JSON.stringify(previous.heading)) values.headingRad = h.fixedRad;
      return Object.keys(values).length ? [[waypoint.poseId, values]] : [];
    })));
  },
  applyImportedProject: (p, previous) => {
    const s = get();
    if (p.id !== s.pathId) return;
    const snapshot = snap(s, true);
    snapshot.sourceImport = { origin: previous.origin, fieldLen: previous.fieldLen, fieldWid: previous.fieldWid };
    const fields = projectFields(p, s);
    const indexAfterImport = (index: number | null): number | null => {
      if (index === null) return null;
      const id = s.waypoints[index]?.id;
      const next = id ? fields.waypoints.findIndex((waypoint) => waypoint.id === id) : index;
      return next >= 0 && next < fields.waypoints.length ? next : null;
    };
    const hookIndex = indexAfterImport(s.selectedHook?.index ?? null);
    const selected = indexAfterImport(s.selected);
    set({
      ...fields, fieldLen: p.fieldLen, fieldWid: p.fieldWid,
      selected,
      multi: s.multi.flatMap((index) => { const next = indexAfterImport(index); return next === null ? [] : [next]; }),
      selectedRot: fields.rotTargets.some((target) => target.id === s.selectedRot) ? s.selectedRot : null,
      selectedZone: fields.constraintZones.some((zone) => zone.id === s.selectedZone) ? s.selectedZone : null,
      selectedHook: hookIndex !== null && fields.waypoints[hookIndex].events?.some((event) => event.id === s.selectedHook?.eventId)
        ? { index: hookIndex, eventId: s.selectedHook!.eventId } : null,
      past: [...s.past, snapshot].slice(-HISTORY_LIMIT), future: [], _lastRecKey: "", _lastRecAt: 0,
      plan: null, planStamp: null, planEpoch: s.planEpoch + 1, playing: false, cursorT: 0,
      hover: null, activeGuides: [], dirty: false,
    });
  },
  saveProject: () => {
    const s = get();
    if (!s.pathId || !s.dirty) return true;
    const projects = useProjectStore.getState();
    if (s.externalPathVersion !== (projects.externalPathVersions[s.pathId] ?? 0)) {
      set({ saveConflict: true });
      return false;
    }
    projects.updatePath(s.pathId, {
      name: s.pathName,
      codeName: s.codeName,
      waypoints: s.waypoints.map((w) => ({ ...w })),
      rotTargets: s.rotTargets.map((r) => ({ ...r })),
      constraintZones: s.constraintZones.map((z) => ({ ...z })),
      maxV: s.maxV, maxA: s.maxA, maxC: s.maxC, maxOmega: s.maxOmega, maxAlpha: s.maxAlpha, robotLimits: s.robotLimits, endVel: s.endVel,
      avoidZones: s.avoidZones, disableZones: s.disableZones, enableZones: s.enableZones,
      resetOdometry: s.resetOdometry,
      thumb: s.plan && s.planStamp === currentEditorPlanStamp() ? { samples: downsamplePlan(s.plan) } : null,
    });
    set({ dirty: false, saveConflict: false });
    return true;
  },
  setConstraints: (patch) => {
    record("constraints");
    set((s) => ({ ...s, ...patch, robotLimits: patch.maxV != null || patch.maxA != null || patch.maxC != null || patch.maxOmega != null || patch.maxAlpha != null ? false : s.robotLimits, dirty: true }));
  },
  useRobotLimits: () => {
    record();
    set({ ...storedPathLimits({ ...get(), robotLimits: true }), maxOmega: undefined, maxAlpha: undefined, robotLimits: true, dirty: true });
  },
  setAvoidance: (patch) => {
    record();
    set({ ...patch, dirty: true });
  },
  setPathResetOdometry: (resetOdometry) => {
    record("reset-odometry");
    set({ resetOdometry, dirty: true });
  },
  updateWaypoint: (i, patch) => {
    if (patch.inheritLimits === undefined && ["preset", "maxVel", "maxAccel", "maxCentripetal", "maxAngVel", "maxAngAccel"].some((key) => key in patch)) {
      patch = { ...patch, inheritLimits: false };
    }
    record(`update-${i}-${Object.keys(patch).sort().join(",")}`);
    set((s) => {
      const waypoints = s.waypoints.map((w, j) => (j === i ? { ...w, ...patch } : w));
      return { ...("x" in patch || "y" in patch ? reshaped(s, waypoints) : { waypoints }), dirty: true };
    });
    const w = get().waypoints[i];
    if (w?.poseId && patch.poseId === undefined) {
      const values: Partial<PoseValues> = {};
      if (patch.x !== undefined) values.x = patch.x;
      if (patch.y !== undefined) values.y = patch.y;
      if (patch.heading && typeof patch.heading === "object" && "fixedRad" in patch.heading) values.headingRad = patch.heading.fixedRad;
      syncLinks({ [w.poseId]: values });
    }
  },
  recordPoseChange: (id) => {
    const s = get();
    if (s.waypoints.some((w) => poseReferenceCount(w, id) > 0) || aimReferenceCount(s.rotTargets, id) > 0) record(`pose-${id}`);
  },
  applyPose: (pose) => {
    const s = get();
    const headingRad = pose.headingRad;
    const waypoints = headingRad !== undefined && s.waypoints.some((w) => poseReferenceCount(w, pose.id) > 0)
      ? s.waypoints.map((w) => followLinkedPose(w, { ...pose, headingRad })) : s.waypoints;
    const rotTargets = followAimPose(s.rotTargets, pose);
    if (waypoints === s.waypoints && rotTargets === s.rotTargets) return;
    set({ ...reshaped(s, waypoints), rotTargets, dirty: true });
  },
  clearPose: (poseId) => {
    const s = get();
    const waypoints = s.waypoints.some((w) => poseReferenceCount(w, poseId) > 0) ? s.waypoints.map((w) => detachPose(w, poseId)) : s.waypoints;
    const rotTargets = detachAimPose(s.rotTargets, poseId);
    if (waypoints === s.waypoints && rotTargets === s.rotTargets) return;
    set({ waypoints, rotTargets, dirty: true });
  },
  insertWaypoint: (afterIndex, x, y) => {
    record();
    set((s) => {
      const wp: Waypoint = { id: uid("wp"), x, y, heading: "any", inheritLimits: true };
      const waypoints = [...s.waypoints.slice(0, afterIndex + 1), wp, ...s.waypoints.slice(afterIndex + 1)];
      // a marker refers to a leg by its end waypoint's index, and one on the
      // split leg keeps its place on the route, on whichever half it falls.
      const share = insertShare(s.waypoints, afterIndex, x, y);
      const rotTargets = rotTargetsAfterInsert(s.rotTargets, afterIndex, share);
      return { ...reshaped(s, waypoints, { kind: "insert", afterIndex, share }), rotTargets, selected: afterIndex + 1, multi: [], selectedRot: null, selectedZone: null, selectedHook: null, selectedItem: null, dirty: true };
    });
  },
  reorderWaypoint: (i, dir) => {
    const j = i + dir;
    if (!Number.isInteger(i) || i < 0 || i >= get().waypoints.length || j < 0 || j >= get().waypoints.length) return;
    record();
    set((s) => {
      const waypoints = s.waypoints.slice();
      [waypoints[i], waypoints[j]] = [waypoints[j], waypoints[i]];
      const selected = s.selected === i ? j : s.selected === j ? i : s.selected;
      const remap = (index: number) => index === i ? j : index === j ? i : index;
      const multi = s.multi.map(remap);
      const selectedHook = s.selectedHook ? { ...s.selectedHook, index: remap(s.selectedHook.index) } : null;
      const hover = s.hover?.kind === "wp" || s.hover?.kind === "marker" ? { ...s.hover, index: remap(s.hover.index) } : s.hover;
      // the two legs swap with their waypoints.
      const rotTargets = s.rotTargets.map((r) =>
        r.segment === i ? { ...r, segment: j } : r.segment === j ? { ...r, segment: i } : r);
      return { ...reshaped(s, waypoints), rotTargets, selected, multi, selectedHook, hover, dirty: true };
    });
  },
  addRotTarget: (segment, at, rad) => {
    record();
    set((s) => {
      const rt: RotTarget = { id: uid("rt"), kind: "angle", segment, at, rad };
      return { rotTargets: [...s.rotTargets, rt], selectedRot: rt.id, dirty: true };
    });
  },
  addLockMarker: (segment, at, kind) => {
    record();
    set((s) => {
      const marker: RotTarget = { id: uid(kind), segment, at: clamp01(at), kind };
      return { rotTargets: [...s.rotTargets, marker], selectedRot: marker.id, dirty: true };
    });
  },
  updateRotTarget: (id, patch) => {
    record(`rot-${id}-${Object.keys(patch).sort().join(",")}`);
    set((s) => ({ rotTargets: s.rotTargets.map((r) => (r.id === id ? patchRotTarget(r, patch) : r)), dirty: true }));
  },
  setRotTargetKind: (id, kind) => {
    const s = get();
    const target = s.rotTargets.find((r) => r.id === id);
    if (!target || target.kind === kind) return;
    record();
    const end = s.waypoints[target.segment] ?? s.waypoints[s.waypoints.length - 1] ?? { x: 0, y: 0 };
    set((st) => ({ rotTargets: st.rotTargets.map((r) => (r.id === id ? convertRotTarget(r, kind, end) : r)), dirty: true }));
  },
  deleteRotTarget: (id) => {
    record();
    set((s) => ({
      rotTargets: s.rotTargets.filter((r) => r.id !== id),
      selectedRot: s.selectedRot === id ? null : s.selectedRot,
      dirty: true,
    }));
  },
  selectRot: (selectedRot) => set(selectedRot == null ? { selectedRot } : { selectedRot, selectedItem: null }),
  addZone: () => {
    record();
    set((s) => {
      const z: ConstraintZone = { id: uid("cz"), name: `Zone ${s.constraintZones.length + 1}`, startT: 0.25, endT: 0.75, maxVel: null, maxAccel: null, maxAngVel: null };
      return { constraintZones: [...s.constraintZones, z], selectedZone: z.id, dirty: true };
    });
  },
  updateZone: (id, patch) => {
    record(`zone-${id}-${Object.keys(patch).sort().join(",")}`);
    set((s) => ({ constraintZones: s.constraintZones.map((z) => (z.id === id ? { ...z, ...patch } : z)), dirty: true }));
  },
  deleteZone: (id) => {
    record();
    set((s) => ({
      constraintZones: s.constraintZones.filter((z) => z.id !== id),
      selectedZone: s.selectedZone === id ? null : s.selectedZone,
      dirty: true,
    }));
  },
  selectZone: (selectedZone) => set(selectedZone == null ? { selectedZone } : { selectedZone, selectedItem: null }),
  selectHook: (selectedHook) => set(selectedHook == null ? { selectedHook } : { selectedHook, selectedItem: null }),
  selectItem: (item) => set({
    selected: null, multi: [], selectedRot: item?.kind === "rot" ? item.id : null,
    selectedZone: item?.kind === "zone" ? item.id : null,
    selectedHook: item?.kind === "command" ? { index: item.index, eventId: item.eventId } : null,
    selectedItem: item && item.kind !== "rot" && item.kind !== "zone" && item.kind !== "command" ? item : null,
  }),
  setTool: (tool) => set({ tool }),
  setPathOrigin: (origin) => {
    const id = get().pathId;
    if (id) useProjectStore.getState().updatePath(id, { origin });
  },
  addEvent: (i) => {
    record();
    set((s) => ({
      waypoints: s.waypoints.map((w, j) => j === i ? { ...w, events: [...(w.events ?? []), { id: uid("ev"), name: "", phase: "after" as const }] } : w),
      dirty: true,
    }));
  },
  updateEvent: (i, eventId, patch) => {
    record(`event-${i}-${eventId}`);
    set((s) => ({
      waypoints: s.waypoints.map((w, j) => j === i ? { ...w, events: (w.events ?? []).map((e) => e.id === eventId ? { ...e, ...patch } : e) } : w),
      dirty: true,
    }));
  },
  deleteEvent: (i, eventId) => {
    record();
    set((s) => ({
      waypoints: s.waypoints.map((w, j) => j === i ? { ...w, events: (w.events ?? []).filter((e) => e.id !== eventId) } : w),
      dirty: true,
    }));
  },
  };
});

function refreshDefaultLimits() {
  const state = useEditorStore.getState();
  if (!state.robotLimits) return;
  const limits = storedPathLimits(state);
  if (limits.maxV !== state.maxV || limits.maxA !== state.maxA || limits.maxC !== state.maxC) {
    useEditorStore.setState({ ...limits, dirty: true });
  }
}
useRobotStore.subscribe((next, previous) => { if (next.config !== previous.config) refreshDefaultLimits(); });
useSettingsStore.subscribe((next, previous) => {
  if (next.autoPathLimits !== previous.autoPathLimits || next.maxV !== previous.maxV || next.maxA !== previous.maxA || next.maxC !== previous.maxC) refreshDefaultLimits();
});
