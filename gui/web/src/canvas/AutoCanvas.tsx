import { useBindingsStore } from "../features/bindings/bindingsStore";
import { playbackRobotParked, SAME_PLACE_M } from "./playbackParking";
import { useEffect, useMemo, useRef, useState } from "react";
import { observeCanvasSize } from "./view/observeCanvasSize";
import { useAutoEditorStore } from "../features/autos/autoEditorStore";
import { advanceAutoPlayback } from "../features/autos/useAutoPlayback";
import { useProjectStore } from "../workspace/projectStore";
import { useRobotStore } from "../features/robot/robotStore";
import { useSettingsStore } from "../features/settings/settingsStore";
import { findNode, innerNodes, isRunStep, runPathId, type SetlistNode } from "../features/autos/tree";
import { legNumber, runCommandStep, runPath } from "../features/autos/runCommands";
import { autoStepStyles, hoverRingColor, type StepStyles } from "../features/autos/stepStyle";
import { scheduleLanes, type LaneBar } from "../features/autos/timelineLanes";
import { laneLook, turnsInPlace } from "../features/autos/connectors";
import { commandEstimates } from "../features/autos/stepEstimate";
import type { ConnectorInterval, DriveInterval } from "../features/autos/playbackTimeline";
import { fanOut, startSpot, stepMarkers, stepsUnder, type Box, type FanLayout, type Pose, type StartSpot, type StepMarker } from "./autoStepMarkers";
import type { FieldTransform } from "./view/transform";
import { fieldFrame } from "./view/fieldFrame";
import { useFieldView, type FieldViewSession } from "./view/useFieldView";
import { FieldViewport } from "./view/FieldViewport";
import { FieldKey } from "../features/autos/FieldKey";
import { activeTheme } from "../features/colors/colorStore";
import { rgba } from "../features/colors/theme";
import { commandFlashes, type CommandFlash } from "./path/commandFlash";
import { createPlaybackFramePlayer } from "./path/playback";
import { fractionalIndexAtTime, sampleAt } from "./path/trajectory";
import { createFieldLayer } from "./field/fieldLayer";
import { parse as robotArtParse, draw as robotArtDraw, type RobotSnap } from "./robot/robotArt";
import { sampleIndexAtTime, swerveModuleAngleSamplerFor } from "./robot/swervePreview";
import { drawRotationMarkers, rotationMarkersForPlan } from "./path/rotationMarkers";
import { drawRouteLine, drawWaypointDot, drawWaypointRobots, routePixels, ROUTE_LINE_PX, WAYPOINT_ROBOT_ALPHA, type WaypointRobot } from "./path/routeArt";
import { pointRadiusPx, ringRadiusPx } from "./input/canvasMetrics";
import { drawTargetHandles, targetHandleAt, targetHandles, TARGET_BIAS_END, type TargetHandleHit, type TargetHandles } from "./toTargetHandles";
import { moveRotationDrag, rotationHint, startRotationDrag, type RotationDrag } from "./input/rotationHandle";
import { biasHint } from "./input/biasHandle";
import { draggedBias, grabOffset } from "./input/biasDrag";
import { usePoseStore } from "../features/poses/poseStore";
import { waypointSamples } from "../planner/waypointTiming";
import { extensionForSample, segmentExtensions } from "./robot/extensionPreview";
import { buildEffectMap, type EffectMap } from "../features/bindings/extensionResolve";
import { connectorExtension, runLegs, runSteps } from "../features/autos/runFootprint";
import type { Bias, RobotExtensionSpec } from "../features/paths/pathEditorStore";
import type { PlanResult } from "../planner/types";
import type { AutoProject, PathProject } from "../workspace/projectStore";
import { autoPreviewAlliance, firstAutoPath, headingInAlliance, pathInAlliance, pointInAlliance, type AllianceGeometry, type AuthoringAlliance } from "../planner/allianceFrame";
import { packDocView, selectActivePackDoc, usePackStore, type GamePack } from "../features/packs/packStore";
import { buildNamedCommandLookup } from "../features/bindings/commandLookup";
import type { CanvasUnderlay } from "./CanvasStage";
import { drawStartFlag, footprintCorners, footprintOf, startFlag, type Footprint } from "./path/startFlag";
import { drawIconRing, drawMarkerPlate, drawNumberDot, drawStepIcon } from "./stepMarkerArt";
import { pathRouteEvents, runRouteEvents, type RouteEvent, type RouteEventNames } from "./path/routeEvents";
import { drawEventMarks, eventChipFont, hitEventMark, layoutRouteEvents, type EventMark } from "./path/routeEventArt";
import { chordFractions } from "../features/paths/heading";
import { visibleZoneRanges } from "../features/paths/pathLimits";
import { resolvedPackShapes } from "../features/packs/resolveShapes";
import { shapeBounds } from "../features/packs/geometry";

const HIT_PX = 10;
/** the field a drive-to target mirrors on while no game pack is active: the size the view falls back to. */
const NO_PACK_FIELD = { fieldLen: 16.541, fieldWid: 8.069 };
/** the most step icons a marker plate holds in one row. */
const MARKER_ROW = 6;
/** the slot of one step's icon on a marker plate, CSS px: icons at one place sit this far apart. */
const MARK = 20;
/** a step icon's size inside its slot, CSS px. */
const MARK_ICON = 13;
/** dark edge under each connecting drive's dashes and the start flag, so their color holds up over field art. */
const CASING = "rgba(8,10,14,0.55)";
/** a dark shade under each drive's route, this far past the line on each side, CSS px, so a route in any step color reads over the field's game pieces. */
export const ROUTE_SHADE = "rgba(8,10,14,0.6)", ROUTE_SHADE_PX = 3;
/**
 * the margin above and below the fitted field, canvas px: the tool bar floats
 * 12 px from the canvas's top and the view bar 12 px from its bottom, each
 * about 42 px tall, so the fitted field clears both.
 */
const barMargin = (dpr: number) => 56 * dpr;
/** the color of a drive whose step has no style, so it still draws. */
const NEUTRAL = "#9aa3b2";
/** dash and gap of a connecting drive's line, CSS px. */
const CONNECTOR_DASH = [7, 6];
/** a turn in place draws as an arc this far outside the robot's corners, CSS px. */
const TURN_ARC_GAP = 7;
/** opacity of a route, and of a marker, whose step is off the playhead while playback runs. */
const FADED_ROUTE = 0.3;
const FADED_MARK = 0.4;
/** the side of a Check the preview does not follow: a dashed route at this opacity, dash and gap in CSS px. */
const ALTERNATE_ROUTE = 0.4;
const ALTERNATE_DOTS = [4, 12];
/** white around the selected step; a hovered step's ring is its own color (hoverRingColor). A dark gap parts a ring from its route. */
const SELECTED_RING = "#efefef";
/** a selected or hovered route's width, and the ring-colored edge on each side of it, CSS px. */
const LIT_ROUTE_PX = 4;
const OUTLINE_PX = 2;
/** two poses this close, in metres and radians, stand in one place: a join, or the playback robot on an outline. */
/** a lit route's step-number dot: its diameter, CSS px, and the shares of the route it tries, from the middle out. */
const ROUTE_DOT = 18;
/** a command marker's step-number dot, its diameter in CSS px. */
const MARK_DOT = 12;
const ROUTE_DOT_AT = [0.5, 0.45, 0.55, 0.4, 0.6, 0.35, 0.65, 0.3, 0.7, 0.25, 0.75, 0.2, 0.8, 0.15, 0.85] as const;

type Poly = { id: string; pts: [number, number][] };
/** a marker or waypoint dot: a field anchor plus the pixel offset it was fanned out to. */
type Mark = { id: string; x: number; y: number; dx: number; dy: number; r: number };
/** `outlines`: the pose of every robot outline the layer drew, the start robot's included. */
type Hits = { lines: Poly[]; marks: Mark[]; start: (Pose & Footprint) | null; events: EventMark[]; outlines: Pose[];
  /** the targets of the auto's own drive-to steps, which a drag moves, each with its grab radius in px. */
  targets: { nodeId: string; x: number; y: number; r: number }[];
  /** the handles the layer drew on the selected drive-to step's target. */
  handles: TargetHandles | null };

/** a drive-to step's target on the field, in the preview's alliance frame. */
export interface ToTarget {
  /** the step of the open auto that runs it: the drive-to step, or the nested-auto step it runs inside. */
  stepId: string;
  nodeId: string;
  x: number;
  y: number;
  /** the heading it arrives at; null for a point, which keeps the robot's. */
  headingRad: number | null;
  /** it is the open auto's own step, so the field can move it. */
  own: boolean;
}

/** the targets of every drive-to step the auto runs, nested autos included; a target only robot code has is left out. */
export function toTargets(root: SetlistNode, autos: Record<string, { root: SetlistNode }>, alliance: AuthoringAlliance,
  geometry: { fieldLen: number; fieldWid: number }): ToTarget[] {
  const out: ToTarget[] = [];
  const visit = (node: SetlistNode, stepId: string | null, open: ReadonlySet<string>) => {
    if (node.kind === "to") {
      if (node.code) return;
      const at = pointInAlliance({ x: node.x, y: node.y }, "blue", alliance, geometry);
      out.push({ stepId: stepId ?? node.id, nodeId: node.id, x: at.x, y: at.y, own: stepId == null,
        headingRad: node.headingRad == null ? null : headingInAlliance(node.headingRad, "blue", alliance, geometry) });
    } else if (node.kind === "setlist" && !open.has(node.setlistId)) {
      const nested = autos[node.setlistId]?.root;
      if (nested) visit(nested, stepId ?? node.id, new Set(open).add(node.setlistId));
    } else innerNodes(node).forEach((child) => visit(child, stepId, open));
  };
  visit(root, null, new Set());
  return out;
}

/** what the auto layer draws beyond the plans themselves, rebuilt with the layer. */
export interface Scene {
  styles: StepStyles;
  markers: StepMarker[];
  start: StartSpot | null;
  /** leaf steps under the selected node. */
  selected: ReadonlySet<string>;
  /** leaf steps under the hovered node: under the pointer, or focused in the step list. */
  hovered: ReadonlySet<string>;
  /** while playback runs, the leaf steps under the playhead; every other step fades. Null otherwise. */
  running: ReadonlySet<string> | null;
  /** the waypoint command open in Waypoint commands, and the stretch a waypoint picker points at. */
  command: CommandFocus | null;
  runs: RunFootprints;
  /** steps the layer leaves out, such as a drive whose path is drawn by its own editor. */
  hidden?: ReadonlySet<string>;
  /** the drive-to steps' targets. One whose leg the preview drives shows as that route's last waypoint. */
  targets?: readonly ToTarget[];
  /** the route event under the pointer, whose chip shows in full, by key. */
  hoverEvent?: string | null;
  /**
   * the selected drive-to step's target shows its handles: the frame the
   * targets are in, the handle under the pointer and the one held, and the
   * heading a held arc is labelled with.
   */
  handles?: { alliance: AuthoringAlliance; geometry: AllianceGeometry; hot: TargetHandleHit["kind"] | null;
    held: TargetHandleHit["kind"] | null; headingRad?: number };
}

/**
 * what the field shows of the Waypoint commands list: the open command's
 * stretch of the route, ringed, and its point on the stretch for an at
 * command, and a stretch the pointer is over in a waypoint picker or on an
 * entry. Stretches count from 1, by the waypoint that ends them.
 */
interface CommandFocus {
  readonly open: { stepId: string; leg: number | null; at: number | null } | null;
  readonly hover: { stepId: string; leg: number } | null;
}

function commandFocus(st: ReturnType<typeof useAutoEditorStore.getState>, paths: Record<string, PathProject>): CommandFocus | null {
  const root = st.auto?.root;
  if (!root) return null;
  const legOf = (stepId: string, leg: string): number | null => {
    const step = findNode(root as SetlistNode, stepId);
    if (!step || !isRunStep(step)) return null;
    return leg.startsWith("index:") ? Number(leg.slice("index:".length)) : legNumber(runPath(step, paths), leg);
  };
  const step = st.selectedRunCommandId ? runCommandStep(root, st.selectedRunCommandId) : null;
  const entry = step?.commands?.find((candidate) => candidate.id === st.selectedRunCommandId);
  const open = step && entry ? {
    stepId: step.id, leg: entry.leg == null ? null : legOf(step.id, entry.leg),
    at: entry.phase === "at" && entry.at?.kind === "progress" ? entry.at.fraction : null,
  } : null;
  const hoverLeg = st.legHover ? legOf(st.legHover.stepId, st.legHover.leg) : null;
  const hover = st.legHover && hoverLeg != null ? { stepId: st.legHover.stepId, leg: hoverLeg } : null;
  return open || hover ? { open, hover } : null;
}

type Legs = ReturnType<typeof segmentExtensions>;
/** the footprints the auto's drive steps give their own runs (runFootprint.ts): each run's legs by its node, and each drive to a path's start by the path step. */
interface RunFootprints { legs: ReadonlyMap<string, Legs>; connectors: ReadonlyMap<string, RobotExtensionSpec> }
const NO_RUN_FOOTPRINTS: RunFootprints = { legs: new Map(), connectors: new Map() };

/** per-drive values the drives layer and the cursor robot both read, computed once per plan. */
type DriveDerived = { path: PathProject | undefined; effects: EffectMap; legs: Legs | undefined; extBySegment: Legs; wpIdx: number[] };
const driveCache = new WeakMap<PlanResult, DriveDerived>();
/** `legs`, a run's own footprint, stands in for the path's legs. */
function driveDerived(plan: PlanResult, path: PathProject | undefined, effects: EffectMap, legs?: Legs): DriveDerived {
  const hit = driveCache.get(plan);
  if (hit && hit.path === path && hit.effects === effects && hit.legs === legs) return hit;
  const next: DriveDerived = { path, effects, legs,
    extBySegment: legs ?? (path ? segmentExtensions(path.waypoints, effects) : []),
    wpIdx: path ? waypointSamples(plan, path.waypoints) : [] };
  driveCache.set(plan, next);
  return next;
}


/** what fixes a transform's mapping: its scale and where two field points land. */
function transformKey(t: FieldTransform): string {
  return [t.scale, ...t.fieldToPx(0, 0), ...t.fieldToPx(1, 1)].join(" ");
}

/** each plan's sample pixels under the transform they were made for. */
const routePxCache = new WeakMap<PlanResult, { key: string; px: Float64Array }>();
function routePxOf(plan: PlanResult, t: FieldTransform, key: string): Float64Array {
  const known = routePxCache.get(plan);
  if (known && known.key === key) return known.px;
  const px = routePixels(plan, t);
  routePxCache.set(plan, { key, px });
  return px;
}

function sameList(a: readonly unknown[], b: readonly unknown[]): boolean {
  return a.length === b.length && a.every((value, index) => Object.is(value, b[index]));
}

function sameBoxes(a: readonly Box[], b: readonly Box[]): boolean {
  return a.length === b.length && a.every((box, i) => box.x0 === b[i].x0 && box.y0 === b[i].y0 && box.x1 === b[i].x1 && box.y1 === b[i].y1);
}

/**
 * what one field's paints of the auto layer keep for the next: the route
 * points markers keep off, the markers' layout, and each drive's route
 * events. Each is used again while the inputs it was made from repeat, so a
 * paint for a hover or a selection lays out nothing it does not change.
 */
export interface AutoLayerCache {
  avoid: { plans: readonly PlanResult[]; key: string; points: (readonly [number, number])[] } | null;
  fan: { anchors: readonly (readonly [number, number])[]; spacing: number; avoid: readonly (readonly [number, number])[];
    obstacles: readonly Box[]; bounds: Box; layout: FanLayout } | null;
  events: { inputs: readonly unknown[]; list: { drive: DriveInterval; list: RouteEvent[] }[] } | null;
}

export function createAutoLayerCache(): AutoLayerCache {
  return { avoid: null, fan: null, events: null };
}

function distToPoly(px: number, py: number, pts: [number, number][], transform: FieldTransform): number {
  let best = Infinity;
  for (let i = 1; i < pts.length; i++) {
    const [ax, ay] = transform.fieldToPx(...pts[i - 1]), [bx, by] = transform.fieldToPx(...pts[i]);
    const dx = bx - ax, dy = by - ay;
    const len2 = dx * dx + dy * dy || 1;
    const t = Math.max(0, Math.min(1, ((px - ax) * dx + (py - ay) * dy) / len2));
    const d = Math.hypot(px - (ax + t * dx), py - (ay + t * dy));
    if (d < best) best = d;
  }
  return best;
}

/** path ids the auto drives, including through nested autos one level deep. */
function referencedPaths(root: SetlistNode, autos: Record<string, { root: SetlistNode }>, out = new Set<string>(), seen = new Set<string>()): Set<string> {
  if (isRunStep(root)) out.add(runPathId(root));
  else if (root.kind === "setlist" && !seen.has(root.setlistId)) {
    const r = autos[root.setlistId]?.root;
    if (r) referencedPaths(r, autos, out, new Set(seen).add(root.setlistId));
  } else if (root.kind === "group" || root.kind === "check") innerNodes(root).forEach((c) => referencedPaths(c, autos, out, seen));
  return out;
}

/** the footprint each drive step's own commands give its run, in the auto and the autos it runs. */
function runFootprints(root: SetlistNode | undefined, paths: Record<string, PathProject>, autos: Record<string, { root: SetlistNode }>,
  commands: Parameters<typeof buildNamedCommandLookup>[0], effects: EffectMap): RunFootprints {
  if (!root) return NO_RUN_FOOTPRINTS;
  const lookup = buildNamedCommandLookup(commands);
  const legs = new Map<string, Legs>(), connectors = new Map<string, RobotExtensionSpec>();
  for (const [id, step] of runSteps(root, (setlistId) => autos[setlistId]?.root)) {
    const own = runLegs(step, paths, lookup, effects);
    if (own) legs.set(id, own);
    const connecting = connectorExtension(step, lookup, effects);
    if (connecting) connectors.set(id, connecting);
  }
  return legs.size || connectors.size ? { legs, connectors } : NO_RUN_FOOTPRINTS;
}

function withAlpha(hex: string, alpha: number): string {
  const n = Number.parseInt(hex.slice(1), 16);
  return `rgba(${(n >> 16) & 255},${(n >> 8) & 255},${n & 255},${alpha})`;
}

function insidePolygon(px: number, py: number, poly: readonly [number, number][]): boolean {
  let hit = false;
  for (let i = 0, j = poly.length - 1; i < poly.length; j = i++) {
    const [xi, yi] = poly[i], [xj, yj] = poly[j];
    if ((yi > py) !== (yj > py) && px < (xj - xi) * (py - yi) / (yj - yi) + xi) hit = !hit;
  }
  return hit;
}

/**
 * the field points a connecting drive's line runs through: its planned route,
 * or for a turn in place an arc around the robot from the old heading to the
 * new one, `arcM` from the robot's center.
 */
function connectorPoints(c: ConnectorInterval & { plan: PlanResult }, arcM: number): [number, number][] {
  const pts: [number, number][] = [];
  const turn = turnsInPlace(c.connection);
  for (let j = 0; j < c.plan.count; j++) {
    const s = sampleAt(c.plan, j);
    pts.push(turn ? [s.x + arcM * Math.cos(s.heading), s.y + arcM * Math.sin(s.heading)] : [s.x, s.y]);
  }
  return pts;
}

/** the names the auto field's event chips read from Commands, and the pack's terrains. */
function autoEventNames(): RouteEventNames {
  const bindings = useBindingsStore.getState().bindings;
  const commands = buildNamedCommandLookup(bindings.commands).byId;
  const doc = selectActivePackDoc(usePackStore.getState());
  const view = doc ? packDocView(doc) : null;
  const shapes = view ? resolvedPackShapes(view) : [];
  return {
    command: (id) => commands[id]?.label ?? "a missing command",
    terrainCenters: (id) => shapes.filter((shape) => shape.id === id).flatMap((shape) => {
      const b = shapeBounds(shape.geom);
      return b ? [[(b.min[0] + b.max[0]) / 2, (b.min[1] + b.max[1]) / 2] as const] : [];
    }),
  };
}

/**
 * each drive's route events: its path's own, keyed under the drive's node, and
 * its step's own commands on the run, keyed `run:` and the command's id.
 */
function autoRouteEvents(st: ReturnType<typeof useAutoEditorStore.getState>, paths: Record<string, PathProject>, effects: EffectMap,
  scene: Scene, drives: readonly (readonly [DriveInterval, boolean])[]): { drive: DriveInterval; list: RouteEvent[] }[] {
  const root = st.auto?.root;
  if (!root || drives.length === 0) return [];
  const autos = useProjectStore.getState().autos;
  const steps = runSteps(root, (id) => autos[id]?.root);
  const names = autoEventNames();
  return drives.flatMap(([d, alternate]) => {
    const step = steps.get(d.nodeId);
    const path = paths[d.pathId];
    const wpIdx = driveDerived(d.plan, path, effects, scene.runs.legs.get(d.nodeId)).wpIdx;
    const own = path ? pathRouteEvents(path.waypoints, d.plan, wpIdx, visibleZoneRanges(path), chordFractions(path.waypoints), names,
      `${d.nodeId}/`, () => d.stepId) : [];
    // the step's own commands are edged in its color, so two that read alike on the field are told apart.
    const accent = scene.styles.byId.get(d.stepId)?.color;
    const run = step ? runRouteEvents(step.commands ?? [], d.plan, wpIdx, (entry) => legNumber(runPath(step, paths), entry.leg), names, "run:", d.stepId)
      .map((event) => accent ? { ...event, accent } : event) : [];
    const connector = !alternate && st.timeline.connectors.find((item) => item.routeNodeId === d.nodeId
      && item.plan && item.endS === d.startS);
    if (!connector || !connector.plan) return [{ drive: d, list: [...own, ...run] }];
    const joining: DriveInterval = { ...d, plan: connector.plan, startS: connector.startS, endS: connector.endS };
    const joiningEvents: RouteEvent[] = [];
    const onPath = run.flatMap((event) => {
      const interval = st.timeline.commands.find((command) => command.nodeId === d.nodeId && `run:${command.id}` === event.key
        && command.startS >= connector.startS && command.startS <= d.endS);
      if (!interval) return [event];
      const on = (drive: DriveInterval): RouteEvent[] => {
        const start = Math.max(interval.startS, drive.startS), end = Math.min(interval.endS, drive.endS);
        if (start > end || (drive === joining && start === joining.endS)) return [];
        return [{ ...event,
          from: fractionalIndexAtTime(drive.plan, start - drive.startS), to: fractionalIndexAtTime(drive.plan, end - drive.startS) }];
      };
      joiningEvents.push(...on(joining));
      return on(d);
    });
    return [{ drive: joining, list: joiningEvents }, { drive: d, list: [...own, ...onPath] }];
  });
}

/**
 * Draw the auto and return pointer hit targets. Drives use the path editor's
 * route line, waypoint dots, rotation markers and events (routeEventArt.ts) in
 * the step's color, with a robot outline in that color at every waypoint.
 * Connections are dashed lines in their step's color; the start robot, in its
 * route's color, has a corner flag in that color. Each step that does not
 * drive is its kind's icon where it starts, and the steps at one place share
 * one dark plate, in step order.
 * Nested drives use their parent step's color. The side of a Check the
 * preview does not follow has a faint dashed route and dots without robots.
 * Selection adds a white ring and hover a ring in the step's own color, and a
 * selected or hovered route draws wider. Every drive shows its step number in
 * a dot of its color on its route, and every command marker on its corner,
 * the cue that tells steps apart without color. An open
 * waypoint command highlights its mark and rings its stretch in white; a
 * waypoint picker rings its target in the path editor's teal. During
 * playback, steps outside the playhead fade.
 */
export function drawAutoLayer(ctx: CanvasRenderingContext2D, t: FieldTransform, st: ReturnType<typeof useAutoEditorStore.getState>,
  paths: Record<string, PathProject>, snap: RobotSnap, effects: EffectMap, team: string, accent: string,
  scene: Scene, dpr: number, W: number, H: number, cache: AutoLayerCache = createAutoLayerCache()): Hits {
  ctx.clearRect(0, 0, W, H);
  const tKey = transformKey(t);
  let { timeline } = st;
  const hidden = scene.hidden;
  if (hidden?.size) {
    const keep = <T extends { stepId: string }>(items: readonly T[]) => items.filter((item) => !hidden.has(item.stepId));
    timeline = { ...timeline, drives: keep(timeline.drives), connectors: keep(timeline.connectors),
      alternates: { drives: keep(timeline.alternates.drives), connectors: keep(timeline.alternates.connectors) } };
    scene = { ...scene, markers: keep(scene.markers), start: scene.start && hidden.has(scene.start.drive.stepId) ? null : scene.start };
  }
  const { styles, markers, start, selected, hovered, running } = scene;
  const faded = (id: string) => running != null && !running.has(id);
  const colorOf = (id: string) => styles.byId.get(id)?.color ?? NEUTRAL;
  const ring = (id: string) => selected.has(id) ? SELECTED_RING : hovered.has(id) ? hoverRingColor(colorOf(id)) : null;
  // faded steps paint first, and a selected or hovered step last.
  const layer = (id: string) => (faded(id) ? 0 : 1) + (ring(id) ? 2 : 0);
  const byLayer = <T extends { stepId: string }>(items: readonly T[]) => [...items].sort((a, b) => layer(a.stepId) - layer(b.stepId));
  const drives = byLayer(timeline.drives);
  // each drive's authored waypoints, or its plan's ends when its path is missing.
  const waypointsOf = (d: DriveInterval): readonly { x: number; y: number; heading?: unknown }[] => {
    const path = paths[d.pathId];
    return path?.waypoints.length ? path.waypoints : [sampleAt(d.plan, 0), sampleAt(d.plan, d.plan.count - 1)];
  };
  // a Setlist join: a drive's last waypoint where a later drive's first stands,
  // a hidden one's included. The drive that starts there draws the join's one
  // outline and dot, so the pointer there finds the drive whose outline shows.
  const firsts = st.timeline.drives.map((e) => [e, waypointsOf(e)[0]] as const);
  const joined = (d: DriveInterval, index: number, w: { x: number; y: number }) => index === waypointsOf(d).length - 1
    && index > 0 && firsts.some(([e, f]) => e !== d && e.startS >= d.endS && f != null && Math.hypot(f.x - w.x, f.y - w.y) < SAME_PLACE_M);
  // the drive the auto ends with, whose last outline marks its front from the plan even where the planner picks the heading.
  const finalDrive = st.timeline.drives.reduce<DriveInterval | null>((last, e) => last == null || e.endS >= last.endS ? e : last, null);
  const lines: Poly[] = [];
  const marks: Mark[] = [];
  const outlines: Pose[] = [];
  ctx.lineJoin = "round"; ctx.lineCap = "round";
  // a ring around a route `widthPx` wide: the ring's color outermost, then a dark gap, so a ring in the route's own color still reads.
  const ringRoute = (px: Float64Array, count: number, color: string, widthPx: number) => {
    drawRouteLine(ctx, px, count, dpr, color, widthPx + 2 * OUTLINE_PX + 2);
    drawRouteLine(ctx, px, count, dpr, CASING, widthPx + 2);
  };

  const reachM = Math.hypot(snap.driveLenM + snap.bumper.front + snap.bumper.back, snap.driveWidM + snap.bumper.left + snap.bumper.right) / 2;
  const arcM = reachM + TURN_ARC_GAP * dpr / t.scale;
  const routePx = new Map(drives.map((d) => [d, routePxOf(d.plan, t, tKey)]));
  drawRouteShades(ctx, drives.map((d) => ({ px: routePx.get(d)!, count: d.plan.count, alpha: faded(d.stepId) ? FADED_ROUTE : 1 })), dpr);
  // a Check's No side, under the rest: its drive to its path's start, then its path.
  for (const c of timeline.alternates.connectors) {
    if (!c.plan || c.plan.count < 2) continue;
    const pts = connectorPoints(c as ConnectorInterval & { plan: PlanResult }, arcM);
    const outline = ring(c.stepId);
    ctx.globalAlpha = (running ? FADED_ROUTE : 1) * ALTERNATE_ROUTE;
    ctx.setLineDash(CONNECTOR_DASH.map((v) => v * dpr));
    ctx.beginPath();
    pts.forEach(([x, y], j) => { const [px, py] = t.fieldToPx(x, y); if (j === 0) ctx.moveTo(px, py); else ctx.lineTo(px, py); });
    ctx.strokeStyle = outline ?? colorOf(c.stepId); ctx.lineWidth = 2 * dpr; ctx.stroke();
    ctx.setLineDash([]);
    lines.push({ id: c.stepId, pts: pts.filter((_, j) => j % 3 === 0 || j === pts.length - 1) });
  }
  for (const d of timeline.alternates.drives) {
    const outline = ring(d.stepId);
    const px = routePxOf(d.plan, t, tKey);
    ctx.globalAlpha = (running ? FADED_ROUTE : 1) * ALTERNATE_ROUTE;
    if (outline) ringRoute(px, d.plan.count, outline, LIT_ROUTE_PX);
    ctx.setLineDash(ALTERNATE_DOTS.map((v) => v * dpr));
    drawRouteLine(ctx, px, d.plan.count, dpr, colorOf(d.stepId), ROUTE_LINE_PX);
    ctx.setLineDash([]);
    const pts: [number, number][] = [];
    for (let j = 0; j < d.plan.count; j++) {
      if (j % 3 === 0 || j === d.plan.count - 1) { const s = sampleAt(d.plan, j); pts.push([s.x, s.y]); }
    }
    lines.push({ id: d.stepId, pts });
    const dotR = pointRadiusPx("waypoint", t, dpr);
    for (const w of waypointsOf(d)) {
      const [x, y] = t.fieldToPx(w.x, w.y);
      drawWaypointDot(ctx, x, y, dotR, colorOf(d.stepId));
      marks.push({ id: d.stepId, x: w.x, y: w.y, dx: 0, dy: 0, r: dotR });
    }
  }
  ctx.globalAlpha = 1;

  const connectors = byLayer(timeline.connectors
    .filter((c): c is ConnectorInterval & { plan: PlanResult } => c.plan != null && c.plan.count > 1));
  for (const c of connectors) {
    const outline = ring(c.stepId);
    const pts = connectorPoints(c, arcM);
    ctx.beginPath();
    pts.forEach(([x, y], j) => { const [px, py] = t.fieldToPx(x, y); if (j === 0) ctx.moveTo(px, py); else ctx.lineTo(px, py); });
    const width = (outline ? 3 : 2.5) * dpr;
    ctx.globalAlpha = faded(c.stepId) ? FADED_ROUTE : 1;
    ctx.setLineDash(CONNECTOR_DASH.map((v) => v * dpr));
    if (outline) { ctx.strokeStyle = outline; ctx.lineWidth = width + (2 * OUTLINE_PX + 3) * dpr; ctx.stroke(); }
    ctx.strokeStyle = CASING; ctx.lineWidth = width + (outline ? 3 : 2.5) * dpr; ctx.stroke();
    ctx.strokeStyle = colorOf(c.stepId); ctx.lineWidth = width; ctx.stroke();
    ctx.setLineDash([]);
    // an arrowhead where the drive arrives, so the direction reads without playback.
    const [ex, ey] = t.fieldToPx(...pts[pts.length - 1]);
    const [bx, by] = t.fieldToPx(...pts[Math.max(0, pts.length - 3)]);
    const angle = Math.atan2(ey - by, ex - bx), head = 7 * dpr;
    ctx.beginPath();
    ctx.moveTo(ex, ey);
    ctx.lineTo(ex - head * Math.cos(angle - 0.45), ey - head * Math.sin(angle - 0.45));
    ctx.lineTo(ex - head * Math.cos(angle + 0.45), ey - head * Math.sin(angle + 0.45));
    ctx.closePath();
    ctx.fillStyle = colorOf(c.stepId); ctx.fill();
    lines.push({ id: c.stepId, pts: pts.filter((_, j) => j % 3 === 0 || j === pts.length - 1) });
  }

  for (const d of drives) {
    const outline = ring(d.stepId);
    const px = routePx.get(d)!;
    ctx.globalAlpha = faded(d.stepId) ? FADED_ROUTE : 1;
    if (outline) ringRoute(px, d.plan.count, outline, LIT_ROUTE_PX);
    drawRouteLine(ctx, px, d.plan.count, dpr, colorOf(d.stepId), outline ? LIT_ROUTE_PX : ROUTE_LINE_PX);
    const pts: [number, number][] = [];
    for (let j = 0; j < d.plan.count; j++) {
      if (j % 3 === 0 || j === d.plan.count - 1) { const s = sampleAt(d.plan, j); pts.push([s.x, s.y]); }
    }
    lines.push({ id: d.stepId, pts });
  }

  for (const d of drives) {
    const color = colorOf(d.stepId);
    const path = paths[d.pathId];
    const { extBySegment, wpIdx } = driveDerived(d.plan, path, effects, scene.runs.legs.get(d.nodeId));
    const moduleAngles = swerveModuleAngleSamplerFor(d.plan, snap);
    const robots: WaypointRobot[] = [];
    const waypoints = waypointsOf(d);
    waypoints.forEach((waypoint, waypointIndex) => {
      // the start robot stands on the first waypoint of the drive the auto starts with.
      if ((waypointIndex === 0 && start?.drive === d) || joined(d, waypointIndex, waypoint)) return;
      const idx = wpIdx[waypointIndex] ?? (waypointIndex === 0 ? 0 : d.plan.count - 1);
      const headingRad = sampleAt(d.plan, idx).heading;
      // the path editor's rule: the front edge is marked except where the planner picks the heading.
      const front = waypointIndex === 0 || waypoint.heading !== "any" || (d === finalDrive && waypointIndex === waypoints.length - 1);
      robots.push({ x: waypoint.x, y: waypoint.y, headingRad, stroke: color, fill: withAlpha(color, 0.24), front,
        extension: extensionForSample(extBySegment, wpIdx, idx), moduleAngles: moduleAngles.at(idx, headingRad) });
    });
    outlines.push(...robots.map(({ x, y, headingRad }) => ({ x, y, headingRad })));
    drawWaypointRobots(ctx, t, robots, snap, team, accent, WAYPOINT_ROBOT_ALPHA * (faded(d.stepId) ? FADED_ROUTE : 1));
    // a differential drivetrain faces along its path and shows no rotation markers.
    if (path?.rotTargets?.length && useRobotStore.getState().config.drivetrainType !== "differential") {
      drawRotationMarkers(ctx, rotationMarkersForPlan(d.plan, path.waypoints, path.rotTargets), t, dpr, snap, team, accent);
    }
  }

  // a drive-to step with no leg to draw, its start unknown or its plan missing, still shows where it goes:
  // a robot outline at its target with the step's number, in the step's color. Each of the auto's own
  // targets takes a drag, whether its leg is drawn or not.
  const targetHits: Hits["targets"] = [];
  const legged = new Set([...timeline.drives, ...timeline.alternates.drives].map((d) => `${d.stepId}/${d.nodeId}`));
  const targetGrab = ringRadiusPx("waypoint", t, dpr) + 4 * dpr;
  for (const target of scene.targets ?? []) {
    if (hidden?.has(target.stepId)) continue;
    if (target.own) targetHits.push({ nodeId: target.nodeId, x: target.x, y: target.y, r: targetGrab });
    if (legged.has(`${target.stepId}/${target.nodeId}`)) continue;
    const color = colorOf(target.stepId), outline = ring(target.stepId);
    const alpha = faded(target.stepId) ? FADED_ROUTE : 1;
    drawWaypointRobots(ctx, t, [{ x: target.x, y: target.y, headingRad: target.headingRad ?? 0, stroke: color, fill: withAlpha(color, 0.24),
      front: target.headingRad != null }], snap, team, accent, WAYPOINT_ROBOT_ALPHA * alpha);
    outlines.push({ x: target.x, y: target.y, headingRad: target.headingRad ?? 0 });
    const [x, y] = t.fieldToPx(target.x, target.y);
    const r = pointRadiusPx("waypoint", t, dpr);
    ctx.globalAlpha = alpha;
    drawWaypointDot(ctx, x, y, r, color);
    if (outline) {
      ctx.beginPath(); ctx.arc(x, y, ringRadiusPx("waypoint", t, dpr), 0, Math.PI * 2);
      ctx.strokeStyle = outline; ctx.lineWidth = 2 * dpr; ctx.stroke();
    }
    const number = styles.byId.get(target.stepId)?.number;
    if (number != null) drawNumberDot(ctx, x + 12 * dpr, y - 12 * dpr, MARK_DOT * dpr / 2, number, color, dpr);
    ctx.globalAlpha = 1;
    marks.push({ id: target.stepId, x: target.x, y: target.y, dx: 0, dy: 0, r: targetGrab });
  }

  const startLit = running == null || (start != null && running.has(start.drive.stepId));
  // the start robot and its flag take the starting route's own color.
  const startColor = start ? colorOf(start.drive.stepId) : null;
  const startCorners = start ? drawStart(ctx, t, paths, snap, effects, team, accent, start, startColor!, startLit, scene.runs.legs.get(start.drive.nodeId)) : null;
  if (start) outlines.push({ x: start.x, y: start.y, headingRad: start.headingRad });
  const startBoxes: Box[] = [];
  const flag = startCorners ? startFlag(startCorners, dpr) : null;
  if (start && flag) {
    const [sx, sy] = t.fieldToPx(start.x, start.y), reach = reachM * t.scale;
    startBoxes.push({ x0: sx - reach, y0: sy - reach, x1: sx + reach, y1: sy + reach }, flag.box);
  }

  // the waypoint dots paint over the start robot, as the path editor's dots do.
  const dotR = pointRadiusPx("waypoint", t, dpr);
  for (const d of drives) {
    const outline = ring(d.stepId), color = colorOf(d.stepId);
    const alpha = faded(d.stepId) ? FADED_ROUTE : 1;
    ctx.globalAlpha = alpha;
    for (const [index, w] of waypointsOf(d).entries()) {
      if (joined(d, index, w)) continue;
      const [x, y] = t.fieldToPx(w.x, w.y);
      drawWaypointDot(ctx, x, y, dotR, color);
      if (outline) {
        ctx.beginPath(); ctx.arc(x, y, ringRadiusPx("waypoint", t, dpr), 0, Math.PI * 2);
        ctx.strokeStyle = outline; ctx.lineWidth = 2 * dpr; ctx.stroke();
      }
      marks.push({ id: d.stepId, x: w.x, y: w.y, dx: 0, dy: 0, r: dotR });
    }
  }

  // every drive shows its step number in a dot of its color on its route: the
  // route's middle, else the nearest share clear of waypoints, the start
  // robot, markers and other dots, else just beside the route where it covers
  // the least.
  const waypointBoxes = marks.map((m) => {
    const [x, y] = t.fieldToPx(m.x, m.y), r = m.r + 3 * dpr;
    return { x0: x - r, y0: y - r, x1: x + r, y1: y + r };
  });
  // a marker's own place, where the step that does not drive stands.
  const markerHalf = MARK * dpr / 2;
  const markerBoxes = markers.map((m) => {
    const [x, y] = t.fieldToPx(m.x, m.y);
    return { x0: x - markerHalf, y0: y - markerHalf, x1: x + markerHalf, y1: y + markerHalf };
  });
  const routeBadges: { stepId: string; number: number; x: number; y: number; box: Box; alternate: boolean }[] = [];
  const badgeHalf = ROUTE_DOT * dpr / 2;
  for (const [d, alternate] of [...drives.map((d) => [d, false] as const), ...timeline.alternates.drives.map((d) => [d, true] as const)]) {
    const number = styles.byId.get(d.stepId)?.number;
    if (number == null || d.plan.count < 2) continue;
    // covering a marker's place or another dot weighs more than covering a waypoint or the start robot, by area.
    const hard = [...markerBoxes, ...routeBadges.map((b) => b.box)], soft = [...waypointBoxes, ...startBoxes];
    const at = (x: number, y: number, extra: number) => {
      const box = { x0: x - badgeHalf, y0: y - badgeHalf, x1: x + badgeHalf, y1: y + badgeHalf };
      const cost = 3 * hard.reduce((sum, other) => sum + overlapArea(box, other), 0) + soft.reduce((sum, other) => sum + overlapArea(box, other), 0);
      return { x, y, box, cost: cost > 0 ? cost + extra : extra };
    };
    // on the route at each share; where every share covers something, also just beside the route.
    const share = (value: number) => {
      const j = Math.round(value * (d.plan.count - 1));
      const [x, y] = t.fieldToPx(sampleAt(d.plan, j).x, sampleAt(d.plan, j).y);
      const [ax, ay] = t.fieldToPx(sampleAt(d.plan, Math.max(0, j - 1)).x, sampleAt(d.plan, Math.max(0, j - 1)).y);
      const [bx, by] = t.fieldToPx(sampleAt(d.plan, Math.min(d.plan.count - 1, j + 1)).x, sampleAt(d.plan, Math.min(d.plan.count - 1, j + 1)).y);
      const len = Math.hypot(bx - ax, by - ay) || 1, off = badgeHalf + 12 * dpr;
      return { on: at(x, y, 0), beside: [at(x - (by - ay) / len * off, y + (bx - ax) / len * off, 1), at(x + (by - ay) / len * off, y - (bx - ax) / len * off, 1)] };
    };
    const shares = ROUTE_DOT_AT.map(share);
    const onRoute = shares.map((s) => s.on).reduce((a, b) => b.cost < a.cost ? b : a);
    const best = onRoute.cost === 0 ? onRoute : [onRoute, ...shares.flatMap((s) => s.beside)].reduce((a, b) => b.cost < a.cost ? b : a);
    routeBadges.push({ stepId: d.stepId, number, alternate, x: best.x, y: best.y, box: best.box });
  }
  const routeBadgeBoxes = routeBadges.map((b) => b.box);

  // the field's box, px: event chips stay inside it, and markers overhang it by at most half a marker.
  const [ax, ay] = t.fieldToPx(t.minX, t.minY), [bx, by] = t.fieldToPx(t.maxX, t.maxY);
  const field: Box = { x0: Math.min(ax, bx), y0: Math.min(ay, by), x1: Math.max(ax, bx), y1: Math.max(ay, by) };

  // what happens along each drive: its path's own commands, holds, end
  // conditions, crossings and speed zones, and the step's own waypoint commands.
  // A chip shows for the selected or hovered step, and for the event under the
  // pointer; the rest keep their ticks and bands.
  const alternateSteps = new Set(timeline.alternates.drives.map((d) => d.stepId));
  const openCommand = st.selectedRunCommandId ? `run:${st.selectedRunCommandId}` : null;
  const eventDrives = [...drives.map((d) => [d, false] as const), ...timeline.alternates.drives.map((d) => [d, true] as const)];
  const bindings = useBindingsStore.getState().bindings;
  const eventInputs = [st.auto?.root, useProjectStore.getState().autos, paths, effects, scene.styles, scene.runs, bindings,
    selectActivePackDoc(usePackStore.getState()),
    ...timeline.connectors.flatMap((c) => [c.routeNodeId, c.plan, c.startS, c.endS]),
    ...timeline.commands.flatMap((c) => [c.nodeId, c.id, c.startS, c.endS]),
    ...eventDrives.flatMap(([d, alternate]) => [d.nodeId, d.stepId, d.pathId, d.plan, d.startS, d.endS, alternate])];
  if (!cache.events || !sameList(cache.events.inputs, eventInputs)) {
    cache.events = { inputs: eventInputs, list: autoRouteEvents(st, paths, effects, scene, eventDrives) };
  }
  const events = cache.events.list;
  ctx.font = eventChipFont(dpr);
  const eventMarks: EventMark[] = [];
  const chips: Box[] = [];
  for (const { drive, list } of events) {
    eventMarks.push(...layoutRouteEvents(list, drive.plan, t, {
      dpr, bounds: field, placed: chips, textWidth: (text) => ctx.measureText(text).width,
      avoid: [...waypointBoxes, ...startBoxes, ...routeBadgeBoxes],
      full: (event) => selected.has(event.owner) || hovered.has(event.owner) || event.key === scene.hoverEvent || event.key === openCommand,
      // a band only on the selected step's route; an unselected step's stretches are ticks at their starts.
      band: (event) => selected.has(event.owner) || event.key === openCommand,
    }));
  }
  drawEventMarks(ctx, eventMarks, {
    dpr, selected: new Set(openCommand ? [openCommand] : []), hovered: scene.hoverEvent ?? null,
    alpha: (mark) => alternateSteps.has(mark.owner) ? (running ? FADED_ROUTE : 1) * ALTERNATE_ROUTE : faded(mark.owner) ? FADED_ROUTE : 1,
  });

  for (const b of routeBadges) {
    ctx.globalAlpha = b.alternate ? (running ? FADED_ROUTE : 1) * ALTERNATE_ROUTE : faded(b.stepId) ? FADED_ROUTE : 1;
    drawNumberDot(ctx, b.x, b.y, badgeHalf, b.number, colorOf(b.stepId), dpr);
    const [fx, fy] = t.pxToField(b.x, b.y);
    marks.push({ id: b.stepId, x: fx, y: fy, dx: 0, dy: 0, r: badgeHalf + 2 * dpr });
  }
  ctx.globalAlpha = 1;

  // the open waypoint command's stretch and point, and a stretch a picker points at, over the routes.
  const command = scene.command;
  const drivesOf = (stepId: string) => [...timeline.drives, ...timeline.alternates.drives].filter((d) => d.stepId === stepId);
  const litLeg = (d: DriveInterval, leg: number, ringColor: string) => {
    const { wpIdx } = driveDerived(d.plan, paths[d.pathId], effects, scene.runs.legs.get(d.nodeId));
    const from = wpIdx[leg - 1], to = wpIdx[leg];
    if (from == null || to == null || to <= from) return;
    ctx.globalAlpha = 1;
    ctx.beginPath();
    for (let j = from; j <= to; j++) {
      const s = sampleAt(d.plan, j);
      const [x, y] = t.fieldToPx(s.x, s.y);
      if (j === from) ctx.moveTo(x, y); else ctx.lineTo(x, y);
    }
    ctx.strokeStyle = ringColor; ctx.lineWidth = (LIT_ROUTE_PX + 2 * OUTLINE_PX + 2) * dpr; ctx.stroke();
    ctx.strokeStyle = colorOf(d.stepId); ctx.lineWidth = LIT_ROUTE_PX * dpr; ctx.stroke();
  };
  // a leg a leg picker points at: the path editor's rotation-target hover colour.
  if (command?.hover) for (const d of drivesOf(command.hover.stepId)) litLeg(d, command.hover.leg, activeTheme().colors.rotation);
  // the open command's own mark is lit among the event marks.
  if (command?.open?.leg != null) {
    const { stepId, leg } = command.open;
    for (const d of drivesOf(stepId)) litLeg(d, leg, SELECTED_RING);
  }

  if (flag) {
    ctx.globalAlpha = startLit ? 1 : 0.5;
    drawStartFlag(ctx, flag, startColor!, dpr);
  }

  // the markers of the steps that do not drive keep off the start robot and
  // its flag, the number dots, the chips, the waypoint dots and the routes. Steps whose places
  // come within a marker of each other share one plate, their icons in step order.
  const anchors = markers.map((m) => t.fieldToPx(m.x, m.y));
  const routePlans = [...timeline.drives, ...connectors].map((d) => d.plan);
  if (!cache.avoid || cache.avoid.key !== tKey || !sameList(cache.avoid.plans, routePlans)) {
    const points: (readonly [number, number])[] = [];
    for (const plan of routePlans) {
      const px = routePxOf(plan, t, tKey);
      for (let j = 0; j < plan.count; j++) points.push([px[2 * j], px[2 * j + 1]]);
    }
    cache.avoid = { plans: routePlans, key: tKey, points };
  }
  // a moved plate stays on the field, overhanging its edge by at most half a marker.
  const overhang = MARK / 2 * dpr;
  const bounds: Box = {
    x0: Math.max(0, field.x0 - overhang), y0: Math.max(0, field.y0 - overhang),
    x1: Math.min(W, field.x1 + overhang), y1: Math.min(H, field.y1 + overhang),
  };
  const spacing = MARK * dpr;
  const avoid = cache.avoid.points;
  const obstacles = [...startBoxes, ...routeBadgeBoxes, ...chips, ...waypointBoxes];
  const knownFan = cache.fan;
  const fan = knownFan && knownFan.spacing === spacing && sameBoxes([knownFan.bounds], [bounds])
    && (knownFan.avoid === avoid || (knownFan.avoid.length === avoid.length && knownFan.avoid.every(([x, y], i) => x === avoid[i][0] && y === avoid[i][1])))
    && knownFan.anchors.length === anchors.length && knownFan.anchors.every(([x, y], i) => x === anchors[i][0] && y === anchors[i][1])
    && sameBoxes(knownFan.obstacles, obstacles)
    ? knownFan.layout
    : fanOut(anchors, spacing, { maxCols: MARKER_ROW, avoid, obstacles, bounds });
  if (fan !== knownFan?.layout) cache.fan = { anchors, spacing, avoid, obstacles, bounds, layout: fan };
  ctx.strokeStyle = "#e2e8f0"; ctx.fillStyle = "#e2e8f0"; ctx.lineWidth = 1.5 * dpr;
  for (const cluster of fan.clusters) {
    if (!cluster.leader) continue;
    ctx.globalAlpha = cluster.members.every((i) => faded(markers[i].stepId)) ? FADED_MARK : 1;
    const [x1, y1, x2, y2] = cluster.leader;
    ctx.beginPath(); ctx.moveTo(x1, y1); ctx.lineTo(x2, y2); ctx.stroke();
    ctx.beginPath(); ctx.arc(x1, y1, 3 * dpr, 0, Math.PI * 2); ctx.fill();
  }
  const inset = 1 * dpr;
  for (const cluster of fan.clusters) {
    const { box } = cluster;
    ctx.globalAlpha = cluster.members.every((i) => faded(markers[i].stepId)) ? FADED_MARK : 1;
    drawMarkerPlate(ctx, { x0: box.x0 + inset, y0: box.y0 + inset, x1: box.x1 - inset, y1: box.y1 - inset }, dpr);
  }
  for (const [i, m] of markers.entries()) {
    const { anchor, dx, dy } = fan.items[i];
    const cx = anchors[anchor][0] + dx, cy = anchors[anchor][1] + dy;
    const outline = ring(m.stepId);
    ctx.globalAlpha = faded(m.stepId) ? FADED_MARK : 1;
    if (outline) drawIconRing(ctx, cx, cy, spacing / 2 - 2 * dpr, outline, dpr);
    drawStepIcon(ctx, m.kind, cx, cy, MARK_ICON * dpr, m.color, dpr);
    // a command's step number in a dot on its marker's top right corner, as a drive's sits on its route.
    if (m.kind === "command") drawNumberDot(ctx, cx + spacing / 2, cy - spacing / 2, MARK_DOT * dpr / 2, m.number, m.color, dpr);
    marks.push({ id: m.stepId, x: markers[anchor].x, y: markers[anchor].y, dx, dy, r: spacing / 2 });
  }
  ctx.globalAlpha = 1;
  // the selected drive-to step's target shows a waypoint's handles over everything else.
  const shown = scene.handles;
  const handles = shown ? targetHandles(st, scene.targets ?? [], paths, shown.alliance, shown.geometry, shown.held == null) : null;
  if (shown && handles && !hidden?.has(handles.nodeId)) drawTargetHandles(ctx, handles, t, dpr, snap, accent, shown.hot, shown.held, shown.headingRad);
  return { lines, marks, events: eventMarks, outlines, targets: targetHits, handles,
    start: start ? { x: start.x, y: start.y, headingRad: start.headingRad, ...footprintOf(snap) } : null };
}

const CONTEXT_STATE = ["fillStyle", "strokeStyle", "lineWidth", "lineCap", "lineJoin", "miterLimit", "lineDashOffset", "globalAlpha",
  "globalCompositeOperation", "font", "textAlign", "textBaseline", "direction", "imageSmoothingEnabled", "imageSmoothingQuality",
  "shadowBlur", "shadowColor", "shadowOffsetX", "shadowOffsetY", "filter", "letterSpacing", "wordSpacing", "fontKerning"] as const;

/** give `to` the drawing state `from` has: its styles, line dash and transform. */
function copyContextState(from: CanvasRenderingContext2D, to: CanvasRenderingContext2D): void {
  const source = from as unknown as Record<string, unknown>, target = to as unknown as Record<string, unknown>;
  for (const prop of CONTEXT_STATE) if (prop in source && target[prop] !== source[prop]) target[prop] = source[prop];
  to.setLineDash(from.getLineDash());
  if (typeof from.getTransform === "function") to.setTransform(from.getTransform());
}

const overlapArea = (a: Box, b: Box) => Math.max(0, Math.min(a.x1, b.x1) - Math.max(a.x0, b.x0)) * Math.max(0, Math.min(a.y1, b.y1) - Math.max(a.y0, b.y0));

/** the start robot in `color`, its route's. Returns its footprint's corners, px. */
function drawStart(ctx: CanvasRenderingContext2D, t: FieldTransform, paths: Record<string, PathProject>, snap: RobotSnap, effects: EffectMap, team: string, accent: string,
  start: StartSpot, color: string, bright: boolean, legs: Legs | undefined): [number, number][] {
  const [sx, sy] = t.fieldToPx(start.x, start.y);
  const d = start.drive;
  const { extBySegment, wpIdx } = driveDerived(d.plan, paths[d.pathId], effects, legs);
  const extension = extensionForSample(extBySegment, wpIdx, 0);
  const moduleAngles = swerveModuleAngleSamplerFor(d.plan, snap).at(0, start.headingRad);
  ctx.globalAlpha = bright ? 1 : 0.5;
  robotArtDraw(ctx, sx, sy, t.scale, start.headingRad, snap, {
    team, accent, view: "footprint", chassisStroke: color, chassisFill: withAlpha(color, 0.16), front: true, extension, moduleAngles,
  });
  return footprintCorners(t, start, footprintOf(snap));
}


/** where the auto begins: the first path's start. */
export interface StartFrame { firstPathId: string | undefined }

/** the open auto's field drawing inputs that come from the stores rather than from the frame. */
export interface AutoSceneInputs {
  auto: AutoProject | null;
  /** the alliance the preview runs every path for. */
  alliance: AuthoringAlliance;
  pack: GamePack | null;
  /** every path in the preview's alliance frame. */
  paths: Record<string, PathProject>;
  startFrame: StartFrame;
  /** the drive-to steps' targets, in the preview's alliance frame. */
  targets: readonly ToTarget[];
}

/** what the open auto's field draws from, as AutoCanvas reads it. */
export function useAutoSceneInputs(): AutoSceneInputs {
  const auto = useAutoEditorStore((state) => state.auto);
  const savedPaths = useProjectStore((state) => state.paths);
  const livePaths = useAutoEditorStore((state) => state.livePaths);
  const playing = useAutoEditorStore((state) => state.playing);
  // each drive-to step's leg is a path of its own, made for the preview (toStep.ts).
  const toPaths = useAutoEditorStore((state) => state.toPaths);
  const authoredPaths = useMemo(() => {
    const live = playing ? [] : [...livePaths].filter(([id]) => savedPaths[id] != null);
    return live.length || toPaths.size ? { ...savedPaths, ...Object.fromEntries(live), ...Object.fromEntries(toPaths) } : savedPaths;
  }, [savedPaths, livePaths, playing, toPaths]);
  const autos = useProjectStore((state) => state.autos);
  const packDoc = usePackStore(selectActivePackDoc);
  const pack = useMemo(() => packDoc ? packDocView(packDoc) : null, [packDoc]);
  const alliance = useMemo(() => auto ? autoPreviewAlliance(auto.root, {
    pathById: (id) => authoredPaths[id], setlistRoot: (id) => autos[id]?.root,
  }) : "blue", [auto, authoredPaths, autos]);
  const paths = useMemo(() => Object.fromEntries(Object.entries(authoredPaths)
    .map(([id, path]) => [id, pathInAlliance(path, alliance, pack ?? path)])), [authoredPaths, alliance, pack]);
  // the start robot stands at the first path's start, where the auto begins.
  const startFrame = useMemo((): StartFrame => {
    if (!auto) return { firstPathId: undefined };
    const lookups = { pathById: (id: string) => authoredPaths[id], setlistRoot: (id: string) => autos[id]?.root };
    // an auto whose first drive is a drive-to step starts wherever the robot is, and has no start robot.
    const first = [...runSteps(auto.root, lookups.setlistRoot).values()][0];
    return { firstPathId: first?.kind === "to" ? undefined : firstAutoPath(auto.root, lookups)?.id };
  }, [auto, authoredPaths, autos]);
  const targets = useMemo(() => auto ? toTargets(auto.root, autos, alliance,
    pack ?? NO_PACK_FIELD) : [], [auto, autos, alliance, pack]);
  return useMemo(() => ({ auto, alliance, pack, paths, startFrame, targets }), [auto, alliance, pack, paths, startFrame, targets]);
}

/** where the steps sit on the field. */
export interface AutoLayout {
  styles: StepStyles;
  start: StartSpot | null;
  markers: StepMarker[];
  bars: readonly LaneBar[];
}

/**
 * the step styles, the start robot and the step markers for the auto the
 * editor holds, from its plans and timeline. AutoCanvas rebuilds it when the
 * auto, its plans or its start change, not on playback or selection frames.
 */
export function autoLayout(st: ReturnType<typeof useAutoEditorStore.getState>, paths: Record<string, PathProject>,
  autos: Record<string, { root: SetlistNode }>, frame: StartFrame): AutoLayout {
  const root = st.auto?.root;
  const styles = root
    ? autoStepStyles(root, { pathById: (id) => paths[id], setlistRoot: (id) => autos[id]?.root }, activeTheme())
    : { byId: new Map(), order: [] };
  const start = startSpot(frame.firstPathId, st.timeline.drives);
  const estimates = commandEstimates(useBindingsStore.getState().bindings.commands);
  const schedule = root ? scheduleLanes(root, laneLook(st.plans, st.connections, (id) => autos[id]?.root, st.branchPreview, estimates)) : null;
  return { styles, start, markers: schedule ? stepMarkers(schedule, st.timeline, styles, start) : [], bars: schedule?.bars ?? [] };
}

let layoutMemo: { inputs: readonly unknown[]; layout: AutoLayout } | null = null;

/** autoLayout, made again only when the auto, its plans, its timeline or what it draws from change. */
export function autoLayoutOf(st: ReturnType<typeof useAutoEditorStore.getState>, paths: Record<string, PathProject>,
  autos: Record<string, { root: SetlistNode }>, frame: StartFrame, theme: unknown): AutoLayout {
  const inputs = [st.auto, st.plans, st.connections, st.timeline, st.branchPreview, paths, autos, frame, theme, useBindingsStore.getState().bindings.commands];
  if (!layoutMemo || !sameList(layoutMemo.inputs, inputs)) layoutMemo = { inputs, layout: autoLayout(st, paths, autos, frame) };
  return layoutMemo.layout;
}

/** the auto layer's accent, which the cursor robot and waypoint robots share. */

/**
 * paint the auto the editor holds as AutoCanvas paints it, without selection,
 * hover or playback, leaving out the `hidden` steps: a layer under another
 * view of the same field.
 */
/** the dark shade under each route, drawn before any route so none darkens another. */
export function drawRouteShades(ctx: CanvasRenderingContext2D, routes: readonly { px: Float64Array; count: number; alpha: number }[], dpr: number) {
  for (const { px, count, alpha } of routes) {
    ctx.globalAlpha = alpha;
    drawRouteLine(ctx, px, count, dpr, ROUTE_SHADE, ROUTE_LINE_PX + 2 * ROUTE_SHADE_PX);
  }
  ctx.globalAlpha = 1;
}

export function paintAutoScene(ctx: CanvasRenderingContext2D, t: FieldTransform, inputs: AutoSceneInputs,
  hidden: ReadonlySet<string>, dpr: number, width: number, height: number, cache?: AutoLayerCache): void {
  const st = useAutoEditorStore.getState();
  const rc = useRobotStore.getState().config;
  const commands = useBindingsStore.getState().bindings.commands;
  const effects = buildEffectMap(commands, rc.extensions ?? []);
  const autos = useProjectStore.getState().autos;
  const layout = autoLayoutOf(st, inputs.paths, autos, inputs.startFrame, activeTheme());
  const scene: Scene = { styles: layout.styles, markers: layout.markers, start: layout.start, selected: new Set(), hovered: new Set(),
    running: null, command: null,
    runs: runFootprints(st.auto?.root, inputs.paths, autos, commands, effects), hidden, targets: inputs.targets };
  drawAutoLayer(ctx, t, st, inputs.paths, robotArtParse(rc), effects, useSettingsStore.getState().team, activeTheme().colors.selection, scene, dpr, width, height, cache);
}

/**
 * CanvasStage underlay for an auto during path editing. Draw all steps except
 * `hidden` at `opacity`, over full-strength route shades for visibility against
 * field game pieces. Rebuild when the auto, drawing inputs or visible routes,
 * markers or start robot change. Hidden-step plan changes reuse the layer.
 * Compare `hidden` by identity.
 */
export function useAutoUnderlay(hidden: ReadonlySet<string>, opacity: number): CanvasUnderlay {
  const inputs = useAutoSceneInputs();
  // the plans and connecting drives reach the layer through the timeline.
  const timeline = useAutoEditorStore((state) => state.timeline);
  const command = useAutoEditorStore((state) => state.selectedRunCommandId);
  const autos = useProjectStore((state) => state.autos);
  const saved = useProjectStore((state) => state.paths);
  const robot = useRobotStore((state) => state.config);
  const bindings = useBindingsStore((state) => state.bindings);
  const team = useSettingsStore((state) => state.team);
  const layout = autoLayoutOf(useAutoEditorStore.getState(), inputs.paths, autos, inputs.startFrame, activeTheme());
  const shown = (item: { stepId: string }) => !hidden.has(item.stepId);
  const start = layout.start && shown(layout.start.drive) ? layout.start : null;
  // the step styles come from the auto, its paths and the theme, which `inputs` and the field's own theme key cover.
  const key = [hidden, opacity, inputs, command, autos, saved, robot, bindings, team,
    ...[...timeline.drives, ...timeline.alternates.drives].filter(shown).flatMap((d) => [d.stepId, d.nodeId, d.pathId, d.plan]),
    ...[...timeline.connectors, ...timeline.alternates.connectors].filter(shown).flatMap((c) => [c.stepId, c.routeNodeId, c.connection, c.plan]),
    ...layout.markers.filter(shown).flatMap((m) => [m.stepId, m.kind, m.number, m.color, m.x, m.y]),
    ...(start ? [start.x, start.y, start.headingRad, start.drive.plan, start.drive.nodeId, start.drive.pathId] : [null])];
  const last = useRef<{ key: unknown[]; underlay: CanvasUnderlay } | null>(null);
  const [cache] = useState(createAutoLayerCache);
  if (!last.current || !sameList(last.current.key, key)) {
    last.current = { key, underlay: {
      opacity,
      draw: (ctx: CanvasRenderingContext2D, t: FieldTransform, dpr: number, width: number, height: number) =>
        paintAutoScene(ctx, t, inputs, hidden, dpr, width, height, cache),
      shade: (ctx: CanvasRenderingContext2D, t: FieldTransform, dpr: number) => {
        const key = transformKey(t);
        drawRouteShades(ctx, useAutoEditorStore.getState().timeline.drives
          .filter(shown).map((d) => ({ px: routePxOf(d.plan, t, key), count: d.plan.count, alpha: 1 })), dpr);
      },
    } };
  }
  return last.current.underlay;
}

// the whole auto on the field. Step numbers, colors, selection and hover are
// shared with the step list and the timeline.
export function AutoCanvas({ viewSession }: { viewSession?: FieldViewSession } = {}) {
  const ref = useRef<HTMLCanvasElement>(null);
  const fieldRef = useRef<HTMLCanvasElement>(null);
  const { auto, alliance, pack, paths, startFrame, targets } = useAutoSceneInputs();
  const targetsRef = useRef(targets);
  targetsRef.current = targets;
  const autos = useProjectStore((state) => state.autos);
  const timelineDrives = useAutoEditorStore((state) => state.timeline.drives);
  const timelineConnectors = useAutoEditorStore((state) => state.timeline.connectors);
  const timelineAlternates = useAutoEditorStore((state) => state.timeline.alternates);
  const pathsRef = useRef(paths);
  pathsRef.current = paths;
  const packRef = useRef(pack);
  packRef.current = pack;
  const allianceRef = useRef(alliance);
  allianceRef.current = alliance;
  const firstPath = timelineDrives[0] ? paths[timelineDrives[0].pathId] : Object.values(paths)[0];
  const startFrameRef = useRef(startFrame);
  startFrameRef.current = startFrame;
  const points = useMemo(() => {
    const referenced = auto ? referencedPaths(auto.root, autos) : new Set<string>();
    const result = [...referenced].flatMap((id) => paths[id]?.waypoints ?? []).map(({ x, y }) => ({ x, y }));
    result.push(...targets.map(({ x, y }) => ({ x, y })));
    for (const drive of [...timelineDrives, ...timelineConnectors, ...timelineAlternates.drives, ...timelineAlternates.connectors]) {
      if (!drive.plan) continue;
      for (let index = 0; index < drive.plan.count; index += 1) {
        const { x, y } = sampleAt(drive.plan, index);
        result.push({ x, y });
      }
    }
    return result;
  }, [auto, autos, paths, targets, timelineDrives, timelineConnectors, timelineAlternates]);
  const packFrame = useMemo(() => fieldFrame(pack), [pack]);
  const view = useFieldView(ref, {
    documentKey: auto?.id ?? null, session: viewSession,
    fieldLen: pack?.fieldLen ?? firstPath?.fieldLen ?? 16.541, fieldWid: pack?.fieldWid ?? firstPath?.fieldWid ?? 8.069,
    origin: packFrame.origin, blueEnd: packFrame.blueEnd, alliance, points, marginY: barMargin,
  });
  const { getTransform } = view;
  const hits = useRef<Hits>({ lines: [], marks: [], start: null, events: [], outlines: [], targets: [], handles: null });
  // the route event under the pointer, whose chip shows in full.
  const hoverEvent = useRef<string | null>(null);
  // the handle of the selected drive-to target under the pointer, and the one a drag holds.
  const hotHandle = useRef<TargetHandleHit["kind"] | null>(null);
  const heldHandle = useRef<TargetHandleHit["kind"] | null>(null);

  useEffect(() => {
    hits.current = { lines: [], marks: [], start: null, events: [], outlines: [], targets: [], handles: null };
    hoverEvent.current = null;
  }, [auto?.id]);
  useEffect(() => {
    const canvas = ref.current!;
    const ctx = canvas.getContext("2d")!;
    const field = createFieldLayer(fieldRef.current!);
    const framePlayer = createPlaybackFramePlayer();
    const playbackInputs: { timeline: unknown; seek: unknown; auto: unknown; alliance: unknown } = { timeline: undefined, seek: undefined, auto: undefined, alliance: undefined };
    const motion = window.matchMedia?.("(prefers-reduced-motion: reduce)");
    let flashes: CommandFlash[] = [];
    let flashInputs: { timeline: unknown; commands: unknown; theme: unknown } | null = null;
    // the drives layer holds the whole auto: routes, waypoint robots and dots,
    // rotation markers, the start robot and its flag, and step markers. It is
    // repainted when one of its inputs changes and copied 1:1 into each frame,
    // so a playback frame draws only the cursor robot above it. The layer it
    // showed before is kept with the inputs it was painted from: a change back
    // to that picture, such as a hover ending, swaps the two layers and paints nothing.
    let drivesLayer = document.createElement("canvas");
    let drivesCtx = drivesLayer.getContext("2d")!;
    let previous: { layer: HTMLCanvasElement; ctx: CanvasRenderingContext2D; inputs: unknown[]; hits: Hits } | null = null;
    const layerCache = createAutoLayerCache();
    let drivesRendered: unknown[] = [];
    // the visible canvas is the drives layer and the cursor robot over it,
    // painted again when one of them changes.
    let drivesChanged = false;
    let shownRendered: unknown[] = [];
    let raf = 0;
    let rendered: unknown[] = [];
    let resizeVersion = 0;
    let effectsFor: { commands: unknown; rc: unknown; effects: EffectMap } | null = null;
    let runsFor: unknown[] = [];
    let runs = NO_RUN_FOOTPRINTS;
    // where the steps sit on the field: rebuilt when the auto, its plans or its
    // start change, not on playback or selection frames.
    let layoutFor: unknown[] = [];
    let layout: AutoLayout | null = null;
    const resize = () => {
      const dpr = window.devicePixelRatio || 1;
      const r = canvas.getBoundingClientRect();
      canvas.width = Math.max(1, Math.round(r.width * dpr));
      canvas.height = Math.max(1, Math.round(r.height * dpr));
      resizeVersion++; field.invalidate();
    };
    const stopObserving = observeCanvasSize(canvas, resize);
    canvas.addEventListener("contextrestored", resize);

    const draw = (now: number) => {
      let elapsedFrom = advanceAutoPlayback(now);
      const st = useAutoEditorStore.getState();
      if (playbackInputs.timeline !== st.timeline || playbackInputs.seek !== st.seekVersion
        || playbackInputs.auto !== st.auto?.id || playbackInputs.alliance !== allianceRef.current) {
        framePlayer.reset(); elapsedFrom = undefined;
        playbackInputs.timeline = st.timeline; playbackInputs.seek = st.seekVersion;
        playbackInputs.auto = st.auto?.id; playbackInputs.alliance = allianceRef.current;
      }
      const dpr = window.devicePixelRatio || 1;
      const paths = pathsRef.current;
      const firstDrive = st.timeline.drives[0];
      const anyPath = firstDrive ? paths[firstDrive.pathId] : Object.values(paths)[0];
      const fieldLen = packRef.current?.fieldLen ?? anyPath?.fieldLen ?? 16.541;
      const fieldWid = packRef.current?.fieldWid ?? anyPath?.fieldWid ?? 8.069;
      const t = getTransform();

      const robotConfig = useRobotStore.getState().config;
      const settings = useSettingsStore.getState();
      const commands = useBindingsStore.getState().bindings.commands;
      // the field's art dims while any route is drawn over it.
      const fieldChanged = field.draw(canvas.width, canvas.height, t, fieldLen, fieldWid, dpr, st.timeline.drives.length > 0);
      const autos = useProjectStore.getState().autos;
      const frame = startFrameRef.current;
      const sensors = useBindingsStore.getState().bindings.sensors;
      const theme = activeTheme();
      if (!flashInputs || flashInputs.timeline !== st.timeline || flashInputs.commands !== commands || flashInputs.theme !== theme) {
        flashInputs = { timeline: st.timeline, commands, theme };
        flashes = commandFlashes(st.timeline, commands, theme);
      }
      const reduced = motion?.matches ?? false;
      if (framePlayer.needsSample(st.timeline, flashes, st.cursorS, st.playing, reduced)) {
        framePlayer.sample(st.timeline, flashes, st.cursorS, st.playing, now, reduced, elapsedFrom);
      }
      const playback = framePlayer.frame;
      const { flash } = playback;
      const inputs = [st, targetsRef.current, flash.alpha, flash.color, paths, robotConfig, settings, commands, sensors, autos, frame, hoverEvent.current,
        hotHandle.current, heldHandle.current, allianceRef.current, packRef.current,
        theme, resizeVersion, canvas.width, canvas.height, dpr, t.scale, ...t.fieldToPx(0, 0)];
      if (!fieldChanged && inputs.every((value, index) => Object.is(value, rendered[index]))) {
        raf = requestAnimationFrame(draw);
        return;
      }
      rendered = inputs;
      const W = canvas.width, H = canvas.height;

      const { timeline, cursorS, selectedNodeId, hoverNodeId, focusedNodeId } = st;
      const snap = robotArtParse(robotConfig);
      if (!effectsFor || effectsFor.commands !== commands || effectsFor.rc !== robotConfig) {
        effectsFor = { commands, rc: robotConfig, effects: buildEffectMap(commands, robotConfig.extensions ?? []) };
      }
      const effects = effectsFor.effects;
      const runInputs = [st.auto, paths, autos, commands, effects];
      if (!runInputs.every((value, index) => Object.is(value, runsFor[index]))) {
        runsFor = runInputs;
        runs = runFootprints(st.auto?.root, paths, autos, commands, effects);
      }
      const team = settings.team;
      const accent = theme.colors.selection;

      const root = st.auto?.root;
      const layoutInputs = [st.auto, st.plans, st.connections, timeline, paths, autos, frame, theme];
      if (!layout || !layoutInputs.every((value, index) => Object.is(value, layoutFor[index]))) {
        layoutFor = layoutInputs;
        layout = autoLayout(st, paths, autos, frame);
      }

      // while playback runs, the steps under the playhead stay lit and the rest
      // fade. The layer redraws when that set of steps changes, not every frame.
      const running = st.playing
        ? layout.bars.filter((b) => !b.alternative && cursorS >= b.startS && cursorS < b.endS).map((b) => b.nodeId).join("\n")
        : null;
      const focus = commandFocus(st, paths);
      const focusKey = focus ? JSON.stringify(focus) : null;
      const drivesInputs = [layout, targetsRef.current, theme, selectedNodeId, hoverNodeId, focusedNodeId, running, snap, effects, runs, team, focusKey,
        hoverEvent.current, sensors, st.selectedRunCommandId,
        hotHandle.current, heldHandle.current, allianceRef.current, packRef.current, st.codeBlocked, st.playing, paths,
        resizeVersion, W, H, dpr, t.scale, ...t.fieldToPx(0, 0)];
      const same = (a: unknown[], b: unknown[]) => a.length === b.length && a.every((value, index) => Object.is(value, b[index]));
      if (!same(drivesInputs, drivesRendered) && previous && same(drivesInputs, previous.inputs)) {
        const shown = { layer: drivesLayer, ctx: drivesCtx, inputs: drivesRendered, hits: hits.current };
        ({ layer: drivesLayer, ctx: drivesCtx, inputs: drivesRendered, hits: hits.current } = previous);
        previous = shown;
        drivesChanged = true;
      } else if (!same(drivesInputs, drivesRendered)) {
        if (drivesRendered.length > 0) {
          // keep what is shown and paint into the layer kept before it, from the
          // context state the shown layer's paint left, as a layer painted over again starts.
          const kept = previous ?? (() => { const layer = document.createElement("canvas"); return { layer, ctx: layer.getContext("2d")!, inputs: [], hits: hits.current }; })();
          previous = { layer: drivesLayer, ctx: drivesCtx, inputs: drivesRendered, hits: hits.current };
          const resized = drivesLayer.width !== W || drivesLayer.height !== H;
          kept.layer.width = W; kept.layer.height = H;
          if (!resized) copyContextState(drivesCtx, kept.ctx);
          drivesLayer = kept.layer; drivesCtx = kept.ctx;
        }
        drivesRendered = drivesInputs;
        if (drivesLayer.width !== W) drivesLayer.width = W;
        if (drivesLayer.height !== H) drivesLayer.height = H;
        const scene: Scene = {
          styles: layout.styles, markers: layout.markers, start: layout.start,
          // the step whose waypoint command is open is ringed as a selected step is.
          selected: stepsUnder(root, [selectedNodeId, focus?.open?.stepId ?? null]),
          hovered: stepsUnder(root, [hoverNodeId, focusedNodeId]),
          running: running == null ? null : new Set(running.split("\n")),
          command: focus,
          runs,
          hoverEvent: hoverEvent.current,
          targets: targetsRef.current,
          handles: { alliance: allianceRef.current, geometry: packRef.current ?? NO_PACK_FIELD, hot: hotHandle.current, held: heldHandle.current,
            headingRad: heldHandle.current === "rotation" ? heldHeading() : undefined },
        };
        hits.current = drawAutoLayer(drivesCtx, t, st, paths, snap, effects, team, accent, scene, dpr, W, H, layerCache);
        drivesChanged = true;
      }
      const cursorInputs = [timeline, cursorS, st.playing, flash.alpha, flash.color, hits.current.outlines, snap, effects, runs, team, accent, theme, paths];
      // setting a canvas's size clears it even at the same size, so each resize paints every pixel again.
      const sizeInputs = [resizeVersion, W, H, dpr, t.scale, ...t.fieldToPx(0, 0)];
      const whole = shownRendered.length === 0 || !sizeInputs.every((value, index) => Object.is(value, shownRendered[index]));
      const cursorSame = !whole && cursorInputs.every((value, index) => Object.is(value, shownRendered[sizeInputs.length + index]));
      if (!whole && cursorSame && !drivesChanged) {
        raf = requestAnimationFrame(draw);
        return;
      }
      shownRendered = [...sizeInputs, ...cursorInputs];
      drivesChanged = false;
      ctx.clearRect(0, 0, W, H);
      ctx.drawImage(drivesLayer, 0, 0);
      ctx.globalAlpha = 1;

      // a connecting drive sorts before the path drive that starts where it ends.
      const driveAt = (tS: number) => {
        let active: DriveInterval | (ConnectorInterval & { plan: PlanResult }) | null = null;
        const runs = [...timeline.connectors.filter((c): c is ConnectorInterval & { plan: PlanResult } => c.plan != null), ...timeline.drives]
          .sort((a, b) => a.startS - b.startS);
        for (const d of runs) {
          if (tS >= d.startS && tS < d.endS) return d;
          if (d.startS <= tS) active = d;
        }
        return active;
      };
      const cursorPose = playback.pose;
      const parked = playbackRobotParked({ playing: st.playing, cursorS, totalS: timeline.totalS, pose: cursorPose,
        outlines: hits.current.outlines, flashAlpha: flash.alpha });
      const pose = parked ? null : cursorPose;
      if (pose) {
        const [rpx, rpy] = t.fieldToPx(pose.x, pose.y);
        const activeDrive = driveAt(cursorS);
        const localT = activeDrive ? Math.max(0, Math.min(activeDrive.endS - activeDrive.startS, cursorS - activeDrive.startS)) : 0;
        const idx = activeDrive ? sampleIndexAtTime(activeDrive.plan, localT) : 0;
        // a connecting drive follows no authored path: it shows only what the run's own commands extend.
        const pathDrive = activeDrive && "pathId" in activeDrive ? activeDrive : null;
        const active = pathDrive ? driveDerived(pathDrive.plan, paths[pathDrive.pathId], effects, runs.legs.get(pathDrive.nodeId)) : null;
        const connecting = activeDrive && "connection" in activeDrive ? runs.connectors.get(activeDrive.routeNodeId) ?? null : null;
        robotArtDraw(ctx, rpx, rpy, t.scale, pose.headingRad, snap, {
          team, accent, view: "footprint", chassisStroke: accent, chassisFill: rgba(accent, 0.14), front: true, commandFlash: flash,
          extension: active ? extensionForSample(active.extBySegment, active.wpIdx, idx) : connecting,
          moduleAngles: activeDrive ? swerveModuleAngleSamplerFor(activeDrive.plan, snap).at(idx, pose.headingRad) : undefined,
        });
      }
      raf = requestAnimationFrame(draw);
    };
    raf = requestAnimationFrame(draw);
    return () => {
      cancelAnimationFrame(raf); stopObserving(); field.dispose();
      drivesLayer.width = 0; drivesLayer.height = 0;
      if (previous) { previous.layer.width = 0; previous.layer.height = 0; }
      canvas.removeEventListener("contextrestored", resize);
    };
  }, [getTransform]);

  /** the step under the pointer, the route event there, and whether the pointer is over the start robot or its flag. */
  const hitAt = (e: React.PointerEvent | React.MouseEvent): { step: string | null; start: boolean; event?: string } => {
    const canvas = ref.current; if (!canvas) return { step: null, start: false };
    const r = canvas.getBoundingClientRect();
    const dpr = window.devicePixelRatio || 1;
    const transform = getTransform();
    const px = (e.clientX - r.left) * dpr, py = (e.clientY - r.top) * dpr;
    // a chip paints over everything under it; a tick or band only where no marker or dot is.
    const eventMark = hitEventMark(hits.current.events, px, py, 4 * dpr);
    if (eventMark?.chip) return { step: eventMark.owner, start: false, event: eventMark.keys[0] };
    const spot = hits.current.start;
    const corners = spot ? footprintCorners(transform, spot, spot) : null;
    const box = corners ? startFlag(corners, dpr).box : null;
    const start = corners != null && box != null
      && (insidePolygon(px, py, corners) || (px >= box.x0 && px <= box.x1 && py >= box.y0 && py <= box.y1));
    // markers and waypoint dots paint over the routes, so they win a click on both.
    for (let i = hits.current.marks.length - 1; i >= 0; i--) {
      const m = hits.current.marks[i];
      const [mx, my] = transform.fieldToPx(m.x, m.y);
      if (Math.hypot(px - (mx + m.dx), py - (my + m.dy)) <= m.r) return { step: m.id, start };
    }
    if (eventMark) return { step: eventMark.owner, start, event: eventMark.keys[0] };
    const tol = HIT_PX * dpr;
    let best: { d: number; hit: string | null } = { d: tol, hit: null };
    for (const p of hits.current.lines) { const d = distToPoly(px, py, p.pts, transform); if (d < best.d) best = { d, hit: p.id }; }
    return { step: best.hit, start };
  };

  /** the drive-to target under the pointer, which a drag moves; none while the code holds edits or playback runs. */
  const targetAt = (e: React.PointerEvent | React.MouseEvent): Hits["targets"][number] | null => {
    const canvas = ref.current;
    const st = useAutoEditorStore.getState();
    if (!canvas || st.codeBlocked || st.playing) return null;
    const r = canvas.getBoundingClientRect();
    const dpr = window.devicePixelRatio || 1;
    const transform = getTransform();
    const px = (e.clientX - r.left) * dpr, py = (e.clientY - r.top) * dpr;
    for (let i = hits.current.targets.length - 1; i >= 0; i--) {
      const target = hits.current.targets[i];
      const [x, y] = transform.fieldToPx(target.x, target.y);
      if (Math.hypot(px - x, py - y) <= target.r) return target;
    }
    return null;
  };
  /** a pointer event's place on the canvas, in backing-store px. */
  const pointerPx = (e: React.PointerEvent | React.MouseEvent, canvas: HTMLCanvasElement): [number, number] => {
    const r = canvas.getBoundingClientRect();
    const dpr = window.devicePixelRatio || 1;
    return [(e.clientX - r.left) * dpr, (e.clientY - r.top) * dpr];
  };
  /** the handle of the selected drive-to target under the pointer; none while the code holds edits or playback runs. */
  const handleAt = (e: React.PointerEvent | React.MouseEvent): { handles: TargetHandles; hit: TargetHandleHit } | null => {
    const canvas = ref.current;
    const st = useAutoEditorStore.getState();
    const handles = hits.current.handles;
    if (!canvas || !handles || st.codeBlocked || st.playing) return null;
    const [px, py] = pointerPx(e, canvas);
    const hit = targetHandleAt(handles, getTransform(), px, py, window.devicePixelRatio || 1, robotArtParse(useRobotStore.getState().config));
    return hit ? { handles, hit } : null;
  };
  const geometry = (): AllianceGeometry => packRef.current ?? NO_PACK_FIELD;
  /** the drive-to step `nodeId` as the open auto holds it. */
  const toStep = (nodeId: string) => {
    const root = useAutoEditorStore.getState().auto?.root;
    const node = root ? findNode(root as SetlistNode, nodeId) : null;
    return node?.kind === "to" ? node : null;
  };
  /** the authored heading of the target whose arc is held, which the arc is labelled with. */
  const heldHeading = (): number | undefined => {
    const held = drag.current;
    return held?.kind === "rotation" ? toStep(held.nodeId)?.headingRad : undefined;
  };
  /**
   * put a target's position or heading where a drag has it. A target linked
   * to a saved waypoint moves the waypoint, and everything on it with it.
   */
  const place = (nodeId: string, patch: { x?: number; y?: number; headingRad?: number }) => {
    const poseId = toStep(nodeId)?.poseId;
    const pose = poseId ? usePoseStore.getState().poses[poseId] : undefined;
    if (pose?.kind === "waypoint") usePoseStore.getState().updatePose(pose.id, patch);
    else useAutoEditorStore.getState().updateTyped(nodeId, { kind: "to", ...patch }, true);
  };
  // a press on a drive-to step's target drags it: the step is selected, and the target follows the
  // pointer inside the field, stored in the blue alliance's frame as it is authored. A press on the
  // selected target's arc turns it, and one on its bias handle shapes the curve there, as a path
  // waypoint's handles do. One drag is one undo step, and Escape puts back what a handle held.
  type TargetDrag = { nodeId: string; pointerId: number; fromX: number; fromY: number; moved: boolean } & (
    | { kind: "move" }
    | { kind: "rotation"; gesture: RotationDrag; original: number | undefined }
    | { kind: "bias"; center: { x: number; y: number }; offset: { x: number; y: number }; original: Bias | undefined });
  const drag = useRef<TargetDrag | null>(null);
  // the press selected its step already: the click that ends it would pick whatever else lies under
  // the pointer, nothing where a handle was let go, or a path's waypoint on the same saved waypoint.
  const handleClick = useRef(false);
  const onDown = (e: React.PointerEvent<HTMLCanvasElement>) => {
    if (e.button !== 0) return;
    handleClick.current = false;
    const held = { pointerId: e.pointerId, fromX: e.clientX, fromY: e.clientY, moved: false };
    const store = useAutoEditorStore.getState();
    const handle = handleAt(e);
    if (handle) {
      const { handles, hit } = handle;
      const at = getTransform().pxToField(...pointerPx(e, e.currentTarget));
      const step = toStep(handles.nodeId);
      drag.current = hit.kind === "rotation"
        ? { ...held, nodeId: handles.nodeId, kind: "rotation", gesture: startRotationDrag(handles.pose, e.pointerId, at), original: step?.headingRad }
        : { ...held, nodeId: handles.nodeId, kind: "bias", center: { x: handles.pose.x, y: handles.pose.y }, original: step?.bias,
          offset: grabOffset(handles.pose, handles.bias!.bias, TARGET_BIAS_END, { x: at[0], y: at[1] }) };
      heldHandle.current = hit.kind;
      handleClick.current = true;
      e.currentTarget.setPointerCapture?.(e.pointerId);
      store.settleTyping();
      return;
    }
    const target = targetAt(e);
    if (!target) return;
    drag.current = { ...held, nodeId: target.nodeId, kind: "move" };
    handleClick.current = true;
    e.currentTarget.setPointerCapture?.(e.pointerId);
    store.settleTyping();
    store.selectNode(target.nodeId);
  };
  const dragTo = (e: React.PointerEvent<HTMLCanvasElement>, held: TargetDrag) => {
    const transform = getTransform();
    const dpr = window.devicePixelRatio || 1;
    const [fx, fy] = transform.pxToField(...pointerPx(e, e.currentTarget));
    if (held.kind === "rotation") {
      moveRotationDrag(held.gesture, [fx, fy], transform.scale / dpr, e.shiftKey);
      if (!held.gesture.moved) return;
      held.moved = true;
      place(held.nodeId, { headingRad: headingInAlliance(held.gesture.headingRad, allianceRef.current, "blue", geometry()) });
      return;
    }
    if (!held.moved && Math.hypot(e.clientX - held.fromX, e.clientY - held.fromY) < 3) return;
    held.moved = true;
    if (held.kind === "bias") {
      const bias = draggedBias(held.center, TARGET_BIAS_END, { x: fx, y: fy }, held.offset, { snap: e.shiftKey });
      useAutoEditorStore.getState().updateTyped(held.nodeId,
        { kind: "to", bias: { ...bias, dirRad: headingInAlliance(bias.dirRad, allianceRef.current, "blue", geometry()) } }, true);
      return;
    }
    const inField = { x: Math.max(transform.minX, Math.min(transform.maxX, fx)), y: Math.max(transform.minY, Math.min(transform.maxY, fy)) };
    const blue = pointInAlliance(inField, allianceRef.current, "blue", geometry());
    place(held.nodeId, { x: blue.x, y: blue.y });
  };
  const release = (canvas: HTMLCanvasElement, pointerId: number) => {
    drag.current = null;
    heldHandle.current = null;
    canvas.releasePointerCapture?.(pointerId);
    useAutoEditorStore.getState().settleTyping();
  };
  const onUp = (e: React.PointerEvent<HTMLCanvasElement>) => {
    if (drag.current?.pointerId === e.pointerId) release(e.currentTarget, e.pointerId);
  };
  // Escape ends a held handle's drag and puts the heading or the bias back as the press found it.
  useEffect(() => {
    const onKey = (e: KeyboardEvent) => {
      const held = drag.current;
      const canvas = ref.current;
      if (e.key !== "Escape" || !held || held.kind === "move" || !canvas) return;
      e.preventDefault();
      if (held.moved && held.kind === "rotation") {
        if (toStep(held.nodeId)?.poseId && held.original != null) place(held.nodeId, { headingRad: held.original });
        else useAutoEditorStore.getState().updateTyped(held.nodeId, { kind: "to", headingRad: held.original }, true);
      }
      if (held.moved && held.kind === "bias") useAutoEditorStore.getState().updateTyped(held.nodeId, { kind: "to", bias: held.original }, true);
      release(canvas, held.pointerId);
    };
    window.addEventListener("keydown", onKey);
    return () => window.removeEventListener("keydown", onKey);
  }, []);

  const onMove = (e: React.PointerEvent<HTMLCanvasElement>) => {
    if (drag.current) {
      if (drag.current.pointerId === e.pointerId) dragTo(e, drag.current);
      e.currentTarget.style.cursor = "grabbing";
      return;
    }
    const { step, start, event } = hitAt(e);
    const handle = handleAt(e);
    const target = handle ? null : targetAt(e);
    hoverEvent.current = handle ? null : event ?? null;
    hotHandle.current = handle?.hit.kind ?? null;
    useAutoEditorStore.getState().setHover(handle ? handle.handles.nodeId : target?.nodeId ?? step);
    e.currentTarget.style.cursor = handle || target ? "grab" : step ? "pointer" : "default";
    e.currentTarget.title = handle ? handle.hit.kind === "bias" ? biasHint(!handle.hit.ghost) : rotationHint()
      : target ? "Drag to move this drive's target" : start ? "Start" : "";
  };
  const onLeave = (e: React.PointerEvent<HTMLCanvasElement>) => {
    hoverEvent.current = null;
    hotHandle.current = null;
    useAutoEditorStore.getState().setHover(null);
    e.currentTarget.title = "";
  };
  const onClick = (e: React.MouseEvent<HTMLCanvasElement>) => {
    if (handleClick.current) { handleClick.current = false; return; }
    const { step, event } = hitAt(e);
    // a step's own command opens in its Waypoint commands; any other event selects its step.
    if (event?.startsWith("run:")) { useAutoEditorStore.getState().selectRunCommand(event.slice("run:".length), true); return; }
    useAutoEditorStore.getState().selectNode(step);
  };
  // a double-click on a set bias handle clears the bias, as it does on a path waypoint's.
  const onDoubleClick = (e: React.MouseEvent<HTMLCanvasElement>) => {
    const handle = handleAt(e);
    if (handle?.hit.kind === "bias" && !handle.hit.ghost) useAutoEditorStore.getState().updateTyped(handle.handles.nodeId, { kind: "to", bias: undefined });
  };

  return <FieldViewport view={view} canvasRef={ref} fieldRef={fieldRef} fieldKey={<FieldKey />} getTransform={getTransform}
    documentKey={auto?.id ?? null} fitLabel="Fit auto"
    canvasProps={{ "data-testid": "auto-canvas", "aria-label": "Auto field", onPointerDown: onDown, onPointerMove: onMove, onPointerUp: onUp,
      onPointerCancel: onUp, onPointerLeave: onLeave, onClick, onDoubleClick }} />;
}
