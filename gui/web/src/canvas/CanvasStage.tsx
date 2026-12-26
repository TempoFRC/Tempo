import { practiceRealm } from "../workspace/activity";
import { packDocView, selectActivePack, selectActivePackDoc, usePackStore, type GamePack, type PackDoc } from "../features/packs/packStore";
import { placeItemAt, routeSpotAt } from "../features/paths/pathItems";
import { addDrawnZone, sameZoneRef, shapedZones, speedZoneLegs, writeSpeedLegs, writeZoneShape, zoneShape, type ShapedZoneRef } from "../features/paths/zoneEdits";
import { addWaypointAfterSelection } from "../features/paths/WaypointList";
import { useBindingsStore } from "../features/bindings/bindingsStore";
import { useCallback, useEffect, useMemo, useRef } from "react";
import { observeCanvasSize } from "./view/observeCanvasSize";
import { MIN_AIM_WINDOW, currentEditorPlanStamp, useEditorStore, type ConstraintZone, type Waypoint, type RotTarget, type RotationTargetMarker } from "../features/paths/pathEditorStore";
import { sampleAt } from "./path/trajectory";
import { speedColor } from "./colors";
import { activeTheme } from "../features/colors/colorStore";
import { rgba, type Theme } from "../features/colors/theme";
import { commandFlashes, type CommandFlash } from "./path/commandFlash";
import { buildPathTimeline, type AutoTimeline } from "../features/autos/playbackTimeline";
import { createPlaybackClock, createPlaybackFramePlayer } from "./path/playback";
import { usePlaybackPrefs } from "../components/playback/playbackPrefs";
import type { FieldTransform } from "./view/transform";
import { fieldFrame } from "./view/fieldFrame";
import { pathTransform, usePathAllianceView, viewHeading, viewMoves } from "./view/allianceView";
import { coordinateOrigin, pointInAlliance, type AuthoringAlliance } from "../planner/allianceFrame";
import { useFieldView, type FieldViewSession } from "./view/useFieldView";
import { FieldViewport } from "./view/FieldViewport";
import { hitTestWaypoint, hitTestSegment, hitTestRoute, hitTestRotMarker } from "./input/hitTest";
import { resolvePointerDown, type Hits } from "./input/interaction";
import { pointRadiusPx, hitRadiusPx, ringRadiusPx } from "./input/canvasMetrics";
import { snapToCandidates, shouldSnap, type SnapGuide } from "./input/snap";
import { useRobotStore } from "../features/robot/robotStore";
import { useSettingsStore } from "../features/settings/settingsStore";
import { parse as robotArtParse, draw as robotArtDraw } from "./robot/robotArt";
import { sampleIndexAtTime, swerveModuleAngleSamplerFor, type SwerveModuleAngleSampler } from "./robot/swervePreview";
import { chordFractions } from "../features/paths/heading";
import { visibleZoneRanges } from "../features/paths/pathLimits";
import { createFieldLayer } from "./field/fieldLayer";
import { chordPlan, pathRouteEvents, runRouteEvents, type RouteEvent, type RouteEventNames } from "./path/routeEvents";
import { legNumber } from "../features/autos/runCommands";
import type { RunCommand } from "../features/autos/tree";
import { buildNamedCommandLookup } from "../features/bindings/commandLookup";
import { drawEventMarks, eventChipFont, fieldBoxPx, hitEventMark, layoutRouteEvents, type EventMark } from "./path/routeEventArt";
import { drawStartFlag, footprintCorners, footprintOf, startFlag } from "./path/startFlag";
import { resolvedPackShapes } from "../features/packs/resolveShapes";
import { shapeBounds } from "../features/packs/geometry";
import { PathFieldKey } from "../features/paths/PathFieldKey";
import type { Box } from "./autoStepMarkers";
import { drawRotationMarkers, hitTestAimWindow, lockMarkerAtPoint, rotationMarkersForPlan, rotationTargetAtPoint, type AimWindowEnd } from "./path/rotationMarkers";
import { isLockMarker } from "../features/paths/rotationLocks";
import { waypointSamples } from "../planner/waypointTiming";
import { extensionForSample, segmentExtensions } from "./robot/extensionPreview";
import { buildEffectMap, type EffectMap } from "../features/bindings/extensionResolve";
import type { RobotSnap } from "./robot/robotArt";
import type { Bias, RobotExtensionSpec } from "../features/paths/pathEditorStore";
import type { PlanResult } from "../planner/types";
import { drawRotationHandle, hitRotationHandle, moveRotationDrag, rotationHandleDistance, rotatedAim, rotationChanged, rotationHandle, startRotationDrag,
  rotationHint, type RotationDrag, type RotationPose } from "./input/rotationHandle";
import { waypointHeading } from "./path/waypointHeading";
import { drawPathRegions } from "./path/pathRegions";
import { drawPointRing, drawRouteLine, drawWaypointDot, drawWaypointRobots, routePixels, type WaypointRobot } from "./path/routeArt";
import { drawSnapGuides } from "./input/snapGuides";
import { cancelsDrag } from "../features/keybinds/keybindStore";
import { biasHandleAt, biasHandleWins, biasHint, biasUnusedAt, drawBiasHandles, type BiasHandleEnd } from "./input/biasHandle";
import { biasHandleEnds, biasSideUse, biasUseText, handleBias } from "../features/paths/bias";
import { draggedBias, grabOffset } from "./input/biasDrag";
import { DRAG_SLOP, bandGripAt, bandGrips, draggedLegs, draggedShape, drawMoveGrip, drawSquareGrip, drawZoneGrips, gripAt, gripCursor, gripHint,
  samePart, spannedRect, speedHint, type SpeedPart, type ZonePart, type ZoneShape } from "./input/zoneDrag";

/**
 * the waypoint in hand, or one end of a waypoint's bias handles. A bias drag
 * never moves the waypoint, and opens its undo step at its first move, so a
 * press or a double-click that does not move adds none. `id` is the held
 * waypoint's, so a drag whose waypoint left its index lets go.
 */
type Drag = { kind: "wp"; index: number; id: string | undefined }
  | { kind: "bias"; index: number; id: string | undefined; end: BiasHandleEnd; moved: boolean; offset: { x: number; y: number }; ghost: Bias | null } | null;
/**
 * a rotation marker slid along its leg against the plan it was placed on: a
 * rotation target whole ("along"), or one end of an aim's window. The store
 * takes the new fractions when the pointer lifts.
 */
type MarkerDrag = {
  kind: "along" | "aim-start" | "aim-end";
  pointerId: number; pathId: string | null; original: RotTarget; at: number; until: number;
  /** the leg a dragged Lock or Key sits on, which it can leave past either end. */
  segment: number;
  plan: NonNullable<ReturnType<typeof useEditorStore.getState>["plan"]>; waypoints: Waypoint[];
};
/**
 * a zone in hand: one a zone tool draws from the press, a shaped zone moved
 * or resized by a grip, or a speed zone's legs. Its undo step opens at the
 * first move past DRAG_SLOP, so a press that does not move places the tool's
 * default zone or only selects.
 */
type ZoneDrag = { pointerId: number; pathId: string | null; pressPx: [number, number]; started: boolean;
  /** the avoid zones as the drag last left them: an avoid zone is held by its index, which another edit can move. */
  avoid: readonly unknown[] } & (
  | { kind: "draw"; tool: "avoid" | "keepIn" | "speed"; anchor: { x: number; y: number }; press: { x: number; y: number }; leg: number; keep: boolean;
      made: ShapedZoneRef | string | null }
  | { kind: "shape"; ref: ShapedZoneRef; part: ZonePart; original: ZoneShape; grab: { x: number; y: number } }
  | { kind: "speed"; id: string; part: SpeedPart; legs: [number, number]; pressLeg: number });
/** a zone grip under the pointer. */
type ZoneGrab = { kind: "shape"; ref: ShapedZoneRef; shape: ZoneShape; part: ZonePart } | { kind: "speed"; id: string; part: SpeedPart };
const sameGrab = (a: ZoneGrab | null, b: ZoneGrab | null) => a === b || (a != null && b != null && (a.kind === "shape"
  ? b.kind === "shape" && sameZoneRef(a.ref, b.ref) && samePart(a.part, b.part)
  : b.kind === "speed" && a.id === b.id && a.part === b.part));
const AIM_DRAG: Record<AimWindowEnd, MarkerDrag["kind"]> = { start: "aim-start", end: "aim-end" };
type RotationSelection = { pose: RotationPose } & (
  { kind: "wp"; index: number; original: Waypoint } | { kind: "rot"; original: RotationTargetMarker }
);

function rotationSelection(st: ReturnType<typeof useEditorStore.getState>): RotationSelection | null {
  if (st.selectedRot) {
    const original = st.rotTargets.find(r => r.id === st.selectedRot);
    const pose = rotMarkers(st).find(r => r.id === st.selectedRot);
    // an aim faces its point; it has no heading to turn.
    if (original?.kind === "angle" && pose) return { kind: "rot", original, pose };
    if (original?.kind === "aim") return null;
  }
  const w = st.selected != null ? st.waypoints[st.selected] : null;
  if (!w || st.selected == null) return null;
  return { kind: "wp", index: st.selected, original: w,
    pose: { x: w.x, y: w.y, headingRad: waypointHeading(st, st.selected) } };
}

/** the stroke of a waypoint's robot outline: the path start's, the path end's, or the planned route's between them. */
function waypointStroke(index: number, last: number, theme: Theme = activeTheme()): string {
  return index === 0 ? theme.colors.pathStart : index === last ? theme.colors.pathEnd : theme.colors.trajectory;
}

/** the stroke and fill of a waypoint's robot outline. */
function waypointColors(index: number, last: number, theme: Theme = activeTheme()): { stroke: string; fill: string } {
  const stroke = waypointStroke(index, last, theme);
  return { stroke, fill: rgba(stroke, index === 0 || index === last ? 0.28 : 0.24) };
}

/** a robot outline's stroke and fill in one color, as an auto draws the drive it edits. */
function ownColors(color: string): { stroke: string; fill: string } {
  return { stroke: color, fill: rgba(color, 0.24) };
}

/** waypoint-chord fraction at a plan-sample index (for the playback cursor's rotation). */
function fracAtSample(wpIdx: number[], frac: number[], sampleIdx: number): number {
  let seg = 1; while (seg < wpIdx.length - 1 && sampleIdx > (wpIdx[seg] ?? 0)) seg++;
  const i0 = wpIdx[seg - 1] ?? 0, i1 = wpIdx[seg] ?? sampleIdx;
  const local = i1 > i0 ? Math.max(0, Math.min(1, (sampleIdx - i0) / (i1 - i0))) : 1;
  return frac[seg - 1] + (frac[seg] - frac[seg - 1]) * local;
}


/** the names last made, with the pack and commands they were made from. */
let namedFrom: { pack: GamePack | null; commands: unknown; names: RouteEventNames } | null = null;

/** the names the path field's event chips read from Commands, and the pack's terrains, made once per pack and command list. */
function eventNames(pack: GamePack | null): RouteEventNames {
  const { commands } = useBindingsStore.getState().bindings;
  if (namedFrom?.pack !== pack || namedFrom.commands !== commands) namedFrom = { pack, commands, names: namesOf(pack, commands) };
  return namedFrom.names;
}

function namesOf(pack: GamePack | null, commands: ReturnType<typeof useBindingsStore.getState>["bindings"]["commands"]): RouteEventNames {
  const shapes = pack ? resolvedPackShapes(pack) : [];
  const byId = buildNamedCommandLookup(commands).byId;
  return {
    command: (id) => byId[id]?.label ?? "a missing command",
    terrainCenters: (id) => shapes.filter((shape) => shape.id === id).flatMap((shape) => {
      const b = shapeBounds(shape.geom);
      return b ? [[(b.min[0] + b.max[0]) / 2, (b.min[1] + b.max[1]) / 2] as const] : [];
    }),
  };
}

/** what a click on an event mark picks: the command, the zone, the terrain crossing, or the leg the event ends. */
function eventTarget(st: ReturnType<typeof useEditorStore.getState>, key: string):
  { kind: "command"; index: number; eventId: string } | { kind: "zone"; id: string }
  | { kind: "crossing"; waypointId: string; index: number } | { kind: "leg"; index: number } | null {
  if (key.startsWith("event:")) {
    const eventId = key.slice("event:".length);
    const index = st.waypoints.findIndex((w) => w.events?.some((e) => e.id === eventId));
    return index > 0 ? { kind: "command", index, eventId } : null;
  }
  if (key.startsWith("zone:")) return { kind: "zone", id: key.slice("zone:".length) };
  const [kind, legText, nText] = key.split(":");
  const leg = Number(legText);
  if (!Number.isInteger(leg) || leg <= 0) return null;
  // a crossing's key is `crossing:<leg>:<n>`, the n-th crossing of the waypoint that ends the leg.
  const waypointId = st.waypoints[leg]?.id;
  const index = Number(nText);
  if (kind === "crossing" && waypointId && Number.isInteger(index) && index >= 0 && index < (st.waypoints[leg].crossings?.length ?? 0)) {
    return { kind: "crossing", waypointId, index };
  }
  return { kind: "leg", index: leg };
}

/** the event key of a crossing addressed by its waypoint's id, or null when that waypoint is gone. */
function crossingKey(st: ReturnType<typeof useEditorStore.getState>, crossing: { waypointId: string; index: number }): string | null {
  const leg = st.waypoints.findIndex((w) => w.id === crossing.waypointId);
  return leg > 0 ? `crossing:${leg}:${crossing.index}` : null;
}

/** values every repaint and hit test derives from one plan: chord fractions, waypoint
 *  sample indices, the top speed, visible zones with the zone each segment falls in,
 *  per-segment extensions and the swerve module sampler. */
interface RouteDerived {
  plan: PlanResult; waypoints: Waypoint[]; constraintZones: ConstraintZone[]; robot: RobotSnap; effects: EffectMap;
  frac: number[]; wpIdx: number[]; maxSpeed: number; zones: ConstraintZone[];
  /** index into `zones` for segment i (ending at sample i), or -1 outside every zone. */
  zoneOfSegment: Int32Array;
  extBySegment: Array<RobotExtensionSpec | null>;
  moduleAngles: SwerveModuleAngleSampler;
}

function deriveRoute(plan: PlanResult, st: Pick<ReturnType<typeof useEditorStore.getState>, "waypoints" | "constraintZones">,
  robot: RobotSnap, effects: EffectMap): RouteDerived {
  const frac = chordFractions(st.waypoints);
  const wpIdx = waypointSamples(plan, st.waypoints);
  const zones = st.waypoints.length >= 2 ? visibleZoneRanges(st) : [];
  const zoneOfSegment = new Int32Array(plan.count).fill(-1);
  if (zones.length) {
    for (let i = 1; i < plan.count; i++) {
      const f = fracAtSample(wpIdx, frac, i);
      zoneOfSegment[i] = zones.findIndex((z) => f >= z.startT && f <= z.endT);
    }
  }
  let maxSpeed = 0;
  for (let i = 0; i < plan.count; i++) maxSpeed = Math.max(maxSpeed, plan.samples[i * plan.stride + 4]);
  return { plan, waypoints: st.waypoints, constraintZones: st.constraintZones, robot, effects, frac, wpIdx, maxSpeed, zones, zoneOfSegment,
    extBySegment: segmentExtensions(st.waypoints, effects), moduleAngles: swerveModuleAngleSamplerFor(plan, robot) };
}

/** the speed-zone band under the pointer: a plan segment inside a zone, within the band's half-width. */
function hitZoneBand(route: RouteDerived, t: FieldTransform, px: number, py: number, halfWidthPx: number): string | null {
  const { plan, zones, zoneOfSegment } = route;
  if (plan.count < 2 || zones.length === 0) return null;
  let best: string | null = null, bestD = halfWidthPx;
  for (let i = 1; i < plan.count; i++) {
    const zone = zoneOfSegment[i] < 0 ? null : zones[zoneOfSegment[i]];
    if (!zone) continue;
    const a = sampleAt(plan, i - 1), b = sampleAt(plan, i);
    const [ax, ay] = t.fieldToPx(a.x, a.y), [bx, by] = t.fieldToPx(b.x, b.y);
    const dx = bx - ax, dy = by - ay, len2 = dx * dx + dy * dy;
    const u = len2 === 0 ? 0 : Math.max(0, Math.min(1, ((px - ax) * dx + (py - ay) * dy) / len2));
    const d = Math.hypot(px - (ax + u * dx), py - (ay + u * dy));
    if (d <= bestD) { bestD = d; best = zone.id; }
  }
  return best;
}

/** field-space rotation markers placed within their authored waypoint time intervals.
 *  A differential drivetrain faces along its path, so it shows none. */
function rotMarkers(st: ReturnType<typeof useEditorStore.getState>) {
  return st.plan && !differentialRobot() ? rotationMarkersForPlan(st.plan, st.waypoints, st.rotTargets) : [];
}

const differentialRobot = () => useRobotStore.getState().config.drivetrainType === "differential";

/** the marker as the drag in progress places it. */
function draggedTarget(drag: MarkerDrag): RotTarget {
  if (drag.original.kind === "aim") return { ...drag.original, at: drag.at, until: drag.until };
  return { ...drag.original, at: drag.at, segment: drag.segment };
}

/** paint the static route: regions, speed line, the waypoint robots and the
 *  start flag when `flag` holds, in that order. `headingOverride` supplies a
 *  waypoint's in-flight rotation or a heading that awaits the next plan;
 *  `shown` turns a path heading the way `t` moves the path's points. With
 *  `routeColor` the line and the robots take that one color, the selected
 *  waypoint's robot the selection's, as an auto draws the drive it edits. */
function drawRouteLayer(ctx: CanvasRenderingContext2D, t: FieldTransform, st: ReturnType<typeof useEditorStore.getState>,
  routeData: RouteDerived | null, R: RobotSnap, team: string, accent: string, pack: GamePack | null, dpr: number, W: number, H: number,
  headingOverride: (index: number) => number | undefined, shown: (heading: number) => number, flag: boolean, routeColor: string | null = null) {
  ctx.clearRect(0, 0, W, H);
  drawPathRegions(ctx, t, st.avoidZones, st.waypoints, dpr, pack);
  if (!routeData) return;
  const { plan, wpIdx, maxSpeed, extBySegment, moduleAngles } = routeData;
  const samples = plan.samples, stride = plan.stride;
  const px = routePixels(plan, t);
  // color represents the core's planned speed, including leg and zone limits.
  // A speed zone's extent is a band beside the route (routeEventArt.ts).
  drawRouteLine(ctx, px, plan.count, dpr, routeColor
    ?? ((i) => speedColor((samples[(i - 1) * stride + 4] + samples[i * stride + 4]) / 2, maxSpeed || 1)));

  // a clear robot at every waypoint (PathPlanner-style): start green, end red, rest blue.
  // The heading comes from the planned trajectory, the core's per-segment
  // SegmentRotation and face-travel, so the previewed facing matches generated code.
  const lastWp = st.waypoints.length - 1;
  const robots: WaypointRobot[] = st.waypoints.map((w, i) => {
    const idx = wpIdx[i] ?? 0;
    const h = headingOverride(i) ?? sampleAt(plan, idx).heading;
    const colors = routeColor ? ownColors(i === st.selected || st.multi.includes(i) ? activeTheme().colors.selection : routeColor) : waypointColors(i, lastWp);
    return { x: w.x, y: w.y, headingRad: shown(h), ...colors, extension: extBySegment[i], moduleAngles: moduleAngles.at(idx, h),
      front: i === 0 || w.heading !== "any" };
  });
  drawWaypointRobots(ctx, t, robots, R, team, accent);
  // the path's start flies the flag the auto field flies at an auto's start.
  if (flag && robots.length > 0) drawStartFlag(ctx, startFlag(footprintCorners(t, robots[0], footprintOf(R)), dpr), routeColor ?? activeTheme().colors.pathStart, dpr);
}

/** a layer the path field draws over the field and under the path. */
export interface CanvasUnderlay {
  /** paint the layer; `t` maps the field as the view shows it, not as the path stores it. */
  draw(ctx: CanvasRenderingContext2D, t: FieldTransform, dpr: number, width: number, height: number): void;
  /** the layer's opacity over the field; 1 when absent. */
  opacity?: number;
  /** paint what goes under the layer at full strength, such as a dark shade that keeps its faint routes readable over the field's art. */
  shade?(ctx: CanvasRenderingContext2D, t: FieldTransform, dpr: number, width: number, height: number): void;
}

export interface CanvasStageProps {
  viewSession?: FieldViewSession;
  viewDocumentKey?: string;
  viewField?: { fieldLen: number; fieldWid: number };
  /**
   * the alliance the field shows the path for; the path's own when absent. A
   * path authored for the other alliance draws where it runs for this one, and
   * a drag or turn on it stores back in the path's own frame.
   */
  viewAlliance?: AuthoringAlliance;
  /** drawn under the path, such as the rest of the auto the path runs in. A new object repaints it. */
  underlay?: CanvasUnderlay;
  /** whether the path's start flies the start flag, as the auto field flies it where the path starts the auto. */
  startFlag?: boolean;
  /**
   * a drive step's own commands on its run of this path, marked with the
   * path's own events, the one open in its Waypoint commands lit, and what a
   * press on one does.
   */
  runCommands?: { readonly commands: readonly RunCommand[]; readonly open?: string | null; onOpen(id: string): void;
    /** the step's color, which edges its commands' chips as the auto field does. */
    readonly color?: string };
  /**
   * one color for the route, its waypoint dots and robots, in place of the
   * path editor's speed and start-to-end colors: the color of the auto's drive
   * step whose path this is. The selected waypoint keeps the selection color.
   */
  routeColor?: string;
  /**
   * the field follows the path tool bar's tool (pathEditorStore.tool): Select
   * picks what a click lands on and clears the selection on empty field, the
   * Waypoint tool adds or inserts a waypoint, and every other tool places one
   * item at the click. Without it a click on empty field adds a waypoint.
   */
  tools?: boolean;
}

export function CanvasStage({ viewAlliance, underlay, startFlag: flag = false, runCommands, routeColor, viewSession, viewDocumentKey, viewField, tools = false }: CanvasStageProps = {}) {
  const ref = useRef<HTMLCanvasElement>(null);
  const fieldRef = useRef<HTMLCanvasElement>(null);
  const dragRef = useRef<Drag>(null);
  const pathId = useEditorStore((s) => s.pathId);
  // a drag frame or a plan landing changes only what the canvas draws, which
  // its frame loop reads from the store, so neither renders the component.
  const anyPoints = useEditorStore((s) => s.waypoints.length > 0 || (s.plan?.count ?? 0) > 0);
  const allianceView = usePathAllianceView(viewAlliance);
  const viewRef = useRef(allianceView);
  viewRef.current = allianceView;
  const underlayRef = useRef(underlay);
  underlayRef.current = underlay;
  const flagRef = useRef(flag);
  flagRef.current = flag;
  const runRef = useRef(runCommands);
  runRef.current = runCommands;
  const colorRef = useRef(routeColor ?? null);
  colorRef.current = routeColor ?? null;
  const toolsRef = useRef(tools);
  toolsRef.current = tools;
  // the view fits what the field shows, which is where the path runs for the shown alliance.
  // It reads the store when it fits; anyPoints gives the page a new reader when
  // there comes to be something to fit, or no longer is.
  const points = useCallback(() => {
    const { waypoints, plan } = useEditorStore.getState();
    const result = waypoints.map(({ x, y }) => ({ x, y }));
    if (plan) for (let i = 0; i < plan.count; i++) result.push(sampleAt(plan, i));
    return viewMoves(allianceView)
      ? result.map((point) => pointInAlliance(point, allianceView.origin, allianceView.view, allianceView.geometry))
      : result;
  }, [allianceView, anyPoints]);
  const packFrame = useMemo(() => fieldFrame({ ...allianceView.geometry, origin: coordinateOrigin(allianceView.geometry) }), [allianceView.geometry]);
  const { fieldLen, fieldWid } = viewField ?? allianceView.geometry;
  const view = useFieldView(ref, { documentKey: viewDocumentKey ?? pathId, fieldLen, fieldWid,
    origin: packFrame.origin, blueEnd: packFrame.blueEnd, alliance: allianceView.view, points, session: viewSession });
  const transform = view.getTransform;
  /** the view's transform for the path's own coordinates. */
  const pathView = useCallback(() => pathTransform(transform(), viewRef.current), [transform]);
  useEffect(() => {
    const canvas = ref.current!;
    const ctx = canvas.getContext("2d")!;
    const field = createFieldLayer(fieldRef.current!, { background: "#0b0b0b", lineCap: "round" });
    const framePlayer = createPlaybackFramePlayer();
    const clock = createPlaybackClock();
    const clockInputs: { timeline: unknown; seek: unknown; path: unknown; view: unknown } = { timeline: undefined, seek: undefined, path: undefined, view: undefined };
    const motion = window.matchMedia?.("(prefers-reduced-motion: reduce)");
    let flashes: CommandFlash[] = [];
    let scheduledInputs: { plan: unknown; waypoints: unknown; runs: unknown } | null = null;
    let scheduled: AutoTimeline | null = null;
    let flashInputs: { scheduled: unknown; commands: unknown; theme: unknown } | null = null;
    // the route layer holds everything under the playback cursor: regions, zone
    // bands, the speed line, zone labels and the waypoint robots. It is
    // repainted when one of its inputs changes and copied 1:1 into each frame,
    // so a playback or hover frame redraws only the overlay above it.
    const route = document.createElement("canvas");
    const routeCtx = route.getContext("2d")!;
    let routeRendered: unknown[] = [];
    // the underlay, repainted when a new one arrives or the view moves, and
    // its shade under it. `back` holds the two composed as each frame shows
    // them, and a frame copies that one layer under the route.
    const under = document.createElement("canvas");
    const underCtx = under.getContext("2d")!;
    const shade = document.createElement("canvas");
    const shadeCtx = shade.getContext("2d")!;
    const back = document.createElement("canvas");
    const backCtx = back.getContext("2d")!;
    let underRendered: unknown[] = [];
    let raf = 0, last = 0;
    let rendered: unknown[] = [];
    let resizeVersion = 0;
    let packDoc: PackDoc | null | undefined;
    let pack: GamePack | null = null;
    let effectsFor: { commands: unknown; rc: unknown; effects: EffectMap } | null = null;
    let derived: RouteDerived | null = null;
    // whether the drawn plan was made from the current inputs, kept while the
    // inputs a plan depends on keep their identity.
    let planCurrentFor: readonly unknown[] = [];
    let planCurrentValue = false;
    const planIsCurrent = (st: ReturnType<typeof useEditorStore.getState>): boolean => {
      const key = [st.plan, st.planStamp, st.waypoints, st.rotTargets, st.constraintZones, st.avoidZones, st.disableZones, st.enableZones,
        st.maxV, st.maxA, st.maxC, st.maxOmega, st.maxAlpha, st.endVel, st.pathId];
      if (key.length !== planCurrentFor.length || key.some((value, index) => !Object.is(value, planCurrentFor[index]))) {
        planCurrentFor = key;
        planCurrentValue = st.plan != null && st.planStamp != null && st.planStamp === currentEditorPlanStamp();
      }
      return planCurrentValue;
    };
    /** the selected waypoint's handles: the bias they show and which ends, or null where it shows none. */
    const shownHandles = (st: ReturnType<typeof useEditorStore.getState>, index: number) => {
      const ends = biasHandleEnds(st.waypoints.length, index);
      // the waypoint in hand never moves its handles for a plan landing
      // mid-drag: they follow the pointer and the stored bias, or the faint
      // bias the press found.
      const drag = dragRef.current;
      const held = drag?.index === index ? drag : null;
      const plan = planIsCurrent(st) ? st.plan : null;
      const shown = ends && handleBias(st.waypoints, index, { plan: held ? null : plan, differential: differentialRobot() });
      if (!ends || !shown) return null;
      if (held?.kind === "bias" && shown.ghost && held.ghost) shown.bias = held.ghost;
      // the handles stay where they were set; a bias a leg beside it used
      // less of marks how much on that leg's end, and why. A held handle
      // marks it from the latest plan, which follows the pointer a plan
      // behind it; a moving waypoint marks nothing.
      const sides = shown.ghost || held?.kind === "wp" ? null
        : held ? st.plan ? biasSideUse(st.plan, index, shown.bias.reachM, !plan) : null
        : plan ? biasSideUse(plan, index, shown.bias.reachM) : null;
      const use = sides && (sides.ahead || sides.behind) ? sides : null;
      return { ...shown, ends, use };
    };
    const effectMap = (commands: Parameters<typeof buildEffectMap>[0], rc: ReturnType<typeof useRobotStore.getState>["config"]) => {
      if (!effectsFor || effectsFor.commands !== commands || effectsFor.rc !== rc) {
        effectsFor = { commands, rc, effects: buildEffectMap(commands, rc.extensions ?? []) };
      }
      return effectsFor.effects;
    };
    const routeFor = (st: ReturnType<typeof useEditorStore.getState>): RouteDerived | null => {
      const plan = st.plan;
      if (!plan || plan.count < 2) return null;
      const rc = useRobotStore.getState().config;
      const robot = robotArtParse(rc);
      const effects = effectMap(useBindingsStore.getState().bindings.commands, rc);
      if (!derived || derived.plan !== plan || derived.waypoints !== st.waypoints || derived.constraintZones !== st.constraintZones
        || derived.robot !== robot || derived.effects !== effects) {
        derived = deriveRoute(plan, st, robot, effects);
      }
      return derived;
    };
    /** the route's event marks as the field lays them out, for drawing and for the pointer alike. Before a plan, the chords between the waypoints stand in for the route. */
    const eventMarksFor = (st: ReturnType<typeof useEditorStore.getState>, t: FieldTransform, dpr: number): EventMark[] => {
      const routeData = routeFor(st);
      const eventRoute = routeData ? { plan: routeData.plan, wpIdx: routeData.wpIdx, zones: routeData.zones, frac: routeData.frac }
        : st.waypoints.length >= 2 ? { plan: chordPlan(st.waypoints), wpIdx: st.waypoints.map((_, i) => i), zones: visibleZoneRanges(st), frac: chordFractions(st.waypoints) }
        : null;
      if (!eventRoute) return [];
      const currentDoc = selectActivePackDoc(usePackStore.getState());
      const names = eventNames(currentDoc ? packDocView(currentDoc) : null);
      const run = runRef.current;
      // beside a drive step's own commands, the path's own commands draw dashed: they run in every auto that drives the path.
      const own = pathRouteEvents(st.waypoints, eventRoute.plan, eventRoute.wpIdx, eventRoute.zones, eventRoute.frac, names, "", (leg) => `leg:${leg}`);
      const events = [...(run ? own.map((event) => event.kind === "command" ? { ...event, dashed: true } : event) : own),
        ...(run ? runRouteEvents(run.commands, eventRoute.plan, eventRoute.wpIdx, (entry) => legNumber(st, entry.leg), names, "run:", "run")
          .map((event) => run.color ? { ...event, accent: run.color } : event) : [])];
      if (events.length === 0) return [];
      const bounds: Box = fieldBoxPx(t);
      const clear = ringRadiusPx("waypoint", t, dpr) + 3 * dpr;
      const avoid: Box[] = st.waypoints.map(({ x, y }) => {
        const [px, py] = t.fieldToPx(x, y);
        return { x0: px - clear, y0: py - clear, x1: px + clear, y1: py + clear };
      });
      // the start flag, where the path flies one.
      const start = st.waypoints[0];
      if (flagRef.current && start) {
        const heading = viewHeading(routeData ? sampleAt(routeData.plan, 0).heading : waypointHeading(st, 0), viewRef.current);
        avoid.push(startFlag(footprintCorners(t, { x: start.x, y: start.y, headingRad: heading }, footprintOf(robotArtParse(useRobotStore.getState().config))), dpr).box);
      }
      ctx.font = eventChipFont(dpr);
      const textWidth = (text: string) => ctx.measureText?.(text)?.width ?? text.length * 6 * dpr;
      // a chip shows for the selected waypoint's leg, the selected or hovered event and a drive step's own commands,
      // whose route is the selected step's; a band only along the selected leg, or for such an event.
      const leg = st.selected != null && st.selected > 0 ? st.selected : null;
      const from = leg != null ? eventRoute.wpIdx[leg - 1] : undefined, to = leg != null ? eventRoute.wpIdx[leg] : undefined;
      const onLeg = (event: RouteEvent) => from != null && to != null && event.from < to && event.to > from;
      const picked = new Set([...(st.selectedHook ? [`event:${st.selectedHook.eventId}`] : []), ...(st.selectedZone ? [`zone:${st.selectedZone}`] : []),
        ...(run?.open ? [`run:${run.open}`] : []), ...(hoverEventKey ? [hoverEventKey] : []),
        ...(st.hover?.kind === "marker" ? [`event:${st.hover.eventId}`] : st.hover?.kind === "zone" ? [`zone:${st.hover.id}`] : [])]);
      return layoutRouteEvents(events, eventRoute.plan, t, { dpr, avoid, bounds, textWidth,
        full: (event) => event.owner === `leg:${leg}` || event.owner === "run" || picked.has(event.key) || (event.kind === "zone" && onLeg(event)),
        band: (event) => event.owner === "run" || picked.has(event.key) || onLeg(event) });
    };
    // the event mark under the pointer, whose chip shows in full.
    let hoverEventKey: string | null = null;
    let interactionVersion = 0;
    let rotationHot = false;
    let rotating: { selection: RotationSelection; gesture: RotationDrag; pathId: string | null } | null = null;
    let movingTarget: MarkerDrag | null = null;
    let zoneDrag: ZoneDrag | null = null;
    // the zone grip under the pointer, or the one in hand, which draws lit.
    let zoneHot: ZoneGrab | null = null;
    let pendingHeading: { index: number; waypoint: Waypoint; plan: ReturnType<typeof useEditorStore.getState>["plan"]; headingRad: number } | null = null;

    // the canvas's box as a press found it, kept while a button is held. The
    // box moves only when the canvas resizes, which drops it; reading it again
    // on every move would lay out the page each time a drag frame changed it.
    let pressRect: DOMRect | null = null;
    const resize = () => {
      pressRect = null;
      const dpr = window.devicePixelRatio || 1;
      const r = canvas.getBoundingClientRect();
      canvas.width = Math.max(1, Math.round(r.width * dpr));
      canvas.height = Math.max(1, Math.round(r.height * dpr));
      resizeVersion++;
      field.invalidate();
    };
    const stopObserving = observeCanvasSize(canvas, resize);
    canvas.addEventListener("contextrestored", resize);

    const eventToPx = (e: { clientX: number; clientY: number; buttons?: number; type?: string }): [number, number] => {
      const dpr = window.devicePixelRatio || 1;
      const r = e.type !== "pointerdown" && e.buttons && pressRect ? pressRect : canvas.getBoundingClientRect();
      if (e.type === "pointerdown") pressRect = r;
      return [(e.clientX - r.left) * dpr, (e.clientY - r.top) * dpr];
    };

    /** hit set under the pointer, every kind sized by the shared metrics. */
    const hitsAt = (t: FieldTransform, px: number, py: number, dpr: number): Hits => {
      const st = st0();
      const rot = hitTestRotMarker(rotMarkers(st).filter((m) => m.kind !== "aim"), t, px, py, hitRadiusPx("rotMarker", t, dpr));
      // a leg is where the field draws it: the plan once there is one, the straight lines before.
      const drawn = routeFor(st);
      return {
        waypoint: rot != null && rot === st.selectedRot ? null : hitTestWaypoint(st.waypoints, t, px, py, hitRadiusPx("waypoint", t, dpr)),
        rot,
        segment: drawn ? hitTestRoute(drawn.plan, drawn.wpIdx, t, px, py, hitRadiusPx("segment", t, dpr))
          : hitTestSegment(st.waypoints, t, px, py, hitRadiusPx("segment", t, dpr)),
      };
    };
    const st0 = () => useEditorStore.getState();
    const pendingAt = (st: ReturnType<typeof st0>, index: number) => pendingHeading?.index === index
      && pendingHeading.waypoint === st.waypoints[index] && pendingHeading.plan === st.plan ? pendingHeading.headingRad : undefined;
    const selectedRotation = (st: ReturnType<typeof st0>) => {
      const selection = rotationSelection(st);
      if (selection?.kind === "rot" && movingTarget?.original.id === selection.original.id) {
        selection.pose = rotationMarkersForPlan(movingTarget.plan, movingTarget.waypoints, [draggedTarget(movingTarget)])[0];
      }
      if (selection?.kind === "wp") selection.pose.headingRad = pendingAt(st, selection.index) ?? selection.pose.headingRad;
      return selection;
    };
    const rotationAt = (t: FieldTransform, px: number, py: number, dpr: number) => {
      const selection = selectedRotation(st0());
      return selection && hitRotationHandle(rotationHandle(selection.pose, robotArtParse(useRobotStore.getState().config), t, dpr), px, py, dpr)
        ? selection : null;
    };
    /** an aim's window under the pointer: either end's handle, or the bar between them. */
    const aimAt = (t: FieldTransform, px: number, py: number, dpr: number) =>
      hitTestAimWindow(rotMarkers(st0()), t, px, py, hitRadiusPx("rotMarker", t, dpr), hitRadiusPx("segment", t, dpr));
    /** the selected waypoint's bias handle under the pointer, set or faint; none while the field is blocked or invalid. */
    const biasAt = (t: FieldTransform, px: number, py: number, dpr: number): { index: number; end: BiasHandleEnd; ghost: boolean } | null => {
      const st = st0();
      if (st.codeBlocked || st.codeInvalid || st.selected == null || st.multi.length > 0) return null;
      const shown = shownHandles(st, st.selected);
      if (!shown) return null;
      const hit = biasHandleAt(st.waypoints[st.selected], shown.bias, t, px, py, hitRadiusPx("biasHandle", t, dpr), shown.ends);
      if (!hit) return null;
      // the rotation arc and any waypoint under the pointer compete by distance
      const selection = selectedRotation(st);
      const arc = selection ? rotationHandleDistance(rotationHandle(selection.pose, robotArtParse(useRobotStore.getState().config), t, dpr), px, py, dpr) : null;
      const index = hitTestWaypoint(st.waypoints, t, px, py, hitRadiusPx("waypoint", t, dpr));
      const point = index == null ? null : (() => {
        const [wx, wy] = t.fieldToPx(st.waypoints[index].x, st.waypoints[index].y);
        return Math.hypot(px - wx, py - wy);
      })();
      return biasHandleWins(hit.distancePx, [arc, point]) ? { index: st.selected, end: hit.end, ghost: shown.ghost } : null;
    };
    let biasHot = false;
    const rotationValid = () => rotating && rotating.pathId === st0().pathId && (rotating.selection.kind === "wp"
      ? st0().waypoints[rotating.selection.index] === rotating.selection.original
      : st0().rotTargets.includes(rotating.selection.original));
    const finishRotation = (commit: boolean) => {
      const edit = rotating;
      const valid = rotationValid();
      rotating = null;
      if (!edit) return;
      interactionVersion++;
      const { gesture, selection } = edit;
      if (commit && valid && rotationChanged(gesture)) {
        const st = st0();
        st.beginGesture();
        if (selection.kind === "wp") {
          const original = selection.original.heading;
          const facing = typeof original === "object" && "facePoint" in original;
          // turning a waypoint that faces a point moves the point around it.
          if (facing) st.updateWaypoint(selection.index, { heading: { facePoint: rotatedAim(gesture.pose, original.facePoint, gesture.headingRad) } });
          else st.updateWaypoint(selection.index, { heading: { fixedRad: gesture.headingRad } });
          pendingHeading = { index: selection.index, waypoint: st0().waypoints[selection.index], plan: st.plan, headingRad: gesture.headingRad };
        } else {
          st.updateRotTarget(selection.original.id, { rad: gesture.headingRad });
        }
        st.endGesture();
      }
      canvas.style.cursor = "grab";
      if (canvas.hasPointerCapture?.(gesture.pointerId)) canvas.releasePointerCapture(gesture.pointerId);
    };

    const targetDragValid = () => movingTarget && movingTarget.pathId === st0().pathId
      && movingTarget.plan === st0().plan && movingTarget.waypoints === st0().waypoints && st0().rotTargets.includes(movingTarget.original);
    const finishTargetDrag = (commit: boolean) => {
      const edit = movingTarget, valid = targetDragValid();
      movingTarget = null;
      if (!edit) return;
      interactionVersion++;
      const until = edit.original.kind === "aim" ? edit.original.until : edit.until;
      if (commit && valid && (Math.abs(edit.at - edit.original.at) > 1e-8 || Math.abs(edit.until - until) > 1e-8
        || edit.segment !== edit.original.segment)) {
        const st = st0(); st.beginGesture();
        st.updateRotTarget(edit.original.id, edit.original.kind === "aim" ? { at: edit.at, until: edit.until }
          : edit.segment === edit.original.segment ? { at: edit.at } : { at: edit.at, segment: edit.segment });
        st.endGesture();
      }
      canvas.style.cursor = "grab";
      if (canvas.hasPointerCapture?.(edit.pointerId)) canvas.releasePointerCapture(edit.pointerId);
    };

    const startMarkerDrag = (pointerId: number, original: RotTarget, kind: MarkerDrag["kind"], plan: MarkerDrag["plan"]) => {
      const st = st0();
      movingTarget = { kind, pointerId, pathId: st.pathId, original, at: original.at,
        until: original.kind === "aim" ? original.until : 1, segment: original.segment, plan, waypoints: st.waypoints };
      interactionVersion++;
      st.setPlaying(false);
      canvas.focus({ preventScroll: true });
      canvas.style.cursor = "grabbing";
      canvas.setPointerCapture?.(pointerId);
    };
    /** whether the field edits zones in place: the path editor's Select tool on a field the Code view does not hold. */
    const zoneEditing = () => toolsRef.current && st0().tool === "select" && !st0().codeBlocked;
    /** a zone drag's snap: alignment with the waypoints, as a waypoint drag snaps, Ctrl or Cmd inverting the setting. */
    const zoneSnapper = (e: { ctrlKey: boolean; metaKey: boolean }) => (x: number, y: number) =>
      shouldSnap(st0().snapEnabled, e.ctrlKey || e.metaKey) ? snapToCandidates(x, y, st0().waypoints) : null;
    /** how far in from a speed zone band's ends its end grips sit: clear of the waypoint each end is at. */
    const bandInset = (t: FieldTransform, dpr: number) => hitRadiusPx("waypoint", t, dpr) + 8 * dpr;
    /** the speed zones' bands the field shows, by zone id. */
    const speedBands = (st: ReturnType<typeof st0>, t: FieldTransform, dpr: number) => {
      const bands = new Map<string, readonly number[]>();
      for (const mark of eventMarksFor(st, t, dpr)) if (mark.band && mark.keys[0].startsWith("zone:")) bands.set(mark.keys[0].slice("zone:".length), mark.band);
      return bands;
    };
    /** the selected zone's resize grip under the pointer, or with `move` the nearest zone's move grip. */
    const zoneGrabAt = (st: ReturnType<typeof st0>, t: FieldTransform, px: number, py: number, dpr: number, which: "resize" | "move"): ZoneGrab | null => {
      if (which === "resize") {
        const item = st.selectedItem;
        if (item?.kind === "avoid" || item?.kind === "keepIn") {
          const shape = zoneShape(st, item);
          const hit = shape ? gripAt(shape, t, px, py, dpr, true) : null;
          if (shape && hit && hit.part.kind !== "move") return { kind: "shape", ref: item, shape, part: hit.part };
        }
        const band = st.selectedZone ? speedBands(st, t, dpr).get(st.selectedZone) : undefined;
        const part = band ? bandGripAt(band, px, py, dpr, true, bandInset(t, dpr)) : null;
        return part && part !== "move" ? { kind: "speed", id: st.selectedZone!, part } : null;
      }
      let best: { grab: ZoneGrab; d: number } | null = null;
      for (const zone of shapedZones(st)) {
        const hit = gripAt(zone.shape, t, px, py, dpr, false);
        if (hit && (!best || hit.distancePx < best.d)) best = { grab: { kind: "shape", ref: zone.ref, shape: zone.shape, part: hit.part }, d: hit.distancePx };
      }
      if (best) return best.grab;
      for (const [id, band] of speedBands(st, t, dpr)) if (bandGripAt(band, px, py, dpr, false)) return { kind: "speed", id, part: "move" };
      return null;
    };
    /** a move grip gives way to the event mark under it, unless the mark is the band of the speed zone it moves. */
    const moveGrabUnder = (st: ReturnType<typeof st0>, t: FieldTransform, px: number, py: number, dpr: number, mark: EventMark | null) => {
      const grab = zoneGrabAt(st, t, px, py, dpr, "move");
      return grab && (!mark || (grab.kind === "speed" && mark.keys[0] === `zone:${grab.id}`)) ? grab : null;
    };
    const grabCursor = (grab: ZoneGrab, t: FieldTransform) =>
      grab.kind === "shape" ? gripCursor(grab.part, grab.shape, t) : grab.part === "move" ? "move" : "grab";
    /** selects the zone under a press and takes it in hand. */
    const startZoneGrab = (pointerId: number, grab: ZoneGrab, t: FieldTransform, px: number, py: number) => {
      const st = st0();
      st.setPlaying(false);
      const [fx, fy] = t.pxToField(px, py);
      const base = { pointerId, pathId: st.pathId, pressPx: [px, py] as [number, number], started: false, avoid: st.avoidZones };
      if (grab.kind === "shape") {
        st.selectItem(grab.ref);
        zoneDrag = { ...base, kind: "shape", ref: grab.ref, part: grab.part, original: grab.shape, grab: { x: fx, y: fy } };
      } else {
        st.select(null); st.selectRot(null); st.selectHook(null); st.selectZone(grab.id);
        const legs = speedZoneLegs(st0(), grab.id), spot = routeSpotAt(st.plan, st.waypoints, fx, fy);
        if (!legs || !spot) return;
        zoneDrag = { ...base, kind: "speed", id: grab.id, part: grab.part, legs, pressLeg: spot.leg };
      }
      zoneHot = grab;
      interactionVersion++;
      canvas.focus({ preventScroll: true });
      canvas.style.cursor = grabCursor(grab, t);
      canvas.setPointerCapture?.(pointerId);
    };
    const moveZoneDrag = (e: PointerEvent, t: FieldTransform, px: number, py: number, dpr: number) => {
      const drag = zoneDrag!;
      const st = st0();
      if (drag.pathId !== st.pathId) { finishZoneDrag(false); return; }
      const holdsAvoid = (drag.kind === "shape" && drag.ref.kind === "avoid") || (drag.kind === "draw" && typeof drag.made === "object" && drag.made?.kind === "avoid");
      if (holdsAvoid && st.avoidZones !== drag.avoid) { dropZoneDrag(); return; }
      const snap = zoneSnapper(e);
      if (!drag.started) {
        if (Math.hypot(px - drag.pressPx[0], py - drag.pressPx[1]) < DRAG_SLOP * dpr) return;
        drag.started = true;
        st.beginGesture();
        if (drag.kind === "draw" && drag.tool !== "speed") {
          const anchor = snap(drag.anchor.x, drag.anchor.y);
          if (anchor) drag.anchor = { x: anchor.x, y: anchor.y };
        }
      }
      const [fx, fy] = t.pxToField(px, py);
      if (drag.kind === "shape") {
        const { shape, guides } = draggedShape(drag.original, drag.part, drag.grab, { x: fx, y: fy }, snap);
        st.setActiveGuides(guides);
        writeZoneShape(drag.ref, shape);
        drag.avoid = st0().avoidZones;
        return;
      }
      if (drag.kind === "draw" && drag.tool !== "speed") {
        const corner = snap(fx, fy);
        const rect = spannedRect(drag.anchor, { x: corner?.x ?? fx, y: corner?.y ?? fy });
        st.setActiveGuides(corner?.guides ?? []);
        if (drag.made == null) drag.made = addDrawnZone(drag.tool, rect, drag.leg);
        else if (typeof drag.made !== "string") writeZoneShape(drag.made, rect);
        drag.avoid = st0().avoidZones;
        return;
      }
      // a speed zone covers whole legs: the leg the pointer is nearest picks them.
      const spot = routeSpotAt(st.plan, st.waypoints, fx, fy);
      if (!spot) return;
      if (drag.kind === "draw") {
        if (typeof drag.made !== "string") { st.addZone(); drag.made = st0().selectedZone; }
        if (drag.made) writeSpeedLegs(drag.made, Math.min(drag.leg, spot.leg), Math.max(drag.leg, spot.leg));
        return;
      }
      const [first, last] = draggedLegs(drag.legs, drag.part, drag.pressLeg, spot.leg, st.waypoints.length - 1);
      writeSpeedLegs(drag.id, first, last);
    };
    /** lets go of a zone another edit moved from under the drag: what the drag did so far stays, as one undo step. */
    const dropZoneDrag = () => {
      const drag = zoneDrag;
      zoneDrag = null;
      if (!drag) return;
      zoneHot = null;
      interactionVersion++;
      if (canvas.hasPointerCapture?.(drag.pointerId)) canvas.releasePointerCapture(drag.pointerId);
      if (drag.started) st0().endGesture();
    };
    /**
     * ends the zone drag: kept as one undo step, or dropped with none. A zone
     * tool's press that never moved places the tool's default zone, as a click
     * does; the tool then hands back to Select unless Shift was held.
     */
    const finishZoneDrag = (commit: boolean, keep = false) => {
      const drag = zoneDrag;
      zoneDrag = null;
      if (!drag) return;
      zoneHot = null;
      interactionVersion++;
      if (canvas.hasPointerCapture?.(drag.pointerId)) canvas.releasePointerCapture(drag.pointerId);
      const st = st0();
      if (drag.started && !commit) { st.cancelGesture(); return; }
      if (drag.started) st.endGesture();
      if (drag.kind !== "draw" || !commit) return;
      if (!drag.started) placeItemAt(drag.tool, drag.press.x, drag.press.y, selectActivePack(usePackStore.getState()));
      else if (typeof drag.made === "string") st.selectItem({ kind: "zone", id: drag.made });
      else if (drag.made) st.selectItem(drag.made);
      if (!drag.keep && !keep) st.setTool("select");
    };
    /**
     * with a placing tool, puts its item at device pixel (px, py) and, unless
     * `keep` (Shift) is held, hands back to Select. A zone tool's pointer
     * `press` instead starts drawing the zone a drag spans. Returns whether a
     * placing tool took the press.
     */
    const placeWithTool = (px: number, py: number, keep: boolean, press?: PointerEvent): boolean => {
      const st = st0();
      const tool = toolsRef.current ? st.tool : null;
      if (!tool || tool === "select" || tool === "waypoint") return false;
      if (st.codeBlocked) return true;
      st.setPlaying(false);
      const [fx, fy] = pathView().pxToField(px, py);
      if (press && (tool === "avoid" || tool === "keepIn" || tool === "speed")) {
        const spot = tool === "avoid" ? null : routeSpotAt(st.plan, st.waypoints, fx, fy);
        if (tool === "avoid" || spot) {
          zoneDrag = { kind: "draw", tool, pointerId: press.pointerId, pathId: st.pathId, pressPx: [px, py], started: false, avoid: st.avoidZones,
            anchor: { x: fx, y: fy }, press: { x: fx, y: fy }, leg: spot?.leg ?? 0, keep, made: null };
          canvas.focus({ preventScroll: true });
          canvas.setPointerCapture?.(press.pointerId);
          return true;
        }
      }
      placeItemAt(tool, fx, fy, selectActivePack(usePackStore.getState()));
      if (!keep) st.setTool("select");
      return true;
    };
    // with a placing tool, Enter on the focused field places at the middle of the view.
    const onCanvasKey = (e: KeyboardEvent) => {
      if (e.key !== "Enter" || e.ctrlKey || e.metaKey || e.altKey || rotating || movingTarget || dragRef.current || zoneDrag) return;
      const st = st0();
      // the Waypoint tool places the start at the middle of the view and each later waypoint one metre on, as
      // Add waypoint does; it stays on after the start.
      if (toolsRef.current && st.tool === "waypoint") {
        e.preventDefault();
        if (st.codeBlocked) return;
        const placed = st.waypoints.length;
        st.setPlaying(false);
        if (placed === 0) {
          const [fx, fy] = pathView().pxToField(canvas.width / 2, canvas.height / 2);
          st.addWaypoint(fx, fy);
          st.select(0);
        } else addWaypointAfterSelection();
        st.selectRot(null);
        if (placed > 0 && !e.shiftKey) st.setTool("select");
        return;
      }
      if (placeWithTool(canvas.width / 2, canvas.height / 2, e.shiftKey)) e.preventDefault();
    };
    const onDown = (e: PointerEvent) => {
      if (e.button !== 0 || rotating || movingTarget || zoneDrag) return;
      const st = st0();
      const t = pathView();
      const [px, py] = eventToPx(e);
      const dpr = window.devicePixelRatio || 1;
      if (placeWithTool(px, py, e.shiftKey, e)) return;
      const tool = toolsRef.current ? st.tool : null;
      const handle = biasAt(t, px, py, dpr);
      if (handle) {
        st.setPlaying(false);
        st.selectRot(null); st.selectZone(null); st.selectHook(null);
        const shown = shownHandles(st, handle.index);
        const w = st.waypoints[handle.index];
        const [fx, fy] = t.pxToField(px, py);
        dragRef.current = { kind: "bias", index: handle.index, id: w?.id, end: handle.end, moved: false,
          offset: shown ? grabOffset(w, shown.bias, handle.end, { x: fx, y: fy }) : { x: 0, y: 0 }, ghost: shown?.ghost ? shown.bias : null };
        interactionVersion++;
        canvas.focus({ preventScroll: true });
        canvas.style.cursor = "grabbing";
        canvas.setPointerCapture?.(e.pointerId);
        return;
      }
      // a waypoint and the selection's rotation handle sit above an aim's window.
      const aim = aimAt(t, px, py, dpr);
      if (aim && hitsAt(t, px, py, dpr).waypoint == null && !(st.codeBlocked ? null : rotationAt(t, px, py, dpr))) {
        st.select(null); st.selectZone(null); st.selectHook(null);
        st.selectRot(aim.id);
        const original = st.rotTargets.find((r) => r.id === aim.id);
        if (aim.end && original && st.plan && !st.codeBlocked) startMarkerDrag(e.pointerId, original, AIM_DRAG[aim.end], st.plan);
        return;
      }
      const selection = st.codeBlocked ? null : rotationAt(t, px, py, dpr);
      if (selection) {
        rotating = { selection, gesture: startRotationDrag(selection.pose, e.pointerId, t.pxToField(px, py)), pathId: st.pathId };
        interactionVersion++;
        st.setPlaying(false);
        canvas.focus({ preventScroll: true });
        canvas.style.cursor = "grabbing";
        canvas.setPointerCapture?.(e.pointerId);
        return;
      }
      const hits = hitsAt(t, px, py, dpr);
      let action = resolvePointerDown(hits);
      // a zone's grips sit under the waypoints and rotation targets: the
      // selected zone's resize grips come before the event marks, and a move
      // grip after them.
      const zoneFree = zoneEditing() && (action.kind === "add" || action.kind === "insert");
      const resizeGrab = zoneFree ? zoneGrabAt(st, t, px, py, dpr, "resize") : null;
      if (resizeGrab) { startZoneGrab(e.pointerId, resizeGrab, t, px, py); return; }
      // A zone band or a command dot is selectable too, but only where nothing
      // with a handle is: a waypoint or rotation target under the pointer wins.
      const aux = () => { st.selectZone(null); st.selectHook(null); };
      if (action.kind === "add" || action.kind === "insert") {
        const mark = hitEventMark(eventMarksFor(st, t, dpr), px, py, 4 * dpr);
        const moveGrab = zoneFree ? moveGrabUnder(st, t, px, py, dpr, mark) : null;
        if (moveGrab) { startZoneGrab(e.pointerId, moveGrab, t, px, py); return; }
        if (mark?.keys[0].startsWith("run:") && runRef.current) { runRef.current.onOpen(mark.keys[0].slice("run:".length)); return; }
        const target = mark ? eventTarget(st, mark.keys[0]) : null;
        if (target?.kind === "command") { st.select(null); st.selectRot(null); st.selectZone(null); st.selectHook({ index: target.index, eventId: target.eventId }); return; }
        if (target?.kind === "zone") { st.select(null); st.selectRot(null); st.selectHook(null); st.selectZone(target.id); return; }
        if (target?.kind === "crossing") { st.selectItem({ kind: "crossing", waypointId: target.waypointId, index: target.index }); return; }
        if (target?.kind === "leg") { st.selectZone(null); st.selectHook(null); st.selectRot(null); st.select(target.index); return; }
        const routeNow = routeFor(st);
        const zone = routeNow ? hitZoneBand(routeNow, t, px, py, 5 * dpr) : null;
        if (zone) { st.select(null); st.selectRot(null); st.selectHook(null); st.selectZone(zone); return; }
      }
      // with the tool bar, Select never adds: empty field clears the selection
      // and a line selects the waypoint it leads to. The Waypoint tool adds or
      // inserts wherever it does not land on a waypoint; it stays on after
      // placing a path's start, so the next click places the waypoint after it.
      // a line only selects: a drag from it would move its waypoint to the pointer, metres from where it was.
      let onLine = false;
      if (tool === "select") {
        if (action.kind === "add") action = { kind: "clear" };
        else if (action.kind === "insert") { action = { kind: "select", index: action.afterIndex + 1 }; onLine = true; }
      } else if (tool === "waypoint" && action.kind === "select-rot") {
        action = hits.segment != null ? { kind: "insert", afterIndex: hits.segment } : { kind: "add" };
      }
      if (tool === "waypoint" && (action.kind === "add" || action.kind === "insert") && !e.shiftKey && !st.codeBlocked && st.waypoints.length > 0) st.setTool("select");
      // Shift-click on an existing waypoint extends the selection instead of
      // replacing it; every other gesture starts a fresh one.
      if (action.kind === "select" && e.shiftKey) {
        st.toggleMulti(action.index);
        st.selectRot(null);
        aux();
        return;
      }
      aux();
      // while the Code view's draft is blocked, a press selects and never
      // edits: an edit would emit the code again over the draft.
      if (st.codeBlocked) {
        if (action.kind === "select") {
          st.select(action.index);
          st.selectRot(null);
        } else if (action.kind === "select-rot") {
          st.select(null);
          st.selectRot(action.id);
        } else {
          st.select(null);
          st.selectRot(null);
        }
        return;
      }
      if (action.kind === "add") {
        st.beginGesture();
        const [fx, fy] = t.pxToField(px, py);
        // with a waypoint selected the new one follows it; with none it ends the path.
        const after = st.selected != null && st.selected < st.waypoints.length - 1 ? st.selected : null;
        if (after != null) st.insertWaypoint(after, fx, fy);
        else st.addWaypoint(fx, fy);
        const idx = after != null ? after + 1 : st0().waypoints.length - 1;
        st.select(idx);
        st.selectRot(null);
        dragRef.current = { kind: "wp", index: idx, id: st0().waypoints[idx]?.id };
        canvas.setPointerCapture?.(e.pointerId);
      } else if (action.kind === "insert") {
        st.beginGesture();
        const [fx, fy] = t.pxToField(px, py);
        st.insertWaypoint(action.afterIndex, fx, fy);
        dragRef.current = { kind: "wp", index: action.afterIndex + 1, id: st0().waypoints[action.afterIndex + 1]?.id };
        canvas.setPointerCapture?.(e.pointerId);
      } else if (action.kind === "select" && onLine) {
        st.select(action.index);
        st.selectRot(null);
      } else if (action.kind === "select") {
        st.beginGesture();
        st.select(action.index);
        st.selectRot(null);
        dragRef.current = { kind: "wp", index: action.index, id: st.waypoints[action.index]?.id };
        canvas.setPointerCapture?.(e.pointerId);
      } else if (action.kind === "select-rot") {
        st.select(null);
        st.selectRot(action.id);
        const original = st.rotTargets.find(r => r.id === action.id);
        if (original && st.plan) startMarkerDrag(e.pointerId, original, "along", st.plan);
      } else {
        st.select(null);
        st.selectRot(null);
      }
    };
    const onMove = (e: PointerEvent) => {
      const t = pathView();
      const [px, py] = eventToPx(e);
      const dpr = window.devicePixelRatio || 1;
      const drag = dragRef.current;
      const st = st0();
      if (zoneDrag) {
        if (zoneDrag.pointerId === e.pointerId) moveZoneDrag(e, t, px, py, dpr);
        return;
      }
      if (movingTarget) {
        if (movingTarget.pointerId !== e.pointerId) return;
        if (!targetDragValid()) { finishTargetDrag(false); return; }
        const [x, y] = t.pxToField(px, py);
        if (isLockMarker(movingTarget.original)) {
          // a Lock or Key stays on its leg until the pointer passes that leg's end.
          const landed = lockMarkerAtPoint(movingTarget.plan, movingTarget.waypoints, movingTarget.segment, x, y, movingTarget.at);
          if (landed) { movingTarget.at = landed.at; movingTarget.segment = landed.segment; interactionVersion++; }
          return;
        }
        const end = movingTarget.kind === "aim-end";
        const fraction = rotationTargetAtPoint(movingTarget.plan, movingTarget.waypoints, movingTarget.original.segment, x, y,
          end ? movingTarget.until : movingTarget.at);
        if (fraction == null) return;
        // an aim's ends never cross: the window keeps its shortest span.
        if (movingTarget.kind === "aim-start") movingTarget.at = Math.min(fraction, movingTarget.until - MIN_AIM_WINDOW);
        else if (end) movingTarget.until = Math.max(fraction, Math.min(1, movingTarget.at + MIN_AIM_WINDOW));
        else movingTarget.at = fraction;
        interactionVersion++;
        return;
      }
      if (rotating) {
        if (rotating.gesture.pointerId !== e.pointerId) return;
        if (!rotationValid()) { finishRotation(false); return; }
        moveRotationDrag(rotating.gesture, t.pxToField(px, py), t.scale / dpr, e.shiftKey);
        interactionVersion++;
        return;
      }
      if (!drag) {
        const overBias = biasAt(t, px, py, dpr);
        // the dashed part of a handle the plan used less of names why, and grabs nothing
        const handles = overBias || st.selected == null || st.multi.length > 0 || st.codeInvalid ? null : shownHandles(st, st.selected);
        const unusedEnd = handles?.use
          ? biasUnusedAt(st.waypoints[st.selected!], handles.bias, handles.use, t, px, py, hitRadiusPx("segment", t, dpr), handles.ends) : null;
        const overUnused = unusedEnd != null;
        if (biasHot !== (overBias != null || overUnused)) { biasHot = overBias != null || overUnused; interactionVersion++; }
        if (overBias) {
          if (rotationHot) { rotationHot = false; interactionVersion++; }
          canvas.style.cursor = "grab";
          const use = shownHandles(st, overBias.index)?.use?.[overBias.end];
          canvas.title = use ? `${biasUseText(use)}. ${biasHint(true)}` : biasHint(!overBias.ghost);
          st.setHover({ kind: "wp", index: st.selected! });
          return;
        }
        if (overUnused) {
          if (rotationHot) { rotationHot = false; interactionVersion++; }
          canvas.style.cursor = "default";
          canvas.title = biasUseText(handles!.use![unusedEnd]!);
          st.setHover({ kind: "wp", index: st.selected! });
          return;
        }
        const aim = aimAt(t, px, py, dpr);
        if (aim && hitsAt(t, px, py, dpr).waypoint == null && !(st.codeBlocked ? null : rotationAt(t, px, py, dpr))) {
          if (rotationHot) { rotationHot = false; interactionVersion++; }
          canvas.style.cursor = st.codeBlocked ? "pointer" : aim.end ? "grab" : "pointer";
          canvas.title = st.codeBlocked ? "" : aim.end === "start" ? "Drag where the aim starts" : aim.end === "end" ? "Drag where the aim ends" : "";
          st.setHover({ kind: "rot", id: aim.id });
          return;
        }
        // a blocked field offers nothing to drag, add or turn.
        const selection = st.codeBlocked ? null : rotationAt(t, px, py, dpr);
        const hot = selection != null;
        if (rotationHot !== hot) { rotationHot = hot; interactionVersion++; }
        // idle: publish what the pointer is over so the panel can light up too.
        const hits = hitsAt(t, px, py, dpr);
        const placing = toolsRef.current && st.tool !== "select";
        canvas.style.cursor = st.codeBlocked ? "default" : placing ? "crosshair" : hot || hits.rot != null ? "grab"
          : toolsRef.current ? hits.waypoint != null || hits.segment != null ? "pointer" : "default" : "crosshair";
        canvas.title = hot ? rotationHint() : hits.rot != null && !st.codeBlocked ? "Drag along the path" : "";
        const mark = hot || hits.waypoint !== null || hits.rot !== null ? null : hitEventMark(eventMarksFor(st, t, dpr), px, py, 4 * dpr);
        if ((mark?.keys[0] ?? null) !== hoverEventKey) { hoverEventKey = mark?.keys[0] ?? null; interactionVersion++; }
        const target = mark ? eventTarget(st, mark.keys[0]) : null;
        if (target) canvas.style.cursor = "pointer";
        const grab = zoneEditing() && !hot && hits.waypoint === null && hits.rot === null
          ? zoneGrabAt(st, t, px, py, dpr, "resize") ?? moveGrabUnder(st, t, px, py, dpr, mark) : null;
        if (!sameGrab(grab, zoneHot)) { zoneHot = grab; interactionVersion++; }
        if (grab) {
          canvas.style.cursor = grabCursor(grab, t);
          canvas.title = grab.kind === "shape" ? gripHint(grab.part) : speedHint(grab.part);
        }
        st.setHover(
          selection?.kind === "wp" ? { kind: "wp" as const, index: selection.index }
          : selection?.kind === "rot" ? { kind: "rot" as const, id: selection.original.id }
          : hits.waypoint !== null ? { kind: "wp" as const, index: hits.waypoint }
          : hits.rot !== null ? { kind: "rot" as const, id: hits.rot }
          : target?.kind === "command" ? { kind: "marker" as const, index: target.index, eventId: target.eventId }
          : target?.kind === "zone" ? { kind: "zone" as const, id: target.id }
          : target?.kind === "crossing" ? { kind: "crossing" as const, waypointId: target.waypointId, index: target.index }
          : target?.kind === "leg" ? { kind: "wp" as const, index: target.index }
          : null,
        );
        return;
      }
      // a waypoint deleted mid-drag leaves another at its index: the drag lets go, keeping what it did as one undo step.
      if (drag.id !== undefined && st.waypoints[drag.index]?.id !== drag.id) {
        dragRef.current = null;
        if (drag.kind === "wp" || drag.moved) st.endGesture();
        canvas.style.cursor = "default";
        interactionVersion++;
        return;
      }
      if (drag.kind === "bias") {
        const w = st.waypoints[drag.index];
        if (!w) return;
        if (!drag.moved) { st.beginGesture(); drag.moved = true; }
        const [fx, fy] = t.pxToField(px, py);
        // a differential drive leaves its start along its heading, so its start bias stays on it.
        const bias = draggedBias(w, drag.end, { x: fx, y: fy }, drag.offset,
          { snap: e.shiftKey, ...(drag.index === 0 && differentialRobot() ? { headingRad: waypointHeading(st, 0) } : {}) });
        st.updateWaypoint(drag.index, { bias });
        return;
      }
      let [fx, fy] = t.pxToField(px, py);
      let guides: SnapGuide[] = [];
      if (shouldSnap(st.snapEnabled, e.ctrlKey || e.metaKey)) {
        // snap against every waypoint except the one in hand.
        const r = snapToCandidates(fx, fy, st.waypoints.filter((_, j) => j !== drag.index));
        fx = r.x; fy = r.y; guides = r.guides;
      }
      st.setActiveGuides(guides);
      st.moveWaypoint(drag.index, fx, fy);
    };
    const onUp = (e?: PointerEvent) => {
      finishZoneDrag(true, e?.shiftKey ?? false);
      finishRotation(true);
      finishTargetDrag(true);
      if (dragRef.current) { st0().endGesture(); if (dragRef.current.kind === "bias") { canvas.style.cursor = "grab"; interactionVersion++; } }
      dragRef.current = null;
    };
    const onCancel = () => { finishZoneDrag(false); finishRotation(false); finishTargetDrag(false); onUp(); };
    // a double-click on a bias handle clears the bias, as one undo step; the
    // handles stay, faint, where a drag adds a new one.
    const onDoubleClick = (e: MouseEvent) => {
      if (e.button !== 0 || dragRef.current || rotating || movingTarget) return;
      const [px, py] = eventToPx(e);
      const handle = biasAt(pathView(), px, py, window.devicePixelRatio || 1);
      if (!handle || handle.ghost) return;
      const st = st0();
      st.beginGesture();
      st.updateWaypoint(handle.index, { bias: undefined });
      st.endGesture();
      canvas.title = biasHint(false);
      interactionVersion++;
    };
    // Escape, Undo or Redo during a drag cancels the drag first: a waypoint
    // goes back to where the drag began, with no undo entry, and a turn or a
    // rotation target's slide is dropped. The key does nothing else.
    const onKey = (e: KeyboardEvent) => {
      if (!rotating && !movingTarget && !dragRef.current && !zoneDrag) return;
      if (!cancelsDrag(e, true)) return;
      e.preventDefault(); e.stopImmediatePropagation();
      finishZoneDrag(false); finishRotation(false); finishTargetDrag(false);
      if (dragRef.current) { dragRef.current = null; st0().cancelGesture(); interactionVersion++; }
    };
    const onLeave = () => {
      if (!dragRef.current && !rotating && !movingTarget && !zoneDrag) { st0().setHover(null); rotationHot = false; biasHot = false; hoverEventKey = null; zoneHot = null; interactionVersion++; canvas.title = ""; }
    };

    canvas.addEventListener("pointerdown", onDown);
    canvas.addEventListener("pointermove", onMove);
    canvas.addEventListener("pointerup", onUp);
    canvas.addEventListener("pointercancel", onCancel);
    canvas.addEventListener("lostpointercapture", onCancel);
    canvas.addEventListener("pointerleave", onLeave);
    canvas.addEventListener("dblclick", onDoubleClick);
    canvas.addEventListener("keydown", onCanvasKey);
    window.addEventListener("blur", onCancel);
    window.addEventListener("keydown", onKey, true);

    const loop = (now: number) => {
      const dt = last ? (now - last) / 1000 : 0; last = now;
      let st = useEditorStore.getState();
      if (rotating && !rotationValid()) finishRotation(false);
      if (movingTarget && !targetDragValid()) finishTargetDrag(false);
      if (pendingHeading && pendingAt(st, pendingHeading.index) == null) pendingHeading = null;
      const runs = runRef.current?.commands;
      if (!scheduledInputs || scheduledInputs.plan !== st.plan || scheduledInputs.waypoints !== st.waypoints || scheduledInputs.runs !== runs) {
        scheduledInputs = { plan: st.plan, waypoints: st.waypoints, runs };
        scheduled = st.plan ? buildPathTimeline(st.plan, st.waypoints, runs) : null;
      }
      const discontinuity = clockInputs.timeline !== scheduled || clockInputs.seek !== st.seekVersion
        || clockInputs.path !== st.pathId || clockInputs.view !== viewRef.current;
      if (discontinuity) {
        clock.reset(); framePlayer.reset();
        clockInputs.timeline = scheduled; clockInputs.seek = st.seekVersion;
        clockInputs.path = st.pathId; clockInputs.view = viewRef.current;
      }
      let elapsedFrom: number | undefined;
      if (st.playing && scheduled && !discontinuity) {
        const prefs = usePlaybackPrefs.getState();
        const loops = prefs.loop.path && !practiceRealm();
        const step = clock.advance(st.cursorT, dt * prefs.speed, scheduled.totalS, loops);
        elapsedFrom = step.elapsedFrom;
        useEditorStore.setState({ cursorT: step.time });
        if (!loops && step.time >= scheduled.totalS) st.setPlaying(false);
        st = useEditorStore.getState();
      }

      const W = canvas.width, H = canvas.height, dpr = window.devicePixelRatio || 1;
      const base = transform();
      const shownFrom = viewRef.current;
      const t = pathTransform(base, shownFrom);
      const shown = (heading: number) => viewHeading(heading, shownFrom);
      const layer = underlayRef.current;
      const rc = useRobotStore.getState().config;
      const settings = useSettingsStore.getState();
      const commands = useBindingsStore.getState().bindings.commands;
      const theme = activeTheme();
      if (!flashInputs || flashInputs.scheduled !== scheduled || flashInputs.commands !== commands || flashInputs.theme !== theme) {
        flashInputs = { scheduled, commands, theme };
        flashes = scheduled ? commandFlashes(scheduled, commands, theme) : [];
      }
      const reduced = motion?.matches ?? false;
      if (framePlayer.needsSample(scheduled, flashes, st.cursorT, st.playing, reduced)) {
        framePlayer.sample(scheduled, flashes, st.cursorT, st.playing, now, reduced, elapsedFrom);
      }
      const playback = framePlayer.frame;
      const { flash } = playback;
      const accent = theme.colors.selection;
      // the field's art dims while a route is drawn over it: a plan, or the chords between two waypoints.
      const fieldChanged = field.draw(W, H, base, base.maxX - base.minX, base.maxY - base.minY, dpr,
        st.waypoints.length >= 2 || underlayRef.current != null);
      const inputs = [st, rc, settings, commands, theme, flash.alpha, flash.color, resizeVersion, interactionVersion, shownFrom, layer, flagRef.current, runRef.current, colorRef.current,
        W, H, dpr, base.scale, ...base.fieldToPx(0, 0)];
      if (!fieldChanged && inputs.every((value, index) => Object.is(value, rendered[index]))) {
        raf = requestAnimationFrame(loop);
        return;
      }
      rendered = inputs;
      if (rotationHot) canvas.title = rotationHint();

      const currentDoc = selectActivePackDoc(usePackStore.getState());
      if (currentDoc !== packDoc) { packDoc = currentDoc; pack = currentDoc ? packDocView(currentDoc) : null; }
      const plan = st.plan;
      const team = settings.team;
      const R = robotArtParse(rc);
      const routeData = routeFor(st);
      const turning = rotating?.selection.kind === "wp" ? rotating.selection : null;
      const rotatingWp = turning?.index ?? null;
      const rotatingHeading = turning ? rotating!.gesture.headingRad : undefined;
      const headingOverride = (i: number) => rotatingWp === i ? rotatingHeading! : pendingAt(st, i);
      const zoneHover = st.hover?.kind === "zone" ? st.hover.id : null;
      // the regions' labels name a keep-in in the editor's names, so Simple names redraws them.
      const routeColor = colorRef.current;
      // the field draws the real plan, during a drag too: each move plans
      // again, and the latest plan stands until the next one lands, so
      // nothing jumps when the pointer rests or lets go.
      const routeInputs = [routeData, st.waypoints, st.avoidZones, st.selectedZone, zoneHover, R, team, theme, settings.simpleNames, pack, flagRef.current,
        routeColor, routeColor ? st.selected : null, routeColor ? st.multi : null,
        rotatingWp, rotatingHeading, pendingHeading, shownFrom, resizeVersion, W, H, dpr, base.scale, ...base.fieldToPx(0, 0)];
      if (!routeInputs.every((value, index) => Object.is(value, routeRendered[index]))) {
        routeRendered = routeInputs;
        if (route.width !== W) route.width = W;
        if (route.height !== H) route.height = H;
        drawRouteLayer(routeCtx, t, st, routeData, R, team, accent, pack, dpr, W, H, headingOverride, shown, flagRef.current, routeColor);
      }
      ctx.clearRect(0, 0, W, H);
      if (layer) {
        const underInputs = [layer, theme, resizeVersion, W, H, dpr, base.scale, ...base.fieldToPx(0, 0)];
        if (!underInputs.every((value, index) => Object.is(value, underRendered[index]))) {
          underRendered = underInputs;
          if (under.width !== W) under.width = W;
          if (under.height !== H) under.height = H;
          underCtx.clearRect(0, 0, W, H);
          layer.draw(underCtx, base, dpr, W, H);
          if (layer.shade) {
            if (shade.width !== W) shade.width = W;
            if (shade.height !== H) shade.height = H;
            shadeCtx.clearRect(0, 0, W, H);
            layer.shade(shadeCtx, base, dpr, W, H);
          }
          if (back.width !== W) back.width = W;
          if (back.height !== H) back.height = H;
          backCtx.clearRect(0, 0, W, H);
          if (layer.shade) backCtx.drawImage(shade, 0, 0);
          backCtx.save(); backCtx.globalAlpha = layer.opacity ?? 1; backCtx.drawImage(under, 0, 0); backCtx.restore();
        }
        ctx.drawImage(back, 0, 0);
      }
      ctx.drawImage(route, 0, 0);

      if (plan && routeData && playback.pose) {
        // the route pass leaves round caps on its context; the overlay strokes
        // below were drawn with the same setting when the two shared a canvas.
        ctx.lineCap = "round";
        const { wpIdx, extBySegment, moduleAngles } = routeData;
        // the playback-cursor robot: accent-coloured, front edge marked
        const cur = playback.pose;
        const [cpx, cpy] = t.fieldToPx(cur.x, cur.y);
        const curIdx = sampleIndexAtTime(plan, playback.time);
        const pendingPose = pendingHeading ? st.waypoints[pendingHeading.index] : null;
        const cursorAtPending = pendingPose && Math.hypot(cur.x - pendingPose.x, cur.y - pendingPose.y) < 0.01;
        if (!rotating && !cursorAtPending) robotArtDraw(ctx, cpx, cpy, t.scale, shown(cur.headingRad), R, {
          team, accent, view: "footprint", chassisStroke: accent, chassisFill: rgba(accent, 0.22), front: true, commandFlash: flash,
          extension: extensionForSample(extBySegment, wpIdx, curIdx),
          moduleAngles: moduleAngles.at(curIdx, cur.headingRad),
        });

        const targets = movingTarget ? st.rotTargets.map(r => r === movingTarget?.original ? draggedTarget(movingTarget) : r) : st.rotTargets;
        const markers = (differentialRobot() ? [] : rotationMarkersForPlan(plan, st.waypoints, targets)).map(m => rotating?.selection.kind === "rot" && rotating.selection.original.id === m.id
          ? { ...m, ...rotating.gesture.pose, headingRad: rotating.gesture.headingRad } : m);
        drawRotationMarkers(ctx, markers.map((m) => ({ ...m, headingRad: shown(m.headingRad) })), t, dpr, R, team, accent, st.selectedRot);
      }

      // before a plan, a robot at every waypoint.
      if (!plan || plan.count < 2) st.waypoints.forEach((w, i) => {
        const stroke = routeColor ?? waypointStroke(i, st.waypoints.length - 1, theme);
        const [wx, wy] = t.fieldToPx(w.x, w.y);
        const h = rotatingWp === i ? rotatingHeading! : waypointHeading(st, i);
        ctx.save(); ctx.globalAlpha = 0.9;
        robotArtDraw(ctx, wx, wy, t.scale, shown(h), R, { team, accent, view: "footprint", chassisStroke: stroke, chassisFill: `${stroke}38`, front: i === 0 || w.heading !== "any" });
        ctx.restore();
      });

      // snap guides: the alignment the in-flight drag locked onto. Drawn under
      // the markers so the dragged dot stays on top.
      drawSnapGuides(ctx, t, st.activeGuides, base, dpr,
        theme.colors.rotation, ringRadiusPx("waypoint", t, dpr) + 2 * dpr);

      // the zones' grips, under the waypoints: the selected zone's resize and
      // move grips, and the move grip under the pointer.
      const zoneGrips = toolsRef.current && st.tool === "select" && !st.codeBlocked && !st.codeInvalid;
      if (zoneGrips) for (const zone of shapedZones(st)) {
        const selected = sameZoneRef(zone.ref, st.selectedItem);
        const hot = zoneHot?.kind === "shape" && sameZoneRef(zoneHot.ref, zone.ref) ? zoneHot.part : null;
        if (selected || hot) drawZoneGrips(ctx, zone.shape, t, dpr, accent, { resize: selected, hot });
      }

      // waypoint markers
      const wpR = pointRadiusPx("waypoint", t, dpr);
      const wpRing = ringRadiusPx("waypoint", t, dpr);
      const hovered = st.hover;
      const selectedRing = (x: number, y: number) => drawPointRing(ctx, x, y, wpRing, "#efefef", 2 * dpr);
      const hoverRing = (x: number, y: number) => drawPointRing(ctx, x, y, wpRing + 3 * dpr, theme.colors.rotation, 1.5 * dpr);
      st.waypoints.forEach((w, i) => {
        const [wx, wy] = t.fieldToPx(w.x, w.y);
        const on = i === st.selected || st.multi.includes(i);
        drawWaypointDot(ctx, wx, wy, wpR, routeColor ? on ? theme.colors.selection : routeColor : i === 0 ? theme.colors.selection : theme.colors.trajectory);
        // one selection treatment for every selectable kind: a white ring.
        if (i === st.selected || st.multi.includes(i)) selectedRing(wx, wy);
        // one hover treatment for every selectable kind: a teal ring outside it.
        if (hovered?.kind === "wp" && hovered.index === i) hoverRing(wx, wy);
        // set from a named pose: a teal double ring.
        if (w.poseId) {
          ctx.strokeStyle = theme.colors.rotation; ctx.lineWidth = 1.5 * dpr;
          ctx.beginPath(); ctx.arc(wx, wy, wpRing + 1.5 * dpr, 0, Math.PI * 2); ctx.stroke();
          ctx.beginPath(); ctx.arc(wx, wy, wpRing + 4 * dpr, 0, Math.PI * 2); ctx.stroke();
        }
      });

      // what happens along the route: each command, arrival hold, end condition,
      // terrain crossing and speed zone, as a tick across the line or a band beside
      // it, each with its chip, kept off the waypoint dots.
      const marks = eventMarksFor(st, t, dpr);
      const openRun = runRef.current?.open;
      const selectedCrossing = st.selectedItem?.kind === "crossing" ? crossingKey(st, st.selectedItem) : null;
      const selectedEvents = new Set<string>([...(st.selectedHook ? [`event:${st.selectedHook.eventId}`] : []), ...(st.selectedZone ? [`zone:${st.selectedZone}`] : []),
        ...(selectedCrossing ? [selectedCrossing] : []), ...(openRun ? [`run:${openRun}`] : [])]);
      const hoveredEvent = st.hover?.kind === "marker" ? `event:${st.hover.eventId}` : st.hover?.kind === "zone" ? `zone:${st.hover.id}`
        : st.hover?.kind === "crossing" ? crossingKey(st, st.hover) : null;
      drawEventMarks(ctx, marks, { dpr, selected: selectedEvents, hovered: hoveredEvent, alpha: () => 1 });
      // the selected speed zone's grips on its band, and the move grip of the band under the pointer.
      if (zoneGrips) for (const mark of marks) {
        const id = mark.band && mark.keys[0].startsWith("zone:") ? mark.keys[0].slice("zone:".length) : null;
        const hot = zoneHot?.kind === "speed" && zoneHot.id === id ? zoneHot.part : null;
        const grips = id && (id === st.selectedZone || hot) ? bandGrips(mark.band!, bandInset(t, dpr)) : null;
        if (!grips) continue;
        ctx.save();
        if (id === st.selectedZone) for (const end of ["start", "end"] as const) drawSquareGrip(ctx, grips[end].px, grips[end].py, dpr, accent, hot === end);
        drawMoveGrip(ctx, grips.move.px, grips.move.py, dpr, accent, hot === "move");
        ctx.restore();
      }


      // the selected waypoint's bias handles, labelled while held or under the
      // pointer; faint at the bias a drag would start from while it has none.
      const biasIndex = st.selected != null && st.multi.length === 0 && !st.codeInvalid ? st.selected : null;
      const shownBias = biasIndex == null ? null : shownHandles(st, biasIndex);
      if (biasIndex != null && shownBias && !(shownBias.ghost && st.codeBlocked)) {
        drawBiasHandles(ctx, st.waypoints[biasIndex], shownBias.bias, t, dpr, accent, "#161616", biasHot || dragRef.current?.kind === "bias", shownBias.ghost,
          shownBias.ends, shownBias.use);
      }

      // no handle to turn while a failed parse holds the field.
      const selection = rotating?.selection ?? (st.codeInvalid ? null : selectedRotation(st));
      if (selection) {
        const pose = rotating ? { ...rotating.gesture.pose, headingRad: rotating.gesture.headingRad } : selection.pose;
        drawRotationHandle(ctx, rotationHandle(pose, R, t, dpr), dpr, accent, rotationHot || rotating != null, rotating?.gesture.headingRad);
      }
      raf = requestAnimationFrame(loop);
    };
    raf = requestAnimationFrame(loop);
    return () => {
      onCancel();
      cancelAnimationFrame(raf); stopObserving(); field.dispose();
      route.width = 0; route.height = 0;
      under.width = 0; under.height = 0; shade.width = 0; shade.height = 0; back.width = 0; back.height = 0;
      canvas.removeEventListener("contextrestored", resize);
      canvas.removeEventListener("pointerdown", onDown);
      canvas.removeEventListener("pointermove", onMove);
      canvas.removeEventListener("pointerup", onUp);
      canvas.removeEventListener("pointercancel", onCancel);
      canvas.removeEventListener("lostpointercapture", onCancel);
      canvas.removeEventListener("pointerleave", onLeave);
      canvas.removeEventListener("dblclick", onDoubleClick);
      canvas.removeEventListener("keydown", onCanvasKey);
      window.removeEventListener("blur", onCancel);
      window.removeEventListener("keydown", onKey, true);
    };
  }, [transform, pathView]);

  return (
    <FieldViewport view={view} canvasRef={ref} fieldRef={fieldRef} fieldKey={<PathFieldKey />} getTransform={pathView} documentKey={pathId}
      canvasProps={{ "aria-label": "Path field", style: { cursor: view.pan ? "grab" : "crosshair" }, "data-testid": "field-canvas" }} />
  );
}
