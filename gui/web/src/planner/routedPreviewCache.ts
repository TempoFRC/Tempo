// A selected pack requires obstacle-aware planning. Geometry-only previews
// are available only without a pack or explicit terrain and zone constraints.

import type { PlannerService, PlanResult, RoutedPlanRequest } from "./types";
import { standardControlIssue } from "../features/paths/standardControl";
import { buildRoutedPlanRequest, type RoutedPlanInputs } from "./buildRoutedPlanRequest";
import { buildPlanRequest } from "./buildPlanRequest";
import { lockMarkers } from "../features/paths/rotationLocks";
import { usePackStore, selectActivePack, selectActivePackDoc } from "../features/packs/packStore";
import { namedAreaBounds } from "../features/packs/resolveShapes";
import { useRobotStore } from "../features/robot/robotStore";
import { useBindingsStore } from "../features/bindings/bindingsStore";
import { planningFootprint } from "../features/robot/planningFootprint";
import { withJunctionHolds } from "./junctionHolds";
import { buildEffectMap, type EffectMap } from "../features/bindings/extensionResolve";
import { segmentExtensions } from "../canvas/robot/extensionPreview";
import type { Waypoint, RobotExtensionSpec } from "../features/paths/pathEditorStore";
import type { PreviewFootprint } from "./buildRoutedPlanRequest";
import { resolvedPathLimits, robotAngularLimits, withinRobotLimits } from "../features/paths/pathLimits";
import { angularLimitsIssue } from "../features/robot/angularLimits";
import { pathLimitsIssue } from "../features/paths/pathLimitIssues";
import { correctlyRoundedHypot } from "../features/robot/correctlyRoundedHypot";

/** farthest bumper corner from the drivetrain origin, or NaN for invalid dimensions. */
export function robotPlanningRadiusM(): number {
  return planningFootprint(useRobotStore.getState().config)?.radiusM ?? NaN;
}

/**
 * bumper geometry and each leg's extension, resolved from commands and
 * assignments, or `legs` when given: one per waypoint, index 0 the start,
 * such as a Setlist run's own (runLegExtensions).
 */
export function previewFootprint(waypoints: readonly Waypoint[], effects?: EffectMap, legs?: readonly (RobotExtensionSpec | null)[]): PreviewFootprint {
  const cfg = useRobotStore.getState().config;
  const footprint = planningFootprint(cfg);
  const fx = effects ?? buildEffectMap(useBindingsStore.getState().bindings.commands, cfg.extensions ?? []);
  const perSegment = legs ? [...legs] : segmentExtensions(waypoints as Waypoint[], fx);
  const ext: RobotExtensionSpec = { frontM: 0, backM: 0, leftM: 0, rightM: 0 };
  const widen = (e: RobotExtensionSpec | null | undefined) => {
    if (!e) return;
    ext.frontM = Math.max(ext.frontM, e.frontM || 0); ext.backM = Math.max(ext.backM, e.backM || 0);
    ext.leftM = Math.max(ext.leftM, e.leftM || 0); ext.rightM = Math.max(ext.rightM, e.rightM || 0);
  };
  const legExtensions = perSegment.slice(1);
  legExtensions.forEach(widen);
  return { vertices: footprint?.vertices.map(({ x_m, y_m }) => [x_m, y_m]) ?? [], extension: ext, legExtensions };
}

type LoadKey =
  | { kind: "pack"; id: string; updatedAt: number; toml: string; radius: number }
  | { kind: "empty"; extent: number; radius: number };
type PackLoad = { key: LoadKey; ok: Promise<boolean>; reason?: string };
// each planner owns one replaceable worker-side pack slot.
const loads = new WeakMap<PlannerService, PackLoad>();

/** field-by-field comparison: the TOML is compared as a string, which is a
 *  pointer check for the store's own instance, and a NaN radius matches itself. */
function sameLoadKey(a: LoadKey, b: LoadKey): boolean {
  if (a.kind !== b.kind || !Object.is(a.radius, b.radius)) return false;
  if (a.kind === "pack" && b.kind === "pack") return a.id === b.id && a.updatedAt === b.updatedAt && a.toml === b.toml;
  return a.kind === "empty" && b.kind === "empty" && a.extent === b.extent;
}

/** an explicit retry reloads a failed pack without retrying it on every edit. */
export function invalidateActivePackLoad(planner: PlannerService): void {
  loads.delete(planner);
}

function activePackLoad(planner: PlannerService): PackLoad | undefined {
  const st = usePackStore.getState();
  const pack = selectActivePackDoc(st);
  if (!pack) return undefined;
  const radius = robotPlanningRadiusM();
  const key: LoadKey = { kind: "pack", id: pack.id, updatedAt: pack.updatedAt, toml: pack.toml, radius };
  const prev = loads.get(planner);
  if (prev && sameLoadKey(prev.key, key)) return prev;
  if (!Number.isFinite(radius)) {
    const load = { key, ok: Promise.resolve(false), reason: "Robot frame dimensions must be greater than zero and bumper thicknesses must be zero or greater." };
    loads.set(planner, load);
    return load;
  }
  let toml: string | null = null;
  let reason: string | undefined;
  try {
    toml = st.getActivePackToml();
  } catch (error) {
    reason = error instanceof Error ? error.message : String(error);
  }
  const load: PackLoad = { key, ok: Promise.resolve(false), reason };
  if (toml !== null) {
    load.ok = planner.loadPack(toml, radius).then(() => true, (error) => {
      load.reason = error instanceof Error ? error.message : String(error);
      return false;
    });
  }
  loads.set(planner, load);
  return load;
}

/** An empty field applies leg and angular limits without a selected game pack. */
function emptyFieldLoad(planner: PlannerService, inputs: RoutedPlanInputs): PackLoad {
  const radius = robotPlanningRadiusM();
  const invalid = inputs.waypoints.findIndex((w) => !Number.isFinite(w.x) || !Number.isFinite(w.y));
  if (invalid >= 0) throw new Error(`Waypoint ${invalid} has an invalid position.`);
  const extent = 2 ** Math.ceil(Math.log2(Math.max(64,
    ...inputs.waypoints.flatMap((w) => [Math.abs(w.x) + 32, Math.abs(w.y) + 32]))));
  const key: LoadKey = { kind: "empty", extent, radius };
  const previous = loads.get(planner);
  if (previous && sameLoadKey(previous.key, key)) return previous;
  const load: PackLoad = { key, ok: Promise.resolve(false) };
  const toml = `[meta]\nname = "Preview"\nyear = 0\nversion = 1\n[field]\nlengthM = ${extent * 2}\nwidthM = ${extent * 2}\norigin = "fieldCenter"\nsymmetry = "rotational"`;
  load.ok = planner.loadPack(toml, radius).then(() => true, (error) => {
    load.reason = error instanceof Error ? error.message : String(error);
    return false;
  });
  loads.set(planner, load);
  return load;
}

/** ensure the active pack is loaded into `planner`'s worker. Memoized per
 *  planner on pack id, revision, contents, and robot radius. A failed load
 *  stays failed until those inputs change or an explicit retry clears it. */
export function ensureActivePackLoaded(planner: PlannerService): Promise<boolean> {
  return activePackLoad(planner)?.ok ?? Promise.resolve(false);
}

export interface RoutedPreviewResult {
  plan: PlanResult;
  /** true when `plan` is the routed (obstacle-aware) pipeline's output. */
  routed: boolean;
  /** why the routed plan was not used, when it was not: the planner's own
   *  message. "target has unknown field cross" and "no route: pathfinding could
   *  not connect..." are separate problems with separate fixes, so the notice
   *  carries the message verbatim. */
  reason?: string;
}

export class TerrainTargetPreviewError extends Error {
  constructor(reason: string) {
    super(`Terrain target could not be planned: ${reason}`);
    this.name = "TerrainTargetPreviewError";
  }
}

/** plan against the selected pack, rejecting load and routing failures.
 *  without a pack, unconstrained paths can preview geometry (routed: false).
 *  An aborted `signal` rejects with the abort and plans no fallback. */
/** whether the route chooses a heading the plain preview cannot show: an Any
 *  waypoint on a mecanum drive, which turns to face its travel, or one before
 *  a later fixed heading or rotation target, which it starts turning toward. */
function chosenHeadings(inputs: RoutedPlanInputs): boolean {
  const { waypoints } = inputs;
  return waypoints.some((w, i) => i > 0 && w.heading === "any" && (!!inputs.mecanum
    || waypoints.slice(i + 1).some((later) => typeof later.heading === "object" && "fixedRad" in later.heading)
    || (inputs.rotTargets ?? []).some((target) => target.kind === "angle" && target.segment > i)));
}

export async function planPreviewRouted(
  planner: PlannerService,
  inputs: RoutedPlanInputs,
  samples = 240,
  signal?: AbortSignal,
): Promise<RoutedPreviewResult> {
  return planRouteOnce(planner, inputs, samples, signal);
}

/** `inputs` with the robot-wide limits, margin and footprint a routed plan resolves, each as the
 *  robot runs it; throws on the inputs a plan refuses. */
function resolvedRoutedInputs(inputs: RoutedPlanInputs): RoutedPlanInputs {
  const limitsIssue = pathLimitsIssue(inputs);
  if (limitsIssue) throw new Error(limitsIssue);
  const angularLimits = inputs.drivetrain === 1
    ? { maxAngularVelocityRadS: 0, maxAngularAccelerationRadS2: 0 }
    : inputs.angularLimits ?? robotAngularLimits();
  const angularIssue = angularLimitsIssue(angularLimits);
  if (angularIssue) throw new Error(angularIssue);
  inputs = { ...inputs, ...withinRobotLimits(resolvedPathLimits(inputs, angularLimits)), angularLimits,
    obstacleMarginM: inputs.obstacleMarginM ?? useRobotStore.getState().config.obstacleMarginM ?? 0.10 };
  const controlIssue = inputs.waypoints.map(standardControlIssue).find((issue) => issue != null);
  if (controlIssue) throw new Error(controlIssue);
  return inputs;
}

/** the routed request a plan of `inputs` sends, as the drive a route flows into names it
 *  (`flowOut.next`); throws on the inputs a plan refuses. */
export function routedRequestFor(inputs: RoutedPlanInputs, samples = 240): RoutedPlanRequest {
  const resolved = resolvedRoutedInputs(inputs);
  return buildRoutedPlanRequest(resolved.footprint === undefined
    ? { ...resolved, footprint: previewFootprint(resolved.waypoints) } : resolved, samples);
}

async function planRouteOnce(
  planner: PlannerService,
  inputs: RoutedPlanInputs,
  samples: number,
  signal: AbortSignal | undefined,
): Promise<RoutedPreviewResult> {
  inputs = resolvedRoutedInputs(inputs);
  const angularLimits = inputs.angularLimits!;
  let reason: string | undefined;
  const withFootprint: RoutedPlanInputs = inputs.footprint === undefined
    ? { ...inputs, footprint: previewFootprint(inputs.waypoints) } : inputs;
  const activeLoad = activePackLoad(planner);
  const requiresPack = inputs.waypoints.some((w) => w.crossings?.length || w.keepIn)
    || inputs.avoidZones?.length || inputs.disableZones?.length || inputs.enableZones?.length;
  // the routed request, built once: what it asks of a leg decides which planner can plan the
  // path, and a request that cannot be built is refused where it would have been sent
  let request: RoutedPlanRequest | undefined;
  let requestError: unknown;
  try {
    request = buildRoutedPlanRequest(withFootprint, samples);
  } catch (error) {
    requestError = error;
  }
  // the plain preview plans one profile from the start to the path's end: a target with
  // limits or a passing speed of its own, or a speed it is reached at (a stop, a pause, a
  // slower arrival, a command that starts the next leg from rest), needs the routed planner
  const hasLegLimits = inputs.constraintZones?.length || inputs.waypoints.some((w) =>
    w.preset || w.maxVel != null || w.maxAccel != null || w.maxCentripetal != null || w.maxAngVel != null || w.maxAngAccel != null)
    || request?.targets.some((target) => target.constraints !== undefined || target.speed_cap_mps !== undefined)
    || (inputs.drivetrain !== 1 && lockMarkers(inputs.rotTargets ?? []).length > 0)
    || (inputs.drivetrain !== 1 && chosenHeadings(inputs));
  const hasAngularLimits = angularLimits.maxAngularVelocityRadS > 0 || angularLimits.maxAngularAccelerationRadS2 > 0
    || (inputs.maxOmega ?? 0) > 0 || (inputs.maxAlpha ?? 0) > 0;
  // a join the robot drives through moving is planned on an empty field too,
  // since only the routed planner plans a drive's ends moving
  const flows = !!inputs.entry || !!inputs.flowOut;
  const load = activeLoad ?? (!requiresPack && (hasLegLimits || hasAngularLimits || flows) ? emptyFieldLoad(planner, inputs) : undefined);
  const loaded = await (load?.ok ?? false);
  // A newer load can replace the worker's pack before this request resumes.
  if (load && loads.get(planner) !== load) {
    throw new Error("Game pack changed while the preview was loading.");
  }
  if (loaded) {
    const pack = selectActivePack(usePackStore.getState());
    for (const [index, region] of (inputs.avoidZones ?? []).entries()) {
      const bounds = region.kind === "zone" && pack ? namedAreaBounds(pack, region.id) : null;
      const rect = region.kind === "rect" ? region
        : region.kind === "square" ? { minX: region.cx - region.side / 2, maxX: region.cx + region.side / 2,
          minY: region.cy - region.side / 2, maxY: region.cy + region.side / 2 }
          : bounds ? { minX: bounds.min[0], minY: bounds.min[1], maxX: bounds.max[0], maxY: bounds.max[1] } : null;
      const target = inputs.waypoints.findIndex(({ x, y }, i) => i > 0 && (rect
        ? x >= rect.minX && x <= rect.maxX && y >= rect.minY && y <= rect.maxY
        : region.kind === "circle" && correctlyRoundedHypot(x - region.cx, y - region.cy) <= region.r));
      if (target > 0) {
        const name = region.kind === "zone" ? `"${region.id}"` : `${index + 1}`;
        throw new Error(`Waypoint ${target} is inside avoided zone ${name}. Move the waypoint or remove this avoidance.`);
      }
    }
    try {
      if (!request) throw requestError;
      const plan = await (signal ? planner.planRouted(request, { signal }) : planner.planRouted(request));
      return { plan: withJunctionHolds(plan, inputs.waypoints), routed: !!activeLoad,
        ...(!activeLoad ? { reason: "No game pack selected." } : {}) };
    } catch (err) {
      if (signal?.aborted) throw err;
      reason = err instanceof Error ? err.message : String(err);
    }
  } else {
    reason = load
      ? `Game pack could not be loaded${load.reason ? `: ${load.reason}` : "."}`
      : "No game pack selected.";
  }
  if (inputs.waypoints.some((waypoint) => waypoint.crossings?.length)) {
    throw new TerrainTargetPreviewError(reason ?? "the routed planner failed");
  }
  if (inputs.waypoints.some((waypoint) => waypoint.keepIn) || inputs.avoidZones?.length
    || inputs.disableZones?.length || inputs.enableZones?.length) {
    throw new Error(`Region constraints could not be planned: ${reason ?? "the routed planner failed"}`);
  }
  // the fallback preview has no held stretches; a differential drive ignores
  // Rotation Locks, so only a holonomic drive refuses
  if (inputs.drivetrain !== 1 && lockMarkers(inputs.rotTargets ?? []).length > 0) {
    throw new Error(`Rotation Locks could not be planned: ${reason ?? "the routed planner failed"}`);
  }
  if (load) throw new Error(reason ?? "Unable to plan route.");
  const plan = await planner.planPreview(buildPlanRequest({
    waypoints: inputs.waypoints,
    maxV: inputs.maxV, maxA: inputs.maxA, maxC: inputs.maxC,
    maxOmega: inputs.maxOmega, robotLimits: inputs.robotLimits, angularLimits: inputs.angularLimits,
    endVel: inputs.endVel, rotTargets: inputs.rotTargets,
    drivetrain: inputs.drivetrain,
    trackM: inputs.trackM,
  }));
  return { plan: withJunctionHolds(plan, inputs.waypoints), routed: false, reason };
}
