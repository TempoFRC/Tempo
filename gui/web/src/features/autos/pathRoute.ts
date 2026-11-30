import { coreAuthoring } from "../../planner/coreAuthoring";
// a path as the route check sees it: where its emitted Composer starts and
// ends, the heading it ends on, and what the join to the route after it
// reads of its ends, by the rules the robot libraries apply to the calls
// codegen.ts emits for it.
import { codeDrivetrain, tankDropsHeading } from "../paths/tankHeadings";
import type { PathProject } from "../../workspace/projectStore";
import type { ComposerRouteDefinition, LegCrossings, RouteEndJoin, RouteStartJoin } from "./routeSummary";
import { headingTargets, lockMarkers } from "../paths/rotationLocks";
import { activePackOrigin } from "../packs/packStore";
import { biasVector, waypointBias } from "../paths/bias";
import { pathLegLimits, resolvedPathLimits } from "../paths/pathLimits";
import { plannedAngularLimits } from "../robot/angularLimits";
import { useRobotStore } from "../robot/robotStore";
import { DEFAULT_JOIN_TOLERANCE } from "./flowJoins";

/** every editor path resolves its runtime alliance from the robot's config. */
export const EDITOR_FRAME_IDENTITY = "tempo-config-alliance";

type Heading = PathProject["waypoints"][number]["heading"];

function fixedHeading(heading: Heading): number | null {
  return typeof heading === "object" && heading !== null && "fixedRad" in heading
    && typeof heading.fixedRad === "number" && Number.isFinite(heading.fixedRad)
    ? heading.fixedRad
    : null;
}

/** the heading the last crossing of the leg ending at `waypoint` fixes, or null where none does. */
function crossingHeading(waypoint: PathProject["waypoints"][number]): number | null {
  const crossed = (waypoint.crossings ?? []).filter((crossing) => crossing.target?.headingRad != null);
  return crossed.at(-1)?.target?.headingRad ?? null;
}

/**
 * The authored route exit after the core resolves Rotation Locks, dynamic aim
 * carry and crossing headings. A leg that holds its heading and crosses terrain
 * at a named heading turns to it for the terrain and keeps it, and the legs
 * after it that hold start there (the runtime's `carry_crossing_headings` and
 * `segment_end_heading`). Whether the route has a static exit heading at all
 * is the core's `headings` answer, which reads no crossings.
 */
export function exitHeading(path: PathProject, differential = false): number | null {
  const waypoints = path.waypoints;
  let chain = waypoints.length > 0 ? fixedHeading(waypoints[0].heading) ?? 0 : 0;
  // the heading the robot holds after the last crossing that fixed one, where
  // no leg since has turned on its own
  let crossed: number | null = null;
  const legs = [];
  for (let leg = 1; leg < waypoints.length; leg++) {
    const frames: number[][] = [];
    let aims = false;
    for (const target of headingTargets(path.rotTargets ?? [])) {
      if (target.segment !== leg) continue;
      if (target.kind === "aim") aims = true;
      else if (target.kind === "angle") frames.push([target.at, target.rad]);
    }
    const heading = differential && tankDropsHeading(waypoints, leg) ? "any" : waypoints[leg].heading;
    const end = fixedHeading(heading);
    if (end !== null) frames.push([1, end]);
    frames.sort((a, b) => a[0] - b[0]);
    aims ||= typeof heading === "object" && heading !== null && "facePoint" in heading;
    const rotationLocks = lockMarkers(path.rotTargets ?? []).filter((m) => m.segment === leg)
      .map(({ at, kind }) => ({ at, kind }));
    legs.push({ rotation: { startHeadingRad: chain, faceTravel: false, keyframes: frames },
      differential, hasAim: aims, rotationLocks });
    // a leg whose waypoint names no heading and that nothing later turns
    // holds the heading it starts at
    const holds = frames.length === 0 && !aims && rotationLocks.length === 0 && !differential;
    crossed = holds ? crossingHeading(waypoints[leg]) ?? crossed : null;
    chain = frames.at(-1)?.[1] ?? chain;
  }
  if (!legs.length) return chain;
  const exit = coreAuthoring<{ exitHeading: number | null }>({ op: "headings", legs }).exitHeading;
  return exit === null || crossed === null ? exit : crossed;
}

/** the first leg's waypoint id and the last's, which a run's leg commands name. */
function legIds(path: PathProject): { first?: string; last?: string } {
  return { first: path.waypoints[1]?.id, last: path.waypoints.at(-1)?.id };
}

/**
 * what the join after the route reads of its end, and the join before it of
 * its start, in the path's own frame (flowJoins.ts); undefined for a path the
 * limits cannot be read for.
 */
function routeJoins(path: PathProject): { exitJoin: RouteEndJoin; entryJoin: RouteStartJoin } | undefined {
  const waypoints = path.waypoints;
  const count = waypoints.length;
  if (count < 2) return undefined;
  const config = useRobotStore.getState().config;
  const differential = codeDrivetrain() === "differential";
  let limits;
  try {
    const angular = differential ? { maxAngularVelocityRadS: 0, maxAngularAccelerationRadS2: 0 } : plannedAngularLimits(config);
    limits = pathLegLimits({ ...path, ...resolvedPathLimits(path, angular) }, undefined, angular);
  } catch {
    return undefined;
  }
  const last = waypoints[count - 1];
  const first = waypoints[1];
  const named = (phase: "before" | "after", waypoint: typeof last) =>
    (waypoint.events ?? []).some((event) => event.phase === phase && event.name.trim());
  // the point the route arrives at its end from: the last waypoint's bias
  // reached back, else the waypoint before it
  const arriving = waypointBias(waypoints, count - 1);
  const [bx, by] = arriving ? biasVector(arriving) : [0, 0];
  const before = arriving ? { xM: last.x - bx, yM: last.y - by } : { xM: waypoints[count - 2].x, yM: waypoints[count - 2].y };
  const leaving = waypointBias(waypoints, 0);
  const [ax, ay] = leaving ? biasVector(leaving) : [0, 0];
  const after = leaving ? { xM: waypoints[0].x + ax, yM: waypoints[0].y + ay } : { xM: first.x, yM: first.y };
  const junction = last.junction;
  const fraction = junction?.type === "stop" || junction?.type === "wait" ? 0 : Math.max(0, junction?.fraction ?? 1);
  // what the core reads of a leg's crossings to decide whether it holds a
  // crossing's heading (route_join_query's lastLeg and nextFirstLeg)
  const crossingLeg = (index: number): LegCrossings => ({
    crossings: (waypoints[index].crossings ?? []).map((crossing) => ({
      target: crossing.target ? [crossing.target.xM, crossing.target.yM] as [number, number] : null,
      heading: crossing.target?.headingRad ?? null,
    })),
    turns: fixedHeading(waypoints[index].heading) !== null
      || headingTargets(path.rotTargets ?? []).some((target) => target.segment === index),
    faceTravel: differential,
  });
  const [toleranceM, toleranceRad] = last.tolerance ? [last.tolerance.transM, last.tolerance.rotRad] : DEFAULT_JOIN_TOLERANCE;
  return {
    exitJoin: {
      before, fraction, toleranceM, toleranceRad,
      topMps: limits[count - 1].maxV, accelMps2: limits[count - 1].maxA, endVelocityMps: limits[count - 1].endVel,
      stops: named("after", last) || !!last.arriveWith?.command.trim(),
      lastLeg: crossingLeg(count - 1),
      lastLegId: legIds(path).last,
    },
    entryJoin: {
      after,
      headingFree: first.heading === "any" && !headingTargets(path.rotTargets ?? []).some((target) => target.segment === 1),
      topMps: limits[1].maxV,
      stayWithin: !!first.keepIn,
      firstLeg: crossingLeg(1),
      runsBefore: named("before", first),
      firstLegId: legIds(path).first,
    },
  };
}

/** the route check's view of a path; undefined for a path with no waypoints. */
export function pathRoute(path: PathProject | undefined): ComposerRouteDefinition | undefined {
  const first = path?.waypoints[0];
  const last = path?.waypoints.at(-1);
  if (!path || !first || !last) return undefined;
  const joins = routeJoins(path);
  return {
    id: path.id,
    name: path.name,
    // a start without a fixed heading starts at 0, as the emitted startAt() does.
    entry: { xM: first.x, yM: first.y, headingRad: fixedHeading(first.heading) ?? 0 },
    exit: { xM: last.x, yM: last.y, headingRad: exitHeading(path, codeDrivetrain() === "differential") },
    originAlliance: path.origin ?? "blue",
    frameIdentity: EDITOR_FRAME_IDENTITY,
    allianceGeometry: { fieldLen: path.fieldLen, fieldWid: path.fieldWid, origin: activePackOrigin() },
    ...(joins ?? {}),
  };
}
