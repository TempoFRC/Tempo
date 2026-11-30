// How one Setlist route joins the drive step after it, decided by the core
// (route_join_query in rust/wasm, over tempo_core::route_join): whether the
// route ends moving into the next route, into a drive to its start, or at
// rest, and whether a connecting drive runs. The robot makes the same test
// from the authored routes as a route chooses whether to end moving
// (AutoRuntime::flow_into), and from the live pose as the next route starts
// (tests/fixtures/sequencing/routeJoins.json).
import { route_join_query } from "@pkg/wasm.js";
import type { RobotConfig } from "../robot/robotStore";
import { robotOutline } from "../robot/robotOutline";
import type { LegCrossings } from "./routeSummary";

/** the arrival tolerance a route's last leg keeps without an Arrive within: 5 cm and 3 degrees. */
export const DEFAULT_JOIN_TOLERANCE: readonly [number, number] = [0.05, 3 * (Math.PI / 180)];

/**
 * the moving handover distance of a leg with no replanning settings of its
 * own: the tracking error that starts its replan, which robot code derives
 * from the default arrival tolerance and the robot's outline (three times the
 * tolerance, or 0.4 of the outline's circumradius where that is larger).
 */
export function joinReachM(config: RobotConfig): number {
  return Math.max(3 * DEFAULT_JOIN_TOLERANCE[0], 0.4 * (robotOutline(config)?.circumradiusM ?? 0));
}

export interface JoinQuery {
  /** the route's last target, and the point it arrives there from. */
  end: { xM: number; yM: number };
  before: { xM: number; yM: number };
  /** the heading it ends on; null where that is dynamic. */
  endHeadingRad: number | null;
  /** the next drive's start, and where it leaves the start for. */
  start: { xM: number; yM: number; headingRad: number };
  after: { xM: number; yM: number };
  nextStartFree: boolean;
  /** the through share at the route's last waypoint; 0 stops there. */
  fraction: number;
  tolerance: readonly [number, number];
  differential: boolean;
  reachM: number;
  /** the route's last leg's, the next route's first leg's and a drive to its start's top speeds. */
  topMps: readonly [number, number, number];
  endVelocityMps: number;
  accelMps2: number;
  /** the route ends at rest whatever the geometry. */
  stops: boolean;
  /** the route's last leg's and the next route's first leg's crossings, which the core reads. */
  lastLeg?: LegCrossings;
  nextFirstLeg?: LegCrossings;
}

export interface JoinDecision {
  /** the route ends moving. */
  flows: boolean;
  /** into the next route itself, rather than into a drive to its start. */
  joins: boolean;
  /** a drive to the next route's start runs before it. */
  connect: boolean;
  /** the speed the join carries before the plans on both sides lower it; 0 at rest. */
  capMps: number;
  /**
   * a drive to the next route's start runs where the route ends at rest after
   * all, as one whose negotiated exit falls to rest does: the binding then
   * tests the join without the moving handover distance.
   */
  connectAtRest: boolean;
}

export function decideJoin(query: JoinQuery): JoinDecision {
  return JSON.parse(route_join_query(JSON.stringify({
    end: [query.end.xM, query.end.yM],
    before: [query.before.xM, query.before.yM],
    endHeading: query.endHeadingRad,
    start: [query.start.xM, query.start.yM, query.start.headingRad],
    nextStartFree: query.nextStartFree,
    after: [query.after.xM, query.after.yM],
    fraction: query.fraction,
    tolerance: query.tolerance,
    differential: query.differential,
    reachM: query.reachM,
    topMps: query.topMps,
    endVelocityMps: query.endVelocityMps,
    accelMps2: query.accelMps2,
    stops: query.stops,
    ...(query.lastLeg ? { lastLeg: query.lastLeg } : {}),
    ...(query.nextFirstLeg ? { nextFirstLeg: query.nextFirstLeg } : {}),
  }))) as JoinDecision;
}
