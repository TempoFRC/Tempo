import type { NamedCommandLookup } from "../bindings/commandLookup";
import { innerNodes, stepCommandId, TO_LEG_ID, type CheckLane, type RunCommand, type SetlistNode, type ToNode } from "./tree";
import { decideJoin, DEFAULT_JOIN_TOLERANCE } from "./flowJoins";
import { headingInAlliance, oppositeAlliance, pointInAlliance, type AllianceGeometry, type AuthoringAlliance } from "../../planner/allianceFrame";
import { toStepRoute, type ToPathFrame } from "./toStep";
import { FIELD } from "../../canvas/field/fieldRender";

export const NONE_YET = "NONE_YET" as const;
export const KNOWN = "KNOWN" as const;
export const UNKNOWN = "UNKNOWN" as const;
export type RouteKnowledge = typeof NONE_YET | typeof KNOWN | typeof UNKNOWN;

export interface RoutePose {
  xM: number;
  yM: number;
  headingRad: number;
}

export interface RouteExit {
  xM: number;
  yM: number;
  /** null means the route's static exit heading cannot be proven. */
  headingRad: number | null;
}

/** a leg's crossings as the core's join query reads them (flowJoins.ts). */
export interface LegCrossings {
  crossings: { target: [number, number] | null; heading: number | null }[];
  /** the leg names a heading of its own or a rotation target. */
  turns: boolean;
  faceTravel: boolean;
}

/** what the join after a route reads of its end (flowJoins.ts). */
export interface RouteEndJoin {
  /** the point the route arrives at its end from: its last waypoint's bias reached back, else the waypoint before. */
  before: { xM: number; yM: number };
  /** the through share of the arrival at its last waypoint; 0 where it stops there. */
  fraction: number;
  /** its last leg's arrival tolerance. */
  toleranceM: number;
  toleranceRad: number;
  /** its last leg's top speed, acceleration limit and own end speed. */
  topMps: number;
  accelMps2: number;
  endVelocityMps: number;
  /**
   * the core ends the route at rest whatever follows: a command after its
   * last leg, or an arrival handed to a command.
   */
  stops: boolean;
  /** its last leg's crossings, which the core reads for a crossing heading that ends it at rest. */
  lastLeg?: LegCrossings;
  /** the last leg's waypoint id, which a run's commands for that leg name. */
  lastLegId?: string;
}

/** what the join before a route reads of its start (flowJoins.ts). */
export interface RouteStartJoin {
  /** where the route leaves its start for: its start bias's tip, else its first target. */
  after: { xM: number; yM: number };
  /** its first leg requires no heading: its waypoint names none and no rotation target sits on it. */
  headingFree: boolean;
  /** its first leg's top speed. */
  topMps: number;
  /** its first leg keeps inside a region, so the robot enters it from rest. */
  stayWithin: boolean;
  /** its first leg's crossings, which the core reads for a crossing heading that starts it at rest. */
  firstLeg?: LegCrossings;
  /** a command runs before its first leg, so a Setlist never flows into it. */
  runsBefore: boolean;
  /** the first leg's waypoint id, which a run's commands for that leg name. */
  firstLegId?: string;
}

export interface ComposerRouteDefinition {
  id: string;
  /** human-readable definition name used only in owner-linked diagnostics. */
  name?: string;
  entry: RoutePose;
  exit: RouteExit;
  originAlliance: "blue" | "red" | "neutral";
  /** compared with exact identity (`===`); never invoked or coerced. */
  frameIdentity: unknown;
  allianceGeometry?: AllianceGeometry;
  /** absent where the route's joins read only its poses: it never flows into or out of another. */
  exitJoin?: RouteEndJoin;
  entryJoin?: RouteStartJoin;
}

export interface SetlistRouteLookup {
  composerRoute(id: string): ComposerRouteDefinition | undefined;
  /**
   * a drive-to step as a route in the alliance frame `frame`, from `from`,
   * where the step before leaves the robot, or null where that is unknown;
   * undefined for a target the editor cannot place. Absent, the step is read
   * on the lookup's field (toStepRoute).
   */
  toRoute?(step: ToNode, from: RouteExit | null, frame: AuthoringAlliance): ComposerRouteDefinition | undefined;
  setlistRoot(id: string): SetlistNode | undefined;
  namedCommands: NamedCommandLookup;
  hostSetlistId?: string;
  allianceGeometry?: AllianceGeometry;
  /**
   * a differential drive's connecting drive ends on reaching the start
   * position and leaves the heading to the route, so a gap in heading alone
   * gets no connecting drive.
   */
  differential?: boolean;
  /** the moving handover distance a route's last leg keeps (joinReachM); 0 where absent. */
  joinReachM?: number;
  /** the top speed a connecting drive plans at; joins price no drive to a start without it. */
  connectorTopMps?: number;
  /** the side of the Check `checkId` the preview follows past the Check; Yes when absent. */
  branch?: (checkId: string) => CheckLane;
}

export interface SetlistRouteIssue {
  nodeId: string;
  code:
    | "missing_composer"
    | "missing_setlist"
    | "missing_command"
    | "reference_cycle"
    | "route_frame_mismatch";
  message: string;
  /**
   * the nested auto whose own tree holds `nodeId`; absent for a node of the
   * walked root. Node ids can repeat across autos, so the id alone cannot
   * say which auto an issue is in.
   */
  setlistId?: string;
}

/**
 * a connecting drive the preview predicts before a route from the authored
 * poses, by the robot's rule (flowJoins.ts): where the previous route ends
 * outside the arrival tolerance of its last leg (5 cm and 3 degrees without
 * an Arrive within), past what a route that ends moving may pass by, or a
 * step before it leaves the robot at an unknown pose. On the robot the
 * libraries decide from the live pose as each route after the first starts;
 * when the robot is outside the tolerance, it drives from its live pose to
 * `to`, then runs the route as authored. The first route of an auto never
 * gets one.
 */
export interface RouteConnection {
  /** the step that gets the drive: the path step, or the nested-auto step whose first path it leads into. */
  nodeId: string;
  /** the path step the drive leads into; inside the nested auto when `nodeId` is a nested-auto step. */
  routeNodeId: string;
  /** the path whose start the drive ends at. */
  composerId: string;
  toName: string;
  /** that path's authored start, in the first route's alliance frame. */
  to: RoutePose;
  /** where the previous route ends, or null when the robot's pose there is unknown. */
  from: RouteExit | null;
  fromName: string | null;
  /** null when `from` is. */
  distanceM: number | null;
  /** absolute heading change; 0 when the previous route's end heading is not fixed, null when `from` is. */
  headingRad: number | null;
  /**
   * commands run between the previous route and this one whose Commands entry
   * does not say whether they drive. The preview takes these as leaving the
   * robot where the previous route ended; the robot checks where it is.
   */
  assumes?: readonly string[];
  /**
   * a Check before this route could leave the robot elsewhere: the preview
   * starts from where its Yes side leaves the robot.
   */
  predicted?: true;
  /** the route before ends moving into this drive (FlowLink). */
  flowsIn?: true;
}

/**
 * a Setlist route that ends moving into the drive step right after it: the
 * next route itself where `joins`, else the connecting drive to its start.
 * `capMps` is the speed the join carries before the plans on both sides
 * lower it.
 */
export interface FlowLink {
  /** the path step that ends moving, and the path step after it. */
  fromNodeId: string;
  toNodeId: string;
  /** the nested-auto steps whose autos run the two routes, where a link leaves or enters one. */
  fromPlace?: string;
  toPlace?: string;
  joins: boolean;
  capMps: number;
  /**
   * the drive to the next route's start the binding runs where the route
   * ends at rest after all, its exit negotiated down to rest: a start inside
   * the moving handover distance but outside the arrival tolerance.
   */
  restConnection?: RouteConnection;
}

/**
 * a route that starts where the previous one ends only if the commands run
 * between them, whose Drive command setting is not specified, leave the robot
 * in place. On the robot the route checks where the robot is as it starts and
 * drives to its start first when a command moved it.
 */
export interface AssumedJoin {
  nodeId: string;
  toName: string;
  fromName: string | null;
  assumes: readonly string[];
}

/**
 * the one leg of a drive-to step as the preview drives it: from where the
 * step before leaves the robot to the step's target. On the robot the leg is
 * planned from the live pose as the step starts, and no connecting drive runs
 * before it.
 */
export interface ToLeg {
  nodeId: string;
  /** where the step before leaves the robot, in `frame`; null when that is unknown, and the preview draws no leg. */
  from: RouteExit | null;
  /** the alliance frame the auto's routes are compared in. */
  frame: AuthoringAlliance;
  /** the name of what the leg starts from, for the step list. */
  fromName: string | null;
  /**
   * the nested-auto step whose place gives the leg its start: the first
   * drive-to step of a nested auto starts where the auto that runs it has
   * the robot, so each place it runs at has a leg of its own. Absent for a
   * leg that starts inside the auto that holds the step.
   */
  place?: string;
  /** commands run since the route before whose Commands entry does not say whether they drive (RouteConnection.assumes). */
  assumes?: readonly string[];
  /** a Check before the step could leave the robot elsewhere (RouteConnection.predicted). */
  predicted?: true;
}

export interface SetlistRouteSummary {
  state: RouteKnowledge;
  entry?: RoutePose;
  exit?: RouteExit;
  originAlliance?: ComposerRouteDefinition["originAlliance"];
  frameIdentity?: unknown;
  issues: readonly SetlistRouteIssue[];
  connections: readonly RouteConnection[];
  assumedJoins: readonly AssumedJoin[];
  /** the joins a route ends moving through, in walk order. */
  flows: readonly FlowLink[];
  /** each drive-to step's leg, by the step, in walk order. */
  toLegs: readonly ToLeg[];
  /** the field the legs were read on, which their preview paths are made on (toStepPaths). */
  toField: Omit<ToPathFrame, "frame">;
  stats: Readonly<{ definitionsVisited: number; memoHits: number }>;
}

/** where the walk stands. A route has run once `entry` is set. */
interface Cursor {
  state: RouteKnowledge;
  activity: number;
  entry?: RoutePose;
  /** the path step, path and name of the first route. */
  entryNodeId?: string;
  /** what the join before the first route reads of its start. */
  entryJoin?: RouteStartJoin;
  entryComposerId?: string;
  entryName?: string;
  /** a step moved the robot to an unknown pose before the first route. */
  enteredUnknown?: boolean;
  /**
   * the first route is a drive-to step, which starts wherever the robot is:
   * the auto has no authored start, and a route after it joins as any later
   * route does.
   */
  startsFree?: boolean;
  /** that drive-to step. */
  entryToNodeId?: string;
  exit?: RouteExit;
  exitName?: string;
  /** what the join after the last route reads of its end; absent where it reads only the pose. */
  exitJoin?: RouteEndJoin;
  /**
   * the path step that just ran, where the step being walked follows it
   * directly in a sequence, so the two can flow: cleared by any other step.
   */
  flowFrom?: { nodeId: string; join: RouteEndJoin; runsAfter: boolean;
    /** the nested-auto step whose auto runs this route, where the flow leaves one. */
    place?: string };
  /** the first route's step runs commands before its run or its first leg. */
  entryRunsBefore?: boolean;
  originAlliance?: ComposerRouteDefinition["originAlliance"];
  frameIdentity?: unknown;
  /** commands with no drive setting run since the last route ended; see RouteConnection.assumes. */
  assumedStill?: readonly string[];
  /** those run before the first route, which a parent auto's join into this one depends on. */
  entryAssumed?: readonly string[];
  /** a Check ran since the last route, and the pose is where its Yes side leaves the robot. */
  predicted?: boolean;
}

/** unspecified command names from each list, each named once; undefined when there are none. */
function assumedAcross(...lists: readonly (readonly string[] | undefined)[]): readonly string[] | undefined {
  const names = [...new Set(lists.flatMap((list) => list ?? []))];
  return names.length ? names : undefined;
}

interface DefinitionSummary extends Cursor {
  issues: SetlistRouteIssue[];
  connections: RouteConnection[];
  assumedJoins: AssumedJoin[];
  flows: FlowLink[];
  toLegs: ToLeg[];
}

/** a route as the walk joins it: one path step, or a whole nested auto. */
interface RouteStep {
  ownerId: string;
  routeNodeId: string;
  composerId: string;
  name: string;
  entry: RoutePose;
  /** the robot's pose is unknown when the route starts, whatever came before the step. */
  enteredUnknown: boolean;
  /** where the step leaves the robot; null when that is unknown. */
  exit: RouteExit | null;
  exitName: string;
  originAlliance: ComposerRouteDefinition["originAlliance"];
  frameIdentity: unknown;
  /** unspecified commands inside the step that run before its route starts. */
  entryAssumed?: readonly string[];
  /** unspecified commands inside the step that run after its route ends. */
  exitAssumed?: readonly string[];
  /** what the joins read of the route's ends; absent on a nested auto's summary. */
  exitJoin?: RouteEndJoin;
  entryJoin?: RouteStartJoin;
  /** a path step with commands of its own before its run or its first leg, or after its run or its last leg. */
  runsBefore?: boolean;
  runsAfter?: boolean;
  /** the step starts on its route (linksAsRouteStep), so a route can flow into it. */
  flowable?: boolean;
  /** the nested-auto step whose auto runs this route, where it is one's first. */
  place?: string;
}

interface Found {
  issues: SetlistRouteIssue[];
  connections: RouteConnection[];
  assumedJoins: AssumedJoin[];
  flows: FlowLink[];
  toLegs: ToLeg[];
  /** the alliance frame the walk compares routes in. */
  frame: AuthoringAlliance;
  differential: boolean;
  reachM: number;
  connectorTopMps?: number;
}

/** how far apart a connecting drive's start and end may be and still be a turn in place. */
export const ROUTE_DISTANCE_TOLERANCE_M = 0.01;

/** the route steps a step starts and ends on, by path-step id; null for none. */
export interface RouteStepEnds { starts: string | null; ends: string | null }

/**
 * the route steps a step starts and ends on, the bindings' link rule
 * (docs/contributing/wrappers.md, tests/fixtures/api/setlistLinks.json): a drive
 * starts and ends on itself; a nested auto and a sequence group start on what
 * their first member starts on and end on what their last member ends on, to
 * any depth; every other step (a command, a wait, a parallel, race or deadline
 * group, a Check) starts and ends on nothing. In every sequence a member that
 * ends on a route step links it to the route step the next member starts on,
 * and a route can flow only across such a link. The editor's autos have no
 * finallyDo actions, the one case where a nested auto ends on nothing.
 */
export function linksAsRouteStep(node: SetlistNode, setlistRoot: (id: string) => SetlistNode | undefined,
  open: ReadonlySet<string> = new Set()): RouteStepEnds {
  switch (node.kind) {
    case "composer": case "to": return { starts: node.id, ends: node.id };
    case "group": {
      if (node.type !== "sequence" || node.children.length === 0) return { starts: null, ends: null };
      // a sequence of one member is that member, read once however deep it nests
      if (node.children.length === 1) return linksAsRouteStep(node.children[0], setlistRoot, open);
      return {
        starts: linksAsRouteStep(node.children[0], setlistRoot, open).starts,
        ends: linksAsRouteStep(node.children[node.children.length - 1], setlistRoot, open).ends,
      };
    }
    case "setlist": {
      const root = open.has(node.setlistId) ? undefined : setlistRoot(node.setlistId);
      return root ? linksAsRouteStep(root, setlistRoot, new Set(open).add(node.setlistId)) : { starts: null, ends: null };
    }
    default: return { starts: null, ends: null };
  }
}

export function summarizeSetlistRoute(
  root: SetlistNode,
  lookup: SetlistRouteLookup,
): SetlistRouteSummary {
  const first = firstComposerRoute(root, lookup);
  const geometry = lookup.allianceGeometry ?? first?.allianceGeometry;
  const runtimeAlliance = first?.originAlliance;
  const withFrame = geometry && runtimeAlliance ? { ...lookup, composerRoute: (id: string) => {
    const route = lookup.composerRoute(id);
    return route ? composerRouteInAlliance(route, runtimeAlliance, geometry) : undefined;
  } } : lookup;
  // a drive-to step is authored blue, and is read in the frame the auto's paths are compared in.
  const toField = { ...(geometry ? { geometry } : {}), fieldLen: geometry?.fieldLen ?? FIELD.L, fieldWid: geometry?.fieldWid ?? FIELD.W };
  const normalized: SetlistRouteLookup = withFrame.toRoute ? withFrame
    : { ...withFrame, toRoute: (step, from, frame) => toStepRoute(step, from, { ...toField, frame }) };
  const memo = new Map<string, DefinitionSummary>();
  const active = new Set<string>();
  if (lookup.hostSetlistId) active.add(lookup.hostSetlistId);
  const stats = { definitionsVisited: 0, memoHits: 0 };
  const found: Found = { issues: [], connections: [], assumedJoins: [], flows: [], toLegs: [], frame: runtimeAlliance ?? "blue",
    differential: lookup.differential === true,
    reachM: lookup.joinReachM ?? 0, connectorTopMps: lookup.connectorTopMps };
  const cursor = walk(root, emptyCursor(), normalized, memo, active, stats, found);
  return Object.freeze({
    state: cursor.state,
    entry: cursor.entry,
    exit: cursor.exit,
    originAlliance: cursor.originAlliance,
    frameIdentity: cursor.frameIdentity,
    issues: Object.freeze(dedupeIssues(found.issues)),
    connections: Object.freeze(dedupeConnections(found.connections)),
    assumedJoins: Object.freeze([...new Map(found.assumedJoins.map((join) => [join.nodeId, join])).values()]),
    flows: Object.freeze([...new Map(found.flows.map((flow) => [flow.toNodeId, flow])).values()]),
    // one leg for each place a step runs at; a place walked twice keeps its first.
    toLegs: Object.freeze(found.toLegs.filter((leg, index, legs) =>
      legs.findIndex((other) => other.nodeId === leg.nodeId && other.place === leg.place) === index)),
    toField,
    stats: Object.freeze(stats),
  });
}

function firstComposerRoute(root: SetlistNode, lookup: SetlistRouteLookup): ComposerRouteDefinition | undefined {
  const pending = [root];
  const seen = new Set<SetlistNode>();
  const definitions = new Set<string>();
  while (pending.length > 0) {
    const node = pending.pop()!;
    if (seen.has(node)) continue;
    seen.add(node);
    if (node.kind === "composer") {
      const route = lookup.composerRoute(node.composerId);
      if (route && validRoute(route)) return route;
    } else if (node.kind === "group" || node.kind === "check") pending.push(...[...innerNodes(node)].reverse());
    else if (node.kind === "setlist" && !definitions.has(node.setlistId)) {
      definitions.add(node.setlistId);
      const nested = lookup.setlistRoot(node.setlistId);
      if (nested) pending.push(nested);
    }
  }
  return undefined;
}

export function composerRouteInAlliance(route: ComposerRouteDefinition, runtime: AuthoringAlliance, geometry: AllianceGeometry): ComposerRouteDefinition {
  if (!oppositeAlliance(route.originAlliance, runtime)) return route;
  const transform = <T extends RouteExit>(pose: T): T => {
    const point = pointInAlliance({ x: pose.xM, y: pose.yM }, route.originAlliance, runtime, geometry);
    return { ...pose, xM: point.x, yM: point.y,
      headingRad: pose.headingRad == null ? null : headingInAlliance(pose.headingRad, route.originAlliance, runtime, geometry) };
  };
  const place = (at: { xM: number; yM: number }) => {
    const point = pointInAlliance({ x: at.xM, y: at.yM }, route.originAlliance, runtime, geometry);
    return { xM: point.x, yM: point.y };
  };
  return { ...route, originAlliance: runtime, entry: transform(route.entry), exit: transform(route.exit),
    ...(route.exitJoin ? { exitJoin: { ...route.exitJoin, before: place(route.exitJoin.before) } } : {}),
    ...(route.entryJoin ? { entryJoin: { ...route.entryJoin, after: place(route.entryJoin.after) } } : {}) };
}

function walk(
  node: SetlistNode,
  incoming: Cursor,
  lookup: SetlistRouteLookup,
  memo: Map<string, DefinitionSummary>,
  active: Set<string>,
  stats: { definitionsVisited: number; memoHits: number },
  found: Found,
): Cursor {
  switch (node.kind) {
    case "composer": {
      const route = lookup.composerRoute(node.composerId);
      if (!route || !validRoute(route)) {
        found.issues.push({
          nodeId: node.id, code: "missing_composer",
          message: node.composerId
            ? "This step points to a path that no longer exists or has no waypoints. Pick a different path or delete the step."
            : "Pick a path for this step.",
        });
        return unknownCursor(incoming);
      }
      const name = route.name ?? route.id;
      const commands = node.commands ?? [];
      return acceptRoute(incoming, {
        ownerId: node.id, routeNodeId: node.id, composerId: node.composerId, name,
        entry: route.entry, enteredUnknown: false,
        exit: route.exit, exitName: name,
        originAlliance: route.originAlliance, frameIdentity: route.frameIdentity,
        exitJoin: route.exitJoin, entryJoin: route.entryJoin, flowable: true,
        runsBefore: commands.some((command) => runsAt(command, "before", route.entryJoin?.firstLegId)),
        runsAfter: commands.some((command) => runsAt(command, "after", route.exitJoin?.lastLegId)),
      }, found);
    }
    case "to": {
      const known = incoming.state === KNOWN && incoming.exit ? incoming.exit : null;
      const route = lookup.toRoute?.(node, known, found.frame);
      const commands = node.commands ?? [];
      found.toLegs.push({
        nodeId: node.id, from: route && known ? { ...known } : null, frame: found.frame,
        fromName: known ? incoming.exitName ?? null : null,
        ...(known && incoming.assumedStill?.length ? { assumes: incoming.assumedStill } : {}),
        ...(known && incoming.predicted ? { predicted: true as const } : {}),
      });
      // a target only robot code has leaves the robot at a pose the editor does not know.
      if (!route) return startFree(unknownCursor({ ...incoming, flowFrom: undefined }), node.id, incoming.state === UNKNOWN);
      if (incoming.originAlliance !== undefined
          && (incoming.originAlliance !== route.originAlliance || incoming.frameIdentity !== route.frameIdentity)) {
        found.issues.push({
          nodeId: node.id, code: "route_frame_mismatch",
          message: frameMismatch({ originAlliance: incoming.originAlliance, frameIdentity: incoming.frameIdentity }, route),
        });
        return { ...unknownCursor(incoming), flowFrom: undefined };
      }
      const name = route.name ?? "the drive";
      return startFree({
        ...incoming, state: KNOWN, activity: incoming.activity + 1, exit: { ...route.exit }, exitJoin: route.exitJoin, exitName: name,
        assumedStill: undefined, predicted: undefined,
        flowFrom: route.exitJoin
          ? { nodeId: node.id, join: route.exitJoin, runsAfter: commands.some((command) => runsAt(command, "after", TO_LEG_ID)) } : undefined,
      }, node.id, incoming.state === UNKNOWN, route);
    }
    case "command": {
      // code only: what the command does to the drivetrain is unknown, as for a Library command marked so.
      const commandId = stepCommandId(node, Object.values(lookup.namedCommands.byId));
      if (node.code && !commandId) return { ...incoming, assumedStill: assumedAcross(incoming.assumedStill, [node.code.text]) };
      const command = lookup.namedCommands.byId[commandId];
      if (!command) {
        found.issues.push({
          nodeId: node.id, code: "missing_command",
          message: node.commandId
            ? "This step points to a command that is no longer in Commands. Pick a different command or delete the step."
            : "Pick a command for this step.",
        });
        return unknownCursor(incoming);
      }
      // the libraries lose the pose only for a command that requires the drivetrain.
      if (command.driveOwnership === "drivetrain") return unknownCursor(incoming);
      if (command.driveOwnership === "unknown") {
        return { ...incoming, assumedStill: assumedAcross(incoming.assumedStill, [command.label || "An unnamed command"]) };
      }
      return incoming;
    }
    case "wait":
      return incoming;
    case "setlist": {
      if (active.has(node.setlistId)) {
        found.issues.push({
          nodeId: node.id, code: "reference_cycle",
          message: `This auto would run itself through the nested auto '${node.setlistId}', so it would never finish. Remove that step.`,
        });
        return unknownCursor(incoming);
      }
      const root = lookup.setlistRoot(node.setlistId);
      if (!root) {
        found.issues.push({
          nodeId: node.id, code: "missing_setlist",
          message: node.setlistId
            ? "This step points to an auto that no longer exists. Pick a different auto or delete the step."
            : "Pick an auto for this step.",
        });
        return unknownCursor(incoming);
      }
      let summary = memo.get(node.setlistId);
      if (summary) {
        stats.memoHits++;
      } else {
        stats.definitionsVisited++;
        active.add(node.setlistId);
        const nested: Found = { issues: [], connections: [], assumedJoins: [], flows: [], toLegs: [], frame: found.frame,
          differential: found.differential,
          reachM: found.reachM, connectorTopMps: found.connectorTopMps };
        const nestedCursor = walk(root, emptyCursor(), lookup, memo, active, stats, nested);
        active.delete(node.setlistId);
        const setlistId = node.setlistId;
        const issues = nested.issues.map((issue) => issue.setlistId === undefined ? { ...issue, setlistId } : issue);
        summary = { ...nestedCursor, issues, connections: nested.connections, assumedJoins: nested.assumedJoins, flows: nested.flows,
          toLegs: nested.toLegs };
        // A cyclic summary depends on the active call path and must not poison later traversals.
        if (!nested.issues.some((issue) => issue.code === "reference_cycle")) {
          memo.set(node.setlistId, summary);
        }
      }
      found.issues.push(...summary.issues);
      found.connections.push(...summary.connections);
      found.assumedJoins.push(...summary.assumedJoins);
      found.flows.push(...summary.flows);
      // the auto's own walk starts its first drive-to step nowhere; here it starts where this auto has the robot.
      const placed = incoming.state === KNOWN && incoming.exit && summary.startsFree && !summary.enteredUnknown ? incoming : null;
      found.toLegs.push(...summary.toLegs.map((leg) => placed && leg.nodeId === summary.entryToNodeId && leg.from == null
        ? { ...leg, place: node.id, from: { ...placed.exit! }, fromName: placed.exitName ?? null,
          ...(placed.assumedStill?.length ? { assumes: placed.assumedStill } : {}), ...(placed.predicted ? { predicted: true as const } : {}) }
        : leg));
      return applyDefinitionSummary(incoming, summary, node.id, found,
        linksAsRouteStep(node, lookup.setlistRoot, new Set([...active])));
    }
    case "group": {
      if (node.type === "sequence") {
        // a route flows only across a link of the sequence (linksAsRouteStep):
        // a member that starts on nothing takes no route's flow, and one that
        // ends on nothing hands none on; the sequence itself starts on its
        // first member and ends on its last
        let cursor: Cursor = incoming;
        for (const child of node.children) {
          const ends = linksAsRouteStep(child, lookup.setlistRoot);
          if (!ends.starts) cursor = { ...cursor, flowFrom: undefined };
          cursor = walk(child, cursor, lookup, memo, active, stats, found);
          if (!ends.ends) cursor = { ...cursor, flowFrom: undefined };
        }
        return cursor;
      }
      const before = cloneCursor(incoming);
      const exits = node.children.map((child) =>
        walk(child, cloneCursor(before), lookup, memo, active, stats, found));
      const routeIndexes = exits.flatMap((exit, index) =>
        exit.activity !== before.activity ? [index] : []);
      if (routeIndexes.length === 0) return { ...incoming, assumedStill: assumedAcross(incoming.assumedStill, ...exits.map((exit) => exit.assumedStill)) };
      if (node.type === "parallel" && routeIndexes.length === 1) return exits[routeIndexes[0]];
      if (node.type === "deadline" && routeIndexes.length === 1 && routeIndexes[0] === 0) {
        return exits[0];
      }
      // the group's first route still counts as the walk's first route.
      return unknownCursor({ ...before, ...firstRouteOf(before, exits[routeIndexes[0]]) });
    }
    case "check": {
      // both sides start where the robot is; the preview goes on from the side
      // it follows (SetlistRouteLookup.branch, Yes when absent).
      // Whether the paths of both sides flip the same way is checked across the
      // whole auto (validate.ts frameIssues).
      const before = cloneCursor(incoming);
      const yes = node.yes ? walk(node.yes, cloneCursor(before), lookup, memo, active, stats, found) : cloneCursor(before);
      const no = node.no ? walk(node.no, cloneCursor(before), lookup, memo, active, stats, found) : cloneCursor(before);
      if (yes.activity === before.activity && no.activity === before.activity) {
        return { ...incoming, assumedStill: assumedAcross(incoming.assumedStill, yes.assumedStill, no.assumedStill) };
      }
      return { ...((lookup.branch?.(node.id) ?? "yes") === "no" ? no : yes), predicted: true };
    }
  }
}

function applyDefinitionSummary(
  incoming: Cursor,
  summary: DefinitionSummary,
  ownerId: string,
  found: Found,
  ends: RouteStepEnds,
): Cursor {
  if (summary.startsFree) {
    // the nested auto starts with a drive-to step: nothing drives to its start, and it leaves the robot where it ends.
    if (incoming.originAlliance !== undefined && summary.originAlliance !== undefined
        && (incoming.originAlliance !== summary.originAlliance || incoming.frameIdentity !== summary.frameIdentity)) {
      found.issues.push({
        nodeId: ownerId, code: "route_frame_mismatch",
        message: frameMismatch({ originAlliance: incoming.originAlliance, frameIdentity: incoming.frameIdentity },
          { originAlliance: summary.originAlliance, frameIdentity: summary.frameIdentity }),
      });
      return { ...unknownCursor(incoming), flowFrom: undefined };
    }
    const base = summary.state === KNOWN && summary.exit
      ? { ...incoming, state: KNOWN, activity: incoming.activity + 1, exit: { ...summary.exit }, exitJoin: summary.exitJoin,
        exitName: summary.exitName, assumedStill: summary.assumedStill, predicted: undefined }
      : { ...unknownCursor(incoming), assumedStill: undefined, predicted: undefined, exitJoin: undefined };
    return startFree({ ...base, flowFrom: ends.ends && summary.flowFrom?.nodeId === ends.ends ? { ...summary.flowFrom, place: ownerId } : undefined },
      summary.entryToNodeId ?? ownerId, incoming.state === UNKNOWN || summary.enteredUnknown === true,
      summary.originAlliance ? { originAlliance: summary.originAlliance, frameIdentity: summary.frameIdentity } : undefined);
  }
  if (!summary.entry || !summary.originAlliance) {
    return summary.state === NONE_YET ? { ...incoming, assumedStill: assumedAcross(incoming.assumedStill, summary.assumedStill) } : unknownCursor(incoming);
  }
  const name = summary.entryName ?? ownerId;
  // a nested auto that starts on its first route takes the flow into it
  // there; one that ends on its last hands that route's flow on
  const after = acceptRoute(incoming, {
    ownerId, routeNodeId: summary.entryNodeId ?? ownerId, composerId: summary.entryComposerId ?? "", name,
    entry: summary.entry, enteredUnknown: summary.enteredUnknown === true,
    exit: summary.state === KNOWN && summary.exit ? summary.exit : null,
    exitName: summary.exitName ?? name,
    originAlliance: summary.originAlliance, frameIdentity: summary.frameIdentity,
    entryAssumed: summary.entryAssumed, exitAssumed: summary.assumedStill,
    exitJoin: summary.exitJoin, entryJoin: summary.entryJoin,
    flowable: ends.starts !== null && ends.starts === summary.entryNodeId,
    runsBefore: summary.entryRunsBefore === true, place: ownerId,
  }, found);
  return { ...after, flowFrom: ends.ends && summary.flowFrom?.nodeId === ends.ends
    ? { ...summary.flowFrom, place: ownerId } : undefined };
}

/**
 * `cursor`, which a drive-to step just left, as the walk's first route where
 * no route ran before it: the auto then starts wherever the robot is, in the
 * step's frame.
 */
function startFree(cursor: Cursor, nodeId: string, enteredUnknown: boolean,
  frame?: Pick<ComposerRouteDefinition, "originAlliance" | "frameIdentity">): Cursor {
  const framed = cursor.originAlliance === undefined && frame
    ? { ...cursor, originAlliance: frame.originAlliance, frameIdentity: frame.frameIdentity } : cursor;
  return framed.entry || framed.startsFree ? framed : { ...framed, startsFree: true, entryToNodeId: nodeId, enteredUnknown };
}

function acceptRoute(incoming: Cursor, step: RouteStep, found: Found): Cursor {
  const leave = (base: Cursor): Cursor => step.exit
    ? { ...base, state: KNOWN, activity: base.activity + 1, exit: { ...step.exit }, exitJoin: step.exitJoin,
      exitName: step.exitName, assumedStill: step.exitAssumed, predicted: undefined,
      flowFrom: step.flowable && step.exitJoin
        ? { nodeId: step.routeNodeId, join: step.exitJoin, runsAfter: step.runsAfter === true } : undefined }
    : { ...base, state: UNKNOWN, activity: base.activity + 1, assumedStill: undefined, predicted: undefined,
      exitJoin: undefined, flowFrom: undefined };
  if (!incoming.entry && !incoming.startsFree) {
    // the auto's first route starts where it was authored to.
    return leave({
      ...incoming,
      entry: { ...step.entry }, entryNodeId: step.routeNodeId, entryComposerId: step.composerId, entryName: step.name,
      entryJoin: step.entryJoin, entryRunsBefore: step.runsBefore,
      enteredUnknown: step.enteredUnknown || incoming.state === UNKNOWN,
      entryAssumed: assumedAcross(incoming.assumedStill, step.entryAssumed),
      originAlliance: step.originAlliance, frameIdentity: step.frameIdentity,
    });
  }
  // a drive-to step whose target only robot code has ran first, and names no frame.
  if (incoming.originAlliance === undefined) incoming = { ...incoming, originAlliance: step.originAlliance, frameIdentity: step.frameIdentity };
  if (incoming.originAlliance !== step.originAlliance
      || incoming.frameIdentity !== step.frameIdentity) {
    found.issues.push({
      nodeId: step.ownerId, code: "route_frame_mismatch",
      message: frameMismatch({ originAlliance: incoming.originAlliance!, frameIdentity: incoming.frameIdentity }, step),
    });
    return { ...unknownCursor(incoming), flowFrom: undefined };
  }
  const joining = { ...incoming, assumedStill: assumedAcross(incoming.assumedStill, step.entryAssumed) };
  const connection = connectionTo(joining, step, found);
  if (connection) found.connections.push(connection);
  else if (joining.state === KNOWN && joining.exit && !step.enteredUnknown && joining.assumedStill) {
    found.assumedJoins.push({ nodeId: step.ownerId, toName: step.name, fromName: joining.exitName ?? null, assumes: joining.assumedStill });
  }
  return leave(incoming);
}

/** why a route cannot share an auto with one of `frame`. */
function frameMismatch(frame: { originAlliance: ComposerRouteDefinition["originAlliance"]; frameIdentity: unknown },
  step: Pick<RouteStep, "originAlliance" | "frameIdentity">): string {
  return frame.frameIdentity !== step.frameIdentity
    ? "These paths use different runtime alliance sources. Use the same source before joining them."
    : frame.originAlliance === "neutral" || step.originAlliance === "neutral"
      ? "Neutral paths cannot join alliance-flipped paths; their endpoints can separate when the robot changes sides."
      : "The field dimensions and symmetry are needed to compare these opposite-alliance endpoints.";
}

function connectionTo(incoming: Cursor, step: RouteStep, found: Found): RouteConnection | null {
  const base = {
    nodeId: step.ownerId, routeNodeId: step.routeNodeId, composerId: step.composerId,
    toName: step.name, to: { ...step.entry },
  };
  if (incoming.state !== KNOWN || !incoming.exit || step.enteredUnknown) {
    return { ...base, from: null, fromName: null, distanceM: null, headingRad: null };
  }
  const exit = incoming.exit;
  const decision = joinDecision(incoming, step, found);
  const connection: RouteConnection = {
    ...base, from: { ...exit }, fromName: incoming.exitName ?? null,
    distanceM: Math.hypot(exit.xM - step.entry.xM, exit.yM - step.entry.yM),
    headingRad: exit.headingRad === null ? 0 : Math.abs(wrapPi(exit.headingRad - step.entry.headingRad)),
    ...(incoming.assumedStill?.length ? { assumes: incoming.assumedStill } : {}),
    ...(incoming.predicted ? { predicted: true as const } : {}),
  };
  if (decision.flows) {
    found.flows.push({ fromNodeId: incoming.flowFrom!.nodeId, toNodeId: step.routeNodeId,
      ...(incoming.flowFrom!.place ? { fromPlace: incoming.flowFrom!.place } : {}),
      ...(step.place ? { toPlace: step.place } : {}),
      joins: decision.joins, capMps: decision.capMps,
      ...(decision.joins && decision.connectAtRest ? { restConnection: connection } : {}) });
  }
  if (!decision.connect) return null;
  return { ...connection, ...(decision.flows ? { flowsIn: true as const } : {}) };
}

/**
 * how the route that ended joins `step`'s route, by the robot's rule
 * (flowJoins.ts): a path step right after a path step in one sequence may
 * flow from it, unless a command runs between their legs; any other join is
 * made at rest, against the arrival tolerance of the route that ended.
 */
function joinDecision(incoming: Cursor, step: RouteStep, found: Found) {
  const exit = incoming.exit!;
  const end = incoming.exitJoin;
  const start = step.entryJoin;
  const from = incoming.flowFrom;
  const linked = !!from && !!end && !!start && step.flowable === true
    && !from.runsAfter && !step.runsBefore && !start.runsBefore && incoming.assumedStill === undefined;
  return decideJoin({
    end: exit,
    before: linked ? from.join.before : exit,
    endHeadingRad: exit.headingRad,
    start: step.entry,
    after: start?.after ?? step.entry,
    nextStartFree: start?.headingFree ?? false,
    fraction: linked ? end.fraction : 0,
    tolerance: end ? [end.toleranceM, end.toleranceRad] : DEFAULT_JOIN_TOLERANCE,
    differential: found.differential,
    reachM: found.reachM,
    topMps: [end?.topMps ?? 0, start?.topMps ?? 0, found.connectorTopMps ?? 0],
    endVelocityMps: end?.endVelocityMps ?? 0,
    accelMps2: end?.accelMps2 ?? 1,
    stops: !linked || end.stops || start.stayWithin,
    lastLeg: end?.lastLeg,
    nextFirstLeg: start?.firstLeg,
  });
}

/** whether `command` runs `phase` the whole run, or the leg ending at waypoint `legId`. */
function runsAt(command: RunCommand, phase: "before" | "after", legId: string | undefined): boolean {
  return command.phase === phase && !!command.commandId && (command.leg === undefined || command.leg === legId);
}

/** the first-route fields of `exit` when `before` has seen no route yet. */
function firstRouteOf(before: Cursor, exit: Cursor): Partial<Cursor> {
  if (before.entry || before.startsFree) return {};
  if (exit.startsFree) {
    return { startsFree: true, entryToNodeId: exit.entryToNodeId, originAlliance: exit.originAlliance, frameIdentity: exit.frameIdentity };
  }
  if (!exit.entry) return {};
  return {
    entry: exit.entry, entryNodeId: exit.entryNodeId, entryComposerId: exit.entryComposerId, entryJoin: exit.entryJoin,
    entryRunsBefore: exit.entryRunsBefore,
    entryName: exit.entryName, enteredUnknown: exit.enteredUnknown, entryAssumed: exit.entryAssumed,
    originAlliance: exit.originAlliance, frameIdentity: exit.frameIdentity,
  };
}

function emptyCursor(): Cursor { return { state: NONE_YET, activity: 0 }; }

function unknownCursor(cursor: Cursor): Cursor {
  return { ...cursor, state: UNKNOWN, activity: cursor.activity + 1 };
}

function cloneCursor(cursor: Cursor): Cursor {
  return {
    ...cursor,
    entry: cursor.entry ? { ...cursor.entry } : undefined,
    exit: cursor.exit ? { ...cursor.exit } : undefined,
  };
}

function validRoute(route: ComposerRouteDefinition): boolean {
  return Number.isFinite(route.entry.xM) && Number.isFinite(route.entry.yM)
    && Number.isFinite(route.entry.headingRad) && Number.isFinite(route.exit.xM)
    && Number.isFinite(route.exit.yM)
    && (route.exit.headingRad === null || Number.isFinite(route.exit.headingRad));
}

function wrapPi(angle: number): number {
  return Math.atan2(Math.sin(angle), Math.cos(angle));
}

function dedupeIssues(issues: SetlistRouteIssue[]): SetlistRouteIssue[] {
  const seen = new Set<string>();
  return issues.filter((issue) => {
    const key = `${issue.setlistId ?? ""}\u0000${issue.nodeId}\u0000${issue.code}\u0000${issue.message}`;
    if (seen.has(key)) return false;
    seen.add(key);
    return true;
  });
}

function dedupeConnections(connections: RouteConnection[]): RouteConnection[] {
  const seen = new Set<string>();
  return connections.filter((connection) => {
    if (seen.has(connection.nodeId)) return false;
    seen.add(connection.nodeId);
    return true;
  });
}
