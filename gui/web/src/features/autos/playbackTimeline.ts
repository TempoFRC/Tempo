import { isToPathId, placedKeys, placedToPathIds, runPlanKey, type AutoNode, type CheckLane, type RunCommand } from "./tree";
import type { PlanResult } from "../../planner/types";
import type { RouteConnection } from "./routeSummary";
import { connectorKey } from "./connectors";
import { interpAtTime } from "../../canvas/path/trajectory";
import { schedulePathCommands, type CommandInterval } from "./commandSchedule";
import type { Waypoint } from "../paths/pathEditorStore";
import { stepEstimate, type CommandEstimates } from "./stepEstimate";
import type { CodeOnlyRef } from "./tree";

export interface TimelineLookups {
  initialPose?: { x: number; y: number; headingRad: number };
  /** a path's plan by path id, or a connecting drive's plan by connectorKey(). */
  plan(pathId: string): PlanResult | undefined;
  autoRoot(id: string): AutoNode | undefined;
  path?(id: string): { waypoints: readonly Waypoint[] } | undefined;
  /**
   * the connection that runs right before a path step, found by the step and
   * the nested-auto steps it runs inside, outermost first (connectionFinder).
   */
  connection?(pathNodeId: string, owners: readonly string[]): RouteConnection | undefined;
  /** the side of the Check `checkId` the timeline plays; Yes when absent. */
  branch?(checkId: string): CheckLane;
  /** a command's Preview estimate, for a Run step with no estimate of its own. */
  commandEstimate?: CommandEstimates;
  /** the Library command naming a code-only step's code, if any. */
  codeCommand?(code: CodeOnlyRef): string | undefined;
}

/** a Check's side the timeline plays, then the other side. */
function playedSides(node: Extract<AutoNode, { kind: "check" }>, look: TimelineLookups): [AutoNode | null, AutoNode | null] {
  return (look.branch?.(node.id) ?? "yes") === "no" ? [node.no, node.yes] : [node.yes, node.no];
}
export interface DriveInterval {
  nodeId: string;
  pathId: string;
  plan: PlanResult;
  startS: number;
  endS: number;
  /** the auto's own leaf step that runs this drive: the drive itself, or the nested-auto step that contains it. */
  stepId: string;
}
/** a connecting drive, run right before the path step it leads into. */
export interface ConnectorInterval {
  connection: RouteConnection;
  /** the path step it leads into. */
  routeNodeId: string;
  /** null while the drive has no plan: its start is unknown, or it is not planned yet. */
  plan: PlanResult | null;
  startS: number;
  endS: number;
  /** the auto's own leaf step it belongs to, as for DriveInterval. */
  stepId: string;
}
export interface PlaybackPose { x: number; y: number; headingRad: number; speed: number }
export interface AutoTimeline {
  totalS: number;
  drives: DriveInterval[];
  connectors: ConnectorInterval[];
  commands: CommandInterval[];
  /** the drives of each Check's side playback does not run, from the check's start (TimelineLookups.branch). */
  alternates: { drives: DriveInterval[]; connectors: ConnectorInterval[] };
  /** The pose at `tS`, written into `out` when supplied; speed is 0 between drives. */
  poseAt(tS: number, out?: PlaybackPose): PlaybackPose | null;
  activeLeafAt(tS: number): string | null;
}

/**
 * a path step's plan: the one for the place it runs at inside a nested auto
 * (placedRunKey), else its run's own (runPlanKey), else its path's.
 */
function pathPlan(node: Extract<AutoNode, { kind: "path" }>, look: TimelineLookups,
  owners: readonly string[] = []): PlanResult | undefined {
  const placed = placedKeys(runPlanKey(node.id), owners).map((key) => look.plan(key)).find((plan) => plan);
  return sampledPlan(placed ?? look.plan(runPlanKey(node.id)) ?? look.plan(drivenPathId(node, look, owners)));
}

/**
 * the path a path step drives where it runs: a drive-to step's leg for the
 * place a nested auto runs it at (placedToPathIds), where the preview has
 * one, else the step's own path.
 */
function drivenPathId(node: Extract<AutoNode, { kind: "path" }>, look: TimelineLookups, owners: readonly string[]): string {
  if (!isToPathId(node.pathId)) return node.pathId;
  return placedToPathIds(node.id, owners).find((id) => look.plan(id) != null || look.path?.(id) != null) ?? node.pathId;
}

/** A plan without samples has no field pose or playback interval. */
function sampledPlan(plan: PlanResult | undefined): PlanResult | undefined {
  return plan && plan.count > 0 ? plan : undefined;
}

function connectorPlan(node: Extract<AutoNode, { kind: "path" }>, look: TimelineLookups, owners: readonly string[]) {
  const connection = look.connection?.(node.id, owners);
  if (!connection) return null;
  const key = connectorKey(connection.nodeId);
  const plan = [...placedKeys(key, owners), key].map((candidate) => look.plan(candidate)).find((found) => found);
  return { connection, plan: sampledPlan(plan) ?? null };
}

export function nodeDuration(node: AutoNode, look: TimelineLookups, seen: Set<string> = new Set(),
  owners: readonly string[] = []): number {
  switch (node.kind) {
    case "path": return (connectorPlan(node, look, owners)?.plan?.duration ?? 0) + (pathPlan(node, look, owners)?.duration ?? 0);
    case "wait": return node.seconds;
    case "command": return stepEstimate(node.estDurationS, node.name, look.commandEstimate, node.code) ?? 0;
    case "check": {
      const [played] = playedSides(node, look);
      return played ? nodeDuration(played, look, seen, owners) : 0;
    }
    case "auto": {
      if (seen.has(node.autoId)) return 0;
      const r = look.autoRoot(node.autoId);
      return r ? nodeDuration(r, look, new Set(seen).add(node.autoId), [...owners, node.id]) : 0;
    }
    case "group": {
      const ds = node.children.map((c) => nodeDuration(c, look, seen, owners));
      if (node.type === "sequential") return ds.reduce((a, b) => a + b, 0);
      if (node.type === "race") return ds.length ? Math.min(...ds) : 0;
      if (node.type === "deadline") return ds[0] ?? 0;
      return ds.length ? Math.max(...ds) : 0;           // parallel
    }
  }
}

interface Scheduled { drives: DriveInterval[]; connectors: ConnectorInterval[]; commands: CommandInterval[];
  alternates: { drives: DriveInterval[]; connectors: ConnectorInterval[] } }

/**
 * walk the tree, emitting drive intervals with absolute start times, clipped to
 * each group's span. `stepId` is the top-level step that owns the walk: null
 * in the auto itself, the nested-auto step's id inside a nested auto.
 * `owners` are the nested-auto steps the walk is inside, outermost first.
 */
function schedule(node: AutoNode, t0: number, look: TimelineLookups, out: Scheduled, cap: number, seen: Set<string>,
  stepId: string | null, owners: readonly string[]): void {
  if (t0 > cap) return;
  if (node.kind === "command") {
    // a code-only step plays as the Library command naming its code, and as no command without one.
    const commandId = node.name || (node.code ? look.codeCommand?.(node.code) ?? "" : "");
    if (commandId) out.commands.push({ id: node.id, nodeId: node.id, command: { id: commandId },
      startS: t0, endS: Math.min(cap, t0 + (stepEstimate(node.estDurationS, node.name, look.commandEstimate, node.code) ?? 0)) });
    return;
  }
  if (node.kind === "path") {
    const connector = connectorPlan(node, look, owners);
    let start = t0;
    if (connector) {
      const endS = Math.min(t0 + (connector.plan?.duration ?? 0), cap);
      out.connectors.push({ ...connector, routeNodeId: node.id, startS: t0, endS, stepId: stepId ?? node.id });
      start = t0 + (connector.plan?.duration ?? 0);
    }
    const plan = pathPlan(node, look, owners);
    const pathId = drivenPathId(node, look, owners);
    if (plan && start <= cap) out.drives.push({ nodeId: node.id, pathId, plan, startS: start, endS: Math.min(start + plan.duration, cap), stepId: stepId ?? node.id });
    out.commands.push(...schedulePathCommands(plan, look.path?.(pathId)?.waypoints ?? [], node.commands ?? [], node.id, t0, start, cap));
    return;
  }
  if (node.kind === "auto") {
    if (seen.has(node.autoId)) return;
    const r = look.autoRoot(node.autoId);
    if (r) schedule(r, t0, look, out, cap, new Set(seen).add(node.autoId), stepId ?? node.id, [...owners, node.id]);
    return;
  }
  if (node.kind === "check") {
    const [played, other] = playedSides(node, look);
    if (played) schedule(played, t0, look, out, cap, seen, stepId, owners);
    if (other) {
      const alternate: Scheduled = { ...out.alternates, commands: [], alternates: out.alternates };
      schedule(other, t0, look, alternate, t0 + nodeDuration(other, look, seen, owners), seen, stepId, owners);
    }
    return;
  }
  if (node.kind === "group") {
    if (node.type === "sequential") {
      let t = t0;
      const interrupted = t0 + nodeDuration(node, look, seen, owners) > cap;
      for (const c of node.children) {
        if (t > cap || (t >= cap && interrupted)) break;
        const d = nodeDuration(c, look, seen, owners);
        schedule(c, t, look, out, Math.min(t + d, cap), seen, stepId, owners);
        t += d;
      }
    } else {
      const groupEnd = Math.min(cap, t0 + nodeDuration(node, look, seen, owners));
      for (const c of node.children) schedule(c, t0, look, out, groupEnd, seen, stepId, owners);
    }
  }
}

type Move = { plan: PlanResult; startS: number; endS: number; leaf: string };

export function buildTimeline(root: AutoNode, look: TimelineLookups): AutoTimeline {
  const totalS = nodeDuration(root, look);
  const out: Scheduled = { drives: [], connectors: [], commands: [], alternates: { drives: [], connectors: [] } };
  schedule(root, 0, look, out, totalS, new Set(), null, []);
  const { drives, connectors } = out;
  drives.sort((a, b) => a.startS - b.startS);
  connectors.sort((a, b) => a.startS - b.startS);
  out.commands.sort((a, b) => a.startS - b.startS);
  // a connecting drive sorts before the drive that starts where it ends, so a
  // turn that takes no time never holds the pose.
  const moves: Move[] = [
    ...connectors.flatMap((c) => c.plan ? [{ plan: c.plan, startS: c.startS, endS: c.endS, leaf: c.routeNodeId, order: 0 }] : []),
    ...drives.map((d) => ({ plan: d.plan, startS: d.startS, endS: d.endS, leaf: d.nodeId, order: 1 })),
  ].sort((a, b) => a.startS - b.startS || a.order - b.order);

  const moveAt = (tS: number): Move | null => {
    let active: Move | null = null;
    for (const d of moves) {
      if (tS >= d.startS && tS < d.endS) return d;
      if (d.startS <= tS) active = d;                   // most recent past drive -> hold where it stopped
    }
    return active;
  };

  const sample = { t: 0, x: 0, y: 0, heading: 0, speed: 0 };
  return {
    totalS, drives, connectors, commands: out.commands, alternates: out.alternates,
    activeLeafAt: (tS) => { const d = moveAt(tS); return d && tS >= d.startS && tS < d.endS ? d.leaf : null; },
    poseAt: (tS, pose = { x: 0, y: 0, headingRad: 0, speed: 0 }) => {
      const d = moveAt(tS), move = d ?? moves[0];
      if (!move) {
        if (!look.initialPose) return null;
        pose.x = look.initialPose.x; pose.y = look.initialPose.y;
        pose.headingRad = look.initialPose.headingRad; pose.speed = 0;
        return pose;
      }
      // A drive stopped by its group holds the pose at that group's end time.
      const local = Math.max(0, Math.min(move.endS - move.startS, tS - move.startS));
      interpAtTime(move.plan, local, sample);
      pose.x = sample.x; pose.y = sample.y; pose.headingRad = sample.heading;
      pose.speed = d && tS >= d.startS && tS < d.endS ? sample.speed : 0;
      return pose;
    },
  };
}

export function buildPathTimeline(plan: PlanResult, waypoints: readonly Waypoint[], commands: readonly RunCommand[] = []): AutoTimeline {
  return buildTimeline({ kind: "path", id: "path", pathId: "path", commands }, {
    plan: () => plan, path: () => ({ waypoints }), autoRoot: () => undefined,
  });
}

/**
 * the times playback steps between in an auto, s: its start, then where each
 * drive starts, reaches each of its waypoints and ends. A drive whose plan has
 * no waypoint times gives only its start and end.
 */
export function autoWaypointTimes(timeline: Pick<AutoTimeline, "drives">): number[] {
  const times = new Set<number>([0]);
  for (const drive of timeline.drives) {
    times.add(drive.startS);
    for (const at of drive.plan.waypointTimes ?? []) {
      const time = drive.startS + at;
      if (time <= drive.endS) times.add(time);
    }
    times.add(drive.endS);
  }
  return [...times].sort((a, b) => a - b);
}
