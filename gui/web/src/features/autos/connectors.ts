import { formatMeasurement, type UnitPreferences } from "../../units/measurements";
import { useSettingsStore } from "../settings/settingsStore";
// the connecting drives the preview predicts where one route does not start
// where the one before it ends (routeSummary.ts, RouteConnection). The
// preview plans each one and keys its plan by the step it belongs to, since
// the same path can follow different steps. Connector plans share the plan
// map with path plans under connectorKey().
import type { PlanResult } from "../../planner/types";
import { ROUTE_DISTANCE_TOLERANCE_M, type RouteConnection } from "./routeSummary";
import type { LaneLook } from "./timelineLanes";
import type { CommandEstimates } from "./stepEstimate";
import { placedKeys, placedToPathIds, runPlanKey, type CheckLane, type SetlistNode } from "./tree";

const PREFIX = "connect:";

/** the plan-map key of the connecting drive that belongs to step `nodeId`. */
export function connectorKey(nodeId: string): string {
  return `${PREFIX}${nodeId}`;
}

export function isConnectorKey(key: string): boolean {
  return key.startsWith(PREFIX);
}

/**
 * the connection that runs right before a path step. `owners` are the
 * nested-auto steps the path step runs inside, outermost first: a connection
 * into a nested auto belongs to the nested-auto step, so the same nested auto
 * can be connected differently at each place it runs.
 */
export type ConnectionAt = (pathNodeId: string, owners: readonly string[]) => RouteConnection | undefined;

export function connectionFinder(connections: readonly RouteConnection[]): ConnectionAt {
  const byRoute = new Map<string, RouteConnection[]>();
  for (const connection of connections) {
    byRoute.set(connection.routeNodeId, [...(byRoute.get(connection.routeNodeId) ?? []), connection]);
  }
  return (pathNodeId, owners) => byRoute.get(pathNodeId)
    ?.find((connection) => connection.nodeId === pathNodeId || owners.includes(connection.nodeId));
}

/** a connection whose path starts where the previous route ends, facing another way. */
export function turnsInPlace(connection: RouteConnection): boolean {
  return connection.distanceM != null && connection.distanceM <= ROUTE_DISTANCE_TOLERANCE_M + 1e-12;
}

/** step durations for the lane timeline, connecting drives included. */
export function laneLook(plans: ReadonlyMap<string, PlanResult>, connections: readonly RouteConnection[],
  autoRoot: (setlistId: string) => SetlistNode | undefined, branches: Readonly<Record<string, CheckLane>> = {},
  estimates?: CommandEstimates): LaneLook {
  const at = connectionFinder(connections);
  return {
    pathDuration: (id) => plans.get(id)?.duration,
    autoRoot,
    commandEstimate: estimates,
    branch: (checkId) => branches[checkId] ?? "yes",
    connectorDuration: (pathNodeId, owners) => {
      const connection = at(pathNodeId, owners);
      if (!connection) return undefined;
      const key = connectorKey(connection.nodeId);
      return [...placedKeys(key, owners), key].map((candidate) => plans.get(candidate)?.duration).find((d) => d !== undefined);
    },
    placedPathDuration: (pathNodeId, owners) => [...placedKeys(runPlanKey(pathNodeId), owners), ...placedToPathIds(pathNodeId, owners)]
      .map((key) => plans.get(key)?.duration).find((duration) => duration !== undefined),
  };
}

/**
 * what the step does before its path, for the step list. `connection.nodeId`
 * is the step; a nested-auto step names the path it leads into.
 */
export function connectionNote(connection: RouteConnection, preferences: UnitPreferences = useSettingsStore.getState()): string {
  const target = connection.nodeId === connection.routeNodeId ? "this path" : connection.toName;
  if (connection.from == null || connection.distanceM == null) {
    return `Drives from wherever the previous step leaves the robot to ${target}'s start first.`;
  }
  if (turnsInPlace(connection)) {
    return `Turns ${formatMeasurement(connection.headingRad ?? 0, "rad", preferences)} to ${target}'s start heading first.`;
  }
  const from = connection.fromName ? `${connection.fromName}'s end` : "the previous path's end";
  return `Drives ${formatMeasurement(connection.distanceM, "m", preferences, 2, true)} from ${from} to ${target}'s start first.`;
}

/** the connecting drive's label on the timeline and the field. */
export function connectorTitle(connection: RouteConnection, planned: boolean): string {
  if (connection.from == null) return `Drives to ${connection.toName}'s start from wherever the previous step leaves the robot`;
  const base = turnsInPlace(connection) ? `Turns to ${connection.toName}'s start heading` : `Drives to ${connection.toName}'s start`;
  const predicted = connection.predicted ? `${base}, predicted from the side of a check the preview follows` : base;
  return planned ? predicted : `${predicted} (not planned)`;
}

/**
 * a turn in place from `fromRad` to `toRad` along the shortest arc, as preview
 * samples [t, x, y, heading, speed]. The profile accelerates at `maxAlpha` up
 * to `maxOmega`; a limit that is not positive is left out, and with neither
 * the turn takes no time.
 */
export function turnInPlacePlan(x: number, y: number, fromRad: number, toRad: number,
  maxOmega: number, maxAlpha: number, count = 24): PlanResult {
  const delta = Math.atan2(Math.sin(toRad - fromRad), Math.cos(toRad - fromRad));
  const angle = Math.abs(delta), sign = Math.sign(delta) || 1;
  const omega = Number.isFinite(maxOmega) && maxOmega > 0 ? maxOmega : 0;
  const alpha = Number.isFinite(maxAlpha) && maxAlpha > 0 ? maxAlpha : 0;
  let duration = 0;
  let turned = (_t: number) => angle;
  if (angle > 0 && alpha > 0 && (omega === 0 || angle < omega * omega / alpha)) {
    // accelerate halfway, then brake: the turn never reaches maxOmega.
    const half = Math.sqrt(angle / alpha);
    duration = 2 * half;
    turned = (t) => t < half ? 0.5 * alpha * t * t : angle - 0.5 * alpha * (duration - t) ** 2;
  } else if (angle > 0 && alpha > 0) {
    const ramp = omega / alpha;
    duration = angle / omega + ramp;
    turned = (t) => t < ramp ? 0.5 * alpha * t * t
      : t < duration - ramp ? 0.5 * omega * ramp + omega * (t - ramp)
      : angle - 0.5 * alpha * (duration - t) ** 2;
  } else if (angle > 0 && omega > 0) {
    duration = angle / omega;
    turned = (t) => omega * t;
  }
  const n = duration > 0 ? Math.max(2, count) : 1;
  const samples = new Float64Array(n * 5);
  for (let i = 0; i < n; i++) {
    const t = n === 1 ? 0 : duration * i / (n - 1);
    const heading = fromRad + sign * Math.min(angle, Math.max(0, turned(t)));
    samples.set([t, x, y, n === 1 ? toRad : heading, 0], i * 5);
  }
  return { samples, stride: 5, count: n, duration };
}
