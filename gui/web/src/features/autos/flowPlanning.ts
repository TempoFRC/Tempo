// the drives of an auto the robot drives through a join without stopping,
// and what each one's plan reads of the drive before and after it. A route
// that ends moving (FlowLink) is planned to end at the speed the core
// negotiates for the join, and the drive after it, the next route or the
// connecting drive to its start, starts from where that plan hands the
// robot over. A connecting drive ends moving into its route wherever the
// core's join rule lets it, as the libraries flow every connecting drive into
// its route. Each such drive's plan is its step's own (runPlanKey) or its
// connection's (connectorKey), or either at a place a nested auto runs.
import { connectorKey, turnsInPlace } from "./connectors";
import { decideJoin, DEFAULT_JOIN_TOLERANCE, type JoinDecision } from "./flowJoins";
import type { FlowLink, RouteConnection, RouteStartJoin } from "./routeSummary";
import { placedRunKey, runPlanKey } from "./tree";

/** one drive whose plan starts or ends moving. */
export interface FlowDrive {
  /** its plan's key: the path step's own, or the connecting drive's. */
  key: string;
  /** the path step it drives, or the connection it belongs to. */
  stepId?: string;
  connection?: RouteConnection & { from: NonNullable<RouteConnection["from"]> };
  /** the key of the drive whose plan's exit it starts from. */
  entryFrom?: string;
  /** the drive it ends moving into, and the join's turn cap. */
  flowOut?: { capMps: number; nextKey: string };
  /**
   * the drive to its start the binding runs where the route before, which
   * was to flow into it, ends at rest after all (FlowLink.restConnection).
   */
  restFrom?: RouteConnection;
}

/**
 * the drives that start or end moving: the routes of `flows` and the drives
 * after them, and each connecting drive of `connections` that ends moving into
 * its route, as `intoRoute` decides (connectorJoin). Keyed by plan key. A
 * nested auto's routes are planned once for the auto, and again for each place
 * a drive flows into its first route there: that route and every drive its
 * chain hands the robot to inside the auto, under the place's keys
 * (placedKey).
 */
export function flowDrives(flows: readonly FlowLink[], connections: readonly RouteConnection[],
  intoRoute: (connection: RouteConnection & { from: NonNullable<RouteConnection["from"]> }) => JoinDecision | null): Map<string, FlowDrive> {
  const drives = new Map<string, FlowDrive>();
  const drive = (key: string, fields: Omit<FlowDrive, "key">) => {
    drives.set(key, { ...drives.get(key), ...fields, key });
  };
  // the drive to a route's start, by the step that owns it: the route's own
  // step, or the nested-auto step whose auto the route starts
  const byOwner = new Map(connections.map((connection) => [connection.nodeId, connection]));
  // the routes a drive flows into at a place a nested auto runs, and the
  // drive each starts from there
  const placed: { place: string; key: string; entryFrom: string }[] = [];
  // the links out of a nested auto's last route, which plan apart from the
  // auto's own plan of it, at the place it runs
  const leaving: { key: string; base: string; fields: Omit<FlowDrive, "key"> }[] = [];
  for (const flow of flows) {
    const base = runPlanKey(flow.fromNodeId);
    const from = flow.fromPlace ? placedKey(flow.fromPlace, base) : base;
    const connection = flow.joins ? undefined : byOwner.get(flow.toPlace ?? flow.toNodeId);
    if (!flow.joins && !connection?.from) continue;
    const route = runPlanKey(flow.toNodeId);
    const nextKey = connection ? connectorKey(connection.nodeId) : flow.toPlace ? placedKey(flow.toPlace, route) : route;
    const fields = { stepId: flow.fromNodeId, flowOut: { capMps: flow.capMps, nextKey } };
    if (flow.fromPlace) leaving.push({ key: from, base, fields });
    else drive(from, fields);
    if (connection?.from) drive(nextKey, { connection: { ...connection, from: connection.from }, entryFrom: from });
    else if (flow.toPlace) placed.push({ place: flow.toPlace, key: route, entryFrom: from });
    else drive(nextKey, { stepId: flow.toNodeId, entryFrom: from, ...(flow.restConnection ? { restFrom: flow.restConnection } : {}) });
  }
  for (const connection of connections) {
    if (!connection.from || turnsInPlace(connection)) continue;
    const located = { ...connection, from: connection.from };
    const decision = intoRoute(located);
    if (!decision?.flows) continue;
    const key = connectorKey(connection.nodeId);
    const route = runPlanKey(connection.routeNodeId);
    if (connection.nodeId === connection.routeNodeId) {
      drive(key, { connection: located, flowOut: { capMps: decision.capMps, nextKey: route } });
      drive(route, { stepId: connection.routeNodeId, entryFrom: key });
    } else {
      // a nested-auto step's drive into the auto's first route
      drive(key, { connection: located, flowOut: { capMps: decision.capMps, nextKey: placedKey(connection.nodeId, route) } });
      placed.push({ place: connection.nodeId, key: route, entryFrom: key });
    }
  }
  for (const { place, key: first, entryFrom: start } of placed) {
    let key: string | undefined = first;
    let entryFrom = start;
    const seen = new Set<string>();
    while (key && !seen.has(key)) {
      seen.add(key);
      const base: FlowDrive = drives.get(key) ?? { key, stepId: key.slice(runPlanKey("").length) };
      const copy: FlowDrive = { ...base, key: placedKey(place, key), entryFrom,
        ...(base.flowOut ? { flowOut: { ...base.flowOut, nextKey: placedKey(place, base.flowOut.nextKey) } } : {}) };
      delete copy.restFrom;
      drives.set(copy.key, { ...drives.get(copy.key), ...copy });
      entryFrom = copy.key;
      key = base.flowOut?.nextKey;
    }
  }
  for (const { key, base, fields } of leaving) {
    // the auto's last route at this place: as the auto's own plan of it
    // enters it, or as this place's chain does
    drive(key, { ...(drives.get(key) ?? { entryFrom: drives.get(base)?.entryFrom }), ...fields });
  }
  return drives;
}

/** `key`, a step's or a connecting drive's plan key, at the place `place` runs its nested auto. */
export function placedKey(place: string, key: string): string {
  return key.startsWith(runPlanKey("")) ? placedRunKey(place, key.slice(runPlanKey("").length))
    : connectorKey(`${place}/${key.slice(connectorKey("").length)}`);
}

/** what a connecting drive's join into its route reads of the drive itself. */
export interface ConnectorJoinInputs {
  /** the route's start join, in the frame the connection is in. */
  next: RouteStartJoin;
  /** the drive's top speed and acceleration limit. */
  topMps: number;
  accelMps2: number;
  differential: boolean;
  reachM: number;
  /** a command runs before the route's first leg or its run. */
  runsBefore: boolean;
}

/**
 * how a connecting drive joins the route it leads into: it ends on the
 * route's start, and on its start heading unless the robot is differential
 * and the route names none, so it joins the route itself, moving wherever the
 * turn into the route's first leg carries speed. Null where a command runs
 * before the route.
 */
export function connectorJoin(connection: RouteConnection & { from: NonNullable<RouteConnection["from"]> },
  inputs: ConnectorJoinInputs): JoinDecision | null {
  if (inputs.runsBefore) return null;
  const { from, to } = connection;
  return decideJoin({
    end: to,
    before: from,
    endHeadingRad: inputs.differential && inputs.next.headingFree ? null : to.headingRad,
    start: to,
    after: inputs.next.after,
    nextStartFree: inputs.next.headingFree,
    fraction: 1,
    tolerance: DEFAULT_JOIN_TOLERANCE,
    differential: inputs.differential,
    reachM: inputs.reachM,
    topMps: [inputs.topMps, inputs.next.topMps, inputs.topMps],
    endVelocityMps: 0,
    accelMps2: inputs.accelMps2,
    stops: inputs.next.stayWithin,
    nextFirstLeg: inputs.next.firstLeg,
  });
}
