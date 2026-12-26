import { coreAuthoring } from "../../planner/coreAuthoring";
import { aimWindowEnd, isHeadingMarker, uid, type HeadingMarker, type LockKeyMarker, type RotTarget } from "./pathEditorStore";
import { useRobotStore } from "../robot/robotStore";

/** A Rotation Lock freezes the heading from its place on, across waypoints,
 *  until a Rotation Key lets the robot turn again. */
export type LockMarkerKind = LockKeyMarker["kind"];

export type LockMarker = LockKeyMarker;

/** a Rotation Lock or Key marker. */
export function isLockMarker(r: RotTarget): r is LockMarker {
  return r.kind === "lock" || r.kind === "key";
}

/** whether the configured robot ignores Rotation Locks and Keys: a
 *  differential drive faces its travel and holds no heading of its own. */
export function locksIgnored(): boolean {
  return useRobotStore.getState().config.drivetrainType === "differential";
}

export const LOCKS_IGNORED_ISSUE = "Rotation Locks and Keys have no effect on a differential drive and are left out of the code.";

/** the heading targets of a list: rotation targets and aims, the markers that set a heading. */
export function headingTargets(list: readonly RotTarget[]): HeadingMarker[] {
  return list.filter(isHeadingMarker);
}

/** the Rotation Lock and Key markers of a list. */
export function lockMarkers(list: readonly RotTarget[]): LockMarker[] {
  return list.filter(isLockMarker);
}

/** leg `segment`'s markers in the order the core applies them: by position,
 *  every Lock before every Key at one position, then authored order. A Key at
 *  the same place as a Lock therefore always ends the hold there. The
 *  generated code and the preview request use the same order. */
export function legLockMarkers(list: readonly RotTarget[], segment: number): LockMarker[] {
  return lockMarkers(list)
    .filter((m) => m.segment === segment)
    .map((m, index) => ({ m, index }))
    .sort((a, b) => a.m.at - b.m.at || kindRank(a.m.kind) - kindRank(b.m.kind) || a.index - b.index)
    .map(({ m }) => m);
}

const kindRank = (kind: LockMarkerKind) => (kind === "lock" ? 0 : 1);

/** whether a Lock is in force just before fraction `at` of leg `segment`,
 *  with every marker resolved in route order as the robot resolves them. */
export function lockedBefore(list: readonly RotTarget[], segment: number, at: number): boolean {
  let locked = false;
  for (let leg = 1; leg <= segment; leg++) {
    for (const marker of legLockMarkers(list, leg)) {
      if (leg === segment && marker.at >= at) return locked;
      locked = marker.kind === "lock";
    }
  }
  return locked;
}

/** a stretch of one leg the core holds: from `from` to `to`, fractions of the
 *  leg's path distance. A stretch carried in from an earlier leg holds at its
 *  start too; one a Lock opens on the leg holds only after the Lock, so a
 *  heading due at the Lock itself is still reached. */
export interface HeldSpan { from: number; to: number; enteredLocked: boolean }

/** the stretches each leg holds, legs 1..`legs`, with every marker resolved
 *  in route order (rotation_locks::resolve_spans in the core). Index 0 is
 *  empty. */
export function heldSpans(list: readonly RotTarget[], legs: number): HeldSpan[][] {
  const markers = Array.from({ length: Math.max(0, legs) }, (_, leg) =>
    legLockMarkers(list, leg + 1).map(({ kind, at }) => ({ kind, at })));
  return [[], ...coreAuthoring<HeldSpan[][]>({ op: "spans", legs: markers })];
}

/** whether a heading due at fraction `at` of a leg falls inside one of its
 *  held stretches, where the core ignores it. */
export function heldAt(spans: readonly HeldSpan[], at: number): boolean {
  return spans.some((span) => at <= span.to && (at > span.from || span.enteredLocked));
}

/** the marker a new one at fraction `at` of leg `segment` should be: a Key
 *  where the route is already locked, else a Lock. */
export function nextMarkerKind(list: readonly RotTarget[], segment: number, at: number): LockMarkerKind {
  return lockedBefore(list, segment, at) ? "key" : "lock";
}

/** the core's Rotation Lock warnings, `{leg}` the 1-based leg it names
 *  (tests/fixtures/api/rotationLocks.json, warnings). */
export const LOCK_WARNINGS = {
  headingInLock: "Leg {leg}: a rotation target or waypoint heading is inside a Rotation Lock; the Lock wins and the heading is ignored.",
  aimInLock: "Leg {leg}: an aim is inside a Rotation Lock; the Lock wins and the aim does not turn the robot until a Rotation Key.",
  lockNeverReleased: "Leg {leg}: a Rotation Lock is never released by a Rotation Key; the robot holds its heading to the end of the route.",
  lockSlowed: "Leg {leg}: the turn after a Rotation Key could not fit at the speed the leg carries on; the leg slows to a stop at its end.",
} as const;

/** the leg a Rotation Lock warning names, or null for any other message. */
export function lockWarningLeg(message: string): number | null {
  for (const warning of Object.values(LOCK_WARNINGS)) {
    const [head, tail] = warning.split("{leg}");
    if (!message.startsWith(head) || !message.endsWith(tail)) continue;
    const leg = Number(message.slice(head.length, message.length - tail.length));
    if (Number.isSafeInteger(leg) && leg > 0) return leg;
  }
  return null;
}

/** the share of leg `afterIndex + 1`'s straight-line length that ends at a
 *  waypoint inserted at (x, y) after waypoint `afterIndex`: the first half of
 *  the split leg. Half for a leg of no length. */
export function insertShare(waypoints: readonly { x: number; y: number }[], afterIndex: number, x: number, y: number): number {
  const from = waypoints[afterIndex], to = waypoints[afterIndex + 1];
  if (!from || !to) return 1;
  const first = Math.hypot(x - from.x, y - from.y), second = Math.hypot(to.x - x, to.y - y);
  return first + second > 1e-9 ? first / (first + second) : 0.5;
}

/** where fraction `at` of a leg lands once a waypoint splits the leg at
 *  `share`: on the first half up to the new waypoint, else on the second. */
export function splitLegFraction(at: number, share: number): { second: boolean; at: number } {
  if (at <= share) return { second: false, at: share > 1e-9 ? Math.min(1, at / share) : 0 };
  return { second: true, at: share < 1 - 1e-9 ? Math.max(0, Math.min(1, (at - share) / (1 - share))) : 1 };
}

/** rotation markers after a waypoint is inserted after waypoint `afterIndex`,
 *  splitting leg `afterIndex + 1` at `share` (insertShare). Every marker
 *  keeps its place on the route: one on the split leg moves to the half it
 *  falls in, rescaled to that half. An aim's window is the one marker with an
 *  extent; one that spans the new waypoint becomes two aims at the same
 *  point, to the new waypoint and on from it, so the robot aims over the same
 *  stretch. A Lock and its Key are points, and the stretch between them stays
 *  as each keeps its place. Legs after the split renumber. */
export function rotTargetsAfterInsert(list: readonly RotTarget[], afterIndex: number, share: number): RotTarget[] {
  const leg = afterIndex + 1;
  return list.flatMap((r): RotTarget[] => {
    if (r.segment > leg) return [{ ...r, segment: r.segment + 1 }];
    if (r.segment < leg) return [r];
    const start = splitLegFraction(r.at, share);
    if (r.kind !== "aim") return [{ ...r, segment: start.second ? leg + 1 : leg, at: start.at }];
    const end = splitLegFraction(r.until, share);
    if (!end.second) return [{ ...r, at: start.at, until: aimWindowEnd(start.at, end.at) }];
    // a window that starts at the new waypoint lies wholly on the second half.
    if (start.second || start.at >= 1) {
      const at = start.second ? start.at : 0;
      return [{ ...r, segment: leg + 1, at, until: aimWindowEnd(at, end.at) }];
    }
    return [{ ...r, at: start.at, until: 1 }, { ...r, id: uid("rt"), segment: leg + 1, at: 0, until: aimWindowEnd(0, end.at) }];
  });
}

/** rotation targets after deleting waypoint `index` from `waypoints`. A
 *  heading target on the vanished leg goes with it. A Lock or Key keeps its
 *  place on the route: the two legs that met at an interior waypoint merge,
 *  and a marker on either lands on the merged leg at its share of the two
 *  straight-line lengths; a marker on a vanished end leg moves to the end of
 *  the route that remains. Legs after the deleted waypoint renumber. */
export function rotTargetsAfterDelete(list: readonly RotTarget[], waypoints: readonly { x: number; y: number }[], index: number): RotTarget[] {
  const n = waypoints.length;
  const length = (a: number, b: number) => Math.hypot(waypoints[b].x - waypoints[a].x, waypoints[b].y - waypoints[a].y);
  const interior = index > 0 && index < n - 1;
  const first = interior ? length(index - 1, index) : 0;
  const total = interior ? first + length(index, index + 1) : 0;
  const share = (part: number) => (total > 1e-9 ? part / total : 0.5);
  const out: RotTarget[] = [];
  for (const r of list) {
    if (!isLockMarker(r)) {
      if (r.segment === index) continue;
      const segment = r.segment > index ? r.segment - 1 : r.segment;
      if (segment >= 1) out.push(segment === r.segment ? r : { ...r, segment });
      continue;
    }
    let segment = r.segment, at = r.at;
    if (index === 0) {
      if (r.segment === 1) at = 0;
      else segment = r.segment - 1;
      if (r.segment === 1 && n < 3) continue;
    } else if (index === n - 1) {
      if (r.segment === index) { segment = index - 1; at = 1; }
    } else if (r.segment === index) {
      at = share(r.at * first);
    } else if (r.segment === index + 1) {
      segment = index; at = share(first + r.at * (total - first));
    } else if (r.segment > index + 1) {
      segment = r.segment - 1;
    }
    if (segment < 1 || segment > n - 2) continue;
    at = Math.max(0, Math.min(1, at));
    out.push(segment === r.segment && at === r.at ? r : { ...r, segment, at });
  }
  return out;
}
