import type { PlanResult } from "../../planner/types";
import { waypointSamples } from "../../planner/waypointTiming";
import type { Bias, Waypoint } from "./pathEditorStore";

/** the shortest reach a handle drag stores; a pointer on the waypoint itself names no direction. */
export const MIN_BIAS_REACH_M = 0.05;

/**
 * the core's warning when a bias would make its leg collide and the leg is
 * planned without it, with `{leg}` the 1-based leg number
 * (tests/fixtures/api/bias.json, warning).
 */
export const BIAS_WARNING = "Leg {leg}: the bias at this waypoint would collide, so the path routes around it without the bias.";

/** the same warning where the robot then stops at a waypoint it would have driven through (warningStop). */
export const BIAS_WARNING_STOP = "Leg {leg}: the bias at this waypoint would collide, so the path routes around it without the bias and stops there.";

/**
 * the core's warning when a colliding bias was halved until a shorter one
 * cleared, and the leg keeps that shorter one
 * (tests/fixtures/api/bias.json, warningShortened).
 */
export const BIAS_WARNING_SHORTENED = "Leg {leg}: the bias at this waypoint was shortened to clear an obstacle.";

/**
 * the refusal of a differential drive's start bias that is not along its
 * start heading (tests/fixtures/api/authoringRefusals.json).
 */
export const START_BIAS_DIFFERENTIAL_ISSUE = "[Tempo] leg 1: a differential drivetrain leaves its start along its heading, so a start bias must point along the start heading or straight back from it; turn the bias or remove it";

/** the core's refusals of a bias, by the argument at fault (tests/fixtures/api/bias.json, errors). */
export const BIAS_ERRORS = {
  reach: "Bias reach must be a positive, finite distance.",
  direction: "Bias direction must be a finite angle.",
} as const;

/** the label the core's bias warnings open with for the start pose in place of `Leg {leg}` (tests/fixtures/api/bias.json, startLabel). */
export const BIAS_WARNING_START_LABEL = "Start";

/**
 * the waypoint a bias warning names, or null for any other message: N for
 * `Leg N`, the waypoint leg N ends at, and 0 for the start.
 */
export function biasWarningWaypoint(message: string): number | null {
  for (const warning of [BIAS_WARNING, BIAS_WARNING_STOP, BIAS_WARNING_SHORTENED]) {
    const [head, tail] = warning.split("{leg}");
    if (message === `${BIAS_WARNING_START_LABEL}${tail}`) return 0;
    if (!message.startsWith(head) || !message.endsWith(tail)) continue;
    const leg = Number(message.slice(head.length, message.length - tail.length));
    if (Number.isSafeInteger(leg) && leg > 0) return leg;
  }
  return null;
}

/** whether a bias warning belongs to waypoint `index` (0 is the start). */
export function biasWarningFor(message: string, index: number): boolean {
  return biasWarningWaypoint(message) === index;
}

/**
 * whether `message` is one of the core's bias warnings (dropped, dropped with
 * a stop, or shortened), alone or behind a label such as an auto's drive
 * name. The bias's handles on the field show how much of it the plan used and
 * why, and the waypoint's inspector keeps the warning, so the plan's status
 * line leaves these out.
 */
export function isBiasWarning(message: string): boolean {
  const unlabelled = message.replace(/^.*?: (?=(Leg \d+|Start): )/, "");
  return biasWarningWaypoint(unlabelled) != null;
}

/** whether `message` is the core's shortened-bias warning, alone or behind a label. */
export function isBiasShortenedWarning(message: string): boolean {
  return /(^|: )(Leg \d+|Start): the bias at this waypoint was shortened to clear an obstacle\.$/.test(message);
}

/**
 * how much of waypoint `index`'s bias the plan used where it used less than
 * the stored reach `requestedM`: the reach it planned with, 0 where it dropped
 * the bias, and the core's reason in a few plain words ("" where it gives
 * none). Null where the plan kept the bias whole or reports no reaches.
 */
export function biasUse(plan: PlanResult | null | undefined, index: number, requestedM: number): BiasUse | null {
  const used = plan?.biasReaches?.[index];
  if (used == null || !Number.isFinite(used) || used < 0 || used >= requestedM - 1e-9) return null;
  return { usedM: used, reason: plan?.biasReasons?.[index] ?? "" };
}

/** how much of a bias one side's leg used, and why ([`biasUse`]). */
export type BiasUse = { usedM: number; reason: string };

/** the handle end each side of a bias draws: the leg leaving the waypoint takes `ahead`, the leg arriving `behind`. */
export type BiasSides = { ahead: BiasUse | null; behind: BiasUse | null };

/**
 * how much of waypoint `index`'s bias each leg beside it used, where it used
 * less than the stored reach `requestedM`. Each side is judged only against
 * the leg it shapes, so the two can differ: the plan's per-side reaches when
 * it reports them, else its one reach a waypoint for both. `latest` reads a
 * plan made for a slightly older pointer during a drag: a side it kept whole
 * stays whole, and one it shortened keeps the reach it used, no longer than
 * the handle.
 */
export function biasSideUse(plan: PlanResult | null | undefined, index: number, requestedM: number, latest = false): BiasSides {
  const sides = plan?.biasSideReaches;
  if (!sides || sides.length < 2 * (index + 1)) {
    const one = latest ? null : biasUse(plan, index, requestedM);
    return { ahead: one, behind: one };
  }
  const side = (at: number): BiasUse | null => {
    const used = sides[2 * index + at];
    const reason = plan?.biasSideReasons?.[2 * index + at] ?? "";
    if (used == null || !Number.isFinite(used) || used < 0) return null;
    if (latest) return reason ? { usedM: Math.min(used, requestedM), reason } : null;
    return used < requestedM - 1e-9 ? { usedM: used, reason } : null;
  };
  return { behind: side(0), ahead: side(1) };
}

/** the words a handle's tooltip and label give a bias the plan used less of: "Shortened: would hit the hub", "Not used: ...". */
export function biasUseText(use: BiasUse): string {
  const what = use.usedM > 0 ? "Shortened" : "Not used";
  return use.reason ? `${what}: ${use.reason}` : what;
}

/** a stored bias the core accepts: a finite direction and a positive, finite reach. Anything else is null. */
export function validBias(value: unknown): Bias | null {
  if (value === null || typeof value !== "object") return null;
  const { dirRad, reachM } = value as Record<string, unknown>;
  if (typeof dirRad !== "number" || !Number.isFinite(dirRad)) return null;
  if (typeof reachM !== "number" || !Number.isFinite(reachM) || reachM <= 0) return null;
  return { dirRad, reachM };
}

/**
 * the segment JSON `bias`: the unit direction times the reach, in the frame
 * the direction is in. Its tip is where the curve's Bezier control point sits
 * on the leaving side; the arriving side's sits as far behind the waypoint.
 */
export function biasVector(bias: Bias): [number, number] {
  return [bias.reachM * Math.cos(bias.dirRad), bias.reachM * Math.sin(bias.dirRad)];
}

/**
 * the curve's tangent at a biased waypoint, as the plain preview's `tx`/`ty`
 * take it: three times {@link biasVector}. A cubic Hermite segment's inner
 * Bezier control points sit a third of its end tangents in from its ends, so
 * a tangent of three reaches puts each control point at a handle tip.
 */
export function biasTangent(bias: Bias): [number, number] {
  const [dx, dy] = biasVector(bias);
  return [3 * dx, 3 * dy];
}

/**
 * the bias a waypoint carries into planning and code. On the start
 * waypoint it is the direction the first leg leaves the start pose from rest.
 */
export function waypointBias(waypoints: readonly Waypoint[], index: number): Bias | null {
  return index >= 0 && index < waypoints.length ? validBias(waypoints[index]?.bias) : null;
}

/** which of a waypoint's two handle ends show. */
export type BiasHandleEnds = "both" | "ahead" | "behind";

/**
 * the handle ends waypoint `index` shows: the start only the leaving one
 * (`ahead`), the last waypoint only the arriving one (`behind`), every
 * other waypoint both. None on a path with fewer than two waypoints.
 */
export function biasHandleEnds(count: number, index: number): BiasHandleEnds | null {
  if (count < 2 || index < 0 || index >= count) return null;
  return index === 0 ? "ahead" : index === count - 1 ? "behind" : "both";
}

/** the two handle points, `ahead` along the direction and `behind` against it, each one reach from the waypoint. */
export function biasHandles(w: { x: number; y: number }, bias: Bias): { ahead: { x: number; y: number }; behind: { x: number; y: number } } {
  const [dx, dy] = biasVector(bias);
  return { ahead: { x: w.x + dx, y: w.y + dy }, behind: { x: w.x - dx, y: w.y - dy } };
}

/**
 * the bias a handle dragged to (x, y) sets. The `behind` handle points against
 * the direction, so its pointer sets the opposite one; both share the reach.
 */
export function biasFromHandle(w: { x: number; y: number }, handle: "ahead" | "behind", x: number, y: number): Bias {
  const sign = handle === "ahead" ? 1 : -1;
  const dx = sign * (x - w.x), dy = sign * (y - w.y);
  const reachM = Math.max(MIN_BIAS_REACH_M, Math.hypot(dx, dy));
  return { dirRad: dx === 0 && dy === 0 ? 0 : Math.atan2(dy, dx), reachM };
}

/**
 * `bias` turned onto `headingRad`, with the reach it carries along it, at
 * least {@link MIN_BIAS_REACH_M}. A differential drive leaves its start along
 * its heading. The direction is the heading's own number, so the code writes
 * the two the same and the core's check of the pair passes.
 */
export function biasAlongHeading(bias: Bias, headingRad: number): Bias {
  return { dirRad: headingRad, reachM: Math.max(MIN_BIAS_REACH_M, bias.reachM * Math.cos(bias.dirRad - headingRad)) };
}

/**
 * the largest sine of the angle between a differential drive's start bias
 * and its start heading or the heading's reverse that the core accepts
 * (tests/fixtures/api/bias.json, startHeadingTolerance): an angle stored to
 * four decimals passes.
 */
export const START_BIAS_HEADING_TOLERANCE = 1e-4;

/**
 * the refusal a differential drive gives the start bias of `waypoints`, or
 * null: a start bias must point along the start heading or straight back
 * from it, within {@link START_BIAS_HEADING_TOLERANCE}.
 */
export function startBiasIssue(waypoints: readonly Waypoint[], differential: boolean): string | null {
  const bias = differential ? waypointBias(waypoints, 0) : null;
  if (!bias) return null;
  const h = waypoints[0].heading;
  const heading = typeof h === "object" && "fixedRad" in h ? h.fixedRad : 0;
  return Math.abs(Math.sin(bias.dirRad - heading)) <= START_BIAS_HEADING_TOLERANCE ? null : START_BIAS_DIFFERENTIAL_ISSUE;
}

/**
 * the planner's automatic tangent at waypoint `index` with no bias there, as
 * the core's: the chord to the next waypoint at the start, the chord from the
 * one before at the end, and half the chord from the one before to the one
 * after in between, shortened to the shorter neighboring chord so its Bezier
 * handle fits a third of either leg (rust/core/src/spline.rs).
 */
export function automaticTangent(waypoints: readonly { x: number; y: number }[], index: number): [number, number] {
  const n = waypoints.length;
  const here = waypoints[index];
  if (n < 2 || !here) return [0, 0];
  if (index === 0) return [waypoints[1].x - here.x, waypoints[1].y - here.y];
  const before = waypoints[index - 1];
  if (index === n - 1) return [here.x - before.x, here.y - before.y];
  const after = waypoints[index + 1];
  const tx = (after.x - before.x) / 2, ty = (after.y - before.y) / 2;
  const length = Math.hypot(tx, ty);
  const limit = Math.min(Math.hypot(here.x - before.x, here.y - before.y), Math.hypot(after.x - here.x, after.y - here.y));
  return length > limit && length > 0 ? [tx * limit / length, ty * limit / length] : [tx, ty];
}

/** the shortest reach a faint handle shows, so it stays clear of its waypoint's dot. */
export const MIN_GHOST_REACH_M = 0.1;

/** how far along the plan, either side of a waypoint, its travel direction is read. */
const DIRECTION_SPAN_M = 0.02;

/**
 * the plan's travel direction where it passes waypoint `index`: from the
 * first sample at least 2 cm before the waypoint's sample to the first at
 * least 2 cm after it. Null where the plan does not move there.
 */
export function planDirectionAt(plan: PlanResult, waypoints: readonly { x: number; y: number }[], index: number): number | null {
  if (plan.count < 2 || index < 0 || index >= waypoints.length) return null;
  const { samples, stride, count } = plan;
  const at = Math.min(count - 1, Math.max(0, waypointSamples(plan, waypoints)[index] ?? 0));
  const x = samples[at * stride + 1], y = samples[at * stride + 2];
  let a = at, b = at;
  while (a > 0 && Math.hypot(samples[a * stride + 1] - x, samples[a * stride + 2] - y) < DIRECTION_SPAN_M) a--;
  while (b < count - 1 && Math.hypot(samples[b * stride + 1] - x, samples[b * stride + 2] - y) < DIRECTION_SPAN_M) b++;
  const dx = samples[b * stride + 1] - samples[a * stride + 1], dy = samples[b * stride + 2] - samples[a * stride + 2];
  return Math.hypot(dx, dy) < 1e-9 ? null : Math.atan2(dy, dx);
}

/**
 * the bias where the curve already passes waypoint `index` with none set:
 * the direction `plan` travels there when given (a plan made from the
 * current inputs), else the {@link automaticTangent}'s, and a reach of a
 * third of the automatic tangent, where the core puts its Bezier control
 * point, to 0.01 m and at least {@link MIN_GHOST_REACH_M}.
 */
export function defaultBias(waypoints: readonly { x: number; y: number }[], index: number, plan?: PlanResult | null): Bias {
  const [tx, ty] = automaticTangent(waypoints, index);
  const planned = plan ? planDirectionAt(plan, waypoints, index) : null;
  const dirRad = planned ?? (tx === 0 && ty === 0 ? 0 : Math.atan2(ty, tx));
  const reachM = Math.max(MIN_GHOST_REACH_M, Math.round(Math.hypot(tx, ty) / 3 * 100) / 100);
  return { dirRad, reachM };
}

/**
 * the bias waypoint `index`'s handles show: its own, or, for a waypoint
 * without one, the {@link defaultBias} a drag starts from, marked `ghost`.
 * A ghost is never stored, so it never reaches the plan or the code. `plan`
 * is the drawn plan when it was made from the current inputs. A
 * differential drive's start ghost lies along its start heading, where a
 * start bias may point. Null where the waypoint shows no handles.
 */
export function handleBias(waypoints: readonly Waypoint[], index: number,
  options: { plan?: PlanResult | null; differential?: boolean } = {}): { bias: Bias; ghost: boolean } | null {
  if (biasHandleEnds(waypoints.length, index) == null) return null;
  const own = waypointBias(waypoints, index);
  if (own) return { bias: own, ghost: false };
  const ghost = defaultBias(waypoints, index, options.plan);
  const h = waypoints[0].heading;
  return { bias: index === 0 && options.differential ? { ...ghost, dirRad: typeof h === "object" && "fixedRad" in h ? h.fixedRad : 0 } : ghost,
    ghost: true };
}
