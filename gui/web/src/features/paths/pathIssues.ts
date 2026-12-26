import { measurement, quantityText, type QuantityText } from "../../units/measurements";
// what stands between this path and usable code. Three sources: the checks the path's
// own data decides (pathChecks), any other refusal of the emitter (it throws rather
// than emit a call that will not compile), and advice the emitter cannot give because
// the code is still valid without it. Each issue names the waypoint it belongs to when
// that is knowable, so a row can carry the red dot and a "Fix" can select it.
import type { PathProject } from "../../workspace/projectStore";
import { isHeadingMarker, type Heading, type Waypoint } from "./pathEditorStore";
import { generatePathCode } from "../../code/codegen";
import { NO_COMMAND_CALLS, type CommandCallMap, type EffectMap } from "../bindings/extensionResolve";
import { NO_SENSORS, type SensorLookup } from "../bindings/sensorLookup";
import { PathCheckError, activePackElements, pathChecks } from "./pathChecks";
import { LOCKS_IGNORED_ISSUE, lockMarkers, locksIgnored } from "./rotationLocks";
import type { Lang } from "../../planner/types";
import type { DrivetrainType } from "../robot/robotStore";
import { codeDrivetrain, legEndsAtRest, tankDropsHeading } from "./tankHeadings";
import { nameOf } from "../../vocabulary/names";
import type { PlanResult } from "../../planner/types";
import { waypointDeparturesFor, waypointTimesFor } from "../../planner/waypointTiming";
import { interpAtTime } from "../../canvas/path/trajectory";
import { startBiasIssue } from "./bias";

export interface PathIssue {
  id: string;
  message: QuantityText;
  /** the message in a few words, when its path check gives them, for a list beside the field that shows the message. */
  brief?: string;
  /** index of the waypoint the issue sits on, when it sits on one. */
  waypoint?: number;
  /** the field the issue is in, when a path check names one: "waypoints.2" is waypoint 2's position. */
  path?: string;
  /** advice, not a blocker: the code still generates. */
  soft?: boolean;
}

export const START_HEADING_ISSUE = "Set a fixed start heading so autos can use this path.";

/**
 * the rotation markers a differential drivetrain refuses, one per leg that
 * holds them. The robot faces along its path, so Tempo refuses a leg with a
 * rotation target or an aim when the auto is built; the editor hides the
 * markers, so the issue names where they still are. Markers of any other
 * kind are not counted here.
 */
export function differentialRotationIssues(path: PathProject): PathIssue[] {
  const legs = new Map<number, { angle: number; aim: number }>();
  for (const target of path.rotTargets ?? []) {
    if (!isHeadingMarker(target) || target.segment < 1 || target.segment >= path.waypoints.length) continue;
    const counts = legs.get(target.segment) ?? { angle: 0, aim: 0 };
    counts[target.kind]++;
    legs.set(target.segment, counts);
  }
  return [...legs].sort(([a], [b]) => a - b).map(([leg, { angle, aim }]) => {
    const what = [angle ? `${angle} rotation target${angle === 1 ? "" : "s"}` : "", aim ? `${aim} aim${aim === 1 ? "" : "s"}` : ""]
      .filter(Boolean).join(" and ");
    return { id: `differential-rotation:${leg}`, waypoint: leg,
      message: `The way to Waypoint ${leg} has ${what}, which a differential drivetrain cannot follow: it faces along its path. Remove ${angle + aim === 1 ? "it" : "them"} in Code, or set the robot's drivetrain to swerve.` };
  });
}

/**
 * the waypoint headings a differential drivetrain's code leaves out
 * (tankHeadings.ts): a fixed heading where the robot does not stop, and any
 * Face point. The code still builds, so each is advice.
 */
export function differentialHeadingIssues(path: PathProject): PathIssue[] {
  return path.waypoints.flatMap((w, index): PathIssue[] => {
    if (!tankDropsHeading(path.waypoints, index)) return [];
    const face = typeof w.heading === "object" && "facePoint" in w.heading;
    return [{ id: `differential-heading:${index}`, waypoint: index, soft: true,
      message: face
        ? `Waypoint ${index} faces a point, which a differential drivetrain cannot do: it faces along its path, so the code leaves the heading out.`
        : `Waypoint ${index} has a heading the code leaves out: a differential drivetrain accepts a waypoint heading only where the robot stops, since it faces along its path while it moves. Make it stop or wait here, or remove the heading.` }];
  });
}

/**
 * the largest angle a differential drivetrain may leave a rest point off the
 * heading it has there. A 45 degree difference swings the robot up to 0.31 m
 * off its line in simulation with the real follower; scaled linearly, 5
 * degrees stays inside the 5 cm default arrival tolerance.
 */
export const DEPARTURE_HEADING_TOLERANCE_RAD = 5 * Math.PI / 180;

/** `a - b` folded into [-pi/2, pi/2]: a leg the robot drives backward leaves half a turn from its heading. */
function lineOffset(a: number, b: number): number {
  const d = Math.atan2(Math.sin(a - b), Math.cos(a - b));
  return d > Math.PI / 2 ? d - Math.PI : d < -Math.PI / 2 ? d + Math.PI : d;
}

const angle = (rad: number) => measurement(rad, "rad");

/**
 * the rest points a differential drivetrain leaves off the heading it has
 * there: the start, and each waypoint the robot stops or waits at. The plan
 * faces along the path from its first sample, and the follower does not turn
 * the robot in place, so the robot starts at its own heading and swings off
 * the line until it lines up. A plan for other waypoints than the path's, or
 * no plan, gives nothing.
 */
export function differentialDepartureIssues(waypoints: readonly Waypoint[], plan: PlanResult | null | undefined): PathIssue[] {
  if (!plan || plan.count < 2 || waypoints.length < 2 || plan.waypointTimes?.length !== waypoints.length) return [];
  const out: PathIssue[] = [];
  const headingAt = (sample: number) => plan.samples[sample * plan.stride + 3];
  const start = waypoints[0].heading;
  // a start bias off the start heading is refused on its own.
  if (isFixedHeading(start) && !startBiasIssue(waypoints, true)) {
    const off = lineOffset(headingAt(0), start.fixedRad);
    if (Math.abs(off) > DEPARTURE_HEADING_TOLERANCE_RAD) {
      const along = Math.atan2(Math.sin(start.fixedRad + off), Math.cos(start.fixedRad + off));
      out.push({ id: "differential-departure:0", waypoint: 0, soft: true,
        message: quantityText`The robot starts ${angle(Math.abs(off))} off its path. A differential drivetrain does not turn in place, so it swings off the line as it starts. Set the start heading to ${angle(along)}.` });
    }
  }
  const arrivals = waypointTimesFor(plan, waypoints);
  const departures = waypointDeparturesFor(plan, arrivals);
  const headings = plan.waypointHeadings?.length === waypoints.length ? plan.waypointHeadings : undefined;
  const tolerance = 1e-9 * Math.max(1, plan.duration);
  for (let index = 1; index < waypoints.length - 1; index++) {
    if (!legEndsAtRest(waypoints, index)) continue;
    let next = 0;
    while (next < plan.count && plan.samples[next * plan.stride] <= departures[index] + tolerance) next++;
    if (next >= plan.count) continue;
    const arrived = headings?.[index] ?? interpAtTime(plan, arrivals[index]).heading;
    const off = lineOffset(headingAt(next), arrived);
    if (Math.abs(off) <= DEPARTURE_HEADING_TOLERANCE_RAD) continue;
    out.push({ id: `differential-departure:${index}`, waypoint: index, soft: true,
      message: quantityText`The robot stops at Waypoint ${index} facing ${angle(Math.abs(off))} off the path it leaves on. A differential drivetrain does not turn in place, so it swings off the line as it leaves. Add a ${nameOf("shape.bias")} at Waypoint ${index} so the path leaves the way it arrives.` });
  }
  return out;
}

/**
 * legs that aim at a point over the whole leg twice: a Face point heading and
 * whole-leg aims are each `.aimTarget(point)`, and each replaces the one
 * before it, so the robot follows only the last.
 */
export function wholeLegAimIssues(path: PathProject): PathIssue[] {
  return path.waypoints.flatMap((w, index): PathIssue[] => {
    if (index < 1) return [];
    const fixedEnd = typeof w.heading === "object" && "fixedRad" in w.heading;
    const face = typeof w.heading === "object" && "facePoint" in w.heading ? 1 : 0;
    // with a fixed end heading a marker from 0 is written `(0, point)`, which replaces nothing.
    const whole = fixedEnd ? 0 : (path.rotTargets ?? []).filter((target) => target.segment === index
      && target.kind === "aim" && target.at === 0 && target.until >= 1).length;
    if (face + whole < 2) return [];
    return [{ id: `whole-leg-aim:${index}`, waypoint: index, soft: true,
      message: `The way to Waypoint ${index} aims at a point the whole way ${face + whole} times${face ? `, its ${nameOf("heading.face")} heading included` : ""}. `
        + "Each replaces the one before it, so the robot follows only the last. Keep one, or start the others later on the way." }];
  });
}

const LANGS: Lang[] = ["java", "python", "cpp"];

/** true when a heading is a fixed angle (what the emitted startAt() carries). */
export function isFixedHeading(h: Heading | undefined): h is { fixedRad: number } {
  return typeof h === "object" && h !== null && "fixedRad" in h && Number.isFinite(h.fixedRad);
}

/** best guess at which waypoint an emitter message is about. */
function waypointFor(message: string, waypoints: Waypoint[]): number | undefined {
  const m = /Waypoint (\d+)/.exec(message);
  if (m) return Number(m[1]);
  if (/near zone/i.test(message)) {
    const i = waypoints.findIndex((w) => w.keepIn?.kind === "near");
    if (i >= 0) return i;
  }
  const ident = /identifier '([^']*)'/.exec(message)?.[1];
  if (ident != null) {
    const i = waypoints.findIndex((w) =>
      (w.events ?? []).some((e) => e.name.trim() === ident)
      || w.failCase?.command.trim() === ident
      || w.arriveWith?.command.trim() === ident
      || w.until?.trim() === ident);
    if (i >= 0) return i;
  }
  return undefined;
}

/**
 * the game-pack defaults a path sets for an id the active pack has no avoid
 * zone under. The robot prints a warning and runs the route, so each is advice.
 */
export function packDefaultIssues(path: Pick<PathProject, "enableZones" | "disableZones">): PathIssue[] {
  const elements = activePackElements();
  if (!elements) return [];
  const setting = [...(path.enableZones ?? []).map((id) => [id, "Avoid"]), ...(path.disableZones ?? []).map((id) => [id, "Allow through"])];
  return setting.filter(([id]) => !elements.get(id)?.has("avoid")).map(([id, value]) => ({ id: `pack-default:${value}:${id}`, soft: true,
    message: `Game-pack defaults: "${id}" is set to ${value}, and the active game pack has no avoid zone with that id. The setting does nothing on the robot.` }));
}

/** a problem that stops one language only is listed for `language` alone when it is
 *  given: the language the team exports, whose Code view reports the others. */
export function pathIssues(
  path: PathProject, effects: EffectMap, sensors: SensorLookup = NO_SENSORS, language?: Lang, calls: CommandCallMap = NO_COMMAND_CALLS,
  drivetrain: DrivetrainType = codeDrivetrain(),
): PathIssue[] {
  const out: PathIssue[] = [];
  const wps = path.waypoints;
  if (wps.length > 0 && !isFixedHeading(wps[0].heading)) {
    out.push({ id: "start-heading", message: START_HEADING_ISSUE, waypoint: 0, soft: true });
  }
  if (drivetrain === "differential") out.push(...differentialRotationIssues(path), ...differentialHeadingIssues(path));
  out.push(...wholeLegAimIssues(drivetrain === "differential"
    ? { ...path, waypoints: path.waypoints.map((w, index) => tankDropsHeading(path.waypoints, index) ? { ...w, heading: "any" } : w) } : path));
  if (wps.length < 1) return out;
  const markers = lockMarkers(path.rotTargets ?? []);
  if (markers.length > 0 && locksIgnored()) {
    const leg = Math.min(...markers.map((marker) => marker.segment));
    out.push({ id: "locks-ignored", message: LOCKS_IGNORED_ISSUE, waypoint: leg, soft: true });
  }
  out.push(...packDefaultIssues(path));
  const seen = new Set<string>();
  for (const lang of LANGS) {
    for (const check of pathChecks(path, lang, sensors, calls)) {
      if ((check.language && language != null && check.language !== language) || seen.has(check.key)) continue;
      seen.add(check.key);
      out.push({ id: `check:${check.key.split("\u0000").join(":")}`, message: check.message, waypoint: check.waypoint, path: check.path,
        ...(check.brief ? { brief: check.brief } : {}) });
    }
    try {
      generatePathCode(path, lang, effects, calls, sensors, { drivetrain });
    } catch (err) {
      // the checks above listed it, or it belongs to a language left out.
      if (err instanceof PathCheckError) continue;
      const message = err instanceof Error ? err.message : String(err);
      // the same refusal usually repeats per language; one row is enough.
      const key = message.replace(/ for (java|python|cpp) code generation/, "");
      if (seen.has(key)) continue;
      seen.add(key);
      out.push({ id: `codegen:${key}`, message, waypoint: waypointFor(message, wps) });
    }
  }
  return out;
}
