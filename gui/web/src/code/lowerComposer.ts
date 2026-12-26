import { normalizeFactoryReferences } from "./factoryReferences";
import { quantizeDocument } from "../units/documentPrecision";
import { rotationRadians, toleranceRadians, turnRateRadians } from "../features/paths/angleStorage";
import { roundCommittedValue, sameQuantity, SI_UNITS } from "../units/measurements";
// Composer chain -> PathProject. The inverse of genComposerExpr in codegen.ts:
// `.startAt(pose)` is waypoint 0 and `Composer.named(name)` is the path's name. Speed and
// limits configure the next `.to(...)`; control, curve, extension and the
// remaining leg options follow `.to(...)`.
import type { PathProject } from "../workspace/projectStore";
import { isHeadingMarker, uid, type Bias, type CrossingTarget, type EventMarker, type RobotExtensionSpec, type RotTarget, type Waypoint } from "../features/paths/pathEditorStore";
import { BIAS_ERRORS } from "../features/paths/bias";
import { isLockMarker, legLockMarkers, type LockMarker, type LockMarkerKind } from "../features/paths/rotationLocks";
import { codeDrivetrain, tankDropsHeading } from "../features/paths/tankHeadings";
import type { DrivetrainType } from "../features/robot/robotStore";
import { composerNumber, generatePathSource, pathCodeName, type AvoidZoneSpec } from "./codegen";
import { configuredRobotLimits, pathLegLimits, presetLimits, resolvedPathLimits } from "../features/paths/pathLimits";
import { composerPreset, firstLegUsesPathDefaults, nativeSpeedLimits, routeUsesRuntimeDefaults, sameMotionLimits, samePrintedLimits } from "./composerLimits";
import { NO_COMMAND_CALLS, resolveSegmentExtensions, type CommandCallMap, type EffectMap } from "../features/bindings/extensionResolve";
import { NO_SENSORS, sensorWithCodeName, typedConditionName, type SensorLookup } from "../features/bindings/sensorLookup";
import { parseChain, type Call, type Expr, type Statement } from "./chain";
import {
  asAlliance,
  asConstruct,
  asEnumMember,
  asFactory,
  asFactoryChain,
  asMeters,
  asCoordinate,
  asPoint,
  asPose,
  asRadians,
  asRotation,
  asSeconds,
  asTurnRate,
  canonicalMethod,
  canonicalType,
  describeExpr,
  expectArity,
  expectBool,
  expectIdentifier,
  expectNumber,
  expectString,
} from "./dialect";
import { CodeError, retiredRunCall, closestSpotRemoved, retiredSpeedLevel, unsupportedCall } from "./errors";
import { RETIRED_SPEED_LEVELS, SPEED_LEVELS } from "../features/paths/speedLevels";
import { declarationCodeName, refreshNamedSource } from "./declarationName";
import { compact, keepNumber, without } from "./preserve";
import type { CodeLang, LineRange, ParseOutcome } from "./types";

export interface PathParseContext {
  readonly current: PathProject;
  readonly effects: EffectMap;
  /** method calls and C++ handles, so `.runAfter(intake())` and `.run_after(spinUp)` read back as their commands' aliases. */
  readonly calls?: CommandCallMap;
  /** the sensors a leg's `.endWhen(...)` can name. */
  readonly sensors?: SensorLookup;
  /** the drivetrain the code was written for; the configured robot's when absent. */
  readonly drivetrain?: DrivetrainType;
}

const r = composerNumber;

/** the law each stored follower emits, and the follower a freshly typed law stores. */
const LAW_OF_FOLLOW: Readonly<Record<string, string>> = { trajectory: "standard", differential: "standard" };
const FOLLOW_OF_LAW: Readonly<Record<string, string>> = { standard: "trajectory" };
const PRESETS: ReadonlySet<string> = new Set(SPEED_LEVELS);

const LEAD_CALLS: Readonly<Record<CodeLang, readonly string[]>> = {
  java: ["named", "resetOdometry", "originAlliance", "limits", "speed", "avoid", "allow", "ignore", "to"],
  python: ["named", "reset_odometry", "origin_alliance", "limits", "speed", "avoid", "allow", "ignore", "to"],
  cpp: ["named", "reset_odometry", "origin_alliance", "limits", "speed", "avoid", "allow", "ignore", "to"],
};
const LEG_CALLS: Readonly<Record<CodeLang, readonly string[]>> = {
  java: ["to", "control", "speed", "limits", "curve", "extension", "rotationTarget", "aimTarget", "stayWithin", "runBefore", "run", "runAfter", "giveUpAfter", "runOnFailure", "endWhen", "arriveWith", "arriveWithin", "cross", "arrival", "noNarrowTurns", "rotationLock", "rotationKey"],
  python: ["to", "control", "speed", "limits", "curve", "extension", "rotation_target", "aim_target", "stay_within", "run_before", "run", "run_after", "give_up_after", "run_on_failure", "end_when", "arrive_with", "arrive_within", "cross", "arrival", "no_narrow_turns", "rotation_lock", "rotation_key"],
  cpp: ["to", "control", "speed", "limits", "curve", "extension", "rotation_target", "aim_target", "stay_within", "run_before", "run", "run_after", "give_up_after", "run_on_failure", "end_when", "arrive_with", "arrive_within", "cross", "arrival", "no_narrow_turns", "rotation_lock", "rotation_key"],
};

const CANONICAL_LEG_CALLS: Readonly<Record<CodeLang, readonly string[]>> = {
  java: LEG_CALLS.java.map(canonicalMethod),
  python: LEG_CALLS.python.map(canonicalMethod),
  cpp: LEG_CALLS.cpp.map(canonicalMethod),
};

interface Limits { maxV: number; maxA: number; maxC: number; maxOmega?: number; maxAlpha?: number; endVel: number }
type Seg = { preset: string } | Limits;

/** one `.rotationTarget(...)` or `.aimTarget(...)` call on a leg. `whole` marks `.aimTarget(point)`, which may be the waypoint's own heading. */
type RotSpec =
  | { kind: "angle"; at: number; rad: number; turnRateRad?: number }
  | { kind: "aim"; at: number; until: number; aim: { x: number; y: number }; turnRateRad?: number; whole?: boolean; line: number };

interface LegSpec {
  first: Call;
  to: Call;
  last: Call;
  x: number;
  y: number;
  heading: Waypoint["heading"];
  bias?: Bias;
  law?: string;
  seg?: Seg;
  straight?: boolean;
  extension?: RobotExtensionSpec | null;
  rotTargets: RotSpec[];
  /** Rotation Locks and Keys in the order the code writes them. */
  locks: { kind: LockMarkerKind; at: number }[];
  keepIn?: Waypoint["keepIn"];
  events: EventMarker[];
  deadline?: number;
  failCommand?: string;
  arriveWith?: NonNullable<Waypoint["arriveWith"]>;
  /** the code name `.endWhen(...)` passes: a plain name, or a Java method's `name()`. */
  endWhen?: { ref: string; line: number };
  tolerance?: Waypoint["tolerance"];
  crossings: NonNullable<Waypoint["crossings"]>;
  junction?: Waypoint["junction"];
}

interface Running { law: string; seg: Seg; straight: boolean; extension: RobotExtensionSpec | null; junction?: Waypoint["junction"] }

function sameSegment(left: Seg, right: Seg): boolean {
  if ("preset" in left || "preset" in right) return "preset" in left && "preset" in right && left.preset === right.preset;
  return samePrintedLimits(left, right) && sameQuantity({ value: left.endVel, unit: "m/s" }, { value: right.endVel, unit: "m/s" });
}

function extensionKey(e: RobotExtensionSpec | null | undefined): string {
  return e ? `${r(e.frontM)}:${r(e.backM)}:${r(e.leftM)}:${r(e.rightM)}` : "0:0:0:0";
}

function junctionKey(j: Waypoint["junction"]): string {
  if (!j) return "through";
  if (j.type === "stop") return "stop";
  if (j.type === "wait") return `wait:${r(j.seconds)}`;
  const f = j.fraction ?? 1;
  return f === 1 ? "through" : `through:${r(f)}`;
}

function keepInKey(k: Waypoint["keepIn"]): string {
  if (!k) return "none";
  switch (k.kind) {
    case "zone": return `zone:${k.id}`;
    case "near": return `near:${k.id}:${r(k.distM)}`;
    case "rect": return `rect:${[k.minX, k.minY, k.maxX, k.maxY].map(r).join(",")}`;
    case "circle": return `circle:${[k.cx, k.cy, k.r].map(r).join(",")}`;
  }
}

function limitsOf(call: Call): Limits {
  if (call.args.length === 3 || call.args.length === 5) {
    const [maxV, maxA, maxC, maxOmega, maxAlpha] = call.args.map((arg, index) => expectNumber(arg,
      ["Max velocity in m/s", "Max acceleration in m/s^2", "Max centripetal acceleration in m/s^2", "Max angular velocity in rad/s", "Max angular acceleration in rad/s^2"][index]));
    return { maxV, maxA, maxC, ...(maxOmega === undefined ? {} : { maxOmega, maxAlpha }), endVel: 0 };
  }
  expectArity(call, [1, 3, 5], ".limits");
  const expr = call.args[0];
  const construct = asConstruct(expr);
  if (construct == null || construct.type !== "TrajectoryConstraints") {
    throw new CodeError(expr.line, `.limits(...) takes three or five SI numbers, or TrajectoryConstraints, not ${describeExpr(expr)}.`);
  }
  if (![5, 6, 8].includes(construct.args.length)) throw new CodeError(expr.line, "TrajectoryConstraints needs five or six linear/boundary values, or eight values including angular velocity and acceleration.");
  const [maxV, maxA, maxC, startVel, endVel, steerRate = 0, maxOmega, maxAlpha] = construct.args.map((arg, index) => expectNumber(arg,
    ["Max velocity", "Max acceleration", "Max centripetal acceleration", "Start velocity", "End velocity", "Steer-rate limit", "Max angular velocity", "Max angular acceleration"][index]));
  if (startVel !== 0 || steerRate !== 0) throw new CodeError(expr.line,
    "The path editor cannot represent nonzero start velocity or steer-rate limits. Keep this Composer in the robot project, or use zero for those fields.", true);
  return { maxV, maxA, maxC, ...(maxOmega === undefined ? {} : { maxOmega, maxAlpha }), endVel };
}

function speedOf(call: Call): Seg {
  expectArity(call, 1, ".speed");
  const preset = asEnumMember(call.args[0], "Speed", "The speed");
  if (preset in RETIRED_SPEED_LEVELS) throw retiredSpeedLevel(call.line, preset, RETIRED_SPEED_LEVELS[preset]);
  if (!PRESETS.has(preset)) throw new CodeError(call.line, `Speed.${preset} isn't a speed level. Use ${SPEED_LEVELS.slice(0, -1).join(", ")} or ${SPEED_LEVELS.at(-1)}.`);
  const limits = nativeSpeedLimits(preset as NonNullable<Waypoint["preset"]>);
  const expected = presetLimits(preset as NonNullable<Waypoint["preset"]>, configuredRobotLimits());
  return sameMotionLimits(quantizeDocument(limits), expected) ? { preset } : { ...limits, endVel: 0 };
}

function extensionOf(expr: Expr): RobotExtensionSpec | null {
  const factory = asFactory(expr);
  if (factory != null && factory.type === "RobotExtension") {
    if (factory.method === "none") return null;
    if (factory.method === "rect") {
      expectArity(factory.call, 4, "RobotExtension.rect");
      const [frontM, backM, leftM, rightM] = factory.args.map((arg) => expectNumber(arg, "An extension distance"));
      return { frontM, backM, leftM, rightM };
    }
  }
  throw new CodeError(expr.line, `.extension(...) takes RobotExtension.rect(front, back, left, right) or RobotExtension.none(), not ${describeExpr(expr)}.`);
}

/** the reader's message for a call or type the rotation API no longer has. */
function rotationReplaced(line: number, written: string): CodeError {
  return new CodeError(line, `${written} was replaced by .rotationTarget(fraction, heading) and .aimTarget(point). `
    + "Turn to a heading part of the way to a waypoint with .rotationTarget, or face a field point with .aimTarget.");
}

/** a removed `Aim.*` value anywhere a heading or point is read. */
function rejectAim(expr: Expr): void {
  const chain = asFactoryChain(expr);
  if (chain?.first.type === "Aim") throw rotationReplaced(expr.line, `\`Aim.${chain.first.method}(...)\``);
}

/** a fraction of the way along the leg, in [0, 1]. */
function fractionOf(expr: Expr, what: string): number {
  const value = expectNumber(expr, what);
  if (value < 0 || value > 1) throw new CodeError(expr.line, `${what} is a fraction of the way to the waypoint, from 0 to 1; got ${value}.`);
  return value;
}

/** Python passes the turn rate positionally or as `turn_rate=`. */
function splitTurnRate(args: Expr[], what: string): { positional: Expr[]; rate?: Expr } {
  const keyword = args.filter((arg) => arg.kind === "keywordArg");
  for (const arg of keyword) {
    if (arg.kind === "keywordArg" && canonicalMethod(arg.name) !== "turnRate") {
      throw new CodeError(arg.line, `${what} doesn't take \`${arg.name}=\`; its only keyword is turn_rate.`);
    }
  }
  const rate = keyword[0]?.kind === "keywordArg" ? keyword[0].value : undefined;
  return { positional: args.filter((arg) => arg.kind !== "keywordArg"), ...(rate ? { rate } : {}) };
}

function positiveRate(expr: Expr): number {
  const rate = asTurnRate(expr, "The turn rate");
  if (!(rate > 0)) throw new CodeError(expr.line, `The turn rate must be positive; got ${rate}.`);
  return rate;
}

/** `.rotationTarget(fraction, heading[, turnRate])`. */
function rotationTargetOf(call: Call): RotSpec {
  const { positional, rate } = splitTurnRate(call.args, `\`.${call.name}(\``);
  if (positional.length < 2 || positional.length > (rate ? 2 : 3)) {
    throw new CodeError(call.line, `\`.${call.name}(\` takes a fraction of the way to the waypoint, a heading and an optional turn rate.`);
  }
  rejectAim(positional[1]);
  const rateExpr = rate ?? positional[2];
  return {
    kind: "angle", at: fractionOf(positional[0], "The rotation target's position"),
    rad: asRotation(positional[1], "The rotation target's heading"),
    ...(rateExpr ? { turnRateRad: positiveRate(rateExpr) } : {}),
  };
}

/** a point argument: a Translation2d, Point2d or Pose2d constructed in place. */
function isPointArg(expr: Expr): boolean {
  const construct = asConstruct(expr);
  return construct != null && ["Translation2d", "Point2d", "Pose2d"].includes(construct.type);
}

function aimPointOf(expr: Expr): { x: number; y: number } {
  rejectAim(expr);
  const construct = asConstruct(expr);
  // a pose aims at its position; its heading plays no part.
  if (construct != null && construct.type === "Pose2d") {
    if (construct.args.length !== 3) throw new CodeError(expr.line, "The pose to aim at needs x, y and a heading.");
    return { x: asCoordinate(construct.args[0], "The point to aim at x"), y: asCoordinate(construct.args[1], "The point to aim at y") };
  }
  return asPoint(expr, "The point to aim at");
}

/** `.aimTarget([from[, to],] point[, turnRate])`: the point's place among the arguments decides the form. */
function aimTargetOf(call: Call): RotSpec {
  const { positional, rate } = splitTurnRate(call.args, `\`.${call.name}(\``);
  for (const arg of positional) rejectAim(arg);
  const pointAt = positional.findIndex(isPointArg);
  if (pointAt < 0) {
    throw new CodeError(call.line, `\`.${call.name}(\` takes a point to aim at, like Translation2d(x, y), after an optional start and end fraction.`);
  }
  if (pointAt > 2 || positional.length - pointAt > (rate ? 1 : 2)) {
    throw new CodeError(call.line, `\`.${call.name}(\` takes [from[, to],] point[, turn rate].`);
  }
  const fractions = positional.slice(0, pointAt).map((arg, i) => fractionOf(arg, i === 0 ? "The aim's start" : "The aim's end"));
  const at = fractions[0] ?? 0;
  const until = fractions[1] ?? 1;
  if (fractions.length === 2 && !(at < until)) {
    throw new CodeError(call.line, `An aim's window must start before it ends; got ${at} to ${until}.`);
  }
  const rateExpr = rate ?? positional[pointAt + 1];
  return {
    kind: "aim", at, until, aim: aimPointOf(positional[pointAt]), line: call.line,
    ...(rateExpr ? { turnRateRad: positiveRate(rateExpr) } : {}),
    ...(pointAt === 0 ? { whole: true } : {}),
  };
}

function keepInOf(expr: Expr, method = "stayWithin"): NonNullable<Waypoint["keepIn"]> {
  const factory = asFactory(expr);
  if (factory != null && factory.type === "Zone" && factory.method === "named") {
    expectArity(factory.call, 1, "Zone.named");
    return { kind: "zone", id: expectString(factory.args[0], "The zone id") };
  }
  if (factory?.type === "Region" && factory.method === "zone") {
    expectArity(factory.call, 1, "Region.zone");
    const zone = asFactory(factory.args[0]);
    if (zone?.type !== "Zone" || zone.method !== "named") throw new CodeError(expr.line, "Region.zone takes Zone.named(id).");
    expectArity(zone.call, 1, "Zone.named");
    return { kind: "zone", id: expectString(zone.args[0], "The zone id") };
  }
  if (factory != null && factory.type === "Region" && factory.method === "rectangle") {
    expectArity(factory.call, 4, "Region.rectangle");
    const [minX, minY, maxX, maxY] = factory.args.map((arg) => expectNumber(arg, "A rectangle bound"));
    return { kind: "rect", minX, minY, maxX, maxY };
  }
  if (factory != null && factory.type === "Region" && factory.method === "circle") {
    expectArity(factory.call, 3, "Region.circle");
    const [cx, cy, radius] = factory.args.map((arg) => expectNumber(arg, "A circle value"));
    return { kind: "circle", cx, cy, r: radius };
  }
  throw new CodeError(expr.line, `.${method}(...) needs a supported Region${method === "stayWithin" ? " or Zone.named(id)" : ""}, not ${describeExpr(expr)}.`);
}

function crossingRotation(arg: Expr): number {
  const factory = asFactory(arg);
  if (factory && ((factory.type === "Degrees" && factory.method === "of")
    || (factory.type === "Rotation2d" && (factory.method === "fromDegrees" || factory.method === "from_degrees")))) {
    expectArity(factory.call, 1, `${factory.type}.${factory.method}`);
    return expectNumber(factory.args[0], "The crossing heading") * (Math.PI / 180);
  }
  return factory?.type === "Radians"
    ? asRadians(arg, "The crossing heading") : asRotation(arg, "The crossing heading");
}

/** numeric pose values may be nonfinite before a later heading replacement. */
function poseNumberLiteral(arg: Expr, lang: CodeLang): number {
  if (arg.kind === "number") return expectNumber(arg, "The pose heading");
  if (arg.kind === "name") {
    if ((lang === "java" && arg.name === "Double.NaN") || (lang === "cpp" && arg.name === "NAN")) return NaN;
    if ((lang === "java" && arg.name === "Double.POSITIVE_INFINITY") || (lang === "cpp" && arg.name === "INFINITY")) return Infinity;
    if (lang === "java" && arg.name === "Double.NEGATIVE_INFINITY") return -Infinity;
  }
  const construct = asConstruct(arg);
  if (lang === "python" && construct?.type === "float" && construct.args.length === 1 && construct.args[0].kind === "string") {
    const value = construct.args[0].value.trim().toLowerCase();
    if (/^[+-]?nan$/.test(value)) return NaN;
    if (/^[+-]?inf(?:inity)?$/.test(value)) return value.startsWith("-") ? -Infinity : Infinity;
  }
  throw new CodeError(arg.line, `The pose heading needs a numeric literal; ${describeExpr(arg)} is not supported.`);
}

/** a pose's heading: a WPILib Rotation2d, a C++ units angle, or a plain number of radians. */
function poseRotationLiteral(arg: Expr, lang: CodeLang): number {
  const construct = asConstruct(arg);
  if (construct?.type === "Rotation2d") {
    if (construct.args.length !== 1) throw new CodeError(arg.line, "Rotation2d takes one angle in radians.");
    return poseNumberLiteral(construct.args[0], lang);
  }
  const cppUnit = construct?.type.match(/^(?:wpi\.)?units\.(radian_t|degree_t)$/)?.[1];
  if (cppUnit != null) {
    if (construct!.args.length !== 1) throw new CodeError(arg.line, `${cppUnit} takes one number.`);
    const value = poseNumberLiteral(construct!.args[0], lang);
    return cppUnit === "degree_t" ? value * (Math.PI / 180) : value;
  }
  const factory = asFactory(arg);
  if (factory?.type === "Rotation2d" && ["fromRadians", "fromDegrees", "from_degrees"].includes(factory.method)) {
    expectArity(factory.call, 1, `Rotation2d.${factory.method}`);
    const value = poseNumberLiteral(factory.args[0], lang);
    return factory.method === "fromRadians" ? value : value * (Math.PI / 180);
  }
  return poseNumberLiteral(arg, lang);
}

function finitePoseHeading(heading: number, line: number): number {
  if (!Number.isFinite(heading)) throw new CodeError(line, "The crossing's resolved pose heading must be finite.");
  return heading;
}

function crossingPoseFactory(expr: Expr, lang: CodeLang, overridden: boolean): CrossingTarget {
  const chain = asFactoryChain(expr)!;
  const factory = chain.first;
  if (factory.method !== (lang === "cpp" ? "At" : "at")) throw new CodeError(expr.line, "A crossing pose factory starts with Pose.at(x, y).");
  expectArity(factory.call, 2, lang === "cpp" ? "Pose::At" : "Pose.at");
  const target: CrossingTarget = { xM: asMeters(factory.args[0], "Crossing target x"), yM: asMeters(factory.args[1], "Crossing target y") };
  let heading = 0;
  let converted = false;
  for (const modifier of chain.rest) {
    if (lang === "cpp" && modifier.name === "ToTempo" && !converted) {
      expectArity(modifier, 0, "Pose::ToTempo");
      converted = true;
      continue;
    }
    const radName = lang === "cpp" ? "Heading" : "heading";
    const degName = lang === "cpp" ? "HeadingDeg" : lang === "python" ? "heading_deg" : "headingDeg";
    if (converted || (modifier.name !== radName && modifier.name !== degName)) {
      throw new CodeError(modifier.line, `Pose.${modifier.name} is not supported in a crossing target.`);
    }
    expectArity(modifier, 1, `Pose.${modifier.name}`);
    const value = poseNumberLiteral(modifier.args[0], lang);
    heading = modifier.name === degName ? value * (Math.PI / 180) : value;
  }
  if (!overridden) target.headingRad = finitePoseHeading(heading, expr.line);
  return target;
}

function crossingTargetOf(call: Call, lang: CodeLang): CrossingTarget {
  expectArity(call, [1, 2, 3], "Terrain.target");
  const positional: Expr[] = [];
  let headingArg: Expr | undefined;
  for (const arg of call.args) {
    if (arg.kind === "keywordArg") {
      if (lang !== "python" || arg.name !== "heading_rad") throw new CodeError(arg.line, "Terrain.target accepts only the heading_rad keyword.");
      headingArg = arg.value;
    } else positional.push(arg);
  }
  const first = positional[0];
  if (!first) throw new CodeError(call.line, "Terrain.target requires a point, pose or x/y coordinates.");
  const construct = asConstruct(first);
  const poseFactory = asFactoryChain(first)?.first.type === "Pose";
  const poseArgs = construct?.type === "Pose2d" ? construct.args : undefined;
  let target: CrossingTarget;
  if (poseArgs || poseFactory || construct?.type === "Translation2d" || construct?.type === "Point2d") {
    if (positional.length > 2) throw new CodeError(call.line, "Terrain.target takes a point or pose and one optional heading override.");
    if (positional[1]) {
      if (headingArg) throw new CodeError(call.line, "Terrain.target heading override is specified twice.");
      headingArg = positional[1];
    }
    if (poseArgs) {
      if (poseArgs.length !== 3) throw new CodeError(call.line, "A crossing pose needs x, y and heading.");
      target = { xM: asCoordinate(poseArgs[0], "Crossing target x"), yM: asCoordinate(poseArgs[1], "Crossing target y") };
      const poseHeading = poseRotationLiteral(poseArgs[2], lang);
      // Tempo's own Python Pose2d, whose heading is a plain number, wraps its angle
      // during construction; sin/cos accepts NaN but raises on infinity before an
      // outer override can run.
      if (lang === "python" && asConstruct(poseArgs[2])?.type !== "Rotation2d" && asFactory(poseArgs[2])?.type !== "Rotation2d"
        && !Number.isFinite(poseHeading) && !Number.isNaN(poseHeading)) {
        throw new CodeError(poseArgs[2].line, "Python Pose2d cannot be constructed with an infinite heading.");
      }
      if (!headingArg) target.headingRad = finitePoseHeading(poseHeading, poseArgs[2].line);
    } else if (poseFactory) {
      target = crossingPoseFactory(first, lang, headingArg !== undefined);
    } else {
      const point = asPoint(first, "The crossing target");
      target = { xM: point.x, yM: point.y };
    }
  } else {
    if (positional.length < 2 || positional.length > (lang === "python" ? 2 : 3)) {
      throw new CodeError(call.line, lang === "python"
        ? "Terrain.target takes x, y and an optional heading_rad keyword."
        : "Terrain.target takes x, y and an optional heading.");
    }
    target = { xM: asMeters(first, "Crossing target x"), yM: asMeters(positional[1], "Crossing target y") };
    headingArg = positional[2] ?? headingArg;
  }
  if (headingArg) target.headingRad = crossingRotation(headingArg);
  return target;
}

function crossingOf(call: Call, lang: CodeLang): NonNullable<Waypoint["crossings"]>[number] {
  if (call.args.length === 2) {
    const method = lang === "java" ? "crossingDepth" : "crossing_depth";
    throw new CodeError(call.line, `.cross(...) takes one Terrain value. For automatic crossings, replace Detour with .${method}(depth) on Terrain.named(...), using half the Detour amount in meters. For an exact target, remove the second argument.`);
  }
  expectArity(call, 1, `.${call.name}`);
  const chain = asFactoryChain(call.args[0]);
  const terrain = chain?.first;
  if (terrain == null || terrain.type !== "Terrain" || terrain.method !== "named") {
    throw new CodeError(call.line, `.cross(...) starts with Terrain.named("id"), not ${describeExpr(call.args[0])}.`);
  }
  expectArity(terrain.call, 1, "Terrain.named");
  const terrainId = expectString(terrain.args[0], "The terrain id");
  const result: NonNullable<Waypoint["crossings"]>[number] = { terrainId, allowanceM: 0 };
  for (const modifier of chain!.rest) {
    const method = canonicalMethod(modifier.name);
    if (method === "target") {
      result.target = crossingTargetOf(modifier, lang);
    } else if (method === "crossingDepth") {
      expectArity(modifier, 1, `Terrain.${modifier.name}`);
      const depth = lang === "java" ? asMeters(modifier.args[0], "Crossing depth") : expectNumber(modifier.args[0], "Crossing depth");
      if (depth < 0 || !Number.isFinite(depth * 2)) {
        throw new CodeError(modifier.line, "Crossing depth must be nonnegative and its doubled native value must remain finite.");
      }
      result.allowanceM = depth * 2;
    } else {
      throw new CodeError(modifier.line, `Terrain.${modifier.name} is not supported; use .target(...) or .${lang === "java" ? "crossingDepth" : "crossing_depth"}(...).`);
    }
    if (result.target && result.allowanceM > 0) {
      throw new CodeError(modifier.line, "A positive crossing depth cannot be combined with an exact target.");
    }
  }
  return result;
}

function junctionOf(expr: Expr): NonNullable<Waypoint["junction"]> {
  const factory = asFactory(expr);
  if (factory != null && factory.type === "Arrival" && factory.args.length > 0) {
    if (factory.method === "pause") {
      expectArity(factory.call, 1, "Arrival.pause");
      return { type: "wait", seconds: asSeconds(factory.args[0], "The pause") };
    }
    if (factory.method === "through") {
      expectArity(factory.call, 1, "Arrival.through");
      // passing at 0% is a stop, as Tempo reads it; the editor shows it as one.
      const fraction = expectNumber(factory.args[0], "The carry-through fraction");
      return fraction === 0 ? { type: "stop" } : { type: "smooth", fraction };
    }
  }
  const member = asEnumMember(expr, "Arrival", "The arrival");
  if (member === "STOP") return { type: "stop" };
  if (member === "THROUGH") return { type: "smooth", fraction: 1 };
  throw new CodeError(expr.line, `Arrival.${member} isn't an arrival. Use Arrival.STOP, Arrival.THROUGH, Arrival.through(fraction) or Arrival.pause(seconds).`);
}

/** the alias a command reference in path code names: a zero-argument call is the command
 *  whose code name is that call, a command's code name or C++ handle is the command it
 *  belongs to, and any other plain identifier is the alias itself. */
function commandAliasOf(expr: Expr, lang: CodeLang, calls: CommandCallMap, what: string): string {
  if (expr.kind === "chain" && expr.receiver == null && expr.head == null
    && expr.calls.length === 1 && expr.calls[0].args.length === 0) {
    const call = `${expr.calls[0].name}()`;
    for (const [alias, refs] of calls) if (refs[lang] === call) return alias;
    throw new CodeError(expr.line, `\`${call}\` isn't a command in Commands. Import the method from code, or set a command's code name to ${call}.`);
  }
  const name = expectIdentifier(expr, what);
  for (const [alias, refs] of calls) if (refs[lang] === name) return alias;
  return name;
}

/**
 * The refusal of `.run(from, to, command, second)`. The bindings' four-argument
 * run takes two plain actions, so a window written with two commands does not
 * compile. The message names the call that runs the second at the window's end.
 */
export function windowTakesOneCommand(call: Call): CodeError {
  const [, to, , second] = call.args;
  const written = second.kind === "name" ? second.name
    : second.kind === "chain" && second.receiver == null && second.head == null && second.calls.length === 1
      && second.calls[0].args.length === 0 ? `${second.calls[0].name}()` : "command";
  const at = to.kind === "number" && Number.isFinite(to.value) ? r(to.value) : "to";
  return new CodeError(call.line, "A run window takes one command: `.run(from, to, command)`. "
    + `Run another as the window ends with its own call, \`.run(${at}, ${written})\`.`);
}

function runEvent(call: Call, lang: CodeLang, calls: CommandCallMap): EventMarker {
  if (call.args.length === 4) throw windowTakesOneCommand(call);
  expectArity(call, [2, 3], ".run");
  const fraction = (expr: Expr) => {
    const value = expectNumber(expr, "The path fraction");
    if (value < 0 || value > 1) throw new CodeError(expr.line, "A run fraction must be in [0, 1].");
    return value;
  };
  if (call.args.length === 3) {
    const from = fraction(call.args[0]), to = fraction(call.args[1]);
    if (to < from) throw new CodeError(call.line, "A run window must satisfy 0 <= from <= to <= 1.");
    return { id: "", name: commandAliasOf(call.args[2], lang, calls, "The command"), phase: "during",
      ...(from === 0 ? {} : { from }), ...(to === 1 ? {} : { to }) };
  }
  const event: EventMarker = { id: "", name: commandAliasOf(call.args[1], lang, calls, "The command"), phase: "at" };
  if (call.args[0].kind === "number") return { ...event, fraction: fraction(call.args[0]) };
  const condition = asFactory(call.args[0]);
  if (!condition || condition.type !== "Condition") throw new CodeError(call.line, ".run takes a path fraction or Condition first.");
  expectArity(condition.call, 1, "Condition");
  if (condition.method === "progress") return { ...event, fraction: fraction(condition.args[0]) };
  if (condition.method === "remaining" || condition.method === "matchTime") {
    return { ...event, condition: { kind: condition.method, value: condition.method === "remaining"
      ? asMeters(condition.args[0], "The remaining distance") : asSeconds(condition.args[0], "The match time") } };
  }
  if (["passed", "entered", "exited", "inside"].includes(condition.method)) {
    return { ...event, condition: { kind: condition.method as "passed" | "entered" | "exited" | "inside",
      name: expectString(condition.args[0], "The field element") } };
  }
  if (condition.method === "when") return { ...event, condition: { kind: "when", name: endWhenOf(condition.args[0], lang).ref } };
  throw new CodeError(call.line, "Condition.always cannot trigger a command; use .run(0, command).");
}

function eventOf(call: Call, phase: EventMarker["phase"], lang: CodeLang, calls: CommandCallMap): EventMarker {
  expectArity(call, 1, `.${call.name}`);
  return { id: "", name: commandAliasOf(call.args[0], lang, calls, "The command"), phase };
}

function applyOption(leg: LegSpec, call: Call, lang: CodeLang, calls: CommandCallMap): void {
  const name = canonicalMethod(call.name);
  const one = () => { expectArity(call, 1, `.${call.name}`); return call.args[0]; };
  switch (name) {
    case "noNarrowTurns":
      throw new CodeError(call.line, lang === "java"
        ? `.${call.name}() was removed. Hold heading over a stretch with .rotationLock(position) and let the robot turn again with .rotationKey(position).`
        : `.${call.name}() was removed. Hold heading over a stretch with .rotation_lock(position) and let the robot turn again with .rotation_key(position).`);
    case "rotationLock":
    case "rotationKey": {
      const at = expectNumber(one(), name === "rotationLock" ? "The Rotation Lock position" : "The Rotation Key position");
      if (!(at >= 0 && at <= 1)) {
        throw new CodeError(call.line, `A Rotation ${name === "rotationLock" ? "Lock" : "Key"} position is a fraction of the way to the waypoint, from 0 to 1; got ${at}.`);
      }
      leg.locks.push({ kind: name === "rotationLock" ? "lock" : "key", at });
      return;
    }
    case "control": {
      const factory = asFactory(one());
      if (factory == null || factory.type !== "Control" || factory.args.length !== 0) {
        throw new CodeError(call.line, `.control(...) takes a Control law like Control.standard(), not ${describeExpr(call.args[0])}.`);
      }
      if (FOLLOW_OF_LAW[factory.method] == null) {
        throw new CodeError(call.line, `Control.${factory.call.name}() is not supported. The path editor uses Control.standard().`);
      }
      leg.law = factory.method;
      return;
    }
    case "curve": {
      const style = asEnumMember(one(), "CurveStyle", "The curve style");
      if (style !== "STRAIGHT" && style !== "SMOOTH") throw new CodeError(call.line, `CurveStyle.${style} isn't a curve style. Use STRAIGHT or SMOOTH.`);
      leg.straight = style === "STRAIGHT";
      return;
    }
    case "extension": leg.extension = extensionOf(one()); return;
    case "rotationTarget": leg.rotTargets.push(rotationTargetOf(call)); return;
    case "aimTarget": leg.rotTargets.push(aimTargetOf(call)); return;
    case "facing": case "holdHeading":
      throw rotationReplaced(call.line, `\`.${call.name}(...)\``);
    case "stayWithin": {
      const region = keepInOf(one());
      // Composer adds each region to the leg's keep-in list; a waypoint here holds one.
      if (leg.keepIn) throw new CodeError(call.line,
        `The path editor keeps one \`.${call.name}\` region per waypoint, and this waypoint already has one. Keep one of them, or keep this Composer in the robot project.`, true);
      leg.keepIn = region;
      return;
    }
    case "runBefore": leg.events.push(eventOf(call, "before", lang, calls)); return;
    case "run": leg.events.push(runEvent(call, lang, calls)); return;
    case "runAfter": leg.events.push(eventOf(call, "after", lang, calls)); return;
    case "runAt": case "runDuring": case "required": throw retiredRunCall(call.line, call.name);
    case "giveUpAfter": leg.deadline = asSeconds(one(), "The deadline"); return;
    case "runOnFailure": leg.failCommand = commandAliasOf(one(), lang, calls, "The recovery command"); return;
    case "endWhen": leg.endWhen = endWhenOf(one(), lang); return;
    case "arriveWith": {
      expectArity(call, [1, 2], `.${call.name}`);
      if (leg.arriveWith) throw new CodeError(call.line, "A waypoint takes one arriveWith command; this one already has one.");
      const command = commandAliasOf(call.args[call.args.length - 1], lang, calls, "The arrive-with command");
      if (call.args.length === 1) { leg.arriveWith = { command }; return; }
      const fraction = expectNumber(call.args[0], "The arrive-with fraction");
      if (fraction < 0 || fraction > 1) throw new CodeError(call.line, `The arrive-with fraction must be between 0 and 1; got ${fraction}.`);
      leg.arriveWith = { command, fraction };
      return;
    }
    case "arriveWithin": {
      expectArity(call, 2, `.${call.name}`);
      leg.tolerance = {
        transM: asMeters(call.args[0], "The position tolerance"),
        rotRad: asRadians(call.args[1], "The heading tolerance"),
      };
      return;
    }
    case "cross": leg.crossings.push(crossingOf(call, lang)); return;
    case "arrival": leg.junction = junctionOf(one()); return;
    default:
      throw unsupportedCall(call.line, call.name, LEG_CALLS[lang]);
  }
}

/** the code name an end-when condition passes: a plain name, or in Java the method a
 *  zero-argument lambda calls, `() -> hasPiece()`, which is how a sensor method is passed. */
function endWhenOf(expr: Expr, lang: CodeLang): { ref: string; line: number } {
  if (lang === "java" && expr.kind === "lambda" && !expr.param && !Array.isArray(expr.body)) {
    const body = expr.body;
    if (body.kind === "chain" && body.receiver == null && body.head == null
      && body.calls.length === 1 && body.calls[0].args.length === 0) {
      return { ref: `${body.calls[0].name}()`, line: expr.line };
    }
  }
  return { ref: expectIdentifier(expr, "The end-when predicate"), line: expr.line };
}

/** what a leg ends early on, from the code name `.endWhen(...)` passes. The current
 *  waypoint's own choice wins while it still reads the same, so reading back unchanged
 *  code keeps a typed code name typed; otherwise a sensor with that code name; otherwise
 *  the name itself, typed, which End when marks as not in Sensors. */
function resolveEndWhen(
  end: { ref: string; line: number } | undefined, cur: Waypoint | undefined, lang: CodeLang, sensors: SensorLookup,
): { untilSensor?: string; until?: string } {
  if (!end) return {};
  const current = cur?.untilSensor?.trim() ? sensors.get(cur.untilSensor.trim()) : undefined;
  if (current && current.codeRefs[lang] === end.ref) return { untilSensor: current.id };
  const typed = cur?.until?.trim();
  if (!cur?.untilSensor?.trim() && typed && typedConditionName(typed, lang) === end.ref) return { until: typed };
  const sensor = sensorWithCodeName(sensors, end.ref, lang);
  return sensor ? { untilSensor: sensor.id } : { until: end.ref };
}

/** `Bias.toward(direction, reach)` / `tempo::Bias::Toward(30_deg, 0.8_m)`, or null for any other argument. */
export function biasOf(expr: Expr): Bias | null {
  const factory = asFactory(expr);
  if (factory == null || factory.type !== "Bias" || !["toward", "Toward"].includes(factory.method)) return null;
  expectArity(factory.call, 2, "Bias.toward");
  const dirRad = asRotation(factory.args[0], "The bias direction");
  const reachM = asMeters(factory.args[1], "The bias reach");
  if (!Number.isFinite(dirRad)) throw new CodeError(factory.call.line, BIAS_ERRORS.direction);
  if (!Number.isFinite(reachM) || reachM <= 0) throw new CodeError(factory.call.line, BIAS_ERRORS.reach);
  return { dirRad, reachM };
}

/**
 * `.startAt(pose[, bias])` or `.startAt(x, y, heading, bias)`: the start pose
 * and its bias, always the last argument.
 */
function startOf(startAt: Call): { pose: { x: number; y: number; heading: number }; bias: Bias | null } {
  expectArity(startAt, [1, 2, 4], ".startAt");
  const bias = startAt.args.length === 1 ? null : biasOf(startAt.args[startAt.args.length - 1]);
  if (startAt.args.length > 1 && !bias) {
    throw new CodeError(startAt.line, "`.startAt` takes a start pose and an optional Bias.toward(direction, reach), with the bias last.");
  }
  if (startAt.args.length === 4) {
    rejectAim(startAt.args[2]);
    return { pose: { x: expectNumber(startAt.args[0], "The start x coordinate"), y: expectNumber(startAt.args[1], "The start y coordinate"),
      heading: asRotation(startAt.args[2], "The start heading") }, bias };
  }
  return { pose: asPose(startAt.args[0], "The start pose"), bias };
}

function legOf(to: Call): LegSpec {
  expectArity(to, [2, 3, 4], ".to");
  const bias = to.args.length > 2 ? biasOf(to.args[to.args.length - 1]) : null;
  const plain = to.args.length - (bias ? 1 : 0);
  if (plain > 3) throw new CodeError(to.line, "`.to` takes x, y, an optional heading and an optional Bias.toward(direction, reach), with the bias last.");
  if (plain === 3) rejectAim(to.args[2]);
  const heading: Waypoint["heading"] = plain === 3 ? { fixedRad: asRotation(to.args[2], "The heading") } : "any";
  return {
    first: to, to, last: to,
    x: expectNumber(to.args[0], "The x coordinate"), y: expectNumber(to.args[1], "The y coordinate"), heading,
    ...(bias ? { bias } : {}),
    rotTargets: [], locks: [], events: [], crossings: [],
  };
}

interface Parsed {
  statement: Statement;
  start: { x: number; y: number; heading: number };
  /** the start pose's `Bias.toward(...)`, the direction the first leg leaves it. */
  startBias?: Bias;
  resetOdometry: boolean;
  origin: "blue" | "red" | "neutral";
  limits: Limits;
  legs: LegSpec[];
  lead: Call[];
  /** the route's name from `Composer.named(...)`, when the chain names it. */
  name?: string;
  avoidZones: AvoidZoneSpec[];
  zoneRules: Map<string, boolean>;
}

function readAvoidance(result: Parsed, call: Call): boolean {
  const name = canonicalMethod(call.name);
  if (!["avoid", "allow", "ignore"].includes(name)) return false;
  expectArity(call, 1, `.${call.name}`);
  const factory = asFactory(call.args[0]);
  if (name === "avoid") {
    if (factory?.type === "Region" && factory.method === "square") {
      expectArity(factory.call, 3, "Region.square");
      const [cx, cy, side] = factory.args.map((arg) => expectNumber(arg, "A square dimension"));
      result.avoidZones.push({ kind: "square", cx, cy, side });
    } else {
      const region = keepInOf(call.args[0], "avoid");
      if (region.kind === "near" || factory?.type !== "Region") throw new CodeError(call.line, ".avoid(...) takes a Region, including Region.zone(Zone.named(id)).");
      result.avoidZones.push(region);
    }
  } else {
    if (factory?.type !== "Zone" || factory.method !== "named") throw new CodeError(call.line, `.${call.name}(...) takes Zone.named(id).`);
    expectArity(factory.call, 1, "Zone.named");
    result.zoneRules.set(expectString(factory.args[0], "The avoid zone id"), name === "allow");
  }
  return true;
}

/** a route that starts wherever the robot is has no start for a path to begin at. */
export const STARTLESS_ROUTE = "This route starts wherever the robot is (Tempo.to(...)), so it has no start for a path to begin at. Keep it in your robot code, outside Tempo's paths.";

function readChain(text: string, lang: CodeLang, current: PathProject, commandCalls: CommandCallMap): Parsed {
  const parsed = parseChain(text, lang);
  if (!parsed.ok) throw new CodeError(parsed.line, parsed.message, parsed.unsupported);
  const { statements } = parsed.ast;
  if (statements.length === 0) throw new CodeError(0, "Expected a Composer chain here, starting with Composer.startAt(...).");
  if (statements.length > 1) throw new CodeError(statements[1].line, "Only one Composer chain belongs here. Put extra statements in the robot project instead.");
  const statement = statements[0];
  const expr = statement.kind === "declaration" ? statement.value : statement.expr;
  const namedFactory = lang === "cpp" ? 'tempo::Composer::named("Taxi")' : 'Composer.named("Taxi")';
  const namedStart = `${namedFactory}.${lang === "java" ? "startAt" : "start_at"}(START)`;
  if (expr.kind === "chain" && expr.receiver != null
    && ["Tempo", "com.tempo.Tempo"].includes(canonicalType(expr.receiver))
    && canonicalMethod(expr.calls[0].name) === "to") {
    throw new CodeError(expr.line, STARTLESS_ROUTE);
  }
  if (expr.kind !== "chain" || expr.receiver == null || canonicalType(expr.receiver) !== "Composer") {
    throw new CodeError(expr.line, `Expected Composer.startAt(pose) or ${namedStart}, not ${describeExpr(expr)}.`);
  }
  const calls = [...expr.calls];
  let routeName: string | undefined;
  const lead: Call[] = [];
  if (canonicalMethod(calls[0]?.name ?? "") === "named") {
    const named = calls.shift()!;
    expectArity(named, 1, "Composer.named");
    routeName = expectString(named.args[0], "The route name");
    if (!routeName.trim()) throw new CodeError(named.line, "The route name can't be empty. Name the route, or start with Composer.startAt(...).");
    lead.push(named);
  }
  const startAt = calls.shift();
  if (routeName !== undefined && canonicalMethod(startAt?.name ?? "") === "to") {
    throw new CodeError(expr.line, STARTLESS_ROUTE);
  }
  if (!startAt || canonicalMethod(startAt.name) !== "startAt") {
    throw new CodeError(expr.line, `Expected a start pose: Composer.startAt(pose) or ${namedStart}.`);
  }
  const { pose, bias: startBias } = startOf(startAt);
  const result: Parsed = {
    statement, start: pose, ...(startBias ? { startBias } : {}), name: routeName, resetOdometry: true, origin: "blue",
    limits: { maxV: NaN, maxA: NaN, maxC: NaN, endVel: 0 }, legs: [], lead: [...lead, startAt],
    avoidZones: [], zoneRules: new Map(),
  };
  let pending: Seg | undefined;
  let firstPending: Call | undefined;
  const routeDefaults = firstLegUsesPathDefaults(current);
  for (const call of calls) {
    const name = canonicalMethod(call.name);
    if (name === "limits" || name === "speed") {
      const seg = name === "limits" ? limitsOf(call) : speedOf(call);
      if (routeDefaults && result.legs.length === 0 && pending === undefined && Number.isNaN(result.limits.maxV) && !("preset" in seg) && name === "limits") {
        result.limits = seg;
        result.lead.push(call);
      } else {
        pending = seg;
        firstPending ??= call;
      }
      continue;
    }
    if (name === "toClosest") throw closestSpotRemoved(call.line, `.${call.name}`, "End the drive at one spot with `.to(...)` instead.");
    if (name === "to") {
      result.legs.push({ ...legOf(call), first: firstPending ?? call, seg: pending });
      pending = undefined;
      firstPending = undefined;
      continue;
    }
    const leg = result.legs[result.legs.length - 1];
    if (leg) {
      if (!readAvoidance(result, call)) applyOption(leg, call, lang, commandCalls);
      leg.last = call;
      continue;
    }
    if (readAvoidance(result, call)) { result.lead.push(call); continue; }
    if (name === "resetOdometry") { expectArity(call, 1, `.${call.name}`); result.resetOdometry = expectBool(call.args[0], "resetOdometry"); }
    else if (name === "originAlliance") { expectArity(call, 1, `.${call.name}`); result.origin = asAlliance(call.args[0]); }
    else if (CANONICAL_LEG_CALLS[lang].includes(name)) {
      throw new CodeError(call.line, `\`.${call.name}(\` configures the drive to a waypoint, so it belongs after a .to(...) line.`);
    } else throw unsupportedCall(call.line, call.name, LEAD_CALLS[lang]);
    result.lead.push(call);
  }
  if (firstPending) throw new CodeError(firstPending.line,
    "Speed and limits apply to the next .to(...) and persist. Move this call before its destination, or add a following .to(...).");
  return result;
}

/** the segment limits the current document emits for leg `i`, zones folded in. */
function currentSegment(legLimits: ReturnType<typeof pathLegLimits>, index: number): Seg {
  const { preset, ...limits } = legLimits[index];
  return composerPreset(preset, limits) ? { preset: preset! } : limits;
}

/**
 * the leg's markers from its `.rotationTarget` and `.aimTarget` calls, matched
 * by position to the current document's markers on the leg, which keep their
 * ids, their unrounded values and, while their point is unchanged, the saved
 * pose they aim at.
 */
function mergeRotTargets(segment: number, specs: RotSpec[], current: RotTarget[]): RotTarget[] {
  return specs.map((spec, index): RotTarget => {
    const cur = current[index];
    const id = cur?.id ?? uid("rt");
    const at = keepNumber(cur?.at, spec.at, r);
    // a stored zero or null cap writes no rate, so it reads back as stored.
    const rate = spec.turnRateRad == null
      ? cur?.turnRateRadPerSec != null && !(cur.turnRateRadPerSec > 0) ? { turnRateRadPerSec: cur.turnRateRadPerSec } : {}
      : { turnRateRadPerSec: cur && sameQuantity({ value: turnRateRadians(cur) ?? NaN, unit: "rad/s" }, { value: spec.turnRateRad, unit: "rad/s" })
        ? cur.turnRateRadPerSec : roundCommittedValue(spec.turnRateRad, "rad/s", SI_UNITS) };
    if (spec.kind === "angle") {
      const same = cur?.kind === "angle" ? cur : undefined;
      const rad = same && sameQuantity({ value: rotationRadians(same), unit: "rad" }, { value: spec.rad, unit: "rad" })
        ? same.rad : roundCommittedValue(spec.rad, "rad", SI_UNITS);
      return { id, kind: "angle", segment, at, rad, ...rate };
    }
    const same = cur?.kind === "aim" ? cur : undefined;
    const samePoint = same != null && r(same.aimX) === r(spec.aim.x) && r(same.aimY) === r(spec.aim.y);
    return {
      id, kind: "aim", segment, at, until: keepNumber(same?.until, spec.until, r),
      aimX: samePoint ? same.aimX : spec.aim.x, aimY: samePoint ? same.aimY : spec.aim.y,
      ...(same?.poseId != null ? { poseId: samePoint ? same.poseId : null } : {}),
      ...rate,
    };
  });
}

/** a leg's Lock and Key markers from code, keeping each current marker's id
 *  and unrounded position where the code still writes that marker. */
function mergeLockMarkers(segment: number, specs: LegSpec["locks"], current: LockMarker[]): RotTarget[] {
  return specs.map((spec, index) => {
    const cur = current[index];
    const same = cur != null && cur.kind === spec.kind ? cur : undefined;
    return { id: same?.id ?? uid(spec.kind), segment, at: keepNumber(same?.at, spec.at, r), kind: spec.kind };
  });
}

/**
 * `.aimTarget(point)` aims over the whole leg, as a waypoint's Face point
 * heading does, so both write it. It is an aim marker from 0 to 1 unless the
 * current document's waypoint has a Face point heading: then one call with no
 * turn rate stays that heading, the one at the same point, else the last
 * that no whole-leg aim marker of the leg matches, so editing the point in
 * code moves the heading.
 */
function resolveWholeLegAim(leg: LegSpec, heading: Waypoint["heading"] | undefined, current: readonly RotTarget[]): void {
  if (typeof heading !== "object" || !("facePoint" in heading)) return;
  const same = (spec: { aim: { x: number; y: number } }, x: number, y: number) => r(spec.aim.x) === r(x) && r(spec.aim.y) === r(y);
  const candidates = leg.rotTargets.filter((spec): spec is Extract<RotSpec, { kind: "aim" }> =>
    spec.kind === "aim" && !!spec.whole && spec.turnRateRad == null);
  const markers = current.filter((target) => target.kind === "aim" && target.at === 0 && target.until >= 1);
  const unmatched = candidates.filter((spec) => {
    const index = markers.findIndex((target) => target.kind === "aim" && same(spec, target.aimX, target.aimY));
    if (index < 0) return true;
    markers.splice(index, 1);
    return false;
  });
  const facing = candidates.filter((spec) => same(spec, heading.facePoint.x, heading.facePoint.y)).at(-1) ?? unmatched.at(-1);
  if (!facing) return;
  leg.rotTargets = leg.rotTargets.filter((spec) => spec !== facing);
  leg.heading = { facePoint: facing.aim };
}

/** the name a condition checks as `lang` writes it. A typed condition is stored in one spelling, a
 *  Java method's with its (), which Python and C++ write without them. */
function conditionName(condition: NonNullable<EventMarker["condition"]>, lang: CodeLang): string {
  return condition.kind === "when" ? typedConditionName(condition.name ?? "", lang) : condition.name ?? "";
}

/** an event as its call spells it in `lang`, so two events with equal keys write the same code there. */
function eventKey(event: EventMarker, lang: CodeLang): string {
  if (event.phase === "during") return `during:${event.name}:${r(event.from ?? 0)}:${r(event.to ?? 1)}`;
  if (event.phase !== "at") return `${event.phase}:${event.name}`;
  const condition = event.condition;
  if (!condition) return `at:${event.name}:${r(event.fraction ?? 0.5)}`;
  return `at:${event.name}:${condition.kind}:${condition.kind === "remaining" || condition.kind === "matchTime" ? r(condition.value ?? 0) : conditionName(condition, lang)}`;
}

/**
 * the leg's events from its run calls, matched by position to the current
 * document's. An event the code spells as stored stays as stored; any other
 * takes every field from the code and keeps the id. A stored command to run
 * as a window stops is in no call, so it stays with its window's command, and
 * a condition the code still names keeps its stored spelling.
 */
function mergeEvents(specs: EventMarker[], current: EventMarker[] | undefined, lang: CodeLang): EventMarker[] | undefined {
  if (specs.length === 0 && (current == null || current.length === 0)) return current;
  return specs.map((spec, index) => {
    const cur = current?.[index];
    if (cur != null && eventKey(cur, lang) === eventKey(spec, lang)) return cur;
    const onEnd = cur?.phase === "during" && spec.phase === "during" && cur.name === spec.name ? cur.onEnd : undefined;
    const condition = cur?.condition && spec.condition && cur.condition.kind === spec.condition.kind
      && conditionName(cur.condition, lang) === conditionName(spec.condition, lang) && cur.condition.value === spec.condition.value
      ? cur.condition : spec.condition;
    return compact({ ...spec, id: cur?.id ?? uid("ev"), onEnd, condition });
  });
}

function mergeCrossings(
  specs: NonNullable<Waypoint["crossings"]>,
  current: Waypoint["crossings"],
): Waypoint["crossings"] {
  const spoken = (current ?? []).filter((crossing) => crossing.terrainId.trim());
  if (specs.length === 0 && spoken.length === 0) return current;
  return specs.map((spec, index) => {
    const cur = spoken[index];
    const samePosition = cur?.target != null && spec.target != null
      && r(cur.target.xM) === r(spec.target.xM) && r(cur.target.yM) === r(spec.target.yM);
    const sameHeading = cur?.target?.headingRad === undefined ? spec.target?.headingRad === undefined
      : spec.target?.headingRad !== undefined && r(cur.target.headingRad) === r(spec.target.headingRad);
    const sameTarget = (cur?.target == null && spec.target == null) || (samePosition && sameHeading);
    if (cur != null && cur.terrainId.trim() === spec.terrainId && cur.allowanceM === spec.allowanceM && sameTarget) return cur;
    return { ...spec, ...(samePosition ? { target: { ...spec.target!,
      xM: cur!.target!.xM, yM: cur!.target!.yM, ...(cur!.target!.poseId !== undefined ? { poseId: cur!.target!.poseId } : {}),
      ...(sameHeading && cur!.target!.headingRad !== undefined ? { headingRad: cur!.target!.headingRad } : {}),
      ...(cur!.target!.usePoseHeading !== undefined && spec.target!.headingRad !== undefined
        ? { usePoseHeading: sameHeading ? cur!.target!.usePoseHeading : false } : {}),
    } } : {}) };
  });
}

/**
 * the id each waypoint the code writes keeps: the id of the current waypoint
 * at the same pose, so a `.to(...)` added, deleted or moved in the code leaves
 * every other waypoint its id, and the auto commands stored on a leg by its end
 * waypoint stay on it; else the id of the current waypoint at the same place,
 * for a waypoint whose coordinates were edited; else a new one. Waypoints
 * without ids stay without.
 */
function waypointIds(poses: readonly { x: number; y: number }[], current: readonly Waypoint[]): (string | undefined)[] {
  const mint = current.some((waypoint) => waypoint.id != null);
  const ids: (string | undefined)[] = poses.map(() => undefined);
  const claimed = new Set<number>();
  const samePose = (waypoint: Waypoint | undefined, pose: { x: number; y: number }) =>
    waypoint?.id != null && r(waypoint.x) === r(pose.x) && r(waypoint.y) === r(pose.y);
  const claim = (index: number, at: number) => { ids[index] = current[at].id; claimed.add(at); };
  poses.forEach((pose, index) => { if (samePose(current[index], pose)) claim(index, index); });
  poses.forEach((pose, index) => {
    if (ids[index] != null) return;
    const at = current.findIndex((waypoint, other) => !claimed.has(other) && samePose(waypoint, pose));
    if (at >= 0) claim(index, at);
  });
  poses.forEach((_pose, index) => {
    if (ids[index] == null && current[index]?.id != null && !claimed.has(index)) claim(index, index);
  });
  return mint ? ids.map((id) => id ?? uid("wp")) : ids;
}

function mergeWaypoint(
  leg: LegSpec,
  running: Running,
  index: number,
  ctx: PathParseContext,
  next: PathProject,
  preceding: Waypoint[],
  id: string | undefined,
  finalLeg: boolean,
  legLimits: () => ReturnType<typeof pathLegLimits>,
  lang: CodeLang,
): Waypoint {
  const cur: Waypoint | undefined = ctx.current.waypoints[index];
  let w: Waypoint = cur ? { ...cur } : { x: leg.x, y: leg.y, heading: leg.heading };
  if (id != null) w.id = id; else delete w.id;
  w.x = keepNumber(cur?.x, leg.x, r);
  w.y = keepNumber(cur?.y, leg.y, r);

  // Heading. A differential drivetrain's code leaves out a heading it cannot
  // keep (tankHeadings.ts), so a stored one it would leave out stays.
  if (leg.heading === "any" && cur && codeDrivetrain(ctx.drivetrain) === "differential" && tankDropsHeading(ctx.current.waypoints, index)) w.heading = cur.heading;
  else if (leg.heading === "any") w.heading = "any";
  else if ("fixedRad" in leg.heading) {
    const rad = leg.heading.fixedRad;
    w.heading = cur && typeof cur.heading === "object" && "fixedRad" in cur.heading && r(cur.heading.fixedRad) === r(rad) ? cur.heading : { fixedRad: rad };
  } else {
    const fp = leg.heading.facePoint;
    const curFp = cur && typeof cur.heading === "object" && "facePoint" in cur.heading ? cur.heading.facePoint : undefined;
    w.heading = curFp && r(curFp.x) === r(fp.x) && r(curFp.y) === r(fp.y) ? cur!.heading : { facePoint: fp };
  }

  // bias: a stored one that spells the same in code keeps its unrounded values.
  if (!leg.bias) w = without(w, "bias");
  else if (!cur?.bias || r(cur.bias.dirRad) !== r(leg.bias.dirRad) || r(cur.bias.reachM) !== r(leg.bias.reachM)) w.bias = leg.bias;

  // control law (sticky).
  const law = leg.law ?? running.law;
  running.law = law;
  if (LAW_OF_FOLLOW[cur?.follow ?? "trajectory"] !== law) {
    w.follow = FOLLOW_OF_LAW[law];
    w.followArg = undefined;
  }

  // speed level / limits (sticky).
  const seg = leg.seg ?? running.seg;
  running.seg = seg;
  const curSeg = cur && index < ctx.current.waypoints.length ? currentSegment(legLimits(), index) : null;
  if (curSeg == null || !sameSegment(curSeg, seg)) {
    if (leg.seg === undefined) {
      w = without(w, "preset", "maxVel", "maxAccel", "maxCentripetal", "maxAngVel", "maxAngAccel");
      w.inheritLimits = true;
    } else if ("preset" in seg) {
      if (w.inheritLimits) w.inheritLimits = false;
      w.preset = seg.preset as Waypoint["preset"];
      w = without(w, "maxVel", "maxAccel", "maxCentripetal", "maxAngVel", "maxAngAccel");
    } else {
      if (w.inheritLimits) w.inheritLimits = false;
      w = without(w, "preset");
      const defaults = resolvedPathLimits(next);
      if (r(seg.maxV) === r(defaults.maxV)) w = without(w, "maxVel"); else w.maxVel = keepNumber(cur?.maxVel, seg.maxV, r);
      if (r(seg.maxA) === r(defaults.maxA)) w = without(w, "maxAccel"); else w.maxAccel = keepNumber(cur?.maxAccel, seg.maxA, r);
      if (r(seg.maxC) === r(defaults.maxC)) w = without(w, "maxCentripetal"); else w.maxCentripetal = keepNumber(cur?.maxCentripetal, seg.maxC, r);
      if (r(seg.maxOmega ?? 0) === r(defaults.maxOmega ?? 0)) w = without(w, "maxAngVel"); else w.maxAngVel = keepNumber(cur?.maxAngVel, seg.maxOmega ?? 0, r);
      if (r(seg.maxAlpha ?? 0) === r(defaults.maxAlpha ?? 0)) w = without(w, "maxAngAccel"); else w.maxAngAccel = keepNumber(cur?.maxAngAccel, seg.maxAlpha ?? 0, r);
    }
    const endVel = "preset" in seg ? 0 : seg.endVel;
    if (endVel === (finalLeg ? next.endVel ?? 0 : 0)) w = without(w, "endVel");
    else w.endVel = keepNumber(cur?.endVel, endVel, r);
  }
  {
    const inherited = pathLegLimits({ ...next, waypoints: [...preceding, w, ...ctx.current.waypoints.slice(index + 1)] })[index];
    if (!sameSegment(currentSegment([inherited], 0), seg)) {
      w.inheritLimits = false;
      if ("preset" in seg) {
        w = without(w, "maxVel", "maxAccel", "maxCentripetal", "maxAngVel", "maxAngAccel");
        w.preset = seg.preset as Waypoint["preset"];
      } else {
        w = without(w, "preset");
        w.maxVel = seg.maxV; w.maxAccel = seg.maxA; w.maxCentripetal = seg.maxC;
        if (seg.maxOmega != null || (next.maxOmega ?? 0) > 0) w.maxAngVel = seg.maxOmega ?? 0;
        else w = without(w, "maxAngVel");
        if (seg.maxAlpha != null || (next.maxAlpha ?? 0) > 0) w.maxAngAccel = seg.maxAlpha ?? 0;
        else w = without(w, "maxAngAccel");
      }
    }
  }

  // curve (sticky).
  const straight = leg.straight ?? running.straight;
  running.straight = straight;
  if ((cur?.curve === "straight") !== straight) w.curve = straight ? "straight" : "smooth";

  // the source extension persists until its next explicit call.
  const extension = leg.extension === undefined ? running.extension : leg.extension;
  running.extension = extension;

  // keep-in.
  if (keepInKey(cur?.keepIn) !== keepInKey(leg.keepIn)) {
    if (leg.keepIn == null) w = without(w, "keepIn");
    else w.keepIn = leg.keepIn;
  }

  // event markers.
  const events = mergeEvents(leg.events, cur?.events, lang);
  if (events !== cur?.events) w.events = events;
  if (events === undefined) w = without(w, "events");

  // deadline, recovery, end-when.
  const curFallback = cur?.failCase && cur.failCase.command.trim() ? cur.failCase : null;
  const curDeadline = cur?.timeout ?? curFallback?.timeoutSec ?? null;
  const sameDeadline = (curDeadline == null) === (leg.deadline == null) && (curDeadline == null || r(curDeadline) === r(leg.deadline as number));
  if (!sameDeadline || (curFallback?.command ?? null) !== (leg.failCommand ?? null)) {
    if (leg.deadline == null) {
      w = without(w, "timeout");
      if (leg.failCommand != null) w.failCase = { timeoutSec: null, command: leg.failCommand };
      else if (curFallback) w = without(w, "failCase");
    } else if (leg.failCommand != null) {
      if (cur?.timeout != null) {
        w.timeout = keepNumber(cur.timeout, leg.deadline, r);
        w.failCase = { timeoutSec: cur.failCase?.timeoutSec ?? leg.deadline, command: leg.failCommand };
      } else {
        w = without(w, "timeout");
        w.failCase = { timeoutSec: keepNumber(cur?.failCase?.timeoutSec, leg.deadline, r), command: leg.failCommand };
      }
    } else {
      w.timeout = keepNumber(cur?.timeout, leg.deadline, r);
      if (curFallback) w = without(w, "failCase");
    }
  }
  // arrive-with.
  const curArrive = cur?.arriveWith?.command.trim() ? cur.arriveWith : null;
  if (leg.arriveWith == null) {
    if (cur?.arriveWith !== undefined) w = without(w, "arriveWith");
  } else if (curArrive?.command !== leg.arriveWith.command || (curArrive.fraction == null) !== (leg.arriveWith.fraction == null)
    || (curArrive.fraction != null && r(curArrive.fraction) !== r(leg.arriveWith.fraction as number))) {
    w.arriveWith = leg.arriveWith;
  }
  const end = resolveEndWhen(leg.endWhen, cur, lang, ctx.sensors ?? NO_SENSORS);
  if ((cur?.untilSensor?.trim() || null) !== (end.untilSensor ?? null)) {
    if (end.untilSensor == null) w = without(w, "untilSensor"); else w.untilSensor = end.untilSensor;
  }
  if ((cur?.until?.trim() || null) !== (end.until ?? null)) {
    if (end.until == null) w = without(w, "until"); else w.until = end.until;
  }

  // arrival tolerance.
  const curTol = cur?.tolerance;
  const sameTol = (curTol == null) === (leg.tolerance == null)
    && (curTol == null || (r(curTol.transM) === r(leg.tolerance!.transM) && sameQuantity({ value: toleranceRadians(curTol), unit: "rad" }, { value: toleranceRadians(leg.tolerance!), unit: "rad" })));
  if (!sameTol) {
    if (leg.tolerance == null) w = without(w, "tolerance"); else {
      const rotRad = roundCommittedValue(toleranceRadians(leg.tolerance), "rad", SI_UNITS);
      w.tolerance = { transM: keepNumber(curTol?.transM, leg.tolerance.transM, r), rotRad };
    }
  }

  // terrain crossings.
  const crossings = mergeCrossings(leg.crossings, cur?.crossings);
  if (crossings !== cur?.crossings) w.crossings = crossings;
  if (crossings === undefined) w = without(w, "crossings");

  // source arrivals persist; each editor waypoint stores its effective arrival.
  const junction = leg.junction ?? running.junction;
  running.junction = junction;
  if (junctionKey(cur?.junction) !== junctionKey(junction)) {
    if (junctionKey(junction) === junctionKey(undefined)) w = without(w, "junction");
    else w.junction = junction;
  }
  // resolve against the newly parsed prefix so inherited extensions do not
  // become separate assignments. Commands can still require an override.
  const resolve = (waypoint: Waypoint) => resolveSegmentExtensions([...preceding, waypoint], ctx.effects)[index];
  if (extensionKey(resolve(w)) !== extensionKey(extension)) {
    const automatic = without(w, "extensionMode", "extension");
    if (extensionKey(resolve(automatic)) === extensionKey(extension)) {
      w = automatic;
    } else if (extension == null || extensionKey(extension) === "0:0:0:0") {
      w = { ...automatic, extensionMode: "none" };
    } else {
      const curExt = cur?.extension ?? undefined;
      w = { ...automatic, extensionMode: "custom", extension: {
        frontM: keepNumber(curExt?.frontM, extension.frontM, r), backM: keepNumber(curExt?.backM, extension.backM, r),
        leftM: keepNumber(curExt?.leftM, extension.leftM, r), rightM: keepNumber(curExt?.rightM, extension.rightM, r),
      } };
    }
  }
  return compact(w);
}

/**
 * parses the authored Composer chain back into the path, keeping every id and
 * every field the code does not express from `ctx.current`.
 */
export function parsePathCode(text: string, lang: CodeLang, ctx: PathParseContext): ParseOutcome<PathProject> {
  text = normalizeFactoryReferences(text, lang, [...(ctx.calls?.values() ?? [])].map((refs) => refs.java),
    [...(ctx.sensors?.values() ?? [])].map((sensor) => sensor.codeRefs.java));
  ctx = { ...ctx, current: quantizeDocument(ctx.current) };
  try {
    const parsed = readChain(text, lang, ctx.current, ctx.calls ?? NO_COMMAND_CALLS);
    const current = ctx.current;
    const sensors = ctx.sensors ?? NO_SENSORS;
    const ids = waypointIds([parsed.start, ...parsed.legs], current.waypoints);

    const path: PathProject = { ...current };
    const defaults = resolvedPathLimits({ ...current, robotLimits: true });
    const explicitDefaults = !Number.isNaN(parsed.limits.maxV);
    // no route-wide call leaves the runtime's Speed.FULL; the document keeps its own
    // limits wherever they print the same as that.
    const currentRoute = resolvedPathLimits(current);
    const runtimeDefaults = routeUsesRuntimeDefaults(currentRoute);
    const routeLimits = explicitDefaults ? parsed.limits
      : runtimeDefaults ? { ...currentRoute, endVel: 0 } : { ...nativeSpeedLimits(), endVel: 0 };
    if (!explicitDefaults && firstLegUsesPathDefaults(current) && !runtimeDefaults) path.robotLimits = true;
    else if (explicitDefaults && current.robotLimits && (["maxV", "maxA", "maxC", "maxOmega", "maxAlpha"] as const).some((key) => r(routeLimits[key] ?? 0) !== r(defaults[key] ?? 0))) path.robotLimits = false;
    if (explicitDefaults && !path.robotLimits) {
      path.maxV = keepNumber(current.maxV, routeLimits.maxV, r);
      path.maxA = keepNumber(current.maxA, routeLimits.maxA, r);
      path.maxC = keepNumber(current.maxC, routeLimits.maxC, r);
      for (const key of ["maxOmega", "maxAlpha"] as const) {
        if (r(resolvedPathLimits(current)[key] ?? 0) === r(routeLimits[key] ?? 0)) continue;
        if (routeLimits[key] === undefined) delete path[key];
        else path[key] = keepNumber(current[key], routeLimits[key], r);
      }
    }
    if (parsed.name !== undefined) path.name = parsed.name;
    if ((current.resetOdometry ?? true) !== parsed.resetOdometry) path.resetOdometry = parsed.resetOdometry;
    if ((current.origin ?? "blue") !== parsed.origin) path.origin = parsed.origin;
    const regionKey = (value: unknown) => JSON.stringify(value, (_key, item) => typeof item === "number" ? r(item) : item);
    if (regionKey(current.avoidZones ?? []) !== regionKey(parsed.avoidZones)) path.avoidZones = parsed.avoidZones;
    const enableZones = [...parsed.zoneRules].filter(([, on]) => on).map(([id]) => id);
    const disableZones = [...parsed.zoneRules].filter(([, on]) => !on).map(([id]) => id);
    if (JSON.stringify(current.enableZones ?? []) !== JSON.stringify(enableZones)) path.enableZones = enableZones;
    if (JSON.stringify(current.disableZones ?? []) !== JSON.stringify(disableZones)) path.disableZones = disableZones;

    const cur0 = current.waypoints[0];
    const start: Waypoint = cur0 ? { ...cur0 } : { x: parsed.start.x, y: parsed.start.y, heading: { fixedRad: parsed.start.heading } };
    if (ids[0] != null) start.id = ids[0]; else delete start.id;
    start.x = keepNumber(cur0?.x, parsed.start.x, r);
    start.y = keepNumber(cur0?.y, parsed.start.y, r);
    const curStartHeading = cur0 == null ? null : cur0.heading === "any" || !("fixedRad" in cur0.heading) ? 0 : cur0.heading.fixedRad;
    if (curStartHeading == null || r(curStartHeading) !== r(parsed.start.heading)) start.heading = { fixedRad: parsed.start.heading };
    // the start bias: a stored one that spells the same in code keeps its unrounded values.
    if (!parsed.startBias) delete start.bias;
    else if (!cur0?.bias || r(cur0.bias.dirRad) !== r(parsed.startBias.dirRad) || r(cur0.bias.reachM) !== r(parsed.startBias.reachM)) {
      start.bias = parsed.startBias;
    }
    const waypoints: Waypoint[] = [compact(start)];

    const running: Running = {
      law: "standard", seg: routeLimits,
      straight: false, extension: null,
    };
    const rotTargets: RotTarget[] = [];
    // the current document's leg limits do not move while its code is parsed.
    let cachedLegLimits: ReturnType<typeof pathLegLimits> | undefined;
    const legLimits = () => (cachedLegLimits ??= pathLegLimits(ctx.current));
    const tankCode = codeDrivetrain() === "differential";
    parsed.legs.forEach((leg, legIndex) => {
      const index = legIndex + 1;
      const onLeg = (current.rotTargets ?? []).filter((target) => target.segment === index);
      const currentTargets = onLeg.filter(isHeadingMarker);
      resolveWholeLegAim(leg, current.waypoints[index]?.heading, currentTargets);
      waypoints.push(mergeWaypoint(leg, running, index, ctx, path, waypoints, ids[index], index === parsed.legs.length, legLimits, lang));
      // a kind this reader does not know stays where it was; the code's heading
      // markers take the heading markers' places and its Locks and Keys the
      // Locks' and Keys' places, and any extra follow.
      const merged = mergeRotTargets(index, leg.rotTargets, currentTargets);
      // code for a differential drive leaves Locks and Keys out, so its
      // silence keeps the saved ones; a matched marker returns to its own
      // saved place
      const saved = legLockMarkers(current.rotTargets ?? [], index);
      const locks: RotTarget[] = tankCode && leg.locks.length === 0 ? saved : mergeLockMarkers(index, leg.locks, saved);
      const placed = new Set<string>();
      let next = 0;
      for (const target of onLeg) {
        if (isLockMarker(target)) {
          const same = locks.find((lock) => lock.id === target.id);
          if (same) { rotTargets.push(same); placed.add(same.id); }
        } else if (!isHeadingMarker(target)) rotTargets.push(target);
        else if (next < merged.length) rotTargets.push(merged[next++]);
      }
      rotTargets.push(...merged.slice(next), ...locks.filter((lock) => !placed.has(lock.id)));
    });
    path.waypoints = waypoints;
    if (rotTargets.length > 0 || current.rotTargets != null) path.rotTargets = rotTargets;
    const declaration = parsed.statement;
    const codeName = declarationCodeName(declaration.kind === "declaration" ? declaration.name : undefined,
      current.codeName, pathCodeName(current, lang, sensors, ctx.calls), pathCodeName({ ...current, codeName: undefined }, lang, sensors, ctx.calls),
      declaration.line);
    if (codeName !== current.codeName) path.codeName = codeName;
    let emittedName: string;
    try { emittedName = pathCodeName(path, lang, sensors, ctx.calls); }
    catch (error) { throw new CodeError(declaration.line, error instanceof Error ? error.message : String(error)); }

    const lines: Record<string, LineRange> = {};
    const firstLeg = parsed.legs[0];
    lines["0"] = { from: parsed.statement.line, to: firstLeg ? firstLeg.first.line - 1 : parsed.statement.endLine };
    parsed.legs.forEach((leg, legIndex) => {
      lines[String(legIndex + 1)] = { from: leg.first.line, to: leg.last.endLine };
    });
    if (declaration.kind === "declaration" && emittedName !== declaration.name) {
      const generated = generatePathSource(path, lang, ctx.effects, ctx.calls, sensors);
      return { ok: true, doc: quantizeDocument(compact(path)), ...refreshNamedSource(text, lines, generated.regions[0]) };
    }
    return { ok: true, doc: quantizeDocument(compact(path)), lines };
  } catch (error) {
    if (error instanceof CodeError) return { ok: false, line: error.line, message: error.detail, unsupported: error.unsupported || undefined };
    throw error;
  }
}
