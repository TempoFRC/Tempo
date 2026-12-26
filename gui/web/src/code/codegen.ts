import { quantizeDocument } from "../units/documentPrecision";
import { rotationRadians, toleranceRadians, turnRateRadians } from "../features/paths/angleStorage";
import { storedNumber } from "../units/measurements";
import type { QuantityText } from "../units/measurements";
import { nameOf } from "../vocabulary/names";
import type { PathProject, AutoProject } from "../workspace/projectStore";
import type { Lang } from "../planner/types";
import type { Bias, Waypoint, RotTarget, EventMarker, RobotExtensionSpec } from "../features/paths/pathEditorStore";
import { pathLegLimits, resolvedPathLimits } from "../features/paths/pathLimits";
import { poseImport, poseReference, type PoseLibrary } from "./poseReferences";
import { composerPreset, firstLegUsesPathDefaults, nativeSpeedLimits, routeUsesRuntimeDefaults, samePrintedLimits } from "./composerLimits";
import { commandCallFor, legExtensions, NO_COMMAND_CALLS, type CommandCallMap, type EffectMap } from "../features/bindings/extensionResolve";
import {
  NO_SENSORS,
  endConditionIssue,
  isTypedCondition,
  sensorCodeIdentifiers,
  sensorCodeNameIssue,
  sensorCondition,
  typedConditionName,
  type SensorLookup,
  type SensorLookupEntry,
} from "../features/bindings/sensorLookup";
import {
  MAX_AUTO_SOURCE_LENGTH,
  buildAutoCodegenIr,
  parseIntermediateDefinitionId,
  type AutoCodegenLookup,
  type AutoRunIr,
  type AutoSourceUnitIr,
  type AutoStatementIr,
  type CommandReferenceIr,
  type ConditionIr,
  type RunCommandIr,
  type SetlistDefinitionIr,
  type FootprintBindingIr,
} from "./autoIr";
import { bindsFootprint } from "../features/autos/runFootprint";
import type { RunPhase } from "../features/autos/tree";
import { cppNameConflicts, type CppNameUse } from "../features/bindings/cppNames";
import { CPP_MACRO_NAMES } from "../features/bindings/cppMacros";
import type { CodeRegion, LineRange } from "./types";
import type { GenerationIssue, GenerationResult } from "./generation";
import {
  DEFAULT_WPILIB_YEAR,
  javaCommandName,
  javaImport,
  javaStaticImport,
  pythonMember,
  pythonWpimathImport,
  type WpilibYear,
} from "./wpilibNames";
import { CODE_IDENTIFIER_PATTERN, codeReferenceName } from "../features/robot/robotStore";
import { PathCheckError, SEGMENT_PRESETS, drivenPathChecks, pathChecks } from "../features/paths/pathChecks";
import { CODE_RESERVED_NAMES, SOURCE_KEYWORDS, checkedCodeName, codeNameConflict, pathCodeReferences, symbolWords } from "./codeName";
import { angleSource, angleImports, cppAngleLiteral, degreesNumber, type SourceFormat } from "./sourceFormat";
import { waypointBias } from "../features/paths/bias";
import { headingTargets, legLockMarkers, type LockMarker } from "../features/paths/rotationLocks";
import { codeDrivetrain, tankDropsHeading } from "../features/paths/tankHeadings";
const NO_EFFECTS: EffectMap = new Map();

const r = (value: number) => storedNumber(value, 3);
const fine = (value: number) => storedNumber(value, 4);
/** default number spelling for Composer/Setlist calls; the code parser compares against it. */
export const composerNumber = fine;
// fixed end-heading angle for a `.to(x,y,heading)` arg; null for both any and facePoint (a
// facePoint lowers to a whole-leg `.aimTarget(point)`; see facePointCall).
const hrad = (h: Waypoint["heading"]): number | null =>
  h === "any" || !("fixedRad" in h) ? null : h.fixedRad;

/** refuse a path whose own data the emitter will not write, with the first check it fails. */
function assertPathChecks(path: PathProject, lang: Lang, calls: CommandCallMap, sensors: SensorLookup): void {
  const check = pathChecks(path, lang, sensors, calls)[0];
  if (check) throw new PathCheckError(check);
}

/**
 * a heading as the season's WPILib Rotation2d: Java and Python construct one, C++ passes a
 * units angle the Rotation2d converts from.
 */
function rotationSource(radians: number, lang: Lang, format: SourceFormat): string {
  if (lang === "java") return angleSource(radians, lang, format, "rotation");
  const degrees = degreesNumber(radians);
  if (lang === "python") {
    return format.angleUnit === "deg" ? `Rotation2d.${pythonMember("fromDegrees", format.year ?? DEFAULT_WPILIB_YEAR)}(${degrees})`
      : `Rotation2d(${storedNumber(radians, 4)})`;
  }
  return format.angleUnit === "deg" ? `tempo::wpilib::units::degree_t{${degrees}}` : `tempo::wpilib::units::radian_t{${storedNumber(radians, 4)}}`;
}

/** a C++ length in meters as the WPILib units type both seasons spell through `tempo::wpilib`. */
const cppMeters = (value: number) => `tempo::wpilib::units::meter_t{${r(value)}}`;

/** the start pose as a WPILib Pose2d in every language, with the start's `Bias.toward(...)` last when it has one. */
const startAtCall = (x: number, y: number, h: number, lang: Lang, format: SourceFormat, bias: Bias | null = null) => {
  const tail = bias ? `, ${biasSource(bias, lang, format)}` : "";
  return lang === "java" ? `.startAt(new Pose2d(${r(x)}, ${r(y)}, ${rotationSource(h, lang, format)})${tail})`
    : lang === "python" ? `.start_at(Pose2d(${r(x)}, ${r(y)}, ${rotationSource(h, lang, format)})${tail})`
    : `::start_at(tempo::wpilib::Pose2d{${cppMeters(x)}, ${cppMeters(y)}, ${rotationSource(h, lang, format)}}${tail})`;
};

/** `.originAlliance(Alliance.X)`: the authoring frame. BLUE/RED auto-flip for the opposite side. */
const allianceCall = (origin: "blue" | "red" | "neutral" | undefined, lang: Lang): string => {
  if (origin !== undefined && !["blue", "red", "neutral"].includes(origin)) throw new Error(`Unsupported origin alliance '${origin}'`);
  const o = origin ?? "blue";
  const upper = { blue: "BLUE", red: "RED", neutral: "NEUTRAL" }[o];
  const pascal = { blue: "Blue", red: "Red", neutral: "Neutral" }[o];
  return lang === "java" ? `.originAlliance(Alliance.${upper})`
    : lang === "python" ? `.origin_alliance(Alliance.${upper})`
    : `.origin_alliance(tempo::Alliance::${pascal})`;
};

const boolLiteral = (value: boolean, lang: Lang) => (lang === "python" ? (value ? "True" : "False") : (value ? "true" : "false"));

function resetCall(value: boolean, lang: Lang): string {
  if (typeof value !== "boolean") throw new Error("resetOdometry must be boolean");
  const arg = boolLiteral(value, lang);
  return lang === "java" ? `.resetOdometry(${arg})` : `.reset_odometry(${arg})`;
}

/** A keep-out region added to the whole auto. Named areas resolve from the game pack. */
export type AvoidZoneSpec =
  | { kind: "zone"; id: string }
  | { kind: "rect"; minX: number; minY: number; maxX: number; maxY: number }
  | { kind: "circle"; cx: number; cy: number; r: number }
  | { kind: "square"; cx: number; cy: number; side: number };

function avoidCall(region: AvoidZoneSpec, lang: Lang): string {
  const prefix = lang === "cpp" ? "tempo::Region::" : "Region.";
  if (region.kind === "zone") return `.avoid(${prefix}zone(${lang === "cpp" ? "tempo::Zone::" : "Zone."}named(${stringLiteral(region.id)})))`;
  const values = region.kind === "rect" ? [region.minX, region.minY, region.maxX, region.maxY]
    : region.kind === "circle" ? [region.cx, region.cy, region.r] : [region.cx, region.cy, region.side];
  const method = region.kind === "rect" ? "rectangle" : region.kind;
  return `.avoid(${prefix}${method}(${values.map(r).join(", ")}))`;
}

const PRESET_PASCAL: Record<string, string> = { FULL: "Full", CAREFUL: "Careful", HALF: "Half", CRAWL: "Crawl" };
/** per-segment limits after folding in any overlapping constraint zones (min wins). */
interface SegLimits { maxV: number; maxA: number; maxC: number; maxOmega?: number; maxAlpha?: number; endVel: number; }
/** Named levels and compact SI limits configure the next leg. */
function segCall(preset: string | null | undefined, lim: SegLimits, lang: Lang): string {
  // A level only stands alone when no zone/end-velocity override applies to this segment.
  if (preset && lim.endVel === 0) {
    if (!SEGMENT_PRESETS.has(preset)) throw new Error(`Unsupported speed level '${preset}'`);
    const sp = lang === "cpp" ? `tempo::Speed::${PRESET_PASCAL[preset]}` : `Speed.${preset}`;
    return `.speed(${sp})`;
  }
  const angular = (lim.maxOmega ?? 0) > 0 || (lim.maxAlpha ?? 0) > 0;
  const suffix = angular ? `, ${fine(lim.maxOmega ?? 0)}, ${fine(lim.maxAlpha ?? 0)}` : "";
  if (lim.endVel === 0) return `.limits(${r(lim.maxV)}, ${r(lim.maxA)}, ${r(lim.maxC)}${suffix})`;
  if (angular) {
    const args = `${r(lim.maxV)}, ${r(lim.maxA)}, ${r(lim.maxC)}, 0, ${r(lim.endVel)}, 0${suffix}`;
    return lang === "java" ? `.limits(new TrajectoryConstraints(${args}))`
      : lang === "python" ? `.limits(TrajectoryConstraints(${args}))`
      : `.limits(tempo::TrajectoryConstraints{${args}})`;
  }
  return lang === "java" ? `.limits(new TrajectoryConstraints(${r(lim.maxV)}, ${r(lim.maxA)}, ${r(lim.maxC)}, 0, ${r(lim.endVel)}))`
    : lang === "python" ? `.limits(TrajectoryConstraints(${r(lim.maxV)}, ${r(lim.maxA)}, ${r(lim.maxC)}, 0, ${r(lim.endVel)}))`
    : `.limits(tempo::TrajectoryConstraints{${r(lim.maxV)}, ${r(lim.maxA)}, ${r(lim.maxC)}, 0, ${r(lim.endVel)}})`;
}
const curveCall = (straight: boolean, lang: Lang) =>
  lang === "cpp" ? `.curve(tempo::CurveStyle::${straight ? "Straight" : "Smooth"})`
  : `.curve(CurveStyle.${straight ? "STRAIGHT" : "SMOOTH"})`;

function extensionKey(e: RobotExtensionSpec | null | undefined): string {
  if (!e) return "0:0:0:0";
  return `${e.frontM}:${e.backM}:${e.leftM}:${e.rightM}`;
}

function extensionCall(e: RobotExtensionSpec | null | undefined, lang: Lang): string {
  return `.extension(${extensionValue(e, lang)})`;
}

function extensionValue(e: RobotExtensionSpec | null | undefined, lang: Lang): string {
  const ext = e ?? { frontM: 0, backM: 0, leftM: 0, rightM: 0 };
  const cls = lang === "cpp" ? "tempo::RobotExtension" : "RobotExtension";
  const sep = lang === "cpp" ? "::" : ".";
  if (ext.frontM === 0 && ext.backM === 0 && ext.leftM === 0 && ext.rightM === 0) {
    return `${cls}${sep}none()`;
  }
  return `${cls}${sep}rect(${r(ext.frontM)}, ${r(ext.backM)}, ${r(ext.leftM)}, ${r(ext.rightM)})`;
}

/** Java duration arguments use WPILib measures; Python and C++ take bare seconds. */
const seconds = (s: number, lang: Lang) => (lang === "java" ? `Seconds.of(${r(s)})` : r(s));

/** `.arrival(...)`: what happens where this segment meets the next. */
function arrivalCall(j: NonNullable<Waypoint["junction"]>, lang: Lang): string {
  const A = lang === "cpp" ? "tempo::Arrival" : "Arrival";
  if (j.type === "stop") return lang === "cpp" ? `.arrival(${A}::Stop())` : `.arrival(${A}.STOP)`;
  if (j.type === "wait") {
    return lang === "cpp" ? `.arrival(${A}::pause(${r(j.seconds)}))` : `.arrival(${A}.pause(${seconds(j.seconds, lang)}))`;
  }
  // unset carries full speed through the waypoint, which is what THROUGH means.
  const f = j.fraction ?? 1.0;
  if (f === 1) return lang === "cpp" ? `.arrival(${A}::Through())` : `.arrival(${A}.THROUGH)`;
  return lang === "cpp" ? `.arrival(${A}::through(${fine(f)}))` : `.arrival(${A}.through(${fine(f)}))`;
}

/** `Bias.toward(direction, reach)` in each language: the direction in the angle unit the source uses, the reach in meters. */
function biasSource(bias: Bias, lang: Lang, format: SourceFormat): string {
  if (lang === "cpp") return `tempo::Bias::Toward(${cppAngleLiteral(bias.dirRad, format)}, ${r(bias.reachM)}_m)`;
  return `Bias.toward(${angleSource(bias.dirRad, lang, format, "measure")}, ${r(bias.reachM)})`;
}

/** `.to(x, y[, heading][, bias])`. A fixed heading only; any writes nothing and facePoint lowers to `.aimTarget(...)`. The bias is always last. */
function toCall(w: Waypoint, lang: Lang, format: SourceFormat, bias: Bias | null): string {
  const hr = hrad(w.heading);
  const args = [r(w.x), r(w.y)];
  if (hr !== null) args.push(lang === "java" ? angleSource(hr, lang, format, "rotation") : angleSource(hr, lang, format));
  if (bias) args.push(biasSource(bias, lang, format));
  return `.to(${args.join(", ")})`;
}

/** A point to aim at, as a WPILib Translation2d in every language. */
function pointSource(x: number, y: number, lang: Lang): string {
  return lang === "java" ? `new Translation2d(${r(x)}, ${r(y)})`
    : lang === "python" ? `Translation2d(${r(x)}, ${r(y)})`
    : `tempo::wpilib::Translation2d{${cppMeters(x)}, ${cppMeters(y)}}`;
}

/**
 * a turn-rate cap in the angle unit the source uses. Every binding takes rad/s;
 * degrees spell the conversion: Java `DegreesPerSecond.of`, Python
 * `math.radians`, C++ `tempo::rates::deg_per_sec`.
 */
export function turnRateSource(radPerSec: number, lang: Lang, format: SourceFormat): string {
  if (format.angleUnit !== "deg") return fine(radPerSec);
  // turn rates keep the 1e-4 rad/s step angles do.
  const degrees = degreesNumber(radPerSec);
  return lang === "java" ? `DegreesPerSecond.of(${degrees})`
    : lang === "python" ? `math.radians(${degrees})`
    : `tempo::rates::deg_per_sec(${degrees})`;
}

/** a positive turn-rate cap; zero or none adds no limit, which every binding spells by leaving it out. */
const turnRateOf = (rt: RotTarget): number | null => {
  const rate = turnRateRadians(rt);
  return rate != null && rate > 0 ? rate : null;
};

const rateArg = (rt: RotTarget, lang: Lang, format: SourceFormat): string[] => {
  const rate = turnRateOf(rt);
  return rate == null ? [] : [turnRateSource(rate, lang, format)];
};

/**
 * `.rotationTarget(at, heading[, turnRate])` or one of the `.aimTarget(...)`
 * forms: `(point)` for an aim over the whole leg, `(at, point)` from `at` to
 * the leg's end, `(at, until, point)` for a window. `wholeLeg` false spells an
 * aim from 0 as `(0, point)`, which keeps the leg's fixed end heading where
 * `(point)` would clear it.
 */
function rotationTargetCall(rt: RotTarget, lang: Lang, format: SourceFormat, wholeLeg: boolean): string | null {
  if (rt.kind === "angle") {
    const args = [fine(rt.at), angleSource(rotationRadians(rt), lang, format, "measure"), ...rateArg(rt, lang, format)];
    return `.${lang === "java" ? "rotationTarget" : "rotation_target"}(${args.join(", ")})`;
  }
  // a Lock, a Key or an unknown kind is written by its own feature, or not at all.
  if (rt.kind !== "aim") return null;
  const window = rt.until < 1 ? [fine(rt.at), fine(rt.until)] : rt.at > 0 || !wholeLeg ? [fine(rt.at)] : [];
  const args = [...window, pointSource(rt.aimX, rt.aimY, lang), ...rateArg(rt, lang, format)];
  return `.${lang === "java" ? "aimTarget" : "aim_target"}(${args.join(", ")})`;
}

/** `.rotationLock(f)` / `.rotationKey(f)`, with f the fraction of the leg's path distance. */
function lockMarkerCall(marker: LockMarker, lang: Lang): string {
  const verb = marker.kind === "lock" ? "Lock" : "Key";
  return `.${lang === "java" ? `rotation${verb}` : `rotation_${verb.toLowerCase()}`}(${fine(marker.at)})`;
}

/** A facePoint waypoint heading lowers to an aim over the whole leg. */
function facePointCall(fp: { x: number; y: number }, lang: Lang): string {
  return `.${lang === "java" ? "aimTarget" : "aim_target"}(${pointSource(fp.x, fp.y, lang)})`;
}

/** A command attached before, after, at a point, or across a path window. */
function eventCall(e: EventMarker, lang: Lang, calls: CommandCallMap): string {
  if (!e.name.trim()) return "";
  const cmd = commandCallFor(calls, e.name, lang) ?? executableIdentifier(e.name, lang, "event command");
  // a command to run as the window stops is a path check (stop-command); no binding's `run` takes one.
  if (e.phase === "during") return `.run(${fine(e.from ?? 0)}, ${fine(e.to ?? 1)}, ${cmd})`;
  if (e.phase === "at") {
    const condition = e.condition;
    let at = fine(e.fraction ?? 0.5);
    if (condition) {
      const type = conditionType(lang);
      const kind = condition.kind === "matchTime" && lang !== "java" ? "match_time" : condition.kind;
      const argument = condition.kind === "matchTime" ? seconds(condition.value ?? 0, lang)
        : condition.kind === "remaining" ? (lang === "java" ? `Meters.of(${fine(condition.value ?? 0)})` : fine(condition.value ?? 0))
        : condition.kind === "when" ? sensorCondition(typedConditionName(condition.name ?? "", lang), lang) : JSON.stringify(condition.name ?? "");
      at = `${type}${kind}(${argument})`;
    }
    return `.run(${at}, ${cmd})`;
  }
  const name = e.phase === "before" ? (lang === "java" ? "runBefore" : "run_before") : (lang === "java" ? "runAfter" : "run_after");
  return `.${name}(${cmd})`;
}

/** `.arriveWith([fraction, ]cmd)`: the team command that performs the arrival here. */
function arriveWithCall(a: NonNullable<Waypoint["arriveWith"]>, lang: Lang, calls: CommandCallMap): string {
  if (!a.command.trim()) return "";
  const cmd = commandCallFor(calls, a.command, lang) ?? executableIdentifier(a.command, lang, "arrive-with command");
  const name = lang === "java" ? "arriveWith" : "arrive_with";
  return a.fraction == null ? `.${name}(${cmd})` : `.${name}(${fine(a.fraction)}, ${cmd})`;
}

/** `.stayWithin(...)` keep-in for a segment: a pack zone, or a region described inline. */
function keepInCall(k: NonNullable<Waypoint["keepIn"]>, lang: Lang): string {
  const fn = lang === "java" ? "stayWithin" : "stay_within";
  const zone = (id: string) => (lang === "cpp"
    ? `tempo::Zone::named(${stringLiteral(id)})`
    : `Zone.named(${stringLiteral(id)})`);
  const region = (m: string, args: number[]) =>
    (lang === "cpp" ? `tempo::Region::${m}(${args.map(r).join(", ")})` : `Region.${m}(${args.map(r).join(", ")})`);
  switch (k.kind) {
    case "zone": return `.${fn}(${zone(k.id)})`;
    case "near": throw new Error(
      `${nameOf("zone.keepIn")} 'near zone' has no Composer call: stayWithin takes a zone or a region. `
      + "Use 'inside zone', or describe the area as a rectangle or circle.",
    );
    case "rect": return `.${fn}(${region("rectangle", [k.minX, k.minY, k.maxX, k.maxY])})`;
    case "circle": return `.${fn}(${region("circle", [k.cx, k.cy, k.r])})`;
  }
}

/** A terrain option belongs to one ordered crossing on the current segment. */
function crossCall(c: NonNullable<Waypoint["crossings"]>[number], lang: Lang, format: SourceFormat): string {
  const id = stringLiteral(c.terrainId.trim());
  let terrain = lang === "cpp" ? `tempo::Terrain::named(${id})` : `Terrain.named(${id})`;
  if (c.target) {
    const heading = c.target.headingRad === undefined ? ""
      : `, ${lang === "python" ? "heading_rad=" : ""}${angleSource(c.target.headingRad, lang, format, "measure")}`;
    terrain += `.target(${r(c.target.xM)}, ${r(c.target.yM)}${heading})`;
  } else if (c.allowanceM) {
    // The native compatibility amount is twice the physical crossing depth.
    terrain += `.${lang === "java" ? "crossingDepth" : "crossing_depth"}(${storedNumber(c.allowanceM / 2, 3)})`;
  }
  return `.cross(${terrain})`;
}

/** the condition a leg ends early on: its sensor's code name in `lang`, or a typed code name. */
function endCondition(w: Waypoint, index: number, lang: Lang, sensors: SensorLookup): string | null {
  const id = w.untilSensor?.trim();
  if (id) {
    const issue = endConditionIssue(w, index, lang, sensors);
    if (issue) throw issue;
    return sensorCondition(sensors.get(id)!.codeRefs[lang], lang);
  }
  if (!w.until || !w.until.trim()) return null;
  const typed = w.until.trim();
  if (!isTypedCondition(typed) || SOURCE_KEYWORDS[lang].has(codeReferenceName(typed))) {
    throw new Error(`Unsafe end-when predicate identifier '${typed}' for ${lang} code generation`);
  }
  return sensorCondition(typedConditionName(typed, lang), lang);
}

/** per-segment keep-in / event / deadline / until / tolerance / crossing options, in idiomatic
 *  order. All of them attach to the `.to(...)` they are written after. */
function modifierCalls(w: Waypoint, index: number, lang: Lang, calls: CommandCallMap, sensors: SensorLookup, format: SourceFormat): string[] {
  const out: string[] = [];
  if (w.keepIn) out.push(keepInCall(w.keepIn, lang));
  for (const e of w.events ?? []) { const c = eventCall(e, lang, calls); if (c) out.push(c); }
  if (w.arriveWith) { const c = arriveWithCall(w.arriveWith, lang, calls); if (c) out.push(c); }
  // one deadline per leg: an explicit timeout wins over the fail case's own, and it precedes
  // the recovery so runOnFailure reads the deadline it fires against. With no deadline the
  // recovery fires on a stall alone.
  const fallback = w.failCase && w.failCase.command.trim() ? w.failCase : null;
  const deadline = w.timeout ?? fallback?.timeoutSec ?? null;
  if (deadline != null) {
    out.push(`.${lang === "java" ? "giveUpAfter" : "give_up_after"}(${seconds(deadline, lang)})`);
  }
  if (fallback) {
    const onFail = lang === "java" ? "runOnFailure" : "run_on_failure";
    out.push(`.${onFail}(${commandCallFor(calls, fallback.command, lang) ?? executableIdentifier(fallback.command, lang, "fail-case command")})`);
  }
  const until = endCondition(w, index, lang, sensors);
  if (until != null) out.push(`.${lang === "java" ? "endWhen" : "end_when"}(${until})`);
  if (w.tolerance) {
    const within = lang === "java" ? "arriveWithin" : "arrive_within";
    const args = lang === "java"
      ? `Meters.of(${r(w.tolerance.transM)}), ${format.angleUnit === "deg" ? angleSource(toleranceRadians(w.tolerance), lang, format, "measure") : `Radians.of(${fine(toleranceRadians(w.tolerance))})`}`
      : `${r(w.tolerance.transM)}, ${angleSource(toleranceRadians(w.tolerance), lang, format)}`;
    out.push(`.${within}(${args})`);
  }
  for (const c of w.crossings ?? []) {
    if (!c.terrainId.trim() && c.target) throw new Error("A crossing target requires a terrain id.");
    if (c.terrainId.trim()) out.push(crossCall(c, lang, format));
  }
  return out;
}

/** running follower/segment/curve state threaded across a composer body. */
interface RunState { seg: SegLimits & { preset: Waypoint["preset"] }; straight: boolean; extension: string; arrival: string }

/** one leg of the chain: the `.to(...)` that opens it and the options that configure it. */
interface Leg { lead: string[]; to: string; opts: string[] }

/**
 * emit one leg per waypoint after the first, advancing `run`.
 *
 * Limits precede the `.to(...)` they configure and persist until changed.
 * Other options follow the leg. A leg records `junctionFromPrevious`, so
 * `.to(W).arrival(Arrival.STOP)` means "stop at W".
 */
function pathLegs(path: PathProject, lang: Lang, run: RunState, effects: EffectMap, calls: CommandCallMap, sensors: SensorLookup, format: SourceFormat): Leg[] {
  const legs: Leg[] = [];
  path = quantizeDocument(path);
  const wps = path.waypoints;
  const resolvedExt = legExtensions(wps, effects);
  const tank = codeDrivetrain(format.drivetrain) === "differential";
  // rotation targets are authored per-segment; bucket them by their segment index.
  const rtBySeg: RotTarget[][] = wps.map(() => []);
  for (const rt of headingTargets(path.rotTargets ?? [])) {
    if (rtBySeg[rt.segment]) rtBySeg[rt.segment].push(rt);
  }
  const limits = pathLegLimits(path);
  for (let i = 1; i < wps.length; i++) {
    const w = wps[i];
    const lim = limits[i];
    const preset = composerPreset(lim.preset, lim);
    const lead: string[] = [];
    const opts: string[] = [];
    // segment constraints (sticky): emit on change (speed level or raw limits), with
    // any overlapping constraint-zone limits + the final segment's end velocity folded in.
    if (preset !== run.seg.preset || lim.endVel !== run.seg.endVel || !samePrintedLimits(lim, run.seg)) {
      lead.push(segCall(preset, lim, lang));
      run.seg = { ...lim, preset };
    }
    // curve (sticky): emit on change.
    const straight = w.curve === "straight";
    if (straight !== run.straight) { opts.push(curveCall(straight, lang)); run.straight = straight; }
    // per-segment extension (resolved from command effects + manual overrides); sticky-deduped.
    const extKey = extensionKey(resolvedExt[i]);
    if (extKey !== run.extension) { opts.push(extensionCall(resolvedExt[i], lang)); run.extension = extKey; }
    // a differential drivetrain's code carries a waypoint heading only where it can turn (tankHeadings.ts).
    const heading = tank && tankDropsHeading(wps, i) ? "any" : w.heading;
    // Markers retain authoring order; a waypoint's whole-leg aim follows them.
    const fixedEnd = hrad(heading) !== null;
    for (const rt of rtBySeg[i]) {
      const call = rotationTargetCall(rt, lang, format, !fixedEnd);
      if (call) opts.push(call);
    }
    // a differential drivetrain faces along its path, so its code carries no Locks or Keys.
    if (!tank) for (const marker of legLockMarkers(path.rotTargets ?? [], i)) opts.push(lockMarkerCall(marker, lang));
    if (typeof heading === "object" && "facePoint" in heading) {
      opts.push(facePointCall(heading.facePoint, lang));
    }
    opts.push(...modifierCalls(w, i, lang, calls, sensors, format));
    // arrival goes last: it is about leaving this leg, and it is what the next leg
    // records as the junction it was entered through.
    const arrival = arrivalCall(w.junction ?? { type: "smooth", fraction: 1 }, lang);
    if (w.junction || arrival !== run.arrival) opts.push(arrival);
    run.arrival = arrival;
    legs.push({ lead, to: toCall({ ...w, heading }, lang, format, waypointBias(wps, i)), opts });
  }
  return legs;
}

const composerFacade = (lang: Lang) => (lang === "cpp" ? "tempo::Composer" : "Composer");

/** legs one indent in, their options one further, so a chain reads as a route. */
const LEG_INDENT = "    ";
const OPT_INDENT = "        ";

/** A Composer chain, one call per line, with the line span each waypoint owns. */
interface ChainLines {
  lines: string[];
  /** index = waypoint index. Entry 0 spans the declaration and route-wide calls. */
  waypoints: LineRange[];
}

function chainLines(head: string, lead: string[], legs: Leg[]): ChainLines {
  const lines = [head];
  for (const call of lead) lines.push(LEG_INDENT + call);
  const waypoints: LineRange[] = [{ from: 0, to: lines.length - 1 }];
  for (const leg of legs) {
    const from = lines.length;
    for (const call of leg.lead) lines.push(LEG_INDENT + call);
    lines.push(LEG_INDENT + leg.to);
    for (const opt of leg.opts) lines.push(OPT_INDENT + opt);
    waypoints.push({ from, to: lines.length - 1 });
  }
  return { lines, waypoints };
}

/** one directly runnable Composer expression for a single path. */
export function genComposerExpr(path: PathProject, lang: Lang, effects: EffectMap = NO_EFFECTS, calls: CommandCallMap = NO_COMMAND_CALLS, sensors: SensorLookup = NO_SENSORS, format: SourceFormat = {}): string {
  assertPathChecks(path, lang, calls, sensors);
  return genComposerLines(path, lang, path.resetOdometry ?? true, effects, calls, sensors, format).lines.join("\n");
}

function genComposerLines(path: PathProject, lang: Lang, resetOdometry: boolean, effects: EffectMap = NO_EFFECTS, calls: CommandCallMap = NO_COMMAND_CALLS, sensors: SensorLookup = NO_SENSORS, format: SourceFormat = {}, named = false): ChainLines {
  path = quantizeDocument(path);
  const wps = path.waypoints;
  if (wps.length < 1) throw new Error("A Composer path requires at least one waypoint");
  const start = wps[0], h0 = hrad(start.heading) ?? 0;
  // the extension sentinel "0:0:0:0" must equal extensionKey(null) in extensionResolve,
  // so an effect-free segment never emits a redundant .extension(...) call.
  // Route defaults initialize the sticky state before the first leg.
  // Limits that print the same as the runtime's Speed.FULL are written as no call at all.
  const routeLimits: SegLimits = { ...resolvedPathLimits(path), endVel: 0 };
  const runtimeDefaults = routeUsesRuntimeDefaults(routeLimits);
  const emitDefaults = firstLegUsesPathDefaults(path) && !runtimeDefaults;
  const run: RunState = {
    seg: emitDefaults || runtimeDefaults ? { ...routeLimits, preset: null } : { ...nativeSpeedLimits(), endVel: 0, preset: null },
    straight: false, extension: "0:0:0:0",
    arrival: arrivalCall({ type: "smooth", fraction: 1 }, lang),
  };
  const head = composerFacade(lang);
  // `Composer.named(...)` registers the route as an auto in the dashboard chooser. Only
  // autos belong there, and a GUI auto registers through its Setlist's name, so a path
  // writes its name only when `named` asks for it.
  // Explicit defaults preserve caps that native FULL would clamp to hardware.
  const namedRoute = named && path.name?.trim();
  const startCall = startAtCall(start.x, start.y, h0, lang, format, waypointBias(wps, 0));
  const lead = [
    ...(namedRoute ? [`${lang === "cpp" ? "::" : "."}named(${stringLiteral(path.name)})`] : []),
    namedRoute ? startCall.replace(/^::/, ".") : startCall,
    resetCall(resetOdometry, lang),
    allianceCall(path.origin, lang),
    ...(emitDefaults ? [segCall(undefined, routeLimits, lang)] : []),
    ...(path.enableZones ?? []).map((id) => `.allow(${lang === "cpp" ? "tempo::Zone::" : "Zone."}named(${stringLiteral(id)}))`),
    ...(path.disableZones ?? []).map((id) => `.ignore(${lang === "cpp" ? "tempo::Zone::" : "Zone."}named(${stringLiteral(id)}))`),
    ...(path.avoidZones ?? []).map((region) => avoidCall(region, lang)),
  ];
  return chainLines(head, lead, pathLegs(path, lang, run, effects, calls, sensors, format));
}

/** A Composer chain bound to a symbol, as one statement, with the lines each waypoint owns. */
export interface ComposerBlock {
  readonly text: string;
  /** waypoint index (as a string) -> its lines within `text`. */
  readonly lines: Record<string, LineRange>;
}

/**
 * shared route definition syntax for paths and Setlists:
 * `Composer sym = <chain>;` / `sym = (<chain>)` / `auto sym = <chain>;`.
 */
export function composerDefinitionBlock(path: PathProject, symbol: string, lang: Lang, effects: EffectMap = NO_EFFECTS, calls: CommandCallMap = NO_COMMAND_CALLS, sensors: SensorLookup = NO_SENSORS, format: SourceFormat = {}, named = false): ComposerBlock {
  assertPathChecks(path, lang, calls, sensors);
  return composerBlock(path, symbol, lang, effects, calls, sensors, format, named);
}

function composerBlock(path: PathProject, symbol: string, lang: Lang, effects: EffectMap, calls: CommandCallMap, sensors: SensorLookup, format: SourceFormat, named = false): ComposerBlock {
  const chain = genComposerLines(path, lang, path.resetOdometry ?? true, effects, calls, sensors, format, named);
  const lines = chain.lines.slice();
  lines[0] = lang === "java" ? `Composer ${symbol} = ${lines[0]}`
    : lang === "python" ? `${symbol} = (${lines[0]}`
    : `auto ${symbol} = ${lines[0]}`;
  lines[lines.length - 1] += lang === "python" ? ")" : ";";
  return {
    text: lines.join("\n"),
    lines: Object.fromEntries(chain.waypoints.map((range, index) => [String(index), range])),
  };
}

function wordsFromName(name: string, fallback: string): string[] {
  const words = symbolWords(name);
  return words.length ? words : [fallback];
}

function lowerCamel(name: string, fallback: string): string {
  const words = wordsFromName(name, fallback);
  const first = words[0].toLowerCase();
  const rest = words.slice(1).map((w) => w.charAt(0).toUpperCase() + w.slice(1).toLowerCase());
  return [first, ...rest].join("").replace(/^[0-9]/, "_$&");
}

function snakeCase(name: string, fallback: string): string {
  return wordsFromName(name, fallback).map((w) => w.toLowerCase()).join("_").replace(/^[0-9]/, "_$&");
}

export interface GeneratedPathSource {
  readonly source: string;
  /** the whole Composer statement is the authored region; its `lines` are keyed by waypoint index. */
  readonly regions: readonly CodeRegion[];
}

export function pathCodeName(
  path: Pick<PathProject, "name" | "codeName"> & Partial<Pick<PathProject, "waypoints">>,
  lang: Lang,
  sensors: SensorLookup = NO_SENSORS,
  calls: CommandCallMap = NO_COMMAND_CALLS,
): string {
  const candidate = checkedCodeName(path.codeName)
    ?? (lang === "python" ? snakeCase(path.name, "composer") : lowerCamel(path.name, "composer"));
  const reserved = new Set([
    ...CODE_RESERVED_NAMES, ...(path.waypoints ? pathCodeReferences({ waypoints: path.waypoints }) : []),
    // what robot code names commands and sensors in this language, every C++ handle a hook passes
    // included, and in C++ the macros the preprocessor would replace.
    ...(calls.names?.declared[lang] ?? []),
    ...(lang === "cpp" ? CPP_MACRO_NAMES : []),
    ...(path.waypoints ? sensorCodeIdentifiers(sensors, path.waypoints.map((w) => w.untilSensor?.trim() ?? "")) : []),
  ]);
  if (path.codeName && reserved.has(candidate)) throw new Error(codeNameConflict(candidate));
  let name = candidate;
  let suffix = 2;
  while (reserved.has(name)) name = `${candidate}_${suffix++}`;
  return name;
}

/** standalone path export defines the directly runnable Composer itself, as one authored region. */
export function generatePathSource(path: PathProject, lang: Lang, effects: EffectMap = NO_EFFECTS, calls: CommandCallMap = NO_COMMAND_CALLS, sensors: SensorLookup = NO_SENSORS, format: SourceFormat = {}): GeneratedPathSource {
  const name = pathCodeName(path, lang, sensors, calls);
  const block = composerDefinitionBlock(path, name, lang, effects, calls, sensors, format);
  return { source: block.text, regions: [{ kind: "authored", text: block.text, lines: block.lines }] };
}

/** Editable source retains invalid document values; export entry points still validate the path. */
export function emitPathAuthored(path: PathProject, lang: Lang, effects: EffectMap = NO_EFFECTS, calls: CommandCallMap = NO_COMMAND_CALLS, sensors: SensorLookup = NO_SENSORS, format: SourceFormat = {}): CodeRegion {
  const name = pathCodeName(path, lang, sensors, calls);
  const block = composerBlock(path, name, lang, effects, calls, sensors, format);
  return { kind: "authored", text: block.text, lines: block.lines };
}

/** standalone path export defines the directly runnable Composer itself. */
export function generatePathCode(path: PathProject, lang: Lang, effects: EffectMap = NO_EFFECTS, calls: CommandCallMap = NO_COMMAND_CALLS, sensors: SensorLookup = NO_SENSORS, format: SourceFormat = {}): string {
  return generatePathSource(path, lang, effects, calls, sensors, format).source;
}

export interface GeneratedAutoSource {
  readonly language: Lang;
  readonly source: string;
  readonly revisionKey: string;
  readonly cppMoveOccurrences: readonly string[];
  /**
   * `source` split into scaffold and the one authored region: the Setlist
   * definitions this project owns (its own intermediates, then its root).
   * joined in order they equal `source`; the authored `lines` map every
   * SetlistNode id the code expresses to its lines.
   */
  readonly regions: readonly CodeRegion[];
}

const SOURCE_FORBIDDEN = [
  ["Tempo", ".state", "Machine"].join(""),
  ["State", "Machine"].join(""),
  ["Reactive", "Auto"].join(""),
  ["State", "Machine", "Command"].join(""),
  ["Auto", "Factory"].join(""),
  ["Tempo", "Auto"].join(""),
] as const;


function sourceIssue(
  code: string,
  ownerId: string,
  path: string,
  message: QuantityText,
  language?: Lang,
): GenerationIssue {
  return { code, severity: "blocking", ownerId, path, message, language };
}

/** every run a statement holds: a step, a group's members, or a check's two sides. */
function statementRuns(statement: AutoStatementIr): AutoRunIr[] {
  if (statement.kind === "group") return [...statement.children];
  if (statement.kind === "when") return statement.no ? [statement.yes, statement.no] : [statement.yes];
  if (statement.kind === "wait") return [];
  return [statement];
}

/** the sensors and typed names a statement's code passes as checks. */
function statementChecks(statement: AutoStatementIr): { sensor?: SensorLookupEntry; typed?: string }[] {
  const checks: { sensor?: SensorLookupEntry; typed?: string }[] = [];
  if (statement.kind === "when" && statement.condition.kind === "sensor") checks.push({ sensor: statement.condition.sensor });
  for (const run of statementRuns(statement)) {
    if (run.kind !== "runComposer" && run.kind !== "runTo") continue;
    for (const entry of run.commands ?? []) {
      if (entry.at?.kind === "sensor") checks.push({ sensor: entry.at.sensor });
      if (entry.end?.kind === "sensor") checks.push({ sensor: entry.end.sensor });
      if (entry.end?.kind === "typed") checks.push({ typed: entry.end.name });
    }
  }
  return checks;
}

function selectedCommandIssues(ir: AutoSourceUnitIr, language: Lang): GenerationIssue[] {
  const issues: GenerationIssue[] = [];
  const inspectCommand = (command: CommandReferenceIr, borrowed: boolean): void => {
    const value = command.codeRefs[language];
    // C++ passes a command a run borrows by its handle, which cppCommandHandles never makes a keyword.
    const reserved = !(borrowed && language === "cpp") && SOURCE_KEYWORDS[language].has(codeReferenceName(value));
    if (!value || reserved) {
      issues.push(sourceIssue(
        value ? "reserved-code-identifier" : "missing_identifier",
        command.id,
        `commands.${command.id}.codeRefs.${language}`,
        `${language} command reference is missing, unsafe, or reserved.`,
        language,
      ));
    }
  };
  for (const definition of ir.definitions) {
    if (definition.kind !== "setlist") continue;
    for (const statement of definition.statements) {
      for (const run of statementRuns(statement)) {
        if (run.kind === "runCommand") inspectCommand(run.command, false);
        if (run.kind === "runComposer" || run.kind === "runTo") {
          run.commands?.forEach((entry) => { if (entry.command) inspectCommand(entry.command, true); });
        }
      }
      for (const check of statementChecks(statement)) {
        const message = check.sensor ? sensorCodeNameIssue(check.sensor, language)
          : !isTypedCondition(check.typed ?? "") || SOURCE_KEYWORDS[language].has(codeReferenceName((check.typed ?? "").trim()))
            ? `The ${nameOf("end.until")} name '${check.typed ?? ""}' can't be written in ${language} code. Use a plain name, or a Java method's name followed by ().` : null;
        if (message) {
          issues.push(sourceIssue("sensor-reference", check.sensor?.id ?? definition.id,
            check.sensor ? `sensors.${check.sensor.id}.codeRefs.${language}` : "source", message, language));
        }
      }
    }
  }
  return issues;
}

function stringLiteral(value: string): string {
  return JSON.stringify(value).replace(/\u2028/g, "\\u2028").replace(/\u2029/g, "\\u2029");
}

/** standalone path fields accept one conservative identifier and never reinterpret authored text
 * as an arbitrary source expression. */
function executableIdentifier(value: string, language: Lang, field: string): string {
  const identifier = value.trim();
  if (!identifier || !CODE_IDENTIFIER_PATTERN.test(identifier) || SOURCE_KEYWORDS[language].has(identifier)) {
    throw new Error(`Unsafe ${field} identifier '${identifier}' for ${language} code generation`);
  }
  return identifier;
}

/** each run command's Java name and its Python and C++ name. */
const RUN_CALL: Readonly<Record<RunPhase, readonly [string, string]>> = {
  before: ["runBefore", "run_before"], during: ["run", "run"], at: ["run", "run"],
  after: ["runAfter", "run_after"], endWhen: ["endWhen", "end_when"], giveUpAfter: ["giveUpAfter", "give_up_after"],
  onFailure: ["runOnFailure", "run_on_failure"],
};

const conditionType = (language: Lang) => (language === "cpp" ? "tempo::Condition::" : "Condition.");

/** a Condition as code writes it: the argument of `run`, and of `when` for a match time. */
function conditionCode(condition: ConditionIr, language: Lang): string {
  condition = quantizeDocument(condition);
  switch (condition.kind) {
    case "progress": return `${conditionType(language)}progress(${fine(condition.fraction)})`;
    case "matchTime": return language === "java"
      ? `Condition.matchTime(${seconds(condition.seconds, language)})`
      : `${conditionType(language)}match_time(${r(condition.seconds)})`;
    case "sensor": return `${conditionType(language)}when(${sensorCondition(condition.sensor.codeRefs[language], language)})`;
  }
}

/** what `.when(...)` checks: a sensor's supplier as it is, or a match time. */
function checkCode(condition: Exclude<ConditionIr, { kind: "progress" }>, language: Lang): string {
  return condition.kind === "sensor" ? sensorCondition(condition.sensor.codeRefs[language], language) : conditionCode(condition, language);
}

/** a run's command: the command value in Java and Python; in C++ the handle robot code owns (cppCommandHandles). */
function commandHandle(entry: RunCommandIr, language: Lang): string {
  return language === "cpp" ? entry.cppHandle ?? "" : entry.command!.codeRefs[language];
}

/**
 * C++: every name the source writes for two different commands or sensors, as
 * an issue naming the first two, sensors first and then commands in the order
 * they were created. A path hook passes the first command created with its
 * alias, and a drive command its own command, each by the handle
 * cppCommandHandles gives it; a Run step calls its command's factory; a check
 * or an End when passes a sensor's name.
 */
function cppNameIssues(ir: AutoSourceUnitIr): GenerationIssue[] {
  const byAlias = new Map<string, AutoSourceUnitIr["cppCommands"][number]>();
  for (const command of ir.cppCommands) if (!byAlias.has(command.alias)) byAlias.set(command.alias, command);
  const uses: CppNameUse[] = [];
  const command = (name: string, id: string) => uses.push({ name, owner: `command:${id}` });
  // two sensors with one C++ name are one robot code name, which reads back to the first of them.
  const sensorOwner = new Map<string, string>();
  for (const entry of ir.sensors.values()) if (entry.codeRefs.cpp && !sensorOwner.has(entry.codeRefs.cpp)) sensorOwner.set(entry.codeRefs.cpp, `sensor:${entry.id}`);
  const sensor = (entry: SensorLookupEntry | undefined) => {
    if (entry?.codeRefs.cpp) uses.push({ name: entry.codeRefs.cpp, owner: sensorOwner.get(entry.codeRefs.cpp) ?? `sensor:${entry.id}` });
  };
  for (const definition of ir.definitions) {
    if (definition.kind === "composer") {
      for (const waypoint of definition.path.waypoints.slice(1)) {
        for (const alias of [...(waypoint.events ?? []).map((event) => event.name), waypoint.failCase?.command ?? "", waypoint.arriveWith?.command ?? ""]) {
          const hooked = alias.trim() ? byAlias.get(alias.trim()) : undefined;
          if (hooked?.handle) command(hooked.handle, hooked.id);
        }
        if (waypoint.untilSensor?.trim()) sensor(ir.sensors.get(waypoint.untilSensor.trim()));
      }
      continue;
    }
    for (const statement of definition.statements) {
      for (const run of statementRuns(statement)) {
        if (run.kind === "runCommand" && run.command.codeRefs.cpp) command(run.command.codeRefs.cpp, run.command.id);
        if (run.kind !== "runComposer") continue;
        for (const entry of run.commands ?? []) if (entry.command && entry.cppHandle) command(entry.cppHandle, entry.command.id);
      }
      for (const check of statementChecks(statement)) sensor(check.sensor);
    }
  }
  const labels = new Map<string, string>([
    ...[...ir.sensors.values()].map((entry) => [`sensor:${entry.id}`, entry.label] as const),
    ...ir.cppCommands.map((entry) => [`command:${entry.id}`, entry.label] as const),
  ]);
  // sensors come first in the order, so a sensor in a conflict is its first owner.
  return cppNameConflicts(uses, [...labels.keys()]).map(({ name, owners }) => {
    const [first, second] = owners.map((owner) => labels.get(owner) ?? owner);
    const [kind, id] = owners[0].split(/:(.*)/);
    const both = `are both written as \`${name}\` in C++, and robot code can declare the name once.`;
    const message = kind === "sensor"
      ? `The sensor ${first} and ${second} ${both} Rename one of them, or ${second}'s C++ factory, in Commands & Sensors.`
      : `${first} and ${second} ${both} Rename one of them, or its C++ factory, in Commands.`;
    return sourceIssue("cpp_name_conflict", id, `${kind}s.${id}.codeRefs.cpp`, message, "cpp");
  });
}

function runCommandCall(entry: RunCommandIr, language: Lang): string {
  const name = RUN_CALL[entry.phase][language === "java" ? 0 : 1];
  switch (entry.phase) {
    case "at": return `.${name}(${entry.at!.kind === "progress" ? fine(entry.at!.fraction) : conditionCode(entry.at!, language)}, ${commandHandle(entry, language)})`;
    case "during": return `.run(${fine(entry.from ?? 0)}, ${fine(entry.to ?? 1)}, ${commandHandle(entry, language)})`;
    case "endWhen": {
      const end = entry.end!;
      const ref = end.kind === "sensor" ? end.sensor.codeRefs[language] : typedConditionName(end.name, language);
      return `.${name}(${sensorCondition(ref, language)})`;
    }
    case "giveUpAfter": return `.${name}(${seconds(entry.seconds ?? 0, language)})`;
    default: return `.${name}(${commandHandle(entry, language)})`;
  }
}

/**
 * a run's commands as calls, each with its depth: the whole run's at 0, then
 * each waypoint's `.at(n)` at 0 and the commands of the drive to it at 1
 * under it.
 */
function runCommandCalls(commands: readonly RunCommandIr[] | undefined, language: Lang): { call: string; depth: number }[] {
  const calls: { call: string; depth: number }[] = [];
  let leg: number | null = null;
  for (const entry of commands ?? []) {
    if (entry.leg != null && entry.leg !== leg) {
      leg = entry.leg;
      calls.push({ call: `.at(${leg})`, depth: 0 });
    }
    const depth = entry.leg == null ? 0 : 1;
    calls.push({ call: runCommandCall(entry, language), depth });
  }
  return calls;
}

const indent = (level: number) => "    ".repeat(level);

type DriveRunIr = Extract<AutoRunIr, { kind: "runComposer" | "runTo" }>;

/**
 * whether a run is written as a `Step` chain where it is a group member or a
 * side of a check: a path run with commands of its own, as `Step.drive(path)`,
 * or a drive to a target, as `Step.to(target)`.
 */
const isStepChain = (run: AutoRunIr): run is DriveRunIr =>
  run.kind === "runTo" || (run.kind === "runComposer" && (run.commands?.length ?? 0) > 0);

/** the constant a drive-to step's saved waypoint has in the poses file, or null for a free target and for a waypoint the library lacks. */
function linkedReference(run: AutoRunIr, language: Lang, poses: PoseLibrary | undefined): string | null {
  return run.kind === "runTo" && run.code == null && run.poseId != null && poses ? poseReference(poses, run.poseId, language) : null;
}

/** the line that brings the poses file into the source, where a drive-to step names a saved waypoint and the language needs one. */
function poseImportLine(ir: AutoSourceUnitIr, language: Lang): string | null {
  const references = ir.definitions.flatMap((definition) => definition.kind === "setlist"
    ? definition.statements.flatMap((statement) => statementRuns(statement).flatMap((run) => linkedReference(run, language, ir.poses) ?? [])) : []);
  return poseImport(ir.poses, references, language);
}

/**
 * a drive-to step's target as the arguments of `to(...)`: the numbers a
 * Composer waypoint writes, the constant of the saved waypoint it follows,
 * or the name robot code has for it.
 */
function toArguments(run: Extract<AutoRunIr, { kind: "runTo" }>, language: Lang, format: SourceFormat): string {
  if (run.code != null) return `(${run.code})`;
  const waypoint = linkedReference(run, language, format.poses);
  if (waypoint != null) return `(${[waypoint, ...(run.bias ? [biasSource(run.bias, language, format)] : [])].join(", ")})`;
  const target = quantizeDocument({ x: run.x, y: run.y, heading: run.headingRad == null ? "any" as const : { fixedRad: run.headingRad } });
  return toCall(target, language, format, run.bias).slice(".to".length);
}

/**
 * a path run with its own commands, as a group member or a side of a check,
 * as lines at `level`: `Step.drive(path)`, then its commands one per line
 * under it, a waypoint's under its `.at(n)`, as a drive's are.
 */
function stepDriveLines(run: DriveRunIr, language: Lang, level: number, format: SourceFormat): string[] {
  const step = language === "cpp" ? "tempo::Step::" : "Step.";
  return [`${indent(level)}${step}${run.kind === "runTo" ? `to${toArguments(run, language, format)}` : `drive(${run.symbol})`}`,
    ...runCommandCalls(run.commands, language).map(({ call, depth }) => `${indent(level + depth + 1)}${call}`)];
}

function runExpression(run: Exclude<AutoRunIr, { kind: "runTo" }>, language: Lang): string {
  switch (run.kind) {
    case "runComposer": return run.symbol;
    case "runSetlist": return run.symbol;
    case "runCommand": return language === "cpp" ? `std::move(${run.cppResultSymbol})` : run.command.codeRefs[language];
  }
}

/** a run as the lines of a call's argument at `level`: one line, or a `Step.drive` chain. */
function argumentLines(run: AutoRunIr, language: Lang, level: number, format: SourceFormat): string[] {
  return isStepChain(run) ? stepDriveLines(run, language, level, format) : [`${indent(level)}${runExpression(run, language)}`];
}

/** whether the source passes a path run with its own commands to a group or a check. */
function usesStep(ir: AutoSourceUnitIr): boolean {
  return ir.definitions.some((definition) => definition.kind === "setlist" && definition.statements.some((statement) =>
    (statement.kind === "group" || statement.kind === "when")
    && statementRuns(statement).some(isStepChain)));
}

/**
 * a statement's lines, before the definition's indent; a continuation line
 * carries its own indent relative to the statement. A drive's commands follow
 * it one per line, a waypoint's indented under its `.at(n)`; `.otherwise` follows
 * `.when`. Each group member has its own lines for selection and diagnostics.
 * `runs` is the line span of each of statementRuns.
 */
function statementLines(statement: AutoStatementIr, language: Lang, year: WpilibYear, format: SourceFormat): { lines: string[]; runs: LineRange[] } {
  if (statement.kind === "wait") return { lines: [`.wait(${waitDuration(statement.seconds, language, year)})`], runs: [] };
  if (statement.kind === "group") {
    const members = statement.children;
    const lines = [`.${statement.groupType}(`];
    const runs: LineRange[] = [];
    members.forEach((member, index) => {
      const from = lines.length;
      lines.push(...argumentLines(member, language, 1, format));
      lines[lines.length - 1] += index === members.length - 1 ? ")" : ",";
      runs.push({ from, to: lines.length - 1 });
    });
    return { lines, runs };
  }
  if (statement.kind === "when") {
    const lines: string[] = [];
    const runs: LineRange[] = [];
    const side = (call: string, run: AutoRunIr) => {
      const from = lines.length;
      if (!isStepChain(run)) {
        lines.push(`${call}${runExpression(run, language)})`);
        runs.push({ from, to: from });
        return;
      }
      lines.push(call.trimEnd());
      lines.push(...stepDriveLines(run, language, 1, format));
      lines[lines.length - 1] += ")";
      runs.push({ from: from + 1, to: lines.length - 1 });
    };
    side(`.when(${checkCode(statement.condition, language)}, `, statement.yes);
    if (statement.no) side(".otherwise(", statement.no);
    return { lines, runs };
  }
  const head = statement.kind === "runTo" ? `.to${toArguments(statement, language, format)}`
    : `.${statement.kind === "runComposer" ? "drive" : "then"}(${statement.kind === "runComposer" ? statement.symbol : runExpression(statement, language)})`;
  const commands = statement.kind === "runComposer" || statement.kind === "runTo" ? runCommandCalls(statement.commands, language) : [];
  return { lines: [head, ...commands.map(({ call, depth }) => `${indent(depth + 1)}${call}`)], runs: [] };
}

/**
 * a wait's duration as each binding takes it: a WPILib `Time` in Java, a
 * number of seconds in Python and the season's `second_t` in C++.
 */
function waitDuration(value: number, language: Lang, year: WpilibYear): string {
  const amount = storedNumber(value, 3);
  if (language === "java") return `Seconds.of(${amount})`;
  if (language === "python") return amount;
  return `${year === "2027" ? "wpi::units" : "units"}::second_t{${amount}}`;
}

/** C++: the locals a statement's runs take, each before the statement. A run's own commands are handles robot code owns. */
function cppOccurrenceDeclarations(statement: AutoStatementIr, moves: string[]): { run: AutoRunIr; text: string }[] {
  const lines: { run: AutoRunIr; text: string }[] = [];
  for (const run of statementRuns(statement)) {
    if (run.kind === "runCommand") {
      lines.push({ run, text: `auto ${run.cppResultSymbol} = ${run.command.codeRefs.cpp}();` });
      moves.push(run.cppResultSymbol);
    }
  }
  return lines;
}

/** A Setlist definition's lines, and the node id each line span expresses. */
interface SetlistBlock {
  readonly text: string;
  readonly marks: Record<string, LineRange>;
}

interface AutoSourceBlock { text: string; authored: boolean; marks?: Record<string, LineRange> }

function autoRegions(blocks: AutoSourceBlock[], rootNodeId: string): CodeRegion[] {
  const first = blocks.findIndex((block) => block.authored);
  const last = blocks.length - 1 - blocks.slice().reverse().findIndex((block) => block.authored);
  const joined = (values: AutoSourceBlock[]) => values.map((block) => block.text).join("\n\n");
  const before = `${joined(blocks.slice(0, first))}\n\n`;
  const authoredBlocks = blocks.slice(first, last + 1);
  const text = joined(authoredBlocks);
  const afterBlocks = blocks.slice(last + 1);
  const lines: Record<string, LineRange> = {};
  let offset = 0;
  for (const block of authoredBlocks) {
    for (const [id, range] of Object.entries(block.marks ?? {})) {
      lines[id] = { from: range.from + offset, to: range.to + offset };
    }
    offset += block.text.split("\n").length + 1;
  }
  lines[rootNodeId] = { from: 0, to: text.split("\n").length - 1 };
  return [
    { kind: "scaffold", text: before },
    { kind: "authored", text, lines },
    ...(afterBlocks.length ? [{ kind: "scaffold" as const, text: `\n\n${joined(afterBlocks)}` }] : []),
  ];
}

function isIntermediateRun(run: AutoRunIr): boolean {
  return run.kind === "runSetlist" && run.definitionId.startsWith("intermediate:");
}

/**
 * marks the node a statement expresses, from `first` to `last`. Each member of
 * a group and each side of a check spans its own lines (`spans`, relative to
 * `first`), except a child that lowered to an intermediate definition: its
 * lines are in that definition. `declaration` is the first C++ occurrence line
 * of a run, if any.
 */
function markStatement(
  marks: Record<string, LineRange>,
  statement: AutoStatementIr,
  first: number,
  last: number,
  spans: readonly LineRange[],
  declaration: (run: AutoRunIr) => number | undefined = () => undefined,
): void {
  if (statement.kind === "wait") {
    marks[statement.occurrenceId] = { from: first, to: last };
  } else if (statement.kind === "group" || statement.kind === "when") {
    const runs = statementRuns(statement);
    const span = (index: number) => ({ from: first + spans[index].from, to: first + spans[index].to });
    const from = (run: AutoRunIr, index: number) => declaration(run) ?? span(index).from;
    marks[statement.occurrenceId] = { from: Math.min(first, ...runs.map(from)), to: last };
    runs.forEach((run, index) => {
      if (!isIntermediateRun(run)) marks[run.occurrenceId] = { from: from(run, index), to: span(index).to };
    });
  } else if (!isIntermediateRun(statement)) {
    marks[statement.occurrenceId] = { from: declaration(statement) ?? first, to: last };
  }
}

function emitSetlist(
  definition: SetlistDefinitionIr,
  language: Lang,
  cppMoves: string[],
  rootId: string,
  year: WpilibYear,
  chooser = true,
  format: SourceFormat = {},
): SetlistBlock {
  const marks: Record<string, LineRange> = {};
  const lines: string[] = [];
  // an intermediate is a piece of its auto, written unnamed: `Setlist.named(...)` would
  // register it with TempoAutos as an auto of its own, a choice on the dashboard chooser.
  // With the chooser off every auto is written unnamed, and robot code reaches it
  // through the field or variable that holds it.
  const unnamed = definition.intermediate || !chooser;
  if (language === "cpp") {
    lines.push(`auto ${definition.symbol} = ${unnamed ? "tempo::Setlist()" : `tempo::Setlist::named(${stringLiteral(definition.name)})`};`);
    for (const statement of definition.statements) {
      const declarations = new Map<string, number>();
      for (const { run, text } of cppOccurrenceDeclarations(statement, cppMoves)) {
        if (!declarations.has(run.occurrenceId)) declarations.set(run.occurrenceId, lines.length);
        lines.push(text);
      }
      const { lines: body, runs } = statementLines(statement, "cpp", year, format);
      const first = lines.length;
      // the statement's first call follows the Setlist's name; a later call of the
      // statement, `.otherwise(...)`, starts a line indented one level, and the
      // lines of its argument sit one level under it.
      let shift = "";
      body.forEach((text, index) => {
        if (index === 0) { lines.push(`${definition.symbol}${text}`); return; }
        if (!text.startsWith(" ")) shift = "    ";
        lines.push(`${shift}${text}`);
      });
      lines[lines.length - 1] += ";";
      markStatement(marks, statement, first, lines.length - 1, runs, (run) => declarations.get(run.occurrenceId));
    }
  } else {
    const head = unnamed ? (language === "java" ? "new Setlist()" : "Setlist()") : `Setlist.named(${stringLiteral(definition.name)})`;
    lines.push(language === "java" ? `Setlist ${definition.symbol} = ${head}` : `${definition.symbol} = (${head}`);
    for (const statement of definition.statements) {
      const { lines: body, runs } = statementLines(statement, language, year, format);
      const first = lines.length;
      body.forEach((text) => lines.push(`    ${text}`));
      markStatement(marks, statement, first, lines.length - 1, runs);
    }
    lines[lines.length - 1] += language === "java" ? ";" : ")";
  }
  // an intermediate that flattened a sequence group has no statement of its own;
  // the group is the whole definition.
  const intermediateNode = parseIntermediateDefinitionId(definition.id, rootId);
  if (intermediateNode != null && marks[intermediateNode] == null) {
    marks[intermediateNode] = { from: 0, to: lines.length - 1 };
  }
  return { text: lines.join("\n"), marks };
}

/** the comment over the bound footprints in generated source, which the auto's Code tab copies as one block. */
export const FOOTPRINTS_HEADER = "Footprints";

/**
 * the commands a source binds to their footprint (AutoSourceUnitIr.footprints)
 * that `language` passes as one object robot code holds (bindsFootprint). One
 * it cannot bind is left to its validation notice.
 */
function footprintBindings(ir: AutoSourceUnitIr, language: Lang): FootprintBindingIr[] {
  return ir.footprints.filter((binding) => bindsFootprint(binding, language) && (language !== "cpp" || binding.cppHandle));
}

/**
 * `Tempo.commands().bind(alias, command, effect)`: the command robot code
 * passes the runs, with the effect Library gives it and the extension it
 * resolves to. Footprint inference reads it as the preview's runLegExtensions
 * reads the effect: Set persists, While running lasts its command, Clear ends
 * an extension.
 */
function footprintBindCall(binding: FootprintBindingIr, language: Lang): string {
  const command = language === "cpp" ? binding.cppHandle! : binding.codeRefs[language].trim();
  const effectType = language === "cpp" ? "tempo::CommandEffect::" : "CommandEffect.";
  const effect = binding.effect.kind === "clear" ? `${effectType}clear()`
    : `${effectType}${binding.effect.kind === "set" ? "set" : language === "java" ? "whileRunning" : "while_running"}(${extensionValue(binding.effect.ext, language)})`;
  const call = `${language === "cpp" ? "tempo::Tempo::" : "Tempo."}commands().bind(${stringLiteral(binding.alias)}, ${command}, ${effect})`;
  return language === "python" ? call : `${call};`;
}

/** Editable Setlist statements remain available when a referenced path blocks export. */
export function emitAutoAuthored(ir: AutoSourceUnitIr, language: Lang, year: WpilibYear = DEFAULT_WPILIB_YEAR, chooser = true,
  format: SourceFormat = {}): CodeRegion {
  const blocks: AutoSourceBlock[] = [];
  for (const definition of ir.definitions) {
    if (definition.kind !== "setlist" || definition.id !== ir.rootDefinitionId
      && parseIntermediateDefinitionId(definition.id, ir.rootDefinitionId) == null) continue;
    blocks.push({ text: `${language === "python" ? "#" : "//"} Setlist: ${stringLiteral(definition.name)}`, authored: false });
    const block = emitSetlist(definition, language, [], ir.rootDefinitionId, year, chooser, { ...format, year, poses: ir.poses });
    blocks.push({ ...block, authored: true });
  }
  return autoRegions(blocks, ir.rootNodeId).find((region) => region.kind === "authored")!;
}

/** the wpimath geometry a Python body constructs, as one import naming only those classes. */
function pythonGeometryImport(body: string, year: WpilibYear): string | null {
  const used = ["Pose2d", "Rotation2d", "Translation2d"].filter((name) => new RegExp(`\\b${name}[.(]`).test(body));
  return used.length > 0 ? pythonWpimathImport("wpimath.geometry", used, year) : null;
}

/**
 * the source of `ir`, which buildAutoCodegenIr built for `language` or for every language.
 * `namedPaths` gives each path's Composer its name as `Composer.named(...)`, which registers the
 * path in the dashboard chooser. `format.effects` gives each path's legs the `.extension(...)`
 * its own commands' footprint effects resolve to, as the path's own code writes them.
 */
export function emitAutoCodegenIr(
  ir: AutoSourceUnitIr,
  language: Lang,
  year: WpilibYear = DEFAULT_WPILIB_YEAR,
  format: SourceFormat & { readonly effects?: EffectMap } = {},
  namedPaths = false,
): GenerationResult<GeneratedAutoSource> {
  format = { ...format, year, poses: ir.poses };
  const commandIssues = [...selectedCommandIssues(ir, language), ...(language === "cpp" ? cppNameIssues(ir) : [])];
  if (commandIssues.length > 0) return { ok: false, issues: commandIssues };
  // every refusal a path's data decides, keyed as auto validation keys it; each message
  // starts with the path's name, which tells two paths' otherwise identical waypoint
  // messages apart.
  const pathIssues = ir.definitions.flatMap((definition) => definition.kind === "composer"
    ? drivenPathChecks(definition.path, language, ir.sensors, ir.commandCalls).map((check) => ({
      ...sourceIssue(check.code, definition.id, check.path, check.message, language), key: check.key,
    })) : []);
  if (pathIssues.length > 0) return { ok: false, issues: pathIssues };
  const cppMoves: string[] = [];
  // the imports are one block: blocks are joined with a blank line, and a file
  // that opens with a blank line after every import reads as a mistake.
  const step = usesStep(ir);
  const biased = ir.definitions.some((definition) => definition.kind === "composer"
    ? definition.path.waypoints.some((_, index) => waypointBias(definition.path.waypoints, index) != null)
    : definition.statements.some((statement) => statementRuns(statement).some((run) => run.kind === "runTo" && run.bias != null && run.code == null)));
  // a turn-rate cap written in degrees per second converts through Rates.h.
  const degreeRates = format.angleUnit === "deg" && ir.definitions.some((definition) => definition.kind === "composer"
    && (definition.path.rotTargets ?? []).some((target) => turnRateOf(target) != null));
  const posesLine = poseImportLine(ir, language);
  const footprints = footprintBindings(ir, language);
  const header = language === "java" ? [
    javaStaticImport("edu.wpi.first.units.Units", "*", year),
    "import com.tempo.*;", "import com.tempo.wpi.Setlist;",
    ...(step ? ["import com.tempo.wpi.Step;"] : []),
    `import ${javaCommandName(year, format.commands)};`,
    javaImport("edu.wpi.first.math.geometry.Pose2d", year),
    javaImport("edu.wpi.first.math.geometry.Rotation2d", year),
    javaImport("edu.wpi.first.math.geometry.Translation2d", year),
    "import java.util.List;",
    ...(posesLine ? [posesLine] : []),
  ] : language === "python" ? [
    "from tempo import *", step ? "from tempo.wpi import Setlist, Step" : "from tempo.wpi import Setlist",
    ...(footprints.length > 0 ? ["from tempo.command_effect import CommandEffect"] : []),
    ...(posesLine ? [posesLine] : []),
  ] : [
    "#include <utility>", "#include <vector>",
    "#include <tempo/Composer.h>", "#include <tempo/Facade.h>", "#include <tempo/Setlist.h>",
    "#include <tempo/wpi/Setlist.h>",
    // Bias.h brings in the season's units headers, whose literals (`30_deg`,
    // `0.8_m`) a bias spells its direction and reach with.
    ...(biased ? ["#include <tempo/Bias.h>"] : []),
    ...(degreeRates ? ["#include <tempo/Rates.h>"] : []),
    ...(posesLine ? [posesLine] : []),
  ];
  // blocks are joined with one blank line. The ones the root project owns (its own
  // intermediates, then its root) are contiguous and become the authored region.
  const blocks: AutoSourceBlock[] = [{ text: [...new Set([...angleImports(language, format), ...header])].join("\n"), authored: false }];
  // a refusal the checks above do not decide still reaches here as a throw; the path
  // export returns it as a path-source-error issue, and so does this, named by the path.
  const refusedPaths: GenerationIssue[] = [];
  let bound = footprints.length === 0;
  for (const definition of ir.definitions) {
    // the footprints the Setlists' runs are planned with are bound before the first Setlist.
    if (!bound && definition.kind === "setlist") {
      blocks.push({ text: `${language === "python" ? "#" : "//"} ${FOOTPRINTS_HEADER}`, authored: false },
        { text: footprints.map((binding) => footprintBindCall(binding, language)).join("\n"), authored: false });
      bound = true;
    }
    const kindLabel = definition.kind === "composer" ? "Composer" : "Setlist";
    const comment = `${language === "python" ? "#" : "//"} ${kindLabel}: ${stringLiteral(definition.name)}`;
    blocks.push({ text: comment, authored: false });
    if (definition.kind === "composer") {
      try {
        blocks.push({ text: composerDefinitionBlock(definition.path, definition.symbol, language, format.effects ?? NO_EFFECTS, ir.commandCalls, ir.sensors, format, namedPaths).text, authored: false });
      } catch (error) {
        const message = error instanceof PathCheckError ? error.check.message : error instanceof Error ? error.message : String(error);
        refusedPaths.push(sourceIssue("path-source-error", definition.id, "source", `${definition.name}: ${message}`, language));
      }
    } else {
      const owned = definition.id === ir.rootDefinitionId
        || parseIntermediateDefinitionId(definition.id, ir.rootDefinitionId) != null;
      const block = emitSetlist(definition, language, cppMoves, ir.rootDefinitionId, year, format.chooser !== false, format);
      blocks.push({ text: block.text, authored: owned, marks: block.marks });
    }
  }
  if (refusedPaths.length > 0) return { ok: false, issues: refusedPaths };
  if (language === "python") {
    const geometry = pythonGeometryImport(blocks.slice(1).map((block) => block.text).join("\n"), year);
    if (geometry != null) blocks[0] = { ...blocks[0], text: `${blocks[0].text}\n${geometry}` };
  }
  const regions = autoRegions(blocks, ir.rootNodeId);
  const source = regions.map((region) => region.text).join("");
  if (source.length > MAX_AUTO_SOURCE_LENGTH) {
    return { ok: false, issues: [sourceIssue(
      "auto-output-limit", ir.rootDefinitionId, "source",
      `Generated source exceeds ${MAX_AUTO_SOURCE_LENGTH} characters.`, language,
    )] };
  }
  const executableSource = source.replace(/^\s*(?:\/\/|#(?!include)).*$/gm, "");
  const forbidden = SOURCE_FORBIDDEN.find((token) => executableSource.includes(token));
  if (forbidden != null) {
    return { ok: false, issues: [sourceIssue(
      "legacy-authoring-token", ir.rootDefinitionId, "source",
      `Generated source contains deleted authoring token '${forbidden}'.`, language,
    )] };
  }
  return { ok: true, value: Object.freeze({
    language, source, revisionKey: `${ir.semanticRevisionKey}|${language}|wpilib${year}${format.chooser === false ? "|unregistered" : ""}${language === "java" && year === "2027" && format.commands === "v3" ? "|commands3" : ""}`,
    cppMoveOccurrences: Object.freeze(cppMoves), regions: Object.freeze(regions),
  }) };
}

export function generateRoutineSource(
  project: AutoProject,
  language: Lang,
  lookup: AutoCodegenLookup,
  year: WpilibYear = DEFAULT_WPILIB_YEAR,
  format: SourceFormat = {},
): GenerationResult<GeneratedAutoSource> {
  if (!(["java", "python", "cpp"] as readonly string[]).includes(language)) {
    return { ok: false, issues: [sourceIssue(
      "unsupported_language", project.id, "language",
      `Unsupported code generation language '${String(language)}'.`,
    )] };
  }
  const ir = buildAutoCodegenIr(project, lookup, language);
  return ir.ok ? emitAutoCodegenIr(ir.value, language, year, format) : ir;
}

export function generateAutoCode(
  project: AutoProject,
  language: Lang,
  lookup: AutoCodegenLookup,
  year: WpilibYear = DEFAULT_WPILIB_YEAR,
  format: SourceFormat = {},
): GenerationResult<GeneratedAutoSource> {
  return generateRoutineSource(project, language, lookup, year, format);
}
