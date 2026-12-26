import { QuantityError, joinQuantityText, measurement, quantityText, storedNumber, type QuantityText } from "../../units/measurements";
// the refusals of the path emitter that the path's own data decides: field values it
// will not write, names code cannot use, crossing depths, limits, the sensor each leg
// ends early on, and the game pack ids and regions the robot refuses to build. The
// emitter runs these first and throws the first; auto validation lists them on the step
// that drives the path; the path editor lists them as the path's issues. A check's key
// names the path, the check and its place, so a view that hears of one problem from
// two of these lists it once.
import { nameOf } from "../../vocabulary/names";
import type { PathProject } from "../../workspace/projectStore";
import { SOURCE_KEYWORDS } from "../../code/codeName";
import { PLAIN_NAME_RULE, languageLabel, type CommandCodeLanguage } from "../bindings/commandLookup";
import { commandCallFor, type CommandCallMap } from "../bindings/extensionResolve";
import { SPEED_LEVELS } from "./speedLevels";
import { SensorCodeNameError, isTypedCondition, pathSensorIssues, type SensorLookup } from "../bindings/sensorLookup";
import { CODE_IDENTIFIER_PATTERN, codeReferenceName } from "../robot/robotStore";
import { pathCrossingDepthIssues } from "./crossingDepth";
import { pathLimitsProblem } from "./pathLimitIssues";
import { standardControlIssue } from "./standardControl";
import { offFieldAxis, offFieldReason, routeFieldBounds } from "./fieldBounds";
import { selectActivePack, usePackStore, type GamePack } from "../packs/packStore";
import { resolvedPackShapes } from "../packs/resolveShapes";
import type { AvoidZoneSpec } from "../../code/codegen";

/** speed levels, the `Speed` enum's own names. */
export const SEGMENT_PRESETS: ReadonlySet<string> = new Set(SPEED_LEVELS);

const LANGUAGES = ["java", "python", "cpp"] as const;

export interface PathCheck {
  readonly code: "invalid-path-data" | "invalid-crossing-depth" | "invalid-crossing-target" | "invalid-keep-in"
    | "invalid-path-limits" | "unsafe-name" | "sensor-reference" | "off-field" | "cpp-name-conflict"
    | "unknown-pack-element" | "invalid-region" | "stop-command";
  /** the field the problem is in; a sensor's code name opens Sensors. */
  readonly path: string;
  readonly message: QuantityText;
  /** the problem in a few words, for a list beside the field that shows the message: "off the field". */
  readonly brief?: string;
  /** set when the problem stops only this language's code; absent when it stops every language's. */
  readonly language?: CommandCodeLanguage;
  /** the waypoint the problem sits on, when it sits on one. */
  readonly waypoint?: number;
  /** the path, the check and its place: one key for one problem, whoever reports it. */
  readonly key: string;
}

/** the emitter's refusal, as the check that makes it. */
export class PathCheckError extends QuantityError {
  constructor(readonly check: PathCheck) {
    super(check.message, "Path is off the field.");
    this.name = "PathCheckError";
  }
}

const TYPED_CONDITION_RULE = "Use a plain name, or a Java method's name followed by ().";

/** what a pack element is to the code that names it: an avoid zone is a region with `effect = "avoid"`. */
export type PackElementKind = "obstacle" | "terrain" | "region" | "avoid";
const KIND_NAME: Record<PackElementKind, string> = { obstacle: "an obstacle", terrain: "terrain", region: "a region", avoid: "an avoid zone" };

const elementCache = new WeakMap<GamePack, ReadonlyMap<string, ReadonlySet<PackElementKind>>>();

/**
 * each id in the active game pack with the kinds of element it names, the
 * red copies and `mirrorH` copies the core derives included; null with no
 * active pack or one the editor cannot read, when no reference can be judged.
 */
export function activePackElements(): ReadonlyMap<string, ReadonlySet<PackElementKind>> | null {
  const pack = selectActivePack(usePackStore.getState());
  if (!pack) return null;
  const cached = elementCache.get(pack);
  if (cached) return cached;
  const elements = new Map<string, Set<PackElementKind>>();
  for (const shape of resolvedPackShapes(pack)) {
    const kind: PackElementKind = shape.bucket === "region" && shape.region?.effect === "avoid" ? "avoid" : shape.bucket;
    (elements.get(shape.id) ?? elements.set(shape.id, new Set()).get(shape.id)!).add(kind);
  }
  elementCache.set(pack, elements);
  return elements;
}

/** an id the robot refuses to find: `kinds` names what the pack has under it, if anything. */
const missingElement = (id: string, kinds: ReadonlySet<PackElementKind> | undefined, wanted: "field element" | "terrain" | "region without an effect") => kinds
  ? `"${id}" in the active game pack is ${KIND_NAME[[...kinds][0]]}, not ${wanted === "terrain" ? wanted : `a ${wanted}`}.`
  : `The active game pack has no ${wanted} "${id}".`;

/**
 * why the robot refuses a rectangle, circle or square as the code writes it,
 * rounded to the 3 decimals it prints: Region needs each minimum below its
 * maximum, and a positive radius or side. Null when it takes the shape.
 */
function regionProblem(region: Exclude<AvoidZoneSpec, { kind: "zone" }>): QuantityText | null {
  const printed = (value: number) => Number(storedNumber(value, 3));
  const length = (value: number) => measurement(printed(value), "m");
  if (region.kind === "rect") {
    for (const axis of ["X", "Y"] as const) {
      const min = region[`min${axis}`], max = region[`max${axis}`];
      if (!(printed(min) < printed(max))) {
        return quantityText`its minimum ${axis} (${length(min)}) must be less than its maximum ${axis} (${length(max)}).`;
      }
    }
    return null;
  }
  const size = region.kind === "circle" ? region.r : region.side;
  return printed(size) > 0 ? null : quantityText`its ${region.kind === "circle" ? "radius" : "side length"} (${length(size)}) must be more than zero.`;
}

/**
 * a name the emitter writes into code. Whether it can be written may differ by language:
 * a reserved word in one, or a command written as its method call in another. A name
 * no language can write stops every language; otherwise the problem belongs to
 * `language` alone, when that language is one that cannot write it.
 */
function nameCheck(
  pathId: string, index: number, field: string, place: string, name: string, language: CommandCodeLanguage,
  writes: (language: CommandCodeLanguage) => boolean, wellFormed: boolean, rule: string,
): PathCheck[] {
  const failing = LANGUAGES.filter((candidate) => !writes(candidate));
  if (!failing.includes(language)) return [];
  const base = `Waypoint ${index}: Unsafe ${field} identifier '${name}'`;
  if (failing.length === LANGUAGES.length) {
    const reason = wellFormed ? "It is a reserved word in Java, Python and C++." : rule;
    return [{ code: "unsafe-name", path: place, message: `${base}. ${reason}`, waypoint: index, key: [pathId, "unsafe-name", place].join("\u0000") }];
  }
  const reason = wellFormed ? `It is a reserved word in ${languageLabel(language)}.` : rule;
  return [{
    code: "unsafe-name", path: place, message: `${base} for ${languageLabel(language)} code generation. ${reason}`,
    language, waypoint: index, key: [pathId, "unsafe-name", place, language].join("\u0000"),
  }];
}

/**
 * A hook without a matching entry in Commands emits its literal name. In C++,
 * that name must not match an existing command handle, factory or sensor.
 * Matching a handle would run that command, unlike Java, Python and the editor.
 * Matching a factory or sensor would create conflicting declarations.
 */
function cppHookCheck(pathId: string, index: number, field: string, place: string, name: string, calls: CommandCallMap): PathCheck[] {
  const names = calls.names;
  const owner = name && names && !names.aliases.has(name) ? names.cpp.get(name) : undefined;
  if (!owner) return [];
  const what = owner.kind === "handle" ? `the name C++ passes ${owner.label} by`
    : owner.kind === "factory" ? `the C++ factory of ${owner.label}` : `the C++ name of the sensor ${owner.label}`;
  const fix = owner.kind === "handle" ? `Pick ${owner.label} for it, or rename it.` : "Rename it.";
  return [{
    code: "cpp-name-conflict", path: place, language: "cpp", waypoint: index,
    message: `Waypoint ${index}: The ${field} '${name}' is not a command in Commands, and it is ${what}. ${fix}`,
    key: [pathId, "cpp-name-conflict", place].join("\u0000"),
  }];
}

/** every refusal the path's data decides for `language`, in the order the emitter meets them. */
export function pathChecks(path: PathProject, language: CommandCodeLanguage, sensors: SensorLookup, calls: CommandCallMap): PathCheck[] {
  const checks: PathCheck[] = [];
  const key = (...parts: (string | number)[]) => [path.id, ...parts].join("\u0000");
  const data = (place: string, message: string, waypoint?: number) => checks.push({
    code: "invalid-path-data", path: place, message, key: key("invalid-path-data", place), ...(waypoint === undefined ? {} : { waypoint }),
  });
  if (path.resetOdometry !== undefined && typeof path.resetOdometry !== "boolean") {
    data("resetOdometry", "Path resetOdometry must be boolean before source generation");
  }
  if (path.origin !== undefined && !["blue", "red", "neutral"].includes(path.origin)) {
    data("origin", "Path origin is invalid before source generation");
  }
  path.waypoints.forEach((waypoint, index) => {
    const control = standardControlIssue(waypoint);
    if (control) data(`waypoints.${index}.follow`, `Waypoint ${index}: ${control}`, index);
    if (waypoint.preset !== undefined && waypoint.preset !== null && !SEGMENT_PRESETS.has(waypoint.preset)) {
      data(`waypoints.${index}.preset`, `Waypoint ${index} preset is invalid`, index);
    }
    if (waypoint.curve !== undefined && waypoint.curve !== "smooth" && waypoint.curve !== "straight") {
      data(`waypoints.${index}.curve`, `Waypoint ${index} curve is invalid`, index);
    }
  });
  // every coordinate a route is authored with stays on the field, as each binding checks it.
  const bounds = routeFieldBounds(path);
  const offField = (place: string, name: string, x: number, y: number, waypoint: number) => {
    const off = offFieldAxis(x, y, bounds);
    if (off) checks.push({ code: "off-field", path: place, message: quantityText`${name} ${offFieldReason(off, bounds)}`, brief: "off the field",
      waypoint, key: key("off-field", place) });
  };
  path.waypoints.forEach((waypoint, index) => {
    offField(`waypoints.${index}`, index === 0 ? "The start pose" : `Waypoint ${index}`, waypoint.x, waypoint.y, index);
  });
  for (const issue of pathCrossingDepthIssues(path)) {
    checks.push({ code: "invalid-crossing-depth", path: issue.path, message: issue.message, waypoint: Number(issue.path.split(".")[1]),
      key: key("invalid-crossing-depth", issue.path) });
  }
  const limits = pathLimitsProblem(path);
  if (limits) {
    checks.push({ code: "invalid-path-limits", path: "limits", message: limits.message, key: key("invalid-path-limits"),
      ...(limits.waypoint === undefined ? {} : { waypoint: limits.waypoint }) });
  }
  // every pack element and region the code names; the robot refuses an id its pack does not have, and a
  // region it cannot build, when the route is built at startup.
  const elements = activePackElements();
  const element = (place: string, message: string, waypoint?: number) => checks.push({
    code: "unknown-pack-element", path: place, message, key: key("unknown-pack-element", place), ...(waypoint === undefined ? {} : { waypoint }),
  });
  const region = (place: string, message: QuantityText, waypoint?: number) => checks.push({
    code: "invalid-region", path: place, message, key: key("invalid-region", place), ...(waypoint === undefined ? {} : { waypoint }),
  });
  (path.avoidZones ?? []).forEach((zone, zoneIndex) => {
    const place = `avoidZones.${zoneIndex}`;
    if (zone.kind === "zone") {
      if (elements && !elements.has(zone.id)) element(place, `Avoid zone ${zoneIndex + 1}: ${missingElement(zone.id, undefined, "field element")}`);
      return;
    }
    const problem = regionProblem(zone);
    if (problem) region(place, joinQuantityText([`Avoid zone ${zoneIndex + 1} (${zone.kind === "rect" ? "rectangle" : zone.kind})`, problem], ": "));
  });

  // leg options: the emitter writes them for every waypoint after the start.
  const sensorIssues = new Map(pathSensorIssues(path, language, sensors).map((entry) => [entry.index, entry]));
  path.waypoints.forEach((waypoint, index) => {
    if (index === 0) return;
    if (waypoint.keepIn?.kind === "near") {
      checks.push({
        code: "invalid-keep-in", path: `waypoints.${index}.keepIn`, waypoint: index, key: key("invalid-keep-in", index),
        message: `Waypoint ${index}: ${nameOf("zone.keepIn")} 'near zone' has no Composer call: stayWithin takes a zone or a region. `
          + "Use 'inside zone', or describe the area as a rectangle or circle.",
      });
    } else if (waypoint.keepIn?.kind === "zone") {
      if (elements && !elements.has(waypoint.keepIn.id)) {
        element(`waypoints.${index}.keepIn`, `Waypoint ${index}: ${nameOf("zone.keepIn")}: ${missingElement(waypoint.keepIn.id, undefined, "field element")}`, index);
      }
    } else if (waypoint.keepIn) {
      const problem = regionProblem(waypoint.keepIn);
      if (problem) region(`waypoints.${index}.keepIn`, joinQuantityText([`Waypoint ${index}: ${nameOf("zone.keepIn")} ${waypoint.keepIn.kind === "rect" ? "rectangle" : "circle"}`, problem], ", "), index);
    }
    const command = (field: string, place: string, name: string) => {
      const value = name.trim();
      const plain = (candidate: CommandCodeLanguage) => CODE_IDENTIFIER_PATTERN.test(value) && !SOURCE_KEYWORDS[candidate].has(value);
      checks.push(...nameCheck(path.id, index, field, place, value, language,
        (candidate) => commandCallFor(calls, value, candidate) !== undefined || plain(candidate),
        CODE_IDENTIFIER_PATTERN.test(value), PLAIN_NAME_RULE));
      if (language === "cpp") checks.push(...cppHookCheck(path.id, index, field, place, value, calls));
    };
    (waypoint.events ?? []).forEach((event, eventIndex) => {
      if (event.name.trim()) command("event command", `waypoints.${index}.events.${eventIndex}.name`, event.name);
      // no binding's `run` takes a command to run as a window stops.
      if (event.phase === "during" && event.onEnd != null) {
        const place = `waypoints.${index}.events.${eventIndex}.onEnd`;
        checks.push({ code: "stop-command", path: place, waypoint: index, key: key("stop-command", place),
          message: `Waypoint ${index}: Code can't run '${event.onEnd}' as '${event.name}' stops. Delete '${event.name}' and add it again, then add '${event.onEnd}' as its own command at ${Math.round((event.to ?? 1) * 100)}% of the way.` });
      }
      // Condition.passed takes any element; entered, exited and inside see only regions with no effect.
      const condition = event.condition;
      if (!elements || !event.name.trim() || event.phase !== "at" || !condition
        || !["passed", "entered", "exited", "inside"].includes(condition.kind)) return;
      const id = condition.name ?? "";
      const kinds = elements.get(id);
      const wanted = condition.kind === "passed" ? "field element" : "region without an effect";
      if (condition.kind === "passed" ? !kinds : !kinds?.has("region")) {
        element(`waypoints.${index}.events.${eventIndex}.condition`,
          `Waypoint ${index}: The event command's condition ${condition.kind}("${id}") can never fire. ${missingElement(id, kinds, wanted)}`, index);
      }
    });
    if (waypoint.failCase?.command.trim()) command("fail-case command", `waypoints.${index}.failCase.command`, waypoint.failCase.command);
    if (waypoint.arriveWith?.command.trim()) command("arrive-with command", `waypoints.${index}.arriveWith.command`, waypoint.arriveWith.command);
    const sensor = sensorIssues.get(index);
    if (sensor) {
      checks.push(sensor.issue instanceof SensorCodeNameError
        ? { code: "sensor-reference", language, path: `sensors.${sensor.sensorId}.codeRefs.${language}`, message: sensor.issue.message,
          waypoint: index, key: key("sensor-reference", index, language) }
        : { code: "sensor-reference", path: `waypoints.${index}.untilSensor`, message: sensor.issue.message,
          waypoint: index, key: key("sensor-reference", index) });
    } else if (!waypoint.untilSensor?.trim() && waypoint.until?.trim()) {
      const typed = waypoint.until.trim();
      checks.push(...nameCheck(path.id, index, "end-when predicate", `waypoints.${index}.until`, typed, language,
        (candidate) => isTypedCondition(typed) && !SOURCE_KEYWORDS[candidate].has(codeReferenceName(typed)),
        isTypedCondition(typed), TYPED_CONDITION_RULE));
    }
    (waypoint.crossings ?? []).forEach((crossing, crossingIndex) => {
      const id = crossing.terrainId.trim();
      if (!id && crossing.target) {
        checks.push({
          code: "invalid-crossing-target", path: `waypoints.${index}.crossings.${crossingIndex}.terrainId`, waypoint: index,
          message: `Waypoint ${index} crossing ${crossingIndex + 1}: A crossing target requires a terrain id.`,
          key: key("invalid-crossing-target", index, crossingIndex),
        });
      } else if (id && elements && !elements.get(id)?.has("terrain")) {
        element(`waypoints.${index}.crossings.${crossingIndex}.terrainId`,
          `Waypoint ${index} crossing ${crossingIndex + 1}: ${missingElement(id, elements.get(id), "terrain")}`, index);
      }
    });
  });
  return checks;
}

/** `pathChecks` for a path an auto drives: each message starts with the path's name, which
 *  tells two paths' otherwise identical waypoint messages apart. */
export function drivenPathChecks(path: PathProject, language: CommandCodeLanguage, sensors: SensorLookup, calls: CommandCallMap): PathCheck[] {
  return pathChecks(path, language, sensors, calls).map((check) => ({ ...check, message: joinQuantityText([path.name, check.message], ": ") }));
}
