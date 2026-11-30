import { nameOf } from "../../vocabulary/names";
import { CODE_IDENTIFIER_PATTERN, codeReferenceName, isCodeCall, isCodeReference } from "../robot/robotStore";
import type { Waypoint } from "../paths/pathEditorStore";
import type { PathProject } from "../../workspace/projectStore";
import { SOURCE_KEYWORDS } from "../../code/codeName";
import type { SensorBinding } from "./bindingsModel";
import { codeReferenceRule, languageLabel, type CommandCodeLanguage } from "./commandLookup";

/** a sensor as code generation reads it: its label for messages and its code name per language. */
export interface SensorLookupEntry {
  readonly id: string;
  readonly label: string;
  readonly codeRefs: Readonly<{ java: string; python: string; cpp: string }>;
}

/** the sensors paths and autos check, by id. */
export type SensorLookup = ReadonlyMap<string, SensorLookupEntry>;

export const NO_SENSORS: SensorLookup = new Map();

export function buildSensorLookup(sensors: readonly SensorBinding[]): SensorLookup {
  const byId = new Map<string, SensorLookupEntry>();
  for (const sensor of sensors) {
    if (byId.has(sensor.id)) continue;
    const { java, python, cpp } = sensor.codeRefs;
    byId.set(sensor.id, Object.freeze({ id: sensor.id, label: sensor.label, codeRefs: Object.freeze({ java, python, cpp }) }));
  }
  return byId;
}

/** the first sensor whose code name in `language` is `ref`, for reading code back. */
export function sensorWithCodeName(lookup: SensorLookup, ref: string, language: CommandCodeLanguage): SensorLookupEntry | undefined {
  const wanted = ref.trim();
  if (!wanted) return undefined;
  for (const sensor of lookup.values()) if (sensor.codeRefs[language] === wanted) return sensor;
  return undefined;
}

/** a sensor's name for messages: its label, or its id when the label is blank. */
export function sensorName(sensor: Pick<SensorLookupEntry, "id" | "label">): string {
  return sensor.label.trim() || sensor.id;
}

/** why `sensor` cannot be written in `language`, or null when its code name is usable. */
export function sensorCodeNameIssue(sensor: SensorLookupEntry, language: CommandCodeLanguage): string | null {
  const ref = sensor.codeRefs[language];
  const name = sensorName(sensor);
  const lang = languageLabel(language);
  if (!ref) return `The sensor ${name} has no ${lang} code name. Set it in Sensors to export ${lang} code.`;
  if (!isCodeReference(ref, language, "sensor")) {
    return `The sensor ${name} has a ${lang} code name that isn't usable. ${codeReferenceRule(language, "sensor")} Fix it in Sensors.`;
  }
  if (SOURCE_KEYWORDS[language].has(codeReferenceName(ref))) {
    return `The sensor ${name} has a ${lang} code name that is a reserved word. Fix it in Sensors.`;
  }
  return null;
}

/** the condition generated code passes for a sensor code name: the supplier as named, or,
 *  for a Java sensor method, a lambda that calls it. */
export function sensorCondition(ref: string, language: CommandCodeLanguage): string {
  return language === "java" && isCodeCall(ref) ? `() -> ${ref}` : ref;
}

/** the code name a typed End when writes in `language`. A typed name is one spelling for
 *  every language, the way a sensor's Java code name is spelled: a plain name, or a
 *  method's name() that Java calls through a lambda. Python and C++ pass the function or
 *  variable itself, so they write the name without its (). */
export function typedConditionName(until: string, language: CommandCodeLanguage): string {
  const name = until.trim();
  return language === "java" ? name : codeReferenceName(name);
}

/** whether a typed End when can be written: a plain name or a method's name(). Neither
 *  form has a length limit of its own; a stored path bounds all its text. */
export function isTypedCondition(until: string): boolean {
  const name = until.trim();
  return CODE_IDENTIFIER_PATTERN.test(name.endsWith("()") ? name.slice(0, -2) : name);
}

/** every identifier the sensors a path checks put into generated code, across languages. */
export function sensorCodeIdentifiers(lookup: SensorLookup, ids: Iterable<string>): string[] {
  const out: string[] = [];
  for (const id of ids) {
    const sensor = lookup.get(id);
    if (!sensor) continue;
    for (const ref of Object.values(sensor.codeRefs)) if (ref) out.push(codeReferenceName(ref));
  }
  return out;
}

/** a sensor that cannot be written in one language. Other languages may still export. */
export class SensorCodeNameError extends Error {
  constructor(message: string, readonly language: CommandCodeLanguage) {
    super(message);
    this.name = "SensorCodeNameError";
  }
}

/** why leg `index` cannot end early on its sensor in `language`, or null when it can, or
 *  when it ends on a typed code name or on nothing. A code name problem belongs to one
 *  language; a sensor missing from Sensors to all of them. */
export function endConditionIssue(
  w: Pick<Waypoint, "untilSensor">, index: number, language: CommandCodeLanguage, sensors: SensorLookup,
): Error | null {
  const id = w.untilSensor?.trim();
  if (!id) return null;
  const sensor = sensors.get(id);
  if (!sensor) return new Error(`Waypoint ${index} ends early on a sensor that is not in Sensors. Pick a sensor for ${nameOf("end.until")}, or remove the condition.`);
  const issue = sensorCodeNameIssue(sensor, language);
  return issue ? new SensorCodeNameError(`Waypoint ${index}: ${issue}`, language) : null;
}

/** each leg of `path` whose sensor cannot be written in `language`. */
export function pathSensorIssues(
  path: Pick<PathProject, "waypoints">, language: CommandCodeLanguage, sensors: SensorLookup,
): { index: number; sensorId: string; issue: Error }[] {
  return path.waypoints.flatMap((w, index) => {
    const issue = index === 0 ? null : endConditionIssue(w, index, language, sensors);
    return issue ? [{ index, sensorId: w.untilSensor!.trim(), issue }] : [];
  });
}
