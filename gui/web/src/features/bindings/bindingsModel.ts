import type { NormalizedNamedCommand } from "../robot/robotStore";
import { quantizeDocument } from "../../units/documentPrecision";

/** the four footprint directions, in the order the editors lay them out. */
export const DIRECTIONS = [["frontM", "Front"], ["backM", "Back"], ["leftM", "Left"], ["rightM", "Right"]] as const;

/**
 * a robot-code condition that paths and autos check by name. A saved entry keeps
 * every field it was read with, so a save here does not drop what another build
 * stored on it.
 */
export interface SensorBinding {
  id: string;
  label: string;
  codeRefs: { java: string; python: string; cpp: string };
  /** the reactive-auto declaration the sensor was first migrated from, kept for recovery. */
  legacy?: { documentId: string; sensorId: string; predicate: string; unverified: true };
}

export interface WorkspaceBindings {
  version: 1;
  commands: NormalizedNamedCommand[];
  sensors: SensorBinding[];
}

export const EMPTY_WORKSPACE_BINDINGS: WorkspaceBindings = { version: 1, commands: [], sensors: [] };

export class BindingsBoundaryError extends Error {
  constructor(message: string) {
    super(message);
    this.name = "BindingsBoundaryError";
  }
}

/** descriptor inspection rejects accessors before any authored values are read. */
export function assertBindingsPlainData(raw: unknown): void {
  const pending = [{ value: raw, depth: 0 }];
  let nodes = 0;
  while (pending.length > 0) {
    const { value, depth } = pending.pop()!;
    if (++nodes > 200_000 || depth > 64) throw new BindingsBoundaryError("Bindings input exceeds its size or depth limit");
    if (value === null || typeof value === "boolean") continue;
    if (typeof value === "string") {
      if (value.length > 16_384) throw new BindingsBoundaryError("Bindings text exceeds its length limit");
      continue;
    }
    if (typeof value === "number" && Number.isFinite(value)) continue;
    if (typeof value !== "object") throw new BindingsBoundaryError("Bindings must contain plain finite JSON data");
    const array = Array.isArray(value);
    const prototype = Object.getPrototypeOf(value);
    if (array ? prototype !== Array.prototype : prototype !== Object.prototype && prototype !== null) {
      throw new BindingsBoundaryError("Bindings input has an invalid prototype");
    }
    const descriptors = Object.getOwnPropertyDescriptors(value);
    const keys = Reflect.ownKeys(descriptors);
    if (keys.length > 16_385) throw new BindingsBoundaryError("Bindings collection exceeds its size limit");
    for (const key of keys) {
      if (typeof key !== "string" || key === "__proto__" || key === "constructor" || key === "prototype") {
        throw new BindingsBoundaryError("Bindings input has an unsafe property");
      }
      const descriptor = descriptors[key];
      if (descriptor.get || descriptor.set) throw new BindingsBoundaryError("Bindings input contains an accessor");
      if (array && key === "length") continue;
      if (!descriptor.enumerable) throw new BindingsBoundaryError("Bindings input contains a hidden property");
      pending.push({ value: descriptor.value, depth: depth + 1 });
    }
    if (array && (keys.length !== value.length + 1 || keys.some(key => key !== "length" && !/^(0|[1-9][0-9]*)$/.test(String(key))))) {
      throw new BindingsBoundaryError("Bindings input contains a sparse or extended array");
    }
  }
}

function record(value: unknown, path: string): Record<string, unknown> {
  if (value === null || typeof value !== "object" || Array.isArray(value)) throw new BindingsBoundaryError(`${path} must be an object`);
  return value as Record<string, unknown>;
}

function text(value: unknown, path: string, nonempty = false): string {
  if (typeof value !== "string" || (nonempty && value.trim().length === 0)) throw new BindingsBoundaryError(`${path} must be ${nonempty ? "nonempty " : ""}text`);
  return value;
}

function refs(value: unknown, path: string): { java: string; python: string; cpp: string } {
  const raw = record(value, path);
  return { java: text(raw.java, `${path}.java`), python: text(raw.python, `${path}.python`), cpp: text(raw.cpp, `${path}.cpp`) };
}

function isRecord(value: unknown): value is Record<string, unknown> {
  return value !== null && typeof value === "object" && !Array.isArray(value);
}

function isLegacy(value: unknown): value is NonNullable<SensorBinding["legacy"]> {
  return isRecord(value) && value.unverified === true && typeof value.predicate === "string"
    && typeof value.documentId === "string" && value.documentId.trim() !== ""
    && typeof value.sensorId === "string" && value.sensorId.trim() !== "";
}

/**
 * a stored sensor, or null for an entry with no id or a label that is not text. Builds
 * without Sensors load a file whatever its sensors list holds, so a readable entry loads
 * with its id trimmed, a missing code name read as blank, and malformed migration
 * metadata dropped. Paths match a sensor by its trimmed id.
 */
function sensorOf(entry: unknown): SensorBinding | null {
  if (!isRecord(entry) || typeof entry.id !== "string" || !entry.id.trim() || typeof entry.label !== "string") return null;
  const rawRefs = isRecord(entry.codeRefs) ? entry.codeRefs : {};
  const code = (language: "java" | "python" | "cpp") => typeof rawRefs[language] === "string" ? rawRefs[language] as string : "";
  const { legacy, ...rest } = structuredClone(entry);
  return {
    ...rest,
    id: entry.id.trim(), label: entry.label,
    codeRefs: { ...structuredClone(rawRefs), java: code("java"), python: code("python"), cpp: code("cpp") },
    ...(isLegacy(legacy) ? { legacy } : {}),
  } as SensorBinding;
}

/** the stored sensors that can be read; of two whose ids trim alike, the first. */
function sensorsOf(value: unknown): SensorBinding[] {
  if (!Array.isArray(value)) return [];
  const ids = new Set<string>();
  const sensors: SensorBinding[] = [];
  for (const entry of value) {
    const sensor = sensorOf(entry);
    if (!sensor || ids.has(sensor.id)) continue;
    ids.add(sensor.id);
    sensors.push(sensor);
  }
  return sensors;
}

function uniqueIds(entries: readonly { id: string }[], path: string): void {
  const ids = new Set<string>();
  for (const entry of entries) {
    if (ids.has(entry.id)) throw new BindingsBoundaryError(`${path} contains duplicate ID '${entry.id}'`);
    ids.add(entry.id);
  }
}

export function parseWorkspaceBindings(raw: unknown): WorkspaceBindings {
  assertBindingsPlainData(raw);
  const value = record(raw, "bindings");
  if (value.version !== 1) throw new BindingsBoundaryError("Unsupported bindings version");
  if (!Array.isArray(value.commands)) throw new BindingsBoundaryError("Bindings commands must be a list");
  const commands = value.commands.map((entry, index): NormalizedNamedCommand => {
    const path = `commands[${index}]`, command = record(entry, path);
    const effect = record(command.effect, `${path}.effect`);
    if (!["none", "set", "clear", "transient"].includes(String(effect.kind))) throw new BindingsBoundaryError(`${path} has an invalid effect`);
    if (effect.kind === "set" || effect.kind === "transient") {
      const target = record(effect.target, `${path}.effect.target`);
      if (Object.hasOwn(target, "ref") === Object.hasOwn(target, "inline")) throw new BindingsBoundaryError(`${path} needs exactly one effect target`);
      if (Object.hasOwn(target, "ref")) text(target.ref, `${path}.effect.target.ref`, true);
      else {
        const inline = record(target.inline, `${path}.effect.target.inline`);
        for (const side of ["frontM", "backM", "leftM", "rightM"]) {
          if (typeof inline[side] !== "number" || (inline[side] as number) < 0) throw new BindingsBoundaryError(`${path} has an invalid extension`);
        }
      }
    } else if (effect.target !== undefined) throw new BindingsBoundaryError(`${path} has an unexpected effect target`);
    if (!["none", "drivetrain", "unknown"].includes(String(command.driveOwnership))) throw new BindingsBoundaryError(`${path} has invalid drive ownership`);
    // bindings saved before commands had a preview estimate have none; their steps keep their own.
    const estimate = command.previewEstimateS;
    if (estimate !== undefined && (typeof estimate !== "number" || !Number.isFinite(estimate) || estimate < 0)) {
      throw new BindingsBoundaryError(`${path} has an invalid preview estimate`);
    }
    return {
      id: text(command.id, `${path}.id`, true), label: text(command.label, `${path}.label`),
      ...(command.name === undefined ? {} : { name: text(command.name, `${path}.name`) }),
      effect: structuredClone(effect) as unknown as NormalizedNamedCommand["effect"],
      codeRefs: refs(command.codeRefs, `${path}.codeRefs`),
      driveOwnership: command.driveOwnership as NormalizedNamedCommand["driveOwnership"],
      ...(estimate === undefined ? {} : { previewEstimateS: estimate }),
    };
  });
  uniqueIds(commands, "Commands");
  return quantizeDocument({ version: 1, commands, sensors: sensorsOf(value.sensors) });
}
