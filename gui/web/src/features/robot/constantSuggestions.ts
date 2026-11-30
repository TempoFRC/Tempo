import { readPreference, writePreference } from "../../workspace/preferences";
import { ROBOT_CONSTANT_FIELDS, type RobotConstantField } from "./constantBindings";
import type { RobotConstantCatalog } from "./constantCatalog";
import { isHolonomic, type RobotConfig } from "./robotStore";

/** a source unit a raw number can be read in, and its factor to the SI unit. */
export interface SourceUnit { value: string; factor: number }

export const SOURCE_UNITS: Record<string, SourceUnit[]> = {
  kg: [{ value: "kg", factor: 1 }, { value: "lb", factor: 0.45359237 }],
  m: [{ value: "m", factor: 1 }, { value: "in", factor: 0.0254 }, { value: "ft", factor: 0.3048 }, { value: "mm", factor: 0.001 }],
  "m/s": [{ value: "m/s", factor: 1 }, { value: "ft/s", factor: 0.3048 }],
  "rad/s": [{ value: "rad/s", factor: 1 }, { value: "deg/s", factor: Math.PI / 180 }],
  "rad/s²": [{ value: "rad/s²", factor: 1 }, { value: "deg/s²", factor: Math.PI / 180 }],
};

export const normalizedUnit = (unit: string) => unit.replaceAll("^2", "²").replaceAll("*", "·");

/** the words of a Java name: camelCase, snake_case and digits split, lowercased, a leading `k` dropped. */
export function nameWords(name: string): string[] {
  const words = name.replace(/([a-z0-9])([A-Z])/g, "$1 $2").replace(/([A-Z]+)([A-Z][a-z])/g, "$1 $2")
    .replace(/([a-zA-Z])(\d)/g, "$1 $2").replace(/(\d)([a-zA-Z])/g, "$1 $2")
    .split(/[^A-Za-z0-9]+/).filter(Boolean).map((word) => word.toLowerCase());
  return words[0] === "k" ? words.slice(1) : words;
}

/** unit words a raw number's name can carry, by the source unit they mean. */
const UNIT_WORDS: Record<string, string[]> = {
  in: ["in", "inch", "inches"], ft: ["ft", "feet", "foot"], mm: ["mm", "millimeters", "millimetres"], m: ["m", "meter", "meters", "metre", "metres"],
  lb: ["lb", "lbs", "pound", "pounds"], kg: ["kg", "kilogram", "kilograms", "kilo", "kilos"],
  "m/s": ["mps"], "ft/s": ["fps"],
};
const UNIT_NAMES: Record<string, string> = { in: "inches", ft: "feet", mm: "millimeters", m: "meters", lb: "pounds", kg: "kilograms", "m/s": "meters per second", "ft/s": "feet per second" };

/**
 * The words that name each property, as alternatives: a constant matches when
 * every word of one alternative is in its name. `avoid` words belong to other
 * mechanisms or other module parts.
 */
const MATCHES: Record<string, { any: string[][]; avoid?: string[] }> = {
  mass: { any: [["robot", "mass"], ["robot", "weight"], ["mass"]], avoid: ["arm", "elevator", "wheel", "module", "intake", "shooter", "piece"] },
  frameLength: { any: [["robot", "length"], ["frame", "length"], ["chassis", "length"]], avoid: ["bumper", "wheel", "track", "arm"] },
  frameWidth: { any: [["robot", "width"], ["frame", "width"], ["chassis", "width"]], avoid: ["bumper", "wheel", "track", "arm"] },
  bumperFront: { any: [["bumper", "front"], ["bumper", "thickness"]] },
  bumperBack: { any: [["bumper", "back"], ["bumper", "thickness"]] },
  bumperLeft: { any: [["bumper", "left"], ["bumper", "thickness"]] },
  bumperRight: { any: [["bumper", "right"], ["bumper", "thickness"]] },
  cof: { any: [["wheel", "cof"], ["cof"], ["coefficient", "friction"]] },
  slip: { any: [["drive", "stator"], ["slip", "current"], ["drive", "current", "limit"]], avoid: ["steer", "turn", "azimuth", "angle", "supply"] },
  supplyCurrentLimit: { any: [["drive", "supply"], ["supply", "current"]], avoid: ["steer", "turn", "azimuth", "angle", "stator"] },
  driveSpeedAt12V: { any: [["speed", "12"], ["speed", "volts"], ["max", "speed"], ["free", "speed"]], avoid: ["angular", "turn", "steer", "rotation", "rotational", "azimuth"] },
  gearing: { any: [["drive", "gear", "ratio"], ["drive", "ratio"], ["drive", "reduction"]], avoid: ["steer", "turn", "azimuth", "couple", "angle"] },
  wheelRadius: { any: [["wheel", "radius"]] },
  trackWidth: { any: [["track", "width"]] },
  momentOfInertiaKgM2: { any: [["robot", "moi"], ["moment", "inertia"]], avoid: ["steer", "arm", "wheel", "module"] },
  maxAngularVelocityRadS: { any: [["max", "angular", "velocity"], ["max", "angular", "speed"]] },
  maxAngularAccelerationRadS2: { any: [["max", "angular", "acceleration"]] },
};

export interface ConstantSuggestion {
  field: RobotConstantField;
  /** the source constant's short name: its class, nested classes and field. */
  name: string;
  /** the binding's expression, the source unit's factor applied; undefined for a private constant. */
  expression?: string;
  /** the SI value the binding takes. */
  value: number;
  /** the value as the source states it, and in which unit. */
  sourceValue: number;
  sourceUnit: string;
  /** why it matched: the name's words and the unit. */
  reason: string;
  /** set for a constant generated code cannot reference. */
  private?: boolean;
}

/** properties that apply to the robot's drivetrain. */
function applies(field: RobotConstantField, cfg: RobotConfig): boolean {
  if (field.key === "trackWidth") return cfg.drivetrainType === "differential";
  if (field.key === "supplyCurrentLimit") return cfg.drivetrainType === "swerve";
  if (field.key === "gearing" || field.key === "wheelRadius") return cfg.drivetrainType !== "differential";
  if (field.key.startsWith("maxAngular") || field.key === "momentOfInertiaKgM2") return isHolonomic(cfg.drivetrainType);
  return true;
}

/**
 * the source unit a constant states its value in, and that unit's name when
 * the constant's own name gave it. A raw number's unit is the last word of its
 * name (`wheelRadiusInches`), so `frameLengthInFeet` reads as feet, not inches.
 */
function sourceUnitOf(field: RobotConstantField, words: readonly string[], unit: string | undefined): { unit: SourceUnit; word?: string } | null {
  if (unit) return normalizedUnit(unit) === field.unit ? { unit: { value: field.unit, factor: 1 } } : null;
  const choices = SOURCE_UNITS[field.unit];
  if (!choices) return { unit: { value: field.unit, factor: 1 } };
  const last = words.at(-1) ?? "";
  const choice = choices.find((entry) => (UNIT_WORDS[entry.value] ?? []).includes(last));
  return choice ? { unit: choice, word: UNIT_NAMES[choice.value] } : null;
}

/**
 * The best constant for each property that has no binding, matched by the
 * words of its name and its unit. A raw number's unit has to be in its name
 * (`wheelRadiusInches`), since the value alone cannot say. `skipped` holds
 * the `property|constant` pairs the user turned down. Private constants are
 * listed too, marked: generated code cannot reference them.
 */
export function suggestConstants(catalog: Pick<RobotConstantCatalog, "constants" | "privateConstants">, cfg: RobotConfig,
  skipped: ReadonlySet<string> = new Set()): ConstantSuggestion[] {
  const bound = cfg.constantBindings ?? {};
  const candidates = [
    ...catalog.constants.filter((entry) => entry.value !== undefined).map((entry) => ({ ...entry, private: false })),
    ...(catalog.privateConstants ?? []).map((entry) => ({ ...entry, expression: undefined, private: true })),
  ];
  const out: ConstantSuggestion[] = [];
  for (const field of ROBOT_CONSTANT_FIELDS) {
    const rule = MATCHES[field.key];
    if (!rule || bound[field.key] || !applies(field, cfg)) continue;
    let best: (ConstantSuggestion & { score: number }) | null = null;
    for (const candidate of candidates) {
      const name = candidate.name;
      if (skipped.has(skipKey(field.key, name))) continue;
      const words = nameWords(candidate.name.split(/\.|::/).at(-1)!);
      const context = nameWords(candidate.name);
      if (rule.avoid?.some((word) => context.includes(word))) continue;
      const match = rule.any.find((group) => group.every((word) => context.includes(word)));
      if (!match) continue;
      const source = sourceUnitOf(field, words, candidate.unit);
      if (!source) continue;
      const value = candidate.value! * source.unit.factor;
      if (!field.accepts(value)) continue;
      // longer matches are more specific; a public constant beats a private one.
      const score = match.length * 10 + (candidate.private ? 0 : 5) - words.length;
      if (best && best.score >= score) continue;
      const expression = candidate.private ? undefined
        : source.unit.factor === 1 ? candidate.expression : `(${candidate.expression} * ${source.unit.factor})`;
      best = { field, name, expression, value, sourceValue: candidate.value!, sourceUnit: source.unit.value, score,
        reason: `${match.join(" + ")}${source.word ? `, ${source.word}` : ""}`, ...(candidate.private ? { private: true } : {}) };
    }
    if (best) {
      const { score: _score, ...suggestion } = best;
      out.push(suggestion);
    }
  }
  return out;
}

export const skipKey = (property: string, constant: string) => `${property}|${constant}`;

const SKIPPED = "tempo.constants.skipped.v1";

/** the suggestions turned down in a robot project. */
export function loadSkipped(root: string): Set<string> {
  try {
    const value: unknown = JSON.parse(readPreference(SKIPPED) ?? "{}");
    const list = value && typeof value === "object" ? (value as Record<string, unknown>)[root] : undefined;
    return new Set(Array.isArray(list) ? list.filter((entry): entry is string => typeof entry === "string") : []);
  } catch { return new Set(); }
}

export function saveSkipped(root: string, skipped: ReadonlySet<string>): void {
  try {
    const value: unknown = JSON.parse(readPreference(SKIPPED) ?? "{}");
    const all = value && typeof value === "object" && !Array.isArray(value) ? value as Record<string, unknown> : {};
    writePreference(SKIPPED, JSON.stringify({ ...all, [root]: [...skipped] }));
  } catch { /* kept for this session. */ }
}

/**
 * A bound constant's value in its source unit, read from the factor its
 * expression applies: `(Constants.wheelRadiusInches * 0.0254)` shows in inches.
 */
export function sourceReading(fieldUnit: string, expression: string, value: number): { value: number; unit: string } {
  const factor = /^\((.*) \* ([0-9.e+-]+)\)$/.exec(expression);
  if (factor) {
    const unit = (SOURCE_UNITS[fieldUnit] ?? []).find((entry) => entry.factor === Number(factor[2]));
    if (unit) return { value: value / unit.factor, unit: unit.value };
  }
  return { value, unit: fieldUnit };
}

/** a binding expression's short name: the source class and field, without the package or the unit read. */
export function shortConstantName(expression: string): string {
  const inner = /^\((.*) \* [0-9.e+-]+\)$/.exec(expression)?.[1] ?? expression;
  const reference = inner.replace(/\.in\((?:[\w.]+\.)?\w+\)$/, "");
  const parts = reference.split(".");
  const start = parts.findIndex((part) => /^[A-Z]/.test(part));
  return start >= 0 ? parts.slice(start).join(".") : reference;
}
