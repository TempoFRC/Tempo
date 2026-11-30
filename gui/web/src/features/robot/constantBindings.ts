import type { Lang } from "../../planner/types";
import { parseLengthInput, parseMassInput } from "../../units/measurements";
import { angularLimitSources } from "./angularLimits";
import { parseDriveNumber, parseDriveSpeed } from "./deriveConstraints";
import type { RobotConfig } from "./robotStore";
import { configuredWheelCof } from "./wheelTreads";
import { decimalRatios, quantize, quantityPrecision } from "../../units/precision";
import { quantizeDocument } from "../../units/documentPrecision";

export interface RobotConstantReference {
  expression: string;
  value: number;
}

export interface RobotConstantField {
  key: string;
  label: string;
  unit: string;
  hint?: string;
  /** decimal places the field is stored to, where they differ from its unit's. */
  places?: number;
  get: (config: RobotConfig) => number;
  set: (config: RobotConfig, value: number) => Partial<RobotConfig>;
  accepts: (value: number) => boolean;
}

const positive = (value: number) => Number.isFinite(value) && value > 0;
const nonnegative = (value: number) => Number.isFinite(value) && value >= 0;
const length = (value: string) => parseLengthInput(value, "m") ?? NaN;
const equal = (a: number, b: number) => Number.isFinite(a) && Number.isFinite(b)
  && Math.abs(a - b) <= 8 * Number.EPSILON * Math.max(1, Math.abs(a), Math.abs(b));

function meters(value: number): string {
  const [coefficient, exponent] = String(value).split("e");
  if (exponent === undefined) return `${coefficient} m`;
  const sign = coefficient.startsWith("-") ? "-" : "";
  const unsigned = coefficient.replace(/^-/, "");
  const digits = unsigned.replace(".", "");
  const decimal = (unsigned.indexOf(".") < 0 ? unsigned.length : unsigned.indexOf(".")) + Number(exponent);
  const expanded = decimal <= 0 ? `0.${"0".repeat(-decimal)}${digits}`
    : decimal >= digits.length ? `${digits}${"0".repeat(decimal - digits.length)}`
      : `${digits.slice(0, decimal)}.${digits.slice(decimal)}`;
  return `${sign}${expanded} m`;
}

function commonModuleValue(config: RobotConfig, key: "gearing" | "wheel"): number {
  const parse = key === "gearing" ? parseDriveNumber : length;
  const values = config.modules.map((module) => parse(module[key]));
  return values.length === 4 && values.every((value) => equal(value, values[0])) ? values[0] : NaN;
}

export const ROBOT_CONSTANT_FIELDS: readonly RobotConstantField[] = [
  { key: "mass", label: "Robot mass", unit: "kg", accepts: positive,
    get: (cfg) => parseMassInput(cfg.mass) ?? NaN, set: (_, value) => ({ mass: `${value} kg` }) },
  ...(["length", "width"] as const).map((dimension): RobotConstantField => ({
    key: dimension === "length" ? "frameLength" : "frameWidth",
    label: `Frame ${dimension}`, unit: "m", accepts: positive,
    get: (cfg) => length(cfg.drivetrain[dimension]),
    set: (cfg, value) => ({ drivetrain: { ...cfg.drivetrain, [dimension]: meters(value) } }),
  })),
  ...(["front", "back", "left", "right"] as const).map((side): RobotConstantField => ({
    key: `bumper${side[0].toUpperCase()}${side.slice(1)}`, label: `${side[0].toUpperCase()}${side.slice(1)} bumper`,
    unit: "m", accepts: nonnegative, get: (cfg) => length(cfg.bumper[side]),
    set: (cfg, value) => ({ bumper: { ...cfg.bumper, [side]: meters(value) } }),
  })),
  { key: "cof", label: "Wheel COF", unit: "ratio", accepts: positive,
    get: configuredWheelCof, set: (_, value) => ({ cof: String(value), autoCof: false }) },
  { key: "slip", label: "Drive stator current", unit: "A", accepts: positive,
    get: (cfg) => parseDriveNumber(cfg.slip), set: (_, value) => ({ slip: String(value) }) },
  { key: "supplyCurrentLimit", label: "Drive supply current", unit: "A", accepts: positive,
    get: (cfg) => cfg.drivetrainType === "swerve" && cfg.supplyCurrentLimit?.trim() ? parseDriveNumber(cfg.supplyCurrentLimit) : NaN,
    set: (_, value) => ({ supplyCurrentLimit: String(value) }) },
  { key: "driveSpeedAt12V", label: "Drive speed at 12 V", unit: "m/s", accepts: positive,
    get: (cfg) => parseDriveSpeed(cfg.driveSpeedAt12V ?? ""), set: (_, value) => ({ driveSpeedAt12V: `${value} m/s` }) },
  { key: "gearing", label: "Drive reduction (all modules)", unit: "ratio", accepts: positive,
    get: (cfg) => commonModuleValue(cfg, "gearing"),
    set: (cfg, value) => ({ modules: cfg.modules.map((module) => ({ ...module, gearing: String(value) })) }) },
  { key: "wheelRadius", label: "Wheel radius (all modules)", unit: "m", places: 4, accepts: positive,
    get: (cfg) => commonModuleValue(cfg, "wheel"),
    set: (cfg, value) => ({ modules: cfg.modules.map((module) => ({ ...module, wheel: meters(value) })) }) },
  { key: "trackWidth", label: "Differential track width", unit: "m", accepts: positive,
    get: (cfg) => length(cfg.trackWidth), set: (_, value) => ({ trackWidth: meters(value) }) },
  ...["FL", "FR", "BL", "BR"].flatMap((id) => (["x", "y"] as const).map((axis): RobotConstantField => ({
    key: `module.${id}.${axis}`, label: `${id} module ${axis.toUpperCase()}`, unit: "m", accepts: Number.isFinite,
    get: (cfg) => length(cfg.modules.find((module) => module.id === id)?.[axis] ?? ""),
    set: (cfg, value) => ({ modules: cfg.modules.map((module) => module.id === id ? { ...module, [axis]: meters(value) } : module) }),
  }))),
  { key: "momentOfInertiaKgM2", label: "Robot MOI", unit: "kg·m²", accepts: nonnegative,
    hint: "Used to calculate angular acceleration. Tempo has no direct MOI configuration setter.",
    get: (cfg) => cfg.momentOfInertiaKgM2 ?? 0, set: (_, value) => ({ momentOfInertiaKgM2: value }) },
  { key: "maxAngularVelocityRadS", label: "Angular velocity limit", unit: "rad/s", accepts: nonnegative,
    get: (cfg) => angularLimitSources(cfg).velocity ? NaN : cfg.maxAngularVelocityRadS ?? 0,
    set: (cfg, value) => ({ maxAngularVelocityRadS: value, autoAngularLimits: { ...angularLimitSources(cfg), velocity: false } }) },
  { key: "maxAngularAccelerationRadS2", label: "Angular acceleration limit", unit: "rad/s²", accepts: nonnegative,
    get: (cfg) => angularLimitSources(cfg).acceleration ? NaN : cfg.maxAngularAccelerationRadS2 ?? 0,
    set: (cfg, value) => ({ maxAngularAccelerationRadS2: value, autoAngularLimits: { ...angularLimitSources(cfg), acceleration: false } }) },
];

const FIELDS = new Map(ROBOT_CONSTANT_FIELDS.map((field) => [field.key, field]));

/** The decimal places a field's value is stored to. */
export const fieldPlaces = (field: RobotConstantField) => field.places ?? quantityPrecision(field.unit);
const QUALIFIED = "[A-Za-z_][A-Za-z0-9_]*(?:\\.[A-Za-z_][A-Za-z0-9_]*)+";
const SI_UNIT = "(?:edu\\.wpi\\.first|org\\.wpilib)\\.units\\.Units\\.(?:Kilograms|Meters|Amps|MetersPerSecond|MetersPerSecondPerSecond|RadiansPerSecond|RadiansPerSecondPerSecond|KilogramSquareMeters)";
const MEASURE = new RegExp(`^(?:${QUALIFIED})\\.in\\(\\s*${SI_UNIT}\\s*\\)`);
const ATOM = new RegExp(`^(?:${QUALIFIED})`);
const NUMBER = /^(?:\d+\.?\d*|\.\d+)(?:[eE][+-]?\d+)?/;

/** Accept numeric field references and SI measure reads without executing source code. */
export function isRobotConstantExpression(expression: unknown): expression is string {
  if (typeof expression !== "string" || expression.length > 1024 || /[^A-Za-z0-9_ .()+*/\-\t]/.test(expression)
    || /\+\+|--|\/\*|\*\/|\/\//.test(expression)
    || /\b(?:new|class|this|super|return|throw|null|true|false)\b/.test(expression)) return false;
  let remaining = expression.trim();
  let expectsValue = true;
  let depth = 0;
  let references = 0;
  while (remaining) {
    if (expectsValue) {
      if (remaining[0] === "+" || remaining[0] === "-") remaining = remaining.slice(1);
      else if (remaining[0] === "(") { depth++; remaining = remaining.slice(1); }
      else {
        const atom = MEASURE.exec(remaining)?.[0] ?? ATOM.exec(remaining)?.[0];
        const number = NUMBER.exec(remaining)?.[0];
        const token = atom ?? number;
        if (!token || (number && !Number.isFinite(Number(number)))) return false;
        if (atom) references++;
        remaining = remaining.slice(token.length);
        expectsValue = false;
      }
    } else if (remaining[0] === ")") {
      if (depth-- <= 0) return false;
      remaining = remaining.slice(1);
    } else if (/^[+*/-]/.test(remaining)) {
      expectsValue = true;
      remaining = remaining.slice(1);
    } else return false;
    remaining = remaining.trimStart();
  }
  return !expectsValue && depth === 0 && references > 0;
}

export function normalizeRobotConstantBindings(value: unknown, cfg: RobotConfig): Record<string, RobotConstantReference> | undefined {
  if (!value || typeof value !== "object" || Array.isArray(value)) return undefined;
  const bindings: Record<string, RobotConstantReference> = {};
  for (const field of ROBOT_CONSTANT_FIELDS) {
    if (!Object.hasOwn(value, field.key)) continue;
    const candidate = (value as Record<string, unknown>)[field.key];
    if (!candidate || typeof candidate !== "object" || Array.isArray(candidate)) continue;
    const reference = candidate as RobotConstantReference;
    if (isRobotConstantExpression(reference.expression) && field.accepts(reference.value)
      && equal(quantize(field.get(cfg), fieldPlaces(field)), quantize(reference.value, fieldPlaces(field)))) {
      bindings[field.key] = { expression: reference.expression.trim(), value: reference.value };
    }
  }
  return Object.keys(bindings).length ? bindings : undefined;
}

export function bindRobotConstant(cfg: RobotConfig, key: string, reference: RobotConstantReference): RobotConfig {
  const field = FIELDS.get(key);
  if (!field || !isRobotConstantExpression(reference.expression) || !field.accepts(reference.value)) {
    throw new Error("Robot constants require a supported field, a numeric reference, and a valid SI value.");
  }
  const next = { ...cfg, ...field.set(cfg, reference.value) };
  next.constantBindings = normalizeRobotConstantBindings({ ...cfg.constantBindings, [key]: reference }, next);
  return quantizeDocument(next);
}

export function clearRobotConstant(cfg: RobotConfig, key: string): RobotConfig {
  const bindings = { ...cfg.constantBindings };
  delete bindings[key];
  return { ...cfg, constantBindings: normalizeRobotConstantBindings(bindings, cfg) };
}

export function robotConstantExpression(cfg: RobotConfig, key: string, lang: Lang, numericLiteral: string): string {
  if (lang !== "java") return numericLiteral;
  const binding = normalizeRobotConstantBindings(cfg.constantBindings, cfg)?.[key];
  if (!binding) return numericLiteral;
  const expression = decimalRatios(binding.expression);
  const places = fieldPlaces(FIELDS.get(key)!);
  if (Object.is(binding.value, quantize(binding.value, places))) return expression;
  const scale = 10 ** places;
  const magnitude = `java.lang.Math.abs((double) (${expression})) * ${scale}`;
  return `java.lang.Math.copySign(java.lang.Math.floor(${magnitude} + ${magnitude} / 4503599627370496d + 0.5), ${expression}) / ${scale} + 0.0`;
}
