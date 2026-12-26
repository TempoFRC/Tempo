import { CONFIG_TYPES, CORE_TYPES, robotSetupCode } from "../robot/code/robotSetupCode";
import { decimalRatios, quantize } from "../../units/precision";
import { quantizeDocument } from "../../units/documentPrecision";
import { sourceMask } from "../../code/existing";
import { DEFAULT_STRAFE_EFFICIENCY, type CornerStyle, type RobotConfig, type SideCfg } from "../robot/robotStore";
import { stockWheelRadius, SWERVE_PRESETS, UNMEASURED_PRESET_COF, type SwervePreset } from "../robot/swervePresets";
import { WHEEL_TREADS, type WheelTreadId } from "../robot/wheelTreads";
import { CHAIN_ORDER, recordedChain, robotConfigCode, robotConfigurationIssue, slotFamily, statedDriveSpeed, type RobotPathLimits } from "../robot/code/robotCodegen";
import { deriveConstraints } from "../robot/deriveConstraints";
import { JAVA_MEMBERS, PYTHON_MEMBERS } from "../../code/wpilibNames";
import { fieldPlaces, isRobotConstantExpression, normalizeRobotConstantBindings, ROBOT_CONSTANT_FIELDS, type RobotConstantReference } from "../robot/constantBindings";
import { angularLimitSources, configuredAngularLimits } from "../robot/angularLimits";
import { BUNDLED_PACKS } from "../packs/bundledRegistry";
import { compactTuning, DEFAULT_PID, isTunableSlot, REPEATED_MEMBERS, type KeptCall, type KeptSource, type MeasuredTuning, type PidGains, type PlanningTuning, type ReplanningTuning, type RobotTuning, type TerrainTuning, type WrittenSource, type WrittenUnit, type WrittenValue } from "../robot/tuning";
import type { LimitKey } from "../robot/defaultLimits";
import { chainAt, closingBracket, CONSTRUCTOR, configStatement, javaName, scanChain, splitArguments, statementStart, unsupported } from "../robot/code/chainSyntax";
import { fileYears, pythonTeamUnitNames, wpimathUnitImports } from "../robot/code/yearSpelling";
import type { SourceLanguage } from "./managedSource";
import { identifiers, importsFor } from "./sourceImports";

export interface DiscoveredRobotConfig {
  config: RobotConfig;
  /** the config exactly as the text states it, even where `config` keeps the editor's equal values. */
  read?: RobotConfig;
  /** the default path limits the config states; one it leaves out stays calculated. Absent when it states none. */
  defaults?: Partial<Record<LimitKey, number>>;
  /** limits a kept line sets, which the editor can't read and keeps as they were. */
  heldLimits?: LimitKey[];
  /** the lines of the statement that declares the config. */
  range: { start: number; end: number };
}

type Expression = number | { name: string; args?: Expression[]; next: Call[] };
interface Call { name: string; args: Expression[] }

/** C++ unit literal suffixes, by the Java unit that means the same. */
const CPP_UNIT_SUFFIXES: Readonly<Record<string, string>> = {
  _m: "Meters.of", _cm: "Centimeters.of", _mm: "Millimeters.of", _in: "Inches.of", _ft: "Feet.of",
  _kg: "Kilograms.of", _g: "Grams.of", _lb: "Pounds.of",
  _s: "Seconds.of", _ms: "Milliseconds.of", _us: "Microseconds.of",
  _A: "Amps.of", _mA: "Milliamps.of",
  _mps: "MetersPerSecond.of", _fps: "FeetPerSecond.of",
  _mps_sq: "MetersPerSecondPerSecond.of", _fps_sq: "FeetPerSecondPerSecond.of",
  _rad: "Radians.of", _deg: "Degrees.of", _tr: "Rotations.of",
  _rad_per_s: "RadiansPerSecond.of", _deg_per_s: "DegreesPerSecond.of", _tps: "RotationsPerSecond.of", _rpm: "RPM.of",
  _rad_per_s_sq: "RadiansPerSecondPerSecond.of", _deg_per_s_sq: "DegreesPerSecondPerSecond.of", _tr_per_s_sq: "RotationsPerSecondPerSecond.of",
  _Hz: "Hertz.of",
};

/** Only literal values and recognized builder calls are interpreted; source is never executed. */
class ExpressionParser {
  private offset = 0;
  private integral: boolean | undefined;
  private float32 = false;
  constructor(private readonly source: string, private readonly constants: Readonly<Record<string, number>> = {},
    private readonly integerConstants: Readonly<Record<string, boolean>> = {}, private readonly floatConstants: ReadonlySet<string> = new Set(),
    private readonly language: SourceLanguage = "java") {}

  private skip(): void {
    for (;;) {
      const skipped = (this.language === "python" ? /^(?:\s+|#[^\r\n]*)/ : /^(?:\s+|\/\/[^\r\n]*(?:\r\n|\r|\n|$)|\/\*[\s\S]*?\*\/)/).exec(this.source.slice(this.offset));
      if (!skipped) return;
      this.offset += skipped[0].length;
    }
  }

  private take(pattern: RegExp): string | null {
    this.skip();
    const match = pattern.exec(this.source.slice(this.offset));
    if (!match) return null;
    this.offset += match[0].length;
    return match[0];
  }

  private values(close: string): Expression[] {
    const args: Expression[] = [];
    const end = () => {
      this.skip();
      if (this.source[this.offset] !== close) return false;
      this.offset++;
      return true;
    };
    if (end()) return args;
    do {
      args.push(this.expression());
      if (end()) return args;
      if (!this.take(/^,/)) break;
      if (this.language !== "java" && end()) return args;
    } while (true);
    unsupported("a configuration expression is incomplete or uses unsupported syntax.");
  }

  private args(): Expression[] | undefined {
    if (this.take(/^\(/)) return this.values(")");
    if (this.language === "cpp" && this.take(/^\{/)) return this.values("}");
    return undefined;
  }

  private atom(): Expression {
    if (this.language === "java" && this.take(/^\(\s*double\s*\)/)) {
      const argument = this.atom();
      this.integral = false;
      this.float32 = false;
      return { name: "$double", args: [argument], next: [] };
    }
    if (this.take(/^\(/)) {
      if (this.language === "python") {
        const values = this.values(")");
        return values.length === 1 ? values[0] : { name: "$tuple", args: values, next: [] };
      }
      const nested = this.expression();
      if (!this.take(/^\)/)) unsupported("a numeric expression has unmatched parentheses.");
      return nested;
    }
    if (this.language === "cpp" && this.take(/^\{/)) {
      return { name: "$tuple", args: this.values("}"), next: [] };
    }
    const sign = this.take(/^[+-]/);
    if (sign) return { name: sign === "-" ? "$negate" : "$positive", args: [this.atom()], next: [] };
    const numeric = this.take(this.language === "cpp"
      ? /^(?:\d+\.?\d*|\.\d+)(?:[eE][+-]?\d+)?(?:_[A-Za-z_]+|[dDfFlL])?/
      : /^(?:\d+\.?\d*|\.\d+)(?:[eE][+-]?\d+)?[dDfFlL]?/);
    if (numeric !== null) {
      const suffix = /_[A-Za-z_]+$/.exec(numeric)?.[0];
      const digits = suffix ? numeric.slice(0, -suffix.length) : numeric;
      // a leading zero is octal in Java and C++ and a syntax error in Python.
      const whole = digits.replace(/[lL]$/, "");
      if (/^0\d+$/.test(whole) && (this.language === "python" || /[89]/.test(whole))) unsupported(`${digits} is not a number.`);
      const parsed = /^0\d+$/.test(whole) ? Number.parseInt(whole, 8) : Number(digits.replace(/[dDfFlL]$/, ""));
      const value = /[fF]$/.test(digits) ? Math.fround(parsed) : parsed;
      if (!Number.isFinite(value)) unsupported("numeric values must be finite.");
      this.integral = !/[.eEdDfF]/.test(digits);
      this.float32 = /[fF]$/.test(digits);
      if (this.integral && !Number.isSafeInteger(value)) unsupported("integer literals must fit JavaScript's exact integer range.");
      if (suffix) {
        const unit = CPP_UNIT_SUFFIXES[suffix];
        if (!unit) unsupported(`unit literal ${suffix} is not supported.`);
        this.integral = false;
        return { name: unit, args: [value], next: [] };
      }
      return value;
    }
    this.take(/^new\s+/);
    const name = this.take(this.language === "cpp"
      ? /^(?:::)?[A-Za-z_$][\w$]*(?:\s*(?:\.|::)\s*[A-Za-z_$][\w$]*)*/
      : /^[A-Za-z_$][\w$]*(?:\s*\[\s*\d+\s*\])?(?:\s*\.\s*[A-Za-z_$][\w$]*(?:\s*\[\s*\d+\s*\])?)*/)?.replace(/\s/g, "");
    if (!name) unsupported(`unsupported value near "${this.source.slice(this.offset, this.offset + 50).trim()}".`);
    const expression: Exclude<Expression, number> = { name, args: this.args(), next: [] };
    while (this.take(/^\./)) {
      const method = this.take(/^[A-Za-z_$][\w$]*/);
      const args = this.args();
      if (!method || !args) unsupported("configuration chains must contain method calls.");
      expression.next.push({ name: method, args });
    }
    const key = expressionText(expression);
    this.float32 = this.floatConstants.has(key);
    this.integral = Object.hasOwn(this.integerConstants, key) ? this.integerConstants[key]
      : /^(?:(?:java\.lang\.)?Math\.|(?:Units|UnitConversions)\.)/.test(key) || expression.name.endsWith(".of") ? false : undefined;
    if (Object.hasOwn(this.constants, key)) {
      const value = this.constants[key];
      if (!Number.isFinite(value)) unsupported(`constant ${key} must be finite.`);
      return value;
    }
    return expression;
  }

  private expression(minimum = 0): Expression {
    let value = this.atom();
    for (;;) {
      this.skip();
      const operator = this.source[this.offset], priority = operator === "+" || operator === "-" ? 1 : operator === "*" || operator === "/" ? 2 : 0;
      if (priority === 0 || priority <= minimum) break;
      const floor = this.language === "python" && this.source.startsWith("//", this.offset);
      this.offset += floor ? 2 : 1;
      const leftIntegral = this.integral, leftFloat = this.float32, right = this.expression(priority), rightIntegral = this.integral;
      if (leftFloat || this.float32) unsupported("32-bit float arithmetic requires a double-valued source constant.");
      this.integral = leftIntegral === false || rightIntegral === false ? false
        : leftIntegral === true && rightIntegral === true ? true : undefined;
      const kind = this.language === "python" ? "" : this.integral === true ? "integer" : this.integral === undefined && operator === "/" ? "unknown" : "";
      value = { name: floor ? "$floor" : `$${kind}${operator}`, args: [value, right], next: [] };
    }
    return value;
  }

  parse(): Expression {
    const value = this.expression();
    this.skip();
    if (this.offset !== this.source.length) unsupported(`unsupported expression near "${this.source.slice(this.offset, this.offset + 50).trim()}".`);
    return this.language === "java" ? value : canonicalDialect(value);
  }
}

const camel = (name: string) => name.replace(/_([a-z])/g, (_, letter: string) => letter.toUpperCase());

/** Python and C++ math and unit helpers map to the names `scalar` knows, without evaluating source. */
function canonicalDialect(value: Expression): Expression {
  if (typeof value === "number") return value;
  let name = value.name.replace(/^(?:::)?tempo::/, "").replace(/^::/, "").replaceAll("::", ".");
  const conversion = /^(?:wpimath\.)?units\.(\w+)$/.exec(name);
  if (conversion) name = `Units.${camel(conversion[1])}`;
  else if (Object.hasOwn(IMPORTED_CONVERTERS, camel(name))) name = `Units.${camel(name)}`;
  else if (name === "math.radians") name = "Units.degreesToRadians";
  else if (name === "math.pi" || name === "std.numbers.pi") name = "Math.PI";
  else if (/^(?:math|std)\.(?:sqrt|abs|floor|copysign)$/.test(name)) name = `Math.${name.endsWith("copysign") ? "copySign" : name.split(".")[1]}`;
  else if (name === "abs") name = "Math.abs";
  else if (/^Distances\.(?:meters|inches|feet)$/.test(name)) name = `${name[10].toUpperCase()}${name.slice(11)}.of`;
  return { name, args: value.args?.map(canonicalDialect),
    next: value.next.map((call) => ({ name: call.name, args: call.args.map(canonicalDialect) })) };
}

function expressionText(value: Expression): string {
  if (typeof value === "number") return String(value);
  const args = (values: Expression[]) => `(${values.map(expressionText).join(",")})`;
  return value.name + (value.args ? args(value.args) : "") + value.next.map((call) => `.${call.name}${args(call.args)}`).join("");
}

function named(value: Expression): Exclude<Expression, number> {
  if (typeof value === "number") unsupported("a configuration builder is missing.");
  return value;
}

function exactCall(value: Expression, name: string, count: number): Expression[] {
  const expression = named(value);
  if (expression.name !== name || !expression.args || expression.args.length !== count || expression.next.length) {
    unsupported(`expected ${name} with ${count} argument${count === 1 ? "" : "s"}.`);
  }
  return expression.args;
}

/** A unit's name with its WPILib package removed. */
const unitName = (name: string) => name.replace(/^(?:edu\.wpi\.first|org\.wpilib)\.units\.Units\./, "")
  .replace(/^(?:(?:edu\.wpi\.first|org\.wpilib)\.math\.util\.)?(?:Units|UnitConversions)\./, "Units.");

function scalar(value: Expression, label: string, units: Readonly<Record<string, number>> = {}): number {
  if (typeof value === "number") return value;
  if (value.name.startsWith("java.lang.Math.")) value = { ...value, name: value.name.slice("java.lang.".length) };
  if (/^\$(?:(?:integer|unknown)?[+*/-]|floor|negate|positive|double)$/.test(value.name) && value.args) {
    const left = scalar(value.args[0], label, units), right = value.args.length > 1 ? scalar(value.args[1], label, units) : 0;
    const operation = value.name.replace(/^\$(?:integer|unknown)?/, "");
    let result = operation === "+" ? left + right : operation === "-" ? left - right : operation === "*" ? left * right
      : operation === "/" ? left / right : operation === "floor" ? Math.floor(left / right) : operation === "negate" ? -left : left;
    if (value.name === "$unknown/" && Number.isFinite(result) && !Number.isInteger(result)) unsupported(`${label} uses division with unresolved integer or floating-point types.`);
    if (value.name === "$integer/" && Number.isFinite(result)) result = Math.trunc(result);
    if (value.name.startsWith("$integer") && (result < -2147483648 || result > 2147483647)) unsupported(`${label} uses integer arithmetic outside the supported 32-bit range.`);
    if (!Number.isFinite(result)) unsupported(`${label} must be finite.`);
    return result;
  }
  if (value.name === "Math.PI" && !value.args && !value.next.length) return Math.PI;
  const multiplier = units[unitName(value.name)];
  if (multiplier !== undefined) return scalar(exactCall(value, value.name, 1)[0], label) * multiplier;
  if (value.name === "Math.copySign") {
    const args = exactCall(value, value.name, 2);
    const magnitude = scalar(args[0], label, units), sign = scalar(args[1], label, units);
    return (sign < 0 || Object.is(sign, -0) ? -1 : 1) * Math.abs(magnitude);
  }
  if (value.name === "Math.sqrt" || value.name === "Math.abs" || value.name === "Math.floor") {
    const number = scalar(exactCall(value, value.name, 1)[0], label, units);
    const result = value.name === "Math.sqrt" ? Math.sqrt(number) : value.name === "Math.floor" ? Math.floor(number) : Math.abs(number);
    if (!Number.isFinite(result)) unsupported(`${label} must be finite.`);
    return result;
  }
  unsupported(`${label} needs a numeric literal; "${value.name}" cannot be resolved from this file.`);
}

const DEGREE = Math.PI / 180, TURN = Math.PI * 2;
const LENGTH = { "Meters.of": 1, "Centimeters.of": 0.01, "Millimeters.of": 0.001, "Inches.of": 0.0254, "Feet.of": 0.3048,
  "Units.inchesToMeters": 0.0254, "Units.feetToMeters": 0.3048 };
const MASS = { "Kilograms.of": 1, "Pounds.of": 0.45359237, "Grams.of": 0.001, "Units.lbsToKilograms": 0.45359237 };
const TIME = { "Seconds.of": 1, "Milliseconds.of": 0.001, "Microseconds.of": 1e-6, "Units.millisecondsToSeconds": 0.001 };
const CURRENT = { "Amps.of": 1, "Milliamps.of": 0.001 };
const SPEED = { "MetersPerSecond.of": 1, "FeetPerSecond.of": 0.3048, "InchesPerSecond.of": 0.0254, "Units.feetToMeters": 0.3048, "Units.inchesToMeters": 0.0254 };
const ACCELERATION = { "MetersPerSecondPerSecond.of": 1, "FeetPerSecondPerSecond.of": 0.3048, "Units.feetToMeters": 0.3048, "Units.inchesToMeters": 0.0254 };
const ANGLE = { "Radians.of": 1, "Degrees.of": DEGREE, "Rotations.of": TURN, "Units.degreesToRadians": DEGREE, "Units.rotationsToRadians": TURN };
const TURN_RATE = { "RadiansPerSecond.of": 1, "DegreesPerSecond.of": DEGREE, "RotationsPerSecond.of": TURN, "RPM.of": Math.PI / 30,
  "Units.degreesToRadians": DEGREE, "Units.rotationsToRadians": TURN, "Units.rotationsPerMinuteToRadiansPerSecond": Math.PI / 30 };
const TURN_ACCELERATION = { "RadiansPerSecondPerSecond.of": 1, "DegreesPerSecondPerSecond.of": DEGREE, "RotationsPerSecondPerSecond.of": TURN,
  "Units.degreesToRadians": DEGREE, "Units.rotationsToRadians": TURN };
const FREQUENCY = { "Hertz.of": 1 };
const PLAIN = {};
/** `wpimath.units` converters, which Python can import by their bare names. */
const IMPORTED_CONVERTERS: Readonly<Record<string, true>> = Object.fromEntries(Object.keys({ ...LENGTH, ...MASS, ...TIME, ...ANGLE, ...TURN_RATE })
  .filter((key) => key.startsWith("Units.")).map((key) => [key.slice("Units.".length), true]));
type Units = Readonly<Record<string, number>>;

export function evaluateConfigNumber(source: string, constants: Readonly<Record<string, number>> = {},
  integerConstants: Readonly<Record<string, boolean>> = {}, floatConstants: ReadonlySet<string> = new Set(),
  language: SourceLanguage = "java"): number {
  return scalar(new ExpressionParser(source, constants, integerConstants, floatConstants, language).parse(), "Configuration value",
    { ...MASS, ...LENGTH, ...TIME, ...CURRENT, ...SPEED, ...ACCELERATION, ...ANGLE, ...TURN_RATE, ...TURN_ACCELERATION, ...FREQUENCY });
}

// source scanning

/** whether `text` holds a comment. */
function holdsComment(text: string, language: SourceLanguage): boolean {
  const code = sourceMask(text, language).code;
  for (let offset = 0; offset < text.length; offset++) {
    if (code[offset] !== " " || /\s/.test(text[offset])) continue;
    if (text[offset] !== '"' && text[offset] !== "'") return true;
    const quote = text[offset];
    for (offset++; offset < text.length && text[offset] !== quote; offset++) if (text[offset] === "\\") offset++;
  }
  return false;
}

/** A call's text with the indent its continuation lines share with its first line removed. */
function relativeText(source: string, start: number, end: number): string {
  const lineStart = Math.max(source.lastIndexOf("\n", start - 1), source.lastIndexOf("\r", start - 1)) + 1;
  const base = /^[\t ]*/.exec(source.slice(lineStart, start))![0].length;
  const [first, ...rest] = source.slice(start, end).replace(/\r\n?/g, "\n").split("\n");
  return [first, ...rest.map((line) => line.slice(Math.min(base, /^[\t ]*/.exec(line)![0].length)))].join("\n");
}

// reading the chain

interface ReadState {
  config: RobotConfig;
  tuning: RobotTuning;
  stated: Partial<Record<LimitKey, number>>;
  kept: KeptCall[];
  /** the config before this read, whose values stand for what a kept line sets. */
  previous: RobotConfig;
  /** each constant field's source text and the units it was written in. */
  sources: Map<string, { text: string; units: Units }>;
  /** every number read, by the key the generator writes it under, as the team spelled it. */
  numbers: Map<string, { text: string; units: Units }>;
  /** each call read, as the team wrote it. */
  read: Map<string, string>;
  /** tunable settings written as a variable the constants file resolves; the team's code keeps them. */
  heldSlots: Set<string>;
  /** the C++ `Translation2d` type the team's positions are written in. */
  translation?: string;
}

const cloneState = (state: ReadState): ReadState => ({ config: structuredClone(state.config), tuning: structuredClone(state.tuning),
  stated: { ...state.stated }, kept: [...state.kept], previous: state.previous, sources: new Map(state.sources), numbers: new Map(state.numbers), read: new Map(state.read), heldSlots: new Set(state.heldSlots), translation: state.translation });

/** A group member's place before the chain call holding it is known. */
const UNPLACED = -1;

/** whether a kept line in `group` sets `name`. */
const heldMember = (state: ReadState, group: string, name: string) => state.kept.some((call) => call.group === group && call.name === name);

/** the packages or namespaces a Tempo type may be written through. */
const TEMPO_OWNER = String.raw`(?:com\s*\.\s*tempo\s*\.\s*(?:config\s*\.\s*)?|tempo\s*\.\s*|(?:::\s*)?tempo\s*::\s*)?`;

class ChainReader {
  /** names the file gives its own meaning that read like a WPILib unit converter. */
  private readonly teamUnits: RegExp | null;

  constructor(private readonly source: string, private readonly language: SourceLanguage, private readonly constants: Readonly<Record<string, number>>, file: string = source) {
    const names = language === "python" ? pythonTeamUnitNames(file) : [];
    this.teamUnits = names.length ? new RegExp(String.raw`(?<![\w.])(?:${names.join("|")})\b`) : null;
  }

  /** A value in `units`, a constant of a connected constants file resolved to its value; another name stays in the team's code. */
  number(text: string, units: Units, label: string): number {
    if (holdsComment(text, this.language)) unsupported(`${label} holds a comment.`);
    if (this.teamUnits?.test(sourceMask(text, this.language).code)) unsupported(`${label} calls the team's own helper.`);
    const parsed = new ExpressionParser(text, this.constants, {}, new Set(), this.language).parse();
    const value = scalar(parsed, label, units);
    if (!Number.isFinite(value)) unsupported(`${label} must be finite.`);
    return value;
  }

  positive(text: string, units: Units, label: string): number {
    const value = this.number(text, units, label);
    if (value <= 0) unsupported(`${label} must be positive.`);
    return value;
  }

  nonnegative(text: string, units: Units, label: string): number {
    const value = this.number(text, units, label);
    if (value < 0) unsupported(`${label} must not be negative.`);
    return value;
  }

  bool(text: string): boolean {
    const word = text.trim().toLowerCase();
    if (word !== "true" && word !== "false") unsupported("expected a boolean literal.");
    return word === "true";
  }

  /** the last name of a dotted or `::` reference such as an enum member. */
  member(text: string): string[] {
    if (holdsComment(text, this.language) || !/^(?:::)?[A-Za-z_$][\w$]*(?:\s*(?:\.|::)\s*[A-Za-z_$][\w$]*)*$/.test(text.trim())) unsupported("expected a named value.");
    const parts = text.trim().replace(/\s/g, "").replace(/^::/, "").replace(/^(?:com\.tempo\.config\.|com\.tempo\.|tempo::|tempo\.)/, "")
      .replace(/^SwerveModules(?:\.|::)/, "").split(/\.|::/);
    if (parts.length > 2) unsupported(`${text.trim()} is not a Tempo name.`);
    return parts;
  }

  args(text: string, count: number): string[] {
    const args = splitArguments(text, this.language);
    if (args.length !== count) unsupported(`expected ${count} argument${count === 1 ? "" : "s"}.`);
    return args;
  }

  /** The offset after `Type()` or `Type{}` at the start of `text`, or null. */
  builderHead(text: string, type: string): number | null {
    const code = sourceMask(text, this.language).code;
    const head = new RegExp(String.raw`^\s*(?:new\s+)?${TEMPO_OWNER}${type}\s*(?:\(\s*\)|\{\s*\})`).exec(code);
    return head ? head[0].length : null;
  }

  /**
   * Reads a `Type()` builder argument: each member `read` understands is
   * applied, and any other member or comment is kept as written in `group`.
   * Throws, changing nothing, when the argument is not such a builder.
   */
  builder(state: ReadState, text: string, type: string, group: string, read: (name: string, args: string) => void): void {
    const head = this.builderHead(text, type);
    if (head === null) unsupported(`expected a ${type} builder.`);
    this.members(state, text, head, group, read);
  }

  /** Reads the chain members of `text` after `from`, keeping what `read` refuses. */
  members(state: ReadState, text: string, from: number, group: string, read: (name: string, args: string) => void): void {
    const code = sourceMask(text, this.language).code;
    const { items, end } = scanChain(text, code, from, this.language);
    if (code.slice(end).trim()) unsupported(`${group} holds more than a chain of calls.`);
    // the library keeps the last call of a setter, so an earlier one sets nothing.
    const last = new Map(items.flatMap((item, index) => "call" in item ? [[javaName(item.call.name), index] as const] : []));
    for (const [index, item] of items.entries()) {
      if ("comment" in item) {
        state.kept.push({ group, name: "", text: text.slice(item.comment.start, item.comment.end), after: null, at: [UNPLACED, index] });
        continue;
      }
      const { call } = item;
      const name = javaName(call.name);
      if (!REPEATED_MEMBERS.has(name) && last.get(name) !== index) continue;
      try { read(name, text.slice(call.open + 1, call.close)); }
      catch { state.kept.push({ group, name, text: relativeText(text, call.start, call.end), after: null, at: [UNPLACED, index] }); }
    }
  }

  /** Records where a constant field's value came from, for a binding to follow it. */
  from(state: ReadState, key: string, text: string, units: Units): void {
    state.sources.set(key, { text, units });
    this.note(state, key, text, units);
  }

  /** Records how the team spelled a number, for a later write to keep. */
  note(state: ReadState, key: string, text: string, units: Units): void {
    state.numbers.set(key, { text: text.trim(), units });
    if (isTunableSlot(key) && !this.written(text, units) && !normalizeRobotConstantBindings(state.previous.constantBindings, state.previous)?.[key]) state.heldSlots.add(key);
  }

  /** Whether `text` names a variable or supplier this file gives no value for. */
  variable(text: string, units: Units): boolean {
    if (!/[A-Za-z_$]/.test(text)) return false;
    try { this.number(text, units, "Value"); return false; } catch { return true; }
  }

  /** Keeps a variable in the place of the number under `key`. */
  hold(state: ReadState, key: string, text: string, units: Units): void {
    state.numbers.set(key, { text: text.trim(), units });
    state.heldSlots.add(key);
  }

  /** Whether `text` is a number on its own: literals and unit calls, with no name to resolve. */
  private written(text: string, units: Units): boolean {
    try { scalar(new ExpressionParser(text, {}, {}, new Set(), this.language).parse(), "Value", units); return true; }
    catch { return false; }
  }

  motor(text: string): string {
    if (holdsComment(text, this.language)) unsupported("a drive motor holds a comment.");
    const match = /^(?:edu\.wpi\.first\.math\.system\.plant\.|org\.wpilib\.math\.system\.(?:plant\.)?|wpimath\.(?:system\.plant\.)?|(?:::)?tempo\s*::\s*|frc\s*::\s*|wpi\s*::\s*math\s*::\s*)?(?:DCMotor|DcMotor)\s*(?:\.|::)\s*(\w+)\s*\(\s*(\d*)\s*\)$/.exec(text.trim());
    if (!match) unsupported("drive motors need a supported DCMotor factory.");
    const name = MOTOR_NAMES[camel(match[1]).toLowerCase()];
    if (!name || (match[2] !== "" && Number(match[2]) !== 1)) unsupported("drive motors need a supported DCMotor factory with one motor per gearbox model.");
    return name;
  }

  tread(text: string): WheelTreadId {
    const parts = this.member(text);
    const member = parts.at(-1)!;
    const tread = parts.at(-2) === "WheelTread" ? WHEEL_TREADS.find((entry) => entry.member === member || entry.cppMember === member) : undefined;
    if (!tread) unsupported(`"${text}" is not a wheel tread.`);
    return tread.id;
  }

  /** Grip as a number, `WheelTread.X.cof()` or C++ `wheel_tread_cof(...)`. */
  grip(text: string): { cof: string; wheelTread: WheelTreadId | null; autoCof: boolean } {
    const tread = /^(.*)\.cof\(\s*\)$/s.exec(text.trim())?.[1] ?? /^(?:(?:::)?tempo\s*::\s*)?wheel_tread_cof\(\s*(.*?)\s*\)$/s.exec(text.trim())?.[1];
    if (tread) {
      const id = this.tread(tread);
      return { cof: String(WHEEL_TREADS.find((entry) => entry.id === id)!.cof), wheelTread: id, autoCof: true };
    }
    return { cof: String(this.positive(text, PLAIN, "Wheel grip")), wheelTread: null, autoCof: false };
  }

  /** A position: `new Translation2d(x, y)`, a Python tuple or C++ braces. */
  translation(text: string): [string, string] {
    if (holdsComment(text, this.language)) unsupported("a position holds a comment.");
    const trimmed = text.trim();
    const inner = /^(?:new\s+)?(?:edu\.wpi\.first\.math\.geometry\.|org\.wpilib\.math\.geometry\.|wpimath\.(?:geometry\.)?|frc\s*::\s*|wpi\s*::\s*math\s*::\s*)?Translation2d\s*[({]([\s\S]*)[)}]$/.exec(trimmed)?.[1]
      ?? /^[({]([\s\S]*)[)}]$/.exec(trimmed)?.[1];
    if (inner === undefined) unsupported("expected a position.");
    const [x, y] = this.args(inner, 2);
    return [x, y];
  }

  text(start: number, end: number): string { return this.source.slice(start, end); }
}

const MOTOR_NAMES: Readonly<Record<string, string>> = {
  getkrakenx60foc: "Kraken X60 (FOC)", krakenx60foc: "Kraken X60 (FOC)", getkrakenx60: "Kraken X60", krakenx60: "Kraken X60",
  getfalcon500foc: "Falcon 500 (FOC)", falcon500foc: "Falcon 500 (FOC)", getfalcon500: "Falcon 500", falcon500: "Falcon 500",
  getneovortex: "NEO Vortex", neovortex: "NEO Vortex", getneo: "NEO", neo: "NEO",
  getcim: "CIM", cim: "CIM", getminicim: "MiniCIM", minicim: "MiniCIM",
};

const meters = (value: number) => `${value} m`;

/** The preset an expression's callee names, such as `SDS.MK4i` or `tempo::SwerveModules::SDS::MK4i`. */
function presetNamed(callee: string): SwervePreset | undefined {
  const name = callee.replace(/\s/g, "").replace(/^::/, "").replaceAll("::", ".").replace(/^(?:tempo\.|com\.tempo\.config\.)/, "").replace(/^SwerveModules\./, "");
  return SWERVE_PRESETS.find((entry) => entry.factory === name);
}

function readModule(reader: ChainReader, state: ReadState, text: string, language: SourceLanguage): void {
  const { config } = state;
  const hardware = { motor: undefined as string | undefined, gearing: undefined as string | undefined, wheel: undefined as string | undefined };
  let slip: number | undefined, supply: number | undefined, speed: number | undefined;
  let wheelTread: WheelTreadId | null | undefined, cof: number | undefined;
  // `tread(x)` is `cof(x.cof())`, so whichever of the two is called last sets the grip.
  let gripFrom: "cof" | "tread" | undefined;
  const hasCustomHead = reader.builderHead(text, "ModuleConfigs");
  let preset: SwervePreset | undefined, ratio: SwervePreset["ratios"][number] | undefined, from: number;
  if (hasCustomHead !== null) from = hasCustomHead;
  else {
    const code = sourceMask(text, language).code;
    const open = code.indexOf("(");
    if (open < 0) unsupported("expected a module preset.");
    preset = presetNamed(code.slice(0, open));
    if (!preset) unsupported("unsupported swerve module factory.");
    const close = closingBracket(code, open);
    if (close < 0) unsupported("a module preset is incomplete.");
    const args = splitArguments(text.slice(open + 1, close), language);
    if (args.length !== 3 && args.length !== 4) unsupported("a module preset needs a gear, a motor and its current limits.");
    const gear = reader.member(args[0]).at(-1)!;
    const owner = reader.member(args[0]).at(-2);
    if (owner !== undefined && owner !== preset.gearEnum) unsupported(`${args[0]} is not a ${preset.label} gear.`);
    ratio = preset.ratios.find((entry) => entry.member === gear || entry.cppMember === gear);
    if (!ratio) unsupported(`${args[0]} is not a ${preset.label} gear.`);
    hardware.motor = reader.motor(args[1]);
    slip = reader.positive(args[2], CURRENT, "Drive current");
    reader.from(state, "slip", args[2], CURRENT);
    if (args[3] !== undefined) { supply = reader.positive(args[3], CURRENT, "Supply current"); reader.from(state, "supplyCurrentLimit", args[3], CURRENT); }
    from = close + 1;
  }
  reader.members(state, text, from, "withModule", (name, args) => {
    if (name === "wheelRadius") { const value = reader.positive(args, LENGTH, "Wheel radius"); hardware.wheel = meters(value); reader.from(state, "wheelRadius", args, LENGTH); }
    else if (name === "ratio") { hardware.gearing = String(reader.positive(args, PLAIN, "Drive gearing")); reader.from(state, "gearing", args, PLAIN); }
    else if (name === "motor") hardware.motor = reader.motor(args);
    else if (name === "motorCount") { if (reader.number(args, PLAIN, "Motor count") !== 1) unsupported("the GUI models one drive motor per module."); }
    else if (name === "statorCurrentLimit") { slip = reader.positive(args, CURRENT, "Drive current"); reader.from(state, "slip", args, CURRENT); }
    else if (name === "supplyCurrentLimit") { supply = reader.positive(args, CURRENT, "Supply current"); reader.from(state, "supplyCurrentLimit", args, CURRENT); }
    else if (name === "topSpeed") { speed = reader.positive(args, SPEED, "Drive speed"); reader.from(state, "driveSpeedAt12V", args, SPEED); }
    else if (name === "tread") {
      gripFrom = "tread";
      cof = undefined;
      state.numbers.delete("cof");
      state.sources.delete("cof");
      wheelTread = reader.tread(args);
      reader.note(state, "tread", args, PLAIN);
    } else if (name === "cof") {
      gripFrom = "cof";
      const read = reader.grip(args);
      if (read.wheelTread) { wheelTread = read.wheelTread; state.numbers.set("cof", { text: args.trim(), units: PLAIN }); }
      else { cof = Number(read.cof); reader.from(state, "cof", args, PLAIN); }
    } else unsupported(`${name} is not a module setting.`);
  });
  // what a kept line sets stays as the editor holds it.
  const held = (name: string) => heldMember(state, "withModule", name);
  const was = state.previous, wasModule = was.modules[0];
  if (held("wheelRadius")) hardware.wheel = wasModule?.wheel;
  if (held("ratio")) hardware.gearing = wasModule?.gearing;
  if (held("motor")) hardware.motor = wasModule?.motor;
  if (held("statorCurrentLimit")) slip = Number(was.slip);
  if (!preset && (!hardware.wheel || !hardware.motor || !hardware.gearing || slip === undefined)) unsupported("a custom module needs a wheel radius, motor, ratio and stator limit.");
  const stockWheel = preset ? `${stockWheelRadius(preset)} m` : undefined;
  const tread = held("tread") ? was.wheelTread ?? null : wheelTread !== undefined ? wheelTread : preset?.defaultTread ?? null;
  const treadCof = WHEEL_TREADS.find((entry) => entry.id === tread)?.cof;
  const heldGrip = !!gripFrom && held(gripFrom);
  Object.assign(config, { drivetrainType: "swerve", swervePreset: preset ? { label: preset.label, ratio: ratio!.name } : null, wheelTread: tread,
    cof: heldGrip ? was.cof : String(cof ?? treadCof ?? UNMEASURED_PRESET_COF), autoCof: heldGrip ? was.autoCof : !!tread && cof === undefined, slip: String(slip),
    supplyCurrentLimit: held("supplyCurrentLimit") ? was.supplyCurrentLimit ?? "" : supply === undefined ? "" : String(supply),
    driveSpeedAt12V: held("topSpeed") ? was.driveSpeedAt12V ?? "" : speed === undefined ? "" : `${speed} m/s` });
  const shared = { motor: hardware.motor!, gearing: hardware.gearing ?? String(ratio!.reduction), wheel: hardware.wheel ?? stockWheel! };
  config.modules = config.modules.map((entry) => ({ ...entry, ...shared }));
}

const MODULE_IDS = ["FL", "FR", "BL", "BR"];

/** Notes the C++ `Translation2d` spelling of the positions in `text`. */
function noteTranslationType(state: ReadState, text: string, language: SourceLanguage): void {
  if (language !== "cpp") return;
  const type = /(?:(?:::\s*)?(?:frc|wpi\s*::\s*math)\s*::\s*)?Translation2d(?=\s*[{(])/.exec(text)?.[0].replace(/\s/g, "");
  if (type) state.translation = type;
}

function applyOffsets(reader: ChainReader, state: ReadState, positions: [string, string][]): void {
  const values = positions.map(([x, y]) => [reader.number(x, LENGTH, "Module X"), reader.number(y, LENGTH, "Module Y")]);
  const current = state.config.modules;
  state.config.modules = MODULE_IDS.map((id, index) => {
    const module = current.find((entry) => entry.id === id) ?? current[0];
    reader.from(state, `module.${id}.x`, positions[index][0], LENGTH);
    reader.from(state, `module.${id}.y`, positions[index][1], LENGTH);
    return { ...module, id, x: meters(values[index][0]), y: meters(values[index][1]) };
  });
}

/** Offsets as four positions, or one C++ brace list of four. */
function offsetPositions(reader: ChainReader, text: string, language: SourceLanguage): [string, string][] {
  let args = splitArguments(text, language);
  if (language === "cpp" && args.length === 1 && /^\{[\s\S]*\}$/.test(args[0])) args = splitArguments(args[0].slice(1, -1), language);
  if (args.length !== 4) unsupported("offsets need four positions.");
  return args.map((arg) => reader.translation(arg));
}

/**
 * A named Java array of positions, read so the Robot screen shows them. The
 * call stays as written, since the name is what the team maintains.
 */
function namedOffsets(state: ReadState, text: string, constants: Readonly<Record<string, number>>): void {
  const name = text.trim();
  if (!/^[A-Za-z_$][\w$.]*$/.test(name) || constants[`${name}.length`] !== 4) return;
  const values = [0, 1, 2, 3].map((index) => ["X", "Y"].map((axis) => constants[`${name}[${index}].get${axis}()`]));
  if (values.flat().some((value) => !Number.isFinite(value))) return;
  const current = state.config.modules;
  state.config.modules = MODULE_IDS.map((id, index) => ({ ...(current.find((entry) => entry.id === id) ?? current[0]), id,
    x: meters(values[index][0]), y: meters(values[index][1]) }));
}

function readTank(reader: ChainReader, state: ReadState, text: string): void {
  const { config } = state;
  const parts: { left?: { side: SideCfg; slip: number }; right?: { side: SideCfg; slip: number }; speed?: number; track?: number; grip?: ReturnType<ChainReader["grip"]> } = {};
  const readSide = (args: string, name: "left" | "right") => {
    let motor: string | undefined, count = 1, gearing: string | undefined, wheel: string | undefined, slip: number | undefined;
    const sideState = cloneState(state);
    reader.builder(sideState, args, "TankSideConfigs", "tankSide", (member, value) => {
      if (member === "motor") motor = reader.motor(value);
      else if (member === "motorCount") {
        count = reader.positive(value, PLAIN, "Motor count");
        if (!Number.isInteger(count)) unsupported("Motor count must be whole.");
        reader.note(state, `${name}.count`, value, PLAIN);
      } else if (member === "ratio") { gearing = String(reader.positive(value, PLAIN, "Drive gearing")); reader.note(state, `${name}.ratio`, value, PLAIN); }
      else if (member === "wheelRadius") { wheel = meters(reader.positive(value, LENGTH, "Wheel radius")); reader.note(state, `${name}.wheel`, value, LENGTH); }
      else if (member === "statorCurrentLimit") { slip = reader.positive(value, CURRENT, "Drive current"); reader.note(state, `${name}.slip`, value, CURRENT); }
      else unsupported(`${member} is not a tank side setting.`);
    });
    if (sideState.kept.length !== state.kept.length || !motor || !gearing || !wheel || slip === undefined) unsupported("a tank side needs a motor, ratio, wheel radius and stator limit.");
    return { side: { motor, count, gearing, wheel }, slip };
  };
  reader.builder(state, text, "TankConfigs", "withTank", (name, args) => {
    if (name === "left") parts.left = readSide(args, "left");
    else if (name === "right") parts.right = readSide(args, "right");
    else if (name === "topSpeed") { parts.speed = reader.positive(args, SPEED, "Drive speed"); reader.from(state, "driveSpeedAt12V", args, SPEED); }
    else if (name === "trackWidth") { parts.track = reader.positive(args, LENGTH, "Track width"); reader.from(state, "trackWidth", args, LENGTH); }
    else if (name === "cof") { parts.grip = reader.grip(args); if (!parts.grip.wheelTread) reader.from(state, "cof", args, PLAIN); }
    else unsupported(`${name} is not a tank setting.`);
  });
  const { left, right, speed, track, grip } = parts;
  if (!left || !right || speed === undefined || track === undefined) unsupported("a tank needs both sides, a top speed and a track width.");
  if (left.slip !== right.slip) unsupported("left and right drive current limits must match.");
  const heldGrip = heldMember(state, "withTank", "cof") ? { cof: state.previous.cof, wheelTread: state.previous.wheelTread ?? null, autoCof: state.previous.autoCof } : undefined;
  Object.assign(config, grip ?? heldGrip ?? { cof: "1.1", wheelTread: null, autoCof: false }, { drivetrainType: "differential",
    differential: { left: left.side, right: right.side }, slip: String(left.slip), trackWidth: meters(track), driveSpeedAt12V: `${speed} m/s` });
  // a tank's chain always states a top speed: the one Tempo estimated stays an estimate, so it follows the gearing.
  if (!state.previous.driveSpeedAt12V?.trim()) {
    const estimated = { ...config, driveSpeedAt12V: "" };
    if (quantize(speed, 3) === Number(statedDriveSpeed(estimated, deriveConstraints(estimated)))) config.driveSpeedAt12V = "";
  }
}

function readMecanum(reader: ChainReader, state: ReadState, text: string, language: SourceLanguage): void {
  const { config } = state;
  let efficiency = DEFAULT_STRAFE_EFFICIENCY, margin = 0, offsets: [string, string][] | undefined;
  reader.builder(state, text, "MecanumConfigs", "withMecanum", (name, args) => {
    if (name === "strafeEfficiency") {
      efficiency = reader.positive(args, PLAIN, "Strafe efficiency");
      if (efficiency > 1) unsupported("Strafe efficiency must be at most 1.");
      reader.note(state, "strafeEfficiency", args, PLAIN);
    } else if (name === "margin") {
      margin = reader.nonnegative(args, PLAIN, "Mecanum margin");
      if (margin >= 1) unsupported("Mecanum margin must be below 1.");
      reader.note(state, "mecanumMargin", args, PLAIN);
    } else if (name === "wheelOffsets") { offsets = offsetPositions(reader, args, language); noteTranslationType(state, args, language); }
    else unsupported(`${name} is not a mecanum setting.`);
  });
  const held = (name: string) => heldMember(state, "withMecanum", name);
  const was = state.previous;
  Object.assign(config, { drivetrainType: "mecanum",
    strafeEfficiency: held("strafeEfficiency") ? was.strafeEfficiency : String(efficiency),
    mecanumMargin: held("margin") ? was.mecanumMargin : String(margin),
    mecanumWheelOffsets: held("wheelOffsets") ? was.mecanumWheelOffsets : offsets !== undefined });
  if (offsets) applyOffsets(reader, state, offsets);
}

const CORNER_KEYS: Readonly<Record<string, "fl" | "fr" | "bl" | "br">> = {
  FRONT_LEFT: "fl", FRONT_RIGHT: "fr", BACK_LEFT: "bl", BACK_RIGHT: "br",
  FrontLeft: "fl", FrontRight: "fr", BackLeft: "bl", BackRight: "br",
};

function readBumpers(reader: ChainReader, state: ReadState, text: string): void {
  const { config } = state;
  let common = "0 m", general: CornerStyle | undefined;
  const sides: Partial<Record<"front" | "back" | "left" | "right", string>> = {};
  const corners: Partial<Record<"fl" | "fr" | "bl" | "br", CornerStyle>> = {};
  const sizes: { round?: number; chamfer?: number } = {};
  let commonSource: string | undefined;
  /** a corner size; the GUI holds one radius and one chamfer, so a second value stays as written. */
  const cornerSize = (style: "round" | "chamfer", args: string, key = `bumper.${style === "round" ? "radius" : "chamfer"}`) => {
    const value = reader.positive(args, LENGTH, "Corner size");
    if (sizes[style] !== undefined && sizes[style] !== value) unsupported("corner sizes differ.");
    sizes[style] = value;
    reader.note(state, key, args, LENGTH);
  };
  const cornerKey = (arg: string) => {
    const member = reader.member(arg);
    const key = CORNER_KEYS[member.at(-1)!];
    if (!key || (member.length > 1 && member.at(-2) !== "Corner")) unsupported("unsupported bumper corner.");
    return key;
  };
  reader.builder(state, text, "BumperConfigs", "withBumpers", (name, args) => {
    const side = /^(front|back|left|right)Thickness$/.exec(name)?.[1] as "front" | "back" | "left" | "right" | undefined;
    if (name === "thickness") {
      common = meters(reader.nonnegative(args, LENGTH, "Bumper thickness"));
      commonSource = args;
      reader.note(state, "bumper.thickness", args, LENGTH);
    }
    else if (side) {
      sides[side] = meters(reader.nonnegative(args, LENGTH, `${side} bumper`));
      reader.from(state, `bumper${side[0].toUpperCase()}${side.slice(1)}`, args, LENGTH);
    } else if (name === "roundCorners") { cornerSize("round", args); general = "round"; }
    else if (name === "chamferCorners") { cornerSize("chamfer", args); general = "chamfer"; }
    else if (name === "roundCorner" || name === "chamferCorner") {
      const [corner, size] = reader.args(args, 2);
      const key = cornerKey(corner), style = name === "roundCorner" ? "round" : "chamfer";
      cornerSize(style, size, `bumper.corner.${key}`);
      corners[key] = style;
    } else if (name === "squareCorner") corners[cornerKey(args)] = "square";
    else unsupported(`${name} is not a bumper setting.`);
  });
  for (const key of ["Front", "Back", "Left", "Right"]) {
    const side = key.toLowerCase() as "front";
    if (commonSource !== undefined && !sides[side]) state.sources.set(`bumper${key}`, { text: commonSource, units: LENGTH });
  }
  // what a kept line sets stays as the editor holds it.
  const held = (name: string) => heldMember(state, "withBumpers", name);
  const before = state.previous.bumper;
  const thick = (side: "front" | "back" | "left" | "right") => sides[side]
    ?? (held(`${side}Thickness`) || held("thickness") ? before[side] : common);
  const heldShape = held("roundCorners") || held("chamferCorners");
  const perCorner = Object.keys(corners).length > 0 || heldShape && before.perCorner;
  const shape = (key: "fl" | "fr" | "bl" | "br"): CornerStyle => corners[key] ?? general
    ?? (heldShape ? (before.perCorner ? before.corners[key] : before.style) : "square");
  config.bumper = { ...config.bumper, front: thick("front"), back: thick("back"), left: thick("left"), right: thick("right"),
    style: general ?? (heldShape ? before.style : "square"), perCorner, corners: { fl: shape("fl"), fr: shape("fr"), bl: shape("bl"), br: shape("br") },
    ...(sizes.round !== undefined ? { radius: meters(sizes.round) } : {}), ...(sizes.chamfer !== undefined ? { chamfer: meters(sizes.chamfer) } : {}) };
}

function readLimits(reader: ChainReader, state: ReadState, text: string): void {
  const { config, stated } = state;
  let velocity: number | undefined, acceleration: number | undefined;
  reader.builder(state, text, "LimitsConfigs", "withLimits", (name, args) => {
    if (name === "maxVelocity") { stated.maxV = reader.positive(args, SPEED, "Maximum velocity"); reader.note(state, "maxV", args, SPEED); }
    else if (name === "maxAcceleration") { stated.maxA = reader.positive(args, ACCELERATION, "Maximum acceleration"); reader.note(state, "maxA", args, ACCELERATION); }
    else if (name === "maxCentripetal") { stated.maxC = reader.positive(args, ACCELERATION, "Maximum centripetal acceleration"); reader.note(state, "maxC", args, ACCELERATION); }
    else if (name === "maxAngularVelocity") { velocity = reader.positive(args, TURN_RATE, "Angular velocity"); reader.from(state, "maxAngularVelocityRadS", args, TURN_RATE); }
    else if (name === "maxAngularAcceleration") { acceleration = reader.positive(args, TURN_ACCELERATION, "Angular acceleration"); reader.from(state, "maxAngularAccelerationRadS2", args, TURN_ACCELERATION); }
    else unsupported(`${name} is not a limit.`);
  });
  const was = state.previous, sources = angularLimitSources(was);
  const heldVelocity = heldMember(state, "withLimits", "maxAngularVelocity"), heldAcceleration = heldMember(state, "withLimits", "maxAngularAcceleration");
  config.maxAngularVelocityRadS = heldVelocity ? was.maxAngularVelocityRadS ?? 0 : velocity ?? 0;
  config.maxAngularAccelerationRadS2 = heldAcceleration ? was.maxAngularAccelerationRadS2 ?? 0 : acceleration ?? 0;
  config.autoAngularLimits = { velocity: heldVelocity ? sources.velocity : velocity === undefined,
    acceleration: heldAcceleration ? sources.acceleration : acceleration === undefined };
}

function readMeasured(reader: ChainReader, state: ReadState, text: string): void {
  const measured: MeasuredTuning = {};
  const acceleration: NonNullable<MeasuredTuning["acceleration"]> = [], turning: NonNullable<MeasuredTuning["turning"]> = [];
  const read = (key: string, args: string, units: Units, label: string, least: "positive" | "nonnegative" = "positive") => {
    const value = least === "positive" ? reader.positive(args, units, label) : reader.nonnegative(args, units, label);
    reader.note(state, `measured.${key}`, args, units);
    return value;
  };
  reader.builder(state, text, "MeasuredConfigs", "withMeasured", (name, args) => {
    if (name === "maxVelocity") measured.maxVelocity = read(name, args, SPEED, "Measured velocity");
    else if (name === "maxAcceleration") measured.maxAcceleration = read(name, args, ACCELERATION, "Measured acceleration");
    else if (name === "maxDeceleration") measured.maxDeceleration = read(name, args, ACCELERATION, "Measured deceleration");
    else if (name === "maxAngularVelocity") measured.maxAngularVelocity = read(name, args, TURN_RATE, "Measured turn rate");
    else if (name === "maxAngularAcceleration") measured.maxAngularAcceleration = read(name, args, TURN_ACCELERATION, "Measured turn acceleration");
    else if (name === "accelerationAt") {
      const [speed, value] = reader.args(args, 2), at = `acceleration.${acceleration.length}`;
      acceleration.push({ speed: read(`${at}.speed`, speed, SPEED, "Curve speed", "nonnegative"), acceleration: read(`${at}.acceleration`, value, ACCELERATION, "Curve acceleration") });
    } else if (name === "turningAt") {
      const [speed, rate, value] = reader.args(args, 3), at = `turning.${turning.length}`;
      turning.push({ speed: read(`${at}.speed`, speed, SPEED, "Curve speed", "nonnegative"), rate: read(`${at}.rate`, rate, TURN_RATE, "Curve turn rate"),
        acceleration: read(`${at}.acceleration`, value, TURN_ACCELERATION, "Curve turn acceleration") });
    } else if (name === "lag") measured.lag = read(name, args, TIME, "Measured lag", "nonnegative");
    else if (name === "steeringLag") measured.steeringLag = read(name, args, TIME, "Measured steering lag", "nonnegative");
    else unsupported(`${name} is not a measured limit.`);
  });
  if (acceleration.length) measured.acceleration = acceleration;
  if (turning.length) measured.turning = turning;
  state.tuning.measured = measured;
}

/**
 * PID gains as written: Java's two-argument form is kP and kD, Python's and
 * C++'s kP and kI. A variable inside `PIDConstants` stays in its place beside
 * gains that are numbers; a bare supplier leaves the whole call to the team.
 */
function readGains(reader: ChainReader, state: ReadState, axis: "translation" | "rotation", text: string, language: SourceLanguage): PidGains {
  const trimmed = text.trim();
  const constructed = new RegExp(String.raw`^(?:new\s+)?${TEMPO_OWNER}(?:PIDConstants|PidConstants)\s*[({]`).test(trimmed);
  const gain = (name: keyof PidGains, value: string | undefined) => {
    if (value === undefined) return 0;
    if (constructed && reader.variable(value, PLAIN)) {
      reader.hold(state, `pid.${axis}.${name}`, value, PLAIN);
      return state.previous.tuning?.pid?.[axis][name] ?? DEFAULT_PID[axis][name];
    }
    const number = reader.number(value, PLAIN, "PID gain");
    reader.note(state, `pid.${axis}.${name}`, value, PLAIN);
    return number;
  };
  const inner = new RegExp(String.raw`^(?:new\s+)?${TEMPO_OWNER}(?:PIDConstants|PidConstants)\s*[({]([\s\S]*)[)}]$`).exec(trimmed)?.[1];
  if (inner === undefined) return { p: gain("p", trimmed), i: 0, d: 0 };
  const args = splitArguments(inner, language);
  if (!args.length || args.length > 3) unsupported("PID constants take one to three gains.");
  // Python names a gain with a keyword and C++ with a designator.
  const naming = language === "python" ? /^k([pid])\s*=(?!=)\s*([\s\S]+)$/ : language === "cpp" ? /^\.\s*k([pid])\s*=\s*([\s\S]+)$/ : null;
  const named: Partial<Record<keyof PidGains, string>> = {};
  const positional: string[] = [];
  for (const arg of args) {
    const match = naming?.exec(arg);
    if (match) named[match[1] as keyof PidGains] = match[2].trim();
    else positional.push(arg);
  }
  const order: (keyof PidGains)[] = positional.length === 2 && language === "java" ? ["p", "d"] : ["p", "i", "d"];
  positional.forEach((arg, index) => { named[order[index]] = arg; });
  return { p: gain("p", named.p), i: gain("i", named.i), d: gain("d", named.d) };
}

function readPlanning(reader: ChainReader, state: ReadState, text: string): void {
  const planning: PlanningTuning = {};
  reader.builder(state, text, "PlanningConfigs", "withPlanning", (name, args) => {
    if (name === "preplanAhead") {
      const units = reader.nonnegative(args, PLAIN, "Preplan units");
      if (!Number.isInteger(units)) unsupported("Preplan units must be whole.");
      planning.preplanAhead = units;
      reader.note(state, "planning.preplanAhead", args, PLAIN);
    } else if (name === "inBackground") planning.inBackground = reader.bool(args);
    else if (name === "warmWhileDisabled") planning.warmWhileDisabled = reader.bool(args);
    else unsupported(`${name} is not a planning setting.`);
  });
  state.tuning.planning = planning;
}

function readReplanning(reader: ChainReader, state: ReadState, text: string, language: SourceLanguage): void {
  const code = sourceMask(text, language).code;
  if (new RegExp(String.raw`^\s*${TEMPO_OWNER}ReplanningConfigs\s*(?:\.|::)\s*off\s*\(\s*\)\s*$`).test(code)) { state.tuning.replanning = { off: true }; return; }
  const replanning: ReplanningTuning = {};
  reader.builder(state, text, "ReplanningConfigs", "withReplanning", (name, args) => {
    if (name === "drift") {
      const sensitivity = /(?:^|\.|::)\s*(HIGH|LOW|High|Low)\s*$/.test(args.trim()) && /Sensitivity/.test(args) ? args.trim().slice(-4).replace(/\W/g, "").toLowerCase() : null;
      replanning.drift = sensitivity === "high" || sensitivity === "low" ? sensitivity : reader.positive(args, LENGTH, "Replan drift");
      if (typeof replanning.drift === "number") reader.note(state, "replanning.drift", args, LENGTH);
    } else if (name === "rate") { replanning.rate = reader.positive(args, FREQUENCY, "Replan rate"); reader.note(state, "replanning.rate", args, FREQUENCY); }
    else if (name === "blend") { replanning.blend = reader.nonnegative(args, TIME, "Replan blend"); reader.note(state, "replanning.blend", args, TIME); }
    else if (name === "openingFirst") replanning.openingFirst = reader.bool(args);
    else if (name === "mode") {
      const member = reader.member(args).at(-1);
      if (member === "NEW_PATH" || member === "NewPath") replanning.mode = "new";
      else if (member === "REJOIN_PATH" || member === "RejoinPath") replanning.mode = "rejoin";
      else unsupported("unsupported replan mode.");
    } else unsupported(`${name} is not a replanning setting.`);
  });
  state.tuning.replanning = replanning;
}

function readTerrain(reader: ChainReader, state: ReadState, text: string): void {
  const terrain: TerrainTuning = {};
  const caps: NonNullable<TerrainTuning["caps"]> = [];
  reader.builder(state, text, "TerrainConfigs", "withTerrain", (name, args) => {
    if (name === "defaultCap") { terrain.defaultCap = reader.positive(args, SPEED, "Terrain cap"); reader.note(state, "terrain.defaultCap", args, SPEED); }
    else if (name === "cap") {
      const [id, value] = reader.args(args, 2);
      const literal = /^"((?:[^"\\]|\\.)*)"$/.exec(id.trim());
      if (!literal) unsupported("a terrain id must be a string literal.");
      const capId = JSON.parse(`"${literal[1]}"`) as string;
      caps.push({ id: capId, mps: reader.positive(value, SPEED, "Terrain cap") });
      reader.note(state, `terrain.cap.${capId}`, value, SPEED);
    } else unsupported(`${name} is not a terrain setting.`);
  });
  if (caps.length) terrain.caps = caps;
  state.tuning.terrain = terrain;
}

/** A bundled pack's id from its constant in any binding's spelling. */
function readGamePack(reader: ChainReader, text: string): string {
  const parts = reader.member(text);
  if (parts.at(-2) !== "GamePacks") unsupported("expected a bundled game pack.");
  const member = parts.at(-1)!;
  const pack = BUNDLED_PACKS.find((entry) => entry.id.replaceAll("-", "_").toUpperCase() === member
    || `k${entry.id.split("-").map((part) => part[0].toUpperCase() + part.slice(1)).join("")}` === member);
  if (!pack) unsupported(`${member} is not a bundled game pack.`);
  return pack.id;
}

const DRIVE_CALLS: readonly string[] = ["withModule", "withTank", "withMecanum"];
const DRIVE_TYPES: Readonly<Record<string, RobotConfig["drivetrainType"]>> = { withModule: "swerve", withTank: "differential", withMecanum: "mecanum" };

/** Reads one chain call into `state`. Throws, leaving the caller to keep the line, on anything it does not understand. */
function readCall(reader: ChainReader, state: ReadState, name: string, args: string, language: SourceLanguage, constants: Readonly<Record<string, number>>): void {
  const { tuning } = state;
  switch (name) {
    case "withModule": readModule(reader, state, reader.args(args, 1)[0], language); return;
    case "withTank": readTank(reader, state, reader.args(args, 1)[0]); return;
    case "withMecanum": readMecanum(reader, state, reader.args(args, 1)[0], language); return;
    case "withModuleOffsets": {
      if (splitArguments(args, language).length === 1 && language === "java") { namedOffsets(state, args, constants); unsupported("named offsets stay as written."); }
      applyOffsets(reader, state, offsetPositions(reader, args, language));
      noteTranslationType(state, args, language);
      return;
    }
    case "withMass": {
      const [mass] = reader.args(args, 1);
      state.config.mass = `${reader.positive(mass, MASS, "Robot mass")} kg`;
      reader.from(state, "mass", mass, MASS);
      return;
    }
    case "withFrame": {
      const [width, length] = reader.args(args, 2);
      state.config.drivetrain = { width: meters(reader.positive(width, LENGTH, "Frame width")), length: meters(reader.positive(length, LENGTH, "Frame length")) };
      reader.from(state, "frameWidth", width, LENGTH);
      reader.from(state, "frameLength", length, LENGTH);
      return;
    }
    case "withBumpers": readBumpers(reader, state, reader.args(args, 1)[0]); return;
    case "withLimits": readLimits(reader, state, reader.args(args, 1)[0]); return;
    case "withMeasured": readMeasured(reader, state, reader.args(args, 1)[0]); return;
    case "withPID": {
      const [translation, rotation] = reader.args(args, 2);
      tuning.pid = { translation: readGains(reader, state, "translation", translation, language), rotation: readGains(reader, state, "rotation", rotation, language) };
      return;
    }
    case "withTolerance": {
      const [distance, angle] = reader.args(args, 2);
      const heldDistance = reader.variable(distance, LENGTH), heldAngle = reader.variable(angle, ANGLE);
      if (heldDistance && heldAngle) unsupported("both tolerances are variables.");
      const was = state.previous.tuning;
      if (heldDistance) { reader.hold(state, "toleranceM", distance, LENGTH); tuning.toleranceM = was?.toleranceM; }
      else { tuning.toleranceM = reader.positive(distance, LENGTH, "Translation tolerance"); reader.note(state, "toleranceM", distance, LENGTH); }
      if (heldAngle) { reader.hold(state, "toleranceRad", angle, ANGLE); tuning.toleranceRad = was?.toleranceRad; }
      else { tuning.toleranceRad = reader.positive(angle, ANGLE, "Rotation tolerance"); reader.note(state, "toleranceRad", angle, ANGLE); }
      return;
    }
    case "withLag": {
      const [lag] = reader.args(args, 1);
      tuning.lagS = reader.nonnegative(lag, TIME, "Lag");
      reader.note(state, "lagS", lag, TIME);
      return;
    }
    case "withObstacleMargin": {
      const [margin] = reader.args(args, 1);
      state.config.obstacleMarginM = reader.nonnegative(margin, LENGTH, "Obstacle margin");
      reader.note(state, "obstacleMarginM", margin, LENGTH);
      return;
    }
    case "withPlanning": readPlanning(reader, state, reader.args(args, 1)[0]); return;
    case "withReplanning": readReplanning(reader, state, reader.args(args, 1)[0], language); return;
    case "withTerrain": readTerrain(reader, state, reader.args(args, 1)[0]); return;
    case "withGamePack": tuning.gamePack = readGamePack(reader, reader.args(args, 1)[0]); return;
    default: unsupported(`${name} is not a config setting.`);
  }
}

/** the whole lines from `start` through `end`; the config's statement shares no line with other code. */
function lines(source: string, code: string, start: number, end: number): { start: number; end: number } {
  const lineStart = Math.max(source.lastIndexOf("\n", start - 1), source.lastIndexOf("\r", start - 1)) + 1;
  if (!/^[\t ]*$/.test(source.slice(lineStart, start))) unsupported("configuration statements must start on separate lines.");
  // a comment after the statement shares its line; masked, it reads as blank.
  const rest = /^[\t ]*(\r\n|\r|\n|$)/.exec(code.slice(end));
  if (!rest) unsupported("configuration statements must end on separate lines.");
  return { start: lineStart, end: end + rest[0].length };
}

function validateJavaConfigImports(code: string): void {
  const allowed = new Map<string, string[]>([["Tempo", ["com.tempo.Tempo"]], ["Math", ["java.lang.Math"]]]);
  for (const name of ["TempoConfig", "ModuleConfigs", "TankConfigs", "TankSideConfigs", "MecanumConfigs", "BumperConfigs", "Corner", "LimitsConfigs",
    "MeasuredConfigs", "PlanningConfigs", "ReplanningConfigs", "TerrainConfigs", "SwerveModules", "WheelTread", "Sensitivity"]) allowed.set(name, [`com.tempo.config.${name}`]);
  for (const name of ["PIDConstants", "GamePacks", "ReplanMode"]) allowed.set(name, [`com.tempo.${name}`]);
  for (const [name, path] of [["DCMotor", "math.system.plant.DCMotor"], ["Translation2d", "math.geometry.Translation2d"], ["Units", "math.util.Units"],
    ["UnitConversions", "math.util.UnitConversions"]]) {
    allowed.set(name, [`edu.wpi.first.${path}`, `org.wpilib.${path}`]);
  }
  // WPILib 2027 moved DCMotor out of the plant package.
  allowed.get("DCMotor")!.push("org.wpilib.math.system.DCMotor");
  for (const name of new Set([...Object.keys({ ...LENGTH, ...MASS, ...TIME, ...CURRENT, ...SPEED, ...ACCELERATION, ...ANGLE, ...TURN_RATE, ...TURN_ACCELERATION, ...FREQUENCY })
    .filter((key) => key.endsWith(".of")).map((key) => key.slice(0, -3))])) {
    allowed.set(name, [`edu.wpi.first.units.Units.${name}`, `org.wpilib.units.Units.${name}`]);
  }
  const body = code.replace(/\bimport\s+(?:static\s+)?[\w.$*]+\s*;/g, "");
  for (const match of code.matchAll(/\bimport\s+(?:static\s+)?([\w.$]+)\s*;/g)) {
    const name = match[1].split(".").at(-1)!, owners = allowed.get(name);
    if (owners && !owners.includes(match[1]) && new RegExp(`\\b${name}\\b`).test(body)) {
      unsupported(`import ${match[1]} conflicts with the supported ${name} configuration type.`);
    }
  }
  for (const name of allowed.keys()) {
    if (new RegExp(`\\b(?:class|interface|enum|record)\\s+${name}\\b`).test(body)) unsupported(`local type ${name} shadows a supported configuration type.`);
  }
}

/**
 * A number's source as an expression of constants: each name as the
 * declaration it means in `references`, the scope of the file it was read
 * from, and a name the scope doesn't resolve makes it none. Given values
 * alone, with no scope to say what a name means, a name stands for the
 * longest qualified name of the same value the values hold for it.
 */
function numericSourceReference(value: Expression, constants: Readonly<Record<string, number>>, references?: Readonly<Record<string, string>>): string | null {
  if (typeof value === "number") return String(value);
  const unwrapped = sourceBeforeQuantization(value);
  if (unwrapped) return numericSourceReference(unwrapped, constants, references);
  const operator = /^\$(?:integer|unknown)?([+*/-])$/.exec(value.name)?.[1];
  if (operator && value.args?.length === 2) {
    const operand = (argument: Expression) => typeof argument === "number" && Number.isInteger(argument) && value.name === "$/"
      ? `${argument}.0` : numericSourceReference(argument, constants, references);
    const left = operand(value.args[0]), right = operand(value.args[1]);
    return left !== null && right !== null ? `(${left} ${operator} ${right})` : null;
  }
  if ((value.name === "$negate" || value.name === "$positive") && value.args?.length === 1) {
    const argument = numericSourceReference(value.args[0], constants, references);
    return argument !== null ? `(${value.name === "$negate" ? "-" : "+"}${argument})` : null;
  }
  const expression = expressionText(value);
  if (!Object.hasOwn(constants, expression)) return null;
  if (references) return references[expression] ?? null;
  const qualified = Object.keys(constants).filter((key) => key.endsWith(`.${expression}`) && constants[key] === constants[expression]);
  const longest = qualified.filter((key) => !qualified.some((other) => other.length > key.length && other.endsWith(`.${key}`)));
  return longest.length === 1 ? longest[0] : longest.length === 0 ? expression : null;
}

/** A reference inside a unit call, as an SI expression: `Pounds.of(Constants.m)` is `(Constants.m * 0.45359237)`. */
function unitReference(value: Expression, units: Units, constants: Readonly<Record<string, number>>, references?: Readonly<Record<string, string>>): string | null {
  if (typeof value !== "number" && value.args?.length === 1 && !value.next.length) {
    const factor = units[unitName(value.name)];
    if (factor !== undefined) {
      const inner = numericSourceReference(value.args[0], constants, references);
      if (inner === null) return null;
      return factor === 1 ? inner : `(${inner} * ${factor})`;
    }
  }
  return numericSourceReference(value, constants, references);
}

/** Recognize the generated rounding expression before restoring its external constant binding. */
function sourceBeforeQuantization(value: Expression): Expression | null {
  if (typeof value === "number" || value.name !== "$+" || value.args?.length !== 2 || value.args[1] !== 0) return null;
  const divided = value.args[0];
  if (typeof divided === "number" || divided.name !== "$/" || divided.args?.length !== 2) return null;
  const [copy, scale] = divided.args;
  if (scale !== 1000 && scale !== 10000 || typeof copy === "number" || !/^(?:java\.lang\.)?Math\.copySign$/.test(copy.name) || copy.args?.length !== 2) return null;
  const original = copy.args[1];
  const math = copy.name.slice(0, -"copySign".length);
  const call = (name: string, ...args: Expression[]): Expression => ({ name, args, next: [] });
  for (const operand of [call("$double", original), original]) {
    const magnitude = call("$*", call(`${math}abs`, operand), scale);
    const corrected = call("$+", magnitude, call("$/", magnitude, 4503599627370496));
    const expected = call("$+", call("$/", call(`${math}copySign`,
      call(`${math}floor`, call("$+", corrected, 0.5)), original), scale), 0);
    if (JSON.stringify(value) === JSON.stringify(expected)) return original;
  }
  return null;
}

/**
 * The scope of the file a config is read from: what each name the file can
 * use means, by the expression of its declaration in the connected catalog,
 * and the catalog values those expressions take (`sourceConstantScope`).
 */
export interface ConstantScope { references: Readonly<Record<string, string>>; catalog: Readonly<Record<string, number>> }

/** a C++ scope's names with `.` between their parts, as the parser reads them; two names that read alike and mean different declarations mean none. */
function dottedScope(constants: Readonly<Record<string, number>>, scope: ConstantScope | undefined) {
  const values: Record<string, number> = {}, references: Record<string, string> = {}, clashes = new Set<string>();
  for (const [name, value] of Object.entries(constants)) {
    const dotted = name.replace(/^::/, "").replaceAll("::", ".");
    const reference = scope?.references[name] ?? name;
    if (Object.hasOwn(references, dotted) && references[dotted] !== reference) clashes.add(dotted);
    values[dotted] = value;
    references[dotted] = reference;
  }
  for (const name of clashes) { delete values[name]; delete references[name]; }
  return { values, scope: scope ? { ...scope, references } : undefined };
}

/**
 * Bindings follow reference expressions in their source fields; literal
 * replacements detach them. With the file's `scope`, a reference reads as the
 * expression of the declaration each name means there, which a refresh of the
 * connected files evaluates, and it must evaluate to the value read; a name
 * the scope doesn't resolve binds nothing. Returns each bound setting's
 * expression.
 */
function retainedSourceBindings(config: RobotConfig, previous: RobotConfig, sources: ReadState["sources"], constants: Readonly<Record<string, number>>,
  language: SourceLanguage, scope?: ConstantScope): Record<string, string> {
  if (language === "cpp") ({ values: constants, scope } = dottedScope(constants, scope));
  const retained: Record<string, RobotConstantReference> = {};
  const previousBindings = normalizeRobotConstantBindings(previous.constantBindings, previous);
  for (const field of ROBOT_CONSTANT_FIELDS) {
    const binding = previousBindings?.[field.key];
    const value = field.get(config);
    if (!field.accepts(value)) continue;
    if (field.key === "momentOfInertiaKgM2") { if (binding) retained[field.key] = binding; continue; }
    const source = sources.get(field.key);
    // a mecanum config states no mass or wheel hardware; those bindings stay with the editor's values.
    if (!source) { if (binding && config.drivetrainType === "mecanum") retained[field.key] = binding; continue; }
    if (!binding && !Object.keys(constants).length) continue;
    let reference: string | null;
    try { reference = unitReference(new ExpressionParser(source.text, {}, {}, new Set(), language).parse(), source.units, constants, scope?.references); }
    catch { continue; }
    if (!reference || !isRobotConstantExpression(reference)) continue;
    let resolved: number;
    try { resolved = evaluateConfigNumber(reference, scope ? scope.catalog : constants); }
    catch { continue; }
    const places = fieldPlaces(field);
    if (quantize(resolved, places) !== quantize(value, places)) continue;
    const retainedExpression = binding && JSON.stringify(new ExpressionParser(decimalRatios(binding.expression)).parse())
      === JSON.stringify(new ExpressionParser(reference).parse()) ? binding.expression : reference;
    retained[field.key] = { expression: retainedExpression, value: resolved };
  }
  config.constantBindings = normalizeRobotConstantBindings(retained, config);
  return Object.fromEntries(Object.entries(config.constantBindings ?? {}).filter(([key]) => sources.has(key)).map(([key, binding]) => [key, binding.expression]));
}

/** The imports the kept lines need, from the file they were read from. */
function keptImports(kept: readonly KeptCall[], source: string, language: SourceLanguage): string[] {
  const text = kept.filter((call) => call.name).map((call) => call.text).join("\n");
  if (!text) return [];
  const found = importsFor(text, source.replace(/\r\n?/g, "\n"), language);
  if (language !== "python") return found;
  // importsFor leaves Tempo's own Python names to the generated import; a kept line can name one that import doesn't cover.
  const names = new Set(identifiers(text, "python").map((identifier) => identifier.name));
  const masked = sourceMask(source, "python").code;
  const tempo = [...masked.matchAll(/^from[\t ]+tempo(?:\.[\w.]+)?[\t ]+import[\t ]+(\([^)]*\)|[^\r\n]+)/gm)].flatMap((match) =>
    match[1].replace(/[()]/g, "").split(",").map((item) => item.trim().split(/\s+as\s+/)[0]).filter((name) => names.has(name)));
  return tempo.length ? [...found, `from tempo import ${[...new Set(tempo)].join(", ")}`] : found;
}

const TUNING_GROUPS = [["withMeasured", "measured"], ["withPlanning", "planning"], ["withReplanning", "replanning"], ["withTerrain", "terrain"]] as const;
const LIMIT_MEMBERS: readonly (readonly [string, LimitKey])[] = [["maxVelocity", "maxV"], ["maxAcceleration", "maxA"], ["maxCentripetal", "maxC"]];

/**
 * Settings a kept line sets keep the values the editor holds, since the line
 * can't be read for new ones. Returns the path limits among them.
 */
function keepHeldValues(state: ReadState): LimitKey[] {
  const { config, tuning, previous } = state;
  const was = previous.tuning ?? {};
  const onChain = new Set(state.kept.filter((call) => call.group === null && call.name).map((call) => call.name));
  if (onChain.has("withBumpers")) config.bumper = structuredClone(previous.bumper);
  if (onChain.has("withObstacleMargin")) config.obstacleMarginM = previous.obstacleMarginM;
  if (onChain.has("withPID") || onChain.has("withTunablePID")) tuning.pid = was.pid;
  if (onChain.has("withTolerance")) { tuning.toleranceM = was.toleranceM; tuning.toleranceRad = was.toleranceRad; }
  if (onChain.has("withLag")) tuning.lagS = was.lagS;
  if (onChain.has("withGamePack")) tuning.gamePack = was.gamePack;
  for (const [call, key] of TUNING_GROUPS) {
    if (onChain.has(call)) { Object.assign(tuning, { [key]: was[key] }); continue; }
    const before = (was[key] ?? {}) as Record<string, unknown>;
    for (const member of state.kept.filter((entry) => entry.group === call && Object.hasOwn(before, entry.name))) {
      Object.assign(tuning, { [key]: { ...tuning[key], [member.name]: before[member.name] } });
    }
  }
  if (onChain.has("withLimits")) {
    config.maxAngularVelocityRadS = previous.maxAngularVelocityRadS;
    config.maxAngularAccelerationRadS2 = previous.maxAngularAccelerationRadS2;
    config.autoAngularLimits = angularLimitSources(previous);
    return ["maxV", "maxA", "maxC"];
  }
  return LIMIT_MEMBERS.filter(([member]) => heldMember(state, "withLimits", member)).map(([, key]) => key);
}

/**
 * An angular limit stated at its calculated value is the calculated limit: a
 * mecanum config states them all, and a swerve config states the acceleration
 * a set inertia gives, since the library has no inertia setting.
 */
function statedAtCalculated(config: RobotConfig): void {
  const mecanum = config.drivetrainType === "mecanum";
  if (!mecanum && !(config.drivetrainType === "swerve" && config.momentOfInertiaKgM2)) return;
  if (robotConfigurationIssue(config)) return;
  const calculated = configuredAngularLimits({ ...config, autoAngularLimits: { velocity: true, acceleration: true } });
  const sources = angularLimitSources(config);
  const same = (value: number | undefined, derived: number) => value !== undefined && value > 0 && quantize(value, 4) === quantize(derived, 4);
  if (mecanum && !sources.velocity && same(config.maxAngularVelocityRadS, calculated.maxAngularVelocityRadS)) {
    config.maxAngularVelocityRadS = 0;
    sources.velocity = true;
  }
  if (!sources.acceleration && same(config.maxAngularAccelerationRadS2, calculated.maxAngularAccelerationRadS2)) {
    config.maxAngularAccelerationRadS2 = 0;
    sources.acceleration = true;
  }
  config.autoAngularLimits = sources;
}

/** How a number is written in a unit, when it is one unit call or C++ unit literal around one value. */
function writtenUnit(text: string, units: Units, language: SourceLanguage): WrittenUnit | undefined {
  const trimmed = text.trim();
  const sign = /^[+-]\s*/.exec(trimmed)?.[0] ?? "";
  const body = trimmed.slice(sign.length);
  if (language === "cpp") {
    const suffix = /^(?:\d+\.?\d*|\.\d+)(?:[eE][+-]?\d+)?(_[A-Za-z_]+)$/.exec(body)?.[1];
    const factor = suffix ? units[CPP_UNIT_SUFFIXES[suffix] ?? ""] : undefined;
    if (suffix && factor !== undefined) return { prefix: "", suffix, factor, outerSign: true };
  }
  const call = /^((?:::)?[A-Za-z_$][\w$]*(?:\s*(?:\.|::)\s*[A-Za-z_$][\w$]*)*)\s*\(/.exec(body);
  if (!call || !body.endsWith(")") || closingBracket(sourceMask(body, language).code, call[0].length - 1) !== body.length - 1) return undefined;
  let parsed: Expression;
  try { parsed = new ExpressionParser(body, {}, {}, new Set(), language).parse(); } catch { return undefined; }
  if (typeof parsed === "number" || parsed.args?.length !== 1 || parsed.next.length) return undefined;
  const factor = units[unitName(parsed.name)];
  return factor === undefined ? undefined : { prefix: body.slice(0, call[0].length), suffix: ")", factor, outerSign: sign !== "" };
}

/** Python 2027 spells DCMotor factories in snake_case, and Java 2027 beta renames one; compared in the spelling the generator writes. */
const PYTHON_2026_MEMBERS = new Map(Object.entries(PYTHON_MEMBERS).map(([name, spelled]) => [spelled as string, name]));
const JAVA_2026_MEMBERS = new Map(Object.entries(JAVA_MEMBERS).map(([name, spelled]) => [spelled as string, name]));
const generatorSpelling = (text: string, language: SourceLanguage) => {
  const older = language === "python" ? PYTHON_2026_MEMBERS : language === "java" ? JAVA_2026_MEMBERS : null;
  return older ? text.replace(/\bDCMotor\.(\w+)\(/g, (found, name: string) => older.has(name) ? `DCMotor.${older.get(name)}(` : found) : text;
};

/**
 * The team's statement and the spelling of its numbers, which a save edits in
 * place. `written` is the text as the file holds it, where a block may name a
 * type in full. `references` are the bound settings whose text names their
 * constant, by the binding's expression. Undefined for a chain exactly as
 * Tempo writes it.
 */
function teamSpelling(state: ReadState, config: RobotConfig, source: string, written: string, language: SourceLanguage, file: string,
  references: Readonly<Record<string, string>> = {}): WrittenSource | undefined {
  const derived = deriveConstraints(config);
  const limits: RobotPathLimits = {
    maxV: state.stated.maxV ?? quantize(derived.velocityLimitMps), maxA: state.stated.maxA ?? quantize(derived.maxAccelerationMps2),
    maxC: state.stated.maxC ?? quantize(derived.maxCentripetalMps2),
    calculated: { maxV: state.stated.maxV === undefined, maxA: state.stated.maxA === undefined, maxC: state.stated.maxC === undefined },
  };
  const statedLimits = quantizeDocument(limits);
  const recorded = recordedChain(config, language, statedLimits);
  // a plain number beside a sibling in a unit stays plain, so it is recorded too.
  const inUnits = new Set([...state.numbers].filter(([, { text, units }]) => writtenUnit(text, units, language)).map(([key]) => slotFamily(key)));
  const values: Record<string, WrittenValue> = {};
  for (const [key, { text, units }] of state.numbers) {
    const number = recorded.values.get(key);
    if (!number) continue;
    const held = state.heldSlots.has(key);
    if (!held && text === number.literal && recorded.written.has(key) && !inUnits.has(slotFamily(key))) continue;
    const unit = writtenUnit(text, units, language);
    values[key] = { text, value: number.value, ...(unit ? { unit } : {}), ...(held ? { held } : {}),
      ...(Object.hasOwn(references, key) ? { reference: references[key] } : {}) };
  }
  const statement = configStatement(written, language)?.text;
  if (statement === undefined) return undefined;
  const plain = robotConfigCode({ ...config, writtenCode: undefined }, language, statedLimits);
  if (generatorSpelling(statement, language) === plain) return undefined;
  return { statement, base: recorded.snapshot, values, kept: [...state.kept], imports: statementImports(statement, source, language), ...fileSpelling(file, language) };
}

/** The years a file's names are spelled for and the imports that bind Python names to `wpimath.units`, which a year change translates by. */
function fileSpelling(file: string, language: SourceLanguage): Pick<WrittenSource, "years" | "unitImports"> {
  const years = fileYears(file, language), unitImports = wpimathUnitImports(file, language);
  return { ...(years.length ? { years } : {}), ...(unitImports.length ? { unitImports } : {}) };
}

/** The import lines the team's statement relies on, Tempo's own names the generated imports don't cover among them. */
function statementImports(statement: string, source: string, language: SourceLanguage): string[] {
  const text = source.replace(/\r\n?/g, "\n");
  const found = importsFor(statement, text, language, true);
  const unitIncludes = language === "cpp" && /\d_[A-Za-z]/.test(statement)
    ? [...text.matchAll(/^[\t ]*#[\t ]*include[\t ]*[<"][^>"\r\n]*units\/[^>"\r\n]*[>"]/gm)].map((match) => match[0].trim()) : [];
  if (language !== "python") return [...new Set([...found, ...unitIncludes])];
  const generated = new Set([...CONFIG_TYPES, ...CORE_TYPES]);
  const names = new Set(identifiers(statement, "python").map((identifier) => identifier.name));
  const tempo = [...sourceMask(text, "python").code.matchAll(/^from[\t ]+tempo(?:\.[\w.]+)?[\t ]+import[\t ]+(\([^)]*\)|[^\r\n]+)/gm)]
    .flatMap((match) => match[1].replace(/[()]/g, "").split(",").map((item) => item.trim().split(/\s+as\s+/)[0]))
    .filter((name) => names.has(name) && !generated.has(name));
  return tempo.length ? [...found, `from tempo import ${[...new Set(tempo)].join(", ")}`] : found;
}

/**
 * Reads the robot config from generated or hand-edited source: the one
 * `TempoConfig` chain the file declares. Each call is read in any order, in
 * plain SI or WPILib units. A call or builder member it does not understand,
 * and any comment in the chain, is kept as written in `keptCode` and comes
 * back on every later write. The configure call is robot code's own and is not
 * read. Null for a source with no Tempo configuration in it. `file` is the
 * whole file when `source` is a block of it. `constants` are the values of the
 * names the file can use, and `scope` what declaration each means, which
 * binds a setting to it; without a scope a setting binds to the name as
 * written.
 */
export function discoverRobotConfig(source: string, language: SourceLanguage, currentConfig: RobotConfig,
  constants: Readonly<Record<string, number>> = {}, written: string = source, file: string = source, scope?: ConstantScope): DiscoveredRobotConfig | null {
  const code = sourceMask(source, language).code;
  if (language === "java" && /\\u+[0-9a-fA-F]{4}/.test(code)) unsupported("Java Unicode escapes outside literals must be expanded before source adoption.");
  const heads = [...code.matchAll(CONSTRUCTOR[language])];
  if (!heads.length) return null;
  if (heads.length !== 1) unsupported("exactly one TempoConfig chain is required.");
  if (language === "java") validateJavaConfigImports(code);
  const head = heads[0];
  const start = statementStart(code, head.index, language);
  const { items, end } = chainAt(source, code, { index: head.index, length: head[0].length }, language);
  const range = lines(source, code, start, end);
  const reader = new ChainReader(source, language, constants, file);
  let state: ReadState = {
    config: structuredClone(currentConfig), tuning: {}, stated: {}, kept: [], previous: currentConfig, sources: new Map(), numbers: new Map(), read: new Map(), heldSlots: new Set(),
  };
  // what the chain leaves out goes back to unset; the drivetrain and frame stay as the editor holds them.
  state.config.obstacleMarginM = 0.10;
  state.config.maxAngularVelocityRadS = 0;
  state.config.maxAngularAccelerationRadS2 = 0;
  state.config.autoAngularLimits = { velocity: true, acceleration: true };
  state.config.bumper = { ...state.config.bumper, front: "0 m", back: "0 m", left: "0 m", right: "0 m", style: "square", perCorner: false,
    corners: { fl: "square", fr: "square", bl: "square", br: "square" } };
  const order = CHAIN_ORDER as readonly string[];
  let anchor: string | null = null, previous: KeptCall | null = null, readDrive: string | null = null;
  // the library keeps the last call of a setting and never merges two groups: an earlier call sets nothing and stays in the text.
  const setting = (name: string) => name === "withTunablePID" ? "withPID" : name;
  const lastCall = new Map(items.flatMap((item, index) => "call" in item ? [[setting(javaName(item.call.name)), index] as const] : []));
  for (const [index, item] of items.entries()) {
    if ("comment" in item) {
      const text = source.slice(item.comment.start, item.comment.end);
      const owner = previous as KeptCall | null;
      if (item.comment.trailing && owner) owner.text += ` ${text}`;
      else state.kept.push({ group: null, name: "", text, after: anchor, at: [index], ...(item.comment.trailing ? { trailing: true } : {}) });
      continue;
    }
    const { call } = item;
    const name = javaName(call.name);
    const args = source.slice(call.open + 1, call.close);
    const keep = () => {
      previous = { group: null, name, text: relativeText(source, call.start, call.end), after: anchor, at: [index] };
      state.kept.push(previous);
    };
    previous = null;
    if (lastCall.get(setting(name)) !== index) continue;
    // one drivetrain: a second one stays as written for the library to report.
    if (DRIVE_CALLS.includes(name) && readDrive && readDrive !== name) { keep(); continue; }
    if (name === "withModuleOffsets" && language === "java" && splitArguments(args, language).length === 1) {
      const draft = cloneState(state);
      namedOffsets(draft, args, constants);
      state = draft;
      keep();
    } else {
      const draft = cloneState(state);
      try {
        if (holdsComment(args, language)) unsupported("the call holds a comment.");
        readCall(reader, draft, name, args, language, constants);
        draft.kept = draft.kept.map((entry) => entry.at?.[0] === UNPLACED ? { ...entry, at: [index, entry.at[1]] } : entry);
        draft.read.set(name, relativeText(source, call.start, call.end));
        state = draft;
        if (DRIVE_CALLS.includes(name)) readDrive = name;
      } catch {
        keep();
        // a drivetrain call Tempo can't read still says which drivetrain this is.
        if (DRIVE_CALLS.includes(name) && !readDrive) { readDrive = name; state.config.drivetrainType = DRIVE_TYPES[name]; }
      }
    }
    if (order.includes(name)) anchor = name;
  }
  const heldLimits = keepHeldValues(state);
  const { config } = state;
  statedAtCalculated(config);
  config.tuning = compactTuning(state.tuning);
  const others = Object.fromEntries(Object.entries(currentConfig.keptCode ?? {}).filter(([lang]) => lang !== language));
  const keptSource: KeptSource | null = state.kept.length ? { calls: state.kept, imports: keptImports(state.kept, source, language), ...fileSpelling(file, language) } : null;
  const keptCode = { ...others, ...(keptSource ? { [language]: keptSource } : {}) };
  config.keptCode = Object.keys(keptCode).length ? keptCode : undefined;
  delete config.keptCodeWithheld;
  const defaults = Object.keys(state.stated).length ? state.stated : undefined;
  const issue = robotConfigurationIssue(config);
  if (issue) unsupported(issue);
  const canonical = quantizeDocument(config);
  for (const key of state.heldSlots) state.sources.delete(key);
  const references = retainedSourceBindings(canonical, currentConfig, state.sources, constants, language, scope);
  const spelling = teamSpelling(state, canonical, source, written, language, file, language === "java" ? {} : references);
  const otherSpellings = Object.fromEntries(Object.entries(currentConfig.writtenCode ?? {}).filter(([lang]) => lang !== language));
  const writtenCode = { ...otherSpellings, ...(spelling ? { [language]: spelling } : {}) };
  if (Object.keys(writtenCode).length) canonical.writtenCode = writtenCode;
  else delete canonical.writtenCode;
  const previousConfig = { ...quantizeDocument(currentConfig), constantBindings: normalizeRobotConstantBindings(currentConfig.constantBindings, currentConfig) };
  // the same settings in another spelling keep the editor's values and take the new spelling.
  const before = robotSetupCode({ ...previousConfig, constantBindings: undefined, writtenCode: undefined }, language, "2026");
  const after = robotSetupCode({ ...canonical, constantBindings: undefined, writtenCode: undefined }, language, "2026");
  const sameSource = before.config === after.config && JSON.stringify(previousConfig.constantBindings) === JSON.stringify(canonical.constantBindings);
  // kept lines carry where they sit in this text, which the same settings can hold in another order.
  const { writtenCode: _earlier, keptCode: _keptBefore, ...held } = previousConfig;
  const unchanged: RobotConfig = { ...held, ...(canonical.keptCode ? { keptCode: canonical.keptCode } : {}), ...(canonical.writtenCode ? { writtenCode: canonical.writtenCode } : {}) };
  return { config: sameSource ? unchanged : canonical, read: canonical, ...(defaults ? { defaults: quantizeDocument(defaults) } : {}),
    ...(heldLimits.length ? { heldLimits } : {}), range };
}
