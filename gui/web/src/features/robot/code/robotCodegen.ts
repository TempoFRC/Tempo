import { quantizeDocument } from "../../../units/documentPrecision";
/**
 * The robot config as one `TempoConfig` constant: a chain of `with...` calls
 * in a fixed order. A setting the team has not set is left out, as is anything
 * the library calculates. Lines of the team's chain that read-back keeps
 * (`RobotConfig.keptCode`) are written back as they were, in place of the call
 * they stand for. Once a team's file holds the config, `chainEdit` edits that
 * text and this order applies only to a call added to it.
 *
 * Java spells methods in camelCase, Python and C++ in snake_case. RobotPy 2026 spells the motor factory DCMotor.krakenX60FOC(1), which
 * robotSetupCode respells for 2027; C++ uses tempo::DcMotor::kraken_x60_foc().
 */

import type { RobotConfig, SideCfg, CornerStyle as BumperCornerStyle } from "../robotStore";
import type { Lang } from "../../../planner/types";
import { sourceMask } from "../../../code/existing";
import { parseLengthInput, parseMass, storedNumber } from "../../../units/measurements";
import { quantize } from "../../../units/precision";
import { deriveConstraints, parseDriveNumber, projectDriveMotor, resolveDriveMotor, statedFreeSpeedRadPerSec, type DerivedConstraints } from "../deriveConstraints";
import { configurationIssue, configuredSupplyCurrentLimit } from "../configurationValidation";
import { angularLimitSources, configuredAngularLimits } from "../angularLimits";
import { isStockWheel, SWERVE_PRESETS, UNMEASURED_PRESET_COF } from "../swervePresets";
import { configuredWheelCof, WHEEL_TREADS } from "../wheelTreads";
import { DEFAULT_STRAFE_EFFICIENCY } from "../robotStore";
import { mecanumMargin, mecanumWheelOffsetsSet, strafeEfficiency } from "../mecanum";
import { normalizeRobotConstantBindings, robotConstantExpression } from "../constantBindings";
import { DEFAULT_PID, DEFAULT_TOLERANCE_M, DEFAULT_TOLERANCE_RAD, keptCalls, REPEATED_MEMBERS, type KeptCall, type PidGains, type WrittenSource, type WrittenUnit } from "../tuning";
import { applySpans, ChainEditConflict, editStatement, slotToken, statedPaths, type ChainSnapshot, type SnapshotSlot, type StatementSpan } from "./chainEdit";
import type { PathLimitSources } from "../defaultLimits";

const parseLen = (value: string): number => parseLengthInput(value, "m") ?? NaN;
/** Default path limits for generated code. `calculated` names the ones Tempo works out, which the code leaves out; without it all three are stated. */
export interface RobotPathLimits { maxV: number; maxA: number; maxC: number; calculated?: PathLimitSources }

// helpers

const r = (value: number) => storedNumber(value, 3);
/** a wheel radius, stored to a tenth of a millimeter. */
const wheelNumber = (value: number) => storedNumber(value, 4);
const angularNumber = (value: number) => storedNumber(value, 4);
/** a setting entered as typed, without float noise. */
const typed = (value: number) => String(Number(value.toPrecision(12)));
/** a number that reads as a real, as curve speeds and caps are written. */
const real = (value: number) => { const text = typed(value); return /^-?\d+$/.test(text) ? `${text}.0` : text; };

function indent(code: string, spaces = 4): string {
  return code.split("\n").map((line) => line ? " ".repeat(spaces) + line : line).join("\n");
}

/** a method's name in this language: Java keeps camelCase, Python and C++ take snake_case. */
export function spelled(name: string, lang: Lang): string {
  if (lang === "java") return name;
  return name.replace("PID", "Pid").replace(/[A-Z]/g, (letter) => `_${letter.toLowerCase()}`);
}

const constructed = (type: string, lang: Lang) => lang === "java" ? `new ${type}()` : lang === "python" ? `${type}()` : `tempo::${type}{}`;
const bool = (value: boolean, lang: Lang) => lang === "python" ? (value ? "True" : "False") : String(value);
const endsInLineComment = (code: string, lang: Lang) => sourceMask(`${code}x`, lang).code.endsWith(" ");
/** `code` with `close` after it, on a line of its own when the code ends in a line comment. */
const closed = (code: string, close: string, lang: Lang) => endsInLineComment(code, lang) ? `${code}\n${close}` : `${code}${close}`;

/**
 * Writes one number of a call. `key` names the setting, `value` is what it
 * holds, and `literal` is how Tempo spells it.
 */
type Slot = ((key: string, value: number, literal: string) => string) & {
  /** a snapshot of the chain: every value is stated, as one Tempo would leave out at its default. */
  states?: (key: string, value: number) => boolean;
  /** a snapshot of the settings alone: kept lines take their members' places and add no text. */
  settingsOnly?: boolean;
};
const literalSlot: Slot = (_key, _value, literal) => literal;
const statedBy = (slot: Slot, key: string, value: number) => slot.states?.(key, value) ?? false;

const sameValue = (a: number, b: number) => Math.abs(a - b) <= 1e-9 * Math.max(1, Math.abs(a), Math.abs(b));

/** Settings of one kind share the unit the team wrote any of them in. */
export function slotFamily(key: string): string {
  if (key.startsWith("module.")) return "module";
  if (key.startsWith("bumper")) return "bumper";
  if (key.startsWith("terrain.")) return "terrain";
  if (key === "slip" || key === "supplyCurrentLimit") return "current";
  const curve = /^measured\.(acceleration|turning)\.\d+\.(\w+)$/.exec(key);
  return curve ? `measured.${curve[1]}.${curve[2]}` : key;
}

/** The decimals a setting is stored to: a wheel radius and the angular limits keep four, other quantities three. */
export const storedPlaces = (key: string) => key === "wheelRadius" || key === "maxAngularVelocityRadS" || key === "maxAngularAccelerationRadS2" ? 4 : 3;
/** Gains, tolerances, lag, measured limits, replanning and terrain caps hold what was entered, unrounded. */
export const heldExactly = (key: string) => /^(?:pid\.|tolerance|lagS$|measured\.|replanning\.|terrain\.)/.test(key);

/** `value` in the team's unit: the shortest decimal that reads back as the same stored value, or within 0.1% of an unrounded one. */
function inUnit(key: string, value: number, unit: WrittenUnit): string {
  const target = Math.abs(value), places = storedPlaces(key);
  const magnitude = target / unit.factor;
  const reads = (back: number) => heldExactly(key) ? Math.abs(back - target) <= 1e-3 * target : quantize(back, places) === quantize(target, places);
  let number = String(Number(magnitude.toPrecision(12)));
  for (let digits = 0; digits <= 8; digits++) {
    const candidate = quantize(magnitude, digits);
    if (reads(candidate * unit.factor)) { number = String(candidate); break; }
  }
  const sign = value < 0 ? "-" : "";
  return unit.outerSign ? `${sign}${unit.prefix}${number}${unit.suffix}` : `${unit.prefix}${sign}${number}${unit.suffix}`;
}

/**
 * The text of a number the user changed, in the unit the team wrote it in. A
 * held variable belongs to the team's code and a value that has not moved
 * keeps its text, as does a Python or C++ name of the constant the setting is
 * still bound to, whose value the constants file gives. With no unit to keep,
 * Tempo's spelling is used.
 */
function writtenNumber(cfg: RobotConfig, lang: Lang, { values }: WrittenSource): (key: string, value: number, literal: string) => string {
  return (key, value, literal) => {
    const own = values[key];
    if (own?.held) return own.text;
    if (own?.reference && normalizeRobotConstantBindings(cfg.constantBindings, cfg)?.[key]?.expression === own.reference) return own.text;
    const bound = robotConstantExpression(cfg, key, lang, "");
    if (own && sameValue(own.value, value) && (!bound || bound.replace(/\s/g, "") === own.text.replace(/\s/g, ""))) return own.text;
    if (bound) return literal;
    const unit = own ? own.unit : Object.entries(values).find(([other, entry]) => entry.unit && slotFamily(other) === slotFamily(key))?.[1].unit;
    return unit ? inUnit(key, value, unit) : literal;
  };
}

interface Member { name: string; text: string }

const member = (lang: Lang, name: string, ...args: string[]): Member => ({ name, text: `.${spelled(name, lang)}(${args.join(", ")})` });

/** The rows of a builder with what the team's kept lines replace taken out and those lines added, one to a row. */
function rowsWithKept(rows: Member[][], kept: readonly KeptCall[], slot: Slot): string[][] {
  const held = new Set(kept.filter((call) => call.name && !REPEATED_MEMBERS.has(call.name)).map((call) => call.name));
  const own = rows.map((row) => row.filter((entry) => !held.has(entry.name)).map((entry) => entry.text));
  return slot.settingsOnly ? own : [...own, ...kept.map((call) => [call.text])];
}

/** The widest a builder row's calls run before they wrap, which keeps a generated line within 100 columns. */
const ROW_WIDTH = 88;

/** Rows with any that runs past `ROW_WIDTH` wrapped between its calls. */
function fittedRows(rows: string[][]): string[][] {
  return rows.flatMap((row) => {
    const lines: string[][] = [[]];
    for (const entry of row) {
      const line = lines.at(-1)!;
      if (line.length && [...line, entry].join("").length > ROW_WIDTH) lines.push([entry]);
      else line.push(entry);
    }
    return lines;
  });
}

/** A builder expression: on one line when it has one row, else a row to a line under its head. */
function built(head: string, unfitted: string[][], lang: Lang, breakRows = false, fit = true): string {
  const rows = fit ? fittedRows(unfitted) : unfitted;
  const filled = rows.filter((row) => row.length);
  if (!filled.length) return head;
  const single = filled.length === 1 && !breakRows && !endsInLineComment(filled[0].join(""), lang) && !filled[0].join("").includes("\n");
  return single ? `${head}${filled[0].join("")}` : `${head}\n${filled.map((row) => indent(row.join(""))).join("\n")}`;
}

// motor factory name tables
// keyed by the display name stored in ModuleCfg.motor.

type MotorFns = { j: string; p: string; c: string };

const MOTORS: Record<string, MotorFns> = {
  "Kraken X60 (FOC)": { j: "getKrakenX60Foc",  p: "krakenX60FOC",   c: "kraken_x60_foc" },
  "Kraken X60":       { j: "getKrakenX60",      p: "krakenX60",      c: "kraken_x60" },
  "Falcon 500 (FOC)": { j: "getFalcon500Foc",   p: "falcon500FOC",   c: "falcon500_foc" },
  "Falcon 500":       { j: "getFalcon500",       p: "falcon500",      c: "falcon500" },
  "NEO Vortex":       { j: "getNeoVortex",       p: "neoVortex",      c: "neo_vortex" },
  "NEO":              { j: "getNEO",             p: "NEO",            c: "neo" },
  "CIM":              { j: "getCIM",             p: "CIM",            c: "cim" },
  "MiniCIM":          { j: "getMiniCIM",         p: "miniCIM",        c: "mini_cim" },
};

function lookupMotor(name: string): MotorFns {
  return MOTORS[resolveDriveMotor(name).name];
}

const motorCode = (motor: MotorFns, lang: Lang) => lang === "java" ? `DCMotor.${motor.j}(1)`
  : lang === "python" ? `DCMotor.${motor.p}(1)` : `tempo::DcMotor::${motor.c}()`;

function treadExpression(cfg: RobotConfig, lang: Lang): string | null {
  const tread = WHEEL_TREADS.find((entry) => entry.id === cfg.wheelTread);
  if (!tread) return null;
  return lang === "cpp" ? `tempo::WheelTread::${tread.cppMember}` : `WheelTread.${tread.member}`;
}

function cofExpression(cfg: RobotConfig, lang: Lang): string {
  const tread = WHEEL_TREADS.find((entry) => entry.id === cfg.wheelTread);
  const code = treadExpression(cfg, lang);
  const cof = configuredWheelCof(cfg);
  const bound = robotConstantExpression(cfg, "cof", lang, "");
  if (bound) return bound;
  if (!tread || !code || Math.abs(cof - tread.cof) > 1e-9) return storedNumber(cof, 4);
  return lang === "cpp" ? `tempo::wheel_tread_cof(${code})` : `${code}.cof()`;
}

/** a preset's current limit argument; C++ writes it as a double. */
function limitArgument(code: string, lang: Lang): string {
  return lang === "cpp" && /^\d+$/.test(code) ? `${code}.0` : code;
}

/**
 * A module preset with its stator limit, the supply limit as its optional
 * fourth argument, and only the overrides that differ from the preset. Null
 * when the robot has no complete preset selected.
 */
function presetModule(cfg: RobotConfig, motor: MotorFns, slip: number, derived: DerivedConstraints, lang: Lang, kept: readonly KeptCall[], slot: Slot): string | null {
  const selected = cfg.swervePreset;
  if (!selected?.ratio) return null;
  const hardware = SWERVE_PRESETS.find((preset) => preset.label === selected.label);
  const ratio = hardware?.ratios.find((entry) => entry.name === selected.ratio);
  const reduction = ratio?.reduction;
  const module = cfg.modules[0];
  if (!hardware || !module || !ratio || reduction === undefined) return null;
  const supply = configuredSupplyCurrentLimit(cfg);
  const heldSupply = kept.some((call) => call.name === "supplyCurrentLimit");
  const limits = [slot("slip", slip, limitArgument(robotConstantExpression(cfg, "slip", lang, r(slip)), lang)),
    ...(supply !== null && !heldSupply ? [slot("supplyCurrentLimit", supply, limitArgument(robotConstantExpression(cfg, "supplyCurrentLimit", lang, r(supply)), lang))] : [])];
  const gear = lang === "java" ? ratio.member : lang === "python" ? `SwerveModules.${hardware.gearEnum}.${ratio.member}`
    : `tempo::SwerveModules::${hardware.gearEnum}::${ratio.cppMember ?? ratio.member}`;
  const factory = lang === "java" ? hardware.factory : lang === "python" ? `SwerveModules.${hardware.factory}`
    : `tempo::SwerveModules::${hardware.factory.replaceAll(".", "::")}`;
  const args = [gear, motorCode(motor, lang), ...limits].join(", ");
  const gearing = parseDriveNumber(module.gearing);
  const radius = parseLen(module.wheel);
  const gearingCode = robotConstantExpression(cfg, "gearing", lang, "");
  const radiusCode = robotConstantExpression(cfg, "wheelRadius", lang, "");
  const overrides: Member[] = [];
  if (gearingCode || statedBy(slot, "gearing", gearing) || Math.abs(gearing - reduction) > 1e-9) overrides.push(member(lang, "ratio", slot("gearing", gearing, gearingCode || storedNumber(gearing, 4))));
  if (radiusCode || statedBy(slot, "wheelRadius", radius) || !isStockWheel(radius, hardware)) overrides.push(member(lang, "wheelRadius", slot("wheelRadius", radius, radiusCode || wheelNumber(radius))));
  const tread = WHEEL_TREADS.find((entry) => entry.id === cfg.wheelTread);
  const treadCode = treadExpression(cfg, lang), treadIndex = WHEEL_TREADS.findIndex((entry) => entry.id === cfg.wheelTread);
  if (treadCode && (tread?.id !== hardware.defaultTread || statedBy(slot, "tread", treadIndex))) overrides.push(member(lang, "tread", slot("tread", treadIndex, treadCode)));
  const defaultTread = WHEEL_TREADS.find((entry) => entry.id === hardware.defaultTread);
  const presetCof = defaultTread?.cof ?? UNMEASURED_PRESET_COF;
  const cof = configuredWheelCof(cfg);
  const cofCode = robotConstantExpression(cfg, "cof", lang, "");
  if (cofCode || statedBy(slot, "cof", cof) || Math.abs(cof - (tread?.cof ?? presetCof)) > 1e-9) overrides.push(member(lang, "cof", slot("cof", cof, cofCode || storedNumber(cof, 4))));
  if (cfg.driveSpeedAt12V?.trim()) overrides.push(member(lang, "topSpeed", slot("driveSpeedAt12V", derived.driveSpeedAt12VMps, robotConstantExpression(cfg, "driveSpeedAt12V", lang, r(derived.driveSpeedAt12VMps)))));
  const rows = fittedRows(rowsWithKept([overrides], kept, slot)).filter((row) => row.length);
  if (lang === "cpp") {
    const head = `${factory}(\n${indent(args, rows.length ? 8 : 4)})`;
    return rows.length ? `${head}\n${rows.map((row) => indent(row.join(""))).join("\n")}` : head;
  }
  return built(`${factory}(${args})`, rows, lang, true);
}

/**
 * the 12 V speed a tank states. A measured speed is written as entered. With
 * none, it is the motor model's free speed at the wheel for the gearing and
 * radius the code states, rounded down to the written precision: the bindings
 * warn about a 12 V speed above the model's free speed, and rounding to nearest
 * lands above it half the time. The model is the one the connected project's
 * WPILib has, or with no connected project the slowest the supported releases
 * have (`statedFreeSpeedRadPerSec`).
 */
export function statedDriveSpeed(cfg: RobotConfig, derived: DerivedConstraints): string {
  if (cfg.driveSpeedAt12V?.trim()) return r(derived.driveSpeedAt12VMps);
  const freeSpeed = (motor: string, gearing: string, wheel: string) =>
    statedFreeSpeedRadPerSec(motor) / Number(storedNumber(parseDriveNumber(gearing), 4)) * Number(wheelNumber(parseLen(wheel)));
  const module = cfg.modules[0];
  const speed = cfg.drivetrainType === "differential"
    ? Math.min(...[cfg.differential.left, cfg.differential.right].map((side) => freeSpeed(side.motor, side.gearing, side.wheel || "3 in")))
    : freeSpeed(module?.motor ?? "Kraken X60 (FOC)", module?.gearing ?? "6.12", module?.wheel ?? "2 in");
  return Number.isFinite(speed) ? r(Math.floor(speed * 1000) / 1000) : r(derived.driveSpeedAt12VMps);
}

/**
 * The 12 V speed the robot runs with. A preset leaves an unset speed to the
 * library; a custom module's estimate is the free speed of the motor model the
 * project's WPILib has; a tank states one.
 */
export function runtimeDriveSpeedAt12V(cfg: RobotConfig): number {
  const derived = deriveConstraints(cfg);
  if (cfg.drivetrainType !== "swerve" || cfg.driveSpeedAt12V?.trim()) return Number(statedDriveSpeed(cfg, derived));
  if (cfg.swervePreset?.ratio) return derived.driveSpeedAt12VMps;
  const module = cfg.modules[0];
  const speed = projectDriveMotor(module?.motor ?? "Kraken X60 (FOC)").freeSpeedRadPerSec
    / Number(storedNumber(parseDriveNumber(module?.gearing ?? "6.12"), 4)) * Number(wheelNumber(parseLen(module?.wheel ?? "2 in")));
  return Number.isFinite(speed) ? speed : derived.driveSpeedAt12VMps;
}

// corner name tables
// map from the store's keys (fl/fr/bl/br) to the API's enum member names.

const CORNER_JAVA: Record<string, string> = { fl: "FRONT_LEFT", fr: "FRONT_RIGHT", bl: "BACK_LEFT", br: "BACK_RIGHT" };
const CORNER_CPP: Record<string, string> = { fl: "FrontLeft", fr: "FrontRight", bl: "BackLeft", br: "BackRight" };

/** a custom swerve module: its hardware, with grip and top speed where the team states them. */
function customModule(cfg: RobotConfig, motor: MotorFns, slip: number, derived: DerivedConstraints, lang: Lang, kept: readonly KeptCall[], slot: Slot): string {
  const module = cfg.modules[0];
  const ratio = parseDriveNumber(module?.gearing ?? "6.12"), wheelRadius = parseLen(module?.wheel ?? "2 in");
  const gearing = slot("gearing", ratio, robotConstantExpression(cfg, "gearing", lang, storedNumber(ratio, 4)));
  const radius = slot("wheelRadius", wheelRadius, robotConstantExpression(cfg, "wheelRadius", lang, wheelNumber(wheelRadius)));
  const drive = [member(lang, "motor", motorCode(motor, lang)), member(lang, "ratio", gearing)];
  const wheel = [member(lang, "wheelRadius", radius), member(lang, "statorCurrentLimit", slot("slip", slip, robotConstantExpression(cfg, "slip", lang, r(slip))))];
  const tread = WHEEL_TREADS.find((entry) => entry.id === cfg.wheelTread);
  const treadCode = treadExpression(cfg, lang);
  const cof = configuredWheelCof(cfg);
  const cofCode = robotConstantExpression(cfg, "cof", lang, "");
  const grip: Member[] = [];
  if (treadCode) grip.push(member(lang, "tread", slot("tread", WHEEL_TREADS.findIndex((entry) => entry.id === cfg.wheelTread), treadCode)));
  if (cofCode || statedBy(slot, "cof", cof) || !tread || Math.abs(cof - tread.cof) > 1e-9) grip.push(member(lang, "cof", slot("cof", cof, cofCode || storedNumber(cof, 4))));
  if (cfg.driveSpeedAt12V?.trim()) grip.push(member(lang, "topSpeed", slot("driveSpeedAt12V", derived.driveSpeedAt12VMps, robotConstantExpression(cfg, "driveSpeedAt12V", lang, r(derived.driveSpeedAt12VMps)))));
  const supply = configuredSupplyCurrentLimit(cfg);
  if (supply !== null) grip.push(member(lang, "supplyCurrentLimit", slot("supplyCurrentLimit", supply, robotConstantExpression(cfg, "supplyCurrentLimit", lang, r(supply)))));
  return built(constructed("ModuleConfigs", lang), rowsWithKept([drive, wheel, grip], kept, slot), lang, true);
}

/** four positions as the offsets calls take them: Translation2d in Java, tuples in Python, braces in C++. */
function offsetArguments(cfg: RobotConfig, lang: Lang, slot: Slot): string {
  const axis = (id: string, name: "x" | "y", value: string) => {
    const key = `module.${id}.${name}`, meters = parseLen(value);
    return slot(key, meters, robotConstantExpression(cfg, key, lang, r(meters)));
  };
  const pairs = cfg.modules.map((entry) => [axis(entry.id, "x", entry.x), axis(entry.id, "y", entry.y)]);
  if (lang === "java") return `\n${indent(pairs.map(([x, y]) => `new Translation2d(${x}, ${y})`).join(",\n"))}`;
  if (lang === "python") return pairs.map(([x, y]) => `(${x}, ${y})`).join(", ");
  return `{${pairs.map(([x, y]) => `{${x}, ${y}}`).join(", ")}}`;
}

/** the mecanum call: strafe efficiency and margin when they differ from the defaults, and wheel positions when stated. */
function mecanumCall(cfg: RobotConfig, lang: Lang, kept: readonly KeptCall[], slot: Slot): string {
  const efficiency = strafeEfficiency(cfg), margin = mecanumMargin(cfg);
  const tuned: Member[] = [];
  if (statedBy(slot, "strafeEfficiency", efficiency) || Math.abs(efficiency - DEFAULT_STRAFE_EFFICIENCY) > 1e-9) tuned.push(member(lang, "strafeEfficiency", slot("strafeEfficiency", efficiency, storedNumber(efficiency, 4))));
  if (statedBy(slot, "mecanumMargin", margin) || Math.abs(margin) > 1e-9) tuned.push(member(lang, "margin", slot("mecanumMargin", margin, storedNumber(margin, 4))));
  const offsets = mecanumWheelOffsetsSet(cfg) ? [member(lang, "wheelOffsets", offsetArguments(cfg, lang, slot))] : [];
  return callText(lang, "withMecanum", built(constructed("MecanumConfigs", lang), rowsWithKept([tuned, offsets], kept, slot), lang));
}

/** one side of a tank. */
function tankSide(side: SideCfg, name: "left" | "right", slipValue: number, slip: string, lang: Lang, slot: Slot): string {
  const motor = lookupMotor(side.motor);
  const count = Math.max(1, side.count || 1);
  const ratio = parseDriveNumber(side.gearing), wheel = parseLen(side.wheel || "3 in");
  const rows = [[member(lang, "motor", motorCode(motor, lang)), ...(count === 1 && !statedBy(slot, `${name}.count`, count) ? [] : [member(lang, "motorCount", slot(`${name}.count`, count, String(count)))])],
    [member(lang, "ratio", slot(`${name}.ratio`, ratio, storedNumber(ratio, 4))),
      member(lang, "wheelRadius", slot(`${name}.wheel`, wheel, wheelNumber(wheel))), member(lang, "statorCurrentLimit", slot(`${name}.slip`, slipValue, slip))]];
  return built(constructed("TankSideConfigs", lang), rows.map((row) => row.map((entry) => entry.text)), lang, true);
}

function tankCall(cfg: RobotConfig, lang: Lang, derived: DerivedConstraints, kept: readonly KeptCall[], slot: Slot): string {
  const slipValue = parseDriveNumber(cfg.slip);
  const slip = robotConstantExpression(cfg, "slip", lang, r(slipValue));
  const speed = statedDriveSpeed(cfg, derived), track = parseLen(cfg.trackWidth || "24 in");
  const rows = [[member(lang, "left", tankSide(cfg.differential.left, "left", slipValue, slip, lang, slot))],
    [member(lang, "right", tankSide(cfg.differential.right, "right", slipValue, slip, lang, slot))],
    [member(lang, "topSpeed", slot("driveSpeedAt12V", Number(speed), robotConstantExpression(cfg, "driveSpeedAt12V", lang, speed))),
      member(lang, "trackWidth", slot("trackWidth", track, robotConstantExpression(cfg, "trackWidth", lang, r(track)))),
      member(lang, "cof", slot("cof", configuredWheelCof(cfg), cofExpression(cfg, lang)))]];
  return callText(lang, "withTank", built(constructed("TankConfigs", lang), rowsWithKept(rows, kept, slot), lang));
}

const callText = (lang: Lang, name: string, ...args: string[]) => closed(`.${spelled(name, lang)}(${args.join(", ")}`, ")", lang);

function frameCall(cfg: RobotConfig, lang: Lang, slot: Slot): string {
  const width = parseLen(cfg.drivetrain.width), length = parseLen(cfg.drivetrain.length);
  return callText(lang, "withFrame", slot("frameWidth", width, robotConstantExpression(cfg, "frameWidth", lang, r(width))),
    slot("frameLength", length, robotConstantExpression(cfg, "frameLength", lang, r(length))));
}

/** the bumpers: the most common thickness, each side that differs, and the corners that are not square. Null for no bumpers. */
function bumpersCall(cfg: RobotConfig, lang: Lang, kept: readonly KeptCall[], slot: Slot): string | null {
  const b = cfg.bumper;
  const radius = parseLen(b.radius), chamfer = parseLen(b.chamfer);
  const sides = (["front", "back", "left", "right"] as const).map((side) => {
    const key = `bumper${side[0].toUpperCase()}${side.slice(1)}`, meters = parseLen(b[side]);
    return { side, key, meters, value: robotConstantExpression(cfg, key, lang, r(meters)) };
  });
  const counts = new Map<string, number>();
  for (const { value } of sides) counts.set(value, (counts.get(value) ?? 0) + 1);
  const shared = sides.reduce((best, next) => counts.get(next.value)! > counts.get(best.value)! ? next : best);
  const common = shared.value;
  const thickness: Member[] = [];
  if (common !== "0" || statedBy(slot, "bumper.thickness", shared.meters)) thickness.push(member(lang, "thickness", slot("bumper.thickness", shared.meters, common)));
  for (const { side, key, meters, value } of sides) if (value !== common || statedBy(slot, key, meters)) thickness.push(member(lang, `${side}Thickness`, slot(key, meters, value)));
  const corners = (["fl", "fr", "bl", "br"] as const).map((key) => ({ key, style: b.perCorner ? b.corners[key] : b.style }));
  const shapes: Member[] = [];
  const size = (style: BumperCornerStyle) => style === "round" ? radius : chamfer;
  if (corners.every(({ style }) => style === corners[0].style)) {
    const style = corners[0].style;
    if (style !== "square") shapes.push(member(lang, style === "round" ? "roundCorners" : "chamferCorners", slot(`bumper.${style === "round" ? "radius" : "chamfer"}`, size(style), r(size(style)))));
  } else {
    for (const { key, style } of corners) {
      if (style === "square") continue;
      const corner = lang === "cpp" ? `tempo::Corner::${CORNER_CPP[key]}` : `Corner.${CORNER_JAVA[key]}`;
      shapes.push(member(lang, style === "round" ? "roundCorner" : "chamferCorner", corner, slot(`bumper.corner.${key}`, size(style), r(size(style)))));
    }
  }
  if (!thickness.length && !shapes.length && !kept.length) return null;
  return callText(lang, "withBumpers", built(constructed("BumperConfigs", lang), rowsWithKept([thickness, shapes], kept, slot), lang));
}

/**
 * The limits the team set. A mecanum drive carries no motor model, so its
 * limits are all stated, the calculated ones included. Null with none.
 */
function limitsCall(cfg: RobotConfig, lang: Lang, derived: DerivedConstraints, defaults: RobotPathLimits | undefined, kept: readonly KeptCall[], slot: Slot): string | null {
  const mecanum = cfg.drivetrainType === "mecanum";
  const stated = (key: "maxV" | "maxA" | "maxC") => mecanum || !!defaults && !defaults.calculated?.[key];
  const limit = (key: "maxV" | "maxA" | "maxC", calculated: number) => { const value = defaults?.[key] ?? calculated; return slot(key, value, r(value)); };
  const linear: Member[] = [];
  if (stated("maxV")) linear.push(member(lang, "maxVelocity", limit("maxV", derived.velocityLimitMps)));
  if (stated("maxA")) linear.push(member(lang, "maxAcceleration", limit("maxA", derived.maxAccelerationMps2)));
  if (stated("maxC")) linear.push(member(lang, "maxCentripetal", limit("maxC", derived.maxCentripetalMps2)));
  const angular: Member[] = [];
  if (cfg.drivetrainType !== "differential") {
    const limits = configuredAngularLimits(cfg, derived);
    const sources = angularLimitSources(cfg);
    const velocity = robotConstantExpression(cfg, "maxAngularVelocityRadS", lang, "");
    const acceleration = robotConstantExpression(cfg, "maxAngularAccelerationRadS2", lang, "");
    if ((mecanum || !sources.velocity) && (limits.maxAngularVelocityRadS > 0 || velocity)) {
      angular.push(member(lang, "maxAngularVelocity", slot("maxAngularVelocityRadS", limits.maxAngularVelocityRadS, velocity || angularNumber(limits.maxAngularVelocityRadS))));
    }
    // the library has no inertia setting, so a set inertia reaches it as the acceleration it gives.
    const fromInertia = cfg.drivetrainType === "swerve" && !!cfg.momentOfInertiaKgM2;
    if ((mecanum || fromInertia || !sources.acceleration) && (limits.maxAngularAccelerationRadS2 > 0 || acceleration)) {
      angular.push(member(lang, "maxAngularAcceleration", slot("maxAngularAccelerationRadS2", limits.maxAngularAccelerationRadS2, acceleration || angularNumber(limits.maxAngularAccelerationRadS2))));
    }
  }
  if (!linear.length && !angular.length && !kept.length) return null;
  return callText(lang, "withLimits", built(constructed("LimitsConfigs", lang), rowsWithKept([linear, angular], kept, slot), lang));
}

function measuredCall(cfg: RobotConfig, lang: Lang, kept: readonly KeptCall[], slot: Slot): string | null {
  const measured = cfg.tuning?.measured ?? {};
  const scalar = (name: keyof typeof measured & string) => {
    const value = measured[name];
    return typeof value === "number" ? [member(lang, name, slot(`measured.${name}`, value, typed(value)))] : [];
  };
  const rows: Member[][] = [
    [...scalar("maxVelocity"), ...scalar("maxAcceleration"), ...scalar("maxDeceleration"), ...scalar("maxAngularVelocity"), ...scalar("maxAngularAcceleration")],
    (measured.acceleration ?? []).map((point, index) => member(lang, "accelerationAt",
      slot(`measured.acceleration.${index}.speed`, point.speed, real(point.speed)),
      slot(`measured.acceleration.${index}.acceleration`, point.acceleration, typed(point.acceleration)))),
    (measured.turning ?? []).map((point, index) => member(lang, "turningAt",
      slot(`measured.turning.${index}.speed`, point.speed, real(point.speed)),
      slot(`measured.turning.${index}.rate`, point.rate, typed(point.rate)),
      slot(`measured.turning.${index}.acceleration`, point.acceleration, typed(point.acceleration)))),
    [...scalar("lag"), ...scalar("steeringLag")],
  ];
  if (!rows.some((row) => row.length) && !kept.length) return null;
  return callText(lang, "withMeasured", built(constructed("MeasuredConfigs", lang), rowsWithKept(rows, kept, slot), lang, false, false));
}

const pidCode = (gains: PidGains, axis: "translation" | "rotation", lang: Lang, slot: Slot) => {
  const gain = (name: keyof PidGains) => slot(`pid.${axis}.${name}`, gains[name], typed(gains[name]));
  const values = `${gain("p")}, ${gain("i")}, ${gain("d")}`;
  return lang === "java" ? `new PIDConstants(${values})` : lang === "python" ? `PIDConstants(${values})` : `tempo::PidConstants{${values}}`;
};

/**
 * An angle in degrees as each language converts it, or plain radians when no
 * tenth of a degree lands on it. Angles are stored to 0.0001 rad, so 2 degrees
 * is held as 0.0349.
 */
function angleCode(radians: number, lang: Lang): string {
  const degrees = quantize(radians * 180 / Math.PI, 1);
  if (quantize(degrees * Math.PI / 180, 4) !== quantize(radians, 4)) return typed(radians);
  if (lang === "java") return `Degrees.of(${typed(degrees)})`;
  if (lang === "python") return `math.radians(${typed(degrees)})`;
  return `${real(degrees)} * std::numbers::pi / 180.0`;
}

function planningCall(cfg: RobotConfig, lang: Lang, kept: readonly KeptCall[], slot: Slot): string | null {
  const planning = cfg.tuning?.planning ?? {};
  const row: Member[] = [];
  if (planning.preplanAhead !== undefined) row.push(member(lang, "preplanAhead", slot("planning.preplanAhead", planning.preplanAhead, String(planning.preplanAhead))));
  if (planning.inBackground !== undefined) row.push(member(lang, "inBackground", bool(planning.inBackground, lang)));
  if (planning.warmWhileDisabled !== undefined) row.push(member(lang, "warmWhileDisabled", bool(planning.warmWhileDisabled, lang)));
  if (!row.length && !kept.length) return null;
  return callText(lang, "withPlanning", built(constructed("PlanningConfigs", lang), rowsWithKept([row], kept, slot), lang));
}

function replanningCall(cfg: RobotConfig, lang: Lang, kept: readonly KeptCall[], slot: Slot): string | null {
  const replanning = cfg.tuning?.replanning ?? {};
  if (replanning.off) return callText(lang, "withReplanning", `${lang === "cpp" ? "tempo::ReplanningConfigs::off" : "ReplanningConfigs.off"}()`);
  const row: Member[] = [];
  if (typeof replanning.drift === "number") row.push(member(lang, "drift", slot("replanning.drift", replanning.drift, typed(replanning.drift))));
  else if (replanning.drift) {
    row.push(member(lang, "drift", lang === "cpp" ? `tempo::Sensitivity::${replanning.drift === "high" ? "High" : "Low"}` : `Sensitivity.${replanning.drift.toUpperCase()}`));
  }
  if (replanning.rate !== undefined) row.push(member(lang, "rate", slot("replanning.rate", replanning.rate, typed(replanning.rate))));
  if (replanning.blend !== undefined) row.push(member(lang, "blend", slot("replanning.blend", replanning.blend, typed(replanning.blend))));
  if (replanning.openingFirst !== undefined) row.push(member(lang, "openingFirst", bool(replanning.openingFirst, lang)));
  if (replanning.mode) {
    row.push(member(lang, "mode", lang === "cpp" ? `tempo::ReplanMode::${replanning.mode === "new" ? "NewPath" : "RejoinPath"}`
      : `ReplanMode.${replanning.mode === "new" ? "NEW_PATH" : "REJOIN_PATH"}`));
  }
  if (!row.length && !kept.length) return null;
  return callText(lang, "withReplanning", built(constructed("ReplanningConfigs", lang), rowsWithKept([row], kept, slot), lang));
}

function terrainCall(cfg: RobotConfig, lang: Lang, kept: readonly KeptCall[], slot: Slot): string | null {
  const terrain = cfg.tuning?.terrain ?? {};
  const row: Member[] = [];
  if (terrain.defaultCap !== undefined) row.push(member(lang, "defaultCap", slot("terrain.defaultCap", terrain.defaultCap, typed(terrain.defaultCap))));
  for (const cap of terrain.caps ?? []) row.push(member(lang, "cap", JSON.stringify(cap.id), slot(`terrain.cap.${cap.id}`, cap.mps, real(cap.mps))));
  if (!row.length && !kept.length) return null;
  return callText(lang, "withTerrain", built(constructed("TerrainConfigs", lang), rowsWithKept([row], kept, slot), lang));
}

/** a bundled pack's constant, named as `tools/packs/sync-bundled-pack.py` names it in each binding. */
export function gamePackConstant(id: string, lang: Lang): string {
  if (lang === "cpp") return `tempo::GamePacks::k${id.split("-").map((part) => part[0].toUpperCase() + part.slice(1)).join("")}`;
  return `GamePacks.${id.replaceAll("-", "_").toUpperCase()}`;
}

/** The chain's calls in the order they are written. */
export const CHAIN_ORDER = ["withModule", "withTank", "withMecanum", "withModuleOffsets", "withMass", "withFrame", "withBumpers", "withFootprint",
  "withLimits", "withMeasured", "withPID", "withTunablePID", "withTolerance", "withLag", "withObstacleMargin", "withPlanning", "withReplanning", "withTerrain", "withGamePack"] as const;

const DRIVE_CALLS: readonly string[] = ["withModule", "withTank", "withMecanum"];

/** The calls Tempo writes for the robot, by name. A call the team's kept line stands for is not among them. */
function generatedCalls(cfg: RobotConfig, lang: Lang, derived: DerivedConstraints, defaults: RobotPathLimits | undefined, slot: Slot): Map<string, string> {
  const group = (name: string) => keptCalls(cfg.keptCode, lang, name);
  const calls = new Map<string, string>();
  const put = (name: string, text: string | null) => { if (text) calls.set(name, text); };
  if (cfg.drivetrainType === "differential") put("withTank", tankCall(cfg, lang, derived, group("withTank"), slot));
  else if (cfg.drivetrainType === "mecanum") put("withMecanum", mecanumCall(cfg, lang, group("withMecanum"), slot));
  else {
    const motor = lookupMotor(cfg.modules[0]?.motor ?? "Kraken X60 (FOC)");
    const slip = parseDriveNumber(cfg.slip);
    const kept = group("withModule");
    put("withModule", callText(lang, "withModule", presetModule(cfg, motor, slip, derived, lang, kept, slot) ?? customModule(cfg, motor, slip, derived, lang, kept, slot)));
    put("withModuleOffsets", callText(lang, "withModuleOffsets", offsetArguments(cfg, lang, slot)));
  }
  const mass = parseMass(cfg.mass);
  if (cfg.drivetrainType !== "mecanum" || statedBy(slot, "mass", mass)) {
    put("withMass", callText(lang, "withMass", slot("mass", mass, robotConstantExpression(cfg, "mass", lang, r(mass)))));
  }
  put("withFrame", frameCall(cfg, lang, slot));
  put("withBumpers", bumpersCall(cfg, lang, group("withBumpers"), slot));
  put("withLimits", limitsCall(cfg, lang, derived, defaults, group("withLimits"), slot));
  put("withMeasured", measuredCall(cfg, lang, group("withMeasured"), slot));
  const tuning = cfg.tuning;
  const pid = tuning?.pid ?? (statedBy(slot, "pid.translation.p", DEFAULT_PID.translation.p) ? DEFAULT_PID : undefined);
  if (pid) put("withPID", callText(lang, "withPID", pidCode(pid.translation, "translation", lang, slot), pidCode(pid.rotation, "rotation", lang, slot)));
  if (tuning?.toleranceM !== undefined || tuning?.toleranceRad !== undefined || statedBy(slot, "toleranceM", DEFAULT_TOLERANCE_M)) {
    const meters = tuning?.toleranceM ?? DEFAULT_TOLERANCE_M, radians = tuning?.toleranceRad ?? DEFAULT_TOLERANCE_RAD;
    put("withTolerance", callText(lang, "withTolerance", slot("toleranceM", meters, typed(meters)), slot("toleranceRad", radians, angleCode(radians, lang))));
  }
  if (tuning?.lagS !== undefined) put("withLag", callText(lang, "withLag", slot("lagS", tuning.lagS, typed(tuning.lagS))));
  if (cfg.obstacleMarginM !== undefined && (cfg.obstacleMarginM !== 0.10 || statedBy(slot, "obstacleMarginM", cfg.obstacleMarginM))) put("withObstacleMargin", callText(lang, "withObstacleMargin", slot("obstacleMarginM", cfg.obstacleMarginM, r(cfg.obstacleMarginM))));
  put("withPlanning", planningCall(cfg, lang, group("withPlanning"), slot));
  put("withReplanning", replanningCall(cfg, lang, group("withReplanning"), slot));
  put("withTerrain", terrainCall(cfg, lang, group("withTerrain"), slot));
  if (tuning?.gamePack) put("withGamePack", callText(lang, "withGamePack", gamePackConstant(tuning.gamePack, lang)));
  return calls;
}

/**
 * The chain a robot's settings generate, as a save compares it: every value
 * stated, and each number a token for its slot.
 */
export function chainSnapshot(cfg: RobotConfig, lang: Lang, defaults?: RobotPathLimits): ChainSnapshot {
  const config = quantizeDocument(cfg);
  const derived = deriveConstraints(config);
  const slots: SnapshotSlot[] = [];
  const token: Slot = (key, value, literal) => {
    slots.push({ key, value, literal });
    return slotToken(slots.length - 1);
  };
  token.states = () => true;
  token.settingsOnly = true;
  const calls = Object.fromEntries(generatedCalls(config, lang, derived, defaults, token));
  const plain: Slot = (_key, _value, literal) => literal;
  plain.settingsOnly = true;
  return { calls, stated: statedPaths(generatedCalls(config, lang, derived, defaults, plain), lang), slots };
}

/** The numbers Tempo writes for a robot in `written`, and in `values` every number, with those it leaves out at their defaults. */
export function recordedChain(cfg: RobotConfig, lang: Lang, defaults?: RobotPathLimits) {
  const config = quantizeDocument(cfg);
  const written = new Map<string, { value: number; literal: string }>();
  generatedCalls(config, lang, deriveConstraints(config), defaults, (key, value, literal) => {
    written.set(key, { value, literal });
    return literal;
  });
  const snapshot = chainSnapshot(config, lang, defaults);
  return { written, values: new Map(snapshot.slots.map((slot) => [slot.key, { value: slot.value, literal: slot.literal }])), snapshot };
}

/** The drivetrain call a snapshot holds. */
export const driveOf = (snapshot: ChainSnapshot) => DRIVE_CALLS.find((name) => name in snapshot.calls);

/**
 * The calls a save leaves alone: each kept line's own, the other gains call
 * beside a kept one, and the frame and bumpers a kept outline replaces. A kept
 * drivetrain call can't follow a change of drivetrain, so the change isn't
 * half-applied to the calls around it.
 */
function ownedCalls(kept: readonly KeptCall[], base: ChainSnapshot, now: ChainSnapshot): Set<string> {
  const held = new Set(kept.filter((call) => call.group === null && call.name).map((call) => call.name));
  if (held.has("withPID") || held.has("withTunablePID")) { held.add("withPID"); held.add("withTunablePID"); }
  const drive = [...DRIVE_CALLS, "withModuleOffsets"];
  if (driveOf(base) !== driveOf(now) && drive.some((name) => held.has(name))) for (const name of drive) held.add(name);
  if (held.has("withFootprint")) { held.add("withFrame"); held.add("withBumpers"); }
  return held;
}

const sameKept = (a: KeptCall, b: KeptCall) => a.at && b.at ? a.at.join() === b.at.join() : a.group === b.group && a.text === b.text;

/** How a statement read from the team's file was edited: the text as read, and the spans of it that changed. */
export interface ConfigEdit { original: string; spans: StatementSpan[]; inserted: string }

/** The robot config's text, how it was edited when a team's statement is its source, and why it could not be. */
export interface ConfigText { text: string; edit: ConfigEdit | null; saveError: string | null }

/** The team's statement with only what the user changed since it was read edited. */
function writtenStatement(cfg: RobotConfig, lang: Lang, defaults: RobotPathLimits | undefined, source: WrittenSource, forYear: (code: string) => string): ConfigText {
  const kept = cfg.keptCode?.[lang]?.calls ?? [];
  const removed = source.kept.filter((call) => !kept.some((entry) => sameKept(entry, call)));
  const now = chainSnapshot(cfg, lang, defaults);
  try {
    const edit = editStatement({ statement: source.statement, language: lang, base: source.base, now,
      write: writtenNumber(cfg, lang, source), held: (key) => !!source.values[key]?.held, heldCalls: ownedCalls(kept, source.base, now), kept, removed,
      keptMembers: new Set(kept.flatMap((call) => call.group !== null && call.name ? [`${call.group}.${call.name}`] : [])),
      skip: new Set(defaults ? [] : ["withLimits"]), order: CHAIN_ORDER });
    // what a save adds takes the spelling of the file; what is already there stays as written.
    const spans = edit.spans.map((span) => ({ ...span, text: forYear(span.text) }));
    return { text: applySpans(source.statement, spans), edit: { original: source.statement, spans, inserted: spans.map((span) => span.text).join("\n") }, saveError: null };
  } catch (error) {
    if (!(error instanceof ChainEditConflict)) throw error;
    return { text: source.statement, edit: null, saveError: error.message };
  }
}

/**
 * The chain as lines: Tempo's calls in order, a kept call in the place of the
 * call it stands for, and any other kept line after the call it followed. A
 * kept drivetrain or outline takes the place of the ones it excludes.
 */
function chainLines(cfg: RobotConfig, lang: Lang, derived: DerivedConstraints, defaults: RobotPathLimits | undefined,
  forYear: (code: string) => string): string[] {
  const generated = new Map([...generatedCalls(cfg, lang, derived, defaults, literalSlot)].map(([name, text]) => [name, forYear(text)]));
  const kept = keptCalls(cfg.keptCode, lang, null);
  const held = new Map(kept.filter((call) => call.name && (CHAIN_ORDER as readonly string[]).includes(call.name)).map((call) => [call.name, call]));
  const heldDrive = DRIVE_CALLS.find((name) => held.has(name));
  if (heldDrive) for (const name of DRIVE_CALLS) if (name !== heldDrive) generated.delete(name);
  if (held.has("withFootprint")) { generated.delete("withFrame"); generated.delete("withBumpers"); }
  if (held.has("withTunablePID")) generated.delete("withPID");
  const loose = kept.filter((call) => !held.has(call.name) || !call.name);
  const lines: string[] = [];
  const after = (anchor: string | null) => { for (const call of loose) if (call.after === anchor && !call.trailing) lines.push(call.text); };
  after(null);
  for (const name of CHAIN_ORDER) {
    const text = held.get(name)?.text ?? generated.get(name);
    if (text !== undefined) {
      const notes = loose.filter((call) => call.trailing && call.after === name).map((call) => call.text);
      lines.push(notes.length ? `${text} ${notes.join(" ")}` : text);
    } else for (const call of loose) if (call.trailing && call.after === name) lines.push(call.text);
    after(name);
  }
  // a line kept after a call outside the order goes at the end.
  const placed = new Set<string | null>([null, ...CHAIN_ORDER]);
  for (const call of loose) if (!placed.has(call.after)) lines.push(call.text);
  return lines;
}

/** The name the generated config constant has in each language. */
export const CONFIG_NAME: Record<Lang, string> = { java: "CONFIG", python: "CONFIG", cpp: "kConfig" };

/**
 * The robot config as the constant a setup file holds: Java a
 * `public static final` field, Python a module constant, C++ an inline const.
 * Robot code passes the constant to its own `Tempo.configure(...)` call. A
 * config read from the team's file is that statement with the user's changes
 * edited in; a whole chain is generated only when there is none to edit.
 */
export function robotConfigCode(cfg: RobotConfig, lang: Lang, defaults?: RobotPathLimits,
  forYear: (code: string) => string = (code) => code): string {
  return robotConfigText(cfg, lang, defaults, forYear).text;
}

/** `robotConfigCode` with how it was edited, for the save that checks it. */
export function robotConfigText(cfg: RobotConfig, lang: Lang, defaults?: RobotPathLimits,
  forYear: (code: string) => string = (code) => code): ConfigText {
  cfg = quantizeDocument(cfg);
  const derived = deriveConstraints(cfg);
  const generated = (text: string): ConfigText => ({ text, edit: null, saveError: null });
  const problem = robotConfigurationIssue(cfg, defaults, derived);
  if (problem) return generated(`${lang === "python" ? "#" : "//"} Configuration unavailable: ${problem}`);
  const written = cfg.writtenCode?.[lang];
  if (written?.statement) return writtenStatement(cfg, lang, defaults, written, forYear);
  const chain = chainLines(cfg, lang, derived, defaults, forYear).map((line) => indent(line)).join("\n");
  if (lang === "java") return generated(closed(`public static final TempoConfig CONFIG = new TempoConfig()\n${chain}`, ";", lang));
  if (lang === "python") return generated(closed(`CONFIG = (TempoConfig()\n${chain}`, ")", lang));
  return generated(closed(`inline const tempo::TempoConfig kConfig = tempo::TempoConfig{}\n${chain}`, ";", lang));
}

export function robotConfigurationIssue(cfg: RobotConfig, defaults?: RobotPathLimits, derived?: DerivedConstraints): string | null {
  const margin = cfg.obstacleMarginM ?? 0.10;
  if (!Number.isFinite(margin) || margin < 0) return "Obstacle margin must be finite and non-negative.";
  const issue = configurationIssue(cfg, derived);
  if (issue) return issue.message;
  if (defaults && ![defaults.maxV, defaults.maxA, defaults.maxC].every(value => Number.isFinite(value) && value > 0)) {
    return "Default path limits must be positive finite numbers.";
  }
  return null;
}

/** the frame and bumper calls on their own. */
export function footprintConfigCode(cfg: RobotConfig, lang: Lang): string {
  cfg = quantizeDocument(cfg);
  const bumpers = bumpersCall(cfg, lang, keptCalls(cfg.keptCode, lang, "withBumpers"), literalSlot);
  return [frameCall(cfg, lang, literalSlot), ...(bumpers ? [bumpers] : [])].join("\n");
}

