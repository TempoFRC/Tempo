// per-language surface -> canonical vocabulary. The emitters are the spec: every
// mapping here is the inverse of a spelling in codegen.ts.
//
//   Alliance.BLUE / tempo::Alliance::Blue -> "blue"
//   new Rotation2d(x) / x             -> x
//   Seconds.of(x) / x                 -> x
//   30_deg / 0.5236_rad / 0.8_m       -> radians / meters
//   Degrees.of(x) / math.radians(x) / tempo::angles::deg(x) -> radians
//   DegreesPerSecond.of(x) / tempo::rates::deg_per_sec(x)  -> rad/s
//   .wait: Seconds.of(x) / x / units::second_t{x} / wpi::units::second_t{x} -> x
//   new Translation2d(x, y) / Translation2d(x, y) / tempo::wpilib::Translation2d{meter_t{x}, meter_t{y}} -> { x, y }
//   new Pose2d(x, y, new Rotation2d(h)) / Pose2d(x, y, Rotation2d(h)) /
//     tempo::wpilib::Pose2d{meter_t{x}, meter_t{y}, radian_t{h}} -> { x, y, heading }
//   Tempo's own Pose2d/Point2d spellings, with a plain radian heading, read the same way.
import type { Call, Expr } from "./chain";
import { CodeError } from "./errors";
import type { CodeLang } from "./types";

/** snake_case (and Python's trailing-underscore keyword escapes) -> lowerCamel. */
export function canonicalMethod(name: string): string {
  const bare = name.replace(/_+$/, "");
  return bare.replace(/_+([a-zA-Z0-9])/g, (_match, letter: string) => letter.toUpperCase());
}

/** Public Java types emitted by import adaptation and C++ Tempo names share the literal grammar. */
export function canonicalType(name: string): string {
  return name.replace(/::/g, ".")
    .replace(/^(?:com\.tempo\.wpi|tempo(?:\.wpi)?)\.(?=Setlist(?:\.|$))/, "")
    .replace(/^com\.tempo\.(?=(?:Aim|Alliance|Arrival|Bias|Composer|Condition|Control|CurveStyle|Junction|Pose2d|RobotExtension|Speed|Terrain|TrajectoryConstraints|Zone)(?:\.|$))/, "")
    .replace(/^(?:edu\.wpi\.first|org\.wpilib)\.math\.geometry\.(?=(?:Pose2d|Rotation2d|Translation2d)(?:\.|$))/, "")
    // C++ geometry: `tempo::wpilib::` names either season's WPILib, `frc::` is 2026's and
    // `wpi::math::` 2027's.
    .replace(/^tempo\.wpilib\.(?=(?:Pose2d|Rotation2d|Translation2d|units)(?:\.|$))/, "")
    .replace(/^(?:frc|wpi\.math)\.(?=(?:Pose2d|Rotation2d|Translation2d)(?:\.|$))/, "")
    .replace(/^(?:edu\.wpi\.first|org\.wpilib)\.units\.Units\.(?=(?:Meters|Radians|Degrees|Rotations|DegreesPerSecond|RadiansPerSecond|RotationsPerSecond|Seconds|Milliseconds)(?:\.|$))/, "")
    .replace(/^tempo\./, "");
}

export function describeExpr(expr: Expr): string {
  switch (expr.kind) {
    case "number": return String(expr.value);
    case "quantity": return `${expr.value}_${expr.unit}`;
    case "string": return JSON.stringify(expr.value);
    case "bool": return String(expr.value);
    case "keywordArg": return `${expr.name}=${describeExpr(expr.value)}`;
    case "name": return expr.name;
    case "construct": return expr.form === "new" ? `new ${expr.type}(...)` : `${expr.type}{...}`;
    case "list": return "a list";
    case "chain": return `${expr.receiver ?? ""}${expr.receiver ? "." : ""}${expr.calls.map((call) => `${call.name}(...)`).join(".")}`;
    case "lambda": return "a lambda";
  }
}

export function expectNumber(expr: Expr, what: string): number {
  if (expr.kind !== "number") throw new CodeError(expr.line, `${what} should be a number, not ${describeExpr(expr)}.`);
  if (!Number.isFinite(expr.value)) throw new CodeError(expr.line, `${what} must be a finite number.`);
  return expr.value;
}

export function expectBool(expr: Expr, what: string): boolean {
  if (expr.kind !== "bool") throw new CodeError(expr.line, `${what} should be true or false, not ${describeExpr(expr)}.`);
  return expr.value;
}

export function expectString(expr: Expr, what: string): string {
  if (expr.kind !== "string") throw new CodeError(expr.line, `${what} should be a quoted string, not ${describeExpr(expr)}.`);
  return expr.value;
}

/** A plain identifier: a command, predicate or symbol name. */
export function expectIdentifier(expr: Expr, what: string): string {
  if (expr.kind !== "name" || !/^[A-Za-z_][A-Za-z0-9_]*$/.test(expr.name)) {
    throw new CodeError(expr.line, `${what} should be a plain name, not ${describeExpr(expr)}.`);
  }
  return expr.name;
}

export function expectArity(call: Call, count: number | readonly number[], surface: string): void {
  const allowed = typeof count === "number" ? [count] : count;
  if (!allowed.includes(call.args.length)) {
    const expected = allowed.length === 1 ? String(allowed[0]) : allowed.join(" or ");
    throw new CodeError(call.line, `\`${surface}\` takes ${expected} argument${expected === "1" ? "" : "s"}, not ${call.args.length}.`);
  }
}

/** A single-call factory chain like `Seconds.of(2.5)` or `Control.standard()`, canonicalised. */
export interface Factory {
  readonly type: string;
  readonly method: string;
  readonly args: Expr[];
  readonly call: Call;
}

export function asFactory(expr: Expr): Factory | null {
  if (expr.kind !== "chain" || expr.receiver == null || expr.calls.length !== 1) return null;
  const call = expr.calls[0];
  return { type: canonicalType(expr.receiver), method: canonicalMethod(call.name), args: call.args, call };
}

/** A factory followed by more calls (`Terrain.named(id).target(x, y)`). */
export function asFactoryChain(expr: Expr): { readonly first: Factory; readonly rest: Call[] } | null {
  if (expr.kind !== "chain" || expr.receiver == null || expr.calls.length === 0) return null;
  const call = expr.calls[0];
  return {
    first: { type: canonicalType(expr.receiver), method: canonicalMethod(call.name), args: call.args, call },
    rest: expr.calls.slice(1),
  };
}

/**
 * A constructed value: `new T(args)`, `T{args}`, or a bare `T(args)` call.
 * returns the canonical type name and the arguments.
 */
export function asConstruct(expr: Expr): { readonly type: string; readonly args: Expr[] } | null {
  if (expr.kind === "construct") return { type: canonicalType(expr.type), args: expr.args };
  if (expr.kind === "chain" && expr.receiver == null && expr.head == null && expr.calls.length === 1) {
    return { type: canonicalType(expr.calls[0].name), args: expr.calls[0].args };
  }
  return null;
}

/** `Seconds.of(x)` in Java, a bare number elsewhere; both are accepted everywhere. */
export function asSeconds(expr: Expr, what: string): number {
  return asMeasure(expr, "Seconds", what);
}

/** the C++ time types a wait reads, with how many of each make a second. */
const CPP_TIME_UNITS: Readonly<Record<string, number>> = { second_t: 1, millisecond_t: 1000 };

/**
 * a wait's duration in seconds: Java `Seconds.of(x)` or `Milliseconds.of(x)`,
 * a Java or Python number of seconds, or C++ `units::second_t{x}` or
 * `units::millisecond_t{x}` in either season's namespace. C++ waits name a
 * unit, so anything else there is refused with `example`, the wait to write
 * instead.
 */
export function asWaitSeconds(expr: Expr, what: string, lang: CodeLang, example: string): number {
  const factory = asFactory(expr);
  if (factory != null && factory.method === "of" && (factory.type === "Seconds" || factory.type === "Milliseconds")) {
    expectArity(factory.call, 1, `${factory.type}.of`);
    return expectNumber(factory.args[0], what) / (factory.type === "Milliseconds" ? 1000 : 1);
  }
  const construct = asConstruct(expr);
  const cppType = construct?.type.match(/^(?:wpi\.)?units\.(\w+)$/)?.[1]
    ?? (factory != null && /^(?:wpi\.)?units$/.test(factory.type) ? factory.method : undefined);
  const args = construct?.args ?? factory?.args;
  if (cppType != null && args != null && CPP_TIME_UNITS[cppType] != null) {
    if (args.length !== 1) throw new CodeError(expr.line, `${what} takes one number of ${cppType === "second_t" ? "seconds" : "milliseconds"}.`);
    return expectNumber(args[0], what) / CPP_TIME_UNITS[cppType];
  }
  if (lang === "cpp") {
    throw new CodeError(expr.line, `\`.wait(\` takes a time, not a bare number; write \`${example}\`.`);
  }
  return expectNumber(expr, what);
}

export function asMeters(expr: Expr, what: string): number {
  return asMeasure(expr, "Meters", what);
}

export function asRadians(expr: Expr, what: string): number {
  return asRotation(expr, what);
}

function asMeasure(expr: Expr, unit: string, what: string): number {
  if (unit === "Meters" && expr.kind === "quantity" && expr.unit === "m") return expectNumber({ ...expr, kind: "number" }, what);
  const factory = asFactory(expr);
  if (factory != null && factory.type === unit && factory.method === "of") {
    expectArity(factory.call, 1, `${unit}.of`);
    return expectNumber(factory.args[0], what);
  }
  return expectNumber(expr, what);
}

/** a C++ WPILib units type in either season's namespace: `units::degree_t` or `wpi::units::degree_t`. */
const CPP_UNIT = /^(?:wpi\.)?units\.(\w+)$/;
const CPP_ANGLE_UNITS: Readonly<Record<string, number>> = { degree_t: Math.PI / 180, radian_t: 1, turn_t: 2 * Math.PI };
const CPP_RATE_UNITS: Readonly<Record<string, number>> = {
  degrees_per_second_t: Math.PI / 180, radians_per_second_t: 1, turns_per_second_t: 2 * Math.PI,
};

/**
 * a turn rate in rad/s: Java `DegreesPerSecond.of(x)`, `RadiansPerSecond.of(x)`
 * or `RotationsPerSecond.of(x)`; Python `math.radians(x)`, which converts
 * deg/s as it converts degrees; C++ `tempo::rates::deg_per_sec(x)`,
 * `rad_per_sec(x)`, `rot_per_sec(x)` or a WPILib angular velocity type; or a
 * plain number of rad/s.
 */
export function asTurnRate(expr: Expr, what: string): number {
  const construct = asConstruct(expr);
  const cppUnit = construct == null ? undefined : CPP_UNIT.exec(construct.type)?.[1];
  if (cppUnit != null && CPP_RATE_UNITS[cppUnit] != null && construct!.args.length === 1) {
    return expectNumber(construct!.args[0], what) * CPP_RATE_UNITS[cppUnit];
  }
  const factory = asFactory(expr);
  if (factory != null) {
    const scale = factory.method === "of" ? { DegreesPerSecond: Math.PI / 180, RadiansPerSecond: 1, RotationsPerSecond: 2 * Math.PI }[factory.type]
      : factory.type === "rates" ? { degPerSec: Math.PI / 180, radPerSec: 1, rotPerSec: 2 * Math.PI }[canonicalMethod(factory.method)]
      : factory.type === "math" && factory.method === "radians" ? Math.PI / 180 : undefined;
    if (scale != null) {
      expectArity(factory.call, 1, `${factory.type}.${factory.method}`);
      return expectNumber(factory.args[0], what) * scale;
    }
  }
  return expectNumber(expr, what);
}

/** Recognized angle literals convert to radians without evaluating team code. */
export function asRotation(expr: Expr, what: string): number {
  if (expr.kind === "quantity" && expr.unit !== "m") {
    return expectNumber({ ...expr, kind: "number" }, what) * (expr.unit === "deg" ? Math.PI / 180 : 1);
  }
  if (expr.kind === "chain" && expr.head && expr.calls.length === 1
    && expr.calls[0].name === "value" && expr.calls[0].args.length === 0) {
    const unit = asConstruct(expr.head);
    if (unit != null && CPP_UNIT.exec(unit.type)?.[1] === "radian_t" && unit.args.length === 1) return asRotation(unit.args[0], what);
  }
  const construct = asConstruct(expr);
  const cppUnit = construct == null ? undefined : CPP_UNIT.exec(construct.type)?.[1];
  if (cppUnit != null && CPP_ANGLE_UNITS[cppUnit] != null && construct!.args.length === 1) {
    return expectNumber(construct!.args[0], what) * CPP_ANGLE_UNITS[cppUnit];
  }
  if (construct != null && construct.type === "Rotation2d") {
    if (construct.args.length !== 1) throw new CodeError(expr.line, `Rotation2d takes one angle in radians.`);
    return expectNumber(construct.args[0], what);
  }
  const factory = asFactory(expr);
  if (factory != null) {
    const degrees = factory.type === "Rotation2d" && (factory.method === "fromDegrees" || factory.method === "from_degrees")
      || factory.type === "Degrees" && factory.method === "of"
      || factory.type === "Math" && factory.method === "toRadians"
      || factory.type === "math" && factory.method === "radians"
      || factory.type === "angles" && factory.method === "deg";
    const radians = factory.type === "Rotation2d" && factory.method === "fromRadians"
      || factory.type === "Radians" && factory.method === "of"
      || factory.type === "angles" && factory.method === "rad";
    const rotations = factory.type === "Rotations" && factory.method === "of"
      || factory.type === "Rotation2d" && factory.method === "fromRotations"
      || factory.type === "angles" && factory.method === "turnFraction";
    if (degrees || radians || rotations) {
      expectArity(factory.call, 1, `${factory.type}.${factory.method}`);
      return expectNumber(factory.args[0], what) * (degrees ? Math.PI / 180 : rotations ? 2 * Math.PI : 1);
    }
  }
  return expectNumber(expr, what);
}

const POINT_TYPES = new Set(["Translation2d", "Point2d"]);

/** a coordinate: a number of meters, a C++ `0.8_m` literal or a `units::meter_t{x}` in either season. */
export function asCoordinate(expr: Expr, what: string): number {
  const construct = asConstruct(expr);
  if (construct != null && CPP_UNIT.exec(construct.type)?.[1] === "meter_t") {
    if (construct.args.length !== 1) throw new CodeError(expr.line, `${what} takes one number of meters.`);
    return expectNumber(construct.args[0], what);
  }
  return asMeters(expr, what);
}

/** `new Translation2d(x, y)` / `Translation2d(x, y)` / `tempo::wpilib::Translation2d{...}`, or Tempo's own Point2d. */
export function asPoint(expr: Expr, what: string): { x: number; y: number } {
  const construct = asConstruct(expr);
  if (construct == null || !POINT_TYPES.has(construct.type)) {
    throw new CodeError(expr.line, `${what} should be a point like Translation2d(x, y), not ${describeExpr(expr)}.`);
  }
  if (construct.args.length !== 2) throw new CodeError(expr.line, `${what} needs exactly two numbers: x and y.`);
  return { x: asCoordinate(construct.args[0], `${what} x`), y: asCoordinate(construct.args[1], `${what} y`) };
}

/**
 * `new Pose2d(x, y, new Rotation2d(h))` / `Pose2d(x, y, Rotation2d(h))` /
 * `tempo::wpilib::Pose2d{meter_t{x}, meter_t{y}, radian_t{h}}`, the WPILib pose in each
 * language, or Tempo's own Pose2d with a plain radian heading.
 */
export function asPose(expr: Expr, what: string): { x: number; y: number; heading: number } {
  const construct = asConstruct(expr);
  if (construct == null || construct.type !== "Pose2d") {
    throw new CodeError(expr.line, `${what} should be a pose like Pose2d(x, y, heading), not ${describeExpr(expr)}.`);
  }
  if (construct.args.length !== 3) throw new CodeError(expr.line, `${what} needs exactly three numbers: x, y and heading.`);
  return {
    x: asCoordinate(construct.args[0], `${what} x`),
    y: asCoordinate(construct.args[1], `${what} y`),
    heading: asRotation(construct.args[2], `${what} heading`),
  };
}

/**
 * `Alliance.BLUE` (Java, Python) or `tempo::Alliance::Blue` (C++): the enum
 * member of `enumType`, upper-cased so both spellings compare equal.
 */
export function asEnumMember(expr: Expr, enumType: string, what: string): string {
  if (expr.kind === "name") {
    const canonical = canonicalType(expr.name);
    const dot = canonical.lastIndexOf(".");
    if (dot > 0 && canonical.slice(0, dot) === enumType) return canonical.slice(dot + 1).toUpperCase();
  }
  // C++ spells some constants as factories: `tempo::Arrival::Stop()`.
  const factory = asFactory(expr);
  if (factory != null && factory.type === enumType && factory.args.length === 0) return factory.method.toUpperCase();
  throw new CodeError(expr.line, `${what} should be one of the ${enumType} values, like ${enumType}.X, not ${describeExpr(expr)}.`);
}

export function asAlliance(expr: Expr): "blue" | "red" | "neutral" {
  const member = asEnumMember(expr, "Alliance", "The alliance");
  if (member === "BLUE") return "blue";
  if (member === "RED") return "red";
  if (member === "NEUTRAL") return "neutral";
  throw new CodeError(expr.line, `Alliance.${member} is not an alliance. Use BLUE, RED or NEUTRAL.`);
}
