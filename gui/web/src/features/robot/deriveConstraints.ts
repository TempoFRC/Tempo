import { coreAuthoring } from "../../planner/coreAuthoring";
import { formatNumber } from "../../units/measurements";
import { formatMeasurement, SI_UNITS, type UnitPreferences } from "../../units/measurements";
import type { RobotConfig } from "./robotStore";
import { parseLengthInput, parseMass } from "../../units/measurements";
import { runtimeWheelRadius } from "./swervePresets";
import { configuredWheelCof } from "./wheelTreads";
import { correctlyRoundedHypot } from "./correctlyRoundedHypot";
import { footprintTurnRadiusM, mecanumTurnRadiusM, mecanumWheelOffsetsSet } from "./mecanum";

const parseLen = (value: string): number => parseLengthInput(value, "m") ?? NaN;

export type { RobotConfig };

export interface Motor { name: string; freeSpeedRadPerSec: number; stallTorqueNm: number; stallCurrentA: number; freeCurrentA: number; }

// WPILib DCMotor constants for one motor before gearing; keys match ModuleCfg.motor.
export const MOTORS: Record<string, Motor> = {
  "Kraken X60 (FOC)": { name: "Kraken X60 (FOC)", freeSpeedRadPerSec: 5800 * Math.PI / 30, stallTorqueNm: 9.37, stallCurrentA: 483, freeCurrentA: 2 },
  "Kraken X60":       { name: "Kraken X60",       freeSpeedRadPerSec: 6000 * Math.PI / 30, stallTorqueNm: 7.09, stallCurrentA: 366, freeCurrentA: 2 },
  "Falcon 500 (FOC)": { name: "Falcon 500 (FOC)", freeSpeedRadPerSec: 6080 * Math.PI / 30, stallTorqueNm: 5.84, stallCurrentA: 304, freeCurrentA: 1.5 },
  "Falcon 500":       { name: "Falcon 500",       freeSpeedRadPerSec: 6380 * Math.PI / 30, stallTorqueNm: 4.69, stallCurrentA: 257, freeCurrentA: 1.5 },
  "NEO":              { name: "NEO",              freeSpeedRadPerSec: 5676 * Math.PI / 30, stallTorqueNm: 2.60, stallCurrentA: 105, freeCurrentA: 1.8 },
  "NEO Vortex":       { name: "NEO Vortex",       freeSpeedRadPerSec: 6784 * Math.PI / 30, stallTorqueNm: 3.60, stallCurrentA: 211, freeCurrentA: 3.615 },
  "CIM":              { name: "CIM",              freeSpeedRadPerSec: 5310 * Math.PI / 30, stallTorqueNm: 2.42, stallCurrentA: 133, freeCurrentA: 2.7 },
  "MiniCIM":          { name: "MiniCIM",          freeSpeedRadPerSec: 5840 * Math.PI / 30, stallTorqueNm: 1.41, stallCurrentA: 89, freeCurrentA: 3 },
};

// WPILib 2027.0.0-alpha-8 changed the two Kraken X60 models, and 2027.1-1.0-beta keeps the
// new ones. Every other release Tempo builds for has the MOTORS values (tests/fixtures/api/motorPresets.json).
const MOTORS_2027_ALPHA8: Record<string, Motor> = {
  "Kraken X60 (FOC)": { name: "Kraken X60 (FOC)", freeSpeedRadPerSec: 5785 * Math.PI / 30, stallTorqueNm: 9.362, stallCurrentA: 476.1, freeCurrentA: 2 },
  "Kraken X60":       { name: "Kraken X60",       freeSpeedRadPerSec: 6065 * Math.PI / 30, stallTorqueNm: 7.157, stallCurrentA: 374.4, freeCurrentA: 2 },
};

let projectWpilib: string | null = null;
const projectWpilibListeners = new Set<() => void>();

/** the GradleRIO or RobotPy version of the connected robot project, or null with none; it picks the motor models robot code is written for. */
export function setProjectWpilib(version: string | null): void {
  if (version === projectWpilib) return;
  projectWpilib = version;
  for (const listener of projectWpilibListeners) listener();
}

/** the version `setProjectWpilib` holds. Values derived from a robot config change with it, so a cache of them keys on it. */
export function projectWpilibRelease(): string | null {
  return projectWpilib;
}

/** calls `listener` whenever the connected project's version changes; returns the unsubscribe. */
export function subscribeProjectWpilib(listener: () => void): () => void {
  projectWpilibListeners.add(listener);
  return () => { projectWpilibListeners.delete(listener); };
}

/** whether a GradleRIO (`2027.1-1.0-beta`) or RobotPy (`2027.1.0b1`) version has the alpha-8 motor models: a 2027 release other than alpha 1 to 7. */
export function hasAlpha8Motors(version: string | null): boolean {
  const release = version?.trim() ?? "";
  return release.startsWith("2027.") && !/^2027\.0\.0-?a(?:lpha-)?[1-7](?!\d)/.test(release);
}

/**
 * the motor model the WPILib of `release` builds for `name`, which is what the bindings
 * compare a stated 12 V speed with. With no connected project it is the MOTORS entry.
 */
export function projectDriveMotor(name: string, release: string | null = projectWpilib): Motor {
  const motor = resolveDriveMotor(name);
  return hasAlpha8Motors(release) ? MOTORS_2027_ALPHA8[motor.name] ?? motor : motor;
}

/**
 * the motor free speed a 12 V speed stated for an unmeasured drive comes from. With a
 * connected project it is that WPILib's model. With none the release is unknown, and it
 * is the slowest of the models the supported releases have: the bindings warn about a
 * stated 12 V speed above their model's free speed, and no release's model is below it.
 */
export function statedFreeSpeedRadPerSec(name: string, release: string | null = projectWpilib): number {
  if (release !== null) return projectDriveMotor(name, release).freeSpeedRadPerSec;
  const motor = resolveDriveMotor(name);
  return Math.min(motor.freeSpeedRadPerSec, MOTORS_2027_ALPHA8[motor.name]?.freeSpeedRadPerSec ?? Infinity);
}

// legacy camelCase aliases, so a motor stored under an old key still resolves.
const MOTOR_KEY_ALIASES: Record<string, string> = {
  KrakenX60Foc: "Kraken X60 (FOC)",
  KrakenX60:    "Kraken X60",
  Falcon500Foc: "Falcon 500 (FOC)",
  Falcon500:    "Falcon 500",
  NEO:          "NEO",
  NEOVortex:    "NEO Vortex",
  CIM:          "CIM",
  MiniCIM:      "MiniCIM",
};

export function resolveDriveMotor(name: string): Motor {
  return MOTORS[name] ?? MOTORS[MOTOR_KEY_ALIASES[name] ?? ""] ?? MOTORS["Kraken X60 (FOC)"];
}

export function isDriveMotor(name: string): boolean {
  return Object.hasOwn(MOTORS, name) || Object.hasOwn(MOTOR_KEY_ALIASES, name);
}

export function parseDriveNumber(value: string): number {
  return /^[+-]?(?:\d+\.?\d*|\.\d+)(?:e[+-]?\d+)?$/i.test(value.trim()) ? Number(value) : NaN;
}

export function parseDriveSpeed(value: string): number {
  return parseDriveNumber(value.trim().replace(/\s*m\/s$/i, ""));
}

export function modulesHaveDifferentHardware(cfg: RobotConfig): boolean {
  const first = cfg.modules[0];
  const equalValue = (left: string, right: string, parse: (value: string) => number) => {
    const a = parse(left), b = parse(right);
    return Number.isFinite(a) && Number.isFinite(b)
      ? Math.abs(a - b) <= 8 * Number.EPSILON * Math.max(1, Math.abs(a), Math.abs(b))
      : left.trim() === right.trim();
  };
  const motor = (name: string) => isDriveMotor(name) ? resolveDriveMotor(name).name : name;
  return Boolean(first && cfg.modules.some((m) =>
    motor(m.motor) !== motor(first.motor)
      || !equalValue(m.gearing, first.gearing, parseDriveNumber) || !equalValue(m.wheel, first.wheel, parseLen)));
}

export interface DerivedConstraints {
  maxVelocityMps: number;
  driveSpeedAt12VMps: number;
  /** the velocity robot code takes with none stated: the 12 V speed, measured or estimated. */
  velocityLimitMps: number;
  measuredDriveSpeed: boolean;
  maxAccelerationMps2: number;
  maxCentripetalMps2: number;
  motorAccelerationMps2: number;
  lossAccelerationMps2: number;
  accelerationLimiter: "motor" | "grip";
  maxAngularVelocityRadS: number;
  maxAngularAccelerationRadS2: number;
  /** the most a stated limit can raise each estimate to, from simple physics with no loss
   *  (the core's drive_model::Ceilings): the theoretical wheel free speed (the 12 V speed where
   *  that is faster), the force at the current limit from rest over the mass within grip, grip,
   *  and the turn rate and angular acceleration those give. The angular acceleration is over
   *  the bumper outline's plate whatever inertia is entered, since robot code has no inertia
   *  setting. Infinity where robot code has no drive model (mecanum) or a drive turns with
   *  its path (differential angular). */
  ceilings: { velocityMps: number; accelerationMps2: number; centripetalMps2: number;
    angularVelocityRadS: number; angularAccelerationRadS2: number };
}

const G = 9.81;

// guard parsed values against NaN/Infinity when inputs are empty or invalid.
const finiteOr = (v: number, d: number) => (Number.isFinite(v) && v > 0 ? v : d);

/** geared motor quantities at the wheel; torque losses oppose acceleration. */
function gearbox(motorName: string, gearing: number, wheelRadiusM: number, count: number) {
  const motor = projectDriveMotor(motorName);
  const vFree = (motor.freeSpeedRadPerSec / gearing) * wheelRadiusM;
  const forcePerAmp = motor.stallTorqueNm / motor.stallCurrentA * gearing / wheelRadiusM * count;
  return {
    motor, gearing, wheelRadiusM, count, vFree, forcePerAmp,
    forces(speedAt12V: number, configuredCurrentA: number, budget: number) {
      if (![gearing, wheelRadiusM, count, speedAt12V, configuredCurrentA, budget].every(Number.isFinite)
          || gearing <= 0 || wheelRadiusM <= 0) {
        return { grossCurrent: NaN, lossCurrent: NaN, budgetCurrent: NaN, warningCode: 0, net: NaN, loss: NaN, gross: NaN };
      }
      const result = coreAuthoring<{ netTorque: number; lossTorque: number; grossTorque: number; grossCurrent: number;
        lossCurrent: number; budgetCurrent: number; warningCode: number }>({
        op: "drive", motor: { nominalVoltage: 12, stallTorque: motor.stallTorqueNm * gearing,
          stallCurrent: motor.stallCurrentA, freeCurrent: motor.freeCurrentA,
          freeSpeed: motor.freeSpeedRadPerSec / gearing },
        current: configuredCurrentA, count, speed: speedAt12V, radius: wheelRadiusM, fraction: budget,
      });
      return { ...result, net: result.netTorque / wheelRadiusM, loss: result.lossTorque / wheelRadiusM,
        gross: result.grossTorque / wheelRadiusM };
    },
  };
}

export function deriveConstraintDetails(cfg: RobotConfig, budget = { current: 1, grip: 1 }) {
  const massKg = finiteOr(parseMass(cfg.mass), 54);
  const cof = finiteOr(configuredWheelCof(cfg), 1.1) * budget.grip;
  const currentLimitA = finiteOr(parseDriveNumber(cfg.slip), 60);
  const maxCentripetalMps2 = cof * G;

  let gearboxes: ReturnType<typeof gearbox>[];
  if (cfg.drivetrainType === "differential") {
    const d = cfg.differential;
    const side = (s: typeof d.left) =>
      gearbox(s.motor, finiteOr(parseDriveNumber(s.gearing), 8.45), finiteOr(parseLen(s.wheel), 0.0762), Math.max(1, s.count || 1));
    gearboxes = [side(d.left), side(d.right)];
  } else {
    const mod0 = cfg.modules[0];
    const numModules = cfg.modules.length || 4;
    gearboxes = [gearbox(
      mod0?.motor ?? "Kraken X60 (FOC)", finiteOr(parseDriveNumber(mod0?.gearing ?? ""), 6.12),
      finiteOr(runtimeWheelRadius(cfg, parseLen(mod0?.wheel ?? "")), 0.0508), numModules)];
  }

  const maxVelocityMps = Math.min(...gearboxes.map((side) => side.vFree));
  const measuredSpeed = parseDriveSpeed(cfg.driveSpeedAt12V ?? "");
  const measuredDriveSpeed = Number.isFinite(measuredSpeed) && measuredSpeed > 0;
  const driveSpeedAt12VMps = measuredDriveSpeed ? measuredSpeed : maxVelocityMps;
  const velocityLimitMps = driveSpeedAt12VMps;
  const forces = gearboxes.map((side) => side.forces(driveSpeedAt12VMps, currentLimitA, budget.current));
  const totalForce = forces.reduce((sum, force) => sum + force.net, 0);
  const accelFromTorque = totalForce / massKg;
  const maxAccelerationMps2 = Math.min(accelFromTorque, maxCentripetalMps2);
  const frameLengthM = parseLen(cfg.drivetrain.length);
  const frameWidthM = parseLen(cfg.drivetrain.width);
  const configuredInertia = cfg.momentOfInertiaKgM2;
  const estimatedInertia = configuredInertia === undefined || configuredInertia === 0;
  // the bumper outline's plate, as the core estimates it (drive_model::gyration_radius_sq)
  const bumpersM = [cfg.bumper.front, cfg.bumper.back, cfg.bumper.left, cfg.bumper.right].map(parseLen);
  const momentOfInertiaKgM2 = estimatedInertia
    ? parseMass(cfg.mass) * coreAuthoring<number>({ op: "gyration", vertices: [], robotRadius: 0,
      frame: [frameLengthM, frameWidthM], bumpers: bumpersM })
    : configuredInertia;
  // a swerve module pushes tangentially at its distance from the origin. A mecanum wheel
  // spins at omega (|x| + |y|) in pure rotation, and by virtual work its tractive force
  // turns the robot through that same lever arm. Grip caps each wheel's tractive force at
  // its share of mu m g, the same cap the linear acceleration takes.
  const mecanum = cfg.drivetrainType === "mecanum";
  // without wheel offsets every mecanum wheel turns through the footprint lever arm the core
  // derives, and the core caps the angular acceleration at a / R for it
  const wheelPositions = !mecanum || mecanumWheelOffsetsSet(cfg);
  const mecanumArm = mecanum && !wheelPositions ? footprintTurnRadiusM(cfg) : null;
  const angularModules = cfg.drivetrainType === "differential" ? [] : cfg.modules.map((module) => {
    const radiusM = mecanumArm !== null ? mecanumArm
      : mecanum ? Math.abs(parseLen(module.x)) + Math.abs(parseLen(module.y))
      : correctlyRoundedHypot(parseLen(module.x), parseLen(module.y));
    const drive = gearbox(module.motor, parseDriveNumber(module.gearing), runtimeWheelRadius(cfg, parseLen(module.wheel)), 1);
    const force = drive.forces(driveSpeedAt12VMps, currentLimitA, budget.current);
    const gripForceN = cof * parseMass(cfg.mass) * G / cfg.modules.length;
    return { radiusM, speedMps: driveSpeedAt12VMps,
      motorForceN: force.net, gripForceN, forceN: Math.min(force.net, gripForceN) };
  });
  const angularTorqueNm = angularModules.reduce((sum, module) => sum + module.radiusM * module.forceN, 0);
  const angularGeometryKnown = angularModules.length > 0
    && Number.isFinite(parseMass(cfg.mass)) && parseMass(cfg.mass) > 0
    && Number.isFinite(configuredWheelCof(cfg)) && configuredWheelCof(cfg) > 0
    && Number.isFinite(parseDriveNumber(cfg.slip)) && parseDriveNumber(cfg.slip) > 0
    && !modulesHaveDifferentHardware(cfg)
    && cfg.modules.every((module) => isDriveMotor(module.motor) && parseDriveNumber(module.gearing) > 0 && parseLen(module.wheel) > 0)
    && angularModules.every((module) => Number.isFinite(module.radiusM) && module.radiusM >= 0)
    && angularModules.some((module) => module.radiusM > 0)
    && Number.isFinite(momentOfInertiaKgM2) && momentOfInertiaKgM2 > 0;
  const angularGeometryValid = angularGeometryKnown && (!cfg.driveSpeedAt12V?.trim() || measuredDriveSpeed);
  const maxAngularVelocityRadS = cfg.drivetrainType === "differential" ? 0 : angularGeometryValid
    ? Math.min(...angularModules.filter((module) => module.radiusM > 0).map((module) => module.speedMps / module.radiusM)) : NaN;
  // the core's default (drive_model::angular_acceleration), the one robot code takes when it
  // states no angular acceleration: the wheels' share of the linear acceleration, through the
  // mean module offset (a mecanum drive's turn radius), against the yaw inertia. Robot code
  // has no inertia setting and takes the bumper outline's plate (`gyrationSq` null).
  const angularAccelerationOf = (accelerationMps2: number, gyrationSq: number | null) =>
    cfg.drivetrainType === "differential" || !angularGeometryKnown ? NaN : coreAuthoring<number>({
      op: "angularAcceleration", kind: mecanum ? "mecanum" : "swerve",
      moduleOffsets: wheelPositions ? cfg.modules.map((module) => [parseLen(module.x), parseLen(module.y)]) : [],
      vertices: [], frame: [frameLengthM, frameWidthM], bumpers: bumpersM,
      mecanumTurnRadius: mecanum ? mecanumTurnRadiusM(cfg) : null,
      robotRadius: 0, acceleration: accelerationMps2, gyrationSq,
    }) || NaN;
  const maxAngularAccelerationRadS2 = cfg.drivetrainType === "differential" ? 0 : angularGeometryValid
    ? angularAccelerationOf(maxAccelerationMps2, estimatedInertia ? null : momentOfInertiaKgM2 / parseMass(cfg.mass)) : NaN;
  const usable = (value: number) => Number.isFinite(value) && value > 0 ? value : Infinity;
  const ceilingVelocityMps = mecanum ? Infinity : usable(Math.max(maxVelocityMps, driveSpeedAt12VMps));
  const ceilingAccelerationMps2 = mecanum ? Infinity
    : usable(Math.min(forces.reduce((sum, force) => sum + force.gross, 0) / massKg, maxCentripetalMps2));
  const driveRadiusM = Math.max(0, ...angularModules.map((module) => module.radiusM));
  const ceilings = {
    velocityMps: ceilingVelocityMps,
    accelerationMps2: ceilingAccelerationMps2,
    centripetalMps2: mecanum ? Infinity : usable(maxCentripetalMps2),
    angularVelocityRadS: cfg.drivetrainType !== "swerve" || !angularGeometryKnown ? Infinity
      : usable(ceilingVelocityMps / driveRadiusM),
    angularAccelerationRadS2: cfg.drivetrainType !== "swerve" || !angularGeometryKnown ? Infinity
      : usable(angularAccelerationOf(ceilingAccelerationMps2, null)),
  };
  const constraints: DerivedConstraints = {
    maxVelocityMps, driveSpeedAt12VMps, velocityLimitMps, measuredDriveSpeed, maxAccelerationMps2, maxCentripetalMps2,
    motorAccelerationMps2: accelFromTorque,
    lossAccelerationMps2: forces.reduce((sum, force) => sum + force.loss, 0) / massKg,
    accelerationLimiter: accelFromTorque < maxCentripetalMps2 ? "motor" : "grip",
    maxAngularVelocityRadS, maxAngularAccelerationRadS2, ceilings,
  };
  return {
    constraints, massKg, cof, gravityMps2: G, currentLimitA, totalForce,
    frameLengthM, frameWidthM, gyrationSqM2: momentOfInertiaKgM2 / parseMass(cfg.mass),
    wheelPositions, momentOfInertiaKgM2, estimatedInertia, angularModules, angularTorqueNm,
    /** the farthest module from the robot origin (a mecanum drive's turn radius): the turn
     *  rate robot code takes with none stated is its velocity over this. 0 for a differential drive. */
    driveRadiusM,
    /** the angular acceleration robot code takes with none stated at linear acceleration
     *  `accelerationMps2` (drive_model::default_angular_acceleration); NaN where the geometry gives none. */
    angularAccelerationAt: (accelerationMps2: number) => angularAccelerationOf(accelerationMps2, null),
    gearboxes: gearboxes.map(({ forces: _forces, ...side }, index) => ({ ...side, ...forces[index] })),
  };
}

export function deriveConstraints(cfg: RobotConfig, budget = { current: 1, grip: 1 }): DerivedConstraints {
  return deriveConstraintDetails(cfg, budget).constraints;
}

const CALIBRATION_GROUPS = { differential: ["Left gearbox", "Right gearbox"], swerve: ["Drive module"], mecanum: ["Drive wheel"] };

/**
 * drivetrain-loss calibration warnings for an entered 12 V wheel speed, one per motor
 * group. An estimated speed is the model free speed itself, so only an entered speed
 * carries a claim the motor model can contradict.
 *
 * The editor, Java, C++ and Python evaluate the same two predicates on the same
 * quantities and report the same sentences.
 */
export function driveCalibrationWarnings(cfg: RobotConfig, preferences: UnitPreferences = SI_UNITS): string[] {
  const details = deriveConstraintDetails(cfg);
  const speed = details.constraints.driveSpeedAt12VMps;
  if (!details.constraints.measuredDriveSpeed) return [];
  const groups = CALIBRATION_GROUPS[cfg.drivetrainType];
  return details.gearboxes.flatMap((side, index) => {
    const group = groups[index] ?? groups[0];
    const budgetCurrent = side.budgetCurrent;
    if (side.warningCode === 1) {
      return [`${group}: the supplied 12 V drive speed ${formatMeasurement(speed, "m/s", preferences, 3, true)} is at or above the motor`
        + ` model's free speed ${formatMeasurement(side.vFree, "m/s", preferences, 3, true)}, so the calibrated drivetrain loss falls to`
        + ` ${formatNumber(side.lossCurrent, 2)} A and the derived acceleration is optimistic. Check the motor`
        + " type, gearing and wheel radius."];
    }
    if (side.warningCode === 2) {
      return [`${group}: the supplied 12 V drive speed ${formatMeasurement(speed, "m/s", preferences, 3, true)} infers`
        + ` ${formatNumber(side.lossCurrent, 2)} A of drivetrain loss from the ${formatNumber(budgetCurrent, 2)} A`
        + ` drive current budget, ${formatNumber(100 * side.lossCurrent / budgetCurrent, 1)}% of it, and leaves`
        + ` ${formatNumber(budgetCurrent - side.lossCurrent, 2)} A to accelerate with near that speed. A measured 12 V speed`
        + ` leaves the loss below 70% of the budget; a larger`
        + " share is an operating speed cap supplied where a measurement belongs. Measure the wheel surface"
        + " speed at 12 V, and cap path speed with the trajectory velocity limit instead."];
    }
    return [];
  });
}

export function footprintDims(cfg: RobotConfig): { lenM: number; widM: number } {
  const { drivetrain, bumper } = cfg;
  return {
    lenM: parseLen(drivetrain.length) + parseLen(bumper.front) + parseLen(bumper.back),
    widM: parseLen(drivetrain.width)  + parseLen(bumper.left)  + parseLen(bumper.right),
  };
}
