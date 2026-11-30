import { parseLen, parseLengthInput } from "../../units/measurements";
import { quantize } from "../../units/precision";
import { DEFAULT_STRAFE_EFFICIENCY, type RobotConfig } from "./robotStore";
import { parseDriveNumber } from "./deriveConstraints";
import { robotOutline } from "./robotOutline";

const length = (value: string): number => parseLengthInput(value, "m") ?? NaN;

/** configured strafe efficiency; NaN when the text is not a number. */
export function strafeEfficiency(cfg: Pick<RobotConfig, "strafeEfficiency">): number {
  const text = cfg.strafeEfficiency?.trim();
  return text ? parseDriveNumber(text) : DEFAULT_STRAFE_EFFICIENCY;
}

export function strafeEfficiencyValid(value: number): boolean {
  return Number.isFinite(value) && value > 0 && value <= 1;
}

export function mecanumMargin(cfg: Pick<RobotConfig, "mecanumMargin">): number {
  const text = cfg.mecanumMargin?.trim();
  return text ? parseDriveNumber(text) : 0;
}

export function mecanumMarginValid(value: number): boolean {
  return Number.isFinite(value) && value >= 0 && value < 1;
}

type TurnRadiusInputs = Pick<RobotConfig, "modules" | "drivetrain" | "bumper" | "mecanumWheelOffsets">;

/** true when the wheel positions in the module table are the mecanum wheel offsets. */
export function mecanumWheelOffsetsSet(cfg: Pick<RobotConfig, "mecanumWheelOffsets">): boolean {
  return cfg.mecanumWheelOffsets === true;
}

/** bumper footprint length and width, frame plus bumpers. */
function footprintSizeM(cfg: Pick<RobotConfig, "drivetrain" | "bumper">): { lengthM: number; widthM: number } {
  const { drivetrain, bumper } = cfg;
  return { lengthM: length(drivetrain.length) + length(bumper.front) + length(bumper.back),
    widthM: length(drivetrain.width) + length(bumper.left) + length(bumper.right) };
}

/**
 * the turning lever arm the core takes from the footprint when a configuration names no
 * wheel offsets: the largest |x| + |y| over the vertices of the bumper outline the robot
 * code builds. Square corners give half the footprint length plus half its width;
 * rounded and chamfered corners give less. An outline that does not build falls back to
 * the square-cornered footprint.
 */
export function footprintTurnRadiusM(cfg: Pick<RobotConfig, "drivetrain" | "bumper">): number {
  const outline = robotOutline(cfg);
  if (outline) return Math.max(...outline.vertices.map(({ x_m, y_m }) => Math.abs(x_m) + Math.abs(y_m)));
  const { lengthM, widthM } = footprintSizeM(cfg);
  return (lengthM + widthM) / 2;
}

/**
 * wheel positions toward the corners of the bumper footprint, scaled so their |x| + |y|
 * equals footprintTurnRadiusM. Stating them keeps the turning limit.
 */
export function footprintWheelPositions(cfg: Pick<RobotConfig, "modules" | "drivetrain" | "bumper">): RobotConfig["modules"] {
  const { lengthM, widthM } = footprintSizeM(cfg);
  const scale = footprintTurnRadiusM(cfg) / ((lengthM + widthM) / 2);
  const meters = (value: number) => `${Number.isFinite(value) ? quantize(value, 5) : 0} m`;
  return cfg.modules.map((wheel) => ({ ...wheel,
    x: meters((wheel.id.startsWith("B") ? -lengthM : lengthM) / 2 * scale),
    y: meters((wheel.id.endsWith("R") ? -widthM : widthM) / 2 * scale) }));
}

/**
 * lever arm of a mecanum wheel in pure rotation. Inverse mecanum kinematics give each
 * wheel speed vx +/- vy +/- omega (|x| + |y|) for 45 degree rollers, so the largest
 * |x| + |y| sets how fast the robot can turn. A rectangular layout gives half the
 * wheelbase plus half the track width. Without stated wheel offsets, or when they do not
 * parse, the radius comes from the bumper outline, as the core derives it.
 */
export function mecanumTurnRadiusM(cfg: TurnRadiusInputs): number {
  if (mecanumWheelOffsetsSet(cfg)) {
    const arms = cfg.modules.map((wheel) => Math.abs(length(wheel.x)) + Math.abs(length(wheel.y)));
    if (arms.length > 0 && arms.every(Number.isFinite) && arms.some((arm) => arm > 0)) return Math.max(...arms);
  }
  return footprintTurnRadiusM(cfg);
}

/**
 * the core caps a mecanum robot's turning rate at max velocity / k, since a wheel at
 * lever arm k reaches max velocity at that rate. Infinity when the cap does not apply.
 */
export function mecanumAngularVelocityCapRadS(cfg: TurnRadiusInputs & Pick<RobotConfig, "drivetrainType">, maxVelocityMps: number): number {
  if (cfg.drivetrainType !== "mecanum") return Infinity;
  const radius = mecanumTurnRadiusM(cfg);
  return Number.isFinite(maxVelocityMps) && maxVelocityMps > 0 && Number.isFinite(radius) && radius > 0
    ? maxVelocityMps / radius : Infinity;
}

/**
 * the core's cap on a mecanum robot's angular acceleration: max acceleration / k, the
 * rate change at which turning alone takes every wheel's acceleration limit. Infinity
 * for swerve and differential drives or without a turn radius.
 */
export function mecanumAngularAccelerationCapRadS2(cfg: TurnRadiusInputs & Pick<RobotConfig, "drivetrainType">, maxAccelerationMps2: number): number {
  return mecanumAngularVelocityCapRadS(cfg, maxAccelerationMps2);
}

export interface MecanumPlanInputs {
  strafeEfficiency: number;
  mecanumMargin: number;
  turnRadiusM: number;
}

/** what the routed preview needs to know about the drivetrain. */
export interface DrivetrainPlanInputs {
  /** 0 = holonomic (swerve or mecanum), 1 = differential. */
  drivetrain: 0 | 1;
  trackM: number;
  mecanum?: MecanumPlanInputs;
}

export function drivetrainPlanInputs(cfg: Pick<RobotConfig, "drivetrainType" | "trackWidth" | "strafeEfficiency" | "mecanumMargin" | "modules" | "drivetrain" | "bumper" | "mecanumWheelOffsets">): DrivetrainPlanInputs {
  const inputs: DrivetrainPlanInputs = { drivetrain: cfg.drivetrainType === "differential" ? 1 : 0, trackM: parseLen(cfg.trackWidth) };
  if (cfg.drivetrainType === "mecanum") {
    inputs.mecanum = { mecanumMargin: mecanumMargin(cfg), strafeEfficiency: strafeEfficiency(cfg), turnRadiusM: mecanumTurnRadiusM(cfg) };
  }
  return inputs;
}

/** a string that changes whenever the preview's drivetrain inputs change. */
export function drivetrainPlanStamp(cfg: Parameters<typeof drivetrainPlanInputs>[0]): string {
  return JSON.stringify([cfg.drivetrainType, drivetrainPlanInputs(cfg)]);
}
