import { parseLengthInput, parseMass } from "../../units/measurements";
import { deriveConstraints, isDriveMotor, modulesHaveDifferentHardware, parseDriveNumber, parseDriveSpeed, type DerivedConstraints } from "./deriveConstraints";
import { isHolonomic, type RobotConfig } from "./robotStore";
import { mecanumMargin, mecanumMarginValid, mecanumWheelOffsetsSet, strafeEfficiency, strafeEfficiencyValid } from "./mecanum";
import { angularLimitsIssue, configuredAngularLimits } from "./angularLimits";
import { configuredWheelCof } from "./wheelTreads";

export interface ConfigurationIssue {
  section: "drivetrain" | "modules" | "bumpers" | "wheels" | "limits";
  message: string;
}

const positive = (value: number | null): boolean => value !== null && Number.isFinite(value) && value > 0;
const numeric = parseDriveNumber;
const length = (value: string): number | null => parseLengthInput(value, "m");
const speed = parseDriveSpeed;

/**
 * the swerve drive supply current limit in amps; null when it is blank or the
 * drivetrain carries no module config, NaN when it does not parse.
 */
export function configuredSupplyCurrentLimit(cfg: RobotConfig): number | null {
  if (cfg.drivetrainType !== "swerve" || !cfg.supplyCurrentLimit?.trim()) return null;
  return numeric(cfg.supplyCurrentLimit);
}

/** validates the hardware values emitted by all three configuration generators. */
export function configurationIssue(cfg: RobotConfig, derived?: DerivedConstraints): ConfigurationIssue | null {
  const issue = (section: ConfigurationIssue["section"], message: string) => ({ section, message });
  if (!positive(length(cfg.drivetrain.length)) || !positive(length(cfg.drivetrain.width))) {
    return issue("drivetrain", "Frame length and width must be positive lengths.");
  }
  if (!positive(parseMass(cfg.mass))) return issue("drivetrain", "Robot mass must be positive, with a supported mass unit.");
  if (!positive(configuredWheelCof(cfg))) return issue("wheels", "Wheel grip must be a positive finite number.");
  if (!positive(numeric(cfg.slip))) return issue("wheels", "Drive current must be a positive finite number in amps.");
  const supply = configuredSupplyCurrentLimit(cfg);
  if (supply !== null && !positive(supply)) return issue("wheels", "Supply current limit must be blank or a positive finite number in amps.");
  if (cfg.driveSpeedAt12V?.trim() && !positive(speed(cfg.driveSpeedAt12V))) {
    return issue("wheels", "Measured speed at 12 V must be a positive finite speed.");
  }
  for (const side of ["front", "back", "left", "right"] as const) {
    const thickness = length(cfg.bumper[side]);
    if (thickness === null || thickness < 0) return issue("bumpers", `${side[0].toUpperCase()}${side.slice(1)} bumper thickness must be a nonnegative length.`);
  }
  const styles = cfg.bumper.perCorner ? Object.values(cfg.bumper.corners) : [cfg.bumper.style];
  if (styles.includes("round") && !positive(length(cfg.bumper.radius))) return issue("bumpers", "Rounded corners need a positive radius.");
  if (styles.includes("chamfer") && !positive(length(cfg.bumper.chamfer))) return issue("bumpers", "Chamfered corners need a positive chamfer length.");
  if (isHolonomic(cfg.drivetrainType)) {
    const mecanum = cfg.drivetrainType === "mecanum";
    const part = mecanum ? "wheel" : "module";
    // mecanum wheels without stated offsets take their lever arm from the footprint.
    const positioned = !mecanum || mecanumWheelOffsetsSet(cfg);
    if (mecanum && !strafeEfficiencyValid(strafeEfficiency(cfg))) {
      return issue("wheels", "Strafe efficiency must be greater than 0 and at most 1.");
    }
    if (mecanum && !mecanumMarginValid(mecanumMargin(cfg))) {
      return issue("wheels", "Mecanum margin must be at least 0 and below 1.");
    }
    const angularIssue = angularLimitsIssue(cfg);
    if (angularIssue) return issue("limits", angularIssue);
    if (cfg.momentOfInertiaKgM2 !== undefined && (!Number.isFinite(cfg.momentOfInertiaKgM2) || cfg.momentOfInertiaKgM2 < 0)) {
      return issue("drivetrain", "Robot MOI must be finite and nonnegative. Zero uses the uniform rectangular frame estimate.");
    }
    if (cfg.modules.length !== 4) return issue("modules", mecanum ? "Mecanum configuration needs four wheel positions." : "Swerve configuration needs four module positions.");
    for (const module of cfg.modules) {
      if (!isDriveMotor(module.motor)) return issue("modules", `${module.id} needs a supported drive motor.`);
      if (!positive(numeric(module.gearing))) return issue("modules", `${module.id} drive gearing must be a positive finite number.`);
      if (!positive(length(module.wheel))) return issue("modules", `${module.id} wheel radius must be a positive length.`);
      if (positioned && (length(module.x) === null || length(module.y) === null)) return issue("modules", `${module.id} position must contain valid lengths.`);
    }
    if (modulesHaveDifferentHardware(cfg)) {
      return issue("modules", `${mecanum ? "Wheel" : "Module"} hardware differs. Choose one motor, gearing and wheel radius for all ${part}s.`);
    }
    if (positioned && cfg.modules.every((module) => length(module.x) === 0 && length(module.y) === 0)) {
      return issue("modules", `At least one ${part} position must have a nonzero distance from the robot center.`);
    }
  } else {
    if (!positive(length(cfg.trackWidth))) return issue("modules", "Track width must be a positive length.");
    for (const side of ["left", "right"] as const) {
      const drive = cfg.differential[side];
      const name = side === "left" ? "Left" : "Right";
      if (!isDriveMotor(drive.motor)) return issue("modules", `${name} gearbox needs a supported drive motor.`);
      if (!positive(numeric(drive.gearing))) return issue("modules", `${name} drive gearing must be a positive finite number.`);
      if (!positive(length(drive.wheel))) return issue("modules", `${name} wheel radius must be a positive length.`);
      if (!Number.isInteger(drive.count) || drive.count < 1 || drive.count > 2) return issue("modules", `${name} gearbox needs one or two drive motors.`);
    }
  }
  if (!positive((derived ?? deriveConstraints(cfg)).maxAccelerationMps2)) {
    return issue("wheels", "Drive current cannot overcome the estimated drivetrain loss. Check measured speed at 12 V and the current limit.");
  }
  if (isHolonomic(cfg.drivetrainType)) {
    const calculatedAngularIssue = angularLimitsIssue(configuredAngularLimits(cfg, derived));
    if (calculatedAngularIssue) return issue("limits", calculatedAngularIssue);
  }
  return null;
}
