import { quantizeDocument } from "../../units/documentPrecision";
import type { RobotConfig } from "./robotStore";
import { deriveConstraints, type DerivedConstraints } from "./deriveConstraints";

export interface AngularLimits {
  maxAngularVelocityRadS: number;
  maxAngularAccelerationRadS2: number;
}

// Robot store updates replace the configuration object, invalidating its derived capabilities.
const capabilities = new WeakMap<RobotConfig, DerivedConstraints>();

function calculatedCapabilities(config: RobotConfig): DerivedConstraints {
  let derived = capabilities.get(config);
  if (!derived) { derived = deriveConstraints(config); capabilities.set(config, derived); }
  return derived;
}

export function angularLimitSources(config: RobotConfig): { velocity: boolean; acceleration: boolean } {
  const inferred = (value: number | undefined) => value === undefined || value === 0;
  return { velocity: config.autoAngularLimits?.velocity ?? inferred(config.maxAngularVelocityRadS),
    acceleration: config.autoAngularLimits?.acceleration ?? inferred(config.maxAngularAccelerationRadS2) };
}

export function configuredAngularLimits(config: RobotConfig, calculated?: DerivedConstraints): AngularLimits {
  if (config.drivetrainType === "differential") return { maxAngularVelocityRadS: 0, maxAngularAccelerationRadS2: 0 };
  if (angularLimitsIssue(config)) return {
    maxAngularVelocityRadS: config.maxAngularVelocityRadS === undefined ? 0 : config.maxAngularVelocityRadS,
    maxAngularAccelerationRadS2: config.maxAngularAccelerationRadS2 === undefined ? 0 : config.maxAngularAccelerationRadS2,
  };
  const source = angularLimitSources(config);
  const derived = source.velocity || source.acceleration ? calculated ?? calculatedCapabilities(config) : null;
  const capability = (value: number) => Number.isFinite(value) && value > 0 ? value : NaN;
  return quantizeDocument({ maxAngularVelocityRadS: source.velocity ? capability(derived!.maxAngularVelocityRadS) : config.maxAngularVelocityRadS ?? 0,
    maxAngularAccelerationRadS2: source.acceleration ? capability(derived!.maxAngularAccelerationRadS2) : config.maxAngularAccelerationRadS2 ?? 0 });
}

/** the robot-wide angular limits paths plan with: `configuredAngularLimits` with a custom
 *  limit above the drivetrain's ceiling lowered to it, as robot code lowers it. The configured
 *  values are the ones code generation writes. */
export function plannedAngularLimits(config: RobotConfig): AngularLimits {
  const limits = configuredAngularLimits(config);
  if (config.drivetrainType === "differential" || angularLimitsIssue(config)) return limits;
  const source = angularLimitSources(config);
  if (source.velocity && source.acceleration) return limits;
  const { ceilings } = calculatedCapabilities(config);
  const lowered = (value: number, ceiling: number) => value > 0 ? Math.min(value, ceiling) : value;
  return quantizeDocument({
    maxAngularVelocityRadS: source.velocity ? limits.maxAngularVelocityRadS
      : lowered(limits.maxAngularVelocityRadS, ceilings.angularVelocityRadS),
    maxAngularAccelerationRadS2: source.acceleration ? limits.maxAngularAccelerationRadS2
      : lowered(limits.maxAngularAccelerationRadS2, ceilings.angularAccelerationRadS2),
  });
}

export function angularLimitsIssue(limits: Partial<AngularLimits>): string | null {
  for (const [key, label] of [
    ["maxAngularVelocityRadS", "Angular velocity"],
    ["maxAngularAccelerationRadS2", "Angular acceleration"],
  ] as const) {
    const value = limits[key] === undefined ? 0 : limits[key];
    if (!Number.isFinite(value) || value < 0) return `${label} must be a finite, nonnegative number. Zero leaves it unlimited.`;
  }
  return null;
}
