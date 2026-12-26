import { quantizeDocument } from "../../units/documentPrecision";
import type { RobotConfig } from "./robotStore";
import { deriveConstraints, projectWpilibRelease, type DerivedConstraints } from "./deriveConstraints";

export interface AngularLimits {
  maxAngularVelocityRadS: number;
  maxAngularAccelerationRadS2: number;
}

// Robot store updates replace the configuration object, invalidating its derived capabilities.
// They also follow the connected project's WPILib release, which picks the motor models.
const capabilities = new WeakMap<RobotConfig, { release: string | null; derived: DerivedConstraints }>();

function calculatedCapabilities(config: RobotConfig): DerivedConstraints {
  const release = projectWpilibRelease();
  let held = capabilities.get(config);
  if (!held || held.release !== release) { held = { release, derived: deriveConstraints(config) }; capabilities.set(config, held); }
  return held.derived;
}

export function angularLimitSources(config: RobotConfig): { velocity: boolean; acceleration: boolean } {
  const inferred = (value: number | undefined) => value === undefined || value === 0;
  return { velocity: config.autoAngularLimits?.velocity ?? inferred(config.maxAngularVelocityRadS),
    acceleration: config.autoAngularLimits?.acceleration ?? inferred(config.maxAngularAccelerationRadS2) };
}

/**
 * The robot-wide angular limits as Robot Configuration shows them and code generation writes
 * them: a custom limit as entered, a calculated one from the hardware alone. Paths plan with
 * `plannedAngularLimits` (runtimeLimits.ts), which holds what robot code makes of them.
 */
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

export function angularLimitsIssue(limits: Partial<AngularLimits>): string | null {
  for (const [key, label] of [
    ["maxAngularVelocityRadS", "Angular velocity"],
    ["maxAngularAccelerationRadS2", "Angular acceleration"],
  ] as const) {
    const value = limits[key] === undefined ? 0 : limits[key];
    if (!Number.isFinite(value) || value < 0) return `${label} must be a finite, nonnegative number. Zero takes the calculated limit.`;
  }
  return null;
}
