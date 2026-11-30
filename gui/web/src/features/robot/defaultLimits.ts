import { quantizeDocument } from "../../units/documentPrecision";
import { deriveConstraints, parseDriveSpeed } from "./deriveConstraints";
import type { RobotConfig } from "./robotStore";

/** persisted scalar defaults used to recognize settings from older projects. */
export const DEFAULT_LIMITS = { maxV: 4.5, maxA: 3, maxC: 8.1 } as const;
export const hasDefaultLimits = (p: { maxV: number; maxA: number; maxC: number }): boolean =>
  Math.abs(p.maxV - DEFAULT_LIMITS.maxV) < 1e-9 && Math.abs(p.maxA - DEFAULT_LIMITS.maxA) < 1e-9 && Math.abs(p.maxC - DEFAULT_LIMITS.maxC) < 1e-9;

export type LimitKey = "maxV" | "maxA" | "maxC";
export type PathLimitSources = Record<LimitKey, boolean>;
export interface DefaultPathLimits extends Record<LimitKey, number> {
  autoPathLimits?: boolean | PathLimitSources;
}

export function calculatedPathLimits(source: DefaultPathLimits["autoPathLimits"]): PathLimitSources {
  if (typeof source === "object" && source !== null) {
    return { maxV: source.maxV !== false, maxA: source.maxA !== false, maxC: source.maxC !== false };
  }
  return { maxV: source !== false, maxA: source !== false, maxC: source !== false };
}

/** legacy velocity caps become visible overrides when they lower the hardware estimate. */
export function migrateDefaultLimits(stored: Partial<DefaultPathLimits>, config: RobotConfig): DefaultPathLimits {
  const values = { ...DEFAULT_LIMITS, ...stored };
  const source = stored.autoPathLimits ?? hasDefaultLimits(values);
  const autoPathLimits = calculatedPathLimits(source);
  if (source === true) {
    const cap = typeof config.maxV === "string" ? parseDriveSpeed(config.maxV) : NaN;
    if (Number.isFinite(cap) && cap > 0 && cap < deriveConstraints(config).velocityLimitMps) {
      values.maxV = cap;
      autoPathLimits.maxV = false;
    }
  }
  return { maxV: values.maxV, maxA: values.maxA, maxC: values.maxC, autoPathLimits };
}

export function defaultPathLimits(settings: DefaultPathLimits, config: RobotConfig) {
  const source = calculatedPathLimits(settings.autoPathLimits);
  if (!source.maxV && !source.maxA && !source.maxC) return quantizeDocument({ maxV: settings.maxV, maxA: settings.maxA, maxC: settings.maxC });
  const derived = deriveConstraints(config);
  return quantizeDocument({
    maxV: source.maxV ? derived.velocityLimitMps : settings.maxV,
    maxA: source.maxA ? derived.maxAccelerationMps2 : settings.maxA,
    maxC: source.maxC ? derived.maxCentripetalMps2 : settings.maxC,
  });
}

/**
 * The default path limits as generated code takes them: the values, and which
 * of them Tempo calculates, which the code leaves out.
 */
export function pathLimitsForCode(settings: DefaultPathLimits, config: RobotConfig) {
  return { ...defaultPathLimits(settings, config), calculated: calculatedPathLimits(settings.autoPathLimits) };
}

/**
 * The default path limits once a config is read: a limit it states is custom,
 * and one it leaves out is calculated. A mecanum config states all of them, so
 * a stated value equal to the calculated one reads as calculated. One a kept
 * line sets (`held`) stays as it was.
 */
export function importedPathLimits(stated: Partial<Record<LimitKey, number>> | undefined, settings: DefaultPathLimits, config: RobotConfig,
  held: readonly LimitKey[] = []): DefaultPathLimits {
  const derived = config.drivetrainType === "mecanum" ? defaultPathLimits({ ...settings, autoPathLimits: true }, config) : null;
  const before = calculatedPathLimits(settings.autoPathLimits);
  const calculated = (key: LimitKey) => held.includes(key) ? before[key]
    : stated?.[key] === undefined || !!derived && quantizeDocument(stated[key]!) === derived[key];
  const autoPathLimits = { maxV: calculated("maxV"), maxA: calculated("maxA"), maxC: calculated("maxC") };
  const value = (key: LimitKey) => autoPathLimits[key] || held.includes(key) ? settings[key] : stated![key]!;
  return { maxV: value("maxV"), maxA: value("maxA"), maxC: value("maxC"), autoPathLimits };
}

/** a custom limit as robot code plans it: at or below the hardware estimate as entered, above
 *  it up to the drivetrain's ceiling from simple physics (`DerivedConstraints.ceilings`), the
 *  core's drive_model::speed_limits. Without a drive model the ceiling is infinite. */
export function withinCeiling(value: number, estimate: number, ceiling: number): number {
  return value > estimate * (1 + 1e-9) ? Math.min(value, Math.max(ceiling, estimate)) : Math.min(value, estimate);
}

/** the default path limits paths plan with: `defaultPathLimits` with each custom limit held
 *  within the drivetrain's ceiling, as robot code's Speed.FULL holds it. The authored values
 *  `defaultPathLimits` gives are the ones code generation writes. */
export function plannedPathLimits(settings: DefaultPathLimits, config: RobotConfig) {
  const source = calculatedPathLimits(settings.autoPathLimits);
  const limits = defaultPathLimits(settings, config);
  if (source.maxV && source.maxA && source.maxC) return limits;
  const derived = deriveConstraints(config);
  const { ceilings } = derived;
  return quantizeDocument({
    maxV: source.maxV ? limits.maxV : withinCeiling(limits.maxV, derived.velocityLimitMps, ceilings.velocityMps),
    maxA: source.maxA ? limits.maxA : withinCeiling(limits.maxA, derived.maxAccelerationMps2, ceilings.accelerationMps2),
    maxC: source.maxC ? limits.maxC : withinCeiling(limits.maxC, derived.maxCentripetalMps2, ceilings.centripetalMps2),
  });
}
