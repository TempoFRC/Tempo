// The limits robot code runs with, resolved from the config the editor generates the way the
// library resolves it (drive_model::ResolvedConfig in the core, over the constraints each
// binding's LimitsConfigs builds). The preview, the Robot page, the path inspectors and
// generated code read the robot's limits from here, so a number the robot lowers is lowered
// in all of them.

import { coreAuthoring } from "../../planner/coreAuthoring";
import { quantizeDocument } from "../../units/documentPrecision";
import { SHARE_OF_FULL, type SpeedLevel } from "../paths/speedLevels";
import { angularLimitSources, angularLimitsIssue, configuredAngularLimits, type AngularLimits } from "./angularLimits";
import { runtimeDriveSpeedAt12V } from "./code/robotCodegen";
import { calculatedPathLimits, defaultPathLimits, type DefaultPathLimits, type LimitKey } from "./defaultLimits";
import { deriveConstraintDetails, projectWpilibRelease } from "./deriveConstraints";
import type { RobotConfig } from "./robotStore";

/** One Speed level's limits. An angular limit is present only where the level carries its own. */
export interface LevelLimits { maxV: number; maxA: number; maxC: number; maxOmega?: number; maxAlpha?: number }

/** why the robot runs a default limit below the value Robot Configuration shows for it. */
export type LoweredBy = "ceiling" | "measured" | "acceleration";

export interface RuntimeLimits {
  /** each `Speed` level's limits. A leg's own velocity, acceleration and centripetal limits
   *  are lowered to FULL's. HALF and CRAWL are a share of every FULL limit, the robot's turn
   *  limits included. */
  levels: Record<SpeedLevel, LevelLimits>;
  /** the robot-wide angular caps every route runs under; 0 for none. */
  angular: AngularLimits;
  /** what a leg's own angular limits are lowered to; Infinity where the drivetrain gives none. */
  angularCeilings: AngularLimits;
  /** the motor acceleration above FULL's acceleration limit; Infinity without a drive model. */
  motorHeadroom: number;
  /** whether the library's HALF and CRAWL hold the turn limits `levels` gives them. It shares
   *  a turn limit the config states or a measurement gives and leaves one the robot derives
   *  whole (drive_model::speed_limits), so code names these levels only where this holds. */
  sharesTurnLimits: boolean;
  /** for each default limit FULL holds below `defaultPathLimits`, the rule that lowered it: a
   *  measurement, the acceleration a calculated centripetal limit follows, or for a custom
   *  limit the drivetrain's ceiling. */
  lowered: Partial<Record<LimitKey, LoweredBy>>;
}

// the levels the drive model resolves, by their number in the core (drive_model::speed_limits).
const CORE_LEVELS = { FULL: 0, CAREFUL: 1 } as const;
type CoreLevel = keyof typeof CORE_LEVELS;
/** CAREFUL's share of the drive current (drive_model::ResolvedConfig); the core applies its share of grip. */
const CAREFUL_BUDGET = { current: 0.85, grip: 1 };
/** a default limit the robot holds this far under the value shown counts as lowered. The
 *  estimate the page shows and the 12 V speed code states differ by the precision code is
 *  written to. */
export const SHOWN_TOLERANCE = 0.005;
/** the shares a measured top speed and acceleration take at each level (drive_model::measured_limits). */
const MEASURED_SHARES: Record<CoreLevel, { model: [number, number]; scalar: [number, number] }> = {
  FULL: { model: [1, 1], scalar: [1, 1] }, CAREFUL: { model: [0.95, 0.85], scalar: [0.80, 0.50] },
};

const reading = (value: number | undefined): number | undefined =>
  typeof value === "number" && Number.isFinite(value) && value > 0 ? value : undefined;

/** the measured limits routes plan with: the top speed, and the smaller of the launch
 *  acceleration (the stated one, else the acceleration curve's slowest point) and the deceleration. */
function measuredReadings(config: RobotConfig) {
  const measured = config.tuning?.measured ?? {};
  const slowest = [...measured.acceleration ?? []].sort((a, b) => a.speed - b.speed)[0];
  const launch = reading(measured.maxAcceleration) ?? reading(slowest?.acceleration);
  const braking = reading(measured.maxDeceleration);
  return {
    velocity: reading(measured.maxVelocity),
    acceleration: launch !== undefined && braking !== undefined ? Math.min(launch, braking) : launch ?? braking,
    angularVelocity: reading(measured.maxAngularVelocity),
    angularAcceleration: reading(measured.maxAngularAcceleration),
  };
}

const wire = (value: number) => value === Infinity ? "inf" : value;
const usable = (value: number) => Number.isFinite(value) && value > 0 ? value : Infinity;
/** a stated angular cap under a ceiling: zero (unstated) stays zero (drive_model::within). */
const within = (limit: number, ceiling: number) => limit > ceiling ? ceiling : limit;
/** a stated cap, else the derived one (drive_model::effective_angular). */
const effective = (stated: number, derived: number) => stated > 0 ? stated : Number.isFinite(derived) && derived > 0 ? derived : 0;

function resolve(config: RobotConfig, settings: DefaultPathLimits): RuntimeLimits {
  const kind = config.drivetrainType;
  const mecanum = kind === "mecanum";
  const authored = defaultPathLimits(settings, config);
  const calculated = calculatedPathLimits(settings.autoPathLimits);
  // a mecanum config carries no motor model and states every limit
  const stated = (key: LimitKey) => mecanum || !calculated[key] ? authored[key] : undefined;
  const measured = measuredReadings(config);

  // the drive model the exported config gives robot code, at the 12 V speed it runs with
  const drive = mecanum ? config : { ...config, driveSpeedAt12V: String(runtimeDriveSpeedAt12V(config)) };
  const full = deriveConstraintDetails(drive);
  const careful = mecanum ? full : deriveConstraintDetails(drive, CAREFUL_BUDGET);
  const hardware = full.constraints;
  const gripMps2 = hardware.maxCentripetalMps2;

  // the constraints a binding hands the core: the drive model's, the measured top speed and
  // acceleration in their place, then the stated limits. A stated acceleration with no
  // stated centripetal limit is the centripetal limit too.
  const model = mecanum ? null : {
    maxV: measured.velocity ?? hardware.driveSpeedAt12VMps,
    maxA: measured.acceleration ?? hardware.maxAccelerationMps2,
    maxC: gripMps2,
  };
  const acceleration = stated("maxA");
  const caps = [
    stated("maxV") ?? model!.maxV,
    acceleration ?? model!.maxA,
    stated("maxC") ?? (acceleration !== undefined ? acceleration : model!.maxC),
  ];

  // the simple-physics ceilings a stated limit can rise to, and the turn they give through
  // the drive radius and the bumper plate's inertia; a measurement takes each one's place
  const physics = [hardware.ceilings.velocityMps, hardware.ceilings.accelerationMps2, hardware.ceilings.centripetalMps2];
  const linear = [measured.velocity ?? physics[0], measured.acceleration ?? physics[1]];
  const turnRate = (velocityMps: number) => full.driveRadiusM > 0 ? velocityMps / full.driveRadiusM : NaN;
  const ceilings = kind === "differential" ? [Infinity, Infinity] : [
    measured.angularVelocity ?? (Number.isFinite(linear[0]) ? usable(turnRate(linear[0])) : Infinity),
    measured.angularAcceleration ?? (Number.isFinite(linear[1]) ? usable(full.angularAccelerationAt(linear[1])) : Infinity),
  ];

  // the angular caps the config states: a custom one, and on swerve the acceleration a set
  // inertia gives. A swerve config's are robot-wide. A mecanum config writes the calculated
  // ones too, and its caps ride its constraints, where FULL carries them.
  const sources = angularLimitSources(config);
  const written = kind === "differential" || angularLimitsIssue(config) ? { maxAngularVelocityRadS: 0, maxAngularAccelerationRadS2: 0 }
    : configuredAngularLimits(config);
  const fromInertia = kind === "swerve" && !!config.momentOfInertiaKgM2;
  const positive = (value: number) => Number.isFinite(value) && value > 0 ? value : 0;
  const statedAngular = [
    mecanum || !sources.velocity ? positive(written.maxAngularVelocityRadS) : 0,
    mecanum || fromInertia || !sources.acceleration ? positive(written.maxAngularAccelerationRadS2) : 0,
  ];
  const ownAngular = statedAngular.map((cap, i) => mecanum ? within(cap, ceilings[i]) : 0);
  // a measured turn rate or angular acceleration is the robot's own ceiling under a stated one
  const measuredAngular = [measured.angularVelocity, measured.angularAcceleration];
  const robotWide = statedAngular.map((cap, i) => {
    const measurement = measuredAngular[i];
    const stated = mecanum ? 0 : cap;
    return within(measurement === undefined ? stated : stated > 0 ? Math.min(stated, measurement) : measurement, ceilings[i]);
  });

  const drivePhysics = (level: CoreLevel) => mecanum ? null : [hardware.driveSpeedAt12VMps,
    (level === "CAREFUL" ? careful : full).totalForce, gripMps2, full.massKg];
  const constraints = [...caps, 0, 0, 0, ...ownAngular];
  const unmeasured = (level: CoreLevel, physicsOf: number[] | null): number[] | null => {
    const answer = coreAuthoring<{ limits?: (number | null)[] }>({
      op: "speed", level: CORE_LEVELS[level], constraints, physics: physicsOf,
      ceilings: physics.map(wire), angular: robotWide,
    });
    return answer.limits ? answer.limits.map((value) => value ?? NaN) : null;
  };
  const levelOf = (level: CoreLevel): LevelLimits => {
    const physicsOf = drivePhysics(level);
    // the drive model refuses a level its current cannot move the robot at; a measurement
    // that takes the model's place plans without it
    const modelled = unmeasured(level, physicsOf);
    const measuredV = measured.velocity === undefined ? undefined : Math.min(caps[0], measured.velocity);
    const measuredA = measured.acceleration === undefined ? undefined : Math.min(caps[1], measured.acceleration);
    const out = modelled ?? (measuredV !== undefined || measuredA !== undefined ? unmeasured(level, null) : null)
      ?? [caps[0], 0, caps[2]];
    const [speedShare, accelerationShare] = MEASURED_SHARES[level][physicsOf ? "model" : "scalar"];
    if (measuredV !== undefined) out[0] = measuredV * speedShare;
    if (measuredA !== undefined) out[1] = measuredA * accelerationShare;
    return { maxV: out[0], maxA: out[1], maxC: out[2] };
  };
  const FULL = levelOf("FULL");

  // with no cap stated or measured the robot turns at FULL's velocity over the drive radius
  // and at the angular acceleration FULL's acceleration gives. The caps a mecanum config's
  // FULL carries bound every leg that takes the robot's limits, so they bound these.
  const derived = kind === "differential" ? [0, 0]
    : [turnRate(FULL.maxV), full.angularAccelerationAt(FULL.maxA)];
  const run = robotWide.map((cap, i) => {
    const cappedAt = effective(cap, derived[i]);
    return ownAngular[i] > 0 && cappedAt > 0 ? Math.min(ownAngular[i], cappedAt) : ownAngular[i] || cappedAt;
  });
  const angular = kind === "differential" ? { maxAngularVelocityRadS: 0, maxAngularAccelerationRadS2: 0 }
    : { maxAngularVelocityRadS: run[0], maxAngularAccelerationRadS2: run[1] };

  // HALF and CRAWL take their share of every FULL limit and of the turn limits the robot runs under
  const shared = (share: number): LevelLimits => ({ maxV: FULL.maxV * share, maxA: FULL.maxA * share, maxC: FULL.maxC * share,
    ...(angular.maxAngularVelocityRadS > 0 ? { maxOmega: angular.maxAngularVelocityRadS * share } : {}),
    ...(angular.maxAngularAccelerationRadS2 > 0 ? { maxAlpha: angular.maxAngularAccelerationRadS2 * share } : {}) });
  const levels = { FULL, CAREFUL: levelOf("CAREFUL"), HALF: shared(SHARE_OF_FULL.HALF!), CRAWL: shared(SHARE_OF_FULL.CRAWL!) };
  const sharesTurnLimits = kind === "differential" || run.every((cap, i) => cap === (ownAngular[i] > 0 ? ownAngular[i] : robotWide[i]));

  const lowered: RuntimeLimits["lowered"] = {};
  for (const [index, key] of (["maxV", "maxA", "maxC"] as const).entries()) {
    const now = levels.FULL[key];
    if (!(now < authored[key] * (1 - SHOWN_TOLERANCE))) continue;
    const measurement = index === 0 ? measured.velocity : index === 1 ? measured.acceleration : undefined;
    const rule = measurement !== undefined && now <= measurement * (1 + 1e-9) ? "measured"
      : key === "maxC" && stated("maxC") === undefined && acceleration !== undefined ? "acceleration"
      : !calculated[key] ? "ceiling" : undefined;
    if (rule) lowered[key] = rule;
  }
  return { levels, angular, angularCeilings: { maxAngularVelocityRadS: ceilings[0], maxAngularAccelerationRadS2: ceilings[1] },
    motorHeadroom: mecanum ? Infinity : hardware.motorAccelerationMps2 - levels.FULL.maxA, sharesTurnLimits, lowered };
}

// the robot store replaces its config object on every edit, so a result stays valid for
// that object, the default path limits and the connected project's WPILib release.
const resolved = new WeakMap<RobotConfig, { key: string; limits: RuntimeLimits }>();

export function runtimeLimits(config: RobotConfig, settings: DefaultPathLimits): RuntimeLimits {
  const key = JSON.stringify([settings.maxV, settings.maxA, settings.maxC, calculatedPathLimits(settings.autoPathLimits), projectWpilibRelease()]);
  const held = resolved.get(config);
  if (held?.key === key) return held.limits;
  const limits = resolve(config, settings);
  resolved.set(config, { key, limits });
  return limits;
}

/** the default path limits paths plan with: the robot's `Speed.FULL`. `defaultPathLimits`
 *  gives the values Robot Configuration shows and code generation writes. */
export function plannedPathLimits(settings: DefaultPathLimits, config: RobotConfig): Record<LimitKey, number> {
  const { maxV, maxA, maxC } = runtimeLimits(config, settings).levels.FULL;
  return quantizeDocument({ maxV, maxA, maxC });
}

/** the robot-wide angular limits paths plan with. `configuredAngularLimits` gives the
 *  values Robot Configuration shows and code generation writes. */
export function plannedAngularLimits(config: RobotConfig, settings: DefaultPathLimits): AngularLimits {
  if (config.drivetrainType !== "differential" && angularLimitsIssue(config)) return configuredAngularLimits(config);
  return quantizeDocument(runtimeLimits(config, settings).angular);
}
