import type { Lang } from "../../planner/types";
import type { WpilibYear } from "../../code/wpilibNames";
import type { ChainSnapshot } from "./code/chainEdit";

/** One axis of the follower's PID gains. */
export interface PidGains { p: number; i: number; d: number }

/** One point of the measured acceleration curve: m/s, m/s². */
export interface AccelerationPoint { speed: number; acceleration: number }

/** One point of the measured turning curve: m/s, rad/s, rad/s². */
export interface TurningPoint { speed: number; rate: number; acceleration: number }

/** Limits measured by calibration, in SI. An absent value is not stated in code. */
export interface MeasuredTuning {
  maxVelocity?: number;
  maxAcceleration?: number;
  maxDeceleration?: number;
  maxAngularVelocity?: number;
  maxAngularAcceleration?: number;
  acceleration?: AccelerationPoint[];
  turning?: TurningPoint[];
  lag?: number;
  steeringLag?: number;
}

export interface PlanningTuning {
  preplanAhead?: number;
  inBackground?: boolean;
  warmWhileDisabled?: boolean;
}

export type DriftSensitivity = "high" | "low";
export type ReplanModeName = "rejoin" | "new";

export interface ReplanningTuning {
  /** replanning is turned off, and the other settings are not stated. */
  off?: boolean;
  /** meters off the path, or a named sensitivity. */
  drift?: number | DriftSensitivity;
  rate?: number;
  blend?: number;
  openingFirst?: boolean;
  mode?: ReplanModeName;
}

export interface TerrainCap { id: string; mps: number }

export interface TerrainTuning {
  defaultCap?: number;
  caps?: TerrainCap[];
}

/**
 * The settings beyond the drivetrain and outline, in SI. Each one the team has
 * not set is absent and is left out of the generated code. These values keep
 * their written precision: a gain or a curve point is not a stored length.
 */
export interface RobotTuning {
  pid?: { translation: PidGains; rotation: PidGains };
  toleranceM?: number;
  toleranceRad?: number;
  lagS?: number;
  measured?: MeasuredTuning;
  planning?: PlanningTuning;
  replanning?: ReplanningTuning;
  terrain?: TerrainTuning;
  /** a bundled pack id from `assets/fields/manifest.tsv`. */
  gamePack?: string;
}

/** The library's follower gains and arrival tolerances, stated for the axis left blank when the other is set. */
export const DEFAULT_PID: NonNullable<RobotTuning["pid"]> = {
  translation: { p: 8, i: 0, d: 0 },
  rotation: { p: 6, i: 0, d: 0 },
};
export const DEFAULT_TOLERANCE_M = 0.05;
export const DEFAULT_TOLERANCE_RAD = Math.PI / 60;

/**
 * A line of a config chain that Tempo does not read, kept as written. `group`
 * is the call it sits inside, such as `withLimits`, or null on the chain
 * itself. `name` is its method in Java spelling, empty for a comment. `after`
 * is the chain call it follows. `trailing` is a comment on the same line as
 * that call.
 */
export interface KeptCall {
  group: string | null;
  name: string;
  text: string;
  after: string | null;
  trailing?: boolean;
  /** where read-back found it in the statement: its place among the chain's calls and comments, then among its group's. */
  at?: number[];
}

/** The kept lines of one language's config and the imports they use. */
export interface KeptSource {
  calls: KeptCall[];
  imports: string[];
  /** the WPILib years the file's names were spelled for when read, when any differ between years. */
  years?: WpilibYear[];
  /** the file's imports that bind a Python name to `wpimath.units`. */
  unitImports?: string[];
}

export type KeptCode = Partial<Record<Lang, KeptSource>>;

/** How a number was written in a unit: the text around it and the factor to SI. */
export interface WrittenUnit { prefix: string; suffix: string; factor: number; outerSign: boolean }

/**
 * One number as the team wrote it, with the value Tempo read from it. A `held`
 * one is a variable the team's code owns, and its text is written back whatever
 * the editor holds. In Python and C++, `reference` is the expression of the
 * constant the text names, which the setting was bound to when read.
 */
export interface WrittenValue { text: string; value: number; unit?: WrittenUnit; held?: boolean; reference?: string }

/**
 * The config statement as the team's file holds it, which a save edits in
 * place. `base` is what the settings read from it generate, so a change is
 * what differs from it now. `values` are the numbers whose spelling a change
 * has to keep, and `kept` the lines Tempo could not read at that point.
 */
export interface WrittenSource {
  statement: string;
  base: ChainSnapshot;
  values: Record<string, WrittenValue>;
  kept: KeptCall[];
  imports: string[];
  /** the WPILib years the file's names were spelled for when read, when any differ between years. */
  years?: WpilibYear[];
  /** the file's imports that bind a Python name to `wpimath.units`. */
  unitImports?: string[];
}

export type WrittenCode = Partial<Record<Lang, WrittenSource>>;

/** The kept lines of a language, on the chain or in `group`. */
export function keptCalls(kept: KeptCode | undefined, lang: Lang, group: string | null): KeptCall[] {
  return (kept?.[lang]?.calls ?? []).filter((call) => call.group === group);
}

/** Methods a chain may call more than once, each adding an entry. */
export const REPEATED_MEMBERS: ReadonlySet<string> = new Set(["accelerationAt", "turningAt", "cap", "roundCorner", "chamferCorner", "squareCorner"]);

/** The chain calls the team's own code states in place of the GUI's, on this language. */
export function heldCalls(kept: KeptCode | undefined, lang: Lang): Set<string> {
  return new Set(keptCalls(kept, lang, null).map((call) => call.name).filter(Boolean));
}

const LIMIT_SLOTS: Readonly<Record<string, string>> = {
  maxVelocity: "maxV", maxAcceleration: "maxA", maxCentripetal: "maxC",
  maxAngularVelocity: "maxAngularVelocityRadS", maxAngularAcceleration: "maxAngularAccelerationRadS2",
};
const POSITION_SLOTS = ["FL", "FR", "BL", "BR"].flatMap((id) => [`module.${id}.x`, `module.${id}.y`]);
const SIDE_SLOTS = ["bumperFront", "bumperBack", "bumperLeft", "bumperRight"];
const PID_SLOTS = (["translation", "rotation"] as const).flatMap((axis) => (["p", "i", "d"] as const).map((gain) => `pid.${axis}.${gain}`));

/** The settings the libraries take as a variable or supplier. */
const TUNABLE_SLOTS: ReadonlySet<string> = new Set(["cof", "driveSpeedAt12V", "slip", "supplyCurrentLimit", ...Object.values(LIMIT_SLOTS), "replanning.drift", "replanning.rate",
  "replanning.blend", "terrain.defaultCap", ...PID_SLOTS, "toleranceM", "toleranceRad", "lagS", "obstacleMarginM"]);

/** Whether a generated number is a setting the libraries take as a variable or supplier. */
export const isTunableSlot = (key: string) => TUNABLE_SLOTS.has(key) || key.startsWith("terrain.cap.");

/** The Robot screen settings a kept builder member owns, by group and member. */
const MEMBER_SETTINGS: Readonly<Record<string, Readonly<Record<string, readonly string[]>>>> = {
  withModule: { cof: ["cof"], topSpeed: ["driveSpeedAt12V"], statorCurrentLimit: ["slip"], supplyCurrentLimit: ["supplyCurrentLimit"], ratio: ["gearing"],
    wheelRadius: ["wheelRadius"], motor: ["motor"], motorCount: ["motor"], tread: ["tread", "cof"] },
  withLimits: Object.fromEntries(Object.entries(LIMIT_SLOTS).map(([name, key]) => [name, [key]])),
  withReplanning: { drift: ["replanning.drift"], rate: ["replanning.rate"], blend: ["replanning.blend"], openingFirst: ["replanning.openingFirst"], mode: ["replanning.mode"] },
  withTerrain: { defaultCap: ["terrain.defaultCap"] },
  withMeasured: { maxVelocity: ["measured.maxVelocity"], maxAcceleration: ["measured.maxAcceleration"], maxDeceleration: ["measured.maxDeceleration"],
    maxAngularVelocity: ["measured.maxAngularVelocity"], maxAngularAcceleration: ["measured.maxAngularAcceleration"], accelerationAt: ["measured.acceleration"],
    turningAt: ["measured.turning"], lag: ["measured.lag"], steeringLag: ["measured.steeringLag"] },
  withPlanning: { preplanAhead: ["planning.preplanAhead"], inBackground: ["planning.inBackground"], warmWhileDisabled: ["planning.warmWhileDisabled"] },
  withBumpers: { thickness: SIDE_SLOTS, frontThickness: ["bumperFront"], backThickness: ["bumperBack"], leftThickness: ["bumperLeft"], rightThickness: ["bumperRight"],
    roundCorners: ["bumper.shape"], chamferCorners: ["bumper.shape"], roundCorner: ["bumper.shape"], chamferCorner: ["bumper.shape"], squareCorner: ["bumper.shape"] },
  withMecanum: { strafeEfficiency: ["strafeEfficiency"], margin: ["mecanumMargin"], wheelOffsets: POSITION_SLOTS },
  withTank: { cof: ["cof"], topSpeed: ["driveSpeedAt12V"], trackWidth: ["trackWidth"], left: ["tank.left"], right: ["tank.right"] },
};

const groupSettings = (group: string) => Object.values(MEMBER_SETTINGS[group] ?? {}).flat();

/** The Robot screen settings a kept chain call owns. */
const CALL_SETTINGS: Readonly<Record<string, readonly string[]>> = {
  withPID: PID_SLOTS, withTunablePID: PID_SLOTS, withTolerance: ["toleranceM", "toleranceRad"], withLag: ["lagS"], withObstacleMargin: ["obstacleMarginM"],
  withMass: ["mass"], withFrame: ["frameWidth", "frameLength"], withModuleOffsets: [...POSITION_SLOTS, "drivetrainType"], withGamePack: ["gamePack"],
  withFootprint: ["frameWidth", "frameLength", ...groupSettings("withBumpers")],
  withModule: [...groupSettings("withModule"), "preset", "drivetrainType"],
  withTank: [...groupSettings("withTank"), "slip", "drivetrainType"],
  withMecanum: [...groupSettings("withMecanum"), "drivetrainType"],
};

/** The id a kept `.cap("id", ...)` line sets, or null. */
function keptCapId(text: string): string | null {
  const id = /^\.cap\(\s*("(?:[^"\\]|\\.)*")/.exec(text)?.[1];
  if (!id) return null;
  try { return JSON.parse(id) as string; } catch { return null; }
}

/** The terrain ids whose cap the team's code sets. */
export function heldTerrainCaps(kept: KeptCode | undefined, lang: Lang): string[] {
  return keptCalls(kept, lang, "withTerrain").filter((call) => call.name === "cap").flatMap((call) => keptCapId(call.text) ?? []);
}

/**
 * The settings the team's code owns on this language, by the key the generator
 * writes each number under: a kept call or builder member, or a variable read
 * in place of a number. The Robot screen shows these as set in code, and shows
 * no value it wouldn't write.
 */
export function heldSettings(kept: KeptCode | undefined, written: WrittenCode | undefined, lang: Lang): Set<string> {
  const held = new Set<string>();
  for (const call of kept?.[lang]?.calls ?? []) {
    if (!call.name) continue;
    if (call.group === null) {
      for (const key of CALL_SETTINGS[call.name] ?? groupSettings(call.name)) held.add(key);
    } else if (call.group === "withTerrain" && call.name === "cap") {
      const id = keptCapId(call.text);
      if (id !== null) held.add(`terrain.cap.${id}`);
    } else for (const key of MEMBER_SETTINGS[call.group]?.[call.name] ?? []) held.add(key);
  }
  for (const [key, value] of Object.entries(written?.[lang]?.values ?? {})) if (value.held) held.add(key);
  return held;
}

/** The tuning with empty groups removed, or undefined when nothing is set. */
export function compactTuning(tuning: RobotTuning | undefined): RobotTuning | undefined {
  if (!tuning) return undefined;
  const set = (value: unknown) => value !== undefined && !(Array.isArray(value) && !value.length);
  const group = <T extends object>(value: T | undefined): T | undefined => {
    if (!value) return undefined;
    const entries = Object.entries(value).filter(([, entry]) => set(entry));
    return entries.length ? Object.fromEntries(entries) as T : undefined;
  };
  const compact: RobotTuning = { ...tuning, measured: group(tuning.measured), planning: group(tuning.planning),
    replanning: group(tuning.replanning), terrain: group(tuning.terrain) };
  const entries = Object.entries(compact).filter(([, entry]) => entry !== undefined);
  return entries.length ? Object.fromEntries(entries) as RobotTuning : undefined;
}
