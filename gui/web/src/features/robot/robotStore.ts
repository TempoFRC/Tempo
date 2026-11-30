import { quantizeDocument } from "../../units/documentPrecision";
import { createQuantizedStore } from "../../units/quantizedStore";
import { save, loadPersisted } from "../../workspace/persist";
import { normalizeWheelTread, type WheelTreadId } from "./wheelTreads";
import { normalizeSwervePreset, SWERVE_PRESETS } from "./swervePresets";
import { angularLimitSources } from "./angularLimits";
import { normalizeRobotConstantBindings, type RobotConstantReference } from "./constantBindings";
import { parseLengthInput } from "../../units/measurements";
import { quantize } from "../../units/precision";
import type { KeptCode, RobotTuning, WrittenCode } from "./tuning";

// types

export type CornerStyle = "square" | "chamfer" | "round";

export interface ModuleCfg {
  id: string;       // e.g. "FL", "FR", "BL", "BR"
  x: string;        // unit-bearing string, e.g. "11 in"
  y: string;        // unit-bearing string, e.g. "11 in"
  motor: string;    // display name, e.g. "Kraken X60 (FOC)"
  gearing: string;  // e.g. "6.12"
  wheel: string;    // unit-bearing string, e.g. "2 in"
}

export interface BumperCfg {
  front: string;    // unit-bearing string, e.g. "3.25 in"
  back: string;
  left: string;
  right: string;
  style: CornerStyle;
  radius: string;   // round radius, e.g. "1 in"
  chamfer: string;  // chamfer length, e.g. "1 in"
  perCorner: boolean;
  corners: {
    fl: CornerStyle;
    fr: CornerStyle;
    bl: CornerStyle;
    br: CornerStyle;
  };
}

export type DrivetrainType = "swerve" | "mecanum" | "differential";

/** swerve and mecanum hold any heading while translating; a differential drive faces its travel. */
export function isHolonomic(type: DrivetrainType): boolean {
  return type !== "differential";
}

/** lateral speed share a mecanum drive reaches relative to forward speed, used when none is configured. */
export const DEFAULT_STRAFE_EFFICIENCY = 0.8;

/** one gearbox (side) of a differential/tank drive. FRC R502 caps a robot at 4 propulsion
 *  motors total, so each side is 1 or 2 motors. */
export interface SideCfg {
  motor: string;    // display name, e.g. "Kraken X60 (FOC)"
  count: number;    // motors on this side (1 or 2)
  gearing: string;  // reduction, e.g. "8.45"
  wheel: string;    // unit-bearing wheel radius, e.g. "3 in"
}

export interface DifferentialCfg {
  left: SideCfg;
  right: SideCfg;
}

export interface SwervePresetSelection {
  label: string;
  ratio: string | null;
}

export interface RobotExtensionCfg {
  frontM: number;
  backM: number;
  leftM: number;
  rightM: number;
}

export interface NamedRobotExtension {
  id: string;
  name: string;
  extension: RobotExtensionCfg;
}

export type CommandEffectKind = "none" | "set" | "clear" | "transient";
/** what footprint a set/transient effect applies: a named Robot Config extension, or an inline one. */
export type CommandEffectTarget = { ref: string } | { inline: RobotExtensionCfg };
export interface CommandEffect {
  kind: CommandEffectKind;
  /** present for kind "set" | "transient"; absent for "none" | "clear". */
  target?: CommandEffectTarget;
}

export type DriveOwnership = "none" | "drivetrain" | "unknown";
export type FreshCommandPtrFactoryIdentifier = string & {
  readonly __freshCommandPtrFactoryIdentifier: unique symbol;
};
export interface NamedCommandCodeRefs {
  /** Java expression slot containing a Command value identifier (never a call/expression). */
  java: string;
  /** Python expression slot containing a Command value identifier (never a call/expression). */
  python: string;
  /** zero-argument factory identifier invoked once per occurrence to return a fresh CommandPtr. */
  cpp: string;
}

/** A stable-ID ordinary command with language-specific code bindings and conservative ownership. */
export interface NamedCommand {
  id: string;
  /** stable display label. Missing labels are migrated from stored command names. */
  label?: string;
  effect: CommandEffect;
  /** optional only at the legacy storage boundary; trusted lookups always normalize this field. */
  codeRefs?: NamedCommandCodeRefs;
  /** optional only at the legacy storage boundary; missing ownership is treated as unknown. */
  driveOwnership?: DriveOwnership;
  /**
   * seconds the auto preview gives a Run step of this command: a new step
   * takes it, and a step with no estimate of its own uses it. Editor-only;
   * generated code neither writes nor reads it.
   */
  previewEstimateS?: number;
  /** @deprecated Stored command key. Use label plus the stable command id. */
  name?: string;
}

export interface NormalizedNamedCommand extends NamedCommand {
  label: string;
  codeRefs: NamedCommandCodeRefs;
  driveOwnership: DriveOwnership;
}

export interface RobotConfig {
  /** Java numeric source references paired with their resolved SI values. */
  constantBindings?: Record<string, RobotConstantReference>;
  /** drivetrain kind. Swerve and mecanum = holonomic followers; differential = tank followers (RAMSETE). */
  drivetrainType: DrivetrainType;
  /** mecanum lateral speed as a share of forward speed, in (0, 1]; used only by mecanum drives. */
  strafeEfficiency?: string;
  mecanumMargin?: string;
  /**
   * true when the module table's positions are the mecanum wheel offsets. Otherwise the
   * turning lever arm comes from the bumper footprint, as the core derives it for a
   * configuration without wheel offsets.
   */
  mecanumWheelOffsets?: boolean;
  /** differential track width (left<->right wheel distance), unit-bearing; feeds FollowMode.differential. */
  trackWidth: string;
  /** independent left/right gearboxes (differential only). */
  differential: DifferentialCfg;
  drivetrain: {
    length: string; // unit-bearing string, e.g. "26 in"
    width: string;
  };
  /** selected COTS module identity, retained when hardware fields override its defaults. */
  swervePreset?: SwervePresetSelection | null;
  /** selected tread identity; COF overrides remain independent of this selection. */
  wheelTread?: WheelTreadId | null;
  /** reusable directional footprint extensions for intakes, mechanisms, etc. */
  extensions?: NamedRobotExtension[];
  /** named commands with optional footprint effects, used to infer per-segment extensions. */
  commands?: NamedCommand[];
  /** swerve modules, or the four mecanum wheels: position and drive hardware, ids FL, FR, BL, BR. */
  modules: ModuleCfg[];
  bumper: BumperCfg;
  mass: string;     // e.g. "54 kg"
  /** legacy velocity cap, read only when migrating saved default path limits. */
  maxV: string;
  /** measured steady-state speed at 12 V; absent values use the motor free-speed estimate. */
  driveSpeedAt12V?: string;
  /** Custom chassis angular velocity ceiling in rad/s; zero is unlimited when its source is custom. */
  maxAngularVelocityRadS?: number;
  /** Preferred free space beyond the physical body, in meters. Zero disables it. */
  obstacleMarginM?: number;
  /** Robot code that answers whether the robot is on red, the alliance argument of the configure call shown to copy. Absent reads the Driver Station. */
  isRedAlliance?: string;
  /** The import lines `isRedAlliance`'s code needs, kept from the file it was read from. */
  isRedAllianceImports?: string[];
  /** A workspace file held `isRedAlliance` code it can't carry: the call to copy leaves it out until the project is read or the code is entered again. */
  isRedAllianceWithheld?: boolean;
  /** The argument the project's configure call last passed, empty for none. The field follows the call only when this changes. */
  isRedAllianceRead?: string;
  /** Custom chassis angular acceleration ceiling in rad/s²; zero is unlimited when its source is custom. */
  maxAngularAccelerationRadS2?: number;
  /** Omitted sources infer calculated limits from zero and custom limits from positive overrides. */
  autoAngularLimits?: { velocity: boolean; acceleration: boolean };
  /** Chassis yaw inertia in kg m²; zero or absent estimates a uniform rectangular frame. */
  momentOfInertiaKgM2?: number;
  /** True uses the selected tread's preset COF; false preserves a custom value. */
  autoCof?: boolean;
  cof: string;      // e.g. "1.1"
  slip: string;     // e.g. "60"
  /** supply current limit per swerve drive motor in amps; absent or blank states none. */
  supplyCurrentLimit?: string;
  /** the places the wheel radius is stored to; absent on a record from when it was stored to the millimeter. */
  wheelPlaces?: number;
  /** PID, tolerance, lag, measured limits, planning, replanning, terrain and game pack. Unset settings are absent. */
  tuning?: RobotTuning;
  /** lines of the team's config chain Tempo does not read, kept as written, per language. */
  keptCode?: KeptCode;
  /** how the team spelled the calls and numbers Tempo reads, per language, so a save keeps their units. */
  writtenCode?: WrittenCode;
  /** A workspace file held kept lines it can't carry: the config isn't written until the project's file is read back or the lines are discarded. */
  keptCodeWithheld?: boolean;
}

/** runtime form produced by defaults/hydration after all transitional fields are normalized. */
export interface NormalizedRobotConfig extends RobotConfig {
  commands?: NormalizedNamedCommand[];
}

// motor key -> display name map

const MOTOR_DISPLAY: Record<string, string> = {
  KrakenX60Foc: "Kraken X60 (FOC)",
  KrakenX60:    "Kraken X60",
  Falcon500Foc: "Falcon 500 (FOC)",
  Falcon500:    "Falcon 500",
  NEO:          "NEO",
  NEOVortex:    "NEO Vortex",
};

// default robot (26"×26" frame; 4 modules at ±11"; Kraken X60 FOC / 6.12 / 2")

// A common 4-motor (2-per-side) Kraken tank, 8.45:1, 3" wheels.
const DEFAULT_SIDE: SideCfg = { motor: "Kraken X60 (FOC)", count: 2, gearing: "8.45", wheel: "3 in" };

export const DEFAULT_EXTENSIONS: NamedRobotExtension[] = [];
export const DEFAULT_COMMANDS: NormalizedNamedCommand[] = [];

export const MAX_CODE_IDENTIFIER_LENGTH = 128;
export const CODE_IDENTIFIER_PATTERN = /^[A-Za-z_][A-Za-z0-9_]*$/;

/** Decimal places a stored wheel radius keeps. */
const WHEEL_PLACES = 4;

export const DEFAULT_ROBOT: NormalizedRobotConfig = quantizeDocument({
  wheelPlaces: WHEEL_PLACES,
  drivetrainType: "swerve",
  strafeEfficiency: String(DEFAULT_STRAFE_EFFICIENCY),
  mecanumMargin: "0",
  mecanumWheelOffsets: false,
  trackWidth: "24 in",
  differential: { left: { ...DEFAULT_SIDE }, right: { ...DEFAULT_SIDE } },
  drivetrain: {
    length: "26 in",
    width: "26 in",
  },
  swervePreset: { label: "SDS MK4i", ratio: "L3" },
  wheelTread: "colson",
  modules: [
    { id: "FL", x: "11 in",  y: "11 in",  motor: "Kraken X60 (FOC)", gearing: "6.12", wheel: "2 in" },
    { id: "FR", x: "11 in",  y: "-11 in", motor: "Kraken X60 (FOC)", gearing: "6.12", wheel: "2 in" },
    { id: "BL", x: "-11 in", y: "11 in",  motor: "Kraken X60 (FOC)", gearing: "6.12", wheel: "2 in" },
    { id: "BR", x: "-11 in", y: "-11 in", motor: "Kraken X60 (FOC)", gearing: "6.12", wheel: "2 in" },
  ],
  extensions: [],
  commands: [],
  bumper: {
    front:     "3.25 in",
    back:      "3.25 in",
    left:      "3.25 in",
    right:     "3.25 in",
    style:     "square",
    radius:    "1 in",
    chamfer:   "1 in",
    perCorner: false,
    corners:   { fl: "square", fr: "square", bl: "square", br: "square" },
  },
  mass: "54 kg",
  maxV: "4.5 m/s",
  maxAngularVelocityRadS: 0,
  obstacleMarginM: 0.10,
  maxAngularAccelerationRadS2: 0,
  cof:  "0.899",
  slip: "60",
});

// migration: numeric dimensions and motor keys -> unit strings and module configurations

export function migrateRobot(old: Record<string, unknown>): NormalizedRobotConfig {
  // a record from before the alliance check was renamed holds it as `shouldFlip`.
  const { shouldFlip, ...rest } = old;
  const record = typeof shouldFlip === "string" && shouldFlip.trim() && rest.isRedAlliance === undefined ? { ...rest, isRedAlliance: shouldFlip } : rest;
  return quantizeDocument(withStockWheel(migrateRobotFields(record)));
}

/**
 * A record without `wheelPlaces` rounded its wheel radius to the millimeter,
 * so a preset's stock 0.0508 m wheel is held as 0.051 m. That exact value is
 * the stock wheel; any other radius, and any radius in a stamped record, is
 * the team's.
 */
function withStockWheel(config: NormalizedRobotConfig): NormalizedRobotConfig {
  if (config.wheelPlaces === WHEEL_PLACES) return config;
  const stamped = { ...config, wheelPlaces: WHEEL_PLACES };
  const preset = config.drivetrainType === "swerve" ? SWERVE_PRESETS.find((entry) => entry.label === config.swervePreset?.label) : undefined;
  if (!preset) return stamped;
  const stock = preset.wheelDiameterIn * 0.0254 / 2;
  const isStock = (wheel: string) => {
    const radius = parseLengthInput(wheel, "m");
    return radius !== stock && radius === quantize(stock, 3);
  };
  return { ...stamped, modules: config.modules.map((module) => isStock(module.wheel) ? { ...module, wheel: `${preset.wheelDiameterIn / 2} in` } : module) };
}

function migrateRobotFields(old: Record<string, unknown>): NormalizedRobotConfig {
  // module-based records may still need drivetrain and command fields backfilled.
  if (Array.isArray((old as any).modules)) {
    // stored `codeBindings` and drivetrain method names (`driveSetup`) configure no export and are dropped.
    const { codeBindings: _codeBindings, driveSetup: _driveSetup, ...cfg } = old as unknown as RobotConfig & { codeBindings?: unknown; driveSetup?: unknown };
    return {
      ...cfg,
      drivetrainType: drivetrainTypeOf(cfg.drivetrainType),
      strafeEfficiency: typeof cfg.strafeEfficiency === "string" ? cfg.strafeEfficiency : DEFAULT_ROBOT.strafeEfficiency,
      mecanumMargin: typeof cfg.mecanumMargin === "string" ? cfg.mecanumMargin : "0",
      mecanumWheelOffsets: cfg.mecanumWheelOffsets === true,
      trackWidth: cfg.trackWidth ?? DEFAULT_ROBOT.trackWidth,
      differential: cfg.differential ?? structuredClone(DEFAULT_ROBOT.differential),
      swervePreset: normalizeSwervePreset(cfg.swervePreset),
      wheelTread: normalizeWheelTread(cfg.wheelTread),
      maxAngularVelocityRadS: cfg.maxAngularVelocityRadS === undefined ? 0 : cfg.maxAngularVelocityRadS,
      maxAngularAccelerationRadS2: cfg.maxAngularAccelerationRadS2 === undefined ? 0 : cfg.maxAngularAccelerationRadS2,
      autoAngularLimits: angularLimitSources(cfg),
      extensions: Array.isArray(cfg.extensions) ? cfg.extensions : [],
      commands: migrateCommands(cfg.commands),
      constantBindings: normalizeRobotConstantBindings(old.constantBindings, cfg),
    };
  }

  // numeric dimensions are stored in meters.
  const frameLenM  = (old.frameLenM  as number) ?? 0.6;
  const frameWidM  = (old.frameWidM  as number) ?? 0.6;
  const halfLen    = frameLenM / 2;
  const halfWid    = frameWidM / 2;

  const motorKey   = (old.motorKey as string) ?? "KrakenX60Foc";
  const motorName  = MOTOR_DISPLAY[motorKey] ?? motorKey;
  const gearRatio  = (old.gearRatio as number) ?? 6.75;
  const wheelRadM  = (old.wheelRadiusM as number) ?? 0.0508;
  const massKg     = (old.massKg as number) ?? 60;
  const wheelCof   = (old.wheelCof as number) ?? 1.1;
  const cornerStyle: CornerStyle = ((old.cornerStyle as string) as CornerStyle) ?? "square";

  const bumperFrontM = (old.bumperFrontM as number) ?? 0.08;
  const bumperBackM  = (old.bumperBackM  as number) ?? 0.08;
  const bumperLeftM  = (old.bumperLeftM  as number) ?? 0.08;
  const bumperRightM = (old.bumperRightM as number) ?? 0.08;

  const modules: ModuleCfg[] = [
    { id: "FL", x: `${halfLen} m`,  y: `${halfWid} m`,  motor: motorName, gearing: String(gearRatio), wheel: `${wheelRadM} m` },
    { id: "FR", x: `${halfLen} m`,  y: `-${halfWid} m`, motor: motorName, gearing: String(gearRatio), wheel: `${wheelRadM} m` },
    { id: "BL", x: `-${halfLen} m`, y: `${halfWid} m`,  motor: motorName, gearing: String(gearRatio), wheel: `${wheelRadM} m` },
    { id: "BR", x: `-${halfLen} m`, y: `-${halfWid} m`, motor: motorName, gearing: String(gearRatio), wheel: `${wheelRadM} m` },
  ];

  return {
    drivetrainType: "swerve",
    strafeEfficiency: DEFAULT_ROBOT.strafeEfficiency,
    mecanumMargin: DEFAULT_ROBOT.mecanumMargin,
    mecanumWheelOffsets: false,
    trackWidth: DEFAULT_ROBOT.trackWidth,
    differential: structuredClone(DEFAULT_ROBOT.differential),
    drivetrain: {
      length: `${frameLenM} m`,
      width:  `${frameWidM} m`,
    },
    modules,
    swervePreset: legacyPreset(old.modulePreset),
    wheelTread: null,
    extensions: [],
    commands: [],
    bumper: {
      front:     `${bumperFrontM} m`,
      back:      `${bumperBackM} m`,
      left:      `${bumperLeftM} m`,
      right:     `${bumperRightM} m`,
      style:     cornerStyle,
      radius:    DEFAULT_ROBOT.bumper.radius,
      chamfer:   DEFAULT_ROBOT.bumper.chamfer,
      perCorner: false,
      corners:   { fl: cornerStyle, fr: cornerStyle, bl: cornerStyle, br: cornerStyle },
    },
    mass: `${massKg} kg`,
    maxV: "4.5 m/s",
    maxAngularVelocityRadS: 0,
    maxAngularAccelerationRadS2: 0,
    autoAngularLimits: { velocity: true, acceleration: true },
    cof:  String(wheelCof),
    slip: "80",
  };
}

function drivetrainTypeOf(value: unknown): DrivetrainType {
  return value === "mecanum" || value === "differential" ? value : "swerve";
}

function migrateCommands(value: unknown): NormalizedNamedCommand[] {
  if (!Array.isArray(value)) return [];
  return value.filter(isRecord).map((raw, index) => {
    const id = boundedText(raw.id, `command-${index}`);
    const legacyName = boundedText(raw.name, "");
    const label = boundedText(raw.label, legacyName);
    const refs = isRecord(raw.codeRefs) ? raw.codeRefs : null;
    const java = safeIdentifier(refs?.java ?? legacyName);
    const python = safeIdentifier(refs?.python ?? legacyName);
    // legacy command names cannot prove a fresh CommandPtr factory contract.
    const cpp = safeIdentifier(refs?.cpp ?? "") as FreshCommandPtrFactoryIdentifier;
    const ownership = raw.driveOwnership === "none" || raw.driveOwnership === "drivetrain"
      || raw.driveOwnership === "unknown" ? raw.driveOwnership : "unknown";
    return {
      id,
      label,
      effect: isRecord(raw.effect) ? raw.effect as unknown as CommandEffect : { kind: "none" },
      codeRefs: { java, python, cpp },
      ...(typeof raw.name === "string" ? { name: raw.name } : {}),
      driveOwnership: ownership,
    };
  });
}

export function isCodeIdentifier(value: unknown): value is string {
  return typeof value === "string" && value.length <= MAX_CODE_IDENTIFIER_LENGTH
    && CODE_IDENTIFIER_PATTERN.test(value);
}

export type CodeReferenceKind = "command" | "sensor";

const CODE_CALL_PATTERN = /^([A-Za-z_][A-Za-z0-9_]*)\(\)$/;

/** a command or sensor's code name as generated code uses it: a plain identifier, or the
 *  zero-argument call `name()` of a marked method, for a Java or Python command and a Java
 *  sensor. A Python sensor function is itself the predicate; a C++ command is already a
 *  factory the generated code calls, and a C++ sensor a variable. */
export function isCodeReference(value: unknown, language: "java" | "python" | "cpp", kind: CodeReferenceKind = "command"): value is string {
  if (isCodeIdentifier(value)) return true;
  if (typeof value !== "string" || value.length > MAX_CODE_IDENTIFIER_LENGTH + 2) return false;
  if (!CODE_CALL_PATTERN.test(value)) return false;
  return kind === "command" ? language !== "cpp" : language === "java";
}

/** the identifier inside a code reference: `intake` for both `intake` and `intake()`. */
export function codeReferenceName(value: string): string {
  return CODE_CALL_PATTERN.exec(value)?.[1] ?? value;
}

/** whether a code reference names a method generated code calls. */
export function isCodeCall(value: string): boolean {
  return CODE_CALL_PATTERN.test(value);
}

function safeIdentifier(value: unknown): string {
  return isCodeIdentifier(value) ? value : "";
}

function boundedText(value: unknown, fallback: string): string {
  return typeof value === "string" && value.length <= MAX_CODE_IDENTIFIER_LENGTH ? value : fallback;
}

function isRecord(value: unknown): value is Record<string, unknown> {
  return typeof value === "object" && value !== null && !Array.isArray(value);
}

function legacyPreset(value: unknown): SwervePresetSelection | null {
  if (value === "MK4i-L1") return { label: "SDS MK4i", ratio: "L1" };
  if (value === "MK4i-L2") return { label: "SDS MK4i", ratio: "L2" };
  if (value === "MK4i-L3") return { label: "SDS MK4i", ratio: "L3" };
  return null;
}

// store

export const ROBOT_KEY  = "tempo.robot.v3";
export const ROBOT_FILE = "tempo-robot-v3.json";
/** the record before mecanum drives, strafe efficiency and wheel offsets, read once when no v3 record exists. */
export const LEGACY_ROBOT_KEY = "tempo.robot.v2";
export const LEGACY_ROBOT_FILE = "tempo-robot-v2.json";

interface RobotState {
  config:   RobotConfig;
  hydrated: boolean;
  hadStoredConfig: boolean;
  setRobot: (patch: Partial<RobotConfig> | ((c: RobotConfig) => RobotConfig)) => void;
  hydrate:  () => Promise<void>;
}

export const useRobotStore = createQuantizedStore<RobotState>(["config"], (set, get) => ({
  config:   structuredClone(DEFAULT_ROBOT),
  hydrated: false,
  hadStoredConfig: false,

  setRobot: (p) => {
    set((st) => {
      const config = typeof p === "function" ? p(st.config) : { ...st.config, ...p };
      const changed = typeof p === "function"
        ? { velocity: config.maxAngularVelocityRadS !== st.config.maxAngularVelocityRadS,
          acceleration: config.maxAngularAccelerationRadS2 !== st.config.maxAngularAccelerationRadS2 }
        : { velocity: "maxAngularVelocityRadS" in p, acceleration: "maxAngularAccelerationRadS2" in p };
      const sourceChanged = typeof p === "function" ? config.autoAngularLimits !== st.config.autoAngularLimits : "autoAngularLimits" in p;
      if (!sourceChanged && (changed.velocity || changed.acceleration)) {
        const source = angularLimitSources(st.config);
        config.autoAngularLimits = { velocity: changed.velocity ? false : source.velocity,
          acceleration: changed.acceleration ? false : source.acceleration };
      }
      const cofChanged = typeof p === "function" ? config.cof !== st.config.cof : "cof" in p;
      const cofSourceChanged = typeof p === "function" ? config.autoCof !== st.config.autoCof : "autoCof" in p;
      if (cofChanged && !cofSourceChanged && (typeof p !== "function" || config.autoCof === undefined)) config.autoCof = false;
      config.constantBindings = normalizeRobotConstantBindings(config.constantBindings, config);
      return { config };
    });
    save(ROBOT_KEY, ROBOT_FILE, get().config);
  },

  hydrate: async () => {
    const current = await loadPersisted<Record<string, unknown>>(ROBOT_KEY, ROBOT_FILE);
    // the v2 record stays in place, so an editor that predates v3 still opens its own copy.
    const stored = current ?? await loadPersisted<Record<string, unknown>>(LEGACY_ROBOT_KEY, LEGACY_ROBOT_FILE);
    const config = stored ? migrateRobot(stored) : structuredClone(DEFAULT_ROBOT);
    set({ config, hydrated: true, hadStoredConfig: stored !== null });
    if (stored && (current === null || JSON.stringify(stored) !== JSON.stringify(get().config))) save(ROBOT_KEY, ROBOT_FILE, get().config);
  },
}));
