import { measurement, quantityText } from "../../../units/measurements";
// Chassis, drive calibration and path defaults share the robot form context.
// Each page registers only the bindings it places.

import { DEFAULT_STRAFE_EFFICIENCY, type RobotConfig as RobotCfg } from "../robotStore";
import { formatNumber, parseLen, parseMass } from "../../../units/measurements";
import { strafeEfficiency, strafeEfficiencyValid } from "../mecanum";
import { calculatedWheelCof, WHEEL_TREADS, WHEEL_TREAD_HINT, wheelTreadPatch } from "../wheelTreads";
import { SWERVE_PRESETS, UNMEASURED_PRESET_COF } from "../swervePresets";
import { buildRegistry, positiveNumber, type Binding } from "../../../components/form/registry";
import { registerDefaultSchema } from "../../../components/form/layoutStore";
import type { PageSchema } from "../../../components/form/Schema";

/**
 * whether the robot states no tread and the grip its swerve preset's factory gives a wheel
 * with no measured tread, so the exported module carries neither override.
 */
function presetDefaultGrip(cfg: RobotCfg): boolean {
  const preset = cfg.drivetrainType === "swerve" ? SWERVE_PRESETS.find((entry) => entry.label === cfg.swervePreset?.label) : undefined;
  return !!preset && !preset.defaultTread && !cfg.wheelTread && Number(cfg.cof) === UNMEASURED_PRESET_COF;
}

export const DRIVETRAIN_PAGE = "robot.drivetrain";
export const DRIVE_MODEL_PAGE = "robot.driveModel";
export const PATH_LIMITS_PAGE = "robot.pathLimits";

export interface RobotFormCtx {
  cfg: RobotCfg;
  set: (patch: Partial<RobotCfg>) => void;
  setDt: (patch: Partial<RobotCfg["drivetrain"]>) => void;
  constraints: { maxV: number; maxA: number; maxC: number };
  constraintsAvailable?: boolean;
  updateConstraints: (patch: Partial<{ maxV: number; maxA: number; maxC: number }>) => void;
  /** the settings the team's code owns. */
  held?: ReadonlySet<string>;
}

const meters = (v: string) => quantityText`= ${measurement(parseLen(v), "m")}`;

export const DRIVETRAIN_BINDINGS: Binding<RobotFormCtx>[] = [
  {
    key: "drivetrainType", label: "Drivetrain type", type: "enum",
    read: (c) => c.cfg.drivetrainType,
    write: (c, v) => c.set({ drivetrainType: v as RobotCfg["drivetrainType"] }),
    held: (c) => !!c.held?.has("drivetrainType"),
    options: () => [{ value: "swerve", label: "Swerve" }, { value: "differential", label: "Differential" }, { value: "mecanum", label: "Mecanum" }],
  },
  {
    key: "strafeEfficiency", label: "Strafe efficiency", type: "text", unit: "",
    hint: "Sideways speed as a share of forward speed, greater than 0 and at most 1. Mecanum rollers slip while strafing; 0.8 is typical. Timing a strafe and a forward drive over the same distance measures it.",
    when: (c) => c.cfg.drivetrainType === "mecanum",
    read: (c) => c.cfg.strafeEfficiency ?? String(DEFAULT_STRAFE_EFFICIENCY),
    write: (c, v) => c.set({ strafeEfficiency: v }),
    held: (c) => !!c.held?.has("strafeEfficiency"),
    si: (c) => {
      const value = strafeEfficiency(c.cfg);
      return strafeEfficiencyValid(value) ? `${formatNumber(value * 100, 0)}% of forward speed` : "";
    },
  },
  {
    key: "mecanumMargin", label: "Planning margin", type: "text", unit: "",
    hint: "Fraction of wheel speed and acceleration kept for battery sag and roller slip. Default 0.",
    when: (c) => c.cfg.drivetrainType === "mecanum",
    read: (c) => c.cfg.mecanumMargin ?? "0",
    write: (c, v) => c.set({ mecanumMargin: v }),
    held: (c) => !!c.held?.has("mecanumMargin"),
  },
  {
    key: "drivetrain.length", label: "Length", type: "length",
    read: (c) => c.cfg.drivetrain.length,
    write: (c, v) => c.setDt({ length: v }),
    held: (c) => !!c.held?.has("frameLength"),
    si: (c) => meters(c.cfg.drivetrain.length),
  },
  {
    key: "drivetrain.width", label: "Width", type: "length",
    read: (c) => c.cfg.drivetrain.width,
    write: (c, v) => c.setDt({ width: v }),
    held: (c) => !!c.held?.has("frameWidth"),
    si: (c) => meters(c.cfg.drivetrain.width),
  },
  {
    key: "mass", label: "Mass", type: "mass",
    hint: "Total robot mass including battery and bumpers. Accepts kg, g, lb/lbs, or oz. Bare numbers use the selected unit.",
    read: (c) => c.cfg.mass,
    write: (c, v) => c.set({ mass: v }),
    held: (c) => !!c.held?.has("mass"),
    si: (c) => parseMass(c.cfg.mass) > 0 ? quantityText`= ${measurement(parseMass(c.cfg.mass), "kg")}` : "",
  },
  {
    key: "driveSpeedAt12V", label: "Measured speed at 12 V", type: "text", unit: "m/s",
    hint: "Steady-state drivetrain speed at 12 V, matching PathPlanner's True Max Drive Speed and CTRE kSpeedAt12Volts. This physical measurement estimates opposing drivetrain torque. Use motor estimate restores the motor free-speed estimate; a chosen path speed cap is not a measurement.",
    read: (c) => c.cfg.driveSpeedAt12V ?? "",
    write: (c, v) => c.set({ driveSpeedAt12V: v }),
    held: (c) => !!c.held?.has("driveSpeedAt12V"),
    si: (c) => c.cfg.driveSpeedAt12V?.trim() ? "at 12 V" : "Motor estimate",
  },
  {
    key: "wheelTread", label: "Wheel tread", type: "enum",
    hint: WHEEL_TREAD_HINT,
    read: (c) => c.cfg.wheelTread ?? "",
    write: (c, v) => c.set(wheelTreadPatch(v)),
    held: (c) => !!c.held?.has("tread"),
    options: (c) => [
      { value: "", label: presetDefaultGrip(c.cfg) ? `Preset default (COF ${UNMEASURED_PRESET_COF.toFixed(1)})` : "Custom" },
      ...WHEEL_TREADS.map((tread) => ({
        value: tread.id,
        label: `${tread.label}${c.cfg.wheelTread === tread.id && !calculatedWheelCof(c.cfg) ? " (custom COF)" : ""}`,
      })),
    ],
  },
  {
    key: "cof", label: "Wheel COF", type: "text", unit: "",
    hint: "Wheel coefficient of friction (COF), used to limit acceleration and turning. Values depend on tread, carpet and test conditions and can exceed 1. Editing this value preserves the selected tread identity.",
    read: (c) => c.cfg.cof,
    write: (c, v) => c.set({ cof: v, autoCof: false }),
  },
  {
    key: "slip", label: "Stator limit", type: "text", unit: "",
    hint: "Stator current limit per drive motor, in amps: the one the drive motor controllers are configured with (kSlipCurrent in a Tuner X TunerConstants file, smartCurrentLimit on a SPARK). A TalonFX with no stator limit set uses Phoenix 6's default of 120 A. Motor torque uses this current, capped at nominal-voltage stall current. Wheel COF independently limits tire grip.",
    read: (c) => c.cfg.slip,
    write: (c, v) => c.set({ slip: v }),
    held: (c) => !!c.held?.has("slip"),
    si: () => "A per motor",
  },
  {
    key: "supplyCurrentLimit", label: "Supply limit", type: "text", unit: "",
    hint: "TalonFX supply current limit per drive motor, in amps. Blank sets none; leave it blank for REV drives, since SPARK smart current limits are stator-side. A drive whose limits change with robot mode enters its autonomous value. It lowers planned acceleration at speed only, and a calibrated drive curve already includes it.",
    when: (c) => c.cfg.drivetrainType === "swerve",
    read: (c) => c.cfg.supplyCurrentLimit ?? "",
    write: (c, v) => c.set({ supplyCurrentLimit: v }),
    held: (c) => !!c.held?.has("supplyCurrentLimit"),
    si: (c) => c.cfg.supplyCurrentLimit?.trim() ? "A per motor" : "None",
  },
  {
    key: "constraints.maxV", label: "Max velocity", aria: "default max velocity", type: "number",
    displayPrecision: 2,
    when: (c) => c.constraintsAvailable !== false,
    hint: "Paths using default limits follow these values. Editing a path's limits gives that path its own values.",
    read: (c) => String(c.constraints.maxV),
    write: (c, v) => { const n = positiveNumber(v); if (n != null) c.updateConstraints({ maxV: n }); },
    si: () => "m/s",
  },
  {
    key: "constraints.maxA", label: "Max acceleration", aria: "default max acceleration", type: "number",
    displayPrecision: 2,
    when: (c) => c.constraintsAvailable !== false,
    read: (c) => String(c.constraints.maxA),
    write: (c, v) => { const n = positiveNumber(v); if (n != null) c.updateConstraints({ maxA: n }); },
    si: () => "m/s²",
  },
  {
    key: "constraints.maxC", label: "Max centripetal", aria: "default max centripetal", type: "number",
    displayPrecision: 2,
    when: (c) => c.constraintsAvailable !== false,
    read: (c) => String(c.constraints.maxC),
    write: (c, v) => { const n = positiveNumber(v); if (n != null) c.updateConstraints({ maxC: n }); },
    si: () => "m/s²",
  },
];

export const CHASSIS_BINDINGS = DRIVETRAIN_BINDINGS.filter((binding) =>
  ["drivetrainType", "drivetrain.length", "drivetrain.width", "mass"].includes(binding.key));
export const DRIVE_MODEL_BINDINGS = DRIVETRAIN_BINDINGS.filter((binding) =>
  ["driveSpeedAt12V", "wheelTread", "slip", "supplyCurrentLimit", "strafeEfficiency", "mecanumMargin"].includes(binding.key));
export const PATH_LIMITS_BINDINGS = DRIVETRAIN_BINDINGS.filter((binding) =>
  ["constraints.maxV", "constraints.maxA", "constraints.maxC"].includes(binding.key));
export const drivetrainRegistry = buildRegistry(CHASSIS_BINDINGS);
export const driveModelRegistry = buildRegistry(DRIVE_MODEL_BINDINGS);
export const pathLimitsRegistry = buildRegistry(PATH_LIMITS_BINDINGS);

/** the default arrangement: one column, in the order the headings read. */
export const DRIVETRAIN_DEFAULT: PageSchema = {
  version: 1,
  page: DRIVETRAIN_PAGE,
  columns: 12,
  sections: [
    {
      id: "type", title: "Drivetrain type", collapsed: false,
      items: [
        // blank label: the section heading already names this control.
        { kind: "field", id: "f-dtype", key: "drivetrainType", label: "", control: "segmented", span: 12, visible: true },
      ],
    },
    {
      id: "frame", title: "Frame & mass", collapsed: false,
      items: [
        { kind: "field", id: "f-len", key: "drivetrain.length", span: 6, visible: true },
        { kind: "field", id: "f-wid", key: "drivetrain.width", span: 6, visible: true },
        { kind: "field", id: "f-mass", key: "mass", label: "Robot mass", span: 12, visible: true },
        { kind: "custom", id: "f-inertia", key: "momentOfInertia", span: 12, visible: true },
      ],
    },
  ],
};

export const DRIVE_MODEL_DEFAULT: PageSchema = {
  version: 1,
  page: DRIVE_MODEL_PAGE,
  columns: 12,
  sections: [
    {
      id: "tread", title: "Tread & COF", collapsed: false,
      items: [
        { kind: "field", id: "f-tread", key: "wheelTread", span: 12, visible: true },
        { kind: "custom", id: "f-cof", key: "wheelCof", span: 12, visible: true },
        { kind: "field", id: "f-strafe", key: "strafeEfficiency", span: 12, visible: true },
      ],
    },
    {
      id: "model", title: "Current & speed", collapsed: false,
      items: [
        { kind: "field", id: "f-slip", key: "slip", span: 5, visible: true },
        { kind: "field", id: "f-speed12v", key: "driveSpeedAt12V", label: "Speed at 12 V", span: 7, visible: true },
        { kind: "field", id: "f-supply", key: "supplyCurrentLimit", span: 5, visible: true },
        { kind: "field", id: "f-mecanum-margin", key: "mecanumMargin", span: 12, visible: true },
      ],
    },
  ],
};

export const PATH_LIMITS_DEFAULT: PageSchema = {
  version: 1,
  page: PATH_LIMITS_PAGE,
  columns: 12,
  sections: [
    {
      id: "constraints", title: "Default path limits", collapsed: false,
      items: [
        { kind: "custom", id: "f-auto-limits", key: "autoPathLimits", span: 12, visible: true },
        { kind: "custom", id: "f-limit-status", key: "limitStatus", span: 12, visible: true },
        { kind: "field", id: "f-cv", key: "constraints.maxV", label: "Velocity", span: 12, visible: true },
        { kind: "field", id: "f-ca", key: "constraints.maxA", label: "Acceleration", span: 12, visible: true },
        { kind: "field", id: "f-cc", key: "constraints.maxC", label: "Centripetal acceleration", span: 12, visible: true },
      ],
    },
  ],
};

registerDefaultSchema(DRIVETRAIN_DEFAULT);
registerDefaultSchema(DRIVE_MODEL_DEFAULT);
registerDefaultSchema(PATH_LIMITS_DEFAULT);
