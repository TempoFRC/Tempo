// The COTS swerve modules the Robot screen offers, and the binding names each one exports
// as. Reductions are motor:wheel; wheelDiameterIn is the stock wheel diameter. The robot
// model stores wheel radius, so applying a preset writes `${wheelDiameterIn / 2} in`.
//
// tests/fixtures/api/swerveModules.json is the table Java, Python and C++ check their
// SwerveModules presets against; swervePresets.test.ts holds this list to the same table,
// so every module, gear, ratio, wheel size and default tread here is one the bindings have.
// Ratios are the vendors' published two-decimal values and stay editable in the powertrain
// fields after applying.

import { quantize } from "../../units/precision";
import type { RobotConfig } from "./robotStore";
import { WHEEL_TREADS, type WheelTreadId } from "./wheelTreads";

export interface SwerveRatio {
  name: string;        // vendor ratio label, e.g. "L2", "L1+", "X1 (12t)", "R2"
  member: string;      // the gear enum member in Java and Python, e.g. "L1_PLUS"
  cppMember?: string;  // the C++ member where its spelling differs, e.g. "L1_Plus"
  reduction: number;   // motor:wheel reduction as a single number
}

export interface SwervePreset {
  label: string;          // display name, e.g. "SDS MK4i"
  factory: string;        // SwerveModules factory, e.g. "SDS.MK4i"
  gearEnum: string;       // SwerveModules gear enum, e.g. "SdsMk4iGear"
  wheelDiameterIn: number;
  /** the tread of the wheel the vendor lists first; absent where no named tread matches. */
  defaultTread?: WheelTreadId;
  motors: string[];       // drive motors the vendor lists for this module
  ratios: SwerveRatio[];
}

// REV lists the Kraken X60 (and the NEO 2.0) for the MAXSwerve through its 15T Spline Input
// Kit, whose 14T pinion reaches the High, Extra High 1 and Extra High 2 ratios only.
export const SWERVE_PRESETS: SwervePreset[] = [
  { label: "SDS MK4", factory: "SDS.MK4", gearEnum: "SdsMk4Gear", wheelDiameterIn: 4, defaultTread: "colson",
    motors: ["Kraken X60", "Falcon 500", "NEO", "NEO Vortex"], ratios: [
    { name: "L1", member: "L1", reduction: 8.14 }, { name: "L2", member: "L2", reduction: 6.75 }, { name: "L3", member: "L3", reduction: 6.12 },
    { name: "L4", member: "L4", reduction: 5.14 },
  ] },
  { label: "SDS MK4i", factory: "SDS.MK4i", gearEnum: "SdsMk4iGear", wheelDiameterIn: 4, defaultTread: "colson",
    motors: ["Kraken X60", "Falcon 500", "NEO", "NEO Vortex"], ratios: [
    { name: "L1", member: "L1", reduction: 8.14 }, { name: "L2", member: "L2", reduction: 6.75 }, { name: "L3", member: "L3", reduction: 6.12 },
    { name: "L1+", member: "L1_PLUS", cppMember: "L1_Plus", reduction: 7.13 }, { name: "L2+", member: "L2_PLUS", cppMember: "L2_Plus", reduction: 5.90 }, { name: "L3+", member: "L3_PLUS", cppMember: "L3_Plus", reduction: 5.36 },
  ] },
  { label: "SDS MK4n", factory: "SDS.MK4n", gearEnum: "SdsMk4nGear", wheelDiameterIn: 4, defaultTread: "colson",
    motors: ["Kraken X60", "Falcon 500", "NEO", "NEO Vortex"], ratios: [
    { name: "L1+", member: "L1_PLUS", cppMember: "L1_Plus", reduction: 7.13 }, { name: "L2+", member: "L2_PLUS", cppMember: "L2_Plus", reduction: 5.90 },
    { name: "L3+", member: "L3_PLUS", cppMember: "L3_Plus", reduction: 5.36 },
  ] },
  { label: "SDS MK4c", factory: "SDS.MK4c", gearEnum: "SdsMk4cGear", wheelDiameterIn: 4, defaultTread: "colson",
    motors: ["Kraken X60", "Falcon 500", "NEO", "NEO Vortex"], ratios: [
    { name: "L1+", member: "L1_PLUS", cppMember: "L1_Plus", reduction: 7.13 }, { name: "L2+", member: "L2_PLUS", cppMember: "L2_Plus", reduction: 5.90 },
    { name: "L3+", member: "L3_PLUS", cppMember: "L3_Plus", reduction: 5.36 },
  ] },
  { label: "SDS MK5n", factory: "SDS.MK5n", gearEnum: "SdsMk5Gear", wheelDiameterIn: 4, defaultTread: "spikeGrip",
    motors: ["Kraken X60", "NEO", "NEO Vortex"], ratios: [
    { name: "R1", member: "R1", reduction: 7.03 }, { name: "R2", member: "R2", reduction: 6.03 }, { name: "R3", member: "R3", reduction: 5.27 },
  ] },
  { label: "SDS MK5i", factory: "SDS.MK5i", gearEnum: "SdsMk5Gear", wheelDiameterIn: 4, defaultTread: "spikeGrip",
    motors: ["Kraken X60", "NEO", "NEO Vortex"], ratios: [
    { name: "R1", member: "R1", reduction: 7.03 }, { name: "R2", member: "R2", reduction: 6.03 }, { name: "R3", member: "R3", reduction: 5.27 },
  ] },
  { label: "WCP Swerve X", factory: "WCP.SwerveX", gearEnum: "WcpSwerveXGear", wheelDiameterIn: 4,
    motors: ["Kraken X60", "NEO Vortex"], ratios: [
    { name: "X1 (10t)", member: "X1_10T", reduction: 7.85 }, { name: "X1 (11t)", member: "X1_11T", reduction: 7.13 }, { name: "X1 (12t)", member: "X1_12T", reduction: 6.54 },
    { name: "X2 (10t)", member: "X2_10T", reduction: 6.56 }, { name: "X2 (11t)", member: "X2_11T", reduction: 5.96 }, { name: "X2 (12t)", member: "X2_12T", reduction: 5.46 },
    { name: "X3 (12t)", member: "X3_12T", reduction: 5.14 }, { name: "X3 (13t)", member: "X3_13T", reduction: 4.75 }, { name: "X3 (14t)", member: "X3_14T", reduction: 4.41 },
  ] },
  { label: "WCP Swerve X (flipped, gears)", factory: "WCP.SwerveXFlipped", gearEnum: "WcpSwerveXFlippedGear", wheelDiameterIn: 4,
    motors: ["Kraken X60", "NEO Vortex"], ratios: [
    { name: "X1 (10t)", member: "X1_10T", reduction: 8.10 }, { name: "X1 (11t)", member: "X1_11T", reduction: 7.36 }, { name: "X1 (12t)", member: "X1_12T", reduction: 6.75 },
    { name: "X2 (10t)", member: "X2_10T", reduction: 6.72 }, { name: "X2 (11t)", member: "X2_11T", reduction: 6.11 }, { name: "X2 (12t)", member: "X2_12T", reduction: 5.60 },
    { name: "X3 (10t)", member: "X3_10T", reduction: 5.51 }, { name: "X3 (11t)", member: "X3_11T", reduction: 5.01 }, { name: "X3 (12t)", member: "X3_12T", reduction: 4.59 },
  ] },
  { label: "WCP Swerve X (flipped, belt)", factory: "WCP.SwerveXFlippedBelt", gearEnum: "WcpSwerveXFlippedBeltGear", wheelDiameterIn: 4,
    motors: ["Falcon 500", "NEO"], ratios: [
    { name: "7.80:1", member: "RATIO_7_80", cppMember: "Ratio_7_80", reduction: 7.80 }, { name: "6.55:1", member: "RATIO_6_55", cppMember: "Ratio_6_55", reduction: 6.55 },
    { name: "5.50:1", member: "RATIO_5_50", cppMember: "Ratio_5_50", reduction: 5.50 },
  ] },
  { label: "WCP Swerve X2", factory: "WCP.SwerveX2", gearEnum: "WcpSwerveX2Gear", wheelDiameterIn: 4,
    motors: ["Kraken X60", "Falcon 500", "NEO", "NEO Vortex"], ratios: [
    { name: "X1 (10t)", member: "X1_10T", reduction: 7.67 }, { name: "X1 (11t)", member: "X1_11T", reduction: 6.98 }, { name: "X1 (12t)", member: "X1_12T", reduction: 6.39 },
    { name: "X2 (10t)", member: "X2_10T", reduction: 6.82 }, { name: "X2 (11t)", member: "X2_11T", reduction: 6.20 }, { name: "X2 (12t)", member: "X2_12T", reduction: 5.68 },
    { name: "X3 (10t)", member: "X3_10T", reduction: 6.48 }, { name: "X3 (11t)", member: "X3_11T", reduction: 5.89 }, { name: "X3 (12t)", member: "X3_12T", reduction: 5.40 },
    { name: "X4 (10t)", member: "X4_10T", reduction: 5.67 }, { name: "X4 (11t)", member: "X4_11T", reduction: 5.15 }, { name: "X4 (12t)", member: "X4_12T", reduction: 4.73 },
  ] },
  { label: "WCP Swerve X2S", factory: "WCP.SwerveX2s", gearEnum: "WcpSwerveX2sGear", wheelDiameterIn: 3.5,
    motors: ["Kraken X60", "NEO", "NEO Vortex"], ratios: [
    { name: "X1 (15t)", member: "X1_15T", reduction: 6.00 }, { name: "X1 (16t)", member: "X1_16T", reduction: 5.63 }, { name: "X1 (17t)", member: "X1_17T", reduction: 5.29 },
    { name: "X2 (17t)", member: "X2_17T", reduction: 4.94 }, { name: "X2 (18t)", member: "X2_18T", reduction: 4.67 }, { name: "X2 (19t)", member: "X2_19T", reduction: 4.42 },
    { name: "X3 (19t)", member: "X3_19T", reduction: 4.11 }, { name: "X3 (20t)", member: "X3_20T", reduction: 3.90 }, { name: "X3 (21t)", member: "X3_21T", reduction: 3.71 },
  ] },
  { label: "WCP Swerve XS", factory: "WCP.SwerveXs", gearEnum: "WcpSwerveXsGear", wheelDiameterIn: 3,
    motors: ["Kraken X60", "NEO Vortex"], ratios: [
    { name: "X1 (12t)", member: "X1_12T", reduction: 6.00 }, { name: "X1 (13t)", member: "X1_13T", reduction: 5.54 }, { name: "X1 (14t)", member: "X1_14T", reduction: 5.14 },
    { name: "X2 (14t)", member: "X2_14T", reduction: 4.71 }, { name: "X2 (15t)", member: "X2_15T", reduction: 4.40 }, { name: "X2 (16t)", member: "X2_16T", reduction: 4.13 },
  ] },
  { label: "REV MAXSwerve", factory: "REV.MaxSwerve", gearEnum: "RevMaxSwerveGear", wheelDiameterIn: 3,
    motors: ["NEO", "NEO Vortex", "Falcon 500", "Kraken X60"], ratios: [
    { name: "12T (Low)", member: "LOW", cppMember: "Low", reduction: 5.50 }, { name: "13T (Mid)", member: "MID", cppMember: "Mid", reduction: 5.08 },
    { name: "14T (High)", member: "HIGH", cppMember: "High", reduction: 4.71 }, { name: "Extra High 1", member: "EXTRA_HIGH_1", cppMember: "ExtraHigh1", reduction: 4.50 },
    { name: "Extra High 2", member: "EXTRA_HIGH_2", cppMember: "ExtraHigh2", reduction: 4.29 }, { name: "Extra High 3", member: "EXTRA_HIGH_3", cppMember: "ExtraHigh3", reduction: 4.00 },
    { name: "Extra High 4", member: "EXTRA_HIGH_4", cppMember: "ExtraHigh4", reduction: 3.75 }, { name: "Extra High 5", member: "EXTRA_HIGH_5", cppMember: "ExtraHigh5", reduction: 3.56 },
  ] },
  { label: "Thrifty Swerve", factory: "TTB.ThriftySwerve", gearEnum: "ThriftySwerveGear", wheelDiameterIn: 4,
    motors: ["Kraken X60", "NEO", "NEO Vortex"], ratios: [
    { name: "12T / 18T", member: "T12_18", reduction: 6.75 }, { name: "13T / 18T", member: "T13_18", reduction: 6.23 }, { name: "14T / 18T", member: "T14_18", reduction: 5.79 },
    { name: "12T / 16T", member: "T12_16", reduction: 6.00 }, { name: "13T / 16T", member: "T13_16", reduction: 5.54 }, { name: "14T / 16T", member: "T14_16", reduction: 5.14 },
  ] },
];

/** the grip a preset's factory gives a module that states no tread: its default tread's, else 1. */
export const UNMEASURED_PRESET_COF = 1;

/**
 * the tread and grip a preset's factory starts from: its default tread, or no tread at
 * UNMEASURED_PRESET_COF. Code generation writes no tread or COF override for either.
 */
export function presetTreadPatch(preset: SwervePreset): { wheelTread: WheelTreadId | null; cof: string; autoCof: boolean } {
  const tread = WHEEL_TREADS.find((entry) => entry.id === preset.defaultTread);
  return tread ? { wheelTread: tread.id, cof: String(tread.cof), autoCof: true }
    : { wheelTread: null, cof: String(UNMEASURED_PRESET_COF), autoCof: false };
}

/** a preset's stock wheel radius in meters. */
export const stockWheelRadius = (preset: SwervePreset) => preset.wheelDiameterIn * 0.0254 / 2;

/** whether a stored radius is the preset's stock wheel: wheel radii are stored to a tenth of a millimeter. */
export const isStockWheel = (radius: number, preset: SwervePreset) => quantize(radius, 4) === quantize(stockWheelRadius(preset), 4);

/**
 * A module's wheel radius as the robot runs it. The config states no radius for a
 * preset's stock wheel, so the library uses the exact stock value (3.5 in is 0.04445 m,
 * stored as 0.0445 m).
 */
export function runtimeWheelRadius(cfg: RobotConfig, radius: number): number {
  if (cfg.drivetrainType !== "swerve" || !cfg.swervePreset?.ratio) return radius;
  const preset = SWERVE_PRESETS.find((entry) => entry.label === cfg.swervePreset?.label);
  return preset && isStockWheel(radius, preset) ? stockWheelRadius(preset) : radius;
}

/** the gearing + wheel-radius patch a ratio implies (applies to every module). */
export function presetPatch(preset: SwervePreset, ratio: SwerveRatio): { gearing: string; wheel: string } {
  return { gearing: String(ratio.reduction), wheel: `${preset.wheelDiameterIn / 2} in` };
}

/**
 * A stored preset selection against the current list: a module that is no longer offered
 * clears the selection and a gear that is no longer offered clears the gear, so the Robot
 * screen shows "Custom" for the part that needs choosing. The modules keep their stored
 * gearing and wheel radius either way.
 */
export function normalizeSwervePreset(value: unknown): { label: string; ratio: string | null } | null {
  if (typeof value !== "object" || value === null) return null;
  const { label, ratio } = value as { label?: unknown; ratio?: unknown };
  const preset = SWERVE_PRESETS.find((entry) => entry.label === label);
  if (!preset) return null;
  return { label: preset.label, ratio: preset.ratios.some((entry) => entry.name === ratio) ? ratio as string : null };
}
