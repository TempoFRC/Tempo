import type { FieldOrigin } from "../canvas/view/transform";
import type { Lang } from "../planner/types";
import { storedNumber } from "../units/measurements";
import { quantize } from "../units/precision";
import type { CommandsVersion, WpilibYear } from "./wpilibNames";
import type { DrivetrainType } from "../features/robot/robotStore";
import type { PoseLibrary } from "./poseReferences";

export interface SourceFormat {
  angleUnit?: "rad" | "deg";
  year?: WpilibYear;
  /** the command framework Java code on 2027 takes its `Command` from; Commands v2 when absent. */
  commands?: CommandsVersion;
  /** the drivetrain the code is for; the configured robot's when absent. */
  drivetrain?: DrivetrainType;
  /**
   * false: each auto's Setlist is written unnamed (`new Setlist()`, `Setlist()`,
   * `tempo::Setlist()`), which never registers in the auto chooser. Absent or
   * true: `Setlist.named(...)`, which registers it.
   */
  chooser?: boolean;
  /** the saved waypoints a linked drive-to target names by their constants; the emitter fills it from its source unit. */
  poses?: PoseLibrary;
  /** where the field's coordinates start, which the waypoints' comment names; the blue corner when absent. */
  origin?: FieldOrigin;
}

/**
 * an angle stored in radians, as degrees: the fewest decimal places, up to 3,
 * that convert back to the same radians at the 1e-4 rad storage step. A typed
 * 10 deg is stored as 0.1745 rad, 9.998 deg exactly, and is written 10.
 * 0.001 degree is finer than half that step, so 3 places always convert back.
 */
export function degreesNumber(radians: number): string {
  const stored = quantize(radians, 4);
  const degrees = radians * 180 / Math.PI;
  for (let places = 0; places < 3; places++) {
    const rounded = quantize(degrees, places);
    if (quantize(rounded * Math.PI / 180, 4) === stored) return storedNumber(rounded, places);
  }
  return storedNumber(degrees, 3);
}

/** Numeric APIs receive radians even when their source spells the value in degrees. */
export function angleSource(radians: number, lang: Lang, format: SourceFormat = {}, java: "number" | "rotation" | "measure" = "number"): string {
  if (format.angleUnit !== "deg") return lang === "java" && java === "rotation"
    ? `new Rotation2d(${storedNumber(radians, 4)})` : storedNumber(radians, 4);
  const degrees = degreesNumber(radians);
  if (lang === "java") return java === "rotation" ? `Rotation2d.fromDegrees(${degrees})`
    : java === "measure" ? `Degrees.of(${degrees})` : `Math.toRadians(${degrees})`;
  // Tempo's own helper reads the same in every WPILib season; the WPILib units
  // namespace is `units` in 2026 and `wpi::units` in 2027.
  return lang === "python" ? `math.radians(${degrees})` : `tempo::angles::deg(${degrees})`;
}

export function angleImports(lang: Lang, format: SourceFormat): string[] {
  return format.angleUnit !== "deg" ? [] : lang === "python" ? ["import math"] : lang === "cpp" ? ["#include <tempo/Angles.h>"] : [];
}

/** a C++ units literal for an angle: `30_deg` in degrees, `0.5236_rad` in radians, at the precision `angleSource` writes. */
export function cppAngleLiteral(radians: number, format: SourceFormat = {}): string {
  return format.angleUnit === "deg" ? `${degreesNumber(radians)}_deg` : `${storedNumber(radians, 4)}_rad`;
}
