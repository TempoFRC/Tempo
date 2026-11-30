import type { Lang } from "../planner/types";
import { storedNumber } from "../units/measurements";
import type { WpilibYear } from "./wpilibNames";
import type { DrivetrainType } from "../features/robot/robotStore";
import type { PoseLibrary } from "./poseReferences";

export interface SourceFormat {
  angleUnit?: "rad" | "deg";
  year?: WpilibYear;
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
}

/** Numeric APIs receive radians even when their source spells the value in degrees. */
export function angleSource(radians: number, lang: Lang, format: SourceFormat = {}, java: "number" | "rotation" | "measure" = "number"): string {
  if (format.angleUnit !== "deg") return lang === "java" && java === "rotation"
    ? `new Rotation2d(${storedNumber(radians, 4)})` : storedNumber(radians, 4);
  // 0.001 degree is finer than half the 1e-4 rad storage step, so stored headings survive the round trip.
  const degrees = storedNumber(radians * 180 / Math.PI, 3);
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
  return format.angleUnit === "deg" ? `${storedNumber(radians * 180 / Math.PI, 3)}_deg` : `${storedNumber(radians, 4)}_rad`;
}
