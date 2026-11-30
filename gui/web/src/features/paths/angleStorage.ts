import type { RotTarget, RotationTargetMarker, Tolerance } from "./pathEditorStore";

export const rotationRadians = (target: RotationTargetMarker): number => target.rad;
export const toleranceRadians = (tolerance: Tolerance): number => tolerance.rotRad;
export const turnRateRadians = (target: RotTarget): number | null => target.turnRateRadPerSec ?? null;

/** Legacy degree fields are consumed once at document boundaries. */
export function canonicalRotation(old: Record<string, unknown>): Record<string, unknown> {
  const { deg, turnRateDegPerSec, ...target } = old;
  if (target.rad === undefined && typeof deg === "number") target.rad = deg * (Math.PI / 180);
  if (target.turnRateRadPerSec === undefined && turnRateDegPerSec !== undefined) {
    target.turnRateRadPerSec = typeof turnRateDegPerSec === "number" ? turnRateDegPerSec * (Math.PI / 180) : turnRateDegPerSec;
  }
  return target;
}

export function canonicalTolerance(old: Tolerance): Tolerance {
  const { rotDeg, ...tolerance } = old as Tolerance & { rotDeg?: number };
  if (tolerance.rotRad === undefined && rotDeg !== undefined) tolerance.rotRad = rotDeg * (Math.PI / 180);
  return tolerance;
}
