import { rotationRadians } from "./angleStorage";
// the holonomic rotation model shared by the preview and the code generator.
// the robot does not face its travel tangent; it holds a rotation that interpolates
// smoothly through keyframes: the start heading, each waypoint's fixed end rotation,
// and the rotation targets. This mirrors what Tempo's SegmentRotation does on-robot.
import type { Waypoint, RotTarget } from "./pathEditorStore";
import { headingTargets, heldAt, heldSpans } from "./rotationLocks";

const clamp01 = (x: number) => (x < 0 ? 0 : x > 1 ? 1 : x);

/** cumulative chord-length fraction in [0,1] of each waypoint along the path. */
export function chordFractions(wps: Waypoint[]): number[] {
  const cum = [0];
  let total = 0;
  for (let i = 1; i < wps.length; i++) {
    total += Math.hypot(wps[i].x - wps[i - 1].x, wps[i].y - wps[i - 1].y);
    cum.push(total);
  }
  return total > 1e-9 ? cum.map((c) => c / total) : cum.map(() => 0);
}

export interface HeadingKeyframe { t: number; rad: number; }

/**
 * rotation keyframes by path chord-fraction: the start heading, each waypoint's fixed
 * end rotation, and every rotation target. An aim needs the field position to
 * resolve its angle, so pass `resolveFacing(t, aimX, aimY) -> rad`; omit it to skip
 * aims (e.g. in codegen, where the runtime resolves them).
 * A fixed heading inside a Rotation Lock's held stretch is left out, as the
 * core leaves it out.
 */
export function headingKeyframes(
  wps: Waypoint[],
  rotTargets: RotTarget[],
  resolveFacing?: (t: number, aimX: number, aimY: number) => number,
): HeadingKeyframe[] {
  const frac = chordFractions(wps);
  const kf: HeadingKeyframe[] = [];
  const start = wps[0]?.heading;
  const held = heldSpans(rotTargets, Math.max(0, wps.length - 1));
  kf.push({ t: 0, rad: typeof start === "object" && "fixedRad" in start ? start.fixedRad : 0 });
  for (let i = 1; i < wps.length; i++) {
    const h = wps[i].heading;
    if (typeof h === "object" && "fixedRad" in h) {
      if (!heldAt(held[i] ?? [], 1)) kf.push({ t: frac[i], rad: h.fixedRad });
    } else if (typeof h === "object" && "facePoint" in h && resolveFacing) {
      kf.push({ t: frac[i], rad: resolveFacing(frac[i], h.facePoint.x, h.facePoint.y) });
    }
  }
  // per-segment rotation target -> global chord fraction (segment lo..hi interpolated by `at`).
  for (const rt of headingTargets(rotTargets)) {
    if (rt.kind === "angle" && heldAt(held[rt.segment] ?? [], rt.at)) continue;
    const lo = frac[rt.segment - 1] ?? 0, hi = frac[rt.segment] ?? 1;
    const gt = clamp01(lo + clamp01(rt.at) * (hi - lo));
    if (rt.kind === "aim") {
      if (resolveFacing) kf.push({ t: gt, rad: resolveFacing(gt, rt.aimX, rt.aimY) });
    } else if (rt.kind === "angle") {
      kf.push({ t: gt, rad: rotationRadians(rt) });
    }
  }
  kf.sort((a, b) => a.t - b.t);
  return kf;
}

/** rotation (radians) at chord-fraction t, interpolated the short way around through the keyframes. */
export function interpHeading(kf: HeadingKeyframe[], t: number): number {
  if (kf.length === 0) return 0;
  if (t <= kf[0].t) return kf[0].rad;
  const last = kf[kf.length - 1];
  if (t >= last.t) return last.rad;
  for (let i = 1; i < kf.length; i++) {
    if (t <= kf[i].t) {
      const a = kf[i - 1], b = kf[i];
      const span = b.t - a.t;
      const f = span > 1e-9 ? (t - a.t) / span : 0;
      let d = b.rad - a.rad;
      while (d > Math.PI) d -= 2 * Math.PI;
      while (d < -Math.PI) d += 2 * Math.PI;
      return a.rad + d * f;
    }
  }
  return last.rad;
}
