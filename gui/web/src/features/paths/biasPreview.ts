// the curve the core authors for the legs beside a biased waypoint, which it
// plans as drawn wherever that curve is clear. Each leg is the cubic Bezier
// between two waypoints: from waypoint a to b, P0 = a, C1 = a + a's leaving
// handle, C2 = b - b's arriving handle, P3 = b. A waypoint's handle vector is
// its bias's reach times its direction, or with no bias the automatic one, a
// third of the core's automatic tangent.
import { automaticTangent, biasVector, waypointBias } from "./bias";
import type { Waypoint } from "./pathEditorStore";

/** one leg's cubic Bezier, in field meters, from waypoint `from` to the next; `straight` legs are their chord. */
export interface PreviewLeg {
  from: number;
  p0x: number; p0y: number;
  c1x: number; c1y: number;
  c2x: number; c2y: number;
  p3x: number; p3y: number;
  straight: boolean;
}

/**
 * waypoint `index`'s Bezier handle vector: the tip of its bias handle less the
 * waypoint, or with no bias a third of the automatic tangent.
 */
export function handleVector(waypoints: readonly Waypoint[], index: number): [number, number] {
  const bias = waypointBias(waypoints, index);
  if (bias) return biasVector(bias);
  const [tx, ty] = automaticTangent(waypoints, index);
  return [tx / 3, ty / 3];
}

/** the leg from waypoint `to - 1` to waypoint `to` as a cubic Bezier, or null where either is missing. */
export function previewLeg(waypoints: readonly Waypoint[], to: number): PreviewLeg | null {
  const a = waypoints[to - 1], b = waypoints[to];
  if (!a || !b) return null;
  const straight = b.curve === "straight";
  const [ax, ay] = straight ? [0, 0] : handleVector(waypoints, to - 1);
  const [bx, by] = straight ? [0, 0] : handleVector(waypoints, to);
  return { from: to - 1, p0x: a.x, p0y: a.y, c1x: a.x + ax, c1y: a.y + ay, c2x: b.x - bx, c2y: b.y - by, p3x: b.x, p3y: b.y, straight };
}

/** the legs a change at waypoint `index` reshapes: the one arriving there and the one leaving, where they exist. */
export function previewLegs(waypoints: readonly Waypoint[], index: number): PreviewLeg[] {
  const legs: PreviewLeg[] = [];
  for (const to of [index, index + 1]) {
    const leg = previewLeg(waypoints, to);
    if (leg) legs.push(leg);
  }
  return legs;
}

/** the point at parameter `t` in [0, 1] along `leg`. */
export function legPoint(leg: PreviewLeg, t: number): { x: number; y: number } {
  const u = 1 - t;
  const a = u * u * u, b = 3 * u * u * t, c = 3 * u * t * t, d = t * t * t;
  return { x: a * leg.p0x + b * leg.c1x + c * leg.c2x + d * leg.p3x, y: a * leg.p0y + b * leg.c1y + c * leg.c2y + d * leg.p3y };
}
