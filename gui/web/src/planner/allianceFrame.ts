import { innerNodes, type SetlistNode } from "../features/autos/tree";
import type { PathProject } from "../workspace/projectStore";
import type { Heading, Waypoint } from "../features/paths/pathEditorStore";
import type { PackShape } from "../features/packs/packStore";
import type { PlanResult } from "./types";
import { namedAreaBounds } from "../features/packs/resolveShapes";
import type { FieldOrigin } from "../canvas/view/transform";
import { fieldMidpoint } from "../canvas/view/fieldFrame";

export type AuthoringAlliance = "blue" | "red" | "neutral";

export interface AllianceGeometry {
  fieldLen: number;
  fieldWid: number;
  /**
   * a pack's coordinate origin, which places the flip pivot when fieldCenter is
   * absent. A path passed as its own geometry carries its alliance here, which
   * reads as the corner origin.
   */
  origin?: FieldOrigin | AuthoringAlliance;
  fieldCenter?: readonly [number, number];
  symmetry?: "rotational" | "mirror" | "none";
  shapes?: PackShape[];
}

export interface AutoFrameLookups {
  pathById(id: string): PathProject | undefined;
  setlistRoot(id: string): SetlistNode | undefined;
}

export function oppositeAlliance(origin: AuthoringAlliance, runtime: AuthoringAlliance): boolean {
  return origin === "blue" && runtime === "red" || origin === "red" && runtime === "blue";
}

export function pointInAlliance<T extends { x: number; y: number }>(
  point: T, origin: AuthoringAlliance, runtime: AuthoringAlliance, geometry: AllianceGeometry,
): T {
  if (!oppositeAlliance(origin, runtime)) return point;
  const [cx, cy] = geometry.fieldCenter ?? fieldMidpoint(geometry.fieldLen, geometry.fieldWid, coordinateOrigin(geometry));
  return { ...point, x: 2 * cx - point.x, y: geometry.symmetry === "mirror" ? point.y : 2 * cy - point.y };
}

/** the coordinate origin a geometry declares; the corner origin when it declares none. */
export function coordinateOrigin(geometry: AllianceGeometry): FieldOrigin {
  return geometry.origin === "fieldCenter" ? "fieldCenter" : "alwaysBlue";
}

export function headingInAlliance(
  heading: number, origin: AuthoringAlliance, runtime: AuthoringAlliance, geometry: AllianceGeometry,
): number {
  if (!oppositeAlliance(origin, runtime)) return heading;
  return wrapPi(geometry.symmetry === "mirror" ? Math.PI - heading : Math.PI + heading);
}

/**
 * the core's `wrap_pi`, which the robot libraries' Mirroring uses to flip a
 * heading: an angle already in [-pi, pi] comes back unchanged, and any other
 * finite angle takes the exact remainder by 2 pi and one correction. An
 * atan2(sin, cos) round trip moves many in-range angles by an ulp, so a flipped
 * heading from it differs from the one the robot hands the planner. A
 * non-finite angle comes back NaN.
 */
export function wrapPi(angle: number): number {
  if (angle >= -Math.PI && angle <= Math.PI) return angle;
  if (!Number.isFinite(angle)) return NaN;
  const tau = 2 * Math.PI;
  const r = angle % tau;
  if (r > Math.PI) return r - tau;
  if (r < -Math.PI) return r + tau;
  return r;
}

/** preview geometry follows the same field-center and symmetry transform as robot execution. */
export function pathInAlliance(path: PathProject, runtime: AuthoringAlliance, geometry: AllianceGeometry = path): PathProject {
  const origin = path.origin ?? "blue";
  const planningAlliance = runtime === "neutral" ? origin : runtime;
  if (!oppositeAlliance(origin, runtime)) return origin === planningAlliance ? path : { ...path, origin: planningAlliance };
  const point = <T extends { x: number; y: number }>(value: T) => pointInAlliance(value, origin, runtime, geometry);
  const angle = (value: number) => headingInAlliance(value, origin, runtime, geometry);
  const heading = (value: Heading, index: number): Heading => {
    if (value === "any") return index === 0 ? { fixedRad: angle(0) } : value;
    return "fixedRad" in value ? { fixedRad: angle(value.fixedRad) } : { facePoint: point(value.facePoint) };
  };
  const waypoints = path.waypoints.map((waypoint, index): Waypoint => {
    const next: Waypoint = { ...point(waypoint), heading: heading(waypoint.heading, index) };
    // a bias direction moves as a vector: the point transform applied to the waypoint
    // and to the waypoint plus the direction, subtracted, turns it as a heading turns.
    if (waypoint.bias) next.bias = { ...waypoint.bias, dirRad: angle(waypoint.bias.dirRad) };
    if (waypoint.crossings) next.crossings = waypoint.crossings.map((crossing) => {
      if (!crossing.target) return crossing;
      const target = crossing.target;
      const mirrored = point({ x: target.xM, y: target.yM });
      return { ...crossing, target: { ...target, xM: mirrored.x, yM: mirrored.y,
        ...(target.headingRad == null ? {} : { headingRad: angle(target.headingRad) }) } };
    });
    let keepIn = waypoint.keepIn;
    if (keepIn?.kind === "zone" && geometry.shapes) {
      const bounds = namedAreaBounds({ ...geometry, origin: coordinateOrigin(geometry), fieldCenter: geometry.fieldCenter ? [...geometry.fieldCenter] : undefined,
        shapes: geometry.shapes, symmetry: geometry.symmetry ?? "rotational" }, keepIn.id);
      if (bounds) keepIn = { kind: "rect", minX: bounds.min[0], minY: bounds.min[1], maxX: bounds.max[0], maxY: bounds.max[1] };
    }
    if (keepIn?.kind === "rect") {
      const a = point({ x: keepIn.minX, y: keepIn.minY }), b = point({ x: keepIn.maxX, y: keepIn.maxY });
      next.keepIn = { ...keepIn, minX: Math.min(a.x, b.x), minY: Math.min(a.y, b.y), maxX: Math.max(a.x, b.x), maxY: Math.max(a.y, b.y) };
    } else if (keepIn?.kind === "circle") {
      const center = point({ x: keepIn.cx, y: keepIn.cy });
      next.keepIn = { ...keepIn, cx: center.x, cy: center.y };
    }
    return next;
  });
  return { ...path, origin: planningAlliance, waypoints, thumb: null,
    ...(path.avoidZones == null ? {} : { avoidZones: path.avoidZones.map((region) => {
      if (region.kind === "zone" && geometry.shapes) {
        const bounds = namedAreaBounds({ ...geometry, origin: coordinateOrigin(geometry), fieldCenter: geometry.fieldCenter ? [...geometry.fieldCenter] : undefined,
          shapes: geometry.shapes, symmetry: geometry.symmetry ?? "rotational" }, region.id);
        if (bounds) region = { kind: "rect", minX: bounds.min[0], minY: bounds.min[1], maxX: bounds.max[0], maxY: bounds.max[1] };
      }
      if (region.kind === "zone") return region;
      if (region.kind === "rect") {
        const a = point({ x: region.minX, y: region.minY }), b = point({ x: region.maxX, y: region.maxY });
        return { ...region, minX: Math.min(a.x, b.x), minY: Math.min(a.y, b.y), maxX: Math.max(a.x, b.x), maxY: Math.max(a.y, b.y) };
      }
      const center = point({ x: region.cx, y: region.cy });
      return { ...region, cx: center.x, cy: center.y };
    }) }),
    ...(path.rotTargets == null ? {} : { rotTargets: path.rotTargets.map((target) => {
      if (target.kind === "aim") {
        const aim = point({ x: target.aimX, y: target.aimY });
        return { ...target, aimX: aim.x, aimY: aim.y };
      }
      if (target.kind !== "angle") return target;
      const rad = headingInAlliance(target.rad, origin, runtime, geometry);
      return { ...target, rad };
    }) }),
  };
}

/**
 * a plan made for a path in its `origin` alliance's frame, as the path runs
 * for `runtime`: each sample's position and heading move as pathInAlliance
 * moves the path's, and times and speeds stay. The plan itself comes back
 * when no move is needed.
 */
export function planInAlliance(plan: PlanResult, origin: AuthoringAlliance, runtime: AuthoringAlliance,
  geometry: AllianceGeometry): PlanResult {
  if (!oppositeAlliance(origin, runtime)) return plan;
  const samples = Float64Array.from(plan.samples);
  for (let i = 0; i < plan.count; i++) {
    const k = i * plan.stride;
    const at = pointInAlliance({ x: samples[k + 1], y: samples[k + 2] }, origin, runtime, geometry);
    samples[k + 1] = at.x;
    samples[k + 2] = at.y;
    samples[k + 3] = headingInAlliance(samples[k + 3], origin, runtime, geometry);
  }
  return { ...plan, samples };
}

export function firstAutoPath(root: SetlistNode, lookups: AutoFrameLookups): PathProject | undefined {
  const pending = [root];
  const seen = new Set<SetlistNode>();
  const definitions = new Set<string>();
  while (pending.length > 0) {
    const node = pending.pop()!;
    if (seen.has(node)) continue;
    seen.add(node);
    if (node.kind === "composer") {
      const path = lookups.pathById(node.composerId);
      if (path && path.waypoints.length >= 2) return path;
    } else if (node.kind === "group" || node.kind === "check") pending.push(...[...innerNodes(node)].reverse());
    else if (node.kind === "setlist" && !definitions.has(node.setlistId)) {
      definitions.add(node.setlistId);
      const nested = lookups.setlistRoot(node.setlistId);
      if (nested) pending.push(nested);
    }
  }
  return undefined;
}

export function autoPreviewAlliance(root: SetlistNode, lookups: AutoFrameLookups): AuthoringAlliance {
  return firstAutoPath(root, lookups)?.origin ?? "blue";
}
