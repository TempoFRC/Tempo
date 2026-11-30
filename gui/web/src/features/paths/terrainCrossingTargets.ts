import { resolvedPackShapes } from "../packs/resolveShapes";
import { pointInShape } from "../packs/geometry";
import type { CrossingTarget } from "./pathEditorStore";
import type { GamePack, Geom } from "../packs/packStore";
import type { WaypointPose } from "../poses/poseStore";

type Point = { x: number; y: number };

/** copies whose distances from the leg differ by less than this are equally near. */
const TIE_M = 1e-9;

function terrainGeometries(pack: GamePack, terrainId: string): Geom[] {
  return resolvedPackShapes(pack)
    .filter((shape) => shape.bucket === "terrain" && shape.id === terrainId)
    .map((shape) => shape.geom);
}

export function targetInsideTerrain(pack: GamePack, terrainId: string, target: CrossingTarget): boolean {
  return terrainGeometries(pack, terrainId).some((geom) => pointInShape(geom, target.xM, target.yM));
}

export function eligibleCrossingPoses(pack: GamePack, terrainId: string, poses: WaypointPose[]): WaypointPose[] {
  const geometries = terrainGeometries(pack, terrainId);
  return poses.filter((pose) => geometries.some((geom) => pointInShape(geom, pose.x, pose.y)));
}

function vertices(geom: Exclude<Geom, { kind: "circle" }>): [number, number][] {
  if (geom.kind === "poly") return geom.verticesM;
  const [x0, y0] = geom.minM, [x1, y1] = geom.maxM;
  return [[x0, y0], [x1, y0], [x1, y1], [x0, y1]];
}

/** parameter in [0, 1] of the point on segment a->b nearest p. */
function projection(a: Point, b: Point, px: number, py: number): number {
  const dx = b.x - a.x, dy = b.y - a.y, len2 = dx * dx + dy * dy;
  return len2 <= 1e-12 ? 0 : Math.min(1, Math.max(0, ((px - a.x) * dx + (py - a.y) * dy) / len2));
}

function pointSegmentDistance(a: Point, b: Point, px: number, py: number): number {
  const t = projection(a, b, px, py);
  return Math.hypot(a.x + (b.x - a.x) * t - px, a.y + (b.y - a.y) * t - py);
}

function segmentsIntersect(a: Point, b: Point, c: Point, d: Point): boolean {
  const side = (p: Point, q: Point, r: Point) => Math.sign((q.x - p.x) * (r.y - p.y) - (q.y - p.y) * (r.x - p.x));
  return side(a, b, c) !== side(a, b, d) && side(c, d, a) !== side(c, d, b);
}

function crossesShape(a: Point, b: Point, geom: Geom): boolean {
  if (geom.kind === "circle") return pointSegmentDistance(a, b, geom.centerM[0], geom.centerM[1]) <= geom.radiusM;
  if (pointInShape(geom, a.x, a.y) || pointInShape(geom, b.x, b.y)) return true;
  const v = vertices(geom);
  for (let i = 0, j = v.length - 1; i < v.length; j = i++) {
    if (segmentsIntersect(a, b, { x: v[j][0], y: v[j][1] }, { x: v[i][0], y: v[i][1] })) return true;
  }
  return false;
}

/** the shape's boundary point nearest p, or p when p lies inside a rectangle or circle. */
function clampToShape(geom: Geom, px: number, py: number): [number, number] {
  if (geom.kind === "circle") {
    const [cx, cy] = geom.centerM, d = Math.hypot(px - cx, py - cy);
    return d <= geom.radiusM || d <= 1e-9 ? [px, py] : [cx + (px - cx) / d * geom.radiusM, cy + (py - cy) / d * geom.radiusM];
  }
  if (geom.kind === "rect") {
    const clamp = (value: number, lo: number, hi: number) => Math.min(Math.max(value, Math.min(lo, hi)), Math.max(lo, hi));
    return [clamp(px, geom.minM[0], geom.maxM[0]), clamp(py, geom.minM[1], geom.maxM[1])];
  }
  const v = geom.verticesM;
  let best: [number, number] = v[0], bestD = Infinity;
  for (let i = 0; i < v.length; i++) {
    const a = { x: v[i][0], y: v[i][1] }, b = { x: v[(i + 1) % v.length][0], y: v[(i + 1) % v.length][1] };
    const t = projection(a, b, px, py), qx = a.x + (b.x - a.x) * t, qy = a.y + (b.y - a.y) * t;
    const d = Math.hypot(qx - px, qy - py);
    if (d < bestD) { bestD = d; best = [qx, qy]; }
  }
  return best;
}

/**
 * distance from segment a->b to a shape: 0 when the segment passes through it,
 * otherwise from the segment to the shape's point nearest the segment's point
 * closest to the shape's centroid. The replanner's `leg_shape_distance` ranks
 * same-id copies with this measure.
 */
function segmentShapeDistance(a: Point, b: Point, geom: Geom): number {
  if (crossesShape(a, b, geom)) return 0;
  const [cx, cy] = centroid(geom), t = projection(a, b, cx, cy);
  const [qx, qy] = clampToShape(geom, a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t);
  return pointSegmentDistance(a, b, qx, qy);
}

function centroid(geom: Geom): [number, number] {
  if (geom.kind === "rect") return [(geom.minM[0] + geom.maxM[0]) / 2, (geom.minM[1] + geom.maxM[1]) / 2];
  if (geom.kind === "circle") return geom.centerM;
  return geom.verticesM.reduce(([x, y], [vx, vy]) => [x + vx / geom.verticesM.length, y + vy / geom.verticesM.length], [0, 0]);
}

/**
 * the terrain's copies (symmetry copies included) ordered by how the straight
 * leg from->to meets them: distance from the leg first, 0 when the leg passes
 * through, then the centroid's position along the leg.
 */
function copiesAlongLeg(pack: GamePack, terrainId: string, from: Point, to: Point): { geom: Geom; distanceM: number }[] {
  return terrainGeometries(pack, terrainId).map((geom) => {
    const [cx, cy] = centroid(geom);
    return { geom, distanceM: segmentShapeDistance(from, to, geom), along: projection(from, to, cx, cy) };
  }).sort((a, b) => (Math.abs(a.distanceM - b.distanceM) > TIE_M ? a.distanceM - b.distanceM : 0) || a.along - b.along);
}

/** the center of the terrain copy the leg from->to crosses, when that center lies on the terrain. */
export function terrainCenter(pack: GamePack, terrainId: string, from: Point, to: Point): CrossingTarget | undefined {
  const geom = copiesAlongLeg(pack, terrainId, from, to)[0]?.geom;
  if (!geom) return undefined;
  const [xM, yM] = centroid(geom);
  return pointInShape(geom, xM, yM) ? { xM, yM } : undefined;
}

/** whether the target lies on a copy farther from the leg from->to than the copy the leg crosses. */
export function targetOnFartherCopy(pack: GamePack, terrainId: string, target: CrossingTarget, from: Point, to: Point): boolean {
  const copies = copiesAlongLeg(pack, terrainId, from, to);
  const holder = copies.find((copy) => pointInShape(copy.geom, target.xM, target.yM));
  return !!holder && holder.distanceM > copies[0].distanceM + TIE_M;
}
