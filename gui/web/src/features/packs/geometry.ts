import type { Geom } from "./packStore";

/** axis-aligned extents in field coordinates, including circle radii. */
export function shapeBounds(geom: Geom): { min: [number, number]; max: [number, number] } | null {
  if (geom.kind === "circle") {
    const [x, y] = geom.centerM, r = geom.radiusM;
    if (![x, y, r].every(Number.isFinite) || r < 0) return null;
    return { min: [x - r, y - r], max: [x + r, y + r] };
  }
  const points = geom.kind === "rect" ? [geom.minM, geom.maxM] : geom.verticesM;
  if (!points.length) return null;
  const min: [number, number] = [Infinity, Infinity], max: [number, number] = [-Infinity, -Infinity];
  for (const [x, y] of points) {
    if (!Number.isFinite(x) || !Number.isFinite(y)) return null;
    min[0] = Math.min(min[0], x); min[1] = Math.min(min[1], y);
    max[0] = Math.max(max[0], x); max[1] = Math.max(max[1], y);
  }
  return { min, max };
}

export function snapPoint(fx: number, fy: number, opts: { gridM?: number; points?: [number, number][]; tolM: number }): [number, number] {
  let sx = fx, sy = fy;
  if (opts.gridM) { sx = Math.round(fx / opts.gridM) * opts.gridM; sy = Math.round(fy / opts.gridM) * opts.gridM; }
  if (opts.points) {
    let best: [number, number] | null = null, bestD = opts.tolM;
    for (const [px, py] of opts.points) {
      const d = Math.hypot(px - fx, py - fy);
      if (d <= bestD) { bestD = d; best = [px, py]; }
    }
    if (best) return best;
  }
  return [sx, sy];
}

export function pointInShape(geom: Geom, fx: number, fy: number): boolean {
  if (geom.kind === "rect") {
    return fx >= Math.min(geom.minM[0], geom.maxM[0]) && fx <= Math.max(geom.minM[0], geom.maxM[0])
      && fy >= Math.min(geom.minM[1], geom.maxM[1]) && fy <= Math.max(geom.minM[1], geom.maxM[1]);
  }
  if (geom.kind === "circle") return Math.hypot(fx - geom.centerM[0], fy - geom.centerM[1]) <= geom.radiusM;
  const v = geom.verticesM;
  let inside = false;
  for (let i = 0, j = v.length - 1; i < v.length; j = i++) {
    const [xi, yi] = v[i], [xj, yj] = v[j];
    if ((yi > fy) !== (yj > fy) && fx < ((xj - xi) * (fy - yi)) / (yj - yi) + xi) inside = !inside;
  }
  return inside;
}

export function shapeAnchorPoints(geom: Geom): [number, number][] {
  if (geom.kind === "rect") {
    const [x0, y0] = geom.minM, [x1, y1] = geom.maxM;
    return [[x0, y0], [x1, y0], [x1, y1], [x0, y1], [(x0 + x1) / 2, (y0 + y1) / 2]];
  }
  if (geom.kind === "circle") return [[geom.centerM[0], geom.centerM[1]]];
  return geom.verticesM.map((p) => [p[0], p[1]] as [number, number]);
}
