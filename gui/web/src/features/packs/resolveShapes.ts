import type { GamePack, Geom, PackShape } from "./packStore";
import { shapeBounds } from "./geometry";

type PackGeometry = Pick<GamePack, "origin" | "fieldCenter" | "fieldLen" | "fieldWid" | "symmetry" | "shapes">;

function fieldCenter(pack: PackGeometry): [number, number] {
  return pack.origin === "fieldCenter" ? [0, 0] : pack.fieldCenter ?? [pack.fieldLen / 2, pack.fieldWid / 2];
}

function transformGeom(g: Geom, point: (p: [number, number]) => [number, number], reflection: boolean): Geom {
  if (g.kind === "rect") {
    const a = point(g.minM), b = point(g.maxM);
    return { kind: "rect", minM: [Math.min(a[0], b[0]), Math.min(a[1], b[1])], maxM: [Math.max(a[0], b[0]), Math.max(a[1], b[1])] };
  }
  if (g.kind === "circle") return { kind: "circle", centerM: point(g.centerM), radiusM: g.radiusM };
  const verticesM = g.verticesM.map(point);
  if (reflection) verticesM.reverse();
  return { kind: "poly", verticesM };
}

type Resolved = { origin: PackGeometry["origin"]; cx: number; cy: number; symmetry: PackGeometry["symmetry"]; shapes: PackShape[] };
const resolvedCache = new WeakMap<PackShape[], Resolved>();

/** expand mirrorH before alliance symmetry, retaining the core's IDs and explicit red geometry.
 *  pack.shapes remains authored-only for TOML export. Resolved shapes are identified by bucket, alliance and ID.
 *  The list is memoized on the authored shapes array (stable through the pack view cache) and the
 *  field geometry, and returned as a fresh array so callers may reorder it. */
export function resolvedPackShapes(pack: PackGeometry): PackShape[] {
  const [cx, cy] = fieldCenter(pack);
  const hit = resolvedCache.get(pack.shapes);
  if (hit && hit.origin === pack.origin && hit.cx === cx && hit.cy === cy && hit.symmetry === pack.symmetry) return hit.shapes.slice();
  const shapes = resolveShapes(pack, cx, cy);
  resolvedCache.set(pack.shapes, { origin: pack.origin, cx, cy, symmetry: pack.symmetry, shapes });
  return shapes.slice();
}

function resolveShapes(pack: PackGeometry, cx: number, cy: number): PackShape[] {
  const authored: PackShape[] = [];
  for (const shape of pack.shapes) {
    authored.push(shape);
    if (shape.mirrorH !== undefined) {
      authored.push({ ...shape, id: shape.mirrorH, mirrorH: undefined,
        geom: transformGeom(shape.geom, ([x, y]) => [x, 2 * cy - y], true) });
    }
  }
  if (pack.symmetry === "none") return authored;
  const out = [...authored];
  const names = new Set(authored.map((shape) => JSON.stringify([shape.bucket, shape.alliance, shape.id])));
  for (const shape of authored) {
    if (shape.alliance !== "blue" || shape.mirror === false || names.has(JSON.stringify([shape.bucket, "red", shape.id]))) continue;
    out.push({
      ...shape,
      alliance: "red",
      geom: transformGeom(shape.geom, ([x, y]) => [2 * cx - x, pack.symmetry === "mirror" ? y : 2 * cy - y], pack.symmetry === "mirror"),
    });
  }
  return out;
}

/** named keep-in areas use the core's first-match bucket order and rectangular bounds. */
export function namedAreaBounds(pack: PackGeometry, id: string) {
  const shapes = resolvedPackShapes(pack).filter((shape) => shape.id === id);
  const rank = (shape: PackShape) => shape.bucket === "obstacle" ? 0 : shape.bucket === "terrain" ? 1 : shape.region?.effect === "avoid" ? 3 : 2;
  shapes.sort((a, b) => rank(a) - rank(b));
  return shapes[0] ? shapeBounds(shapes[0].geom) : null;
}
