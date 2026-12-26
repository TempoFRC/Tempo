import { nameOf } from "../../vocabulary/names";
import type { AvoidZoneSpec } from "../../code/codegen";
import type { PathProject } from "../../workspace/projectStore";
import type { GamePack, Geom, PackShape } from "../packs/packStore";
import { pointInShape } from "../packs/geometry";
import { namedAreaBounds, resolvedPackShapes } from "../packs/resolveShapes";
import type { EventMarker, Heading, TerrainCrossing, Waypoint } from "./pathEditorStore";

const EPSILON = 1e-8;
/** command conditions that name a pack region (entered, exited, inside) or element (passed). */
const FIELD_CONDITIONS: ReadonlySet<string> = new Set(["entered", "exited", "inside", "passed"]);
const close = (a: number, b: number) => Math.abs(a - b) <= EPSILON;
const negate = (angle: number) => angle === 0 ? 0 : -angle;
type Point = readonly [number, number];
const samePoint = (a: Point, b: Point) => close(a[0], b[0]) && close(a[1], b[1]);

function sameGeometry(a: Geom, b: Geom): boolean {
  if (a.kind === "rect" && b.kind === "rect") return samePoint(a.minM, b.minM) && samePoint(a.maxM, b.maxM);
  if (a.kind === "circle" && b.kind === "circle") return samePoint(a.centerM, b.centerM) && close(a.radiusM, b.radiusM);
  if (a.kind === "circle" || b.kind === "circle") return false;
  const vertices = (geom: Exclude<Geom, { kind: "circle" }>): Point[] => {
    if (geom.kind === "rect") return [geom.minM, [geom.maxM[0], geom.minM[1]], geom.maxM, [geom.minM[0], geom.maxM[1]]];
    const points = geom.verticesM;
    return points.length > 1 && samePoint(points[0], points[points.length - 1]) ? points.slice(0, -1) : points;
  };
  const av = vertices(a), bv = vertices(b), count = av.length;
  if (count !== bv.length) return false;
  return bv.some((_, offset) => [1, -1].some((direction) =>
    av.every((point, index) => samePoint(point, bv[(offset + direction * index + count) % count]))));
}

function containsTarget(geom: Geom, x: number, y: number): boolean {
  if (pointInShape(geom, x, y)) return true;
  if (geom.kind !== "poly") return false;
  return geom.verticesM.some(([ax, ay], index, vertices) => {
    const [bx, by] = vertices[(index + 1) % vertices.length];
    const dx = bx - ax, dy = by - ay, lengthSquared = dx * dx + dy * dy;
    const at = lengthSquared === 0 ? 0 : Math.max(0, Math.min(1, ((x - ax) * dx + (y - ay) * dy) / lengthSquared));
    return Math.hypot(x - ax - at * dx, y - ay - at * dy) <= EPSILON;
  });
}

function fieldReflection(path: PathProject, pack?: GamePack | null) {
  const centerY = pack?.origin === "fieldCenter" ? 0 : pack?.fieldCenter?.[1] ?? (pack?.fieldWid ?? path.fieldWid) / 2;
  if (!Number.isFinite(centerY)) throw new Error("The field center must be finite before mirroring a path.");
  const y = (value: number) => 2 * centerY - value;
  const point = <T extends { x: number; y: number }>(value: T): T => ({ ...value, y: y(value.y) });
  const pair = ([x, value]: Point): [number, number] => [x, y(value)];
  const heading = (value: Heading): Heading => {
    if (value === "any") return value;
    return "fixedRad" in value ? { fixedRad: negate(value.fixedRad) } : { facePoint: point(value.facePoint) };
  };
  // a bias is a direction, so the reflection across y = centerY negates its angle; the reach stays.
  const waypoint = (value: Waypoint): Waypoint => ({ ...point(value), heading: heading(value.heading),
    ...(value.poseId === undefined ? {} : { poseId: null }),
    ...(value.bias === undefined ? {} : { bias: { ...value.bias, dirRad: negate(value.bias.dirRad) } }),
  });
  return { y, pair, waypoint };
}

/** reflect selected poses while preserving leg rules and path-wide geometry. */
export function mirrorWaypoints(path: PathProject, indices: readonly number[], pack?: GamePack | null): PathProject {
  const selected = new Set(indices.filter((index) => Number.isInteger(index) && index >= 0 && index < path.waypoints.length));
  if (selected.size === 0) return path;
  const reflection = fieldReflection(path, pack);
  return { ...path, thumb: null,
    waypoints: path.waypoints.map((waypoint, index) => selected.has(index) ? reflection.waypoint(waypoint) : waypoint),
  };
}

/** reflect authored coordinates across the same-alliance field centerline. */
export function mirrorPath(path: PathProject, pack?: GamePack | null): PathProject {
  const reflection = fieldReflection(path, pack);
  const { y, pair } = reflection;
  const shapes = pack ? resolvedPackShapes(pack) : [];
  const geometry = (value: Geom): Geom => {
    if (value.kind === "rect") return { kind: "rect", minM: [value.minM[0], y(value.maxM[1])], maxM: [value.maxM[0], y(value.minM[1])] };
    if (value.kind === "circle") return { ...value, centerM: pair(value.centerM) };
    return { kind: "poly", verticesM: value.verticesM.map(pair).reverse() };
  };
  const preferredNames = (id: string): string[] => {
    const paired = (pack?.shapes ?? []).flatMap((shape) => shape.id === id && shape.mirrorH
      ? [shape.mirrorH] : shape.mirrorH === id ? [shape.id] : []);
    return [...new Set([...paired, id, ...shapes.map((shape) => shape.id)])];
  };
  const requirePack = (id: string) => {
    if (!pack) throw new Error(`Load the game pack before mirroring '${id}'.`);
    return pack;
  };

  const counterpart = (id: string, sources: PackShape[], exactSet: boolean): string | undefined => {
    if (sources.length === 0) return undefined;
    const reflected = sources.map((shape) => ({ ...shape, geom: geometry(shape.geom) }));
    return preferredNames(id).find((name) => {
      const candidates = shapes.filter((shape) => shape.id === name && sources.some((source) => source.bucket === shape.bucket));
      if (exactSet && candidates.length !== reflected.length) return false;
      const available = [...candidates];
      return reflected.every((source) => {
        const index = available.findIndex((candidate) => candidate.bucket === source.bucket
          && candidate.alliance === source.alliance && candidate.region?.effect === source.region?.effect
          && sameGeometry(source.geom, candidate.geom));
        if (index < 0) return false;
        available.splice(index, 1);
        return true;
      });
    });
  };

  const crossing = (value: TerrainCrossing): TerrainCrossing => {
    requirePack(value.terrainId);
    const source = shapes.filter((shape) => shape.bucket === "terrain" && shape.id === value.terrainId
      && (!value.target || containsTarget(shape.geom, value.target.xM, value.target.yM)));
    if (!source.length) throw new Error(value.target
      ? `The crossing target is outside '${value.terrainId}'. Move it inside the terrain before mirroring.`
      : `Terrain '${value.terrainId}' is missing from the game pack.`);
    const terrainId = counterpart(value.terrainId, source, !value.target);
    if (!terrainId) throw new Error(`Terrain '${value.terrainId}' has no matching left/right copy. Add its mirrored terrain to the game pack before mirroring this path.`);
    if (!value.target) return { ...value, terrainId };
    const { poseId, usePoseHeading: _usePoseHeading, ...target } = value.target;
    return { ...value, terrainId, target: { ...target, yM: y(target.yM),
      ...(target.headingRad == null ? {} : { headingRad: negate(target.headingRad) }),
      ...(poseId === undefined ? {} : { poseId: null }),
    } };
  };

  const region = <T extends AvoidZoneSpec>(value: T): AvoidZoneSpec => {
    if (value.kind === "zone") {
      const loaded = requirePack(value.id);
      const bounds = namedAreaBounds(loaded, value.id);
      if (!bounds) throw new Error(`Zone '${value.id}' is missing from the game pack. Choose an existing zone before mirroring.`);
      const min: Point = [bounds.min[0], y(bounds.max[1])];
      const max: Point = [bounds.max[0], y(bounds.min[1])];
      const id = preferredNames(value.id).find((name) => {
        const candidate = namedAreaBounds(loaded, name);
        return candidate && samePoint(min, candidate.min) && samePoint(max, candidate.max);
      });
      return id ? { kind: "zone", id } : { kind: "rect", minX: min[0], minY: min[1], maxX: max[0], maxY: max[1] };
    }
    if (value.kind === "rect") return { ...value, minY: y(value.maxY), maxY: y(value.minY) };
    return { ...value, cy: y(value.cy) };
  };
  const keepIn = (value: Waypoint["keepIn"]): Waypoint["keepIn"] => {
    if (value == null) return value;
    if (value.kind === "near") {
      throw new Error(`${nameOf("zone.keepIn")} near '${value.id}' cannot be exported. Change it to a rectangle or an inside-zone rule before mirroring.`);
    }
    return region(value) as Waypoint["keepIn"];
  };
  const zoneRule = (id: string): string => {
    requirePack(id);
    const source = shapes.filter((shape) => shape.id === id);
    const mirrored = counterpart(id, source, true);
    if (!mirrored) throw new Error(`Field rule '${id}' has no matching left/right copy. Update the game pack or remove that rule before mirroring.`);
    return mirrored;
  };
  // a command's condition that watches a region or passes an element names it by id. Only an at
  // command runs on its condition; another phase keeps one it was given, which it follows where it can.
  const event = (value: EventMarker): EventMarker => {
    const condition = value.condition;
    if (!condition?.name || !FIELD_CONDITIONS.has(condition.kind)) return value;
    const used = value.phase === "at";
    if (used) requirePack(condition.name);
    const mirrored = pack ? counterpart(condition.name, shapes.filter((shape) => shape.id === condition.name), true) : undefined;
    if (!mirrored && used) throw new Error(`The command condition on '${condition.name}' has no matching left/right copy. Update the game pack or change that condition before mirroring.`);
    return mirrored ? { ...value, condition: { ...condition, name: mirrored } } : value;
  };
  return { ...path, thumb: null,
    waypoints: path.waypoints.map((waypoint) => ({ ...reflection.waypoint(waypoint),
      ...(waypoint.keepIn === undefined ? {} : { keepIn: keepIn(waypoint.keepIn) }),
      ...(waypoint.crossings === undefined ? {} : { crossings: waypoint.crossings.map(crossing) }),
      ...(waypoint.events === undefined ? {} : { events: waypoint.events.map(event) }),
    })),
    // a mirrored aim point is a different place, so it leaves its saved pose.
    ...(path.rotTargets === undefined ? {} : { rotTargets: path.rotTargets.map((target) => target.kind === "aim"
      ? { ...target, aimY: y(target.aimY), ...(target.poseId === undefined ? {} : { poseId: null }) }
      : target.kind === "angle" ? { ...target, rad: negate(target.rad) } : target) }),
    ...(path.avoidZones === undefined ? {} : { avoidZones: path.avoidZones.map(region) }),
    ...(path.disableZones === undefined ? {} : { disableZones: path.disableZones.map(zoneRule) }),
    ...(path.enableZones === undefined ? {} : { enableZones: path.enableZones.map(zoneRule) }),
  };
}
