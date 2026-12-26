import { IN_KEYS, metersFromInches } from "./units";
import { normalizePack, type Alliance, type Bucket, type GamePack, type Geom, type PackLinks, type PackShape } from "../packStore";
import { uid } from "../../paths/pathEditorStore";
import { parseDocument, type TomlTable } from "./tomlDocument";

/**
 * parse a Tempo game-pack v2 TOML document into an editable GamePack.
 *
 * this understands the exact dialect the pack tools speak (`[meta]`, `[field]`,
 * and `[[obstacles]]` / `[[terrain]]` / `[[regions]]` tables with string, number,
 * boolean, and (nested) array values), which covers everything `emitPackToml`
 * produces and the hand-authored packs shipped with Tempo. Errors are thrown as
 * plain-language messages meant to be shown directly to the user.
 */
export function parsePackToml(toml: string): GamePack {
  if (typeof toml !== "string" || !toml.trim()) {
    throw new Error("The pack file is empty. Paste or open a game-pack TOML file.");
  }
  const doc = parseDocument(toml);

  const meta = doc.tables.meta ?? {};
  const field = doc.tables.field ? metersFromInches(doc.tables.field, "[field]") : undefined;
  rejectUnknown(meta, META_KEYS, "[meta]");
  if (field) rejectUnknown(field, FIELD_KEYS, "[field]");
  if (!field) throw new Error("The pack is missing its [field] section (field lengthM and widthM).");

  if (meta.version !== undefined && meta.version !== 1) {
    throw new Error(`This editor understands game-pack version 1, but the file says version ${String(meta.version)}.`);
  }
  const name = typeof meta.name === "string" && meta.name.trim() ? meta.name : "Imported pack";
  const year = requireInt(meta.year ?? 2026, "The [meta] year");

  const fieldLen = requirePositive(field.lengthM, "The field lengthM (field length in meters)");
  const fieldWid = requirePositive(field.widthM, "The field widthM (field width in meters)");
  const origin = field.origin ?? "alwaysBlue";
  if (origin !== "alwaysBlue" && origin !== "fieldCenter") {
    throw new Error(`The field origin must be "alwaysBlue" or "fieldCenter" (the file says ${JSON.stringify(origin)}).`);
  }
  const symmetry = field.symmetry ?? "rotational";
  if (symmetry !== "rotational" && symmetry !== "mirror" && symmetry !== "none") {
    throw new Error(`The field symmetry must be "rotational", "mirror", or "none" (the file says ${JSON.stringify(symmetry)}).`);
  }
  const fieldCenter = field.fieldCenterM === undefined ? undefined : requirePair(field.fieldCenterM, "The field fieldCenterM");

  const links: PackLinks = {};
  if (typeof meta.fieldImage === "string" && meta.fieldImage.trim()) links.fieldImage = meta.fieldImage.trim();
  if (meta.fieldImageCorners !== undefined) {
    const c = meta.fieldImageCorners;
    if (!Array.isArray(c) || c.length !== 4 || c.some((v) => typeof v !== "number" || !Number.isFinite(v))) {
      throw new Error('The [meta] fieldImageCorners must be four numbers: [left, top, right, bottom] in image pixels.');
    }
    links.fieldImageCorners = [c[0], c[1], c[2], c[3]] as [number, number, number, number];
  }

  const shapes: PackShape[] = [
    ...doc.arrays.obstacles.map((t, i) => tableToShape(t, "obstacle", i)),
    ...doc.arrays.terrain.map((t, i) => tableToShape(t, "terrain", i)),
    ...doc.arrays.regions.map((t, i) => tableToShape(t, "region", i)),
  ];
  const identity = (shape: PackShape, id: string) => JSON.stringify([shape.bucket, shape.alliance, id]);
  const names = new Set(shapes.map((shape) => identity(shape, shape.id)));
  for (const shape of shapes) {
    if (shape.mirrorH === undefined) continue;
    const key = identity(shape, shape.mirrorH);
    if (names.has(key)) throw new Error(`The ${shape.bucket} "${shape.id}" has mirrorH = "${shape.mirrorH}", but that id already exists on the ${shape.alliance} alliance.`);
    names.add(key);
  }

  const now = Date.now();
  return normalizePack({
    id: uid("pack"), name, year, version: 1,
    fieldLen, fieldWid, origin, symmetry, fieldCenter,
    ...(Object.keys(links).length ? { links } : {}),
    shapes, createdAt: now, updatedAt: now,
  });
}

// shape tables

const BUCKET_LABEL: Record<Bucket, string> = { obstacle: "obstacle", terrain: "terrain patch", region: "region" };

function tableToShape(raw: TomlTable, bucket: Bucket, index: number): PackShape {
  const t = metersFromInches(raw, `${BUCKET_LABEL[bucket]} ${index + 1}`);
  const label = t.id && typeof t.id === "string" ? `The ${BUCKET_LABEL[bucket]} "${t.id}"` : `${capitalize(BUCKET_LABEL[bucket])} #${index + 1}`;
  if (typeof t.id !== "string" || !t.id.trim()) {
    throw new Error(`${label} needs an id (a short name like "hub").`);
  }
  rejectUnknown(t, bucket === "terrain" ? TERRAIN_KEYS : SHAPE_KEYS, label);
  const geom = tableToGeom(t, label);
  const alliance = (t.alliance ?? "blue") as Alliance;
  if (alliance !== "blue" && alliance !== "red" && alliance !== "neutral") {
    throw new Error(`${label} has alliance ${JSON.stringify(t.alliance)}; it must be "blue", "red", or "neutral".`);
  }
  if (t.mirror !== undefined && typeof t.mirror !== "boolean") {
    throw new Error(`${label} has mirror = ${JSON.stringify(t.mirror)}; mirror must be true or false.`);
  }
  const shape: PackShape = { id: t.id, bucket, alliance, geom };
  if (t.mirror === false) shape.mirror = false;
  if (t.mirrorH !== undefined) {
    if (typeof t.mirrorH !== "string" || !t.mirrorH.trim() || t.mirrorH === t.id) {
      throw new Error(`${label}: mirrorH must name a non-empty, different id.`);
    }
    shape.mirrorH = t.mirrorH;
  }
  if (t.effect !== undefined) {
    if (bucket !== "region") throw new Error(`${label} has an effect, but only regions can have one.`);
    if (t.effect !== "avoid") throw new Error(`${label} has effect ${JSON.stringify(t.effect)}; the only supported effect is "avoid".`);
    shape.region = { effect: "avoid" };
  }
  if (t.enabled !== undefined) {
    if (bucket !== "region") throw new Error(`${label} has enabled, but only regions can have an enabled setting.`);
    if (typeof t.enabled !== "boolean") throw new Error(`${label} has enabled = ${JSON.stringify(t.enabled)}; enabled must be true or false.`);
    shape.region = { ...shape.region, enabled: t.enabled };
  }
  return shape;
}

function tableToGeom(t: TomlTable, label: string): Geom {
  // the core reads `type` as another spelling of `shape`.
  if (t.shape !== undefined && t.type !== undefined) throw new Error(`${label} gives both shape and type, which are the same key. Keep shape.`);
  const kind = t.shape ?? t.type;
  if (kind === "rectangle" || kind === "cRectangle") {
    // two names for the same box, so the file says which pair of numbers it is
    // written in. Mixing them would mean guessing which the author meant.
    const centered = kind === "cRectangle";
    if (centered && (t.minM !== undefined || t.maxM !== undefined)) {
      throw new Error(`${label} is a cRectangle, placed by centerM with lengthM and widthM. minM and maxM belong to a rectangle.`);
    }
    if (!centered && (t.lengthM !== undefined || t.widthM !== undefined)) {
      throw new Error(`${label} is a rectangle, placed by minM and maxM. lengthM and widthM belong to a cRectangle.`);
    }
    const rotationDeg = requireRotation(t, label);
    if (centered) {
      const centerM = requirePair(t.centerM, `${label}'s centerM`);
      const lengthM = requirePositive(t.lengthM, `${label}'s lengthM`);
      const widthM = requirePositive(t.widthM, `${label}'s widthM`);
      const minM: [number, number] = [centerM[0] - lengthM / 2, centerM[1] - widthM / 2];
      const maxM: [number, number] = [centerM[0] + lengthM / 2, centerM[1] + widthM / 2];
      const authored = { as: "cRect" as const, centerM, lengthM, widthM, rotationDeg };
      if (rotationDeg === 0) return { kind: "rect", minM, maxM, authored };
      const corners: [number, number][] = [
        [minM[0], minM[1]], [maxM[0], minM[1]], [maxM[0], maxM[1]], [minM[0], maxM[1]],
      ];
      return { kind: "poly", verticesM: rotateAbout(corners, centerM, rotationDeg), authored };
    }
    const minM = requirePair(t.minM, `${label}'s minM corner`);
    const maxM = requirePair(t.maxM, `${label}'s maxM corner`);
    // Represent a rotated rectangle by its corners; the rect form is axis-aligned.
    if (rotationDeg === 0) return { kind: "rect", minM, maxM };
    const corners: [number, number][] = [
      [minM[0], minM[1]], [maxM[0], minM[1]], [maxM[0], maxM[1]], [minM[0], maxM[1]],
    ];
    const pivot: [number, number] = [(minM[0] + maxM[0]) / 2, (minM[1] + maxM[1]) / 2];
    return {
      kind: "poly",
      verticesM: rotateAbout(corners, pivot, rotationDeg),
      authored: { as: "rect", minM, maxM, rotationDeg },
    };
  }
  if (kind === "circle") {
    if (t.rotationDeg !== undefined && t.rotationDeg !== 0) {
      throw new Error(`${label} is a circle, which looks the same at every angle. Remove rotationDeg or use a polygon.`);
    }
    return {
      kind: "circle",
      centerM: requirePair(t.centerM, `${label}'s centerM`),
      radiusM: requirePositive(t.radiusM, `${label}'s radiusM`),
    };
  }
  if (kind === "polygon") {
    if (t.sides !== undefined) {
      if (t.verticesM !== undefined) {
        throw new Error(`${label} gives both sides and verticesM; a polygon is one or the other.`);
      }
      return regularPolygon(t, label);
    }
    if (!Array.isArray(t.verticesM) || t.verticesM.length === 0) {
      throw new Error(`${label} is a polygon but has no verticesM list of [x, y] points.`);
    }
    const verticesM = t.verticesM.map((p, i) => requirePair(p, `${label}'s verticesM point #${i + 1}`));
    const rotationDeg = requireRotation(t, label);
    if (rotationDeg === 0) return { kind: "poly", verticesM };
    return {
      kind: "poly",
      verticesM: rotateAbout(verticesM, extentCenter(verticesM), rotationDeg),
      authored: { as: "poly", verticesM, rotationDeg },
    };
  }
  if (kind === undefined) throw new Error(`${label} is missing its shape ("rectangle", "circle", or "polygon").`);
  throw new Error(`${label} has shape ${JSON.stringify(kind)}; it must be "rectangle", "circle", or "polygon".`);
}

function requirePair(v: unknown, what: string): [number, number] {
  if (!Array.isArray(v) || v.length !== 2 || typeof v[0] !== "number" || typeof v[1] !== "number"
    || !Number.isFinite(v[0]) || !Number.isFinite(v[1])) {
    throw new Error(`${what} must be an [x, y] pair of numbers in meters.`);
  }
  return [v[0], v[1]];
}

function requirePositive(v: unknown, what: string): number {
  if (typeof v !== "number" || !Number.isFinite(v) || v <= 0) {
    throw new Error(`${what} must be a number greater than zero.`);
  }
  return v;
}

function requireInt(v: unknown, what: string): number {
  if (typeof v !== "number" || !Number.isInteger(v)) throw new Error(`${what} must be a whole number.`);
  return v;
}

function capitalize(s: string): string { return s.charAt(0).toUpperCase() + s.slice(1); }

// TOML subset reader

/**
 * derive polygon vertices from an inscribed circle, matching regular_polygon in
 * rust/core/src/field.rs. Drawing, hit-testing, and mirroring use the vertices;
 * authored metadata preserves the construction circle and save syntax.
 */
function regularPolygon(t: Record<string, unknown>, label: string): Geom {
  const sides = t.sides;
  if (typeof sides !== "number" || !Number.isInteger(sides) || sides < 3 || sides > 64) {
    throw new Error(`${label} has sides ${JSON.stringify(sides)}; it must be a whole number from 3 to 64.`);
  }
  const centerM = requirePair(t.centerM, `${label}'s centerM`);
  const diameterM = t.diameterM;
  if (typeof diameterM !== "number" || !Number.isFinite(diameterM) || diameterM <= 0) {
    throw new Error(`${label} needs a diameterM greater than zero (the circle its edges touch).`);
  }
  const rotationDeg = t.rotationDeg === undefined ? 0 : t.rotationDeg;
  if (typeof rotationDeg !== "number" || !Number.isFinite(rotationDeg)) {
    throw new Error(`${label} has a rotationDeg that is not a number.`);
  }
  return { kind: "poly", verticesM: regularVertices(sides, centerM, diameterM, rotationDeg),
           authored: { as: "regular", sides, centerM, diameterM, rotationDeg } };
}

/** corners of a regular polygon whose edges touch a circle `diameterM` across.
 *  rotation 0 puts a vertex straight up; rotation grows counter-clockwise. */
export function regularVertices(
  sides: number, centerM: [number, number], diameterM: number, rotationDeg: number,
): [number, number][] {
  // the authored circle touches the edge midpoints, so the corners stand
  // further out than its radius by exactly 1/cos(pi/n).
  const circumradius = (diameterM / 2) / Math.cos(Math.PI / sides);
  const first = Math.PI / 2 + (rotationDeg * Math.PI) / 180;
  return Array.from({ length: sides }, (_, i) => {
    const a = first + (2 * Math.PI * i) / sides;
    return [centerM[0] + circumradius * Math.cos(a), centerM[1] + circumradius * Math.sin(a)] as [number, number];
  });
}

/** degrees of turn a shape asked for, defaulting to none. */
function requireRotation(t: Record<string, unknown>, label: string): number {
  const r = t.rotationDeg;
  if (r === undefined) return 0;
  if (typeof r !== "number" || !Number.isFinite(r)) {
    throw new Error(`${label} has a rotationDeg that is not a number.`);
  }
  return r;
}

/** turn points about a pivot, counter-clockwise on a +Y-up field. Matches
 *  rotate_about in rust/core/src/field.rs. */
export function rotateAbout(
  points: [number, number][], pivot: [number, number], deg: number,
): [number, number][] {
  const a = (deg * Math.PI) / 180;
  const c = Math.cos(a), s = Math.sin(a);
  return points.map(([x, y]) => {
    const dx = x - pivot[0], dy = y - pivot[1];
    return [pivot[0] + dx * c - dy * s, pivot[1] + dx * s + dy * c] as [number, number];
  });
}

/** rotation pivot at the center of the outline's bounds, matching extent_center in the core. */
export function extentCenter(points: [number, number][]): [number, number] {
  const xs = points.map((p) => p[0]), ys = points.map((p) => p[1]);
  return [(Math.min(...xs) + Math.max(...xs)) / 2, (Math.min(...ys) + Math.max(...ys)) / 2];
}

/** editor-only [meta] keys. They help a person author the pack and never reach
 *  the core, which rejects keys it does not know; packTomlForCore drops them. */
export const EDITOR_META_KEYS = ["fieldImage", "fieldImageCorners"];

/** keys each table may carry, matching the core's deny_unknown_fields lists
 *  (see the Raw* structs in rust/core/src/field.rs). */
const META_KEYS = ["name", "year", "version", "schemaVersion", "tempoVersion", ...EDITOR_META_KEYS];
const FIELD_KEYS = ["lengthM", "widthM", "origin", "symmetry", "fieldCenterM", "lengthIn", "widthIn", "fieldCenterIn"];
const SHAPE_KEYS = [
  "id", "shape", "type", "minM", "maxM", "verticesM", "centerM", "radiusM",
  "sides", "diameterM", "rotationDeg", "lengthM", "widthM", "alliance", "mirror", "mirrorH", "note", "effect", "enabled",
  ...IN_KEYS,
];
/** `[[terrain]]` keys the core loads and ignores (IGNORED_TERRAIN_KEYS in rust/core/src/field.rs). */
const IGNORED_TERRAIN_KEYS = ["crossHeadingRad", "crossToleranceRad", "rampUpM", "flatM", "rampDownM", "heightM", "maxCrossSpeedMps", "crossable"];
const TERRAIN_KEYS = [...SHAPE_KEYS, ...IGNORED_TERRAIN_KEYS];

/**
 * refuse a key the core would refuse. `rotateDeg` for `rotationDeg`, ignored
 * here, draws an unturned shape and calls the pack valid, leaving the mistake
 * to surface as a load error from the planner.
 */
function rejectUnknown(t: TomlTable, allowed: string[], label: string): void {
  for (const key of Object.keys(t)) {
    if (allowed.includes(key)) continue;
    const near = nearestKey(key, allowed);
    throw new Error(
      `${label} has an unknown key "${key}"` +
        (near ? `; did you mean "${near}"?` : `. Valid keys: ${allowed.join(", ")}.`),
    );
  }
}


/** the valid key sharing the longest opening with a mistyped one, so a near
 *  miss is named instead of leaving the author to diff two lists. */
function nearestKey(typo: string, allowed: string[]): string | null {
  const lower = typo.toLowerCase();
  let best: string | null = null;
  let bestLen = 2;   // two letters in common is a coincidence, not a hint
  for (const key of allowed) {
    const k = key.toLowerCase();
    let i = 0;
    while (i < k.length && i < lower.length && k[i] === lower[i]) i++;
    if (i > bestLen) { bestLen = i; best = key; }
  }
  return best;
}
