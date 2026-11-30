import { fieldImageSourceIssue, type GamePack, type PackShape, type PaintCell } from "../packStore";

type Rect = { minM: [number, number]; maxM: [number, number] };

/** expand a depth-1 paint layer to leaf rects, then greedily merge along rows. */
export function mergePaintToRects(paint: { cellM: number; cells: PaintCell[] }): Rect[] {
  const c = paint.cellM;
  const leaves: Rect[] = [];
  for (const cell of paint.cells) {
    const x0 = cell.ix * c, y0 = cell.iy * c;
    if (!cell.sub) { leaves.push({ minM: [x0, y0], maxM: [x0 + c, y0 + c] }); continue; }
    const h = c / 2;
    const quads: Rect[] = [
      { minM: [x0, y0], maxM: [x0 + h, y0 + h] },         // 0 lower-left
      { minM: [x0 + h, y0], maxM: [x0 + c, y0 + h] },     // 1 lower-right
      { minM: [x0, y0 + h], maxM: [x0 + h, y0 + c] },     // 2 upper-left
      { minM: [x0 + h, y0 + h], maxM: [x0 + c, y0 + c] }, // 3 upper-right
    ];
    cell.sub.forEach((on, q) => { if (on) leaves.push(quads[q]); });
  }
  // greedy horizontal merge: sort by (y0, x0), join leaves sharing y-range with touching x
  leaves.sort((a, b) => a.minM[1] - b.minM[1] || a.minM[0] - b.minM[0]);
  const out: Rect[] = [];
  for (const r of leaves) {
    const last = out[out.length - 1];
    if (last && last.minM[1] === r.minM[1] && last.maxM[1] === r.maxM[1] && Math.abs(last.maxM[0] - r.minM[0]) < 1e-9) {
      last.maxM[0] = r.maxM[0];
    } else {
      out.push({ minM: [r.minM[0], r.minM[1]], maxM: [r.maxM[0], r.maxM[1]] });
    }
  }
  return out;
}

function finite(value: unknown, label: string): number {
  if (typeof value !== "number" || !Number.isFinite(value)) throw new Error(`${label} must be a finite number.`);
  return value;
}

function pairValue(value: unknown, label: string): [number, number] {
  if (!Array.isArray(value) || value.length !== 2) throw new Error(`${label} must be a coordinate pair.`);
  return [finite(value[0], `${label}[0]`), finite(value[1], `${label}[1]`)];
}

function assertPackEmissionSafe(pack: GamePack): void {
  if (typeof pack.id !== "string" || typeof pack.name !== "string") throw new Error("Pack id and name must be strings.");
  finite(pack.year, "Pack year");
  if (pack.version !== 1) throw new Error("Pack version must be 1.");
  finite(pack.fieldLen, "Pack fieldLen");
  finite(pack.fieldWid, "Pack fieldWid");
  if (pack.origin !== "alwaysBlue" && pack.origin !== "fieldCenter") throw new Error("Pack origin is unsupported.");
  if (pack.symmetry !== "rotational" && pack.symmetry !== "mirror" && pack.symmetry !== "none") {
    throw new Error("Pack symmetry is unsupported.");
  }
  if (pack.fieldCenter !== undefined) pairValue(pack.fieldCenter, "Pack fieldCenter");
  finite(pack.createdAt, "Pack createdAt");
  finite(pack.updatedAt, "Pack updatedAt");

  if (!Array.isArray(pack.shapes)) throw new Error("Pack shapes must be an array.");
  pack.shapes.forEach((shape, index) => {
    const label = `Pack shape ${index}`;
    if (!shape || typeof shape !== "object" || typeof shape.id !== "string") throw new Error(`${label} is invalid.`);
    if (shape.bucket !== "obstacle" && shape.bucket !== "terrain" && shape.bucket !== "region") {
      throw new Error(`${label}.bucket is unsupported.`);
    }
    if (shape.alliance !== "blue" && shape.alliance !== "red" && shape.alliance !== "neutral") {
      throw new Error(`${label}.alliance is unsupported.`);
    }
    if (shape.mirror !== undefined && typeof shape.mirror !== "boolean") throw new Error(`${label}.mirror must be boolean.`);
    if (shape.mirrorH !== undefined && (typeof shape.mirrorH !== "string" || !shape.mirrorH.trim() || shape.mirrorH === shape.id)) {
      throw new Error(`${label}.mirrorH must name a non-empty, different id.`);
    }
    if (!shape.geom || typeof shape.geom !== "object") throw new Error(`${label}.geom is invalid.`);
    if (shape.geom.kind === "rect") {
      pairValue(shape.geom.minM, `${label}.geom.minM`);
      pairValue(shape.geom.maxM, `${label}.geom.maxM`);
    } else if (shape.geom.kind === "circle") {
      pairValue(shape.geom.centerM, `${label}.geom.centerM`);
      finite(shape.geom.radiusM, `${label}.geom.radiusM`);
    } else if (shape.geom.kind === "poly") {
      if (!Array.isArray(shape.geom.verticesM)) throw new Error(`${label}.geom.verticesM must be an array.`);
      shape.geom.verticesM.forEach((point, pointIndex) => pairValue(point, `${label}.geom.verticesM[${pointIndex}]`));
    } else {
      throw new Error(`${label}.geom.kind is unsupported.`);
    }
    if (shape.region !== undefined) {
      if (!shape.region || typeof shape.region !== "object" || shape.bucket !== "region") {
        throw new Error(`${label}.region is only valid for region shapes.`);
      }
      if (shape.region.effect !== undefined && shape.region.effect !== "avoid") {
        throw new Error(`${label}.region.effect is unsupported.`);
      }
      if (shape.region.enabled !== undefined && typeof shape.region.enabled !== "boolean") {
        throw new Error(`${label}.region.enabled must be boolean.`);
      }
    }
  });

  if (pack.paint !== undefined) {
    finite(pack.paint.cellM, "Pack paint.cellM");
    if (!Array.isArray(pack.paint.cells)) throw new Error("Pack paint.cells must be an array.");
    pack.paint.cells.forEach((cell, index) => {
      if (!Number.isInteger(cell.ix) || !Number.isInteger(cell.iy)) throw new Error(`Pack paint cell ${index} coordinates must be integers.`);
      if (cell.sub !== undefined && (!Array.isArray(cell.sub) || cell.sub.length !== 4 || cell.sub.some((value) => typeof value !== "boolean"))) {
        throw new Error(`Pack paint cell ${index}.sub must contain four booleans.`);
      }
    });
  }

  if (pack.fieldImage !== undefined && pack.fieldImage !== null) {
    const issue = fieldImageSourceIssue(pack.fieldImage.dataUrl);
    if (issue) throw new Error(issue);
    if (!pack.fieldImage.align || typeof pack.fieldImage.align !== "object") throw new Error("Pack fieldImage.align is invalid.");
    pairValue(pack.fieldImage.align.p0, "Pack fieldImage.align.p0");
    pairValue(pack.fieldImage.align.p1, "Pack fieldImage.align.p1");
    if (pack.fieldImage.opacity !== undefined) {
      const opacity = finite(pack.fieldImage.opacity, "Pack fieldImage.opacity");
      if (opacity < 0 || opacity > 1) throw new Error("Pack fieldImage.opacity must be between 0 and 1.");
    }
    if (pack.fieldImage.locked !== undefined && typeof pack.fieldImage.locked !== "boolean") {
      throw new Error("Pack fieldImage.locked must be boolean.");
    }
  }
}

const n = (v: number) => String(finite(v, "TOML number"));
const esc = (s: string) => s.replace(/[\\"\u0000-\u001f\u007f]/g, (character) => {
  if (character === "\\") return "\\\\";
  if (character === '"') return '\\"';
  if (character === "\b") return "\\b";
  if (character === "\t") return "\\t";
  if (character === "\n") return "\\n";
  if (character === "\f") return "\\f";
  if (character === "\r") return "\\r";
  return `\\u${character.charCodeAt(0).toString(16).padStart(4, "0")}`;
});
const pair = (p: [number, number]) => `[${n(p[0])}, ${n(p[1])}]`;

function shapeGeomToml(s: PackShape): string {
  const g = s.geom;
  if (g.kind === "rect") {
    // A box placed by its centre goes back out that way; converting it to
    // corners would delete the two numbers the author adjusts.
    const a = g.authored;
    if (a) return `shape = "cRectangle"\ncenterM = ${pair(a.centerM)}\nlengthM = ${n(a.lengthM)}\nwidthM = ${n(a.widthM)}\n`;
    return `shape = "rectangle"\nminM = ${pair(g.minM)}\nmaxM = ${pair(g.maxM)}\n`;
  }
  if (g.kind === "circle") return `shape = "circle"\ncenterM = ${pair(g.centerM)}\nradiusM = ${n(g.radiusM)}\n`;
  // g.kind === "poly". A polygon written as a regular one goes back out that
  // way: unrolling three legible lines into a list of corners would lose the
  // dimension the author works in, and the circle the editor draws with it.
  const a = g.authored;
  if (a) {
    const turn = a.rotationDeg === 0 ? "" : `rotationDeg = ${n(a.rotationDeg)}\n`;
    if (a.as === "regular") {
      return `shape = "polygon"\nsides = ${a.sides}\ncenterM = ${pair(a.centerM)}\ndiameterM = ${n(a.diameterM)}\n${turn}`;
    }
    if (a.as === "rect") {
      return `shape = "rectangle"\nminM = ${pair(a.minM)}\nmaxM = ${pair(a.maxM)}\n${turn}`;
    }
    if (a.as === "cRect") {
      return `shape = "cRectangle"\ncenterM = ${pair(a.centerM)}\nlengthM = ${n(a.lengthM)}\nwidthM = ${n(a.widthM)}\n${turn}`;
    }
    return `shape = "polygon"\nverticesM = [${a.verticesM.map(pair).join(", ")}]\n${turn}`;
  }
  return `shape = "polygon"\nverticesM = [${g.verticesM.map(pair).join(", ")}]\n`;
}

const SECTION: Record<string, string> = { obstacle: "obstacles", terrain: "terrain", region: "regions" };

export function emitPackToml(pack: GamePack): string {
  assertPackEmissionSafe(pack);
  let out = `[meta]\nname = "${esc(pack.name)}"\nyear = ${pack.year}\nversion = 1\n`;
  // the optional links. Editor-only, and stripped before the pack reaches the
  // core, but part of the authored document so they survive a round trip.
  const links = pack.links;
  if (links?.fieldImage) out += `fieldImage = "${esc(links.fieldImage)}"\n`;
  if (links?.fieldImageCorners) out += `fieldImageCorners = [${links.fieldImageCorners.map(n).join(", ")}]\n`;
  out += `\n`;
  out += `[field]\nlengthM = ${n(pack.fieldLen)}\nwidthM = ${n(pack.fieldWid)}\norigin = "${pack.origin}"\nsymmetry = "${pack.symmetry}"\n`;
  if (pack.origin === "alwaysBlue" && pack.fieldCenter && (pack.fieldCenter[0] !== pack.fieldLen / 2 || pack.fieldCenter[1] !== pack.fieldWid / 2)) {
    out += `fieldCenterM = ${pair(pack.fieldCenter)}\n`;
  } else if (pack.origin === "fieldCenter" && pack.fieldCenter && (Math.abs(pack.fieldCenter[0]) > 1e-9 || Math.abs(pack.fieldCenter[1]) > 1e-9)) {
    out += `fieldCenterM = ${pair(pack.fieldCenter)}\n`;
  }
  out += `\n`;

  for (const s of pack.shapes) {
    out += `[[${SECTION[s.bucket]}]]\nid = "${esc(s.id)}"\n`;
    out += shapeGeomToml(s);
    if (s.alliance !== "blue") out += `alliance = "${s.alliance}"\n`;
    if (s.mirror === false) out += `mirror = false\n`;
    if (s.mirrorH !== undefined) out += `mirrorH = "${esc(s.mirrorH)}"\n`;
    if (s.bucket === "region" && s.region?.effect) out += `effect = "${esc(s.region.effect)}"\n`;
    if (s.bucket === "region" && s.region?.enabled !== undefined) out += `enabled = ${s.region.enabled}\n`;
    out += `\n`;
  }

  if (pack.paint && pack.paint.cells.length) {
    mergePaintToRects(pack.paint).forEach((r, i) => {
      out += `[[obstacles]]\nid = "paint${i}"\nshape = "rectangle"\nminM = ${pair(r.minM)}\nmaxM = ${pair(r.maxM)}\n\n`;
    });
  }
  return out;
}
