// calibrate from the field perimeter; surrounding artwork remains outside its coordinates.
export interface Pixels {
  data: Uint8ClampedArray | number[];
  width: number;
  height: number;
}

export interface FieldBox {
  left: number;
  top: number;
  right: number;
  bottom: number;
}

export interface FieldBoundsDetection {
  box: FieldBox;
  method: "walls" | "full-image";
}

interface WallBand { start: number; end: number; peak: number; }

function wallPixel(p: Pixels, index: number, light: boolean): boolean {
  const lo = Math.min(p.data[index], p.data[index + 1], p.data[index + 2]);
  const hi = Math.max(p.data[index], p.data[index + 1], p.data[index + 2]);
  return hi - lo <= 32 && (light ? lo : 255 - hi) * p.data[index + 3] / 255 >= 150;
}

interface WallHistogram { columns: Uint32Array; rows: Uint32Array }

/** light- and dark-wall column and row counts, from a single pass over the bitmap. */
function wallHistograms(p: Pixels): { light: WallHistogram; dark: WallHistogram } {
  const light: WallHistogram = { columns: new Uint32Array(p.width), rows: new Uint32Array(p.height) };
  const dark: WallHistogram = { columns: new Uint32Array(p.width), rows: new Uint32Array(p.height) };
  for (let y = 0; y < p.height; y++) {
    for (let x = 0; x < p.width; x++) {
      const index = (y * p.width + x) * 4;
      const lo = Math.min(p.data[index], p.data[index + 1], p.data[index + 2]);
      const hi = Math.max(p.data[index], p.data[index + 1], p.data[index + 2]);
      if (hi - lo > 32) continue;
      const alpha = p.data[index + 3];
      if (lo * alpha / 255 >= 150) { light.columns[x]++; light.rows[y]++; }
      if ((255 - hi) * alpha / 255 >= 150) { dark.columns[x]++; dark.rows[y]++; }
    }
  }
  return { light, dark };
}

function wallBands(counts: Uint32Array, support: number, maxWidth: number): WallBand[] {
  const bands: WallBand[] = [];
  for (let i = 0; i < counts.length;) {
    if (counts[i] < support) { i++; continue; }
    const start = i;
    let peak = i;
    while (i < counts.length && counts[i] >= support) {
      if (counts[i] > counts[peak]) peak = i;
      i++;
    }
    if (i - start <= maxWidth) bands.push({ start, end: i, peak });
  }
  return bands;
}

function sideEvidence(p: Pixels, band: WallBand, start: number, end: number, vertical: boolean, light: boolean) {
  let hits = 0;
  let runStart = start, lastHit = -Infinity, first: number | null = null, last = start;
  const gap = Math.max(2, Math.min(6, band.end - band.start));
  // A crossing line contributes a short run, not an endpoint of this side.
  const minRun = Math.max(4, 2 * (band.end - band.start) + 1);
  for (let at = start; at < end; at++) {
    const index = (vertical ? at * p.width + band.peak : band.peak * p.width + at) * 4;
    if (!wallPixel(p, index, light)) continue;
    hits++;
    if (at - lastHit > gap + 1) runStart = at;
    lastHit = at;
    if (at - runStart + 1 >= minRun) { first ??= runStart; last = at; }
  }
  return { support: first === null ? 0 : hits / (end - start), first: first ?? start, last };
}

function cornerConnected(p: Pixels, a: [number, number], b: [number, number], light: boolean, tolerance: number): boolean {
  const steps = Math.max(1, Math.ceil(Math.hypot(b[0] - a[0], b[1] - a[1])));
  let hits = 0;
  for (let step = 0; step <= steps; step++) {
    const x = Math.round(a[0] + (b[0] - a[0]) * step / steps);
    const y = Math.round(a[1] + (b[1] - a[1]) * step / steps);
    let supported = false;
    for (let dy = -tolerance; dy <= tolerance && !supported; dy++) {
      for (let dx = -tolerance; dx <= tolerance; dx++) {
        if (x + dx < 0 || x + dx >= p.width || y + dy < 0 || y + dy >= p.height) continue;
        if (wallPixel(p, ((y + dy) * p.width + x + dx) * 4, light)) { supported = true; break; }
      }
    }
    if (supported) hits++;
  }
  return hits / (steps + 1) >= 0.9;
}

/** find the perimeter's rectangular extents, including fields with chamfered corners.
 *  physical scale disagreement is reported by calibration, not used to discard walls. */
export function detectFieldBounds(p: Pixels, fieldLen: number, fieldWid: number): FieldBoundsDetection | null {
  if (!p || !p.data || !Number.isInteger(p.width) || !Number.isInteger(p.height)
    || p.width < 8 || p.height < 8 || !Number.isSafeInteger(p.width * p.height * 4)
    || p.data.length !== p.width * p.height * 4
    || !Number.isFinite(fieldLen) || !Number.isFinite(fieldWid) || fieldLen <= 0 || fieldWid <= 0) return null;
  if (Array.isArray(p.data)) {
    if (p.data.some((value) => !Number.isInteger(value) || value < 0 || value > 255)) return null;
  } else if (!(p.data instanceof Uint8ClampedArray)) return null;

  const candidates: FieldBoundsDetection[] = [];
  const minSpan = 0.5, minSideSupport = 0.65;
  const maxWidth = Math.max(2, Math.min(p.width, p.height) * 0.025);
  const histograms = wallHistograms(p);
  for (const light of [true, false]) {
    const { columns, rows } = light ? histograms.light : histograms.dark;
    // margins and chamfers shorten the visible straight walls. Candidate
    // support is checked over the field span once all four sides are known.
    const vertical = wallBands(columns, p.height * minSpan * minSideSupport, maxWidth);
    const horizontal = wallBands(rows, p.width * minSpan * minSideSupport, maxWidth);
    const lefts = vertical.filter((b) => b.end <= p.width * 0.35);
    const rights = vertical.filter((b) => b.start >= p.width * 0.65);
    const tops = horizontal.filter((b) => b.end <= p.height * 0.35);
    const bottoms = horizontal.filter((b) => b.start >= p.height * 0.65);
    if ([lefts, rights, tops, bottoms].some((bands) => bands.length === 0 || bands.length > 4)) continue;

    for (const left of lefts) for (const right of rights) for (const top of tops) for (const bottom of bottoms) {
      const inside = { left: left.end, top: top.end, right: right.start, bottom: bottom.start };
      if (inside.right - inside.left < p.width * minSpan || inside.bottom - inside.top < p.height * minSpan) continue;
      const l = sideEvidence(p, left, inside.top, inside.bottom, true, light);
      const r = sideEvidence(p, right, inside.top, inside.bottom, true, light);
      const t = sideEvidence(p, top, inside.left, inside.right, false, light);
      const b = sideEvidence(p, bottom, inside.left, inside.right, false, light);
      if ([l, r, t, b].some(side => side.support < minSideSupport)) continue;

      // the long side runs must connect at each corner, directly or across
      // a chamfer. An interior marking that ends short of a wall cannot close it.
      const thickness = Math.max(...[left, right, top, bottom].map(band => band.end - band.start));
      const tolerance = Math.max(2, Math.min(8, Math.ceil(thickness / 2)));
      if (!cornerConnected(p, [left.peak, l.first], [t.first, top.peak], light, tolerance)
        || !cornerConnected(p, [right.peak, r.first], [t.last, top.peak], light, tolerance)
        || !cornerConnected(p, [left.peak, l.last], [b.first, bottom.peak], light, tolerance)
        || !cornerConnected(p, [right.peak, r.last], [b.last, bottom.peak], light, tolerance)) continue;

      // A perimeter touching all four image edges supports a no-margin calibration.
      const whole = { left: 0, top: 0, right: p.width, bottom: p.height };
      const fillsImage = left.start <= 2 && top.start <= 2 && right.end >= p.width - 2 && bottom.end >= p.height - 2;
      candidates.push(fillsImage ? { box: whole, method: "full-image" } : { box: inside, method: "walls" });
    }
  }
  const first = candidates[0];
  if (!first) return null;
  const edges = ["left", "top", "right", "bottom"] as const;
  if (candidates.some((candidate) => edges.some((edge) => Math.abs(candidate.box[edge] - first.box[edge]) > 2))) return null;
  return first;
}
