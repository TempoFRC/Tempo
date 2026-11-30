// The field backdrop comes from the active game pack: its field image (if
// set) under its authored and derived geometry (obstacles, terrain, regions).
// Spline, robot and waypoint drawers live in CanvasStage.

import type { FieldTransform } from "../view/transform";
import { blueEnd } from "../view/fieldFrame";
import { usePackStore, selectActivePack, type GamePack, type Geom } from "../../features/packs/packStore";
import { useSettingsStore } from "../../features/settings/settingsStore";
import { resolvedPackShapes } from "../../features/packs/resolveShapes";
import { activeTheme } from "../../features/colors/colorStore";
import { rgba, withAlpha, type Theme } from "../../features/colors/theme";

// field constants (default dims when no pack/opts supply them)
export const FIELD = { L: 16.541, W: 8.069, cx: 8.2705, cy: 4.0345 };

// image cache (keyed by the pack's own source string; img.src reflects the
// resolved URL, which never string-equals a relative path)
const imageCache = new Map<string, { img: HTMLImageElement; state: "loading" | "ready" | "error"; listeners: Set<() => void> }>();

/** load an image once (cached across all canvases). `onReady` fires when it
 *  first decodes so a non-RAF caller can trigger a redraw. Safe every frame. */
export function ensureImage(src: string, onReady?: () => void): HTMLImageElement | null {
  if (typeof Image === "undefined") return null; // non-DOM env (tests)
  const hit = imageCache.get(src);
  if (hit) {
    if (hit.state === "loading" && onReady) hit.listeners.add(onReady);
    return hit.state === "ready" ? hit.img : null;
  }
  const img = new Image();
  const entry = { img, state: "loading" as "loading" | "ready" | "error", listeners: new Set(onReady ? [onReady] : []) };
  imageCache.set(src, entry);
  img.onload = () => {
    entry.state = "ready";
    const listeners = [...entry.listeners];
    entry.listeners.clear();
    listeners.forEach((listener) => listener());
  };
  img.onerror = () => { entry.state = "error"; entry.listeners.clear(); };
  img.src = src;
  return null;
}

// 180° rotational symmetry about the field center (default field dims).
export function mir(p: [number, number], cx = FIELD.cx, cy = FIELD.cy): [number, number] {
  return [2 * cx - p[0], 2 * cy - p[1]];
}
export function mirPoly(pts: [number, number][], cx = FIELD.cx, cy = FIELD.cy): [number, number][] {
  return pts.map((p) => mir(p, cx, cy));
}

// speed gradient lives in ./colors.
export { speedColorNorm as speedColor } from "../colors";

// internal canvas helpers
function rrect(
  ctx: CanvasRenderingContext2D,
  x: number, y: number, w: number, h: number, r: number
): void {
  r = Math.max(0, Math.min(r, Math.abs(w) / 2, Math.abs(h) / 2));
  ctx.beginPath();
  ctx.moveTo(x + r, y);
  ctx.arcTo(x + w, y, x + w, y + h, r);
  ctx.arcTo(x + w, y + h, x, y + h, r);
  ctx.arcTo(x, y + h, x, y, r);
  ctx.arcTo(x, y, x + w, y, r);
  ctx.closePath();
}

function geomPath(ctx: CanvasRenderingContext2D, t: FieldTransform, g: Geom): void {
  ctx.beginPath();
  if (g.kind === "rect") {
    const [x0, y0] = t.fieldToPx(g.minM[0], g.minM[1]);
    const [x1, y1] = t.fieldToPx(g.maxM[0], g.maxM[1]);
    ctx.rect(Math.min(x0, x1), Math.min(y0, y1), Math.abs(x1 - x0), Math.abs(y1 - y0));
  } else if (g.kind === "circle") {
    const [cx, cy] = t.fieldToPx(g.centerM[0], g.centerM[1]);
    ctx.arc(cx, cy, g.radiusM * t.scale, 0, Math.PI * 2);
  } else {
    g.verticesM.forEach((v, i) => {
      const [x, y] = t.fieldToPx(v[0], v[1]);
      i === 0 ? ctx.moveTo(x, y) : ctx.lineTo(x, y);
    });
    ctx.closePath();
  }
}

// obstacles: alliance-tinted ~18% fill. Terrain: dashed outline in the robot
// colour. Regions: a faint wash in the planned-route colour.
function obstacleTint(alliance: string, theme: Theme): { fill: string; stroke: string } {
  if (alliance === "blue") return { fill: rgba(theme.colors.allianceBlue, 0.18), stroke: rgba(theme.colors.allianceBlue, 0.85) };
  if (alliance === "red") return { fill: rgba(theme.colors.allianceRed, 0.18), stroke: rgba(theme.colors.allianceRed, 0.85) };
  return { fill: "rgba(200,200,205,0.18)", stroke: "rgba(200,200,205,0.75)" };
}

/** draw a pack's geometry (obstacles/terrain/regions, incl. symmetry twins)
 *  over whatever backdrop is already on the canvas. `detail: "thumb"` thins
 *  lines for tiny canvases. */
export function drawPackGeometry(
  ctx: CanvasRenderingContext2D,
  t: FieldTransform,
  pack: GamePack,
  dpr = 1,
  detail: "full" | "thumb" = "full",
): void {
  const lw = (detail === "thumb" ? 1 : 2) * dpr;
  const theme = activeTheme();
  const shapes = resolvedPackShapes(pack);
  // paint order: regions under terrain under obstacles.
  const order: Record<string, number> = { region: 0, terrain: 1, obstacle: 2 };
  shapes.sort((a, b) => (order[a.bucket] ?? 3) - (order[b.bucket] ?? 3));
  for (const s of shapes) {
    ctx.save();
    ctx.lineWidth = lw;
    if (s.bucket === "obstacle") {
      const tint = obstacleTint(s.alliance, theme);
      geomPath(ctx, t, s.geom);
      ctx.fillStyle = tint.fill;
      ctx.fill();
      ctx.strokeStyle = tint.stroke;
      ctx.stroke();
    } else if (s.bucket === "terrain") {
      geomPath(ctx, t, s.geom);
      ctx.fillStyle = rgba(theme.colors.robot, 0.08);
      ctx.fill();
      ctx.strokeStyle = theme.colors.robot;
      ctx.setLineDash?.([5 * dpr, 4 * dpr]);
      ctx.stroke();
    } else {
      // region: faint wash
      geomPath(ctx, t, s.geom);
      ctx.fillStyle = rgba(theme.colors.trajectory, 0.05);
      ctx.fill();
      ctx.strokeStyle = rgba(theme.colors.trajectory, 0.22);
      ctx.lineWidth = 1 * dpr;
      ctx.stroke();
    }
    // the circle a regular polygon was dimensioned by, drawn the way a CAD
    // sketch draws its construction geometry: the edges sit visibly on the
    // circle "diameterM" names.
    if (detail === "full" && s.geom.kind === "poly" && s.geom.authored?.as === "regular") {
      const r = s.geom.authored;
      const [cx, cy] = t.fieldToPx(r.centerM[0], r.centerM[1]);
      const [ex] = t.fieldToPx(r.centerM[0] + r.diameterM / 2, r.centerM[1]);
      ctx.save();
      ctx.beginPath();
      ctx.arc(cx, cy, Math.abs(ex - cx), 0, Math.PI * 2);
      ctx.strokeStyle = "rgba(160,170,190,0.55)";
      ctx.lineWidth = 1 * dpr;
      // dash-dot is the construction-geometry convention, which separates it
      // from an obstacle outline.
      ctx.setLineDash?.([6 * dpr, 3 * dpr, 1.5 * dpr, 3 * dpr]);
      ctx.stroke();
      ctx.restore();
    }
    ctx.restore();
  }
}

/** the share of a field image's strength it keeps while routes are drawn over it. */
export const DIMMED_IMAGE = 2 / 3;

/** draw the pack's backdrop image aligned to its authored align rect.
 *  returns true if it drew (image decoded). */
function drawPackImage(
  ctx: CanvasRenderingContext2D,
  t: FieldTransform,
  fieldImage: NonNullable<GamePack["fieldImage"]>,
  onReady?: () => void,
  dim = false,
): boolean {
  const img = ensureImage(fieldImage.dataUrl, onReady);
  if (!img) return false;
  const iw = img.naturalWidth, ih = img.naturalHeight;
  if (!iw || !ih) return false;
  // the align rect says where this image's own corners sit on the field, so a
  // render with a margin places itself from the rect alone.
  const [dx0, dy0] = t.fieldToPx(fieldImage.align.p0[0], fieldImage.align.p0[1]);
  const [dx1, dy1] = t.fieldToPx(fieldImage.align.p1[0], fieldImage.align.p1[1]);
  const dx = Math.min(dx0, dx1), dy = Math.min(dy0, dy1);
  const dw = Math.abs(dx1 - dx0), dh = Math.abs(dy1 - dy0);
  ctx.save();
  // under routes the image's game pieces and field art fall back to two thirds of their strength, 40% at the default.
  ctx.globalAlpha = (fieldImage.opacity ?? 0.6) * (dim ? DIMMED_IMAGE : 1);
  ctx.drawImage(img, dx, dy, dw, dh);
  ctx.restore();
  return true;
}

// main export
/** draw the field backdrop: panel, the pack's field image (if any), grid,
 *  centerline, the pack's geometry, and the perimeter.
 *
 *  `pack`: the game pack whose backdrop + geometry to render. `undefined`
 *  (field omitted) = the active pack from the pack store, `null` = explicitly
 *  packless (plain panel). */
export function drawFieldBackdrop(
  ctx: CanvasRenderingContext2D,
  t: FieldTransform,
  opts?: {
    dpr?: number;
    fieldLen?: number;
    fieldWid?: number;
    pack?: GamePack | null;
    onImageReady?: () => void;
    detail?: "full" | "thumb";
    showOverlays?: boolean;
    /** routes are drawn over the field: its image dims so they read over its art. */
    dimImage?: boolean;
  }
): void {
  const o = opts ?? {};
  const pack = o.pack === undefined ? selectActivePack(usePackStore.getState()) : o.pack;
  const dpr = o.dpr ?? 1;
  const detail = o.detail ?? "full";
  const L = o.fieldLen ?? pack?.fieldLen ?? FIELD.L;
  const W = o.fieldWid ?? pack?.fieldWid ?? FIELD.W;

  // derive backing-store corners from transform; the field's minimum corner is
  // where the transform's origin puts it.
  const [px0, py0] = t.fieldToPx(t.minX, t.minY);
  const [px1, py1] = t.fieldToPx(t.minX + L, t.minY + W);
  const ox = Math.min(px0, px1);
  const oy = Math.min(py0, py1);
  const fw = Math.abs(px1 - px0);
  const fh = Math.abs(py1 - py0);

  // carpet panel (under the image; also the whole backdrop when there is no image).
  ctx.fillStyle = "#111214";
  rrect(ctx, ox, oy, fw, fh, 8);
  ctx.fill();

  // the pack's backdrop image, aligned to its authored rect. Only rendered
  // when the pack's field matches the canvas dims (a mismatched pack would
  // paint the image at the wrong scale).
  const dimsMatch = !pack || (Math.abs(pack.fieldLen - L) < 0.2 && Math.abs(pack.fieldWid - W) < 0.2);
  const hasPhoto = !!(pack?.fieldImage && dimsMatch && drawPackImage(ctx, t, pack.fieldImage, o.onImageReady, o.dimImage));

  if (detail === "full") {
    // when the photo carries the field, the drawn chrome becomes a subtle overlay.
    ctx.save();
    ctx.globalAlpha = hasPhoto ? 0.35 : 1;

    // alliance halves, blue on the end its tagged shapes sit on
    const [cxm] = t.fieldToPx(t.minX + L / 2, t.minY);
    ctx.save();
    rrect(ctx, ox, oy, fw, fh, 8);
    ctx.clip();
    const theme = activeTheme();
    const [lowHalf, highHalf] = pack && blueEnd(pack) === "high"
      ? [theme.colors.allianceRed, theme.colors.allianceBlue] : [theme.colors.allianceBlue, theme.colors.allianceRed];
    ctx.fillStyle = withAlpha(lowHalf, "16");
    ctx.fillRect(ox, oy, cxm - ox, fh);
    ctx.fillStyle = withAlpha(highHalf, "16");
    ctx.fillRect(cxm, oy, ox + fw - cxm, fh);

    // faint meter grid
    ctx.strokeStyle = "#ffffff09";
    ctx.lineWidth = 1;
    for (let m = Math.floor(t.minX) + 1; m < t.minX + L; m++) {
      const [x] = t.fieldToPx(m, t.minY);
      ctx.beginPath();
      ctx.moveTo(x, oy);
      ctx.lineTo(x, oy + fh);
      ctx.stroke();
    }
    for (let m = Math.floor(t.minY) + 1; m < t.minY + W; m++) {
      const [, y] = t.fieldToPx(t.minX, m);
      ctx.beginPath();
      ctx.moveTo(ox, y);
      ctx.lineTo(ox + fw, y);
      ctx.stroke();
    }

    // centerline
    ctx.strokeStyle = "#ffffff26";
    ctx.lineWidth = 1.5;
    ctx.beginPath();
    ctx.moveTo(cxm, oy);
    ctx.lineTo(cxm, oy + fh);
    ctx.stroke();

    ctx.restore();
    ctx.restore(); // overlayAlpha
  }

  // the pack's geometry: the same shapes the routed planner plans against
  // (drawn at full strength; obstacle fills carry their own alpha).
  if (pack && dimsMatch && (o.showOverlays ?? useSettingsStore.getState().showFieldOverlays)) drawPackGeometry(ctx, t, pack, dpr, detail);

  // perimeter (always)
  ctx.strokeStyle = "#ffffff2e";
  ctx.lineWidth = 1.5;
  rrect(ctx, ox, oy, fw, fh, 8);
  ctx.stroke();
}
