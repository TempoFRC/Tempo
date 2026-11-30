import type { FieldTransform } from "../view/transform";
import { activeTheme } from "../../features/colors/colorStore";

export interface FootprintDims { lenM: number; widM: number; cornerStyle?: "square" | "chamfer" | "round"; }

/** pure: half-extents in px (lenM is along robot +x/front, widM along robot y). */
export function footprintRectPx(t: { scale: number }, dims: { lenM: number; widM: number }) {
  return { halfLenPx: (dims.lenM / 2) * t.scale, halfWidPx: (dims.widM / 2) * t.scale };
}

/** draw the real footprint (frame+bumpers) + a front arrow at field (x,y) facing headingRad (CCW from +x). */
export function drawFootprint(
  ctx: CanvasRenderingContext2D, t: FieldTransform, x: number, y: number, headingRad: number,
  dims: FootprintDims, opts: { alpha?: number; dpr?: number } = {},
): void {
  const dpr = opts.dpr ?? 1;
  const { halfLenPx, halfWidPx } = footprintRectPx(t, dims);
  const [cx, cy] = t.fieldToPx(x, y);
  ctx.save();
  ctx.globalAlpha = opts.alpha ?? 1;
  ctx.translate(cx, cy);
  ctx.rotate(-headingRad); // +x = robot front
  ctx.strokeStyle = activeTheme().colors.robot;
  const lw = 2 * dpr;
  ctx.lineWidth = lw;
  // canvas centres a stroke on its path, so stroking the true rectangle draws a
  // box one lineWidth larger than the robot. Insetting by half the stroke puts
  // the outer edge on the real dimension, which is what clearance against an
  // obstacle is read from.
  const halfLen = Math.max(0, halfLenPx - lw / 2);
  const halfWid = Math.max(0, halfWidPx - lw / 2);
  const r = dims.cornerStyle === "round" ? Math.min(halfLen, halfWid) * 0.4 : 0;
  const chamfer = dims.cornerStyle === "chamfer" ? Math.min(halfLen, halfWid) * 0.35 : 0;
  ctx.beginPath();
  if (chamfer > 0) {
    const L = halfLen, W = halfWid, c = chamfer;
    ctx.moveTo(-L + c, -W); ctx.lineTo(L - c, -W); ctx.lineTo(L, -W + c); ctx.lineTo(L, W - c);
    ctx.lineTo(L - c, W); ctx.lineTo(-L + c, W); ctx.lineTo(-L, W - c); ctx.lineTo(-L, -W + c); ctx.closePath();
  } else if (r > 0 && (ctx as any).roundRect) {
    (ctx as any).roundRect(-halfLen, -halfWid, halfLen * 2, halfWid * 2, r);
  } else {
    ctx.rect(-halfLen, -halfWid, halfLen * 2, halfWid * 2);
  }
  ctx.stroke();
  ctx.beginPath();
  ctx.moveTo(0, 0); ctx.lineTo(halfLenPx * 1.25, 0); // front (extends past the box to stay visible)
  ctx.stroke();
  ctx.restore();
}
