// how the auto field draws what tells its steps apart: the icon of a step
// that does not drive, on the dark plate it shares with the steps at the same
// place, and the step-number dot a drive's route carries while the step is
// hovered, focused or selected. The icons are the step kinds' own icons
// (src/icons), traced on the 16-unit grid those are drawn on.
import { UI_FONT_FAMILY } from "../styles/fonts";
import type { BarKind } from "../features/autos/timelineLanes";
import type { Box } from "./autoStepMarkers";

/** a plate's fill and edge: the dark of every step mark on the field, under a faint light edge. */
export const PLATE_FILL = "#2a2f37", PLATE_EDGE = "rgba(214,219,227,0.55)";
/** the dark rim around a number dot, so a dot in any step color reads over its own route. */
const DOT_RIM = "rgba(8,10,14,0.85)";

/** a step kind's icon centered on (cx, cy), `size` px across, stroked in `color`. */
export function drawStepIcon(ctx: CanvasRenderingContext2D, kind: Exclude<BarKind, "drive">, cx: number, cy: number,
  size: number, color: string, dpr: number) {
  const u = size / 16, x = (v: number) => cx + (v - 8) * u, y = (v: number) => cy + (v - 8) * u;
  ctx.save();
  ctx.strokeStyle = color; ctx.lineWidth = 1.5 * dpr * Math.max(0.75, size / (16 * dpr));
  ctx.lineCap = "round"; ctx.lineJoin = "round"; ctx.setLineDash([]);
  const box = (x0: number, y0: number, w: number, h: number, r: number) => {
    roundedRect(ctx, x(x0), y(y0), w * u, h * u, r * u);
    ctx.stroke();
  };
  const line = (...pts: number[]) => {
    ctx.beginPath();
    for (let i = 0; i + 1 < pts.length; i += 2) {
      if (i === 0) ctx.moveTo(x(pts[i]), y(pts[i + 1])); else ctx.lineTo(x(pts[i]), y(pts[i + 1]));
    }
    ctx.stroke();
  };
  if (kind === "command") {
    // a terminal prompt.
    box(1.5, 2.5, 13, 11, 2);
    line(4.5, 6, 6.5, 8, 4.5, 10);
    line(8.5, 10.5, 11.5, 10.5);
  } else if (kind === "wait") {
    // a clock.
    ctx.beginPath(); ctx.arc(x(8), y(8), 5.5 * u, 0, Math.PI * 2); ctx.stroke();
    line(8, 5, 8, 8, 10.5, 9.5);
  } else {
    // a nested auto: a list in a box.
    box(2.5, 2.5, 11, 11, 2);
    line(5.5, 6, 10.5, 6);
    line(5.5, 8.5, 10.5, 8.5);
    line(5.5, 11, 8.5, 11);
  }
  ctx.restore();
}

/** the plate under the icons of the steps at one place. */
export function drawMarkerPlate(ctx: CanvasRenderingContext2D, box: Box, dpr: number) {
  roundedRect(ctx, box.x0, box.y0, box.x1 - box.x0, box.y1 - box.y0, 5 * dpr);
  ctx.fillStyle = PLATE_FILL; ctx.fill();
  ctx.strokeStyle = PLATE_EDGE; ctx.lineWidth = 1 * dpr; ctx.stroke();
}

/** a ring around one icon on a plate: the selected step's white, or a hovered step's own color. */
export function drawIconRing(ctx: CanvasRenderingContext2D, cx: number, cy: number, half: number, color: string, dpr: number) {
  roundedRect(ctx, cx - half, cy - half, half * 2, half * 2, 4 * dpr);
  ctx.strokeStyle = color; ctx.lineWidth = 1.5 * dpr; ctx.stroke();
}

const DARK_INK = "#0b0d12", LIGHT_INK = "#ffffff";

/** WCAG 2 relative luminance of a #rrggbb color; a color that does not parse reads as the neutral grey. */
function luminance(color: string): number {
  const n = /^#[0-9a-f]{6}$/i.test(color) ? Number.parseInt(color.slice(1), 16) : 0x9aa3b2;
  const channel = (v: number) => { const c = v / 255; return c <= 0.03928 ? c / 12.92 : ((c + 0.055) / 1.055) ** 2.4; };
  return 0.2126 * channel((n >> 16) & 255) + 0.7152 * channel((n >> 8) & 255) + 0.0722 * channel(n & 255);
}

/**
 * the ink with the higher WCAG 2 contrast on `color`, near-black or white.
 * Every default step color takes the dark ink: the magenta reads 5.5:1 on it
 * against 3.6:1 in white.
 */
export function inkOn(color: string): string {
  const l = luminance(color);
  return (l + 0.05) / (luminance(DARK_INK) + 0.05) >= 1.05 / (l + 0.05) ? DARK_INK : LIGHT_INK;
}

/** a drive's step number in a dot of the step's color, `radius` px, centered on (cx, cy). */
export function drawNumberDot(ctx: CanvasRenderingContext2D, cx: number, cy: number, radius: number, number: number,
  color: string, dpr: number) {
  ctx.beginPath(); ctx.arc(cx, cy, radius, 0, Math.PI * 2);
  ctx.fillStyle = color; ctx.fill();
  ctx.strokeStyle = DOT_RIM; ctx.lineWidth = 1.5 * dpr; ctx.stroke();
  ctx.fillStyle = inkOn(color);
  ctx.font = `700 ${(number > 9 ? 10 : 11) * dpr}px ${UI_FONT_FAMILY}`; ctx.textAlign = "center"; ctx.textBaseline = "middle";
  ctx.fillText(String(number), cx, cy + 0.5 * dpr);
}

export function roundedRect(ctx: CanvasRenderingContext2D, x: number, y: number, w: number, h: number, r: number) {
  ctx.beginPath();
  ctx.moveTo(x + r, y);
  ctx.arcTo(x + w, y, x + w, y + h, r);
  ctx.arcTo(x + w, y + h, x, y + h, r);
  ctx.arcTo(x, y + h, x, y, r);
  ctx.arcTo(x, y, x + w, y, r);
  ctx.closePath();
}
