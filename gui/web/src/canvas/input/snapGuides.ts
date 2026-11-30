// the dashed lines a dragged point snapped to, across the field, each with a
// ring on the point it aligned with. The path field and the Waypoints field
// draw the same guides.
import type { FieldTransform } from "../view/transform";
import type { SnapGuide } from "./snap";

/** the field's extent in field metres, which the guides span. */
export interface GuideExtent { minX: number; maxX: number; minY: number; maxY: number }

/**
 * draw `guides` in `color`, dashed, from one edge of `extent` to the other. A
 * guide through a point rings that point at `ringPx`; a field line has no
 * point to ring.
 */
export function drawSnapGuides(ctx: CanvasRenderingContext2D, t: FieldTransform, guides: readonly SnapGuide[],
  extent: GuideExtent, dpr: number, color: string, ringPx: number) {
  if (!guides.length) return;
  ctx.save();
  ctx.setLineDash([5 * dpr, 4 * dpr]);
  ctx.lineWidth = 1 * dpr;
  ctx.strokeStyle = color;
  for (const g of guides) {
    ctx.beginPath();
    if (g.axis === "x") {
      const [gx] = t.fieldToPx(g.at, 0);
      ctx.moveTo(gx, t.fieldToPx(0, extent.maxY)[1]);
      ctx.lineTo(gx, t.fieldToPx(0, extent.minY)[1]);
    } else {
      const [, gy] = t.fieldToPx(0, g.at);
      ctx.moveTo(t.fieldToPx(extent.minX, 0)[0], gy);
      ctx.lineTo(t.fieldToPx(extent.maxX, 0)[0], gy);
    }
    ctx.stroke();
    if (g.line) continue;
    const [tx, ty] = t.fieldToPx(g.throughX, g.throughY);
    ctx.setLineDash([]);
    ctx.beginPath(); ctx.arc(tx, ty, ringPx, 0, Math.PI * 2);
    ctx.stroke();
    ctx.setLineDash([5 * dpr, 4 * dpr]);
  }
  ctx.restore();
}
