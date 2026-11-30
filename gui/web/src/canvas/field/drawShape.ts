import type { FieldTransform } from "../view/transform";
import type { Geom } from "../../features/packs/packStore";

export function drawShape(ctx: CanvasRenderingContext2D, t: FieldTransform, geom: Geom, style: { stroke: string; fill?: string; dpr: number }): void {
  ctx.save();
  ctx.lineWidth = 2 * style.dpr;
  ctx.strokeStyle = style.stroke;
  ctx.beginPath();
  if (geom.kind === "rect") {
    const [x0, y0] = t.fieldToPx(geom.minM[0], geom.minM[1]);
    const [x1, y1] = t.fieldToPx(geom.maxM[0], geom.maxM[1]);
    ctx.rect(Math.min(x0, x1), Math.min(y0, y1), Math.abs(x1 - x0), Math.abs(y1 - y0));
  } else if (geom.kind === "circle") {
    const [cx, cy] = t.fieldToPx(geom.centerM[0], geom.centerM[1]);
    ctx.arc(cx, cy, geom.radiusM * t.scale, 0, Math.PI * 2);
  } else {
    geom.verticesM.forEach((v, i) => { const [x, y] = t.fieldToPx(v[0], v[1]); i ? ctx.lineTo(x, y) : ctx.moveTo(x, y); });
    ctx.closePath();
  }
  if (style.fill) { ctx.fillStyle = style.fill; ctx.fill(); }
  ctx.stroke();
  ctx.restore();
}
