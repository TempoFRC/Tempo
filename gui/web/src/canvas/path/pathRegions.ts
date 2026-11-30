import { nameOf } from "../../vocabulary/names";
import type { AvoidZoneSpec } from "../../code/codegen";
import type { FieldTransform } from "../view/transform";
import { UI_FONT_FAMILY } from "../../styles/fonts";
import type { Waypoint } from "../../features/paths/pathEditorStore";
import type { GamePack } from "../../features/packs/packStore";
import { namedAreaBounds } from "../../features/packs/resolveShapes";
import { activeTheme } from "../../features/colors/colorStore";
import { labelInk, rgba } from "../../features/colors/theme";

export function drawPathRegions(ctx: CanvasRenderingContext2D, t: FieldTransform,
  avoid: readonly AvoidZoneSpec[], waypoints: readonly Waypoint[], dpr: number, pack?: GamePack | null) {
  const draw = (region: AvoidZoneSpec, label: string, keep: boolean) => {
    if (region.kind === "zone") {
      const bounds = pack && namedAreaBounds(pack, region.id);
      if (!bounds) return;
      region = { kind: "rect", minX: bounds.min[0], minY: bounds.min[1], maxX: bounds.max[0], maxY: bounds.max[1] };
    }
    const rect = region.kind === "square" ? { kind: "rect" as const,
      minX: region.cx - region.side / 2, minY: region.cy - region.side / 2,
      maxX: region.cx + region.side / 2, maxY: region.cy + region.side / 2 } : region;
    const numbers = Object.values(rect).filter((value): value is number => typeof value === "number");
    if (!numbers.every(Number.isFinite)) return;
    ctx.save();
    ctx.beginPath();
    let left: number, top: number;
    if (rect.kind === "rect") {
      if (rect.minX >= rect.maxX || rect.minY >= rect.maxY) { ctx.restore(); return; }
      const a = t.fieldToPx(rect.minX, rect.minY), b = t.fieldToPx(rect.maxX, rect.maxY);
      left = Math.min(a[0], b[0]); top = Math.min(a[1], b[1]);
      ctx.rect(left, top, Math.abs(b[0] - a[0]), Math.abs(b[1] - a[1]));
    } else {
      if (rect.r <= 0) { ctx.restore(); return; }
      const [x, y] = t.fieldToPx(rect.cx, rect.cy), radius = rect.r * t.scale;
      left = x - radius; top = y - radius;
      ctx.arc(x, y, radius, 0, Math.PI * 2);
    }
    const theme = activeTheme();
    ctx.fillStyle = keep ? rgba(theme.colors.selection, 0.035) : rgba(theme.avoid, 0.09);
    ctx.strokeStyle = keep ? rgba(theme.colors.selection, 0.8) : rgba(theme.avoid, 0.9);
    ctx.lineWidth = 1.5 * dpr;
    ctx.setLineDash(keep ? [6 * dpr, 4 * dpr] : [3 * dpr, 3 * dpr]);
    ctx.fill(); ctx.stroke();
    ctx.setLineDash([]);
    ctx.font = `${11 * dpr}px ${UI_FONT_FAMILY}`;
    ctx.textBaseline = "top";
    const x = left + 5 * dpr, y = top + 5 * dpr;
    const width = ctx.measureText(label).width;
    ctx.fillStyle = "rgba(18,18,18,0.92)";
    ctx.fillRect(x - 3 * dpr, y - 2 * dpr, width + 6 * dpr, 16 * dpr);
    ctx.fillStyle = labelInk(theme, "#e5e5e5");
    ctx.fillText(label, x, y);
    ctx.restore();
  };
  avoid.forEach((region, i) => draw(region, region.kind === "zone" ? `Avoid · ${region.id}` : `Avoid ${i + 1}`, false));
  waypoints.forEach(({ keepIn }, index) => {
    if (index > 0 && keepIn && keepIn.kind !== "near") draw(keepIn, `${nameOf("zone.keepIn")} ${index}${keepIn.kind === "zone" ? ` · ${keepIn.id}` : ""}`, true);
  });
}
