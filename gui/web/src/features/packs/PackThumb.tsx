import { useEffect, useRef } from "react";
import { observeCanvasSize } from "../../canvas/view/observeCanvasSize";
import { drawFieldBackdrop } from "../../canvas/field/fieldRender";
import { fieldBounds, type FieldTransform } from "../../canvas/view/transform";
import { useTheme } from "../colors/colorStore";
import type { GamePack } from "./packStore";

/** a pack's field as a thumbnail: the backdrop renderer the editors and home
 * cards use, fed this pack instead of the active one. */
export function PackThumb({ pack }: { pack: GamePack }) {
  const ref = useRef<HTMLCanvasElement>(null);
  // the pack's obstacles are drawn in the colour theme's alliance tints.
  const theme = useTheme();
  useEffect(() => {
    const cv = ref.current;
    const parent = cv?.parentElement;
    if (!cv || !parent) return;
    let disposed = false;
    const draw = () => {
      if (disposed) return;
      const w = parent.clientWidth || 200;
      const h = parent.clientHeight || 120;
      const dpr = window.devicePixelRatio || 1;
      cv.width = w * dpr; cv.height = h * dpr;
      const ctx = cv.getContext("2d");
      if (!ctx) return;
      ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
      ctx.clearRect(0, 0, w, h);

      const pad = 8;
      const b = fieldBounds(pack.fieldLen, pack.fieldWid, pack.origin);
      const s = Math.min((w - 2 * pad) / pack.fieldLen, (h - 2 * pad) / pack.fieldWid);
      const ox = (w - pack.fieldLen * s) / 2;
      const oy = (h - pack.fieldWid * s) / 2;
      const t: FieldTransform = {
        scale: s,
        minX: b.minX, maxX: b.maxX, minY: b.minY, maxY: b.maxY,
        fieldToPx: (x, y) => [ox + (x - b.minX) * s, h - oy - (y - b.minY) * s],
        pxToField: (cx, cy) => [b.minX + (cx - ox) / s, b.minY + (h - oy - cy) / s],
      };
      drawFieldBackdrop(ctx, t, { pack, fieldLen: pack.fieldLen, fieldWid: pack.fieldWid, detail: "thumb", onImageReady: draw });
    };
    const stopObserving = observeCanvasSize(parent, draw);
    return () => { disposed = true; stopObserving(); };
  }, [pack, theme]);
  return <canvas ref={ref} style={{ display: "block", width: "100%", height: "100%" }} />;
}
