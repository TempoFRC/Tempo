import { packDocView, selectActivePackDoc, usePackStore, type GamePack, type PackDoc } from "../../features/packs/packStore";
import { useSettingsStore } from "../../features/settings/settingsStore";
import { drawFieldBackdrop } from "./fieldRender";
import { activeTheme } from "../../features/colors/colorStore";
import type { FieldTransform } from "../view/transform";

/** one field bitmap per mounted canvas, retained until its visible inputs change. */
export function createFieldLayer(canvas: HTMLCanvasElement, style: { background?: string; lineCap?: CanvasLineCap } = {}) {
  const context = canvas.getContext("2d")!;
  let inputs: unknown[] = [];
  let packDoc: PackDoc | null | undefined;
  let pack: GamePack | null = null;
  let dirty = true;
  let disposed = false;
  const invalidate = () => { if (!disposed) dirty = true; };
  canvas.addEventListener("contextrestored", invalidate);

  return {
    invalidate,
    /** `dimImage` dims the field image while routes are drawn over it. */
    draw(width: number, height: number, transform: FieldTransform, fieldLen: number, fieldWid: number, dpr: number, dimImage = false): boolean {
      if (disposed) return false;
      const current = selectActivePackDoc(usePackStore.getState());
      const showOverlays = useSettingsStore.getState().showFieldOverlays;
      const next = [current, showOverlays, activeTheme(), dimImage, width, height, dpr, fieldLen, fieldWid, transform.scale,
        ...transform.fieldToPx(0, 0), transform.minX, transform.maxX, transform.minY, transform.maxY];
      if (!dirty && next.every((value, index) => Object.is(value, inputs[index]))) return false;
      inputs = next; dirty = false;
      if (canvas.width !== width) canvas.width = width;
      if (canvas.height !== height) canvas.height = height;
      if (current !== packDoc) {
        packDoc = current;
        pack = current ? packDocView(current) : null;
      }
      context.clearRect(0, 0, width, height);
      context.lineCap = style.lineCap ?? "butt";
      if (style.background) { context.fillStyle = style.background; context.fillRect(0, 0, width, height); }
      drawFieldBackdrop(context, transform, { dpr, fieldLen, fieldWid, pack, showOverlays, dimImage, onImageReady: invalidate });
      return true;
    },
    dispose() {
      disposed = true; inputs = []; packDoc = undefined; pack = null;
      canvas.removeEventListener("contextrestored", invalidate);
      canvas.width = 0; canvas.height = 0;
    },
  };
}
