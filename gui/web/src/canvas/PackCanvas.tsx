// The pack editor's field. It draws the shapes the core parsed from the TOML,
// so the drawing is what the robot's planner sees. Hover and click link back
// to the document: pointing at a shape names it, clicking one moves the caret
// into the block that declares it.
import { useCallback, useEffect, useRef } from "react";
import { MONO_FONT_FAMILY } from "../styles/fonts";
import { usePackEditorStore, selectStale, samePackShape, selectDerivedOrigin } from "../features/packs/packEditorStore";
import { FieldCoordinates } from "./view/FieldCoordinates";
import { useFieldView } from "./view/useFieldView";
import { PackViewControls } from "../features/packs/PackViewControls";
import { drawShape } from "./field/drawShape";
import { pointInShape } from "../features/packs/geometry";
import { derivedColors } from "../features/packs/bucketColor";
import type { FieldImage, Geom } from "../features/packs/packStore";
import type { PackResult } from "../planner/types";
import { activeTheme } from "../features/colors/colorStore";
import { labelInk, rgba } from "../features/colors/theme";

/** A parsed shape from the core, in the geometry the canvas draws. */
export interface DerivedShape { id: string; cat: string; alliance: string | null; geom: Geom; }

const NO_SHAPES: DerivedShape[] = [];
const derivedCache = new WeakMap<PackResult, DerivedShape[]>();

/** convert the core's shape JSON into editor geometry. Unknown kinds are dropped.
 *  One list per parse result: the canvas and the inspector read it every frame. */
export function derivedShapes(result: PackResult | null): DerivedShape[] {
  if (!result) return NO_SHAPES;
  const cached = derivedCache.get(result);
  if (cached) return cached;
  const out: DerivedShape[] = [];
  for (const s of result.shapes) {
    const raw = s.shape as { kind?: string; min?: [number, number]; max?: [number, number]; c?: [number, number]; r?: number; pts?: [number, number][] };
    let geom: Geom | null = null;
    if (raw?.kind === "rect" && raw.min && raw.max) geom = { kind: "rect", minM: raw.min, maxM: raw.max };
    else if (raw?.kind === "circle" && raw.c && typeof raw.r === "number") geom = { kind: "circle", centerM: raw.c, radiusM: raw.r };
    else if (raw?.kind === "poly" && Array.isArray(raw.pts)) geom = { kind: "poly", verticesM: raw.pts };
    if (geom) out.push({ id: s.id, cat: s.cat, alliance: s.alliance, geom });
  }
  derivedCache.set(result, out);
  return out;
}

// driver-station artwork extends about 2.4% of the field width beyond each end.
const previewMargin = (width: number, dpr: number) => Math.max(24 * dpr, width * 0.025);

export function PackCanvas() {
  const documentKey = usePackEditorStore((state) => state.id);
  const fieldLen = usePackEditorStore((state) => state.derived?.length ?? 16.541);
  const fieldWid = usePackEditorStore((state) => state.derived?.width ?? 8.0693);
  const aligning = usePackEditorStore((state) => state.alignBackdrop);
  const wrapRef = useRef<HTMLDivElement | null>(null);
  const canvasRef = useRef<HTMLCanvasElement | null>(null);
  const imgRef = useRef<{ source: string; img: HTMLImageElement } | null>(null);
  const dragRef = useRef<{
    fx: number; fy: number; align: FieldImage["align"]; scaling: boolean;
    pointerId: number; documentId: string | null; gestureId: number; image: FieldImage;
  } | null>(null);
  const origin = usePackEditorStore(selectDerivedOrigin);
  const view = useFieldView(canvasRef, { documentKey, fieldLen, fieldWid, origin,
    alliance: "neutral", points: [], margin: previewMargin });
  const { getTransform, setPan } = view;

  useEffect(() => { if (aligning) setPan(false); }, [aligning, setPan]);
  const togglePan = () => {
    usePackEditorStore.getState().setAlignBackdrop(false);
    view.togglePan();
  };

  const finishDrag = useCallback((pointerId?: number) => {
    const drag = dragRef.current;
    if (!drag || (pointerId !== undefined && pointerId !== drag.pointerId)) return;
    dragRef.current = null;
    const state = usePackEditorStore.getState();
    state.endGesture(drag.gestureId);
    const canvas = canvasRef.current;
    if (canvas?.hasPointerCapture?.(drag.pointerId)) canvas.releasePointerCapture(drag.pointerId);
    if (canvas) canvas.style.cursor = state.alignBackdrop ? "grab" : "default";
  }, []);

  useEffect(() => {
    const unsubscribe = usePackEditorStore.subscribe((state) => {
      const drag = dragRef.current;
      if (drag && (state.id !== drag.documentId || state.gestureId !== drag.gestureId || !state.alignBackdrop)) finishDrag();
    });
    const blur = () => finishDrag();
    window.addEventListener("blur", blur);
    return () => { unsubscribe(); window.removeEventListener("blur", blur); finishDrag(); };
  }, [finishDrag]);

  // one RAF loop, same as the path canvas: the store is read at draw time so a
  // keystroke that lands between frames still shows on the next one. The frame
  // paints only when something it reads has changed since the last paint.
  useEffect(() => {
    let raf = 0;
    let rendered: unknown[] = [];
    const invalidate = () => { rendered = []; };
    const canvasElement = canvasRef.current;
    canvasElement?.addEventListener("contextrestored", invalidate);
    const draw = () => {
      raf = requestAnimationFrame(draw);
      const canvas = canvasRef.current;
      const wrap = wrapRef.current;
      if (!canvas || !wrap) return;
      const W = wrap.clientWidth, H = wrap.clientHeight;
      if (W < 4 || H < 4) return;
      const dpr = window.devicePixelRatio || 1;
      const width = Math.round(W * dpr), height = Math.round(H * dpr);
      if (canvas.width !== width || canvas.height !== height) {
        finishDrag();
        canvas.width = width; canvas.height = height;
        invalidate();
      }
      const ctx = canvas.getContext("2d");
      if (!ctx) return;

      const st = usePackEditorStore.getState();
      const parsed = st.derived;
      const t = getTransform();

      // backdrop, when one is set
      const image = st.fieldImage;
      let entry = imgRef.current;
      if (image?.dataUrl && (!entry || entry.source !== image.dataUrl)) {
        const n = new Image(); n.src = image.dataUrl;
        entry = { source: image.dataUrl, img: n }; imgRef.current = entry;
      }
      const backdrop = image?.dataUrl && entry?.img.complete && entry.img.naturalWidth > 0 ? entry.img : null;
      const theme = activeTheme();
      const inputs = [st, backdrop, theme, width, height, dpr, t.scale, ...t.fieldToPx(0, 0)];
      if (inputs.every((value, index) => Object.is(value, rendered[index]))) return;
      rendered = inputs;

      ctx.clearRect(0, 0, canvas.width, canvas.height);
      ctx.fillStyle = "#0b0b0b";
      ctx.fillRect(0, 0, canvas.width, canvas.height);

      // field bounds
      const [bx0, by0] = t.fieldToPx(t.minX, t.minY);
      const [bx1, by1] = t.fieldToPx(t.maxX, t.maxY);
      ctx.fillStyle = "#101826";
      ctx.fillRect(Math.min(bx0, bx1), Math.min(by0, by1), Math.abs(bx1 - bx0), Math.abs(by1 - by0));

      if (image && backdrop) {
        const a = image.align;
        const [ix0, iy0] = t.fieldToPx(a.p0[0], a.p0[1]);
        const [ix1, iy1] = t.fieldToPx(a.p1[0], a.p1[1]);
        ctx.globalAlpha = image.opacity ?? 0.6;
        ctx.drawImage(backdrop, Math.min(ix0, ix1), Math.min(iy0, iy1), Math.abs(ix1 - ix0), Math.abs(iy1 - iy0));
        ctx.globalAlpha = 1;
      }

      // grid, on the multiples of gridM that snapping lands on
      if (st.snap) {
        ctx.strokeStyle = "#1c1c1c"; ctx.lineWidth = 1 * dpr;
        for (let gx = Math.ceil(t.minX / st.gridM - 1e-9) * st.gridM; gx <= t.maxX + 1e-6; gx += st.gridM) {
          const [px] = t.fieldToPx(gx, 0);
          ctx.beginPath(); ctx.moveTo(px, Math.min(by0, by1)); ctx.lineTo(px, Math.max(by0, by1)); ctx.stroke();
        }
        for (let gy = Math.ceil(t.minY / st.gridM - 1e-9) * st.gridM; gy <= t.maxY + 1e-6; gy += st.gridM) {
          const [, py] = t.fieldToPx(0, gy);
          ctx.beginPath(); ctx.moveTo(Math.min(bx0, bx1), py); ctx.lineTo(Math.max(bx0, bx1), py); ctx.stroke();
        }
      }
      ctx.strokeStyle = "rgba(255,255,255,0.25)"; ctx.lineWidth = 1.2 * dpr;
      ctx.strokeRect(Math.min(bx0, bx1), Math.min(by0, by1), Math.abs(bx1 - bx0), Math.abs(by1 - by0));

      // surveyed AprilTag poses, when the pack supplies a layout. The
      // coordinates come from the survey, not from the backdrop, so they double
      // as a calibration check: tags landing on the structures in the image
      // confirm the alignment, and drift that grows toward the field's ends
      // means the scale is off.
      if (st.tags) {
        const r = 4 * dpr;
        for (const tag of st.tags.points) {
          const [px, py] = t.fieldToPx(tag.x, tag.y);
          ctx.beginPath(); ctx.arc(px, py, r, 0, Math.PI * 2);
          ctx.fillStyle = theme.tagMark; ctx.fill();
          ctx.strokeStyle = "rgba(0,0,0,0.75)"; ctx.lineWidth = 1 * dpr; ctx.stroke();
          ctx.fillStyle = labelInk(theme, "rgba(255,255,255,0.85)");
          ctx.font = `${9 * dpr}px ${MONO_FONT_FAMILY}`;
          ctx.fillText(String(tag.id), px + r + 2 * dpr, py + 3 * dpr);
        }
      }

      // what the field's length and width measure, while the pointer is on one
      // of them: a dimension line across the field it spans.
      if (st.hoveredDimension) {
        const along = st.hoveredDimension === "length";
        const midX = (t.minX + t.maxX) / 2, midY = (t.minY + t.maxY) / 2;
        const [ax, ay] = t.fieldToPx(t.minX, along ? midY : t.minY);
        const [bx2, by2] = t.fieldToPx(along ? t.maxX : t.minX, along ? midY : t.maxY);
        const [cx, cy] = along ? [ax, ay] : t.fieldToPx(midX, t.minY);
        const [dx2, dy2] = along ? [bx2, by2] : t.fieldToPx(midX, t.maxY);
        ctx.save();
        ctx.strokeStyle = theme.colors.selection; ctx.fillStyle = theme.colors.selection; ctx.lineWidth = 2 * dpr;
        ctx.beginPath(); ctx.moveTo(cx, cy); ctx.lineTo(dx2, dy2); ctx.stroke();
        const cap = 7 * dpr;
        for (const [ex, ey] of [[cx, cy], [dx2, dy2]]) {
          ctx.beginPath();
          if (along) { ctx.moveTo(ex, ey - cap); ctx.lineTo(ex, ey + cap); }
          else { ctx.moveTo(ex - cap, ey); ctx.lineTo(ex + cap, ey); }
          ctx.stroke();
        }
        const label = along ? "length" : "width";
        ctx.font = `${11 * dpr}px ${MONO_FONT_FAMILY}`;
        const mx = (cx + dx2) / 2, my = (cy + dy2) / 2;
        const w = ctx.measureText(label).width + 8 * dpr;
        ctx.fillStyle = "rgba(13,13,13,0.85)";
        ctx.fillRect(mx - w / 2, my - 9 * dpr, w, 18 * dpr);
        ctx.fillStyle = theme.colors.selection;
        ctx.fillText(label, mx - w / 2 + 4 * dpr, my + 4 * dpr);
        ctx.restore();
      }

      // Shapes. Selection and hover use the app's one treatment each: accent
      // fill for selected, white stroke for hovered.
      const shapes = derivedShapes(parsed);
      const stale = selectStale(st);
      ctx.globalAlpha = stale ? 0.45 : 1;
      for (const s of shapes) {
        const selected = samePackShape(s, st.selectedShape);
        const hovered = s.id === st.hoveredShapeId && !selected;
        const base = derivedColors(theme)[s.cat] ?? "#888";
        const red = s.alliance === "Red" || s.alliance === "red";
        drawShape(ctx, t, s.geom, {
          stroke: hovered ? "#ffffff" : selected ? theme.colors.selection : base,
          dpr,
          fill: selected ? rgba(theme.colors.selection, 0.1) : hovered ? "rgba(255,255,255,0.05)" : red ? "rgba(255,255,255,0.03)" : undefined,
        });
      }
      ctx.globalAlpha = 1;
    };
    raf = requestAnimationFrame(draw);
    return () => { cancelAnimationFrame(raf); canvasElement?.removeEventListener("contextrestored", invalidate); };
  }, [getTransform, finishDrag]);

  const pointerField = (e: React.PointerEvent<HTMLCanvasElement>): [number, number] => {
    const canvas = canvasRef.current, t = getTransform();
    if (!canvas) return [0, 0];
    const rect = canvas.getBoundingClientRect();
    const dpr = window.devicePixelRatio || 1;
    return t.pxToField((e.clientX - rect.left) * dpr, (e.clientY - rect.top) * dpr);
  };

  /** move or scale the backdrop under the pointer, in field metres. */
  const dragBackdrop = (e: React.PointerEvent<HTMLCanvasElement>) => {
    const d = dragRef.current;
    const state = usePackEditorStore.getState();
    const image = state.fieldImage;
    if (!d || d.pointerId !== e.pointerId) return;
    if (!image || image !== d.image || state.id !== d.documentId || state.gestureId !== d.gestureId) {
      finishDrag(e.pointerId);
      return;
    }
    const [fx, fy] = pointerField(e);
    const { p0, p1 } = d.align;
    if (d.scaling) {
      // scale about the picture's own centre, by how much further the pointer
      // has moved from it than where the drag began.
      const cx = (p0[0] + p1[0]) / 2, cy = (p0[1] + p1[1]) / 2;
      const was = Math.hypot(d.fx - cx, d.fy - cy);
      const now = Math.hypot(fx - cx, fy - cy);
      if (was < 1e-6) return;
      const k = Math.min(4, Math.max(0.25, now / was));
      usePackEditorStore.getState().setFieldImage({ ...image, align: {
        p0: [cx + (p0[0] - cx) * k, cy + (p0[1] - cy) * k],
        p1: [cx + (p1[0] - cx) * k, cy + (p1[1] - cy) * k],
      } });
      d.image = usePackEditorStore.getState().fieldImage!;
      return;
    }
    const dx = fx - d.fx, dy = fy - d.fy;
    usePackEditorStore.getState().setFieldImage({ ...image, align: {
      p0: [p0[0] + dx, p0[1] + dy], p1: [p1[0] + dx, p1[1] + dy],
    } });
    d.image = usePackEditorStore.getState().fieldImage!;
  };

  const atPointer = (e: React.PointerEvent<HTMLCanvasElement>): DerivedShape | null => {
    const canvas = canvasRef.current, t = getTransform();
    if (!canvas) return null;
    const rect = canvas.getBoundingClientRect();
    const dpr = window.devicePixelRatio || 1;
    const [fx, fy] = t.pxToField((e.clientX - rect.left) * dpr, (e.clientY - rect.top) * dpr);
    const shapes = derivedShapes(usePackEditorStore.getState().derived);
    // smallest hit wins, so a shape inside another stays clickable.
    let best: DerivedShape | null = null, bestArea = Infinity;
    for (const s of shapes) {
      if (!pointInShape(s.geom, fx, fy)) continue;
      const area = geomArea(s.geom);
      if (area < bestArea) { best = s; bestArea = area; }
    }
    return best;
  };

  return (
    <div className="field-viewport" data-pan={view.pan} style={{ position: "absolute", inset: 0 }}>
      <div ref={wrapRef} className="field-canvas-stack" data-testid="pack-canvas-wrap">
        <canvas
          ref={canvasRef}
          data-testid="pack-canvas"
          aria-label="pack field"
          tabIndex={0}
          style={{ cursor: view.pan || aligning ? "grab" : "default" }}
          onPointerMove={(e) => {
            if (dragRef.current) { dragBackdrop(e); return; }
            const hit = atPointer(e);
            const st = usePackEditorStore.getState();
            if ((hit?.id ?? null) !== st.hoveredShapeId) st.hoverShape(hit?.id ?? null);
            if (e.currentTarget.style) {
              e.currentTarget.style.cursor = st.alignBackdrop ? "grab" : hit ? "pointer" : "default";
            }
          }}
          onPointerLeave={() => usePackEditorStore.getState().hoverShape(null)}
          onPointerDown={(e) => {
            if (e.button !== 0 || e.isPrimary === false || dragRef.current) return;
            e.currentTarget.focus({ preventScroll: true });
            // while aligning, a drag moves the picture and a drag with shift held
            // scales it about the picture's centre.
            const st = usePackEditorStore.getState();
            if (st.alignBackdrop && st.fieldImage) {
              const [fx, fy] = pointerField(e);
              const gestureId = st.beginGesture();
              dragRef.current = {
                fx, fy, align: st.fieldImage.align, scaling: e.shiftKey,
                pointerId: e.pointerId, documentId: st.id, gestureId, image: st.fieldImage,
              };
              e.currentTarget.setPointerCapture?.(e.pointerId);
              if (e.currentTarget.style) e.currentTarget.style.cursor = "grabbing";
              return;
            }
            const hit = atPointer(e);
            st.selectShape(hit);
          }}
          onPointerUp={(e) => finishDrag(e.pointerId)}
          onPointerCancel={(e) => finishDrag(e.pointerId)}
          onLostPointerCapture={(e) => finishDrag(e.pointerId)}
        />
      </div>
      <FieldCoordinates canvasRef={canvasRef} getTransform={getTransform} documentKey={documentKey} />
      <PackViewControls view={{ ...view, togglePan }} />
    </div>
  );
}

function geomArea(g: Geom): number {
  if (g.kind === "rect") return Math.abs(g.maxM[0] - g.minM[0]) * Math.abs(g.maxM[1] - g.minM[1]);
  if (g.kind === "circle") return Math.PI * g.radiusM * g.radiusM;
  let a = 0;
  for (let i = 0, n = g.verticesM.length; i < n; i++) {
    const [x0, y0] = g.verticesM[i], [x1, y1] = g.verticesM[(i + 1) % n];
    a += x0 * y1 - x1 * y0;
  }
  return Math.abs(a) / 2;
}
