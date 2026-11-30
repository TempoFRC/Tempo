import { useEffect, useMemo, useRef } from "react";
import { observeCanvasSize } from "../../canvas/view/observeCanvasSize";
import { makeTransform, type FieldOrigin, type FieldTransform } from "../../canvas/view/transform";
import { drawFieldBackdrop } from "../../canvas/field/fieldRender";
import { usePackStore, selectActivePackDoc, packDocView, type GamePack } from "../packs/packStore";
import { useTheme } from "../colors/colorStore";

interface ThumbPoint { x: number; y: number }

export interface FieldThumbRoute {
  waypoints: readonly ThumbPoint[];
  samples?: readonly number[] | null;
  connectWaypoints?: boolean;
  /** the path the route draws. */
  pathId?: string;
  /** the planned length in seconds: undefined while planning, null when there is no plan. */
  duration?: number | null;
}

interface Props {
  waypoints?: readonly ThumbPoint[];
  fieldLen: number;
  fieldWid: number;
  /** the route's colour; the theme's planned route by default. */
  shade?: string;
  samples?: readonly number[] | null;
  routes?: readonly FieldThumbRoute[];
  pack?: GamePack | null;
  label?: string;
}

const WP_COLOR = "#efefef";
const THUMB_PAD = 8;

/** a thumbnail's field fit, inset by its padding, with the field placed where the pack's origin puts it. */
export function thumbTransform(w: number, h: number, fieldLen: number, fieldWid: number, origin?: FieldOrigin): FieldTransform {
  return makeTransform(w, h, fieldLen, fieldWid, THUMB_PAD, origin);
}
const NO_POINTS: readonly ThumbPoint[] = [];

export function FieldThumb({ waypoints = NO_POINTS, fieldLen, fieldWid, shade: shadeProp, samples = null,
  routes, pack: suppliedPack, label = "Path preview" }: Props) {
  const ref = useRef<HTMLCanvasElement>(null);
  const theme = useTheme();
  const shade = shadeProp ?? theme.colors.trajectory;
  const activePackDoc = usePackStore(selectActivePackDoc);
  const pack = useMemo(() => suppliedPack !== undefined ? suppliedPack
    : activePackDoc ? packDocView(activePackDoc) : null, [suppliedPack, activePackDoc]);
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

      // home thumbnails show the field image beneath each route.
      const t = thumbTransform(w, h, fieldLen, fieldWid, pack?.origin);
      const px = t.fieldToPx;
      // onImageReady: the backdrop image decodes async; redraw this static
      // canvas once when it lands (RAF canvases repaint anyway).
      drawFieldBackdrop(ctx, t, { pack, fieldLen, fieldWid, detail: "thumb", showOverlays: false, onImageReady: draw });

      const dot = (point: ThumbPoint, color: string, radius: number) => {
        if (!Number.isFinite(point.x) || !Number.isFinite(point.y)) return;
        const [cx, cy] = px(point.x, point.y);
        ctx.fillStyle = color;
        ctx.beginPath();
        ctx.arc(cx, cy, radius, 0, Math.PI * 2);
        ctx.fill();
      };
      for (const route of routes ?? [{ waypoints, samples }]) {
        const line: Array<[number, number]> = [];
        const cached = route.samples;
        if (cached && cached.length >= 10 && cached.length % 5 === 0 && cached.every(Number.isFinite)) {
          for (let i = 0; i < cached.length; i += 5) line.push(px(cached[i + 1], cached[i + 2]));
        } else if (route.connectWaypoints !== false) {
          for (const point of route.waypoints) {
            if (Number.isFinite(point.x) && Number.isFinite(point.y)) line.push(px(point.x, point.y));
          }
        }
        if (line.length > 1) {
          ctx.strokeStyle = shade;
          ctx.lineWidth = 3;
          ctx.lineCap = "round";
          ctx.lineJoin = "round";
          ctx.beginPath();
          ctx.moveTo(line[0][0], line[0][1]);
          for (let i = 1; i < line.length; i++) ctx.lineTo(line[i][0], line[i][1]);
          ctx.stroke();
        }
        for (const waypoint of route.waypoints) dot(waypoint, WP_COLOR, 2.5);
      }
    };
    const stopObserving = observeCanvasSize(parent, draw);
    return () => { disposed = true; stopObserving(); };
  }, [waypoints, fieldLen, fieldWid, shade, samples, routes, pack, theme]);

  return <canvas ref={ref} role="img" aria-label={label} style={{ display: "block", width: "100%", height: "100%" }} />;
}
