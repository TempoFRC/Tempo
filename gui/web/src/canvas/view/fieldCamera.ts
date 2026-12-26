import { fieldBounds, makeTransform, type FieldOrigin, type FieldTransform } from "./transform";
import type { BlueEnd } from "./fieldFrame";

/** the whole field, the half of the route's own alliance, or a named half whatever the route's alliance. */
export type FieldFocus = "full" | "alliance" | "blue" | "red";
export type AuthoringAlliance = "blue" | "red" | "neutral";
export interface FieldCamera { x: number; y: number; zoom: number; }
export interface CameraFrame {
  width: number; height: number;
  fieldLen: number; fieldWid: number;
  margin: number;
  /** the margin above and below the field, where a screen floats bars over the canvas; `margin` when absent. */
  marginY?: number;
  origin?: FieldOrigin;
  /** the end of x the blue half is on; low when absent. */
  blueEnd?: BlueEnd;
}

export const MIN_FIELD_ZOOM = 0.5;
export const MAX_FIELD_ZOOM = 8;
const clamp = (value: number, min: number, max: number) => Math.max(min, Math.min(max, value));
const baseTransform = (f: CameraFrame) => makeTransform(f.width, f.height, f.fieldLen, f.fieldWid, f.margin, f.origin, f.marginY);
const marginY = (f: CameraFrame) => f.marginY ?? f.margin;

/** camera centers use field coordinates; zoom is relative to the full-field fit. */
export function fitFieldCamera(f: CameraFrame, focus: FieldFocus = "full", alliance: AuthoringAlliance = "blue"): FieldCamera {
  const b = fieldBounds(f.fieldLen, f.fieldWid, f.origin);
  const side = focus === "blue" || focus === "red" ? focus : focus === "alliance" ? alliance : "neutral";
  const half = side !== "neutral";
  const spanX = half ? f.fieldLen / 2 : f.fieldLen;
  const scale = Math.max(1e-6, Math.min((f.width - 2 * f.margin) / spanX, (f.height - 2 * marginY(f)) / f.fieldWid));
  const lowHalf = (side === "blue") === (f.blueEnd !== "high");
  return {
    x: b.minX + f.fieldLen * (half ? lowHalf ? 0.25 : 0.75 : 0.5),
    y: (b.minY + b.maxY) / 2,
    zoom: clamp(scale / baseTransform(f).scale, MIN_FIELD_ZOOM, MAX_FIELD_ZOOM),
  };
}

export function constrainFieldCamera(f: CameraFrame, camera: FieldCamera): FieldCamera {
  const b = fieldBounds(f.fieldLen, f.fieldWid, f.origin);
  const fallback = fitFieldCamera(f);
  return {
    x: Number.isFinite(camera.x) ? clamp(camera.x, b.minX, b.maxX) : fallback.x,
    y: Number.isFinite(camera.y) ? clamp(camera.y, b.minY, b.maxY) : fallback.y,
    zoom: Number.isFinite(camera.zoom) ? clamp(camera.zoom, MIN_FIELD_ZOOM, MAX_FIELD_ZOOM) : 1,
  };
}

/** rendering and hit-testing share this inverse pair; field bounds remain physical bounds. */
export function cameraTransform(f: CameraFrame, camera: FieldCamera): FieldTransform {
  const c = constrainFieldCamera(f, camera);
  const scale = baseTransform(f).scale * c.zoom;
  return {
    ...fieldBounds(f.fieldLen, f.fieldWid, f.origin), scale,
    fieldToPx: (x, y) => [f.width / 2 + (x - c.x) * scale, f.height / 2 - (y - c.y) * scale],
    pxToField: (x, y) => [c.x + (x - f.width / 2) / scale, c.y - (y - f.height / 2) / scale],
  };
}

export function zoomFieldCamera(f: CameraFrame, camera: FieldCamera, factor: number, anchor: [number, number]): FieldCamera {
  const c = constrainFieldCamera(f, camera);
  if (!Number.isFinite(factor) || factor <= 0 || !anchor.every(Number.isFinite)) return c;
  const [x, y] = cameraTransform(f, c).pxToField(...anchor);
  const zoom = clamp(c.zoom * factor, MIN_FIELD_ZOOM, MAX_FIELD_ZOOM);
  const scale = baseTransform(f).scale * zoom;
  return constrainFieldCamera(f, {
    x: x - (anchor[0] - f.width / 2) / scale,
    y: y + (anchor[1] - f.height / 2) / scale,
    zoom,
  });
}

export function panFieldCamera(f: CameraFrame, camera: FieldCamera, dx: number, dy: number): FieldCamera {
  const c = constrainFieldCamera(f, camera);
  if (!Number.isFinite(dx) || !Number.isFinite(dy)) return c;
  const scale = cameraTransform(f, c).scale;
  return constrainFieldCamera(f, { x: c.x - dx / scale, y: c.y + dy / scale, zoom: c.zoom });
}

export function fitPointsCamera(f: CameraFrame, points: readonly { x: number; y: number }[]): FieldCamera {
  const valid = points.filter((p) => Number.isFinite(p.x) && Number.isFinite(p.y));
  if (!valid.length) return fitFieldCamera(f);
  let minX = Infinity, minY = Infinity, maxX = -Infinity, maxY = -Infinity;
  for (const p of valid) {
    minX = Math.min(minX, p.x); minY = Math.min(minY, p.y);
    maxX = Math.max(maxX, p.x); maxY = Math.max(maxY, p.y);
  }
  // half a meter around the route leaves room for waypoint handles and robot outlines.
  const scale = Math.max(1e-6, Math.min(
    (f.width - 2 * f.margin) / Math.max(1.5, maxX - minX + 1),
    (f.height - 2 * marginY(f)) / Math.max(1.5, maxY - minY + 1),
  ));
  return constrainFieldCamera(f, { x: (minX + maxX) / 2, y: (minY + maxY) / 2, zoom: scale / baseTransform(f).scale });
}
