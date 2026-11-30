// the start flag both fields draw: a small swallowtail flag on a pole standing
// on the start robot's footprint corner nearest the canvas's top right. The
// auto field flies it at the auto's start, the path field at the path's.
import type { FieldTransform } from "../view/transform";
import type { Box, Pose } from "../autoStepMarkers";
import { modScreen, type RobotSnap } from "../robot/robotArt";

/** the flag's pole height and pennant size, CSS px. */
const FLAG_POLE = 16, FLAG_W = 11, FLAG_H = 8;
/** the dark edge under the pole and the pennant, so the flag holds up over field art. */
const CASING = "rgba(8,10,14,0.55)";

/** metres from the drivetrain origin to each bumper edge. */
export interface Footprint { front: number; back: number; left: number; right: number }

export function footprintOf(snap: RobotSnap): Footprint {
  const { driveLenM: l, driveWidM: w, bumper: b } = snap;
  return { front: l / 2 + b.front, back: l / 2 + b.back, left: w / 2 + b.left, right: w / 2 + b.right };
}

/** the footprint's corners in px, placed as robotArt draws the footprint. */
export function footprintCorners(t: FieldTransform, pose: Pose, f: Footprint): [number, number][] {
  const [cx, cy] = t.fieldToPx(pose.x, pose.y);
  return ([[f.front, f.left], [f.front, -f.right], [-f.back, -f.right], [-f.back, f.left]] as const)
    .map(([x, y]) => modScreen(cx, cy, t.scale, pose.headingRad, x, y));
}

export interface StartFlag { x: number; y: number; top: number; box: Box }

/** the flag's pole stands on the footprint corner nearest the canvas's top right. */
export function startFlag(corners: readonly [number, number][], dpr: number): StartFlag {
  const [x, y] = corners.reduce((best, c) => c[0] - c[1] > best[0] - best[1] ? c : best);
  const top = y - FLAG_POLE * dpr, pad = 2 * dpr;
  const box: Box = { x0: x - pad, y0: top - pad, x1: x + FLAG_W * dpr + pad, y1: y + pad };
  return { x, y, top, box };
}

/** a small swallowtail flag in `color`, cased dark so it reads over the field. */
export function drawStartFlag(ctx: CanvasRenderingContext2D, flag: StartFlag, color: string, dpr: number) {
  const { x, y, top } = flag;
  const w = FLAG_W * dpr, h = FLAG_H * dpr;
  ctx.lineCap = "round"; ctx.lineJoin = "round";
  ctx.beginPath(); ctx.moveTo(x, y); ctx.lineTo(x, top);
  ctx.strokeStyle = CASING; ctx.lineWidth = 3.5 * dpr; ctx.stroke();
  ctx.strokeStyle = color; ctx.lineWidth = 1.5 * dpr; ctx.stroke();
  ctx.beginPath();
  ctx.moveTo(x, top); ctx.lineTo(x + w, top); ctx.lineTo(x + w - 3 * dpr, top + h / 2); ctx.lineTo(x + w, top + h); ctx.lineTo(x, top + h);
  ctx.closePath();
  ctx.strokeStyle = CASING; ctx.lineWidth = 2 * dpr; ctx.stroke();
  ctx.fillStyle = color; ctx.fill();
}
