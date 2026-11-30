import { formatMeasurement } from "../../units/measurements";
import { useSettingsStore } from "../../features/settings/settingsStore";
import type { RobotSnap } from "../robot/robotArt";
import type { FieldTransform } from "../view/transform";
import { UI_FONT_FAMILY } from "../../styles/fonts";

export interface RotationPose { x: number; y: number; headingRad: number; }
export interface RotationHandle { x: number; y: number; radius: number; angle: number; }
export interface RotationDrag {
  pose: RotationPose;
  pointerId: number;
  pointerStart: [number, number];
  pointerAngle: number;
  delta: number;
  headingRad: number;
  moved: boolean;
}

const HALF_ARC = 9 * Math.PI / 64;
const SNAP_RAD = Math.PI / 12;
export const rotationHint = () => `Drag to rotate. Shift snaps to ${formatMeasurement(SNAP_RAD, "rad", useSettingsStore.getState())}. Escape cancels.`;

function wrap(angle: number): number { return Math.atan2(Math.sin(angle), Math.cos(angle)); }

/** metres from the drivetrain origin to the farthest bumper corner, asymmetric bumpers included, at any heading. */
export function footprintReachM(robot: RobotSnap): number {
  return Math.hypot(robot.driveLenM / 2 + Math.max(robot.bumper.front, robot.bumper.back),
    robot.driveWidM / 2 + Math.max(robot.bumper.left, robot.bumper.right));
}

export function rotationHandle(pose: RotationPose, robot: RobotSnap, t: FieldTransform, dpr: number): RotationHandle {
  const [x, y] = t.fieldToPx(pose.x, pose.y);
  const [frontX, frontY] = t.fieldToPx(pose.x + Math.cos(pose.headingRad), pose.y + Math.sin(pose.headingRad));
  // the arc clears every bumper corner.
  const corner = footprintReachM(robot);
  return { x, y, radius: Math.max(28 * dpr, corner * t.scale + 12 * dpr), angle: Math.atan2(frontY - y, frontX - x) };
}

/** how far pixel (px, py) lies from the handle's arc, or null when it is off the handle. */
export function rotationHandleDistance(handle: RotationHandle, px: number, py: number, dpr: number): number | null {
  const dx = px - handle.x, dy = py - handle.y;
  const tolerance = 7 * dpr;
  const angle = wrap(Math.atan2(dy, dx) - handle.angle);
  const off = Math.abs(Math.hypot(dx, dy) - handle.radius);
  return off <= tolerance && Math.abs(angle) <= HALF_ARC + tolerance / handle.radius ? off : null;
}

export function hitRotationHandle(handle: RotationHandle, px: number, py: number, dpr: number): boolean {
  return rotationHandleDistance(handle, px, py, dpr) != null;
}

export function startRotationDrag(pose: RotationPose, pointerId: number, at: [number, number]): RotationDrag {
  return { pose, pointerId, pointerStart: at, pointerAngle: Math.atan2(at[1] - pose.y, at[0] - pose.x),
    delta: 0, headingRad: pose.headingRad, moved: false };
}

export function moveRotationDrag(drag: RotationDrag, at: [number, number], cssScale: number, snap: boolean): void {
  const dx = at[0] - drag.pose.x, dy = at[1] - drag.pose.y;
  if (Math.hypot(dx, dy) * cssScale < 6) return;
  if (!drag.moved && Math.hypot(at[0] - drag.pointerStart[0], at[1] - drag.pointerStart[1]) * cssScale < 3) return;
  const angle = Math.atan2(dy, dx);
  drag.delta += wrap(angle - drag.pointerAngle);
  drag.pointerAngle = angle;
  const heading = drag.pose.headingRad + drag.delta;
  drag.headingRad = wrap(snap ? Math.round(heading / SNAP_RAD) * SNAP_RAD : heading);
  drag.moved = true;
}

export function rotationChanged(drag: RotationDrag): boolean {
  return drag.moved && Math.abs(wrap(drag.headingRad - drag.pose.headingRad)) > 1e-9;
}

export function rotatedAim(pose: RotationPose, aim: { x: number; y: number }, heading: number) {
  // A coincident aim point needs a nonzero radius to represent a heading.
  const distance = Math.hypot(aim.x - pose.x, aim.y - pose.y) || 1;
  return { x: pose.x + distance * Math.cos(heading), y: pose.y + distance * Math.sin(heading) };
}

export function drawRotationHandle(ctx: CanvasRenderingContext2D, handle: RotationHandle, dpr: number,
  accent: string, active: boolean, headingRad?: number): void {
  const { x, y, radius, angle } = handle;
  ctx.save();
  ctx.strokeStyle = accent;
  ctx.lineWidth = (active ? 2.5 : 1.75) * dpr;
  ctx.lineCap = "round"; ctx.lineJoin = "round";
  ctx.globalAlpha = active ? 1 : 0.8;
  ctx.beginPath(); ctx.arc(x, y, radius, angle - HALF_ARC, angle + HALF_ARC); ctx.stroke();
  for (const direction of [-1, 1]) {
    const end = angle + direction * HALF_ARC;
    const ex = x + radius * Math.cos(end), ey = y + radius * Math.sin(end);
    const tangent = end + direction * Math.PI / 2;
    const size = 6 * dpr;
    ctx.beginPath();
    ctx.moveTo(ex - size * Math.cos(tangent - 0.55), ey - size * Math.sin(tangent - 0.55));
    ctx.lineTo(ex, ey);
    ctx.lineTo(ex - size * Math.cos(tangent + 0.55), ey - size * Math.sin(tangent + 0.55));
    ctx.stroke();
  }
  if (headingRad != null) {
    const label = formatMeasurement(headingRad, "rad", useSettingsStore.getState());
    const lx = x + (radius + 26 * dpr) * Math.cos(angle), ly = y + (radius + 26 * dpr) * Math.sin(angle);
    ctx.font = `500 ${12 * dpr}px ${UI_FONT_FAMILY}`;
    ctx.textAlign = "center"; ctx.textBaseline = "middle";
    const width = ctx.measureText(label).width + 12 * dpr;
    ctx.fillStyle = "#181818"; ctx.fillRect(lx - width / 2, ly - 10 * dpr, width, 20 * dpr);
    ctx.fillStyle = accent; ctx.fillText(label, lx, ly);
  }
  ctx.restore();
}
