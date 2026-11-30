// how a planned path draws on a field: the route line through every sample, a
// robot outline at each authored waypoint with its front edge marked, and a
// dot on each waypoint. The path editor and the auto field share these, so a
// drive on the auto field reads as the same path in its step's color.
import type { PlanResult } from "../../planner/types";
import type { RobotExtensionSpec } from "../../features/paths/pathEditorStore";
import type { FieldTransform } from "../view/transform";
import { draw as robotArtDraw, type RobotSnap } from "../robot/robotArt";

/** route line width, CSS px. */
export const ROUTE_LINE_PX = 3;
/** opacity of the waypoint robot outlines. */
export const WAYPOINT_ROBOT_ALPHA = 0.85;

/** every sample's pixel position, x then y. */
export function routePixels(plan: PlanResult, t: FieldTransform): Float64Array {
  const px = new Float64Array(plan.count * 2);
  for (let i = 0; i < plan.count; i++) {
    const [x, y] = t.fieldToPx(plan.samples[i * plan.stride + 1], plan.samples[i * plan.stride + 2]);
    px[i * 2] = x; px[i * 2 + 1] = y;
  }
  return px;
}

/**
 * the route line through `count` sample positions from routePixels, with
 * round caps. A color function strokes each segment on its own (segment i ends
 * at sample i). A single color strokes one path, so a translucent line keeps
 * one opacity where segments meet.
 */
export function drawRouteLine(ctx: CanvasRenderingContext2D, px: Float64Array, count: number, dpr: number,
  color: string | ((segment: number) => string), widthPx = ROUTE_LINE_PX) {
  ctx.lineWidth = widthPx * dpr; ctx.lineCap = "round";
  if (typeof color === "function") {
    for (let i = 1; i < count; i++) {
      ctx.strokeStyle = color(i);
      ctx.beginPath(); ctx.moveTo(px[i * 2 - 2], px[i * 2 - 1]); ctx.lineTo(px[i * 2], px[i * 2 + 1]); ctx.stroke();
    }
    return;
  }
  if (count < 2) return;
  ctx.save();
  ctx.lineJoin = "round"; ctx.strokeStyle = color;
  const path = routePath(px, count);
  if (path) ctx.stroke(path);
  else {
    ctx.beginPath(); ctx.moveTo(px[0], px[1]);
    for (let i = 1; i < count; i++) ctx.lineTo(px[i * 2], px[i * 2 + 1]);
    ctx.stroke();
  }
  ctx.restore();
}

const routePaths = new WeakMap<Float64Array, { count: number; path: Path2D }>();

/**
 * the line through the first `count` points of `px` as a Path2D, made once
 * per point list: a route is stroked several times a paint and again on
 * every paint its points stay the same. Null where the platform has no Path2D.
 */
function routePath(px: Float64Array, count: number): Path2D | null {
  if (typeof Path2D !== "function") return null;
  const known = routePaths.get(px);
  if (known && known.count === count) return known.path;
  const path = new Path2D();
  path.moveTo(px[0], px[1]);
  for (let i = 1; i < count; i++) path.lineTo(px[i * 2], px[i * 2 + 1]);
  routePaths.set(px, { count, path });
  return path;
}

export interface WaypointRobot {
  /** field metres. */
  x: number;
  y: number;
  headingRad: number;
  stroke: string;
  fill: string;
  extension?: RobotExtensionSpec | null;
  moduleAngles?: Record<string, number>;
  /** mark the front edge; false for a waypoint whose heading the planner picks. Defaults to true. */
  front?: boolean;
}

/** a footprint outline per waypoint, its front edge marked unless `front` is false, at `alpha`. */
export function drawWaypointRobots(ctx: CanvasRenderingContext2D, t: FieldTransform, robots: readonly WaypointRobot[],
  robot: RobotSnap, team: string, accent: string, alpha = WAYPOINT_ROBOT_ALPHA) {
  ctx.save(); ctx.globalAlpha = alpha;
  for (const r of robots) {
    const [wx, wy] = t.fieldToPx(r.x, r.y);
    robotArtDraw(ctx, wx, wy, t.scale, r.headingRad, robot, {
      team, accent, view: "footprint", chassisStroke: r.stroke, chassisFill: r.fill, front: r.front ?? true,
      extension: r.extension, moduleAngles: r.moduleAngles,
    });
  }
  ctx.restore();
}

/** a filled waypoint dot at pixel (x, y); `radius` comes from pointRadiusPx("waypoint"). */
export function drawWaypointDot(ctx: CanvasRenderingContext2D, x: number, y: number, radius: number, color: string) {
  ctx.beginPath(); ctx.arc(x, y, radius, 0, Math.PI * 2);
  ctx.fillStyle = color; ctx.fill();
}

/** a ring of `radius` around pixel (x, y): a point's selection or hover mark. */
export function drawPointRing(ctx: CanvasRenderingContext2D, x: number, y: number, radius: number, color: string, width: number) {
  ctx.beginPath(); ctx.arc(x, y, radius, 0, Math.PI * 2);
  ctx.strokeStyle = color; ctx.lineWidth = width; ctx.stroke();
}
