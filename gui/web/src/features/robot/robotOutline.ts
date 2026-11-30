// the robot's outline as each binding builds it from the footprint config the
// robot setup exports (RobotFootprint.of in Java and Python, RobotFootprint::of
// in C++): the frame, each side's bumper, and each corner square, chamfered or
// rounded, with its circumradius, the farthest outline point from the robot's
// center. The bindings' route field check (Composer.requireOnField) takes its
// slack from that circumradius, so the editor's check reads it here. The
// planner preview's footprint (planningFootprint) keeps square corners instead.
import type { CornerStyle, RobotConfig } from "./robotStore";
import { quantize } from "../../units/precision";
import { parseLengthInput } from "../../units/measurements";

/** arc steps on a rounded corner, as every binding samples it (five points per corner). */
const ROUND_CORNER_SEGMENTS = 4;

export interface RobotOutline {
  readonly vertices: readonly { readonly x_m: number; readonly y_m: number }[];
  readonly circumradiusM: number;
}

/** Footprint checks use the same millimeter lengths as generated robot configuration. */
function exported(value: string): number {
  const meters = parseLengthInput(value, "m") ?? Number.NaN;
  return quantize(meters);
}

/**
 * the outline robot code builds from `config`, or null where the exported
 * config would not build: a frame side that is not positive, a negative or
 * unreadable bumper, or a chamfer or rounded corner whose size is not positive.
 */
export function robotOutline(config: Pick<RobotConfig, "drivetrain" | "bumper">): RobotOutline | null {
  const length = exported(config.drivetrain.length), width = exported(config.drivetrain.width);
  const [front, back, left, right] = [config.bumper.front, config.bumper.back, config.bumper.left, config.bumper.right].map(exported);
  if (!(length > 0 && width > 0) || ![front, back, left, right].every((side) => side >= 0)) return null;
  const size = { square: 0, chamfer: exported(config.bumper.chamfer), round: exported(config.bumper.radius) };
  const style = (corner: keyof RobotConfig["bumper"]["corners"]): CornerStyle => config.bumper.perCorner ? config.bumper.corners[corner] : config.bumper.style;
  const xF = length / 2 + front, xB = -(length / 2 + back);
  const yL = width / 2 + left, yR = -(width / 2 + right);
  const vertices: { x_m: number; y_m: number }[] = [];
  // counter-clockwise from the front right, each corner with the direction the
  // outline arrives in (din) and leaves in (dout), as the bindings walk it.
  const corners: [number, number, number, number, number, number, CornerStyle][] = [
    [xF, yR, 1, 0, 0, 1, style("fr")],
    [xF, yL, 0, 1, -1, 0, style("fl")],
    [xB, yL, -1, 0, 0, -1, style("bl")],
    [xB, yR, 0, -1, 1, 0, style("br")],
  ];
  for (const [cx, cy, dinX, dinY, doutX, doutY, kind] of corners) {
    if (kind === "square") {
      vertices.push({ x_m: cx, y_m: cy });
      continue;
    }
    const t = size[kind];
    if (!(t > 0)) return null;
    if (kind === "chamfer") {
      vertices.push({ x_m: cx - dinX * t, y_m: cy - dinY * t }, { x_m: cx + doutX * t, y_m: cy + doutY * t });
      continue;
    }
    // the arc's center sits the radius in from both edges.
    const centerX = cx + (doutX - dinX) * t, centerY = cy + (doutY - dinY) * t;
    const v0x = cx - dinX * t - centerX, v0y = cy - dinY * t - centerY;
    for (let i = 0; i <= ROUND_CORNER_SEGMENTS; i++) {
      const a = (Math.PI / 2) * i / ROUND_CORNER_SEGMENTS;
      const cos = Math.cos(a), sin = Math.sin(a);
      vertices.push({ x_m: centerX + (v0x * cos - v0y * sin), y_m: centerY + (v0x * sin + v0y * cos) });
    }
  }
  const circumradiusM = Math.max(...vertices.map(({ x_m, y_m }) => Math.hypot(x_m, y_m)));
  return Number.isFinite(circumradiusM) && circumradiusM > 0 ? { vertices, circumradiusM } : null;
}
