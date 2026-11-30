import type { RobotConfig } from "./robotStore";
import { parseLengthInput } from "../../units/measurements";
import { correctlyRoundedHypot } from "./correctlyRoundedHypot";

export interface PlanningFootprint {
  readonly vertices: readonly { readonly x_m: number; readonly y_m: number }[];
  readonly radiusM: number;
}

/** the dimension texts the last footprint was made from, and that footprint. */
let measuredFrom: readonly string[] = [];
let measured: PlanningFootprint | null = null;

/** bumper-inclusive bounds about the drivetrain origin, conservative at rounded or chamfered corners. */
export function planningFootprint(config: RobotConfig): PlanningFootprint | null {
  const texts = [config.drivetrain.length, config.drivetrain.width, config.bumper.front, config.bumper.back, config.bumper.left, config.bumper.right];
  if (texts.length === measuredFrom.length && texts.every((text, i) => text === measuredFrom[i])) return measured;
  measured = footprintOf(texts);
  measuredFrom = texts;
  return measured;
}

function footprintOf(texts: readonly string[]): PlanningFootprint | null {
  const [length, width, ...sides] = texts.map((value) => parseLengthInput(value, "m") ?? NaN);
  if (![length, width, ...sides].every(Number.isFinite) || length <= 0 || width <= 0 || sides.some(side => side < 0)) return null;
  const [front, back, left, right] = sides;
  const vertices = [
    { x_m: length / 2 + front, y_m: width / 2 + left },
    { x_m: -length / 2 - back, y_m: width / 2 + left },
    { x_m: -length / 2 - back, y_m: -width / 2 - right },
    { x_m: length / 2 + front, y_m: -width / 2 - right },
  ];
  const radiusM = Math.max(...vertices.map(({ x_m, y_m }) => correctlyRoundedHypot(x_m, y_m)));
  return Number.isFinite(radiusM) ? { vertices, radiusM } : null;
}
