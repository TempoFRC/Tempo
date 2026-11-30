// a bias handle drag, apart from the canvas: where the handle goes for each
// pointer position.
import { biasAlongHeading, biasFromHandle, biasHandles } from "../../features/paths/bias";
import type { Bias } from "../../features/paths/pathEditorStore";
import { snappedBias, type BiasHandleEnd } from "./biasHandle";

type Point = { x: number; y: number };

/**
 * the offset, in field meters, from the pointer to the handle end it pressed,
 * with `shown` the bias the handles were drawn at. The handle keeps that
 * offset for the whole drag, so a press anywhere on the grab dot moves
 * nothing until the pointer does.
 */
export function grabOffset(w: Point, shown: Bias, end: BiasHandleEnd, pointer: Point): Point {
  const tip = biasHandles(w, shown)[end];
  return { x: tip.x - pointer.x, y: tip.y - pointer.y };
}

/**
 * the bias a handle end held with `offset` and moved to `pointer` sets. It
 * depends on nothing but the waypoint and the pointer, so a plan landing
 * during the drag never moves the handle. `snap` rounds the direction to its
 * step; `headingRad` keeps a differential drive's start bias on its heading.
 */
export function draggedBias(w: Point, end: BiasHandleEnd, pointer: Point, offset: Point,
  options: { snap?: boolean; headingRad?: number } = {}): Bias {
  let bias = biasFromHandle(w, end, pointer.x + offset.x, pointer.y + offset.y);
  if (options.snap) bias = snappedBias(bias);
  if (options.headingRad != null) bias = biasAlongHeading(bias, options.headingRad);
  return bias;
}
