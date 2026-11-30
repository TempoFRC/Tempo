import { describe, expect, it, vi } from "vitest";
import { DEFAULT_ROBOT } from "../../features/robot/robotStore";
import { parse } from "../robot/robotArt";
import { makeTransform } from "../view/transform";
import { drawRotationHandle, hitRotationHandle, moveRotationDrag, rotatedAim, rotationChanged, rotationHandle, startRotationDrag } from "./rotationHandle";

const radians = (degrees: number) => degrees * Math.PI / 180;
const pose = { x: 8, y: 4, headingRad: 0 };
const at = (angle: number, radius = 1): [number, number] => [pose.x + radius * Math.cos(angle), pose.y + radius * Math.sin(angle)];

describe("rotation handle geometry", () => {
  it("draws and hit-tests a 50.625-degree arc at the supplied radius", () => {
    const handle = { x: 100, y: 100, radius: 100, angle: 0 };
    const ctx = document.createElement("canvas").getContext("2d")!;
    const arc = vi.spyOn(ctx, "arc");
    drawRotationHandle(ctx, handle, 1, "#ffc544", false);
    expect(arc).toHaveBeenCalledOnce();
    const [x, y, radius, start, end] = arc.mock.calls[0];
    expect([x, y, radius]).toEqual([100, 100, 100]);
    expect(start).toBeCloseTo(radians(-25.3125));
    expect(end).toBeCloseTo(radians(25.3125));
    const hitAt = (degrees: number) => hitRotationHandle(handle,
      handle.x + handle.radius * Math.cos(radians(degrees)), handle.y + handle.radius * Math.sin(radians(degrees)), 1);
    expect(hitAt(-25.3125)).toBe(true);
    expect(hitAt(25.3125)).toBe(true);
    expect(hitAt(-33.75)).toBe(false);
    expect(hitAt(33.75)).toBe(false);
  });

  it.each([1, 1.25, 2, 3])("clears asymmetric bumpers at DPR %s", (dpr) => {
    const robot = parse({ ...DEFAULT_ROBOT, drivetrain: { length: "30 in", width: "30 in" },
      bumper: { ...DEFAULT_ROBOT.bumper, front: "3.25 in", back: "4 in", left: "5 in", style: "chamfer" } });
    const t = makeTransform(1000 * dpr, 700 * dpr, 16, 8, 16 * dpr);
    const handle = rotationHandle(pose, robot, t, dpr);
    const largestCorner = Math.hypot(19 * 0.0254, 20 * 0.0254) * t.scale;
    expect(handle.radius).toBeGreaterThan(largestCorner + 11 * dpr);
    expect(hitRotationHandle(handle, handle.x + handle.radius, handle.y, dpr)).toBe(true);
    expect(hitRotationHandle(handle, handle.x + handle.radius + 6 * dpr, handle.y, dpr)).toBe(true);
    expect(hitRotationHandle(handle, handle.x + handle.radius + 8 * dpr, handle.y, dpr)).toBe(false);
    expect(hitRotationHandle(handle, handle.x, handle.y, dpr)).toBe(false);
    expect(hitRotationHandle(handle, handle.x - handle.radius, handle.y, dpr)).toBe(false);
  });

  it("places the arc on the robot's heading side with screen Y inverted", () => {
    const t = makeTransform(800, 600, 16, 8, 16);
    const handle = rotationHandle({ ...pose, headingRad: Math.PI / 2 }, parse(DEFAULT_ROBOT), t, 1);
    expect(handle.angle).toBeCloseTo(-Math.PI / 2);
    expect(hitRotationHandle(handle, handle.x, handle.y - handle.radius, 1)).toBe(true);
    expect(hitRotationHandle(handle, handle.x + handle.radius, handle.y, 1)).toBe(false);
  });
});

describe("rotation gestures", () => {
  it("preserves the grab offset anywhere on the arc", () => {
    const drag = startRotationDrag({ ...pose, headingRad: radians(10) }, 3, at(radians(35)));
    moveRotationDrag(drag, at(radians(80)), 60, false);
    expect(drag.headingRad).toBeCloseTo(radians(55));
    expect(drag.moved).toBe(true);
    expect(drag.pointerId).toBe(3);
  });

  it("crosses the angle wrap in either direction without a full-turn jump", () => {
    const drag = startRotationDrag(pose, 1, at(radians(179)));
    moveRotationDrag(drag, at(radians(-171)), 60, false);
    expect(drag.headingRad).toBeCloseTo(radians(10));
    moveRotationDrag(drag, at(radians(174)), 60, false);
    expect(drag.headingRad).toBeCloseTo(radians(-5));
  });

  it("snaps to 15 degrees without losing the unsnapped pointer angle", () => {
    const drag = startRotationDrag(pose, 1, at(0));
    moveRotationDrag(drag, at(radians(38)), 60, true);
    expect(drag.headingRad).toBeCloseTo(radians(45));
    moveRotationDrag(drag, at(radians(38)), 60, false);
    expect(drag.headingRad).toBeCloseTo(radians(38));
  });

  it("ignores click jitter and motion through the robot's center", () => {
    const drag = startRotationDrag(pose, 1, at(0));
    moveRotationDrag(drag, at(0.01), 60, false);
    expect(drag.moved).toBe(false);
    moveRotationDrag(drag, [pose.x, pose.y], 60, false);
    expect(drag.moved).toBe(false);
    moveRotationDrag(drag, at(Math.PI / 2), 60, false);
    expect(drag.headingRad).toBeCloseTo(Math.PI / 2);
  });

  it("rotates an aim point without changing its distance", () => {
    expect(rotatedAim(pose, { x: 11, y: 4 }, Math.PI / 2)).toEqual({ x: 8, y: 7 });
    expect(rotatedAim(pose, pose, Math.PI)).toEqual({ x: 7, y: 4 });
  });

  it("does not save an equivalent angle after returning to the original rotation", () => {
    const drag = startRotationDrag({ ...pose, headingRad: radians(270) }, 1, at(0));
    moveRotationDrag(drag, at(Math.PI / 2), 60, false);
    expect(rotationChanged(drag)).toBe(true);
    moveRotationDrag(drag, at(0), 60, false);
    expect(rotationChanged(drag)).toBe(false);
  });
});
