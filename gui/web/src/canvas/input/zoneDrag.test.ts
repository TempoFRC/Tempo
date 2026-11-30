import { describe, expect, it } from "vitest";
import { snapToCandidates } from "./snap";
import { MIN_ZONE_M, bandGrips, bandGripAt, draggedLegs, draggedShape, editableShape, gripAt, gripCursor, legSpan, resizeGrips, spannedRect,
  type ZoneShape } from "./zoneDrag";
import { zoneLegs } from "../../features/paths/pathLimits";
import type { FieldTransform } from "../view/transform";

// 50 px per metre, y up on the field and down on screen.
const t: FieldTransform = { scale: 50, minX: 0, maxX: 16, minY: 0, maxY: 8,
  fieldToPx: (x, y) => [x * 50, 400 - y * 50], pxToField: (px, py) => [px / 50, (400 - py) / 50] };
const rect: ZoneShape = { kind: "rect", minX: 4, minY: 1, maxX: 6, maxY: 3 };
const noSnap = () => null;
/** the shape, each number within a micrometre of `expected`. */
const expectShape = (shape: ZoneShape, expected: ZoneShape) => {
  expect(shape.kind).toBe(expected.kind);
  for (const [key, value] of Object.entries(expected)) if (typeof value === "number") expect((shape as Record<string, unknown>)[key]).toBeCloseTo(value, 6);
};

describe("editableShape", () => {
  it("takes rectangles, squares and circles with finite numbers, and nothing that names a pack zone", () => {
    expect(editableShape(rect)).toBe(rect);
    expect(editableShape({ kind: "circle", cx: 1, cy: 1, r: 0.5 })).not.toBeNull();
    expect(editableShape({ kind: "square", cx: 1, cy: 1, side: 2 })).not.toBeNull();
    expect(editableShape({ kind: "zone", id: "hub" })).toBeNull();
    expect(editableShape({ kind: "near", id: "hub", distM: 1 })).toBeNull();
    expect(editableShape({ kind: "rect", minX: 0, minY: 0, maxX: NaN, maxY: 1 })).toBeNull();
    expect(editableShape(null)).toBeNull();
  });
});

describe("spannedRect", () => {
  it("spans two corners in either order and keeps the smallest side", () => {
    expect(spannedRect({ x: 6, y: 3 }, { x: 4, y: 1 })).toEqual(rect);
    const thin = spannedRect({ x: 2, y: 2 }, { x: 5, y: 2 });
    expect(thin.maxY - thin.minY).toBeCloseTo(MIN_ZONE_M);
    expect(thin.minY).toBe(2);
  });
});

describe("grips", () => {
  it("a rectangle has four corner and four edge grips, a square four corners, a circle one on its rim", () => {
    expect(resizeGrips(rect, t)).toHaveLength(8);
    expect(resizeGrips({ kind: "square", cx: 5, cy: 2, side: 2 }, t)).toHaveLength(4);
    expect(resizeGrips({ kind: "circle", cx: 5, cy: 2, r: 1 }, t)).toEqual([{ part: { kind: "radius" }, px: 300, py: 300 }]);
  });

  it("a press on a corner picks the corner, at the center the move grip, and between them nothing", () => {
    const [cornerX, cornerY] = t.fieldToPx(6, 3);
    expect(gripAt(rect, t, cornerX + 3, cornerY, 1, true)?.part).toEqual({ kind: "edge", x: 1, y: 1 });
    expect(gripAt(rect, t, cornerX, cornerY, 1, false)).toBeNull();
    const [cx, cy] = t.fieldToPx(5, 2);
    expect(gripAt(rect, t, cx + 5, cy, 1, true)?.part).toEqual({ kind: "move" });
    expect(gripAt(rect, t, cx + 30, cy, 1, true)).toBeNull();
  });

  it("names the cursor by the direction the grip faces on screen", () => {
    expect(gripCursor({ kind: "move" }, rect, t)).toBe("move");
    expect(gripCursor({ kind: "edge", x: 1, y: 0 }, rect, t)).toBe("ew-resize");
    expect(gripCursor({ kind: "edge", x: 0, y: -1 }, rect, t)).toBe("ns-resize");
    // max x, max y is up and to the right on screen.
    expect(gripCursor({ kind: "edge", x: 1, y: 1 }, rect, t)).toBe("nesw-resize");
    expect(gripCursor({ kind: "edge", x: -1, y: 1 }, rect, t)).toBe("nwse-resize");
  });
});

describe("draggedShape", () => {
  it("a move carries the whole zone by the pointer's offset from the press", () => {
    expectShape(draggedShape(rect, { kind: "move" }, { x: 5.2, y: 2 }, { x: 7.2, y: 2.5 }, noSnap).shape,
      { kind: "rect", minX: 6, minY: 1.5, maxX: 8, maxY: 3.5 });
    expect(draggedShape({ kind: "circle", cx: 1, cy: 1, r: 0.5 }, { kind: "move" }, { x: 1, y: 1 }, { x: 2, y: 3 }, noSnap).shape)
      .toEqual({ kind: "circle", cx: 2, cy: 3, r: 0.5 });
  });

  it("a move snaps the zone's center to a waypoint's axis and names the guide", () => {
    const snap = (x: number, y: number) => snapToCandidates(x, y, [{ x: 8.05, y: 0 }]);
    const { shape, guides } = draggedShape(rect, { kind: "move" }, { x: 5, y: 2 }, { x: 8, y: 2 }, snap);
    expectShape(shape, { kind: "rect", minX: 7.05, maxX: 9.05, minY: 1, maxY: 3 });
    expect(guides).toEqual([expect.objectContaining({ axis: "x", at: 8.05 })]);
  });

  it("an edge grip moves that edge alone, and a corner past its opposite corner flips the rectangle", () => {
    expect(draggedShape(rect, { kind: "edge", x: 1, y: 0 }, { x: 6, y: 2 }, { x: 7.5, y: 9 }, noSnap).shape)
      .toEqual({ kind: "rect", minX: 4, minY: 1, maxX: 7.5, maxY: 3 });
    expect(draggedShape(rect, { kind: "edge", x: 1, y: 1 }, { x: 6, y: 3 }, { x: 3, y: 0 }, noSnap).shape)
      .toEqual({ kind: "rect", minX: 3, minY: 0, maxX: 4, maxY: 1 });
  });

  it("a resize snaps only the axes the grip moves", () => {
    const snap = (x: number, y: number) => snapToCandidates(x, y, [{ x: 7.05, y: 2.05 }]);
    const { shape, guides } = draggedShape(rect, { kind: "edge", x: 1, y: 0 }, { x: 6, y: 2 }, { x: 7, y: 2 }, snap);
    expect(shape).toMatchObject({ maxX: 7.05, minY: 1, maxY: 3 });
    expect(guides.map((g) => g.axis)).toEqual(["x"]);
  });

  it("a square stays square about its center, and a circle's rim sets its radius", () => {
    expect(draggedShape({ kind: "square", cx: 5, cy: 2, side: 2 }, { kind: "edge", x: 1, y: 1 }, { x: 6, y: 3 }, { x: 6.5, y: 3.2 }, noSnap).shape)
      .toEqual({ kind: "square", cx: 5, cy: 2, side: 3 });
    expect(draggedShape({ kind: "circle", cx: 5, cy: 2, r: 1 }, { kind: "radius" }, { x: 6, y: 2 }, { x: 5, y: 4.5 }, noSnap).shape)
      .toEqual({ kind: "circle", cx: 5, cy: 2, r: 2.5 });
  });
});

describe("speed zone legs", () => {
  it("finds the band's ends and the point halfway along it", () => {
    const grips = bandGrips([0, 0, 10, 0, 10, 30])!;
    expect(grips.start).toEqual({ px: 0, py: 0 });
    expect(grips.end).toEqual({ px: 10, py: 30 });
    expect(grips.move).toEqual({ px: 10, py: 10 });
    expect(bandGripAt([0, 0, 10, 0, 10, 30], 10, 12, 1, false)).toBe("move");
    expect(bandGripAt([0, 0, 10, 0, 10, 30], 1, 0, 1, false)).toBeNull();
    expect(bandGripAt([0, 0, 10, 0, 10, 30], 1, 0, 1, true)).toBe("start");
  });

  it("holds the end grips in from the band's ends, never past a quarter of its length", () => {
    expect(bandGrips([0, 0, 100, 0], 20)).toMatchObject({ start: { px: 20, py: 0 }, end: { px: 80, py: 0 }, move: { px: 50, py: 0 } });
    expect(bandGrips([0, 0, 40, 0], 20)).toMatchObject({ start: { px: 10, py: 0 }, end: { px: 30, py: 0 } });
  });

  it("a move shifts the legs and stops at the path's ends; an end grip never passes the other end", () => {
    expect(draggedLegs([2, 3], "move", 2, 3, 5)).toEqual([3, 4]);
    expect(draggedLegs([2, 3], "move", 2, 5, 5)).toEqual([4, 5]);
    expect(draggedLegs([2, 3], "move", 3, 1, 5)).toEqual([1, 2]);
    expect(draggedLegs([2, 3], "start", 2, 5, 5)).toEqual([3, 3]);
    expect(draggedLegs([2, 3], "end", 3, 1, 5)).toEqual([2, 2]);
    expect(draggedLegs([2, 3], "end", 3, 5, 5)).toEqual([2, 5]);
  });

  it("stores a span that covers exactly the legs it names", () => {
    const waypoints = [0, 3, 4, 7].map((x) => ({ x, y: 0, heading: "any" as const }));
    const fractions = [0, 3 / 7, 4 / 7, 1];
    for (const [first, last] of [[1, 1], [2, 2], [2, 3], [1, 3]]) {
      expect(zoneLegs({ waypoints }, legSpan(first, last, fractions), fractions)).toEqual(
        Array.from({ length: last - first + 1 }, (_, i) => first + i));
    }
  });
});
