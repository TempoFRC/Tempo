import { expect, test } from "vitest";
import { namedAreaBounds, resolvedPackShapes } from "./resolveShapes";
import type { PackShape } from "./packStore";

const shapes: PackShape[] = [
  { id: "hub", bucket: "obstacle", alliance: "blue", geom: { kind: "rect", minM: [2, 2], maxM: [4, 4] } },
  { id: "lane", bucket: "region", alliance: "blue", mirrorH: "lane-h", geom: { kind: "poly", verticesM: [[1, 1], [3, 1], [2, 2]] } },
] as PackShape[];
const pack = { origin: "alwaysBlue" as const, fieldLen: 16, fieldWid: 8, symmetry: "rotational" as const, shapes };

test("resolved shapes are computed once per shapes array and geometry", () => {
  const first = resolvedPackShapes(pack);
  const second = resolvedPackShapes({ ...pack, fieldCenter: [8, 4] });
  expect(second).toEqual(first);
  expect(second).not.toBe(first);
  expect(second[0]).toBe(first[0]);
  expect(first.map((shape) => [shape.id, shape.alliance])).toEqual([
    ["hub", "blue"], ["lane", "blue"], ["lane-h", "blue"], ["hub", "red"], ["lane", "red"], ["lane-h", "red"],
  ]);
});

test("a changed field geometry or symmetry resolves again", () => {
  const rotational = resolvedPackShapes(pack);
  const mirror = resolvedPackShapes({ ...pack, symmetry: "mirror" });
  expect(mirror[3].geom).toEqual({ kind: "rect", minM: [12, 2], maxM: [14, 4] });
  expect(rotational[3].geom).toEqual({ kind: "rect", minM: [12, 4], maxM: [14, 6] });
  expect(resolvedPackShapes({ ...pack, fieldLen: 20 })[3].geom).toEqual({ kind: "rect", minM: [16, 4], maxM: [18, 6] });
  expect(resolvedPackShapes({ ...pack, shapes: [...shapes] })).toEqual(rotational);
});

test("reordering a returned list leaves later lookups unchanged", () => {
  resolvedPackShapes(pack).reverse();
  expect(resolvedPackShapes(pack)[0].id).toBe("hub");
  expect(namedAreaBounds(pack, "lane")).toEqual({ min: [1, 1], max: [3, 2] });
});
