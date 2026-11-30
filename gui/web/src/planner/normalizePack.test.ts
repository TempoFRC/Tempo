import { normalizePack } from "./normalizePack";

// representative pack with shapes
const FULL_PACK = JSON.stringify({
  length: 16.54,
  width: 8.21,
  shapes: [
    { cat: "obstacle", id: "reef", alliance: "red", shape: { type: "circle", r: 0.3 } },
    { cat: "terrain",  id: "ramp", alliance: null,  shape: { type: "rect", w: 1, h: 2 } },
  ],
});

test("normalizePack: length and width pass through", () => {
  const r = normalizePack(FULL_PACK);
  expect(r.length).toBe(16.54);
  expect(r.width).toBe(8.21);
});

test("normalizePack: shapes array passes through verbatim", () => {
  const r = normalizePack(FULL_PACK);
  expect(r.shapes).toHaveLength(2);
  expect(r.shapes[0]).toMatchObject({ cat: "obstacle", id: "reef", alliance: "red" });
  expect(r.shapes[1]).toMatchObject({ cat: "terrain",  id: "ramp", alliance: null });
});

test("normalizePack: missing shapes defaults to empty array", () => {
  const r = normalizePack(JSON.stringify({ length: 1, width: 1 }));
  expect(r.shapes).toEqual([]);
});
