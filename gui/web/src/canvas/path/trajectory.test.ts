import { sampleAt, interpAtTime } from "./trajectory";
import type { PlanResult } from "../../planner/types";

// 3 samples at t=0,1,2 along x=0,10,20
const plan: PlanResult = {
  samples: new Float64Array([0,0,0,0,0,  1,10,0,0,5,  2,20,0,0,0]),
  stride: 5, count: 3, duration: 2,
};

test("sampleAt reads a row", () => {
  expect(sampleAt(plan, 1)).toMatchObject({ t: 1, x: 10, speed: 5 });
});

test("interpAtTime lerps between samples", () => {
  expect(interpAtTime(plan, 0.5).x).toBeCloseTo(5);
  expect(interpAtTime(plan, 1.5).x).toBeCloseTo(15);
});

test("interpAtTime clamps", () => {
  expect(interpAtTime(plan, -1).x).toBeCloseTo(0);
  expect(interpAtTime(plan, 99).x).toBeCloseTo(20);
});

test.each([1, -1])("interpAtTime follows the short arc across the heading seam (direction %i)", (direction) => {
  const startT = 4.91096014752, endT = startT + 0.002188484914;
  const seam: PlanResult = {
    samples: new Float64Array([
      startT, 2, 6, direction * 3.140785952424001, 1,
      endT, 4, 8, direction * -3.1409948135397, 3,
    ]),
    stride: 5, count: 2, duration: endT,
  };
  const middle = interpAtTime(seam, (startT + endT) / 2);
  expect(middle.heading).toBeCloseTo(direction * 3.141488223031944, 10);
  expect(middle.x).toBeCloseTo(3);
  expect(middle.y).toBeCloseTo(7);
  expect(middle.speed).toBeCloseTo(2);
});


test("interpolation writes every field into one retained target", () => {
  const out = { t: -1, x: -1, y: -1, heading: -1, speed: -1 }, identities = new Set();
  for (let i = 0; i < 1000; i++) {
    const t = 2 * i / 999;
    identities.add(interpAtTime(plan, t, out));
    expect(out.x).toBeCloseTo(t * 10, 10);
    expect(out.speed).toBeCloseTo(5 * Math.min(t, 2 - t), 10);
  }
  expect(identities.size).toBe(1);
  expect(interpAtTime({ ...plan, count: 0 }, 1, out)).toBe(out);
  expect(out).toEqual({ t: 0, x: 0, y: 0, heading: 0, speed: 0 });
  expect(interpAtTime({ ...plan, count: 1, duration: 0 }, 10, out)).toBe(out);
  expect(out).toEqual({ t: 0, x: 0, y: 0, heading: 0, speed: 0 });
});
