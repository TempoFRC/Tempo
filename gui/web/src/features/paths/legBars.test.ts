import { describe, it, expect } from "vitest";
import { legBarsFor } from "./legBars";

const THREE = [{ x: 1, y: 1 }, { x: 3, y: 1 }, { x: 5, y: 1 }];
// t,x,y,heading,speed per sample: leg 1 lasts 1 s, leg 2 lasts 2 s.
const PLAN = { samples: new Float64Array([0,1,1,0,0, 1,3,1,0,2, 3,5,1,0,0]), stride: 5, count: 3, duration: 3 };

describe("legBarsFor", () => {
  it("slices the plan's time at the sample nearest each waypoint", () => {
    expect(legBarsFor(PLAN, THREE)).toEqual([
      { index: 1, startS: 0, endS: 1 },
      { index: 2, startS: 1, endS: 3 },
    ]);
  });

  it("needs two waypoints to have a leg", () => {
    expect(legBarsFor(PLAN, [{ x: 1, y: 1 }])).toEqual([]);
    expect(legBarsFor(null, [])).toEqual([]);
  });

  it("gives equal shares over a unit span while there is no plan", () => {
    expect(legBarsFor(null, THREE)).toEqual([
      { index: 1, startS: 0, endS: 0.5 },
      { index: 2, startS: 0.5, endS: 1 },
    ]);
  });

  it("keeps bars monotonic when the spline doubles back, and the last one reaches the end", () => {
    // the middle waypoint sits nearest the last sample; the bar still starts where the previous ended.
    const back = [{ x: 1, y: 1 }, { x: 5, y: 1 }, { x: 3, y: 1 }];
    const plan = { samples: new Float64Array([0,1,1,0,0, 1,3,1,0,2, 3,5,1,0,0, 4,3,1,0,0]), stride: 5, count: 4, duration: 4 };
    const bars = legBarsFor(plan, back);
    expect(bars[0]).toEqual({ index: 1, startS: 0, endS: 3 });
    expect(bars[1].startS).toBe(3);
    expect(bars[1].endS).toBe(4);
  });

  it("gives repeated interior visits their own timeline intervals", () => {
    const waypoints = [{ x: 1, y: 4 }, { x: 8, y: 4 }, { x: 1, y: 4 }, { x: 8, y: 4 }, { x: 14, y: 4 }];
    const plan = {
      samples: new Float64Array(waypoints.flatMap(({ x, y }, i) => [i * 2, x, y, 0, 0])),
      stride: 5, count: 5, duration: 8,
    };
    expect(legBarsFor(plan, waypoints)).toEqual([
      { index: 1, startS: 0, endS: 2 },
      { index: 2, startS: 2, endS: 4 },
      { index: 3, startS: 4, endS: 6 },
      { index: 4, startS: 6, endS: 8 },
    ]);
  });
});
