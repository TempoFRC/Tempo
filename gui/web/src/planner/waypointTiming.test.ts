import { describe, expect, it } from "vitest";
import type { PlanResult } from "./types";
import { validWaypointTimes, waypointDeparturesFor, waypointSamples, waypointTimesFor } from "./waypointTiming";

const positions = [{ x: 0, y: 0 }, { x: 2, y: 0 }, { x: 4, y: 0 }, { x: 2, y: 2 }, { x: 2, y: 0 }, { x: 6, y: 0 }];
const plan: PlanResult = {
  samples: new Float64Array(positions.flatMap(({ x, y }, i) => [i, x, y, 0, 1])),
  stride: 5, count: positions.length, duration: 5,
  waypointTimes: new Float64Array([0, 4, 5]),
};
const waypoints = [positions[0], positions[4], positions[5]];

describe("waypoint timing", () => {
  it("uses the authored visit even when an earlier route point has the same coordinates", () => {
    expect(waypointSamples(plan, waypoints)).toEqual([0, 4, 5]);
    expect(waypointTimesFor(plan, waypoints)).toEqual([0, 4, 5]);
  });

  it("preserves distinct waypoint times with fewer display samples than waypoints", () => {
    const sparse: PlanResult = {
      samples: new Float64Array([0, 0, 0, 0, 0, 5, 6, 0, 0, 0]),
      stride: 5, count: 2, duration: 5,
      waypointTimes: new Float64Array([0, 1, 4, 5]),
    };
    const points = [positions[0], positions[1], positions[4], positions[5]];
    expect(waypointTimesFor(sparse, points)).toEqual([0, 1, 4, 5]);
    expect(waypointSamples(sparse, points)).toEqual([0, 0, 1, 1]);
  });

  it("keeps coincident zero-duration waypoint occurrences", () => {
    const times = new Float64Array([0, 0, 0, 0]);
    expect(validWaypointTimes(times, 4, 0)).toBe(true);
    const stationary: PlanResult = {
      samples: new Float64Array([0, 2, 3, 0, 0, 0, 2, 3, 1, 0]),
      stride: 5, count: 2, duration: 0, waypointTimes: times,
    };
    expect(waypointTimesFor(stationary, Array(4).fill({ x: 2, y: 3 }))).toEqual([0, 0, 0, 0]);
  });

  it.each([
    [0, 5],
    [0, 4, 3],
    [0, NaN, 5],
    [0, Infinity, 5],
    [0, -1, 5],
    [1, 4, 5],
    [0, 4, 6],
  ])("rejects invalid waypoint times %j", (...times) => {
    expect(validWaypointTimes(new Float64Array(times), 3, 5)).toBe(false);
  });

  it("returns independent timing arrays", () => {
    const times = waypointTimesFor(plan, waypoints);
    times[1] = 0;
    expect(plan.waypointTimes![1]).toBe(4);
  });

  it("estimates old unannotated plans in order and anchors the endpoint", () => {
    const unannotated = { ...plan, waypointTimes: undefined };
    expect(waypointSamples(unannotated, positions)).toEqual([0, 1, 2, 3, 4, 5]);
    expect(waypointSamples({ ...unannotated, count: 0, duration: 0 }, waypoints)).toEqual([0, 0, 0]);
    expect(waypointTimesFor({ ...unannotated, count: 0, duration: 0 }, waypoints)).toEqual([0, 0, 0]);
    expect(waypointSamples(unannotated, [])).toEqual([]);
  });

  it("uses departure times only when they fit between ordered arrivals", () => {
    const held = { ...plan, waypointDepartures: new Float64Array([0, 4.5, 5]) };
    expect(waypointDeparturesFor(held, [0, 4, 5])).toEqual([0, 4.5, 5]);
    expect(waypointDeparturesFor({ ...held, waypointDepartures: new Float64Array([0, 6, 5]) }, [0, 4, 5])).toEqual([0, 4, 5]);
  });

  it("tolerates endpoint rounding without discarding interior departure times", () => {
    const held = { ...plan, duration: 2.3, waypointDepartures: new Float64Array([0, 0.6, 1.3, 2.3000000000000003]) };
    expect(waypointDeparturesFor(held, [0, 0.5, 1.1, 2.3])).toEqual([0, 0.6, 1.3, 2.3]);
  });
});
