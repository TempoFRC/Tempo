import { readFileSync } from "node:fs";
import { resolve } from "node:path";
import { describe, expect, it } from "vitest";
import { repoRoot } from "../../test/paths";
import { decideJoin, DEFAULT_JOIN_TOLERANCE, joinReachM, type JoinQuery } from "./flowJoins";
import { DEFAULT_ROBOT } from "../robot/robotStore";

type Triple = [number | string, number | string, number | string];
interface JoinCase {
  name: string;
  live: Triple;
  start: Triple;
  previous: [number, number] | null;
  compareHeading: boolean;
  differential: boolean;
  flow?: { travel: [number | string, number | string]; reachM: number | string };
  connect: boolean;
}
interface JoinFixture {
  defaultTolerance: [number, number];
  cases: JoinCase[];
  headingCompared: { previousEnd: "fixed" | "free" | "dynamic" | "none"; nextStart: "fixed" | "free"; compareHeading: boolean }[];
}

const fixture = JSON.parse(readFileSync(resolve(repoRoot, "tests/fixtures/sequencing/routeJoins.json"), "utf8")) as JoinFixture;
const finite = (values: readonly (number | string)[]): values is number[] => values.every((v) => typeof v === "number" && Number.isFinite(v));

/**
 * the join a robot standing at `live` makes, as the editor asks it: a route
 * ending there at rest, or ending moving along `flow.travel` into a straight
 * next route, so the join carries its full speed.
 */
function query(join: JoinCase, live: number[], start: number[]): JoinQuery {
  const travel = join.flow && finite(join.flow.travel) ? join.flow.travel : [0, 0];
  const length = Math.hypot(travel[0], travel[1]);
  const way = length > 0 ? [travel[0] / length, travel[1] / length] : [0, 0];
  return {
    end: { xM: live[0], yM: live[1] },
    before: { xM: live[0] - way[0], yM: live[1] - way[1] },
    endHeadingRad: join.compareHeading ? live[2] : null,
    start: { xM: start[0], yM: start[1], headingRad: start[2] },
    after: { xM: start[0] + way[0], yM: start[1] + way[1] },
    nextStartFree: !join.compareHeading,
    fraction: join.flow ? 1 : 0,
    tolerance: join.previous ?? fixture.defaultTolerance,
    differential: join.differential,
    reachM: join.flow && typeof join.flow.reachM === "number" ? join.flow.reachM : 0,
    topMps: [5, 5, 5],
    endVelocityMps: 0,
    accelMps2: 1,
    stops: false,
  };
}

describe("tests/fixtures/sequencing/routeJoins.json", () => {
  it("keeps the editor's default tolerance the fixture's", () => {
    expect(DEFAULT_JOIN_TOLERANCE).toEqual(fixture.defaultTolerance);
  });

  // the editor asks only about finite authored poses
  it.each(fixture.cases.filter((join) => finite(join.live) && finite(join.start)
    && (!join.flow || typeof join.flow.reachM === "number")).map((join) => [join.name, join] as const))(
    "decides %s as the bindings do", (_, join) => {
      const decided = decideJoin(query(join, join.live as number[], join.start as number[]));
      expect(decided.connect).toBe(join.connect);
      const flowing = !!join.flow && finite(join.flow.travel) && Math.hypot(...(join.flow.travel as number[])) > 0;
      if (!flowing) {
        // at rest the join test is the at-rest one
        expect(decided).toMatchObject({ flows: false, joins: false, capMps: 0, connectAtRest: join.connect });
      } else if (!join.connect) {
        // a route that ends moving passes through the start, carrying speed
        expect(decided).toMatchObject({ flows: true, joins: true });
        expect(decided.capMps).toBeGreaterThan(0);
        expect(decided.capMps).toBeLessThanOrEqual(5);
      } else {
        // either past the reach, into a drive to the start, or off the heading, from rest
        expect(decided.flows ? !decided.joins : decided.capMps === 0).toBe(true);
      }
    });

  it("ends a join at rest before a first leg that stops to turn for a crossing, as the core does", () => {
    const stops = (fixture as unknown as { exitStops: { first: { start: number[]; target: number[] }; next: { start: number[]; target: number[] };
      cases: { name: string; crossing: { target: number[] | null; heading: number | null } | null; legHeading: number | null; flows: boolean }[] } }).exitStops;
    for (const join of stops.cases) {
      const decided = decideJoin({
        end: { xM: stops.first.target[0], yM: stops.first.target[1] },
        before: { xM: stops.first.start[0], yM: stops.first.start[1] }, endHeadingRad: stops.first.start[2],
        start: { xM: stops.next.start[0], yM: stops.next.start[1], headingRad: stops.next.start[2] },
        after: { xM: stops.next.target[0], yM: stops.next.target[1] }, nextStartFree: join.legHeading === null,
        fraction: 1, tolerance: fixture.defaultTolerance, differential: false, reachM: 0.25,
        topMps: [5, 5, 5], endVelocityMps: 0, accelMps2: 1, stops: false,
        nextFirstLeg: { crossings: join.crossing ? [{ target: join.crossing.target as [number, number] | null, heading: join.crossing.heading }] : [],
          turns: join.legHeading !== null, faceTravel: false },
      });
      expect(decided.flows, join.name).toBe(join.flows);
      expect(decided.connect, join.name).toBe(false);
    }
    // the free-heading leg that flows through its crossing among them
    expect(stops.cases.some((join) => join.crossing?.target && join.legHeading === null && join.flows)).toBe(true);
  });

  it("compares headings as the bindings do", () => {
    const base = { name: "", live: [1, 0, 0], start: [1, 0, 1], previous: null, differential: false, connect: false } as const;
    for (const row of fixture.headingCompared.filter((row) => row.previousEnd !== "none")) {
      const join = query({ ...base, live: [...base.live], start: [...base.start], compareHeading: true }, [1, 0, 0], [1, 0, 1]);
      const decided = decideJoin({ ...join, endHeadingRad: row.previousEnd === "dynamic" ? null : 0, nextStartFree: row.nextStart === "free" });
      // the start faces a radian off the end: the heading decides the join only where it is compared
      expect(decided.connect).toBe(row.compareHeading);
    }
  });
});

describe("decideJoin", () => {
  const straight: JoinQuery = {
    end: { xM: 2, yM: 0 }, before: { xM: 0, yM: 0 }, endHeadingRad: 0,
    start: { xM: 2, yM: 0, headingRad: 0 }, after: { xM: 4, yM: 0 }, nextStartFree: false,
    fraction: 1, tolerance: DEFAULT_JOIN_TOLERANCE, differential: false, reachM: 0.25,
    topMps: [4, 3, 4.5], endVelocityMps: 0, accelMps2: 3, stops: false,
  };

  it("flows into the next route at the lower top speed scaled by the arrival's fraction, through any turn short of a reversal", () => {
    expect(decideJoin(straight)).toEqual({ flows: true, joins: true, connect: false, capMps: 3, connectAtRest: false });
    const turned = decideJoin({ ...straight, after: { xM: 3, yM: 1 }, fraction: 0.5 });
    expect(turned.flows).toBe(true);
    expect(turned.capMps).toBeCloseTo(0.5 * 3, 12);
    // a right angle is rounded, not stopped at
    expect(decideJoin({ ...straight, after: { xM: 2, yM: 2 } })).toMatchObject({ flows: true, capMps: 3 });
    // an end speed of the route's own caps it
    expect(decideJoin({ ...straight, endVelocityMps: 1 }).capMps).toBe(1);
  });

  it("stops where the next route turns back on the route before, where the arrival stops, and where the route must", () => {
    const rest = { flows: false, joins: false, connect: false, capMps: 0, connectAtRest: false };
    expect(decideJoin({ ...straight, after: { xM: 0, yM: 0 } })).toEqual(rest);
    expect(decideJoin({ ...straight, fraction: 0 })).toEqual(rest);
    expect(decideJoin({ ...straight, stops: true })).toEqual(rest);
  });

  it("passes a start within the moving handover distance without a connecting drive, and drives to one past it", () => {
    // 20 cm short along the travel: inside the 25 cm reach, outside the 5 cm tolerance
    expect(decideJoin({ ...straight, start: { xM: 2.2, yM: 0, headingRad: 0 }, after: { xM: 4.2, yM: 0 } }))
      .toMatchObject({ flows: true, joins: true, connect: false, connectAtRest: true });
    // at rest the same gap needs a drive to the start
    expect(decideJoin({ ...straight, fraction: 0, start: { xM: 2.2, yM: 0, headingRad: 0 } }))
      .toMatchObject({ flows: false, connect: true });
    // past the reach the route ends moving into the drive to the start, priced at its top speed
    const connecting = decideJoin({ ...straight, start: { xM: 3, yM: 0, headingRad: 0 } });
    expect(connecting).toMatchObject({ flows: true, joins: false, connect: true, capMps: 4 });
  });

  it("ends at rest and turns the robot where the next route starts off the heading the route ends on", () => {
    expect(decideJoin({ ...straight, start: { xM: 2, yM: 0, headingRad: 0.2 } }))
      .toEqual({ flows: false, joins: false, connect: true, capMps: 0, connectAtRest: true });
    // a start that names no heading takes the robot's
    expect(decideJoin({ ...straight, start: { xM: 2, yM: 0, headingRad: 0.2 }, nextStartFree: true }))
      .toMatchObject({ flows: true, joins: true, connect: false });
  });

  it("derives the moving handover distance as robot code does", () => {
    expect(joinReachM(DEFAULT_ROBOT)).toBeGreaterThanOrEqual(0.15);
  });
});
