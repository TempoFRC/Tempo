import { describe, expect, it } from "vitest";
import { EDITOR_FRAME_IDENTITY, exitHeading, pathRoute } from "./pathRoute";
import { decideJoin, DEFAULT_JOIN_TOLERANCE } from "./flowJoins";
import { summarizeSetlistRoute } from "./routeSummary";
import { buildNamedCommandLookup } from "../bindings/commandLookup";
import { DEFAULT_ROBOT, useRobotStore } from "../robot/robotStore";
import type { PathProject } from "../../workspace/projectStore";
import type { RotTarget, Waypoint } from "../paths/pathEditorStore";
import type { SetlistNode } from "./tree";

const at = (x: number, y: number, heading: Waypoint["heading"] = "any"): Waypoint => ({ x, y, heading });
const path = (id: string, waypoints: Waypoint[], rotTargets?: RotTarget[]): PathProject => ({
  id, name: id, createdAt: 0, updatedAt: 0, fieldLen: 16, fieldWid: 8, maxV: 4, maxA: 3, maxC: 8, waypoints,
  ...(rotTargets ? { rotTargets } : {}),
});
const deg = (d: number) => d * Math.PI / 180;

describe("exitHeading", () => {
  it("ends a path on hold at the last fixed heading before it", () => {
    expect(exitHeading(path("p", [at(0, 0, { fixedRad: 0.3 }), at(1, 0), at(2, 0)]))).toBe(0.3);
    expect(exitHeading(path("p", [at(0, 0, { fixedRad: 0.3 }), at(1, 0, { fixedRad: 1 }), at(2, 0)]))).toBe(1);
    // a start with no fixed heading starts at 0.
    expect(exitHeading(path("p", [at(0, 0), at(1, 0)]))).toBe(0);
    expect(exitHeading(path("p", [at(0, 0, { facePoint: { x: 5, y: 5 } }), at(1, 0)]))).toBe(0);
  });

  it("carries angle rotation targets, and ends a leg on its fixed heading after them", () => {
    const targets = (list: Partial<RotTarget>[]) => list.map((t, i) => ({ id: `rt${i}`, kind: "angle", segment: 1, at: 0.5, rad: 0, ...t }) as RotTarget);
    const two = [at(0, 0, { fixedRad: 0 }), at(1, 0)];
    expect(exitHeading(path("p", two, targets([{ at: 0.4, rad: 90 * (Math.PI / 180) }, { at: 0.2, rad: 45 * (Math.PI / 180) }])))).toBeCloseTo(deg(90));
    expect(exitHeading(path("p", [at(0, 0), at(1, 0, { fixedRad: 1 })], targets([{ at: 1, rad: 90 * (Math.PI / 180) }])))).toBe(1);
    // a target in an earlier leg carries through a later leg on hold.
    expect(exitHeading(path("p", [...two, at(2, 0)], targets([{ segment: 1, rad: 30 * (Math.PI / 180) }])))).toBeCloseTo(deg(30));
    // a target pinned to a leg that does not exist is left out, as the emitter leaves it out.
    expect(exitHeading(path("p", two, targets([{ segment: 0, rad: 30 * (Math.PI / 180) }, { segment: 5, rad: 60 * (Math.PI / 180) }])))).toBe(0);
  });

  it("has no exit heading when the last leg aims at a point with no fixed heading", () => {
    const facing = { id: "aim", segment: 1, at: 0.5, kind: "aim", until: 1, aimX: 4, aimY: 4 } as RotTarget;
    expect(exitHeading(path("p", [at(0, 0, { fixedRad: 0 }), at(1, 0, { facePoint: { x: 4, y: 4 } })]))).toBeNull();
    expect(exitHeading(path("p", [at(0, 0, { fixedRad: 0 }), at(1, 0)], [facing]))).toBeNull();
    // a fixed heading in the same leg still ends it.
    expect(exitHeading(path("p", [at(0, 0), at(1, 0, { fixedRad: 1 })], [facing]))).toBe(1);
    // legs that hold after an aim hold the heading the aim left, until a fixed heading sets one.
    expect(exitHeading(path("p", [at(0, 0, { fixedRad: 0.5 }), at(1, 0), at(2, 0)], [facing]))).toBeNull();
    expect(exitHeading(path("p", [at(0, 0, { fixedRad: 0.5 }), at(1, 0, { facePoint: { x: 4, y: 4 } }), at(2, 0), at(3, 0)]))).toBeNull();
    expect(exitHeading(path("p", [at(0, 0, { fixedRad: 0.5 }), at(1, 0), at(2, 0, { fixedRad: 1 }), at(3, 0)], [facing]))).toBe(1);
    expect(exitHeading(path("p", [at(0, 0), at(1, 0, { facePoint: { x: 4, y: 4 } })],
      [{ id: "angle", kind: "angle", segment: 1, at: 0.5, rad: 45 * (Math.PI / 180) }]))).toBeCloseTo(deg(45));
  });
});

describe("exitHeading on a differential robot", () => {
  it("hands no heading from a point aim to the legs after it", () => {
    const facing = { id: "aim", segment: 1, at: 0.5, kind: "aim", until: 1, aimX: 4, aimY: 4 } as RotTarget;
    expect(exitHeading(path("p", [at(0, 0, { fixedRad: 0.5 }), at(1, 0), at(2, 0)], [facing]), true)).toBe(0.5);
    // Differential control couples heading to travel and ignores point aims.
    expect(exitHeading(path("p", [at(0, 0, { fixedRad: 0 }), at(1, 0)], [facing]), true)).toBe(0);
  });
});

describe("pathRoute", () => {
  it("starts where the emitted startAt() does and shares one frame identity", () => {
    expect(pathRoute(path("p", []))).toBeUndefined();
    expect(pathRoute(undefined)).toBeUndefined();
    expect(pathRoute({ ...path("p", [at(1, 2), at(3, 4, { fixedRad: 1 })]), origin: "red" })).toMatchObject({
      id: "p", name: "p", entry: { xM: 1, yM: 2, headingRad: 0 }, exit: { xM: 3, yM: 4, headingRad: 1 },
      originAlliance: "red", frameIdentity: EDITOR_FRAME_IDENTITY, allianceGeometry: { fieldLen: 16, fieldWid: 8, origin: "alwaysBlue" },
    });
  });

  it("reads what the joins read of its ends: where it arrives from and leaves for, its last arrival and its limits", () => {
    const route = pathRoute(path("p", [at(1, 2), at(3, 2), at(3, 4, { fixedRad: 1 })]))!;
    expect(route.exitJoin).toMatchObject({ before: { xM: 3, yM: 2 }, fraction: 1, toleranceM: 0.05,
      toleranceRad: 3 * (Math.PI / 180), topMps: 4, accelMps2: 3, endVelocityMps: 0, stops: false });
    expect(route.entryJoin).toMatchObject({ after: { xM: 3, yM: 2 }, headingFree: true, topMps: 4, stayWithin: false, runsBefore: false });
    const shaped = path("p", [{ ...at(1, 2), bias: { dirRad: Math.PI / 2, reachM: 0.5 } },
      { ...at(3, 2, { fixedRad: 0 }), keepIn: { kind: "circle", cx: 2, cy: 2, r: 3 } },
      { ...at(3, 4), bias: { dirRad: 0, reachM: 0.5 }, junction: { type: "smooth", fraction: 0.5 },
        tolerance: { transM: 0.1, rotRad: 0.2 }, arriveWith: { command: "score" } }]);
    // a bias sets the way the route leaves its start and arrives at its end.
    expect(pathRoute(shaped)!.entryJoin).toMatchObject({ after: { xM: 1, yM: 2.5 }, headingFree: false, stayWithin: true });
    expect(pathRoute(shaped)!.exitJoin).toMatchObject({ before: { xM: 2.5, yM: 4 }, fraction: 0.5,
      toleranceM: 0.1, toleranceRad: 0.2, stops: true });
    // a stop at the last waypoint carries nothing through the join.
    const stopped = path("p", [at(1, 2), { ...at(3, 2), junction: { type: "stop" } }]);
    expect(pathRoute(stopped)!.exitJoin).toMatchObject({ fraction: 0, stops: false });
  });

  it("ends a route on the heading its last crossing holds, and carries it through the legs that hold after it", () => {
    const crossing = (headingRad?: number) => ({ terrainId: "bump", allowanceM: 0,
      target: { xM: 2, yM: 0, ...(headingRad === undefined ? {} : { headingRad }) } });
    const crossed = path("p", [at(0, 0, { fixedRad: Math.PI }), { ...at(4, 0), crossings: [crossing(0)] }]);
    expect(exitHeading(crossed)).toBe(0);
    expect(exitHeading({ ...crossed, waypoints: [...crossed.waypoints, at(5, 1)] })).toBe(0);
    // a leg that turns on its own ends where it turns to.
    expect(exitHeading({ ...crossed, waypoints: [...crossed.waypoints, at(5, 1, { fixedRad: 1 })] })).toBe(1);
    // a crossing that names no heading holds the one the robot enters it with.
    expect(exitHeading(path("p", [at(0, 0, { fixedRad: Math.PI }), { ...at(4, 0), crossings: [crossing()] }]))).toBe(Math.PI);
    // the core reads the crossings of the last leg and the first for the join
    expect(pathRoute(crossed)!.exitJoin!.lastLeg).toEqual({ crossings: [{ target: [2, 0], heading: 0 }], turns: false, faceTravel: false });
    expect(pathRoute(crossed)!.entryJoin!.firstLeg).toEqual({ crossings: [{ target: [2, 0], heading: 0 }], turns: false, faceTravel: false });
    // and ends the join at rest at a crossing that holds a heading, after the route or before it
    const join = (leg: "lastLeg" | "nextFirstLeg") => decideJoin({ end: { xM: 4, yM: 0 }, before: { xM: 0, yM: 0 }, endHeadingRad: 0,
      start: { xM: 4, yM: 0, headingRad: 0 }, after: { xM: 6, yM: 0 }, nextStartFree: false, fraction: 1,
      tolerance: DEFAULT_JOIN_TOLERANCE, differential: false, reachM: 0.25, topMps: [4, 4, 4], endVelocityMps: 0, accelMps2: 3,
      stops: false, [leg]: pathRoute(crossed)!.exitJoin!.lastLeg });
    expect(join("lastLeg").flows).toBe(false);
    expect(join("nextFirstLeg").flows).toBe(false);
  });

  it("ends at rest at a crossing on a differential robot's last leg, which faces its travel", () => {
    const unheaded = path("p", [at(0, 0, { fixedRad: 0 }), { ...at(4, 0), crossings: [{ terrainId: "bump", allowanceM: 0, target: { xM: 2, yM: 0 } }] }]);
    const flows = () => decideJoin({ end: { xM: 4, yM: 0 }, before: { xM: 0, yM: 0 }, endHeadingRad: 0,
      start: { xM: 4, yM: 0, headingRad: 0 }, after: { xM: 6, yM: 0 }, nextStartFree: false, fraction: 1,
      tolerance: DEFAULT_JOIN_TOLERANCE, differential: false, reachM: 0.25, topMps: [4, 4, 4], endVelocityMps: 0, accelMps2: 3,
      stops: false, lastLeg: pathRoute(unheaded)!.exitJoin!.lastLeg }).flows;
    expect(flows()).toBe(true);
    const config = useRobotStore.getState().config;
    useRobotStore.setState({ config: { ...config, drivetrainType: "differential" } });
    try {
      expect(flows()).toBe(false);
    } finally {
      useRobotStore.setState({ config });
    }
  });

  it("connects a path that starts facing away from where a path ending on hold still faces", () => {
    const paths: Record<string, PathProject> = {
      a: path("a", [at(0, 0, { fixedRad: 0 }), at(5, 1)]),
      b: path("b", [at(5, 1, { fixedRad: Math.PI / 2 }), at(6, 1, { fixedRad: Math.PI / 2 })]),
    };
    const root: SetlistNode = { kind: "group", id: "root", type: "sequence", children: [
      { kind: "composer", id: "s1", composerId: "a" }, { kind: "composer", id: "s2", composerId: "b" },
    ] };
    const lookup = { composerRoute: (id: string) => pathRoute(paths[id]), setlistRoot: () => undefined,
      namedCommands: buildNamedCommandLookup(DEFAULT_ROBOT) };
    expect(summarizeSetlistRoute(root, lookup).connections).toEqual([expect.objectContaining({
      nodeId: "s2", from: { xM: 5, yM: 1, headingRad: 0 }, distanceM: 0, headingRad: Math.PI / 2,
    })]);
    // a differential drive leaves the heading to the path, so a heading-only gap needs no drive.
    expect(summarizeSetlistRoute(root, { ...lookup, differential: true }).connections).toEqual([]);
    // a path whose first waypoint names no heading starts from the robot's.
    paths.b = path("b", [at(5, 1, { fixedRad: Math.PI / 2 }), at(6, 1)]);
    expect(summarizeSetlistRoute(root, lookup).connections).toEqual([]);
    paths.b = path("b", [at(6, 1, { fixedRad: Math.PI / 2 }), at(7, 1)]);
    expect(summarizeSetlistRoute(root, { ...lookup, differential: true }).connections)
      .toEqual([expect.objectContaining({ nodeId: "s2", distanceM: 1 })]);
  });
  it("reads endpoints and headings at the precision the generated code writes them", () => {
    const route = pathRoute(path("p", [at(1.00049, 2.00051, { fixedRad: 0.40004 }), at(3.12345, 4, { fixedRad: 1.23456 })]))!;
    expect(route.entry).toEqual({ xM: 1.00049, yM: 2.00051, headingRad: 0.40004 });
    expect(route.exit).toEqual({ xM: 3.12345, yM: 4, headingRad: 1.23456 });
  });
});
