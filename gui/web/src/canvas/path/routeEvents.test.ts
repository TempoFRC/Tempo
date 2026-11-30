import { describe, expect, it } from "vitest";
import { chordPlan, pathRouteEvents, routePoint, runRouteEvents, sampleAlong, type RouteEventNames } from "./routeEvents";
import type { Waypoint } from "../../features/paths/pathEditorStore";
import type { RunCommand } from "../../features/autos/tree";
import { buildPathTimeline } from "../../features/autos/playbackTimeline";
import type { PlanResult } from "../../planner/types";

// a straight route along y = 1 from x = 0 to x = 4, one sample a metre.
const plan = chordPlan([0, 1, 2, 3, 4].map((x) => ({ x, y: 1 })));
const names: RouteEventNames = {
  command: (id) => ({ intake: "Intake", aim: "Aim" } as Record<string, string>)[id] ?? "a missing command",
  terrainCenters: (id) => id === "bump" ? [[3.2, 1.4]] : [],
};
const wp = (x: number, extra: Partial<Waypoint> = {}): Waypoint => ({ id: `w${x}`, x, y: 1, heading: "any", ...extra });

describe("route events", () => {
  it("places progress marks by path distance after a junction wait", () => {
    const route: PlanResult = { count: 5, stride: 5, duration: 6,
      samples: new Float64Array([0, 0, 0, 0, 0, 1, 1, 0, 0, 0, 2, 1, 0, 0, 0, 3, 1, 4, 0, 1, 6, 7, 4, 0, 0]),
      waypointTimes: new Float64Array([0, 1, 6]), waypointDepartures: new Float64Array([0, 2, 6]) };
    const points: Waypoint[] = [wp(0, { y: 0 }), wp(1, { y: 0 }), wp(7, { y: 4, events: [
      { id: "before", name: "Collect", phase: "before" }, { id: "at", name: "Collect", phase: "at", fraction: 0.5 },
    ] })];
    const events = pathRouteEvents(points, route, [0, 1, 4], [], [0, 0.5, 1], names, "", () => "leg");
    const schedule = buildPathTimeline(route, points).commands;
    expect(events[0].from).toBe(2);
    expect(schedule[0].startS).toBe(2);
    // half of the leg's 4 m up and 6 m across.
    expect(routePoint(route, events[1].from).x).toBeCloseTo(2, 12);
    expect(routePoint(route, events[1].from).y).toBeCloseTo(4, 12);
    expect(schedule[1].startS).toBeCloseTo(3.5, 12);
  });

  it("find a point by the share of the distance along the route, and the route's direction there", () => {
    expect(sampleAlong(plan, 0, 4, 0.5)).toBeCloseTo(2, 9);
    expect(sampleAlong(plan, 2, 4, 0.25)).toBeCloseTo(2.5, 9);
    expect(routePoint(plan, 2.5)).toMatchObject({ x: 2.5, y: 1, dx: 1, dy: 0 });
  });

  it("mark a path's commands where they run: before at the leg's start, after at its end, at along it, and during over it", () => {
    const waypoints = [wp(0), wp(2, { events: [
      { id: "b", name: "Deploy", phase: "before" }, { id: "d", name: "Intake", phase: "during" },
    ] }), wp(4, { events: [{ id: "a", name: "Aim", phase: "at", fraction: 0.25 }, { id: "f", name: "", phase: "after" }] })];
    const events = pathRouteEvents(waypoints, plan, [0, 2, 4], [], [0, 0.5, 1], names, "", (leg) => `leg:${leg}`);
    expect(events.map((e) => [e.key, e.kind, e.label, e.from, e.to, e.owner])).toEqual([
      ["event:b", "command", "Deploy", 0, 0, "leg:1"],
      ["event:d", "command", "Intake", 0, 2, "leg:1"],
      ["event:a", "command", "Aim", 2.5, 2.5, "leg:2"],
      ["event:f", "command", "Unassigned command", 4, 4, "leg:2"],
    ]);
  });

  it("mark a leg's arrival hold, what ends it early and its crossings by kind alone, and the speed zones over its legs by name", () => {
    const waypoints = [wp(0), wp(2, { junction: { type: "wait", seconds: 1.5 }, untilSensor: "piece", timeout: 3,
      failCase: { timeoutSec: null, command: "Stow" } }),
    wp(4, { junction: { type: "stop" }, crossings: [{ terrainId: "bump", allowanceM: 0 }, { terrainId: "ramp", allowanceM: 0, target: { xM: 2.1, yM: 1 } }] })];
    const zones = [{ id: "z", name: "Slow", startT: 0.5, endT: 1 }];
    const events = pathRouteEvents(waypoints, plan, [0, 2, 4], zones, [0, 0.5, 1], names, "p/", (leg) => `leg:${leg}`);
    expect(events.map((e) => [e.key, e.kind, e.label, e.from, e.to])).toEqual([
      ["p/hold:1", "hold", undefined, 2, 2],
      ["p/until:1", "end", undefined, 2, 2],
      ["p/timeout:1", "end", undefined, 2, 2],
      ["p/fail:1", "end", undefined, 2, 2],
      ["p/hold:2", "hold", undefined, 4, 4],
      // the crossing sits at the sample nearest the terrain, or its target.
      ["p/crossing:2:0", "crossing", undefined, 3, 3],
      ["p/crossing:2:1", "crossing", undefined, 2, 2],
      ["p/zone:z", "zone", "Slow", 2, 4],
    ]);
  });

  it("mark a drive step's own commands on its run by name, the whole run or one leg, and what ends either early by kind alone", () => {
    const commands: RunCommand[] = [
      { id: "1", phase: "before", commandId: "intake" },
      { id: "2", phase: "during", commandId: "aim", leg: "w2" },
      { id: "3", phase: "at", commandId: "intake", leg: "w4", at: { kind: "progress", fraction: 0.5 } },
      { id: "4", phase: "at", commandId: "aim", at: { kind: "sensor", sensorId: "piece" } },
      { id: "5", phase: "endWhen", untilSensor: "piece", leg: "w2" },
      { id: "6", phase: "giveUpAfter", seconds: 4 },
      { id: "7", phase: "onFailure", commandId: "aim" },
      { id: "8", phase: "during", commandId: "aim", leg: "gone" },
    ];
    const legs: Record<string, number> = { w2: 1, w4: 2 };
    const events = runRouteEvents(commands, plan, [0, 2, 4], (entry) => entry.leg ? legs[entry.leg] ?? null : null, names, "run:", "step");
    expect(events.map((e) => [e.key, e.kind, e.label, e.from, e.to])).toEqual([
      ["run:1", "command", "Intake", 0, 0],
      ["run:2", "command", "Aim", 0, 2],
      ["run:3", "command", "Intake", 3, 3],
      // a sensor can fire it anywhere along the run.
      ["run:4", "command", "Aim", 0, 4],
      ["run:5", "end", undefined, 2, 2],
      ["run:6", "end", undefined, 4, 4],
      ["run:7", "end", undefined, 4, 4],
    ]);
    expect(events.every((e) => e.owner === "step")).toBe(true);
  });
});
