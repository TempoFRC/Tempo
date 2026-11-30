import { describe, it, expect, test } from "vitest";
import { autoWaypointTimes, buildTimeline, nodeDuration, type TimelineLookups } from "./playbackTimeline";
import { runPlanKey, type AutoNode } from "./tree";
import { type PlanResult } from "../../planner/types";
import { connectionFinder, connectorKey } from "./connectors";
import type { RouteConnection } from "./routeSummary";

// A fake 2-second straight plan from (0,0) to (2,0): samples [t,x,y,heading,speed] stride 5.
const plan: PlanResult = { stride: 5, count: 3, duration: 2,
  samples: new Float64Array([0, 0, 0, 0, 0, 1, 1, 0, 0, 1, 2, 2, 0, 0, 0]) };
const look: TimelineLookups = { plan: (id) => (id === "p" ? plan : undefined), autoRoot: () => undefined };

const seq = (...children: AutoNode[]): AutoNode => ({ kind: "group", id: "g", type: "sequential", children });
const path = (id: string, pathId: string): AutoNode => ({ kind: "path", id, pathId });

describe("playbackTimeline", () => {
  it("nodeDuration: path=plan time, wait=seconds, command=est??0, sequential=sum", () => {
    expect(nodeDuration(path("n", "p"), look)).toBe(2);
    expect(nodeDuration({ kind: "wait", id: "w", seconds: 3 }, look)).toBe(3);
    expect(nodeDuration({ kind: "command", id: "c", name: "x" }, look)).toBe(0);
    expect(nodeDuration({ kind: "command", id: "c", name: "x", estDurationS: 1.5 }, look)).toBe(1.5);
    expect(nodeDuration(seq(path("n", "p"), { kind: "wait", id: "w", seconds: 1 }), look)).toBe(3);
  });

  it("drives a step's own run plan where it has one, and its path's plan otherwise", () => {
    const slower: PlanResult = { ...plan, duration: 3, samples: new Float64Array([0, 0, 0, 0, 0, 1.5, 1, 1, 0, 1, 3, 2, 2, 0, 0]) };
    const runs: TimelineLookups = { plan: (id) => id === runPlanKey("n2") ? slower : look.plan(id), autoRoot: () => undefined };
    const tl = buildTimeline(seq(path("n1", "p"), path("n2", "p")), runs);
    expect(tl.totalS).toBe(5);
    expect(tl.drives.map((d) => [d.nodeId, d.plan])).toEqual([["n1", plan], ["n2", slower]]);
    expect(tl.poseAt(3.5)!.y).toBeCloseTo(1, 5);
  });

  it("parallel duration is the max; race is the min", () => {
    const par: AutoNode = { kind: "group", id: "g", type: "parallel",
      children: [path("n", "p"), { kind: "wait", id: "w", seconds: 5 }] };
    expect(nodeDuration(par, look)).toBe(5);
    const race: AutoNode = { ...par, type: "race" };
    expect(nodeDuration(race, look)).toBe(2);
  });

  it("buildTimeline sequences drives and poseAt samples the active drive", () => {
    const tl = buildTimeline(seq(path("n1", "p"), { kind: "wait", id: "w", seconds: 1 }, path("n2", "p")), look);
    expect(tl.totalS).toBe(5);                          // 2 + 1 + 2
    expect(tl.poseAt(0.5)!.x).toBeCloseTo(0.5, 5);      // first drive, real interpolation
    expect(tl.poseAt(2.5)).toEqual(tl.poseAt(2));       // during the wait -> hold last pose
    expect(tl.poseAt(3)!.x).toBeCloseTo(0, 5);          // second drive starts at its own coords (x=0)
    expect(tl.poseAt(4)!.x).toBeCloseTo(1, 5);          // and moves along it in real time (local t=1 -> x=1)
    expect(tl.activeLeafAt(4)).toBe("n2");
  });

  it("a drive a group stops early holds where it stopped", () => {
    const race: AutoNode = { kind: "group", id: "r", type: "race", children: [path("n", "p"), { kind: "wait", id: "w", seconds: 1 }] };
    const tl = buildTimeline(seq(race, { kind: "wait", id: "w2", seconds: 2 }), look);
    expect(tl.drives[0]).toMatchObject({ startS: 0, endS: 1 });
    expect(tl.poseAt(2)!.x).toBeCloseTo(1, 5);
  });

  it("clips drives and commands to every enclosing race or deadline", () => {
    for (const type of ["race", "deadline"] as const) for (const cap of [0, 0.5, 1, 2, 3, 4]) {
      const route: AutoNode = { kind: "path", id: "drive", pathId: "p", commands: [
        { id: "during", phase: "during", commandId: "intake" },
        { id: "after", phase: "after", commandId: "intake" },
      ] };
      const parallel: AutoNode = { kind: "group", id: "nested", type: "parallel", children: [
        seq({ kind: "wait", id: "delay", seconds: 1 }, route, { kind: "command", id: "last", name: "shoot", estDurationS: 1 }),
      ] };
      const timeline = buildTimeline({ kind: "group", id: "cap", type, children: [{ kind: "wait", id: "stop", seconds: cap }, parallel] }, look);
      if (cap <= 1) {
        expect(timeline.drives).toHaveLength(0);
        expect(timeline.commands).toHaveLength(0);
      } else {
        expect(timeline.drives[0]).toMatchObject({ startS: 1, endS: Math.min(3, cap) });
        expect(timeline.commands[0]).toMatchObject({ id: "during", startS: 1, endS: Math.min(3, cap) });
        expect(timeline.commands.some((interval) => interval.id === "after")).toBe(cap >= 3);
        expect(timeline.commands.some((interval) => interval.id === "last")).toBe(cap > 3);
        expect(timeline.poseAt(cap + 1)?.x).toBeCloseTo(Math.min(2, cap - 1));
      }
      for (const interval of [...timeline.drives, ...timeline.commands]) expect(interval.endS).toBeLessThanOrEqual(cap);
    }
  });

  it("tags each drive with the auto's own step that runs it", () => {
    const inner: AutoNode = seq(path("inner", "p"));
    const tl = buildTimeline(seq(path("n1", "p"), { kind: "auto", id: "a1", autoId: "sub" }), {
      ...look, autoRoot: (id) => (id === "sub" ? inner : undefined),
    });
    expect(tl.drives.map((d) => [d.nodeId, d.stepId, d.startS])).toEqual([["n1", "n1", 0], ["inner", "a1", 2]]);
  });

  describe("connecting drives", () => {
    /** a straight plan along x from `x0` to `x1` over `duration` seconds. */
    const straight = (x0: number, x1: number, duration: number): PlanResult => ({ stride: 5, count: 2, duration,
      samples: new Float64Array([0, x0, 0, 0, 0, duration, x1, 0, 0, 0]) });
    const connection = (nodeId: string, routeNodeId: string, from: RouteConnection["from"]): RouteConnection => ({
      nodeId, routeNodeId, composerId: "p", toName: "P", to: { xM: 0, yM: 0, headingRad: 0 },
      from, fromName: from ? "P" : null,
      distanceM: from ? 2 : null, headingRad: from ? 0 : null,
    });
    const lookWith = (connections: RouteConnection[], plans: Record<string, PlanResult>, roots: Record<string, AutoNode> = {}): TimelineLookups => ({
      plan: (id) => id === "p" ? plan : plans[id],
      autoRoot: (id) => roots[id],
      connection: connectionFinder(connections),
    });

    it("runs a connecting drive right before its step, in that step's time", () => {
      const tl = buildTimeline(seq(path("n1", "p"), path("n2", "p")), lookWith(
        [connection("n2", "n2", { xM: 2, yM: 0, headingRad: 0 })], { [connectorKey("n2")]: straight(2, 0, 1.5) }));
      expect(tl.totalS).toBe(5.5);                        // 2 + 1.5 + 2
      expect(tl.connectors.map((c) => [c.connection.nodeId, c.routeNodeId, c.stepId, c.startS, c.endS]))
        .toEqual([["n2", "n2", "n2", 2, 3.5]]);
      expect(tl.drives.map((d) => [d.nodeId, d.startS, d.endS])).toEqual([["n1", 0, 2], ["n2", 3.5, 5.5]]);
      expect(tl.poseAt(2.75)!.x).toBeCloseTo(1, 5);       // halfway back along the connecting drive
      expect(tl.poseAt(3.5)!.x).toBeCloseTo(0, 5);        // then the path from its own start
      expect(tl.activeLeafAt(3)).toBe("n2");
    });

    it("keys a connection into a nested auto by its step, so each place it runs has its own", () => {
      const sub: AutoNode = seq(path("inner", "p"));
      const look = lookWith(
        [connection("a1", "inner", { xM: 2, yM: 0, headingRad: 0 }), connection("a2", "inner", { xM: 2, yM: 0, headingRad: 0 })],
        { [connectorKey("a1")]: straight(2, 0, 1), [connectorKey("a2")]: straight(2, 0, 3) }, { sub });
      const root = seq(path("n1", "p"), { kind: "auto", id: "a1", autoId: "sub" }, { kind: "auto", id: "a2", autoId: "sub" });
      expect(nodeDuration({ kind: "auto", id: "a1", autoId: "sub" }, look)).toBe(3);
      expect(nodeDuration({ kind: "auto", id: "a2", autoId: "sub" }, look)).toBe(5);
      const tl = buildTimeline(root, look);
      expect(tl.totalS).toBe(10);
      expect(tl.connectors.map((c) => [c.connection.nodeId, c.stepId, c.startS, c.endS])).toEqual([["a1", "a1", 2, 3], ["a2", "a2", 5, 8]]);
      expect(tl.drives.map((d) => [d.nodeId, d.stepId, d.startS])).toEqual([["n1", "n1", 0], ["inner", "a1", 3], ["inner", "a2", 8]]);
    });

    it("keeps a connection with no plan as a moment with no length", () => {
      const tl = buildTimeline(seq(path("n1", "p"), path("n2", "p")), lookWith([connection("n2", "n2", null)], {}));
      expect(tl.totalS).toBe(4);
      expect(tl.connectors).toEqual([expect.objectContaining({ plan: null, startS: 2, endS: 2, stepId: "n2" })]);
      expect(tl.drives[1]).toMatchObject({ startS: 2, endS: 4 });
      expect(tl.poseAt(2)!.x).toBeCloseTo(0, 5);
    });
  });
});

test("an auto's step times are its start and each drive's start, waypoint arrivals and end", () => {
  const plan = (waypointTimes?: number[]) => ({ samples: new Float64Array(0), stride: 5, count: 0, duration: 2,
    ...(waypointTimes ? { waypointTimes: new Float64Array(waypointTimes) } : {}) });
  const drive = (startS: number, endS: number, times?: number[]) => ({ nodeId: "n", pathId: "p", stepId: "n", startS, endS, plan: plan(times) });
  expect(autoWaypointTimes({ drives: [drive(1, 3, [0, 0.5, 2]), drive(4, 6)] })).toEqual([0, 1, 1.5, 3, 4, 6]);
  expect(autoWaypointTimes({ drives: [] })).toEqual([0]);
});
