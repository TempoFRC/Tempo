// the preview of a Check: the timeline plays the side the preview follows,
// Yes unless No is chosen, and places the other side on the lanes below as the
// alternative; playback drives the played side only, and a connecting drive
// after the Check is predicted from the played side.
import { describe, expect, it } from "vitest";
import { scheduleLanes, type LaneLook } from "./timelineLanes";
import { buildTimeline, type TimelineLookups } from "./playbackTimeline";
import { summarizeSetlistRoute, type ComposerRouteDefinition } from "./routeSummary";
import { buildNamedCommandLookup } from "../bindings/commandLookup";
import { connectorTitle } from "./connectors";
import { toLegacyAutoNode, type SetlistNode } from "./tree";
import { stepStyles } from "./stepStyle";
import type { PlanResult } from "../../planner/types";

const look: LaneLook = { pathDuration: (id) => ({ a: 2, yes: 3, no: 5, after: 1 } as Record<string, number>)[id], autoRoot: () => undefined };
const drive = (id: string, path: string): SetlistNode => ({ kind: "composer", id, composerId: path });
const root = (...children: SetlistNode[]): SetlistNode => ({ kind: "group", id: "root", type: "sequence", children });
const check = (yes: SetlistNode | null, no: SetlistNode | null): SetlistNode =>
  ({ kind: "check", id: "k", condition: { kind: "sensor", sensorId: "s" }, yes: yes as never, no: no as never });

describe("a Check on the timeline", () => {
  it("runs for its Yes side, with the No side from the same start on the lane below", () => {
    const s = scheduleLanes(root(drive("1", "a"), check(drive("y", "yes"), drive("n", "no")), drive("2", "after")), look);
    const by = Object.fromEntries(s.bars.map((bar) => [bar.nodeId, bar]));
    expect(s.totalS).toBe(2 + 3 + 1);
    expect(s.lanes).toBe(2);
    expect([by.y.lane, by.y.startS, by.y.endS, by.y.alternative]).toEqual([0, 2, 5, undefined]);
    expect([by.n.lane, by.n.startS, by.n.endS, by.n.naturalEndS, by.n.alternative]).toEqual([1, 2, 5, 7, true]);
    expect([by["2"].startS, by["2"].endS]).toEqual([5, 6]);
    expect(s.groups).toEqual([{ nodeId: "k", type: "check", startS: 2, endS: 5, lane: 0, lanes: 2, startSlot: 0, endSlot: 0 }]);
  });

  it("keeps the No side off the lane a later group uses", () => {
    const s = scheduleLanes(root(check(drive("y", "after"), drive("n", "no")),
      { kind: "group", id: "p", type: "parallel", children: [drive("c", "a"), drive("d", "yes")] }), look);
    const by = Object.fromEntries(s.bars.map((bar) => [bar.nodeId, bar]));
    expect([by.n.lane, by.n.startS, by.n.endS]).toEqual([1, 0, 1]);
    expect([by.d.lane, by.d.startS]).toEqual([1, 1]);
  });

  it("takes one lane and no time without its sides", () => {
    const s = scheduleLanes(root(check(null, null), drive("2", "after")), look);
    expect(s.lanes).toBe(1);
    expect(s.totalS).toBe(1);
  });

  it("numbers the Check, and both sides on from it with the same numbers", () => {
    expect([...stepStyles(root(drive("1", "a"), check(drive("y", "yes"), drive("n", "no")))).byId].map(([id, style]) => [id, style.number]))
      .toEqual([["1", 1], ["k", 2], ["y", 3], ["n", 3]]);
  });

  it("numbers the steps after a Check on after its longer side", () => {
    const yes: SetlistNode = { kind: "group", id: "ys", type: "sequence", children: [drive("y1", "yes"), { kind: "wait", id: "y2", seconds: 1 }] };
    const styles = stepStyles(root(check(yes, drive("n", "no")), drive("2", "after")));
    expect([...styles.byId].map(([id, style]) => [id, style.number]))
      .toEqual([["k", 1], ["y1", 2], ["y2", 3], ["n", 2], ["2", 4]]);
    expect(styles.order).toEqual(["k", "y1", "y2", "n", "2"]);
  });

  it("plays the No side when the preview follows it, with the Yes side as the alternative", () => {
    const branch = () => "no" as const;
    const s = scheduleLanes(root(drive("1", "a"), check(drive("y", "yes"), drive("n", "no")), drive("2", "after")), { ...look, branch });
    const by = Object.fromEntries(s.bars.map((bar) => [bar.nodeId, bar]));
    expect(s.totalS).toBe(2 + 5 + 1);
    expect([by.n.lane, by.n.startS, by.n.endS, by.n.alternative]).toEqual([0, 2, 7, undefined]);
    expect([by.y.lane, by.y.startS, by.y.endS, by.y.alternative]).toEqual([1, 2, 5, true]);
    expect([by["2"].startS, by["2"].endS]).toEqual([7, 8]);
  });

  it("runs a side of several steps in order, and counts its lanes", () => {
    const no: SetlistNode = { kind: "group", id: "ns", type: "sequence", children: [drive("n1", "no"), { kind: "wait", id: "n2", seconds: 1 }] };
    const s = scheduleLanes(root(check(drive("y", "yes"), no), drive("2", "after")), { ...look, branch: () => "no" });
    const by = Object.fromEntries(s.bars.map((bar) => [bar.nodeId, bar]));
    expect([by.n1.startS, by.n1.endS, by.n2.startS, by.n2.endS]).toEqual([0, 5, 5, 6]);
    expect([by["2"].startS, by.y.alternative, s.lanes]).toEqual([6, true, 2]);
  });
});

describe("playing a Check", () => {
  const plan = (x: number): PlanResult => ({ stride: 5, count: 2, duration: 2, samples: new Float64Array([0, x, 0, 0, 0, 2, x + 1, 0, 0, 0]) });
  const plans: Record<string, PlanResult> = { yes: plan(10), no: plan(20) };
  const timeline: TimelineLookups = { plan: (id) => plans[id], autoRoot: () => undefined };

  it("drives the Yes side and keeps the No side as the alternative from the same start", () => {
    const built = buildTimeline(toLegacyAutoNode(root(check(drive("y", "yes"), drive("n", "no")))), timeline);
    expect(built.totalS).toBe(2);
    expect(built.drives.map((d) => [d.nodeId, d.startS, d.endS])).toEqual([["y", 0, 2]]);
    expect(built.alternates.drives.map((d) => [d.nodeId, d.startS, d.endS])).toEqual([["n", 0, 2]]);
    expect(built.poseAt(1)?.x).toBeCloseTo(10.5);
  });

  it("drives the No side when the preview follows it", () => {
    const built = buildTimeline(toLegacyAutoNode(root(check(drive("y", "yes"), drive("n", "no")))), { ...timeline, branch: () => "no" });
    expect(built.drives.map((d) => d.nodeId)).toEqual(["n"]);
    expect(built.alternates.drives.map((d) => d.nodeId)).toEqual(["y"]);
    expect(built.poseAt(1)?.x).toBeCloseTo(20.5);
  });
});

describe("joins after a Check", () => {
  const route = (id: string, entry: [number, number], exit: [number, number]): ComposerRouteDefinition => ({
    id, name: id, entry: { xM: entry[0], yM: entry[1], headingRad: 0 }, exit: { xM: exit[0], yM: exit[1], headingRad: 0 },
    originAlliance: "blue", frameIdentity: "editor",
  });
  const routes: Record<string, ComposerRouteDefinition> = {
    a: route("a", [0, 0], [1, 0]), yes: route("yes", [1, 0], [2, 0]), no: route("no", [1, 0], [5, 5]), after: route("after", [3, 0], [4, 0]),
  };
  const summary = (node: SetlistNode) => summarizeSetlistRoute(node, {
    composerRoute: (id) => routes[id], setlistRoot: () => undefined, namedCommands: buildNamedCommandLookup([]),
  });

  it("start both sides where the robot is, and predict the next drive from the Yes side", () => {
    const { connections, issues } = summary(root(drive("1", "a"), check(drive("y", "yes"), drive("n", "no")), drive("2", "after")));
    expect(issues).toEqual([]);
    expect(connections.map((c) => [c.nodeId, c.predicted ?? false, c.fromName])).toEqual([["2", true, "yes"]]);
    expect(connectorTitle(connections[0], true)).toBe("Drives to after's start, predicted from the side of a check the preview follows");
  });

  it("predict the next drive from the No side when the preview follows it", () => {
    const { connections } = summarizeSetlistRoute(root(drive("1", "a"), check(drive("y", "yes"), drive("n", "no")), drive("2", "after")), {
      composerRoute: (id) => routes[id], setlistRoot: () => undefined, namedCommands: buildNamedCommandLookup([]), branch: () => "no",
    });
    expect(connections.map((c) => [c.nodeId, c.predicted ?? false, c.fromName])).toEqual([["2", true, "no"]]);
  });

  it("stop predicting once the next path has run", () => {
    const { connections } = summary(root(drive("1", "a"), check(drive("y", "yes"), null), drive("2", "after"), drive("3", "a")));
    expect(connections.map((c) => [c.nodeId, c.predicted ?? false])).toEqual([["2", true], ["3", false]]);
  });

  it("predict nothing when neither side moves the robot", () => {
    const still = check({ kind: "command", id: "y", commandId: "gone" }, null);
    const { connections } = summarizeSetlistRoute(root(drive("1", "a"), still, drive("2", "yes")), {
      composerRoute: (id) => routes[id], setlistRoot: () => undefined,
      namedCommands: buildNamedCommandLookup([{ id: "gone", label: "Gone", effect: { kind: "none" }, driveOwnership: "none", codeRefs: { java: "g", python: "g", cpp: "g" } }]),
    });
    expect(connections).toEqual([]);
  });
});
