import { describe, expect, it } from "vitest";
import { durationOf, laneWidth, openEnded, scheduleLanes, slotsBefore, timeAtPx, totalSlots, type LaneLook } from "./timelineLanes";
import { runPlanKey, type SetlistNode } from "./tree";

const look: LaneLook = {
  pathDuration: (id) => ({ a: 2, b: 3, c: 1 } as Record<string, number>)[id],
  autoRoot: () => undefined,
};
const drive = (id: string, path: string): SetlistNode => ({ kind: "composer", id, composerId: path });
const wait = (id: string, s: number): SetlistNode => ({ kind: "wait", id, seconds: s });
const cmd = (id: string, est?: number): SetlistNode => ({ kind: "command", id, commandId: "intake", ...(est === undefined ? {} : { estDurationS: est }) });
const group = (id: string, type: "sequence" | "parallel" | "race" | "deadline", children: SetlistNode[]): SetlistNode => ({ kind: "group", id, type, children });

describe("durations", () => {
  it("times a drive by its own run's plan where it has one, else by its path's", () => {
    const runs: LaneLook = { ...look, pathDuration: (id) => id === runPlanKey("2") ? 2.5 : look.pathDuration(id) };
    expect(durationOf(group("s", "sequence", [drive("1", "a"), drive("2", "a")]), runs)).toBe(4.5);
    expect(openEnded(drive("3", "missing"), { ...runs, pathDuration: (id) => id === runPlanKey("3") ? 1 : undefined })).toBe(false);
  });

  it("sums a sequence, takes the longest of a parallel, the shortest of a race, the leader of a deadline", () => {
    expect(durationOf(group("s", "sequence", [drive("1", "a"), wait("2", 0.5), drive("3", "b")]), look)).toBe(5.5);
    expect(durationOf(group("p", "parallel", [drive("1", "a"), drive("2", "b")]), look)).toBe(3);
    expect(durationOf(group("r", "race", [drive("1", "a"), drive("2", "b")]), look)).toBe(2);
    expect(durationOf(group("d", "deadline", [drive("1", "c"), drive("2", "b")]), look)).toBe(1);
  });
  it("counts a command with no estimate as taking no time", () => {
    expect(durationOf(cmd("x"), look)).toBe(0);
    expect(durationOf(cmd("x", 1.5), look)).toBe(1.5);
  });
});

describe("lanes", () => {
  it("keeps a sequence on one lane and stacks concurrent members", () => {
    const root = group("root", "sequence", [drive("1", "a"), group("p", "parallel", [drive("2", "b"), cmd("3", 1)]), drive("4", "c")]);
    const s = scheduleLanes(root, look);
    expect(laneWidth(root)).toBe(2);
    expect(s.lanes).toBe(2);
    expect(s.totalS).toBe(2 + 3 + 1);
    const by = Object.fromEntries(s.bars.map((b) => [b.nodeId, b]));
    expect([by["1"].lane, by["2"].lane, by["3"].lane, by["4"].lane]).toEqual([0, 0, 1, 0]);
    expect([by["2"].startS, by["2"].endS]).toEqual([2, 5]);
    expect([by["3"].startS, by["3"].endS]).toEqual([2, 3]);
    expect([by["4"].startS, by["4"].endS]).toEqual([5, 6]);
    expect(s.groups).toEqual([{ nodeId: "p", type: "parallel", startS: 2, endS: 5, lane: 0, lanes: 2, startSlot: 0, endSlot: 0 }]);
    expect(s.gaps).toEqual([]);
  });
  it("clips race members at the shortest and remembers where they would have ended", () => {
    const s = scheduleLanes(group("root", "sequence", [group("r", "race", [drive("1", "a"), drive("2", "b")])]), look);
    const long = s.bars.find((b) => b.nodeId === "2")!;
    expect(long.endS).toBe(2);
    expect(long.naturalEndS).toBe(3);
    expect(s.totalS).toBe(2);
  });
  it("flags the deadline leader and stops the others when it finishes", () => {
    const s = scheduleLanes(group("root", "sequence", [group("d", "deadline", [drive("1", "c"), drive("2", "b")])]), look);
    const leader = s.bars.find((b) => b.nodeId === "1")!;
    const other = s.bars.find((b) => b.nodeId === "2")!;
    expect(leader.leader).toBe(true);
    expect(other.leader).toBe(false);
    expect(other.endS).toBe(1);
    expect(other.naturalEndS).toBe(3);
  });
  it("marks bars with no known duration as estimated so the timeline can draw them as ticks", () => {
    const s = scheduleLanes(group("root", "sequence", [cmd("x"), wait("w", 0)]), look);
    expect(s.bars.find((b) => b.nodeId === "x")!.estimated).toBe(true);
    expect(s.bars.find((b) => b.nodeId === "w")!.estimated).toBe(false);
  });
  it("marks a drive still waiting for its plan as not estimated", () => {
    const s = scheduleLanes(group("root", "sequence", [drive("2", "pending"), drive("3", "a")]), look);
    const by = Object.fromEntries(s.bars.map((b) => [b.nodeId, b]));
    expect(by["2"]).toMatchObject({ kind: "drive", estimated: false, slot: 0 });
    expect(by["3"]).toMatchObject({ estimated: false, startS: 0, endS: 2 });
  });
  it("nests concurrent groups by summing lane widths", () => {
    const inner = group("q", "parallel", [drive("3", "a"), drive("4", "b")]);
    const root = group("root", "sequence", [group("p", "parallel", [drive("2", "c"), inner])]);
    const s = scheduleLanes(root, look);
    expect(s.lanes).toBe(3);
    const by = Object.fromEntries(s.bars.map((b) => [b.nodeId, b.lane]));
    expect(by).toEqual({ "2": 0, "3": 1, "4": 2 });
  });
});

describe("zero-time slots", () => {
  it("gives each zero-time step in a run its own slot, in order", () => {
    const s = scheduleLanes(group("root", "sequence", [drive("1", "a"), cmd("x"), cmd("y"), drive("2", "c")]), look);
    const by = Object.fromEntries(s.bars.map((b) => [b.nodeId, b]));
    expect([by["x"].startS, by["x"].slot, by["y"].startS, by["y"].slot]).toEqual([2, 0, 2, 1]);
    expect([by["1"].slot, by["2"].slot]).toEqual([null, null]);
    expect(s.gaps).toEqual([{ atS: 2, slots: 2 }]);
  });
  it("shares a gap across lanes so timed bars on either side stay aligned", () => {
    const root = group("root", "sequence", [group("p", "parallel", [group("q", "sequence", [cmd("x"), cmd("y"), drive("1", "a")]), drive("2", "a")])]);
    const s = scheduleLanes(root, look);
    expect(s.gaps).toEqual([{ atS: 0, slots: 2 }]);
    const by = Object.fromEntries(s.bars.map((b) => [b.nodeId, b]));
    expect([by["1"].startS, by["1"].slot, by["2"].startS, by["2"].slot]).toEqual([0, null, 0, null]);
    expect(s.groups[0]).toMatchObject({ startS: 0, startSlot: 0, endS: 2, endSlot: 0 });
  });
  it("lays a zero-time group over the slots its members take and starts the next step after it", () => {
    const race = group("r", "race", [wait("w", 1), cmd("x")]);
    const s = scheduleLanes(group("root", "sequence", [drive("1", "a"), race, cmd("y")]), look);
    const by = Object.fromEntries(s.bars.map((b) => [b.nodeId, b]));
    expect([by["w"].slot, by["w"].endS, by["w"].naturalEndS]).toEqual([0, 2, 3]);
    expect(by["x"].slot).toBe(0);
    expect(s.groups[0]).toMatchObject({ startS: 2, startSlot: 0, endS: 2, endSlot: 1 });
    expect(by["y"].slot).toBe(1);
    expect(s.gaps).toEqual([{ atS: 2, slots: 2 }]);
  });
  it("puts a step a race stops before it starts at the race's end", () => {
    const race = group("r", "race", [group("q", "sequence", [drive("1", "b"), drive("2", "a")]), drive("3", "c")]);
    const s = scheduleLanes(group("root", "sequence", [race]), look);
    const late = s.bars.find((b) => b.nodeId === "2")!;
    expect([late.startS, late.endS, late.slot, late.naturalEndS]).toEqual([1, 1, 0, 3]);
    expect(s.bars.find((b) => b.nodeId === "1")!.endS).toBe(1);
  });
  it("counts slots before a point and maps a pixel back to a time", () => {
    const gaps = [{ atS: 1, slots: 2 }, { atS: 3, slots: 1 }];
    expect(totalSlots(gaps)).toBe(3);
    expect(slotsBefore(gaps, 0.5, 0)).toBe(0);
    expect(slotsBefore(gaps, 1, 0)).toBe(0);
    expect(slotsBefore(gaps, 1, 1)).toBe(1);
    expect(slotsBefore(gaps, 1, "after")).toBe(2);
    expect(slotsBefore(gaps, 3, "after")).toBe(3);
    // 4 s over 100 px after 3 slots of 10 px: 25 px per second
    expect(timeAtPx(gaps, 4, 130, 10, 0)).toBe(0);
    expect(timeAtPx(gaps, 4, 130, 10, 12.5)).toBeCloseTo(0.5);
    expect(timeAtPx(gaps, 4, 130, 10, 30)).toBe(1);
    expect(timeAtPx(gaps, 4, 130, 10, 70)).toBeCloseTo(2);
    expect(timeAtPx(gaps, 4, 130, 10, 100)).toBe(3);
    expect(timeAtPx(gaps, 4, 130, 10, 130)).toBe(4);
  });
  it("marks members cut short by a group of unknown length as open-ended", () => {
    const race = group("r", "race", [drive("1", "b"), cmd("x")]);
    const firm = group("f", "race", [drive("2", "b"), drive("3", "c")]);
    const s = scheduleLanes(group("root", "sequence", [race, firm]), look);
    const by = Object.fromEntries(s.bars.map((b) => [b.nodeId, b]));
    expect([by["1"].slot, by["1"].openEnd]).toEqual([0, true]);
    expect(by["2"].openEnd).toBe(false);
    expect([by["2"].endS, by["2"].naturalEndS]).toEqual([1, 3]);
  });
  it("knows which lengths rest on a step with no estimate", () => {
    expect(openEnded(cmd("x"), look)).toBe(true);
    expect(openEnded(cmd("x", 1), look)).toBe(false);
    expect(openEnded(drive("1", "missing"), look)).toBe(true);
    expect(openEnded(group("d", "deadline", [drive("1", "a"), cmd("x")]), look)).toBe(false);
    expect(openEnded(group("d", "deadline", [cmd("x"), drive("1", "a")]), look)).toBe(true);
    expect(openEnded(group("r", "race", [drive("1", "a"), cmd("x")]), look)).toBe(true);
    expect(openEnded(group("r", "race", [wait("w", 1), group("p", "parallel", [cmd("x"), drive("1", "b")])]), look)).toBe(false);
    expect(openEnded(group("r", "race", [wait("w", 1), group("q", "sequence", [cmd("x"), drive("1", "c")])]), look)).toBe(false);
    expect(openEnded(group("r", "race", [wait("w", 2), group("q", "sequence", [cmd("x"), drive("1", "c")])]), look)).toBe(true);
  });
});

describe("connecting drives", () => {
  it("adds a connecting drive's time to the step it belongs to, found by the nested-auto steps around it", () => {
    const inner = group("inner", "sequence", [drive("x", "a")]);
    const withConnectors: LaneLook = {
      ...look,
      autoRoot: (id) => id === "sub" ? inner : undefined,
      connectorDuration: (pathNodeId, owners) => pathNodeId === "2" ? 1.5
        : pathNodeId === "x" && owners.includes("n2") ? 4 : undefined,
    };
    const nested = (id: string): SetlistNode => ({ kind: "setlist", id, setlistId: "sub" });
    expect(durationOf(drive("2", "b"), withConnectors)).toBe(4.5);
    expect(durationOf(nested("n1"), withConnectors)).toBe(2);
    expect(durationOf(nested("n2"), withConnectors)).toBe(6);
    const s = scheduleLanes(group("root", "sequence", [drive("1", "a"), drive("2", "b"), nested("n2")]), withConnectors);
    expect(s.totalS).toBe(2 + 4.5 + 6);
    expect(s.bars.map((b) => [b.nodeId, b.startS, b.endS])).toEqual([["1", 0, 2], ["2", 2, 6.5], ["n2", 6.5, 12.5]]);
  });
});
