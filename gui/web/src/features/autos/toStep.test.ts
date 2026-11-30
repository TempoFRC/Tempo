// the drive-to step in the auto document and its preview: how it is stored
// and loaded, where the preview starts its leg, how the routes around it join,
// and what a flip and the checks make of it.
import { describe, expect, it } from "vitest";
import { buildNamedCommandLookup } from "../bindings/commandLookup";
import type { PathProject } from "../../workspace/projectStore";
import { planFlip } from "./flip";
import { pathRoute } from "./pathRoute";
import { summarizeSetlistRoute, type SetlistRouteLookup } from "./routeSummary";
import { toRunPath, toStepPath, toStepPaths, toSteps } from "./toStep";
import { migrateSetlistTree, placedToPathIds, toLegacyAutoNode, toPathId, withFreshIds, type GroupNode, type SetlistNode, type ToNode } from "./tree";
import { buildTimeline } from "./playbackTimeline";
import { laneLook } from "./connectors";
import { durationOf } from "./timelineLanes";
import type { PlanResult } from "../../planner/types";
import { validateAuto } from "./validate";
import { legNumber } from "./runCommands";

const FIELD = { fieldLen: 16.541, fieldWid: 8.069 };

const path = (id: string, points: [number, number][], origin: PathProject["origin"] = "blue"): PathProject => ({
  id, name: id, createdAt: 0, updatedAt: 0, ...FIELD, maxV: 3, maxA: 3, maxC: 5, origin,
  waypoints: points.map(([x, y], index) => ({ id: `${id}-${index}`, x, y, heading: { fixedRad: 0 } })),
});

const PATHS: Record<string, PathProject> = {
  a: path("a", [[1, 1], [3, 1]]),
  b: path("b", [[6, 4], [8, 4]]),
  near: path("near", [[5, 3], [7, 3]]),
  red: path("red", [[1, 1], [3, 1]], "red"),
  neutral: path("neutral", [[1, 1], [3, 1]], "neutral"),
};

const root = (...children: SetlistNode[]): GroupNode => ({ kind: "group", id: "root", type: "sequence", children });
const drive = (id: string, composerId: string): SetlistNode => ({ kind: "composer", id, composerId });
const to = (id: string, x: number, y: number, more: Partial<ToNode> = {}): ToNode => ({ kind: "to", id, x, y, ...more });

const lookup = (autos: Record<string, SetlistNode> = {}): SetlistRouteLookup => ({
  composerRoute: (id) => pathRoute(PATHS[id]),
  setlistRoot: (id) => autos[id],
  namedCommands: buildNamedCommandLookup([]),
  allianceGeometry: FIELD,
});

describe("a stored drive-to step", () => {
  it("loads with its target, heading, bias and commands", () => {
    const stored = root(to("t", 2, 6.5, { headingRad: 0.5, bias: { dirRad: 0.25, reachM: 0.6 },
      commands: [{ id: "c", phase: "after", leg: "target", commandId: "cmd" }] }));
    const loaded = migrateSetlistTree(structuredClone(stored));
    expect(loaded.issues).toEqual([]);
    expect(loaded.notes).toEqual([]);
    expect(loaded.root).toEqual(stored);
  });

  it("loads a point with no heading, and a target only robot code has", () => {
    const stored = root(to("p", 5, 1), to("c", 0, 0, { code: { lang: "java", text: "FieldConstants.STATION_LEFT" } }));
    expect(migrateSetlistTree(structuredClone(stored)).root).toEqual(stored);
  });

  it("leaves out a bias it cannot read, with a note on the step", () => {
    const loaded = migrateSetlistTree(root({ ...to("t", 2, 3), bias: { dirRad: 0, reachM: -1 } } as SetlistNode));
    expect(loaded.root).toEqual(root(to("t", 2, 3)));
    expect(loaded.notes).toEqual([{ nodeId: "t", message: "This drive's bias could not be read and was left out." }]);
  });

  it("refuses a target that is not a position", () => {
    const loaded = migrateSetlistTree(root({ kind: "to", id: "t", x: Number.NaN, y: 1 } as SetlistNode));
    expect(loaded.root).toBeNull();
    expect(loaded.issues[0].code).toBe("invalid_node");
  });

  it("is a side of a check on its own", () => {
    const stored = root({ kind: "check", id: "k", condition: { kind: "matchTime", seconds: 3 }, yes: to("t", 2, 3), no: null });
    expect(migrateSetlistTree(structuredClone(stored)).root).toEqual(stored);
  });

  it("copies with new ids for the step and its commands", () => {
    const step = to("t", 2, 3, { commands: [{ id: "c", phase: "after", commandId: "cmd" }] });
    const copy = withFreshIds(step);
    expect(copy.id).not.toBe("t");
    expect(copy.commands![0].id).not.toBe("c");
    expect({ ...copy, id: "t", commands: [{ ...copy.commands![0], id: "c" }] }).toEqual(step);
  });

  it("names its one leg for its commands, so .at(1) is its target", () => {
    expect(legNumber(toRunPath(to("t", 2, 3)), "target")).toBe(1);
    expect(toRunPath(to("t", 2, 3)).waypoints).toHaveLength(2);
  });

  it("plays in the timeline as a path step whose path is its own", () => {
    expect(toLegacyAutoNode(to("t", 2, 3))).toEqual({ kind: "path", id: "t", pathId: toPathId("t") });
  });
});

describe("the leg the preview drives for a drive-to step", () => {
  it("starts where the route before it ends, with no connecting drive", () => {
    const summary = summarizeSetlistRoute(root(drive("1", "a"), to("t", 5, 3)), lookup());
    expect(summary.issues).toEqual([]);
    expect(summary.connections).toEqual([]);
    expect(summary.flows).toEqual([]);
    expect(summary.toLegs).toEqual([{ nodeId: "t", from: { xM: 3, yM: 1, headingRad: 0 }, frame: "blue", fromName: "a" }]);
    expect(summary.exit).toMatchObject({ xM: 5, yM: 3 });
  });

  it("starts at the target of a drive-to step before it", () => {
    const { toLegs } = summarizeSetlistRoute(root(drive("1", "a"), to("t", 5, 3, { headingRad: 1 }), to("u", 7, 5)), lookup());
    expect(toLegs.map((leg) => [leg.nodeId, leg.from])).toEqual([
      ["t", { xM: 3, yM: 1, headingRad: 0 }],
      ["u", { xM: 5, yM: 3, headingRad: 1 }],
    ]);
  });

  it("has no start as the auto's first step, and the auto has no authored start", () => {
    const summary = summarizeSetlistRoute(root(to("t", 5, 3)), lookup());
    expect(summary.toLegs).toEqual([{ nodeId: "t", from: null, frame: "blue", fromName: null }]);
    expect(summary.entry).toBeUndefined();
    expect(summary.exit).toMatchObject({ xM: 5, yM: 3, headingRad: null });
  });

  it("leaves a path after it joined where it starts at the target", () => {
    const summary = summarizeSetlistRoute(root(drive("1", "a"), to("t", 5, 3, { headingRad: 0 }), drive("2", "near")), lookup());
    expect(summary.connections).toEqual([]);
    expect(summary.issues).toEqual([]);
  });

  it("gives a path after it a connecting drive from the target where its start differs", () => {
    const summary = summarizeSetlistRoute(root(drive("1", "a"), to("t", 5, 3, { headingRad: 0 }), drive("2", "b")), lookup());
    expect(summary.connections.map((c) => [c.nodeId, c.from, c.to])).toEqual([
      ["2", { xM: 5, yM: 3, headingRad: 0 }, { xM: 6, yM: 4, headingRad: 0 }],
    ]);
  });

  it("gives the first path after a first drive-to step a connecting drive, as a later route gets", () => {
    const summary = summarizeSetlistRoute(root(to("t", 5, 3), drive("2", "b")), lookup());
    expect(summary.connections.map((c) => [c.nodeId, c.from?.xM, c.from?.yM])).toEqual([["2", 5, 3]]);
  });

  it("starts from wherever after a command that drives", () => {
    const commands = buildNamedCommandLookup([{ id: "cmd", label: "Align", effect: { kind: "none" },
      codeRefs: { java: "align", python: "align", cpp: "makeAlign" }, driveOwnership: "drivetrain" }] as never);
    const summary = summarizeSetlistRoute(root(drive("1", "a"), { kind: "command", id: "c", commandId: "cmd" }, to("t", 5, 3)),
      { ...lookup(), namedCommands: commands });
    expect(summary.toLegs[0].from).toBeNull();
    expect(summary.exit).toMatchObject({ xM: 5, yM: 3 });
  });

  it("starts a nested auto's first drive-to step where the auto that runs it has the robot", () => {
    const nested = root(to("t", 5, 3), drive("n2", "b"));
    const summary = summarizeSetlistRoute(root(drive("1", "a"), { kind: "setlist", id: "s", setlistId: "nested" }), lookup({ nested }));
    expect(summary.toLegs.map((leg) => [leg.nodeId, leg.place, leg.from])).toEqual([["t", "s", { xM: 3, yM: 1, headingRad: 0 }]]);
    expect(summary.connections.map((c) => c.nodeId)).toEqual(["n2"]);
    expect(summary.exit).toMatchObject({ xM: 8, yM: 4 });
  });

  it("gives a nested auto's first drive-to step a leg at each place the auto runs, from where the robot is there", () => {
    const nested = root(to("t", 5, 3), to("u", 6, 5));
    const run = (id: string): SetlistNode => ({ kind: "setlist", id, setlistId: "nested" });
    const tree = root(drive("1", "a"), run("s1"), drive("2", "b"), run("s2"));
    const summary = summarizeSetlistRoute(tree, lookup({ nested }));
    expect(summary.toLegs.map((leg) => [leg.nodeId, leg.place, leg.from && [leg.from.xM, leg.from.yM]])).toEqual([
      ["t", "s1", [3, 1]],
      // the step after it starts at the first step's target at either place.
      ["u", undefined, [5, 3]],
      ["t", "s2", [8, 4]],
    ]);
    const paths = toStepPaths(summary.toLegs, toSteps(tree, (id) => ({ nested } as Record<string, SetlistNode>)[id]), summary.toField);
    expect([...paths.keys()]).toEqual([toPathId("s1/t"), toPathId("u"), toPathId("s2/t")]);
    expect(paths.get(toPathId("s1/t"))!.waypoints.map(({ x, y }) => [x, y])).toEqual([[3, 1], [5, 3]]);
    expect(paths.get(toPathId("s2/t"))!.waypoints.map(({ x, y }) => [x, y])).toEqual([[8, 4], [5, 3]]);
    expect(placedToPathIds("t", ["outer", "s2"])).toEqual([toPathId("s2/t"), toPathId("outer/t")]);
  });

  it("leaves a place with no known pose without a leg while another place has one", () => {
    const nested = root(to("t", 5, 3));
    const run = (id: string): SetlistNode => ({ kind: "setlist", id, setlistId: "nested" });
    const summary = summarizeSetlistRoute(root(run("s1"), drive("1", "a"), run("s2")), lookup({ nested }));
    expect(summary.toLegs.map((leg) => [leg.nodeId, leg.place, leg.from && [leg.from.xM, leg.from.yM]])).toEqual([
      ["t", undefined, null],
      ["t", "s2", [3, 1]],
    ]);
  });

  it("plays each place's own leg in the timeline", () => {
    const nested = root(to("t", 5, 3));
    const run = (id: string): SetlistNode => ({ kind: "setlist", id, setlistId: "nested" });
    const tree = root(drive("1", "a"), run("s1"), drive("2", "b"), run("s2"));
    const plan = (from: [number, number], to: [number, number], duration: number): PlanResult => ({
      samples: new Float64Array([0, ...from, 0, 0, duration, ...to, 0, 0]), count: 2, stride: 5, duration });
    const plans: Record<string, PlanResult> = {
      a: plan([1, 1], [3, 1], 1), b: plan([6, 4], [8, 4], 1),
      [toPathId("s1/t")]: plan([3, 1], [5, 3], 2), [toPathId("s2/t")]: plan([8, 4], [5, 3], 4),
    };
    const look = { plan: (id: string) => plans[id], autoRoot: (id: string) => id === "nested" ? toLegacyAutoNode(nested) : undefined };
    const timeline = buildTimeline(toLegacyAutoNode(tree), look);
    expect(timeline.drives.map((d) => [d.stepId, d.nodeId, d.pathId, d.endS - d.startS])).toEqual([
      ["1", "1", "a", 1], ["s1", "t", toPathId("s1/t"), 2], ["2", "2", "b", 1], ["s2", "t", toPathId("s2/t"), 4],
    ]);
    const lanes = laneLook(new Map(Object.entries(plans)), [], (id) => id === "nested" ? nested : undefined);
    expect(durationOf(tree, lanes)).toBe(8);
  });

  it("is read in the frame of a red path, mirrored as a blue waypoint is", () => {
    const summary = summarizeSetlistRoute(root(drive("1", "red"), to("t", 5, 3, { headingRad: 0 })), lookup());
    expect(summary.issues).toEqual([]);
    expect(summary.toLegs[0]).toMatchObject({ frame: "red", from: { xM: 3, yM: 1 } });
    expect(summary.exit!.xM).toBeCloseTo(FIELD.fieldLen - 5);
    expect(summary.exit!.yM).toBeCloseTo(FIELD.fieldWid - 3);
    const leg = toStepPath(to("t", 5, 3, { headingRad: 0 }), summary.toLegs[0].from!, { ...summary.toField, frame: "red" })!;
    expect(leg.origin).toBe("red");
    expect(leg.waypoints.map(({ x, y }) => [x, y])).toEqual([[3, 1], [expect.closeTo(FIELD.fieldLen - 5), expect.closeTo(FIELD.fieldWid - 3)]]);
  });

  it("cannot share an auto with a neutral path", () => {
    const summary = summarizeSetlistRoute(root(drive("1", "neutral"), to("t", 5, 3)), lookup());
    expect(summary.issues.map((issue) => [issue.nodeId, issue.code])).toEqual([["t", "route_frame_mismatch"]]);
  });

  it("is a path of two waypoints under the default limits, for each step whose start is known", () => {
    const tree = root(to("first", 2, 2), drive("1", "a"), to("t", 5, 3, { bias: { dirRad: 0.5, reachM: 0.4 } }));
    const summary = summarizeSetlistRoute(tree, lookup());
    const paths = toStepPaths(summary.toLegs, toSteps(tree, () => undefined), summary.toField);
    expect([...paths.keys()]).toEqual([toPathId("t")]);
    const leg = paths.get(toPathId("t"))!;
    expect(leg.waypoints).toEqual([
      { id: "start", x: 3, y: 1, heading: { fixedRad: 0 } },
      { id: "target", x: 5, y: 3, heading: "any", bias: { dirRad: 0.5, reachM: 0.4 } },
    ]);
    expect(leg.robotLimits).toBe(true);
    expect(leg.resetOdometry).toBe(false);
  });
});

describe("a drive-to step in the auto's checks", () => {
  const ctx = { ...lookup(), hostSetlistId: "auto", language: "java" as const };

  it("stops export on a target off the field", () => {
    const issues = validateAuto(root(to("t", 40, 3)), ctx);
    expect(issues.map((issue) => [issue.nodeId, issue.code])).toEqual([["t", "to_off_field"]]);
  });

  it("checks its own commands against its one leg", () => {
    const issues = validateAuto(root(to("t", 5, 3, { commands: [{ id: "c", phase: "after", leg: "gone", commandId: "" }] })), ctx);
    expect(issues.map((issue) => issue.code)).toContain("missing_leg");
  });

  it("flips with neutral paths apart", () => {
    const issues = validateAuto(root(drive("1", "neutral"), to("t", 5, 3)), ctx);
    expect(issues.some((issue) => issue.code === "route_frame_mismatch")).toBe(true);
  });
});

describe("a flip of a drive-to step", () => {
  it("mirrors the target left to right, with its heading and bias", () => {
    const step = to("t", 5, 3, { headingRad: 0.5, bias: { dirRad: 0.25, reachM: 0.6 } });
    const result = planFlip({ root: root(step), paths: {}, pack: null, now: 0, newId: () => "id" }, null);
    expect(result.flipped).toBe(1);
    expect(result.created).toEqual([]);
    const [mirrored] = result.root.children as ToNode[];
    expect(mirrored.x).toBeCloseTo(5);
    expect(mirrored.y).toBeCloseTo(FIELD.fieldWid - 3);
    expect(mirrored.headingRad).toBeCloseTo(-0.5);
    expect(mirrored.bias).toEqual({ dirRad: expect.closeTo(-0.25), reachM: 0.6 });
    const back = planFlip({ root: result.root, paths: {}, pack: null, now: 0, newId: () => "id" }, null);
    expect((back.root.children as ToNode[])[0]).toMatchObject({ x: expect.closeTo(5), y: expect.closeTo(3), headingRad: expect.closeTo(0.5) });
  });

  it("leaves a target only robot code has", () => {
    const step = to("t", 0, 0, { code: { lang: "java", text: "STATION" } });
    expect(planFlip({ root: root(step), paths: {}, pack: null, now: 0, newId: () => "id" }, null).flipped).toBe(0);
  });
});
