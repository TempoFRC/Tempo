import { describe, expect, it } from "vitest";
import { buildNamedCommandLookup } from "../bindings/commandLookup";
import { buildSensorLookup } from "../bindings/sensorLookup";
import { buildEffectMap } from "../bindings/extensionResolve";
import {
  NONE_YET,
  summarizeSetlistRoute,
  type ComposerRouteDefinition,
} from "./routeSummary";
import { countIssues, validateAuto, type ValidateCtx } from "./validate";
import { DEFAULT_ROBOT, type NamedCommand, type RobotConfig } from "../robot/robotStore";
import type { RunStep, SetlistNode } from "./tree";
import { migrateAuto, type AutoProject, type PathProject } from "../../workspace/projectStore";
import { buildAutoCodegenIr } from "../../code/autoIr";
import { blocksLanguage, exportBlockers } from "../../code/exportIssues";
import { AUTO_LOOKUP, COMMANDS, DEPOT_RUN } from "../../code/testFixtures";

const seq = (id: string, ...children: SetlistNode[]): SetlistNode =>
  ({ kind: "group", id, type: "sequence", children });
const composer = (id: string, composerId = id): SetlistNode =>
  ({ kind: "composer", id, composerId });
const commandNode = (id: string, commandId = id): SetlistNode =>
  ({ kind: "command", id, commandId });
const nested = (id: string, setlistId = id): SetlistNode =>
  ({ kind: "setlist", id, setlistId });

const route = (
  id: string,
  entry: [number, number, number],
  exit: [number, number, number | null],
  frameIdentity: unknown = "driver-station",
): ComposerRouteDefinition => ({
  id,
  entry: { xM: entry[0], yM: entry[1], headingRad: entry[2] },
  exit: { xM: exit[0], yM: exit[1], headingRad: exit[2] },
  originAlliance: "blue",
  frameIdentity,
});

const named = (id: string, ownership: NamedCommand["driveOwnership"]): NamedCommand => ({
  id, label: id, effect: { kind: "none" }, driveOwnership: ownership,
  codeRefs: { java: `${id}_java`, python: `${id}_python`, cpp: `${id}_factory` },
});

function context(over: Partial<ValidateCtx> = {}): ValidateCtx {
  const config = structuredClone(DEFAULT_ROBOT) as RobotConfig;
  config.commands = [named("safe", "none"), named("drive", "drivetrain"), named("unknown", "unknown")];
  return {
    hostSetlistId: "host",
    composerRoute: () => undefined,
    setlistRoot: () => undefined,
    namedCommands: buildNamedCommandLookup(config),
    language: "java",
    ...over,
  };
}

const wait = (id: string, seconds = 1): SetlistNode => ({ kind: "wait", id, seconds });

describe("a driven path's own checks", () => {
  const sensors = buildSensorLookup([{ id: "full", label: "Hopper full", codeRefs: { java: "hopperFull", python: "", cpp: "hopperFull" } }]);
  const run = (waypoint: Partial<PathProject["waypoints"][number]>, over: Partial<PathProject> = {}): PathProject => ({
    ...structuredClone(DEPOT_RUN), id: "run", name: "Intake Run",
    waypoints: [DEPOT_RUN.waypoints[0], { ...DEPOT_RUN.waypoints[1], ...waypoint }], ...over,
  });
  const drives = (id: string) => id === "run" ? route("run", [1.55, 6.7, 0], [3.45, 6.65, 0]) : undefined;
  const check = (path: PathProject, language: ValidateCtx["language"], root: SetlistNode = seq("root", composer("drive", "run"))) =>
    validateAuto(root, context({ language, composerRoute: drives, composerPath: (id) => id === "run" ? path : undefined, sensors }));

  it("reports a sensor code name in the checked language only, and names the path", () => {
    const path = run({ untilSensor: "full" });
    expect(check(path, "java")).toEqual([]);
    expect(check(path, "python")).toEqual([{
      nodeId: "drive", code: "sensor-reference", language: "python", path: "sensors.full.codeRefs.python",
      message: "Intake Run: Waypoint 1: The sensor Hopper full has no Python code name. Set it in Sensors to export Python code.",
      key: "run\u0000sensor-reference\u00001\u0000python",
    }]);
    expect(exportBlockers(check(path, "python"))).toEqual([]);
  });

  it("reports a sensor missing from Sensors in every language, as a blocker", () => {
    const issues = check(run({ untilSensor: "gone" }), "java");
    expect(issues).toEqual([{ nodeId: "drive", code: "sensor-reference", path: "waypoints.1.untilSensor",
      message: "Intake Run: Waypoint 1 ends early on a sensor that is not in Sensors. Pick a sensor for End when, or remove the condition.",
      key: "run\u0000sensor-reference\u00001" }]);
    expect(exportBlockers(issues)).toHaveLength(1);
  });

  it("reports the path's limit issues on the step that drives it", () => {
    const issues = check(run({ maxAngVel: -1 }), "java");
    expect(issues).toEqual([expect.objectContaining({ nodeId: "drive", code: "invalid-path-limits", path: "limits",
      message: expect.stringMatching(/^Intake Run: Waypoint 1: Angular limits must be finite and nonnegative/) })]);
    expect(countIssues(issues)).toBe(1);
  });

  it("moves a nested auto's path issue onto the step that runs it", () => {
    const inner = seq("inner-root", composer("inner-drive", "run"));
    const issues = validateAuto(seq("root", nested("run-inner", "inner")), context({
      language: "java", composerRoute: drives, composerPath: (id) => id === "run" ? run({ untilSensor: "gone" }) : undefined, sensors,
      setlistRoot: (id) => id === "inner" ? inner : undefined, setlistName: () => "Pickup",
    }));
    expect(issues).toEqual([expect.objectContaining({ nodeId: "run-inner", code: "sensor-reference",
      message: expect.stringMatching(/^Pickup: Intake Run: Waypoint 1 ends early on a sensor that is not in Sensors/) })]);
  });

  it("reports an End when or command name export refuses, as a blocker only when no language can write it", () => {
    const refused = check(run({ until: "a.b" }), "java");
    expect(refused).toEqual([expect.objectContaining({ nodeId: "drive", code: "unsafe-name", path: "waypoints.1.until",
      key: "run\u0000unsafe-name\u0000waypoints.1.until",
      message: "Intake Run: Waypoint 1: Unsafe end-when predicate identifier 'a.b'. Use a plain name, or a Java method's name followed by ()." })]);
    expect(exportBlockers(refused)).toHaveLength(1);
    const reserved = check(run({ until: "def" }), "python");
    expect(reserved).toEqual([expect.objectContaining({ code: "unsafe-name", language: "python" })]);
    expect(exportBlockers(reserved)).toEqual([]);
    expect(check(run({ until: "def" }), "java")).toEqual([]);
    const events = [{ id: "e", name: "score high", phase: "after" as const }];
    expect(check(run({ events }), "cpp")).toEqual([expect.objectContaining({ code: "unsafe-name", path: "waypoints.1.events.0.name" })]);
  });

  it("keeps and counts each of a step's problems of one kind, one per check", () => {
    const twoLegs: PathProject = { ...run({}), waypoints: [DEPOT_RUN.waypoints[0],
      { ...DEPOT_RUN.waypoints[1], untilSensor: "gone" }, { ...DEPOT_RUN.waypoints[2], untilSensor: "gone2" }] };
    const sensorsGone = check(twoLegs, "java");
    expect(sensorsGone.map((issue) => [issue.code, issue.path])).toEqual([
      ["sensor-reference", "waypoints.1.untilSensor"], ["sensor-reference", "waypoints.2.untilSensor"]]);
    expect(countIssues(sensorsGone)).toBe(2);
    const threeNames = check(run({ events: [{ id: "e", name: "a.b", phase: "after" }],
      failCase: { timeoutSec: 1, command: "c-d" }, until: "e f" }), "java");
    expect(threeNames.map((issue) => [issue.code, issue.path])).toEqual([
      ["unsafe-name", "waypoints.1.events.0.name"], ["unsafe-name", "waypoints.1.failCase.command"], ["unsafe-name", "waypoints.1.until"]]);
    expect(countIssues(threeNames)).toBe(3);
  });

  it("leaves the checks to export when no path lookup is given", () => {
    expect(validateAuto(seq("root", composer("drive", "run")), context({ composerRoute: drives, sensors }))).toEqual([]);
  });

  it("refuses a drive of a path with only its start waypoint, which every binding refuses as the route is built", () => {
    const lone: PathProject = { ...run({}), waypoints: [DEPOT_RUN.waypoints[0]] };
    const issues = validateAuto(seq("root", composer("drive", "run")), context({
      composerRoute: (id) => id === "run" ? route("run", [1.55, 6.7, 0], [1.55, 6.7, 0]) : undefined,
      composerPath: (id) => id === "run" ? lone : undefined, sensors,
    }));
    expect(issues).toStrictEqual([{ nodeId: "drive", code: "path_without_legs",
      message: "Intake Run has only a start waypoint. Add a waypoint to drive to, or pick a different path." }]);
    expect(exportBlockers(issues)).toEqual(issues);
  });

  it("names a path with no waypoints, here and in a nested auto, where a path that is gone keeps its own message", () => {
    const blank: PathProject = { ...run({}), name: "Not started", waypoints: [] };
    const inner = seq("inner-root", composer("inner-drive", "run"));
    const ctx = context({ composerRoute: () => undefined, composerPath: (id) => id === "run" ? blank : undefined, sensors,
      setlistRoot: (id) => id === "inner" ? inner : undefined, setlistName: () => "Pickup" });
    const named = "Not started has no waypoints. Add waypoints to it or pick a different path.";
    expect(validateAuto(seq("root", composer("drive", "run")), ctx)).toEqual([expect.objectContaining({ nodeId: "drive", code: "missing_composer", message: named })]);
    expect(validateAuto(seq("root", nested("run-inner", "inner")), ctx)).toEqual([expect.objectContaining({ nodeId: "run-inner", code: "missing_composer",
      message: `Pickup: ${named}` })]);
    expect(validateAuto(seq("root", composer("drive", "gone")), ctx)).toEqual([expect.objectContaining({ code: "missing_composer",
      message: "This step points to a path that no longer exists or has no waypoints. Pick a different path or delete the step." })]);
  });
});

describe("route connections", () => {
  it.each(["rotational", "mirror", "none"] as const)("compares mixed-alliance joins in the first route's %s frame", (symmetry) => {
    const routes: Record<string, ComposerRouteDefinition> = {
      blue: route("blue", [1, 2, 0], [3, 2, 0]),
      red: { ...route("red", [13, symmetry === "mirror" ? 2 : 6, Math.PI], [12, symmetry === "mirror" ? 2 : 6, Math.PI]), originAlliance: "red" },
      next: route("next", [4, 2, 0], [5, 2, 0]),
    };
    const ctx = context({ composerRoute: (id) => routes[id], allianceGeometry: { fieldLen: 16, fieldWid: 8, symmetry },
      setlistRoot: (id) => id === "nested" ? seq("inner", composer("red"), composer("next")) : undefined });
    const before = structuredClone(routes);
    const result = summarizeSetlistRoute(seq("root", composer("blue"), nested("nested")), ctx);
    expect(result.issues).toEqual([]);
    expect(result.connections).toEqual([]);
    expect(result).toMatchObject({ originAlliance: "blue", entry: { xM: 1, yM: 2, headingRad: 0 }, exit: { xM: 5, yM: 2, headingRad: 0 } });
    expect(routes).toEqual(before);
    routes.red = { ...routes.red, entry: { ...routes.red.entry, xM: 12.9 } };
    const moved = summarizeSetlistRoute(seq("root", composer("blue"), composer("red")), ctx);
    expect(moved.issues).toEqual([]);
    expect(moved.connections).toEqual([expect.objectContaining({ nodeId: "red", routeNodeId: "red", composerId: "red",
      from: { xM: 3, yM: 2, headingRad: 0 }, fromName: "blue", toName: "red" })]);
    // the red start is compared, and driven to, in the blue frame.
    const [connection] = moved.connections;
    expect(connection.to.xM).toBeCloseTo(3.1);
    expect(connection.to.yM).toBeCloseTo(2);
    expect(connection.to.headingRad).toBeCloseTo(0);
    expect(connection.distanceM).toBeCloseTo(0.1);
  });

  it("keeps incompatible frames an issue with no connection", () => {
    const routes: Record<string, ComposerRouteDefinition> = {
      blue: route("blue", [1, 2, 0], [3, 2, 0]),
      neutral: { ...route("neutral", [3, 2, 0], [4, 2, 0]), originAlliance: "neutral" },
      red: { ...route("red", [13, 6, Math.PI], [12, 6, Math.PI], "different-source"), originAlliance: "red" },
    };
    const ctx = context({ composerRoute: (id) => routes[id], allianceGeometry: { fieldLen: 16, fieldWid: 8 } });
    for (const id of ["neutral", "red"]) {
      const root = seq("root", composer("blue"), composer(id));
      expect(validateAuto(root, ctx)).toEqual([expect.objectContaining({ nodeId: id, code: "route_frame_mismatch" })]);
      expect(summarizeSetlistRoute(root, ctx).connections).toEqual([]);
    }
  });

  it("joins within the 5 cm and 3 degree arrival tolerance, wrapped, and connects just outside either", () => {
    const degree = Math.PI / 180;
    const routes: Record<string, ComposerRouteDefinition> = {
      first: route("first", [0, 0, 0], [1, 0, Math.PI]),
      inclusive: route("inclusive", [1.05, 0, -Math.PI + 3 * degree], [2, 0, 0]),
      outsideDistance: route("outsideDistance", [1.05001, 0, Math.PI], [2, 0, 0]),
      outsideHeading: route("outsideHeading", [1, 0, -Math.PI + 3 * degree + 0.0001], [2, 0, 0]),
    };
    const ctx = context({ composerRoute: (id) => routes[id] });
    const connections = (next: string) => summarizeSetlistRoute(seq("root", composer("a", "first"), composer("b", next)), ctx).connections;
    expect(connections("inclusive")).toEqual([]);
    expect(connections("outsideDistance")).toEqual([expect.objectContaining({ nodeId: "b", headingRad: 0 })]);
    expect(connections("outsideDistance")[0].distanceM).toBeCloseTo(0.05001, 8);
    // only the heading differs: the robot turns in place.
    expect(connections("outsideHeading")).toEqual([expect.objectContaining({ nodeId: "b", distanceM: 0 })]);
    expect(connections("outsideHeading")[0].headingRad).toBeCloseTo(3 * degree + 0.0001, 8);
    // the previous route's last Arrive within is the tolerance.
    routes.first = { ...routes.first, exitJoin: { before: { xM: 0, yM: 0 }, fraction: 0, toleranceM: 0.1, toleranceRad: 0.1,
      topMps: 4, accelMps2: 3, endVelocityMps: 0, stops: false } };
    expect(connections("outsideDistance")).toEqual([]);
    expect(connections("outsideHeading")).toEqual([]);
    for (const next of ["outsideDistance", "outsideHeading"]) {
      expect(validateAuto(seq("root", composer("a", "first"), composer("b", next)), ctx)).toEqual([]);
    }
  });

  it("skips the heading check when the previous route's end heading is not fixed", () => {
    const routes: Record<string, ComposerRouteDefinition> = {
      free: route("free", [0, 0, 0], [1, 0, null]),
      turned: route("turned", [1, 0, Math.PI / 2], [2, 0, 0]),
      away: route("away", [3, 0, Math.PI / 2], [4, 0, 0]),
    };
    const ctx = context({ composerRoute: (id) => routes[id] });
    expect(summarizeSetlistRoute(seq("root", composer("free"), composer("turned")), ctx).connections).toEqual([]);
    expect(summarizeSetlistRoute(seq("root", composer("free"), composer("away")), ctx).connections)
      .toEqual([expect.objectContaining({ nodeId: "away", from: { xM: 1, yM: 0, headingRad: null }, distanceM: 2, headingRad: 0 })]);
  });

  it("connects from an unknown pose after a command that drives and never before the first route", () => {
    const routes = {
      a: route("a", [0, 0, 0], [1, 0, 0]),
      b: route("b", [1, 0, 0], [2, 0, 0]),
    };
    const ctx = context({ composerRoute: (id) => routes[id as keyof typeof routes] });
    const connections = (root: SetlistNode) => summarizeSetlistRoute(root, ctx).connections;
    expect(summarizeSetlistRoute(seq("only-safe", commandNode("safe")), ctx).state).toBe(NONE_YET);
    expect(connections(seq("safe-route", commandNode("safe"), composer("a"), composer("b")))).toEqual([]);
    const unknownFrom = { nodeId: "b", routeNodeId: "b", from: null, fromName: null, distanceM: null, headingRad: null };
    expect(connections(seq("opaque", composer("a"), commandNode("drive"), composer("b")))).toEqual([expect.objectContaining(unknownFrom)]);
    // a command with no drive setting keeps the pose, as the libraries do for one
    // that does not require the drivetrain; the connection names it.
    expect(connections(seq("unknown", composer("a"), commandNode("unknown"), composer("b")))).toEqual([]);
    const gap = { a: route("a", [0, 0, 0], [1, 0, 0]), b: route("b", [2, 0, 0], [3, 0, 0]) };
    const gapCtx = context({ composerRoute: (id) => gap[id as keyof typeof gap] });
    expect(summarizeSetlistRoute(seq("unknown-gap", composer("a"), commandNode("unknown"), wait("w"), composer("b")), gapCtx).connections)
      .toEqual([expect.objectContaining({ nodeId: "b", fromName: "a", distanceM: 1, assumes: ["unknown"] })]);
    expect(summarizeSetlistRoute(seq("safe-gap", composer("a"), commandNode("safe"), composer("b")), gapCtx).connections[0].assumes).toBeUndefined();
    // in a group, and cleared once the next route runs.
    expect(summarizeSetlistRoute(seq("grouped", composer("a"), { kind: "group", id: "g", type: "parallel", children: [commandNode("unknown"), commandNode("safe")] }, composer("b")), gapCtx)
      .connections).toEqual([expect.objectContaining({ assumes: ["unknown"] })]);
    expect(connections(seq("first", commandNode("drive"), wait("w"), composer("a"), composer("b")))).toEqual([]);
    for (const root of [seq("opaque", composer("a"), commandNode("drive"), composer("b")), seq("first", commandNode("drive"), composer("a"))]) {
      expect(validateAuto(root, ctx)).toEqual([]);
    }
  });

  it("names the unspecified commands a join depends on, across groups and nested autos", () => {
    const routes = {
      a: route("a", [0, 0, 0], [1, 0, 0]),
      meets: route("meets", [1, 0, 0], [2, 0, 0]),
      gap: route("gap", [3, 0, 0], [4, 0, 0]),
      far: route("far", [6, 0, 0], [7, 0, 0]),
    };
    const nestedRoots: Record<string, SetlistNode> = {
      leadIn: seq("lead-in", commandNode("n-unknown", "unknown"), composer("n-gap", "gap")),
      trailing: seq("trailing", composer("n-a", "a"), commandNode("n-unknown", "unknown")),
      onlyCommand: seq("only-command", commandNode("n-unknown", "unknown")),
    };
    const ctx = context({ composerRoute: (id) => routes[id as keyof typeof routes], setlistRoot: (id) => nestedRoots[id] });
    const summary = (...children: SetlistNode[]) => summarizeSetlistRoute(seq("root", ...children), ctx);
    // paths that meet get no drive, but the join is noted as depending on the command.
    const met = summary(composer("a"), commandNode("unknown"), composer("meets"));
    expect(met.connections).toEqual([]);
    expect(met.assumedJoins).toEqual([{ nodeId: "meets", toName: "meets", fromName: "a", assumes: ["unknown"] }]);
    // the names clear once the next path runs, and repeat only once.
    const cleared = summary(composer("a"), commandNode("unknown"), commandNode("u2", "unknown"), composer("meets"), composer("gap"));
    expect(cleared.assumedJoins[0].assumes).toEqual(["unknown"]);
    expect(cleared.connections).toEqual([expect.objectContaining({ nodeId: "gap", fromName: "meets" })]);
    expect(cleared.connections[0].assumes).toBeUndefined();
    // a Drive command after an unspecified one leaves the pose unknown.
    expect(summary(composer("a"), commandNode("unknown"), commandNode("drive"), composer("gap")).connections)
      .toEqual([expect.objectContaining({ nodeId: "gap", from: null })]);
    // inside a nested auto, before its first path and after its last one.
    expect(summary(composer("a"), nested("lead", "leadIn")).connections)
      .toEqual([expect.objectContaining({ nodeId: "lead", assumes: ["unknown"] })]);
    expect(summary(nested("trail", "trailing"), composer("gap")).connections)
      .toEqual([expect.objectContaining({ nodeId: "gap", fromName: "a", assumes: ["unknown"] })]);
    expect(summary(composer("a"), nested("only", "onlyCommand"), composer("far")).connections)
      .toEqual([expect.objectContaining({ nodeId: "far", assumes: ["unknown"] })]);
    // a race or deadline with no path passes its commands on.
    for (const type of ["race", "deadline"] as const) {
      expect(summary(composer("a"), { kind: "group", id: "g", type, children: [commandNode("unknown"), wait("w")] }, composer("gap")).connections)
        .toEqual([expect.objectContaining({ assumes: ["unknown"] })]);
    }
  });

  it("connects from an unknown pose after a race that drives, and knows the pose again after the connection", () => {
    const routes = {
      a: route("a", [0, 0, 0], [1, 0, 0]),
      branch: route("branch", [1, 0, 0], [2, 0, 0]),
      later: route("later", [2, 0, 0], [3, 0, 0]),
      last: route("last", [3, 0, 0], [4, 0, 0]),
    };
    const ctx = context({ composerRoute: (id) => routes[id as keyof typeof routes] });
    const root = seq("root", composer("a"), {
      kind: "group", id: "race", type: "race",
      children: [composer("branch"), commandNode("safe")],
    }, composer("later"), composer("last"));
    expect(validateAuto(root, ctx)).toEqual([]);
    expect(summarizeSetlistRoute(root, ctx).connections).toEqual([expect.objectContaining({ nodeId: "later", from: null })]);
  });

  it("treats a race's route as the first route when nothing drove before it", () => {
    const routes = {
      branch: route("branch", [1, 0, 0], [2, 0, 0]),
      later: route("later", [5, 0, 0], [6, 0, 0]),
    };
    const ctx = context({ composerRoute: (id) => routes[id as keyof typeof routes],
      setlistRoot: (id) => id === "raced" ? seq("inner", { kind: "group", id: "race", type: "race",
        children: [composer("branch"), commandNode("safe")] }) : undefined });
    expect(summarizeSetlistRoute(seq("root", {
      kind: "group", id: "race", type: "race", children: [composer("branch"), commandNode("safe")],
    }, composer("later")), ctx).connections).toEqual([expect.objectContaining({ nodeId: "later", from: null })]);
    const nestedFirst = summarizeSetlistRoute(seq("root", nested("raced-step", "raced"), composer("later")), ctx);
    expect(nestedFirst.entry).toEqual({ xM: 1, yM: 0, headingRad: 0 });
    expect(nestedFirst.connections).toEqual([expect.objectContaining({ nodeId: "later", from: null })]);
  });

  it("gives a nested auto's entry to its step and keeps its inner connections on its own steps", () => {
    const routes: Record<string, ComposerRouteDefinition> = {
      a: route("a", [0, 0, 0], [1, 0, 0]),
      x: { ...route("x", [5, 0, 0], [6, 0, 0]), name: "X" },
      y: route("y", [6, 0, 0], [7, 0, 0]),
      z: route("z", [9, 0, 0], [10, 0, 0]),
    };
    const definitions: Record<string, SetlistNode> = {
      N: seq("n-root", composer("x"), composer("y")),
      G: seq("g-root", composer("gx", "x"), composer("gz", "z")),
      D: seq("d-root", commandNode("drive"), composer("dx", "x")),
    };
    const ctx = context({ composerRoute: (id) => routes[id], setlistRoot: (id) => definitions[id] });
    const twice = summarizeSetlistRoute(seq("root", composer("a"), nested("n1", "N"), nested("n2", "N")), ctx);
    expect(twice.issues).toEqual([]);
    // the same nested auto, and so the same path step, after two different predecessors.
    expect(twice.connections).toEqual([
      expect.objectContaining({ nodeId: "n1", routeNodeId: "x", composerId: "x", toName: "X", fromName: "a", distanceM: 4 }),
      expect.objectContaining({ nodeId: "n2", routeNodeId: "x", composerId: "x", fromName: "y", distanceM: 2 }),
    ]);
    expect(summarizeSetlistRoute(seq("root", composer("a"), nested("g1", "G")), ctx).connections).toEqual([
      expect.objectContaining({ nodeId: "gz", routeNodeId: "gz", fromName: "X", distanceM: 3 }),
      expect.objectContaining({ nodeId: "g1", routeNodeId: "gx", distanceM: 4 }),
    ]);
    // a nested auto that drives before its first path enters from an unknown pose, unless it runs first.
    expect(summarizeSetlistRoute(seq("root", composer("a"), nested("d1", "D")), ctx).connections)
      .toEqual([expect.objectContaining({ nodeId: "d1", routeNodeId: "dx", from: null })]);
    expect(summarizeSetlistRoute(seq("root", nested("d1", "D"), composer("a")), ctx).connections)
      .toEqual([expect.objectContaining({ nodeId: "a", from: { xM: 6, yM: 0, headingRad: 0 }, distanceM: 6 })]);
  });
});

describe("typed Setlist validation", () => {
  it("resolves each typed project reference by stable ID and keeps missing owners linked", () => {
    const root = seq("root",
      composer("missing-composer"),
      nested("missing-setlist", "gone-setlist"),
    );
    expect(validateAuto(root, context())).toEqual([
      expect.objectContaining({ code: "missing_composer", nodeId: "missing-composer" }),
      expect.objectContaining({ code: "missing_setlist", nodeId: "missing-setlist" }),
    ]);
  });

  it("asks for a target on a step that has none yet, and says a missing one is gone", () => {
    const messages = (node: SetlistNode) => validateAuto(seq("root", node), context()).map((issue) => issue.message);
    expect(messages(composer("d", ""))).toEqual(["Pick a path for this step."]);
    expect(messages(commandNode("c", ""))).toEqual(["Pick a command for this step."]);
    expect(messages(nested("n", ""))).toEqual(["Pick an auto for this step."]);
    expect(messages(composer("d", "gone"))[0]).toMatch(/no longer exists/);
    expect(messages(commandNode("c", "gone"))[0]).toMatch(/no longer in Commands/);
    expect(messages(nested("n", "gone"))[0]).toMatch(/no longer exists/);
  });

  it("reports missing command IDs and conservative concurrent ownership conflicts", () => {
    const ctx = context();
    expect(validateAuto(seq("missing", commandNode("missing")), ctx))
      .toEqual([expect.objectContaining({ code: "missing_command", nodeId: "missing" })]);
    const concurrent: SetlistNode = {
      kind: "group", id: "parallel", type: "parallel",
      children: [commandNode("drive"), commandNode("unknown")],
    };
    expect(validateAuto(concurrent, ctx)).toContainEqual(expect.objectContaining({
      code: "concurrent_drive_ownership", nodeId: "parallel",
    }));
  });

  it("isolates invalid command code refs to the selected language", () => {
    const config = structuredClone(DEFAULT_ROBOT) as RobotConfig;
    config.commands = [{ ...named("partial", "none"), codeRefs: {
      java: "partial_java", python: "partial_python", cpp: "",
    } }];
    const namedCommands = buildNamedCommandLookup(config);
    const root = seq("root", commandNode("use", "partial"));
    expect(validateAuto(root, context({ namedCommands, language: "java" }))).toEqual([]);
    expect(validateAuto(root, context({ namedCommands, language: "python" }))).toEqual([]);
    expect(validateAuto(root, context({ namedCommands, language: "cpp" })))
      .toEqual([expect.objectContaining({ code: "invalid_command_ref", language: "cpp" })]);
  });

  it("terminates cycles once and memoizes repeated nested definitions over a 128-node graph", () => {
    const definitions: Record<string, SetlistNode> = {
      A: seq("A-root", nested("a-to-b", "B")),
      B: seq("B-root", nested("b-to-a", "A")),
    };
    const cycleCtx = context({ setlistRoot: (id) => definitions[id] });
    const cycleErrors = validateAuto(seq("host", nested("host-to-a", "A")), cycleCtx);
    expect(cycleErrors.filter((issue) => issue.code === "reference_cycle")).toHaveLength(1);

    for (let i = 0; i < 128; i++) {
      definitions[`N${i}`] = i === 127
        ? seq(`root-${i}`, commandNode("safe"))
        : seq(`root-${i}`, nested(`next-${i}`, `N${i + 1}`));
    }
    const repeated = seq("repeated", nested("first", "N0"), nested("second", "N0"));
    const result = summarizeSetlistRoute(repeated, context({ setlistRoot: (id) => definitions[id] }));
    expect(result.issues).toEqual([]);
    expect(result.stats.memoHits).toBeGreaterThan(0);
    expect(result.stats.definitionsVisited).toBe(128);
  });

  it("requires deadline child zero and accepts a mixed group, which export writes as a named intermediate", () => {
    const ctx = context({
      composerRoute: (id) => route(id, [0, 0, 0], [1, 0, 0]),
    });
    const deadline: SetlistNode = { kind: "group", id: "deadline", type: "deadline", children: [] };
    expect(validateAuto(deadline, ctx)).toContainEqual(expect.objectContaining({
      code: "missing_deadline_leader", nodeId: "deadline",
    }));

    const mixed: SetlistNode = {
      kind: "group", id: "mixed", type: "parallel", children: [
        commandNode("safe"), { kind: "wait", id: "wait", seconds: 1 },
      ],
    };
    expect(validateAuto(mixed, ctx)).toEqual([]);
  });

  it("puts an issue inside a nested auto on each listed step that runs it, named for the auto that holds it", () => {
    const roots: Record<string, SetlistNode> = {
      outer: seq("outer-root", wait("outer-wait"), nested("outer-to-inner", "inner")),
      inner: seq("inner-root", composer("inner-drive", "")),
    };
    const names: Record<string, string> = { outer: "Outer", inner: "Inner" };
    const root = seq("root", nested("first", "outer"), nested("second", "outer"), composer("own", ""));
    const issues = validateAuto(root, context({ setlistRoot: (id) => roots[id], setlistName: (id) => names[id] }));
    expect(issues).toEqual([
      expect.objectContaining({ nodeId: "first", code: "missing_composer", message: "Inner: Pick a path for this step." }),
      expect.objectContaining({ nodeId: "second", code: "missing_composer", message: "Inner: Pick a path for this step." }),
      expect.objectContaining({ nodeId: "own", code: "missing_composer", message: "Pick a path for this step." }),
    ]);
    // every issue now names a step of the validated auto.
    const listed = new Set(["root", "first", "second", "own"]);
    expect(issues.every((issue) => listed.has(issue.nodeId))).toBe(true);
    // without names the message stays as written.
    expect(validateAuto(seq("root", nested("first", "outer")), context({ setlistRoot: (id) => roots[id] })))
      .toEqual([expect.objectContaining({ nodeId: "first", message: "Pick a path for this step." })]);
  });

  it("counts each problem once while showing it on every step it concerns", () => {
    const roots: Record<string, SetlistNode> = {
      twice: seq("twice-root", composer("a", ""), composer("b", "")),
    };
    const ctx = context({ setlistRoot: (id) => roots[id], setlistName: () => "Twice" });
    // two nodes with one message share an entry per step, and it stands for both.
    const oneStep = validateAuto(seq("root", nested("run", "twice")), ctx);
    expect(oneStep).toEqual([expect.objectContaining({
      nodeId: "run", message: "Twice: Pick a path for this step.",
      sources: [{ setlistId: "twice", nodeId: "a" }, { setlistId: "twice", nodeId: "b" }],
    })]);
    expect(countIssues(oneStep)).toBe(2);
    // run from two steps, the same two problems appear on both and still count twice.
    const twoSteps = validateAuto(seq("root", nested("first", "twice"), nested("second", "twice"), composer("own", "")), ctx);
    expect(twoSteps.map((issue) => issue.nodeId)).toEqual(["first", "second", "own"]);
    expect(countIssues(twoSteps)).toBe(3);
  });

  it("places a nested issue by the auto it was found in when migrated autos share node ids", () => {
    // every migrated pathRefs auto has the root `legacy-root` and steps `legacy-path-<i>-<pathId>`.
    const legacy = (id: string, name: string, pathRefs: string[]) =>
      migrateAuto({ id, name, createdAt: 0, updatedAt: 0, pathRefs });
    const autos = Object.fromEntries([
      legacy("pickup", "Pickup", ["gone"]), legacy("score", "Score", ["gone"]), legacy("blank", "Blank", []),
    ].map((auto) => [auto.id, auto]));
    const host = legacy("host", "Host", [DEPOT_RUN.id]);
    expect(Object.values(autos).map((auto) => auto.root.id)).toEqual(["legacy-root", "legacy-root", "legacy-root"]);
    expect(autos.pickup.root.children[0].id).toBe(autos.score.root.children[0].id);
    const root: SetlistNode = { ...host.root, children: [
      ...host.root.children, nested("run-pickup", "pickup"), nested("run-score", "score"), nested("run-blank", "blank"),
    ] };
    const issues = validateAuto(root, context({
      hostSetlistId: host.id,
      composerRoute: (id) => id === DEPOT_RUN.id ? route(id, [1.55, 6.7, 0], [4.7, 5.05, -0.7]) : undefined,
      setlistRoot: (id) => autos[id]?.root, setlistName: (id) => autos[id]?.name,
    }));
    const gone = "This step points to a path that no longer exists or has no waypoints. Pick a different path or delete the step.";
    expect(issues.map(({ nodeId, code, message }) => ({ nodeId, code, message }))).toEqual([
      { nodeId: "run-pickup", code: "missing_composer", message: `Pickup: ${gone}` },
      { nodeId: "run-score", code: "missing_composer", message: `Score: ${gone}` },
      { nodeId: "run-blank", code: "empty_auto", message: "Blank: This auto has no steps. Add a step before exporting." },
    ]);
  });

  it("blocks every language on a Setlist with no steps, and still writes its code", () => {
    const emptyAuto = "This auto has no steps. Add a step before exporting.";
    const project = (children: SetlistNode[]): AutoProject => ({
      id: "host", name: "Host", createdAt: 0, updatedAt: 0, startPose: null, resetOdometry: true,
      root: { kind: "group", id: "root", type: "sequence", children },
    });
    const empty = validateAuto(seq("root"), context());
    expect(empty).toStrictEqual([{ nodeId: "root", code: "empty_auto", message: emptyAuto }]);
    expect(exportBlockers(empty)).toEqual(empty);
    // the code still renders, so steps can be typed into it.
    expect(buildAutoCodegenIr(project([]), AUTO_LOOKUP).ok).toBe(true);
    // a "Sequence" group's steps go straight into the Setlist, so an empty one adds none.
    expect(validateAuto(seq("root", seq("inner")), context())).toEqual([expect.objectContaining({ nodeId: "root", code: "empty_auto" })]);
    // a nested auto with no steps holds the step that runs it.
    const roots: Record<string, SetlistNode> = { blank: seq("blank-root") };
    expect(validateAuto(seq("root", nested("run-blank", "blank")), context({ setlistRoot: (id) => roots[id], setlistName: () => "Blank" })))
      .toStrictEqual([{ nodeId: "run-blank", code: "empty_auto", message: `Blank: ${emptyAuto}`, sources: [{ setlistId: "blank", nodeId: "blank-root" }] }]);
    // so does an empty "Sequence" group run alongside other steps: export writes it as a Setlist of its own.
    const together: SetlistNode = { kind: "group", id: "together", type: "parallel", children: [wait("w"), seq("inner")] };
    expect(validateAuto(seq("root", together), context())).toStrictEqual([{
      nodeId: "inner", code: "empty_group", message: "'Sequence' has no steps. Add a step to the group, or remove the group.",
    }]);
    expect(buildAutoCodegenIr(project([together]), AUTO_LOOKUP).ok).toBe(true);
  });

  it("blocks a Check side of empty groups, which export writes as a Setlist with no steps", () => {
    const groupMessage = "'Sequence' has no steps. Add a step to the group, or remove the group.";
    const sensors = buildSensorLookup([{ id: "note", label: "Has note", codeRefs: { java: "hasNote", python: "has_note", cpp: "hasNote" } }]);
    const check = (yes: SetlistNode, no: SetlistNode | null): SetlistNode =>
      ({ kind: "check", id: "k", condition: { kind: "sensor", sensorId: "note" }, yes: yes as never, no: no as never });
    // adding a group to a side makes the side a group that holds it.
    const side = seq("side", seq("empty"));
    expect(validateAuto(seq("root", wait("w"), check(wait("y"), side)), context({ sensors }))).toStrictEqual([
      { nodeId: "empty", code: "empty_group", message: groupMessage }]);
    expect(validateAuto(seq("root", wait("w"), check(seq("bare"), null)), context({ sensors }))).toStrictEqual([
      { nodeId: "bare", code: "empty_group", message: groupMessage }]);
    expect(validateAuto(seq("root", wait("w"), check(wait("y"), seq("side", seq("full", wait("z"))))), context({ sensors }))).toEqual([]);
    const project: AutoProject = { id: "host", name: "Host", createdAt: 0, updatedAt: 0, startPose: null, resetOdometry: true,
      root: { kind: "group", id: "root", type: "sequence", children: [wait("w"), check(wait("y"), side)] } };
    // the code still renders, so the side's steps can be typed into it.
    expect(buildAutoCodegenIr(project, { ...AUTO_LOOKUP, sensors }).ok).toBe(true);
  });

  it("checks a mixed group as export writes it and still needs two steps in every concurrent group", () => {
    const mixed: SetlistNode = { kind: "group", id: "mixed", type: "deadline", children: [composer("leader", DEPOT_RUN.id), wait("pause")] };
    const lone: SetlistNode = { kind: "group", id: "lone", type: "race", children: [wait("only")] };
    const ctx = context({
      namedCommands: COMMANDS,
      composerRoute: (id) => id === DEPOT_RUN.id ? route(id, [1.55, 6.7, 0], [4.7, 5.05, -0.7]) : undefined,
    });
    const project = (group: SetlistNode): AutoProject => ({
      id: "host", name: "Host", createdAt: 0, updatedAt: 0, startPose: null, resetOdometry: true,
      root: { kind: "group", id: "root", type: "sequence", children: [group] },
    });
    expect(validateAuto(seq("root", mixed), ctx)).toEqual([]);
    expect(buildAutoCodegenIr(project(mixed), AUTO_LOOKUP).ok).toBe(true);
    // the arity rule has no language: Java, Python and C++ all refuse the group.
    expect(validateAuto(seq("root", lone), ctx)).toStrictEqual([{
      nodeId: "lone", code: "invalid_group_arity",
      message: "'Race' needs at least two steps. Add a step to the group, or remove the group.",
    }]);
    expect(buildAutoCodegenIr(project(lone), AUTO_LOOKUP).ok).toBe(false);
  });
});

describe("a drive's own command that changes the footprint", () => {
  const extend = { kind: "set" as const, target: { inline: { frontM: 0.4, backM: 0, leftM: 0, rightM: 0 } } };
  const config = structuredClone(DEFAULT_ROBOT) as RobotConfig;
  // code binds a field's footprint (Tempo.commands().bind); a Java or Python method makes a new command at each use.
  config.commands = [named("safe", "none"), { ...named("deploy", "none"), label: "Deploy", effect: extend },
    { ...named("later", "none"), label: "Later", effect: extend, codeRefs: { java: "later()", python: "later()", cpp: "makeLater" } }];
  const two: PathProject = { ...structuredClone(DEPOT_RUN), id: "p", name: "Pickup", waypoints: DEPOT_RUN.waypoints.map((waypoint, index) => ({ ...waypoint, id: `w${index}` })) };
  const ctx = (over: Partial<ValidateCtx> = {}) => context({ namedCommands: buildNamedCommandLookup(config), effects: buildEffectMap(config.commands ?? [], []),
    composerRoute: (id) => id === "p" ? route("p", [1.55, 6.7, 0], [4.7, 5.05, -0.7]) : undefined, composerPath: (id) => id === "p" ? two : undefined, ...over });
  const notes = (...commands: NonNullable<RunStep["commands"]>) => validateAuto(seq("root", { kind: "composer", id: "d", composerId: "p", commands }), ctx())
    .filter((issue) => issue.code === "run_footprint_not_exported").map((issue) => issue.runCommand);

  it("notes nothing where code binds the command's footprint, in every language", () => {
    for (const language of ["java", "python", "cpp"] as const) {
      expect(validateAuto(seq("root", { kind: "composer", id: "d", composerId: "p", commands: [{ id: "c", phase: "before", commandId: "deploy" }] }),
        ctx({ language }))).toEqual([]);
    }
    // C++ passes every command by a handle robot code holds, a method's too.
    expect(validateAuto(seq("root", { kind: "composer", id: "d", composerId: "p", commands: [{ id: "c", phase: "before", commandId: "later" }] }),
      ctx({ language: "cpp" }))).toEqual([]);
  });

  it("notes, without stopping export, a footprint code names by a method, which can't be bound", () => {
    const drive: SetlistNode = { kind: "composer", id: "d", composerId: "p", commands: [
      { id: "safe-run", phase: "during", commandId: "safe" }, { id: "later-run", phase: "before", commandId: "later" },
      { id: "later-fail", phase: "onFailure", commandId: "later" }] };
    const issues = validateAuto(seq("root", drive), ctx());
    expect(issues).toStrictEqual([{ nodeId: "d", code: "run_footprint_not_exported", notice: true, language: "java", path: "nodes.d.commands.later-run", runCommand: "later-run",
      message: "The robot plans this drive without the footprint Later gives it, which the preview plans with: Java code names Later by a method, which makes a new command at each use, and a footprint is bound to one command. Name it by a field in Commands to export the footprint." }]);
    expect(exportBlockers(issues)).toEqual([]);
    const to: SetlistNode = { kind: "to", id: "t", x: 3, y: 3, commands: [{ id: "later-at", phase: "at", at: { kind: "matchTime", seconds: 2 }, commandId: "later" }] };
    expect(validateAuto(seq("root", to), ctx({ language: "python" })).map((issue) => [issue.code, issue.notice, issue.runCommand]))
      .toEqual([["run_footprint_not_exported", true, "later-at"]]);
  });

  it("notes a method's footprint the connecting drive plans with, where the path's legs carry it already", () => {
    const extended: PathProject = { ...two, waypoints: two.waypoints.map((waypoint, index) => index === 1
      ? { ...waypoint, events: [{ id: "e", name: "Deploy", phase: "before" as const }] } : waypoint) };
    const drive = (commands: NonNullable<RunStep["commands"]>) => validateAuto(seq("root", { kind: "composer", id: "d", composerId: "p", commands }),
      ctx({ composerPath: (id) => id === "p" ? extended : undefined })).filter((issue) => issue.code === "run_footprint_not_exported").map((issue) => issue.runCommand);
    expect(drive([{ id: "whole", phase: "before", commandId: "later" }])).toEqual(["whole"]);
    // a leg's Before is no part of the connecting drive.
    expect(drive([{ id: "leg", leg: "w1", phase: "before", commandId: "later" }])).toEqual([]);
  });

  it("notes only a command whose footprint the preview plans the drive's legs with", () => {
    // the whole drive's After runs once the last leg is planned, so the preview and the robot plan the same legs.
    expect(notes({ id: "after", phase: "after", commandId: "later" })).toEqual([]);
    expect(notes({ id: "last", leg: "w2", phase: "after", commandId: "later" })).toEqual([]);
    // After at a waypoint before the last carries into the legs after it.
    expect(notes({ id: "first", leg: "w1", phase: "after", commandId: "later" })).toEqual(["first"]);
    expect(notes({ id: "before", phase: "before", commandId: "later" })).toEqual(["before"]);
    expect(notes({ id: "leg", leg: "w2", phase: "before", commandId: "later" })).toEqual(["leg"]);
    expect(notes({ id: "window", phase: "during", commandId: "later", from: 0.2, to: 0.6 })).toEqual(["window"]);
    expect(notes({ id: "at", leg: "w1", phase: "at", at: { kind: "progress", fraction: 0.5 }, commandId: "later" })).toEqual(["at"]);
    // a path whose own command gives its legs the same footprint leaves a run's command nothing to change.
    const extended: PathProject = { ...two, waypoints: two.waypoints.map((waypoint, index) => index === 1
      ? { ...waypoint, events: [{ id: "e", name: "Deploy", phase: "before" as const }] } : waypoint) };
    expect(validateAuto(seq("root", { kind: "composer", id: "d", composerId: "p", commands: [{ id: "leg", leg: "w2", phase: "before", commandId: "later" }] }),
      ctx({ composerPath: (id) => id === "p" ? extended : undefined })).filter((issue) => issue.code === "run_footprint_not_exported")).toEqual([]);
  });
});

describe("a drive's own footprint on a command object another footprint names", () => {
  const command = (id: string, label: string, effect: object, java: string) =>
    ({ ...named(id, "none"), label, effect, codeRefs: { java, python: java, cpp: `make${label}` } }) as NamedCommand;
  const run = (config: RobotConfig, language: ValidateCtx["language"]) => validateAuto(seq("root", { kind: "composer", id: "d", composerId: "p", commands: [
    { id: "c", phase: "before", commandId: "deploy" }, { id: "s", leg: "w1", phase: "after", commandId: "stow" }] }), context({
    language, namedCommands: buildNamedCommandLookup(config), effects: buildEffectMap(config.commands ?? [], []),
    composerRoute: (id) => id === "p" ? route("p", [1.55, 6.7, 0], [4.7, 5.05, -0.7]) : undefined,
    composerPath: (id) => id === "p" ? { ...structuredClone(DEPOT_RUN), id: "p", waypoints: DEPOT_RUN.waypoints.map((waypoint, index) => ({ ...waypoint, id: `w${index}` })) } : undefined,
  }));
  const set = { kind: "set", target: { inline: { frontM: 0.5, backM: 0, leftM: 0, rightM: 0 } } };

  it("blocks that language's export, naming both, as robot code keeps one footprint per command", () => {
    const config = structuredClone(DEFAULT_ROBOT) as RobotConfig;
    config.commands = [command("deploy", "Deploy", set, "arm"), command("stow", "Stow", { kind: "clear" }, "arm")];
    const issues = run(config, "java");
    expect(issues).toStrictEqual([{ nodeId: "d", code: "shared_footprint_object", language: "java", path: "nodes.d.commands.c", runCommand: "c",
      message: "Deploy and Stow are both arm in Java code but have different footprints, and robot code keeps one footprint per command. Give them different commands in Commands, or the same footprint." }]);
    expect(issues.filter((issue) => blocksLanguage(issue, "java"))).toEqual(issues);
    expect(run(config, "python").map((issue) => issue.code)).toEqual(["shared_footprint_object"]);
    // C++ passes each Library command by a handle of its own.
    expect(run(config, "cpp")).toEqual([]);
  });

  it("is free where the commands are apart or the footprints the same", () => {
    const apart = structuredClone(DEFAULT_ROBOT) as RobotConfig;
    apart.commands = [command("deploy", "Deploy", set, "deploy"), command("stow", "Stow", { kind: "clear" }, "stow")];
    expect(run(apart, "java")).toEqual([]);
    const same = structuredClone(DEFAULT_ROBOT) as RobotConfig;
    same.commands = [command("deploy", "Deploy", set, "arm"), command("stow", "Stow", set, "arm")];
    expect(run(same, "java")).toEqual([]);
  });
});

describe("an auto's name", () => {
  const autos = (...entries: [string, string, SetlistNode, string?][]) =>
    entries.map(([id, name, root, folder]) => ({ id, name, root: root as AutoProject["root"], ...(folder ? { folder } : {}) }));
  const waits = (id: string, seconds = 1) => seq(`${id}-root`, wait(`${id}-wait`, seconds));

  it("blocks export when another auto of the name runs differently while autos register by name, naming each by folder", () => {
    const issues = validateAuto(waits("host"), context({ registeredAutos: autos(["host", "Score", waits("host"), "Left"],
      ["other", "Score", waits("other", 2), "Right"], ["third", "Shoot", waits("third")]) }));
    expect(issues).toStrictEqual([{ nodeId: "host-root", code: "duplicate_auto_name",
      message: 'Two autos are named "Score" (Left/Score, Right/Score), and the auto chooser on the robot takes one auto per name. Rename one of them.' }]);
    expect(exportBlockers(issues)).toEqual(issues);
    expect(validateAuto(waits("host"), context({ registeredAutos: autos(["host", "Score", waits("host")], ["b", "Score", waits("b")],
      ["c", "Score", waits("c", 3)]) }))[0].message)
      .toBe('3 autos are named "Score", and the auto chooser on the robot takes one auto per name. Rename all but one.');
  });

  it("notes another auto of the name with the same steps without stopping export, as every registry keeps one of them", () => {
    const issues = validateAuto(waits("host"), context({ registeredAutos: autos(["host", "Score", waits("host")], ["copy", "Score", waits("copy")]) }));
    expect(issues).toStrictEqual([{ nodeId: "host-root", code: "duplicate_auto_name", notice: true,
      message: 'Two autos are named "Score" with the same steps, so the auto chooser on the robot lists the name once.' }]);
    expect(exportBlockers(issues)).toEqual([]);
  });

  it("takes autos of one name to differ where code makes a command or a check anew at each use", () => {
    const config = structuredClone(DEFAULT_ROBOT) as RobotConfig;
    config.commands = [{ id: "field", label: "Field", effect: { kind: "none" }, driveOwnership: "none", codeRefs: { java: "intake", python: "intake", cpp: "MakeIntake" } },
      { id: "method", label: "Method", effect: { kind: "none" }, driveOwnership: "none", codeRefs: { java: "intake()", python: "intake()", cpp: "MakeIntake2" } }];
    const sensors = buildSensorLookup([{ id: "ready", label: "Ready", codeRefs: { java: "ready()", python: "ready", cpp: "ready" } }]);
    const runs = (id: string, ...children: SetlistNode[]) => seq(`${id}-root`, ...children.map((child) => ({ ...child, id: `${id}-${child.id}` })));
    const twice = (language: ValidateCtx["language"], ...children: SetlistNode[]) => validateAuto(runs("host", ...children), context({
      language, namedCommands: buildNamedCommandLookup(config), sensors,
      registeredAutos: autos(["host", "Score", runs("host", ...children)], ["copy", "Score", runs("copy", ...children)]) }))
      .filter((issue) => issue.code === "duplicate_auto_name").map((issue) => issue.notice === true);
    // Java and Python pass a field in once; a method makes a new command at each call.
    expect(twice("java", commandNode("a", "field"))).toEqual([true]);
    expect(twice("python", commandNode("a", "field"))).toEqual([true]);
    expect(twice("java", commandNode("a", "method"))).toEqual([false]);
    expect(twice("python", commandNode("a", "method"))).toEqual([false]);
    // Java wraps a method check in a new lambda at each use; Python passes the check itself.
    const check: SetlistNode = { kind: "check", id: "k", condition: { kind: "sensor", sensorId: "ready" }, yes: wait("y") as never, no: null };
    expect(twice("java", check)).toEqual([false]);
    expect(twice("python", check)).toEqual([true]);
    // C++ autos with a command or a check are taken to differ; one of waits alone runs the same.
    expect(twice("cpp", commandNode("a", "field"))).toEqual([false]);
    expect(twice("cpp", check)).toEqual([false]);
    expect(twice("cpp", wait("w"))).toEqual([true]);
  });

  it("is free while it is the only one, and while autos stay out of the chooser", () => {
    expect(validateAuto(waits("host"), context({ registeredAutos: autos(["host", "Score", waits("host")], ["other", "Score 2", waits("other", 2)]) }))).toEqual([]);
    expect(validateAuto(waits("host"), context())).toEqual([]);
  });
});

describe("a stored conductor step", () => {
  const stored = {
    id: "legacy", name: "Legacy", createdAt: 0, updatedAt: 0, semanticRevision: 3,
    root: { kind: "group", id: "root", type: "sequence", children: [
      { kind: "composer", id: "drive", composerId: DEPOT_RUN.id },
      { kind: "conductor", id: "reactive", conductorId: "fsm-collect" },
      { kind: "command", id: "intake", commandId: "cmd-intake" },
    ] },
  };

  it("loads as a missing command that blocks export while the other steps stay as stored", () => {
    const auto = migrateAuto(structuredClone(stored));
    expect(auto.root.children).toEqual([
      stored.root.children[0],
      { kind: "command", id: "reactive", commandId: "fsm-collect" },
      stored.root.children[2],
    ]);
    const issues = validateAuto(auto.root, context({
      hostSetlistId: auto.id,
      composerRoute: (id) => id === DEPOT_RUN.id ? route(id, [1.55, 6.7, 0], [4.7, 5.05, -0.7]) : undefined,
      namedCommands: COMMANDS,
    }));
    expect(issues).toEqual([expect.objectContaining({ code: "missing_command", nodeId: "reactive" })]);

    const ir = buildAutoCodegenIr(auto, AUTO_LOOKUP);
    expect(ir.ok).toBe(false);
    if (ir.ok) return;
    expect(ir.issues).toEqual([expect.objectContaining({ code: "missing_command", ownerId: "reactive" })]);
  });

  it("exports once the step is removed", () => {
    const auto = migrateAuto(structuredClone(stored));
    const repaired = { ...auto, root: { ...auto.root, children: auto.root.children.filter((node) => node.id !== "reactive") } };
    const ir = buildAutoCodegenIr(repaired, AUTO_LOOKUP);
    expect(ir.ok).toBe(true);
  });
});
