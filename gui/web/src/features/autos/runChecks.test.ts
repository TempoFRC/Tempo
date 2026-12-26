// what validation lists for a run's commands and a Check: every rule the
// Setlist bindings enforce that the stored data can break, on the step it
// concerns, with the run command's path for the Commands list.
import { describe, expect, it } from "vitest";
import { buildNamedCommandLookup } from "../bindings/commandLookup";
import { buildSensorLookup } from "../bindings/sensorLookup";
import { countIssues, issueLines, validateAuto, type ValidateCtx } from "./validate";
import { runCommandOfPath } from "./runChecks";
import { DEFAULT_ROBOT, type NamedCommand, type RobotConfig } from "../robot/robotStore";
import type { LaneNode, RunCommand, SetlistNode } from "./tree";
import type { ComposerRouteDefinition } from "./routeSummary";
import type { PathProject } from "../../workspace/projectStore";
import { DEPOT_RUN } from "../../code/testFixtures";

const named = (id: string, ownership: NamedCommand["driveOwnership"], java = `${id}Command`): NamedCommand => ({
  id, label: id, effect: { kind: "none" }, driveOwnership: ownership,
  codeRefs: { java, python: `${id}_command`, cpp: `make${id}` },
});

const PATH: PathProject = {
  ...structuredClone(DEPOT_RUN), id: "p", name: "Pickup",
  waypoints: DEPOT_RUN.waypoints.map((waypoint, index) => ({ ...waypoint, id: `w${index}` })),
};
const ROUTE: ComposerRouteDefinition = {
  id: "p", entry: { xM: 1, yM: 1, headingRad: 0 }, exit: { xM: 3, yM: 1, headingRad: 0 },
  originAlliance: "blue", frameIdentity: "editor",
};
const SENSORS = buildSensorLookup([
  { id: "note", label: "Has note", codeRefs: { java: "hasNote", python: "", cpp: "hasNote" } },
]);

function context(over: Partial<ValidateCtx> = {}): ValidateCtx {
  const config = structuredClone(DEFAULT_ROBOT) as RobotConfig;
  config.commands = [named("safe", "none"), named("drive", "drivetrain"), named("noJava", "none", "")];
  return {
    hostSetlistId: "host", composerRoute: (id) => id === "p" ? ROUTE : undefined, setlistRoot: () => undefined,
    namedCommands: buildNamedCommandLookup(config), language: "java",
    composerPath: (id) => id === "p" ? PATH : undefined, sensors: SENSORS, ...over,
  };
}

const drive = (commands: RunCommand[], id = "d"): SetlistNode => ({ kind: "composer", id, composerId: "p", commands });
const root = (...children: SetlistNode[]): SetlistNode => ({ kind: "group", id: "root", type: "sequence", children });
const codes = (node: SetlistNode, over: Partial<ValidateCtx> = {}) => validateAuto(node, context(over)).map((issue) => issue.code);

describe("a run's commands", () => {
  it("pass when each is complete", () => {
    expect(validateAuto(root(drive([
      { id: "a", phase: "during", commandId: "safe" },
      { id: "b", phase: "at", at: { kind: "matchTime", seconds: 3 }, commandId: "safe" },
      { id: "c", leg: "w2", phase: "at", at: { kind: "progress", fraction: 0.5 }, commandId: "safe" },
      { id: "d", leg: "w2", phase: "endWhen", until: "beamBroken" },
      { id: "e", phase: "giveUpAfter", seconds: 2 },
    ])), context())).toEqual([]);
  });

  it("flag a window that stops before it starts or leaves the drive", () => {
    expect(codes(root(drive([
      { id: "ok", phase: "during", commandId: "safe", from: 0.2, to: 0.8 },
      { id: "flat", leg: "w2", phase: "during", commandId: "safe", from: 0.5, to: 0.5 },
    ])))).toEqual([]);
    expect(codes(root(drive([{ id: "w", phase: "during", commandId: "safe", from: 0.8, to: 0.2 }])))).toEqual(["invalid_run_window"]);
    expect(codes(root(drive([{ id: "w", phase: "during", commandId: "safe", to: 1.5 }])))).toEqual(["invalid_run_window"]);
    expect(codes(root(drive([{ id: "w", phase: "during", commandId: "safe", from: -0.1 }])))).toEqual(["invalid_run_window"]);
  });

  it("stop export at a command stored to run as a window stops, which no binding's run takes, and say what to add instead", () => {
    for (const onEnd of ["safe", "gone", "noJava", ""]) {
      expect(codes(root(drive([{ id: "w", phase: "during", commandId: "safe", from: 0.2, to: 0.8, onEnd }])))).toEqual(["stop_command"]);
    }
    const [whole] = validateAuto(root(drive([{ id: "w", phase: "during", commandId: "safe", from: 0.2, to: 0.8, onEnd: "safe" }])), context());
    expect(whole).toMatchObject({ nodeId: "d", code: "stop_command", runCommand: "w", path: "nodes.d.commands.w" });
    expect(whole.language).toBeUndefined();
    expect(whole.message).toBe("Code can't run safe as the command that runs while driving stops. Clear When it stops, then add safe as its own command with When set to At, 80% of the way.");
    const [leg] = validateAuto(root(drive([{ id: "w", leg: "w2", phase: "during", commandId: "safe", onEnd: "gone" }])), context());
    expect(leg.message).toBe("Code can't run that command as the command that runs on the way to waypoint 2 stops. Clear When it stops, then add that command as its own command with When set to At, 100% of the way.");
  });

  it("name the run command each issue is about", () => {
    const issues = validateAuto(root(drive([{ id: "lost", leg: "gone", phase: "during", commandId: "safe" }])), context());
    expect(issues).toMatchObject([{ nodeId: "d", code: "missing_leg", runCommand: "lost" }]);
    expect(runCommandOfPath(issues[0].path)).toBe("lost");
    expect(issues[0].message).toBe("safe is at a waypoint that Pickup no longer has. Pick another waypoint for it, or the whole drive.");
  });

  it("name each command at a waypoint the path no longer has, and show a message two share once with a count", () => {
    const issues = validateAuto(root(drive([
      { id: "a", leg: "gone", phase: "during", commandId: "safe" }, { id: "b", leg: "gone", phase: "before", commandId: "safe" },
      { id: "c", leg: "gone", phase: "endWhen", until: "x" }, { id: "e", leg: "gone", phase: "giveUpAfter", seconds: 1 },
    ])), context());
    expect(issueLines(issues).map((line) => line.text)).toEqual([
      "safe is at a waypoint that Pickup no longer has. Pick another waypoint for it, or the whole drive. (2 times)",
      "The end condition is at a waypoint that Pickup no longer has. Pick another waypoint for it, or the whole drive.",
      "The time limit is at a waypoint that Pickup no longer has. Pick another waypoint for it, or the whole drive.",
    ]);
    expect(new Set(issueLines(issues).map((line) => line.key)).size).toBe(3);
  });

  it("report the same problem once for each command that has it", () => {
    const issues = validateAuto(root(drive([
      { id: "a", phase: "before" }, { id: "b", phase: "before" }, { id: "c", leg: "w1", phase: "after", commandId: "noJava" },
      { id: "e", leg: "w2", phase: "during", commandId: "noJava" },
    ])), context());
    expect(issues.map((issue) => [issue.code, issue.runCommand])).toEqual([
      ["missing_run_command", "a"], ["missing_run_command", "b"], ["invalid_command_ref", "c"], ["invalid_command_ref", "e"],
    ]);
    expect(issues.map((issue) => issue.message)).toEqual([
      "Pick the command that runs before the whole drive.", "Pick the command that runs before the whole drive.",
      "noJava has no Java code name, or its name has characters code can't use. Set it in Commands.",
      "noJava has no Java code name, or its name has characters code can't use. Set it in Commands.",
    ]);
    expect(countIssues(issues)).toBe(3);
  });

  it("name where a command runs by waypoint, never by leg", () => {
    const messages = validateAuto(root(drive([
      { id: "a", leg: "w1", phase: "before" }, { id: "b", leg: "w2", phase: "before" }, { id: "c", leg: "w2", phase: "during" },
      { id: "d", leg: "w2", phase: "after" }, { id: "e", phase: "at", at: { kind: "progress", fraction: 0.5 }, commandId: "safe" },
      { id: "f", leg: "w1", phase: "at", at: { kind: "progress", fraction: 2 }, commandId: "safe" },
      { id: "g", phase: "at", at: { kind: "matchTime", seconds: 1 }, commandId: "safe" },
    ])), context()).map((issue) => issue.message);
    expect(messages).toEqual([
      "Pick the command that runs before leaving the start.",
      "Pick the command that runs before leaving waypoint 1.",
      "Pick the command that runs on the way to waypoint 2.",
      "Pick the command that runs after arriving at waypoint 2.",
      "A point part of the way to a waypoint is between 0% and 100% of the way there.",
    ]);
    for (const message of messages) expect(message).not.toMatch(/\blegs?\b/i);
  });

  it("refuse a time limit that code would write as zero", () => {
    expect(codes(root(drive([{ id: "a", phase: "giveUpAfter", seconds: 0.0004 }])))).toEqual(["invalid_give_up"]);
    expect(codes(root(drive([{ id: "a", phase: "giveUpAfter", seconds: 0.0005 }])))).toEqual([]);
  });

  it("refuse a command or a start of a kind this version does not know, and keep it", () => {
    const newer = { id: "a", phase: "whileNear", commandId: "safe" } as unknown as RunCommand;
    const newerAt = { id: "b", phase: "at", commandId: "safe", at: { kind: "distance", meters: 2 } } as unknown as RunCommand;
    const issues = validateAuto(root(drive([newer, newerAt])), context());
    expect(issues.map((issue) => [issue.code, issue.runCommand])).toEqual([["unknown_run_command", "a"], ["unknown_run_command", "b"]]);
    expect(issues[1].message).toBe("This command starts on a kind of condition this version of Tempo doesn't know, so it can't edit or export it. Update Tempo, or pick another start.");
  });

  it.each([
    ["an unpicked command", { id: "a", phase: "before" }, "missing_run_command"],
    ["a command no longer in Commands", { id: "a", phase: "after", commandId: "gone" }, "missing_run_command"],
    ["a command that drives the robot", { id: "a", phase: "during", commandId: "drive" }, "run_command_drives"],
    ["a leg that ends at the path's start", { id: "a", leg: "w0", phase: "during", commandId: "safe" }, "missing_leg"],
    ["a point outside its leg", { id: "a", leg: "w1", phase: "at", at: { kind: "progress", fraction: 1.5 }, commandId: "safe" }, "invalid_run_condition"],
    ["a negative match time", { id: "a", phase: "at", at: { kind: "matchTime", seconds: -1 }, commandId: "safe" }, "invalid_run_condition"],
    ["an at with no moment", { id: "a", phase: "at", commandId: "safe" }, "invalid_run_condition"],
    ["an unpicked sensor", { id: "a", phase: "at", at: { kind: "sensor", sensorId: "" }, commandId: "safe" }, "missing_sensor"],
    ["a sensor no longer in Sensors", { id: "a", phase: "endWhen", untilSensor: "gone" }, "missing_sensor"],
    ["an end when with nothing", { id: "a", phase: "endWhen", until: "" }, "invalid_end_when"],
    ["an end when code cannot write", { id: "a", phase: "endWhen", until: "a.b" }, "invalid_end_when"],
    ["a give-up time of zero", { id: "a", phase: "giveUpAfter", seconds: 0 }, "invalid_give_up"],
  ] as [string, RunCommand, string][])("refuse %s", (_name, entry, code) => {
    expect(codes(root(drive([entry])))).toContain(code);
  });

  it("refuse a second end when, give up after or on failure in one scope, and allow one per scope, named by waypoint", () => {
    expect(codes(root(drive([
      { id: "a", phase: "endWhen", until: "x" }, { id: "b", leg: "w1", phase: "endWhen", until: "y" },
      { id: "c", phase: "onFailure", commandId: "safe" }, { id: "d", leg: "w2", phase: "onFailure", commandId: "safe" },
    ])))).toEqual([]);
    const issues = validateAuto(root(drive([
      { id: "a", leg: "w1", phase: "giveUpAfter", seconds: 1 }, { id: "b", leg: "w1", phase: "giveUpAfter", seconds: 2 },
    ])), context());
    expect(issues.map((issue) => [issue.code, runCommandOfPath(issue.path)])).toEqual([["duplicate_run_command", "b"]]);
    expect(issues[0].message).toBe("The way to waypoint 1 has more than one time limit, and the robot keeps only the last. Delete the extra one.");
  });

  it("report a command or sensor code name in the checked language only", () => {
    const withCode = root(drive([{ id: "a", phase: "during", commandId: "noJava" }, { id: "b", phase: "endWhen", untilSensor: "note" }]));
    expect(validateAuto(withCode, context({ language: "java" })).map((issue) => [issue.code, issue.language])).toEqual([["invalid_command_ref", "java"]]);
    expect(validateAuto(withCode, context({ language: "python" })).map((issue) => [issue.code, issue.language])).toEqual([["sensor-reference", "python"]]);
  });

  it("count as their run's own in a group that runs steps together", () => {
    const group: SetlistNode = { kind: "group", id: "g", type: "parallel", children: [
      drive([{ id: "a", phase: "during", commandId: "safe" }]), { kind: "command", id: "c", commandId: "safe" },
    ] };
    expect(codes(root(group))).toContain("concurrent_reference_reuse");
  });
});

describe("a Check", () => {
  const check = (over: Partial<Extract<SetlistNode, { kind: "check" }>> = {}): SetlistNode => ({
    kind: "check", id: "k", condition: { kind: "sensor", sensorId: "note" },
    yes: { kind: "command", id: "y", commandId: "safe" }, no: null, ...over,
  });

  it("passes with a sensor or a match time and a Yes side", () => {
    expect(codes(root(check()))).toEqual([]);
    expect(codes(root(check({ condition: { kind: "matchTime", seconds: 12 } })))).toEqual([]);
  });

  it("needs a Yes side, a sensor and a match time of zero or more", () => {
    expect(codes(root(check({ yes: null })))).toEqual(["missing_check_step"]);
    expect(codes(root(check({ condition: { kind: "sensor", sensorId: "" } })))).toEqual(["missing_sensor"]);
    expect(codes(root(check({ condition: { kind: "matchTime", seconds: -2 } })))).toEqual(["invalid_run_condition"]);
    expect(validateAuto(root(check({ condition: { kind: "sensor", sensorId: "" } })), context())[0].message).toBe("Pick the sensor this check tests from Sensors.");
    expect(codes(root(check({ condition: { kind: "voltage", volts: 12 } as never })))).toEqual(["unknown_condition"]);
  });

  it("checks each side as a step of its own, a drive's commands included", () => {
    const issues = validateAuto(root(check({ no: drive([{ id: "a", phase: "before" }], "n") as LaneNode })), context());
    expect(issues.map((issue) => [issue.nodeId, issue.code])).toEqual([["n", "missing_run_command"]]);
    expect(codes(root(check({ yes: { kind: "command", id: "y", commandId: "gone" } })))).toContain("missing_command");
  });

  it("refuses sides whose paths flip differently between alliances", () => {
    const neutral: ComposerRouteDefinition = { ...ROUTE, id: "q", originAlliance: "neutral" };
    const issues = validateAuto(root(check({
      yes: { kind: "composer", id: "y", composerId: "p" }, no: { kind: "composer", id: "n", composerId: "q" },
    })), context({ composerRoute: (id) => id === "p" ? ROUTE : id === "q" ? neutral : undefined }));
    expect(issues.map((issue) => [issue.nodeId, issue.code])).toEqual([["n", "route_frame_mismatch"]]);
  });

  it("refuses a first path that flips differently from a path on the No side before it", () => {
    const neutral: ComposerRouteDefinition = { ...ROUTE, id: "q", originAlliance: "neutral" };
    const issues = validateAuto(root(
      check({ yes: { kind: "command", id: "y", commandId: "safe" }, no: { kind: "composer", id: "n", composerId: "q" } }),
      { kind: "composer", id: "after", composerId: "p" },
    ), context({ composerRoute: (id) => id === "p" ? ROUTE : id === "q" ? neutral : undefined }));
    expect(issues.map((issue) => [issue.nodeId, issue.code])).toEqual([["after", "route_frame_mismatch"]]);
  });

  describe("with a No side that drives a neutral path", () => {
    const neutral: ComposerRouteDefinition = { ...ROUTE, id: "q", originAlliance: "neutral" };
    const routes = (id: string) => id === "p" ? ROUTE : id === "q" ? neutral : undefined;
    const inner = check({ yes: { kind: "command", id: "y", commandId: "safe" }, no: { kind: "composer", id: "n", composerId: "q" } });

    it("refuses a blue path after an auto that holds the check", () => {
      const issues = validateAuto(root({ kind: "setlist", id: "run-inner", setlistId: "inner" }, { kind: "composer", id: "blue", composerId: "p" }),
        context({ composerRoute: routes, setlistRoot: (id) => id === "inner" ? root(inner) : undefined }));
      expect(issues.map((issue) => [issue.nodeId, issue.code])).toEqual([["blue", "route_frame_mismatch"]]);
    });

    it("refuses a blue path after a group that holds the check", () => {
      const issues = validateAuto(root(
        { kind: "group", id: "g", type: "deadline", children: [inner, { kind: "wait", id: "w", seconds: 1 }] },
        { kind: "composer", id: "blue", composerId: "p" },
      ), context({ composerRoute: routes }));
      expect(issues.map((issue) => [issue.nodeId, issue.code])).toEqual([["blue", "route_frame_mismatch"]]);
    });

    it("passes when every path of the auto is neutral", () => {
      expect(codes(root(inner, { kind: "composer", id: "after", composerId: "q" }), { composerRoute: routes })).toEqual([]);
    });
  });

  it("drives the robot when either side does, in a group that runs steps together", () => {
    const group: SetlistNode = { kind: "group", id: "g", type: "parallel", children: [
      check({ no: { kind: "composer", id: "n", composerId: "p" } }), { kind: "composer", id: "d", composerId: "p" },
    ] };
    expect(codes(root(group))).toContain("concurrent_drive_ownership");
  });
});
