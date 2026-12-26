import { describe, expect, it } from "vitest";
import { connectorExtension, plansWith, runFootprintGroups, runLegs, runSteps } from "./runFootprint";
import type { PathProject } from "../../workspace/projectStore";
import { buildNamedCommandLookup } from "../bindings/commandLookup";
import { buildEffectMap } from "../bindings/extensionResolve";
import type { NamedCommand, NamedRobotExtension } from "../robot/robotStore";
import type { RunStep, SetlistNode } from "./tree";

const OUT = { frontM: 0.3, backM: 0, leftM: 0, rightM: 0 };
const BACK = { frontM: 0, backM: 0.2, leftM: 0, rightM: 0 };
const presets: NamedRobotExtension[] = [{ id: "out", name: "Intake out", extension: OUT }, { id: "back", name: "Back", extension: BACK }];
const commands: NamedCommand[] = [
  { id: "deploy", name: "deploy", label: "Deploy", effect: { kind: "set", target: { ref: "out" } } },
  { id: "spin", name: "spin", label: "Spin", effect: { kind: "transient", target: { ref: "back" } } },
  { id: "shoot", name: "shoot", label: "Shoot", effect: { kind: "none" } },
  { id: "stow", name: "stow", label: "Stow", effect: { kind: "clear" } },
] as never;
const lookup = buildNamedCommandLookup(commands);
const effects = buildEffectMap(commands, presets);
const path = (id: string, legs = 2): PathProject => ({
  id, name: id, createdAt: 0, updatedAt: 0, fieldLen: 16.541, fieldWid: 8.069, maxV: 4, maxA: 3, maxC: 8,
  waypoints: Array.from({ length: legs + 1 }, (_, i) => ({ id: `${id}-${i}`, x: 1 + i, y: 1, heading: "any" as const })),
});
const paths = { run: path("run"), other: path("other") };
const drive = (id: string, composerId: string, commands: RunStep["commands"] = []): SetlistNode =>
  ({ kind: "composer", id, composerId, commands });
const group = (children: SetlistNode[]): SetlistNode => ({ kind: "group", id: "root", type: "sequence", children });

describe("a run's own footprint", () => {
  it("gives a path drive's legs what its commands leave, and nothing when they change no footprint", () => {
    const step = drive("d", "run", [{ id: "c", leg: "run-2", phase: "before", commandId: "deploy" }]) as RunStep;
    expect(runLegs(step, paths, lookup, effects)).toEqual([null, null, OUT]);
    expect(runLegs(drive("d", "run", [{ id: "c", phase: "during", commandId: "shoot" }]) as RunStep, paths, lookup, effects)).toBeNull();
    expect(runLegs(drive("d", "gone", [{ id: "c", phase: "during", commandId: "deploy" }]) as RunStep, paths, lookup, effects)).toBeNull();
  });

  it("plans the drive to a path's start with the whole run's commands, not a leg's", () => {
    const whole = drive("d", "run", [{ id: "c", phase: "during", commandId: "deploy" }]) as RunStep;
    const leg = drive("d", "run", [{ id: "c", leg: "run-1", phase: "during", commandId: "deploy" }]) as RunStep;
    expect(connectorExtension(whole, lookup, effects)).toEqual(OUT);
    expect(connectorExtension(leg, lookup, effects)).toBeNull();
  });

  it("finds every drive the auto runs, nested autos included, and plans each other footprint a path's runs give it apart", () => {
    const nested = group([drive("n", "run", [{ id: "c", leg: "run-1", phase: "during", commandId: "spin" }])]);
    const root = group([
      drive("a", "run", [{ id: "c", leg: "run-2", phase: "before", commandId: "deploy" }]),
      { kind: "setlist", id: "s", setlistId: "inner" },
      drive("b", "other"),
    ]);
    const steps = runSteps(root, (id) => id === "inner" ? nested : undefined);
    expect([...steps.keys()]).toEqual(["a", "n", "b"]);
    // each run of "run" keeps its own footprint; neither is widened to the other's.
    expect(runFootprintGroups(steps, paths, lookup, effects)).toEqual([
      { pathId: "run", legs: [null, null, OUT], nodeIds: ["a"] },
      { pathId: "run", legs: [null, BACK, null], nodeIds: ["n"] },
    ]);
  });

  it("plans a footprint two runs share once, and none for a run that drives the path as it is", () => {
    const deployed = [{ id: "c", leg: "run-2", phase: "before" as const, commandId: "deploy" }];
    const root = group([
      drive("a", "run", deployed), drive("b", "run", [{ id: "c", phase: "during", commandId: "shoot" }]),
      drive("c", "run", deployed), drive("d", "other"),
    ]);
    expect(runFootprintGroups(runSteps(root, () => undefined), paths, lookup, effects))
      .toEqual([{ pathId: "run", legs: [null, null, OUT], nodeIds: ["a", "c"] }]);
    // commands that leave the footprint the path already plans with need no plan of their own.
    const saved: PathProject = { ...path("saved"), waypoints: [
      { id: "saved-0", x: 1, y: 1, heading: "any" },
      { id: "saved-1", x: 2, y: 1, heading: "any", events: [{ id: "e", name: "deploy", phase: "before" }] },
      { id: "saved-2", x: 3, y: 1, heading: "any" },
    ] };
    const same = group([drive("e", "saved", [{ id: "c", leg: "saved-1", phase: "before", commandId: "deploy" }])]);
    expect(runFootprintGroups(runSteps(same, () => undefined), { saved }, lookup, effects)).toEqual([]);
  });

  it("plans a leg set to no extension with the footprint the path's commands leave, for every run of the path", () => {
    // leg 1 deploys first; leg 2 writes none, so the robot keeps the deploy there.
    const noneLeg: PathProject = { ...path("none-leg"), waypoints: [
      { id: "none-leg-0", x: 1, y: 1, heading: "any" },
      { id: "none-leg-1", x: 2, y: 1, heading: "any", events: [{ id: "e", name: "deploy", phase: "before" }] },
      { id: "none-leg-2", x: 3, y: 1, heading: "any", extensionMode: "none" },
    ] };
    const root = group([
      // this run stows before leg 2; the other drives the path as it is.
      drive("a", "none-leg", [{ id: "c", leg: "none-leg-2", phase: "before", commandId: "stow" }]),
      drive("b", "none-leg"),
    ]);
    const steps = runSteps(root, () => undefined);
    const all = { ...paths, "none-leg": noneLeg };
    expect(runLegs(steps.get("a")!, all, lookup, effects)).toEqual([null, OUT, null]);
    // the path's own plan keeps the deploy on leg 2; this run plans apart without it.
    expect(runFootprintGroups(steps, all, lookup, effects)).toEqual([{ pathId: "none-leg", legs: [null, OUT, null], nodeIds: ["a"] }]);
  });
});

describe("whether the preview plans a run otherwise without some of its commands", () => {
  const plans = (commands: NonNullable<RunStep["commands"]>, without: string[]) => plansWith(drive("d", "run", commands) as RunStep, paths.run, lookup, effects,
    commands.filter((entry) => without.includes(entry.id)));

  it("reads the legs and the connecting drive to the path's start", () => {
    // the whole drive's After runs past the last leg and after the connecting drive.
    expect(plans([{ id: "a", phase: "after", commandId: "deploy" }], ["a"])).toBe(false);
    expect(plans([{ id: "a", leg: "run-1", phase: "after", commandId: "deploy" }], ["a"])).toBe(true);
    expect(plans([{ id: "b", phase: "before", commandId: "deploy" }, { id: "s", phase: "during", commandId: "shoot" }], ["s"])).toBe(false);
    // a path that is extended on every leg still plans its connecting drive with the run's Before.
    const extended = { ...paths.run, waypoints: paths.run.waypoints.map((waypoint, index) => index === 1
      ? { ...waypoint, events: [{ id: "e", name: "deploy", phase: "before" as const }] } : waypoint) };
    const before = { id: "b", phase: "before" as const, commandId: "deploy" };
    expect(plansWith(drive("d", "run", [before]) as RunStep, extended, lookup, effects, [before])).toBe(true);
    // two commands that each give the legs what the other does: neither alone, both together.
    const both = [{ id: "b1", phase: "before" as const, commandId: "deploy" }, { id: "b2", leg: "run-1", phase: "before" as const, commandId: "deploy" }];
    expect(plans(both, ["b1"])).toBe(true);
    expect(plans(both, ["b2"])).toBe(false);
    expect(plans(both, ["b1", "b2"])).toBe(true);
  });
});
