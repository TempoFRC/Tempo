import { describe, expect, it } from "vitest";
import { connectorExtension, runFootprintGroups, runLegs, runSteps } from "./runFootprint";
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
