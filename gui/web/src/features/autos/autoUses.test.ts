import { describe, expect, it } from "vitest";
import { autosDriving, extensionWords, runExtensions, waypointList } from "./autoUses";
import type { AutoProject, PathProject } from "../../workspace/projectStore";
import { buildNamedCommandLookup } from "../bindings/commandLookup";
import { buildEffectMap, plannedLegExtensions } from "../bindings/extensionResolve";
import type { NamedCommand, NamedRobotExtension } from "../robot/robotStore";
import type { SetlistNode } from "./tree";

const path = (id: string, name: string, legs: Partial<PathProject["waypoints"][number]>[] = [{}]): PathProject => ({
  id, name, createdAt: 0, updatedAt: 0, fieldLen: 16.541, fieldWid: 8.069, maxV: 4, maxA: 3, maxC: 8,
  waypoints: [{ id: `${id}-0`, x: 1, y: 1, heading: { fixedRad: 0 } },
    ...legs.map((leg, i) => ({ id: `${id}-${i + 1}`, x: 2 + i, y: 1, heading: "any" as const, ...leg }))],
});
const group = (children: SetlistNode[]): Extract<SetlistNode, { kind: "group" }> => ({ kind: "group", id: "root", type: "sequence", children });
const INTAKE_OUT = { frontM: 0.3, backM: 0, leftM: 0, rightM: 0 };
const presets: NamedRobotExtension[] = [{ id: "out", name: "Intake out", extension: INTAKE_OUT }];
const commands: NamedCommand[] = [
  { id: "intake", name: "intake", label: "Intake", effect: { kind: "none" } },
  { id: "shoot", name: "shoot", label: "Shoot", effect: { kind: "none" } },
  { id: "deploy", name: "deploy", label: "Deploy", effect: { kind: "set", target: { ref: "out" } } },
  { id: "stow", name: "stow", label: "Stow", effect: { kind: "clear" } },
] as never;
const lookup = buildNamedCommandLookup(commands);
const effects = buildEffectMap(commands, presets);

describe("what a drive step relates to", () => {
  it("gives each run of a path the legs robot code plans, with that run's own commands counted", () => {
    const zero = { frontM: 0, backM: 0, leftM: 0, rightM: 0 };
    const cases = {
      plain: path("plain", "Plain", [{ events: [{ id: "e", name: "intake", phase: "during" }] }, {}]),
      zero: path("zero", "Zero", [{ extensionMode: "custom", extension: zero }, {}]),
      none: path("none", "None", [{}, { extensionMode: "none" }]),
      deploy: path("deploy", "Deploy", [{ events: [{ id: "e", name: "deploy", phase: "before" }] }, {}]),
      // a leg set to no extension writes none, and the deploy before it still extends the robot there.
      after: path("after", "After", [{ events: [{ id: "e", name: "deploy", phase: "before" }] }, { extensionMode: "none" }]),
    };
    const words = (key: keyof typeof cases, commands: Parameters<typeof runExtensions>[1] = []) =>
      extensionWords(runExtensions(cases[key], commands, lookup, effects), presets);
    expect([words("plain"), words("zero"), words("none"), words("deploy"), words("after")])
      .toEqual([null, null, null, "Intake out on the way to waypoints 1 and 2", "Intake out on the way to waypoints 1 and 2"]);
    expect(words("plain", [{ id: "r", leg: "plain-2", phase: "during", commandId: "deploy" }])).toBe("Intake out on the way to waypoint 2");
    // with no run commands, a path's legs are the ones the robot plans for it.
    for (const key of Object.keys(cases) as (keyof typeof cases)[]) {
      expect(runExtensions(cases[key], [], lookup, effects)).toEqual(plannedLegExtensions(cases[key].waypoints, effects));
    }
  });

  it("finds the other autos that drive a path, through an auto a step runs too, and stops at a cycle", () => {
    const auto = (id: string, name: string, children: SetlistNode[]): AutoProject => ({ id, name, createdAt: 0, updatedAt: 0, root: group(children) });
    const autos = {
      host: auto("host", "Host", [{ kind: "composer", id: "a", composerId: "score" }]),
      direct: auto("direct", "Direct", [{ kind: "group", id: "g", type: "parallel", children: [{ kind: "composer", id: "b", composerId: "score" }] }]),
      through: auto("through", "Through", [{ kind: "setlist", id: "c", setlistId: "direct" }]),
      loop: auto("loop", "Loop", [{ kind: "setlist", id: "d", setlistId: "loop" }]),
      other: auto("other", "Other", [{ kind: "composer", id: "e", composerId: "collect" }]),
    };
    expect(autosDriving("score", autos, "host").map((found) => found.name)).toEqual(["Direct", "Through"]);
    expect(autosDriving("missing", autos, "host")).toEqual([]);
  });
});

describe("extension words", () => {
  it("lists the waypoints that end legs, three or more in a row as a range", () => {
    expect(waypointList([2])).toBe("waypoint 2");
    expect(waypointList([1, 2])).toBe("waypoints 1 and 2");
    expect(waypointList([1, 2, 3])).toBe("waypoints 1 to 3");
    expect(waypointList([1, 3, 5, 6, 7])).toBe("waypoints 1, 3 and 5 to 7");
  });

  it("names the Robot Config extension when every extended leg uses it, else says Extended", () => {
    const other = { frontM: 0, backM: 0.2, leftM: 0, rightM: 0 };
    expect(extensionWords([null, INTAKE_OUT, null, INTAKE_OUT], presets)).toBe("Intake out on the way to waypoints 1 and 3");
    expect(extensionWords([null, INTAKE_OUT, other], presets)).toBe("Extended on the way to waypoints 1 and 2");
    expect(extensionWords([null, other], presets)).toBe("Extended on the way to waypoint 1");
    expect(extensionWords([null, null], presets)).toBeNull();
  });
});
