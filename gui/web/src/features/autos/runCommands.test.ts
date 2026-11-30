import { describe, expect, it } from "vitest";
import { legNumber, runCommandLanding, runCommandsIn, sortRunCommands, withLeg, withPhase, withWaypointIds } from "./runCommands";
import {
  findNode, findParent, innerNodes, migrateSetlistTree, removeNode, setLane, updateNode, withFreshIds,
  type RunCommand, type SetlistNode,
} from "./tree";
import { migrateAuto, type PathProject } from "../../workspace/projectStore";

const PATH = { waypoints: [{ id: "w0", x: 0, y: 0 }, { id: "w1", x: 1, y: 0 }, { id: "w2", x: 2, y: 0 }] } as never;

const check = (): SetlistNode => ({
  kind: "check", id: "k", condition: { kind: "sensor", sensorId: "s" },
  yes: { kind: "composer", id: "y", composerId: "p", commands: [{ id: "c1", phase: "during", commandId: "x" }] },
  no: { kind: "command", id: "n", commandId: "x" },
});

describe("a run's commands", () => {
  it("number a leg by its end waypoint, from 1, and know no leg that ends at the start or is gone", () => {
    expect(legNumber(PATH, "w1")).toBe(1);
    expect(legNumber(PATH, "w2")).toBe(2);
    expect(legNumber(PATH, "w0")).toBeNull();
    expect(legNumber(PATH, "gone")).toBeNull();
    expect(legNumber(undefined, "w1")).toBeNull();
  });

  it("sort whole run first, then each leg in leg order, each keeping its own order, a lost leg last", () => {
    const entries: RunCommand[] = [
      { id: "a", leg: "w2", phase: "before" },
      { id: "b", phase: "during" },
      { id: "c", leg: "gone", phase: "after" },
      { id: "d", leg: "w1", phase: "after" },
      { id: "e", phase: "endWhen" },
      { id: "f", leg: "w2", phase: "at" },
    ];
    expect(sortRunCommands(entries, PATH).map((entry) => entry.id)).toEqual(["b", "e", "d", "a", "f", "c"]);
  });

  it("keep only what a new phase uses when the phase changes", () => {
    const at: RunCommand = { id: "a", leg: "w1", phase: "at", commandId: "x", at: { kind: "progress", fraction: 0.3 } };
    expect(withPhase(at, "before")).toEqual({ id: "a", leg: "w1", phase: "before", commandId: "x" });
    expect(withPhase(at, "endWhen")).toEqual({ id: "a", leg: "w1", phase: "endWhen", until: "" });
    expect(withPhase(at, "giveUpAfter")).toEqual({ id: "a", leg: "w1", phase: "giveUpAfter", seconds: 3 });
    expect(withPhase({ id: "b", phase: "during", commandId: "x" }, "at")).toEqual({ id: "b", phase: "at", commandId: "x", at: { kind: "sensor", sensorId: "" } });
    expect(withPhase({ id: "b", leg: "w2", phase: "during", commandId: "x" }, "at").at).toEqual({ kind: "progress", fraction: 0.5 });
  });

  it("keep a progress fraction when moved to the whole drive", () => {
    const at: RunCommand = { id: "a", leg: "w1", phase: "at", commandId: "x", at: { kind: "progress", fraction: 0.3 } };
    expect(withLeg(at, undefined)).toEqual({ id: "a", phase: "at", commandId: "x", at: { kind: "progress", fraction: 0.3 } });
    expect(withLeg(at, "w2")).toEqual({ ...at, leg: "w2" });
  });

  it("land on another run on the same waypoint's leg, else the same number, and name what else changes in waypoint words", () => {
    const at: RunCommand = { id: "a", leg: "w2", phase: "at", commandId: "x", at: { kind: "progress", fraction: 0.3 } };
    const during: RunCommand = { id: "b", leg: "w2", phase: "during", commandId: "x" };
    const other = { name: "Other", waypoints: [{ id: "o0", x: 0, y: 0 }, { id: "o1", x: 1, y: 0 }, { id: "o2", x: 2, y: 0 }] } as never;
    const inserted = { name: "Copy", waypoints: [{ id: "w0", x: 0, y: 0 }, { id: "n", x: 1, y: 1 }, { id: "w1", x: 1, y: 0 }, { id: "w2", x: 2, y: 0 }] } as never;
    const short = { name: "short", waypoints: [{ id: "s0", x: 0, y: 0 }, { id: "s1", x: 1, y: 0 }] } as never;
    const single = { name: "Single", waypoints: [{ id: "s0", x: 0, y: 0 }] } as never;
    expect(runCommandLanding({ id: "c", phase: "during", commandId: "x" }, PATH, short)).toEqual({ leg: null });
    expect(runCommandLanding(at, PATH, PATH)).toEqual({ leg: 2 });
    expect(runCommandLanding(at, PATH, other)).toEqual({ leg: 2 });
    expect(runCommandLanding(at, PATH, inserted)).toEqual({ leg: 3, change: "At waypoint 3 there." });
    expect(runCommandLanding(at, PATH, short)).toEqual({ leg: 1, change: "30% of the way to waypoint 1 there. Short has no waypoint 2." });
    expect(runCommandLanding(at, PATH, single)).toEqual({ leg: null, refused: "Single has no waypoint after its start to measure the way to." });
    expect(runCommandLanding(at, PATH, undefined)).toEqual({ leg: null, refused: "Its path has no waypoint after its start to measure the way to." });
    expect(runCommandLanding(during, PATH, short)).toEqual({ leg: null, change: "Covers the whole drive there. Short has no waypoint 2." });
    expect(runCommandLanding({ ...during, leg: "gone" }, PATH, short)).toEqual({ leg: null, change: "Covers the whole drive there." });
    // a command before leaving for a waypoint is named by that waypoint, as `.to(n)` names it.
    expect(runCommandLanding({ ...during, phase: "before" }, PATH, inserted)).toEqual({ leg: 3, change: "At waypoint 3 there." });
  });

  it("are found on every drive step, a Check's sides included, in step order", () => {
    const root: SetlistNode = { kind: "group", id: "r", type: "sequence", children: [
      { kind: "composer", id: "d", composerId: "p", commands: [{ id: "c0", phase: "before", commandId: "x" }] },
      check(),
    ] };
    expect(runCommandsIn(root).map(({ step, command }) => [step.id, command.id])).toEqual([["d", "c0"], ["y", "c1"]]);
  });

  it("give waypoints without ids an id, and leave a path whose waypoints all have one as it is", () => {
    let n = 0;
    const bare = { waypoints: [{ x: 0, y: 0 }, { id: "keep", x: 1, y: 0 }] } as never as Pick<PathProject, "waypoints">;
    const minted = withWaypointIds(bare, () => `new-${n++}`);
    expect(minted.waypoints.map((waypoint) => waypoint.id)).toEqual(["new-0", "keep"]);
    expect(withWaypointIds(PATH, () => "x")).toBe(PATH);
  });
});

describe("a Check in the tree", () => {
  it("holds its sides as the steps inside it", () => {
    const root: SetlistNode = { kind: "group", id: "r", type: "sequence", children: [check()] };
    expect(innerNodes(findNode(root, "k")!).map((node) => node.id)).toEqual(["y", "n"]);
    expect(findNode(root, "n")?.kind).toBe("command");
    expect(findParent(root, "y")?.id).toBe("k");
  });

  it("empties the side a removed step held, and edits a side's step in place", () => {
    const root = { kind: "group", id: "r", type: "sequence", children: [check()] } as SetlistNode;
    const removed = removeNode(root, "y");
    expect((findNode(removed, "k") as Extract<SetlistNode, { kind: "check" }>).yes).toBeNull();
    const updated = updateNode(root, "n", { kind: "command", commandId: "other" } as Partial<SetlistNode>);
    expect((findNode(updated, "n") as Extract<SetlistNode, { kind: "command" }>).commandId).toBe("other");
    const filled = setLane(removed, "k", "yes", { kind: "setlist", id: "a", setlistId: "auto" });
    expect(findParent(filled, "a")?.id).toBe("k");
  });

  it("gives every step, side and run command fresh ids when copied", () => {
    const copy = withFreshIds(check());
    const ids = [copy.id, ...innerNodes(copy).map((node) => node.id)];
    expect(ids).not.toContain("k");
    expect(ids).not.toContain("y");
    const yes = (copy as Extract<SetlistNode, { kind: "check" }>).yes as Extract<SetlistNode, { kind: "composer" }>;
    expect(yes.commands![0].id).not.toBe("c1");
    expect(yes.commands![0]).toMatchObject({ phase: "during", commandId: "x" });
  });
});

describe("stored autos", () => {
  const stored = (children: unknown[]) => ({ kind: "group", id: "r", type: "sequence", children });

  it("load a Check and a run's commands with the fields they have and no others", () => {
    const raw = stored([
      { kind: "composer", id: "d", composerId: "p", commands: [
        { id: "c1", phase: "at", leg: "w1", commandId: "x", at: { kind: "progress", fraction: 0.5 }, extra: 1 },
        { id: "c2", phase: "endWhen", until: "beamBroken" },
        { id: "c3", phase: "giveUpAfter", seconds: 2 },
      ] },
      { kind: "check", id: "k", condition: { kind: "matchTime", seconds: 12 }, yes: { kind: "path", id: "y", pathId: "p" }, no: null },
    ]);
    const migrated = migrateSetlistTree(raw);
    expect(migrated.issues).toEqual([]);
    expect(migrated.root).toEqual(stored([
      { kind: "composer", id: "d", composerId: "p", commands: [
        { id: "c1", phase: "at", leg: "w1", commandId: "x", at: { kind: "progress", fraction: 0.5 } },
        { id: "c2", phase: "endWhen", until: "beamBroken" },
        { id: "c3", phase: "giveUpAfter", seconds: 2 },
      ] },
      { kind: "check", id: "k", condition: { kind: "matchTime", seconds: 12 }, yes: { kind: "composer", id: "y", composerId: "p" }, no: null },
    ]));
  });

  it.each([
    ["a run command with an unknown phase", [{ kind: "composer", id: "d", composerId: "p", commands: [{ id: "c", phase: "sometimes" }] }]],
    ["a run command whose condition is not one", [{ kind: "composer", id: "d", composerId: "p", commands: [{ id: "c", phase: "at", at: { kind: "near" } }] }]],
    ["a Check tested on progress", [{ kind: "check", id: "k", condition: { kind: "progress", fraction: 0.5 }, yes: null, no: null }]],
    ["a Check side that is a group", [{ kind: "check", id: "k", condition: { kind: "sensor", sensorId: "s" }, yes: { kind: "group", id: "g", type: "parallel", children: [] }, no: null }]],
    ["a Check side that is a wait", [{ kind: "check", id: "k", condition: { kind: "sensor", sensorId: "s" }, yes: { kind: "wait", id: "w", seconds: 1 }, no: null }]],
  ])("load the rest of a tree with %s", (_name, children) => {
    const migrated = migrateSetlistTree(stored(children));
    expect(migrated.issues).toEqual([]);
    expect(migrated.root?.kind).toBe("group");
  });

  it("from before these features load and serialize unchanged", () => {
    // in the order migrateAuto writes its fields.
    const raw = {
      id: "a", name: "A", createdAt: 1, updatedAt: 2,
      root: stored([
        { kind: "composer", id: "d", composerId: "p", extensionMode: "none" },
        { kind: "group", id: "g", type: "parallel", children: [{ kind: "command", id: "c", commandId: "x" }, { kind: "wait", id: "w", seconds: 1 }] },
      ]),
      semanticRevision: 3, startPose: null, resetOdometry: true,
    };
    expect(JSON.stringify(migrateAuto(structuredClone(raw)))).toBe(JSON.stringify(raw));
  });
});
