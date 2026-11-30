// a saved auto whose drive commands or Check cannot all be read still loads:
// entries that cannot be read are left out with a note on their step, entries
// of a kind this version does not know are kept as saved and stop export, and
// a run keeps at most MAX_RUN_COMMANDS commands.
import { describe, expect, it } from "vitest";
import { migrateAutoRecords, storedAutos } from "../../workspace/projectStore";
import { MAX_RUN_COMMANDS, migrateSetlistTree, setLane, storedTree, type RunCommand, type SetlistNode } from "./tree";
import { validateAuto } from "./validate";
import { loadNoteIssues, setLoadNotes } from "./loadNotes";
import { useSettingsStore } from "../settings/settingsStore";
import { exportBlockers } from "../../code/exportIssues";
import { generateRoutineSource } from "../../code/codegen";
import { COMMANDS, DEPOT_RUN } from "../../code/testFixtures";

const drive = (commands: unknown) => ({ kind: "composer", id: "d", composerId: "p", commands });
const root = (...children: unknown[]) => ({ kind: "group", id: "root", type: "sequence", children });
const load = (raw: unknown) => migrateSetlistTree(raw);
const commandsOf = (node: SetlistNode | null) =>
  node?.kind === "group" && node.children[0]?.kind === "composer" ? node.children[0].commands : undefined;

describe("a saved drive's commands", () => {
  it("leave out an entry that is null or has fields of the wrong type, and keep the rest", () => {
    const loaded = load(root(drive([
      null, { id: "a", phase: "during", commandId: "safe" }, { id: "b", phase: "before", commandId: 4 },
      { id: "c", phase: "at", commandId: "safe", at: "halfway" }, { id: "e", phase: "during", commandId: "safe", from: "yes" },
      "during", { phase: "during" },
    ])));
    expect(loaded.issues).toEqual([]);
    expect(commandsOf(loaded.root)).toEqual([{ id: "a", phase: "during", commandId: "safe" }]);
    expect(loaded.notes).toEqual([{ nodeId: "d", message: "6 of this drive's own commands could not be read and were left out." }]);
  });

  it("leave out a list that is not a list", () => {
    const loaded = load(root(drive({ id: "a", phase: "during" })));
    expect(commandsOf(loaded.root)).toBeUndefined();
    expect(loaded.notes).toEqual([{ nodeId: "d", message: "This drive's own commands could not be read and were left out." }]);
  });

  it("keep an entry of a phase or a start this version does not know as it was saved", () => {
    const newer = { id: "a", phase: "whileNear", commandId: "safe", meters: 2 };
    const newerAt = { id: "b", phase: "at", commandId: "safe", at: { kind: "distance", meters: 2 } };
    const loaded = load(root(drive([newer, newerAt])));
    expect(loaded.notes).toEqual([]);
    expect(commandsOf(loaded.root)).toEqual([newer, newerAt]);
    expect(JSON.parse(JSON.stringify(loaded.root))).toEqual(root(drive([newer, newerAt])));
  });

  it("keep the first MAX_RUN_COMMANDS entries of a longer list", () => {
    const many = Array.from({ length: MAX_RUN_COMMANDS + 3 }, (_, index) => ({ id: `c${index}`, phase: "during", commandId: "safe" }));
    const loaded = load(root(drive(many)));
    expect(commandsOf(loaded.root)?.map((entry) => entry.id)).toEqual(many.slice(0, MAX_RUN_COMMANDS).map((entry) => entry.id));
    expect(loaded.notes).toEqual([{ nodeId: "d", message: `This drive had ${MAX_RUN_COMMANDS + 3} commands of its own; the first ${MAX_RUN_COMMANDS} are kept.` }]);
  });
});

describe("a saved Check", () => {
  const check = (over: Record<string, unknown>) => root({ kind: "check", id: "k", condition: { kind: "sensor", sensorId: "note" },
    yes: { kind: "command", id: "y", commandId: "safe" }, no: null, ...over });

  it("loads a test it cannot read as a sensor still to pick", () => {
    for (const condition of [null, { kind: "sensor" }, { kind: "progress", fraction: 0.5 }]) {
      const loaded = load(check({ condition }));
      expect(loaded.root?.kind === "group" && loaded.root.children[0]).toMatchObject({ kind: "check", condition: { kind: "sensor", sensorId: "" } });
      expect(loaded.notes).toEqual([{ nodeId: "k", message: "What this check tests could not be read. Pick a sensor or a match time." }]);
    }
  });

  it("keeps a test of a kind this version does not know", () => {
    const loaded = load(check({ condition: { kind: "voltage", volts: 12 } }));
    expect(loaded.notes).toEqual([]);
    expect(loaded.root?.kind === "group" && loaded.root.children[0]).toMatchObject({ condition: { kind: "voltage", volts: 12 } });
  });

  it("leaves out a side it cannot read and keeps the other", () => {
    for (const no of [
      { kind: "group", id: "g", type: "sequence", children: [] }, { kind: "group", id: "g", type: "parallel", children: [{ kind: "wait", id: "w", seconds: 1 }] },
      { kind: "command" }, "drive", { kind: "wait", id: "w", seconds: 1 },
      { kind: "composer", id: "n" }, { kind: "command", id: "n", commandId: 5 }, { kind: "setlist", id: "n", setlistId: null },
    ]) {
      const loaded = load(check({ no }));
      expect(loaded.issues).toEqual([]);
      expect(loaded.root?.kind === "group" && loaded.root.children[0]).toMatchObject({ yes: { id: "y" }, no: null });
      expect(loaded.root?.kind === "group" && loaded.root.children[0]).not.toHaveProperty("keptSides");
      expect(loaded.notes).toEqual([{ nodeId: "k", message: "The {check.no} side of this check could not be read, and it was left out." }]);
    }
  });

  it("loads a side of several steps as a sequence group, a group of one lane step as that step, and a group of one wait as it was", () => {
    const wait = { kind: "wait", id: "w", seconds: 1 };
    const pick = { kind: "command", id: "c", commandId: "safe" };
    const sideAs = (no: unknown) => {
      const loaded = load(check({ no }));
      expect(loaded.notes).toEqual([]);
      return loaded.root?.kind === "group" && loaded.root.children[0]?.kind === "check" ? loaded.root.children[0].no : undefined;
    };
    expect(sideAs({ kind: "group", id: "g", type: "sequence", children: [pick, wait] }))
      .toEqual({ kind: "group", id: "g", type: "sequence", children: [pick, wait] });
    expect(sideAs({ kind: "group", id: "g", type: "sequential", children: [pick] })).toEqual(pick);
    expect(sideAs({ kind: "group", id: "g", type: "sequence", children: [wait] })).toEqual({ kind: "group", id: "g", type: "sequence", children: [wait] });
  });

  it("keeps a note's names as tokens and reads them in the form Simple names picks when shown", () => {
    const loaded = load(check({ no: "drive" }));
    setLoadNotes("names", loaded.notes);
    try {
      useSettingsStore.setState({ simpleNames: false });
      expect(loadNoteIssues("names").map((issue) => issue.message)).toEqual(["The Otherwise side of this check could not be read, and it was left out."]);
      useSettingsStore.setState({ simpleNames: true });
      expect(loadNoteIssues("names").map((issue) => issue.message)).toEqual(["The No side of this check could not be read, and it was left out."]);
    } finally {
      useSettingsStore.setState({ simpleNames: false });
      setLoadNotes("names", []);
    }
  });

  it("keeps a side of a step kind this version does not know, stops export, and saves it back", () => {
    const newer = { kind: "orbit", id: "n", targets: ["depot", "outpost"] };
    const loaded = load(check({ no: newer }));
    expect(loaded.notes).toEqual([]);
    const node = (loaded.root as Extract<SetlistNode, { kind: "group" }>).children[0] as Extract<SetlistNode, { kind: "check" }>;
    expect(node).toMatchObject({ no: null, keptSides: { no: newer } });
    expect(storedTree(loaded.root!)).toEqual(check({ no: newer }));
    const issues = validateAuto(loaded.root!, {
      hostSetlistId: "host", composerRoute: () => undefined, setlistRoot: () => undefined, namedCommands: COMMANDS, language: "java",
    });
    expect(issues.map((issue) => issue.code)).toContain("unknown_check_side");
    expect(exportBlockers(issues).map((issue) => issue.code)).toContain("unknown_check_side");
    // a step put on that side replaces it, and deleting it clears the side.
    expect(setLane(loaded.root!, "k", "no", null)).toEqual(check({ no: null }));
  });
});

describe("a saved project", () => {
  const record = (id: string, tree: unknown) => ({ id, name: id, createdAt: 0, updatedAt: 0, root: tree, startPose: null });

  it("loads every auto when one has a drive command it cannot read, and notes it on that step without stopping export", () => {
    const autos = migrateAutoRecords({
      bad: record("bad", root(drive([null, { id: "a", phase: "during", commandId: "cmd-aim" }]))),
      good: record("good", root({ kind: "wait", id: "w", seconds: 1 })),
    });
    expect(Object.keys(autos)).toEqual(["bad", "good"]);
    const notes = loadNoteIssues("bad");
    expect(notes).toEqual([{ nodeId: "d", code: "unread_saved_data", notice: true,
      message: "One of this drive's own commands could not be read and was left out." }]);
    expect(exportBlockers(notes)).toEqual([]);
    expect(loadNoteIssues("good")).toEqual([]);
  });

  it("saves an auto with a Check side of a newer kind as it was loaded", () => {
    const newer = { kind: "orbit", id: "n", targets: ["depot"] };
    const raw = { kept: record("kept", root({ kind: "check", id: "k", condition: { kind: "sensor", sensorId: "note" },
      yes: { kind: "command", id: "y", commandId: "cmd-aim" }, no: newer })) };
    const autos = migrateAutoRecords(raw);
    const saved = storedAutos(autos).kept;
    expect(saved.root).toEqual(raw.kept.root);
    const result = generateRoutineSource(autos.kept, "java", { composer: () => undefined, setlist: () => undefined, namedCommands: COMMANDS });
    expect(result.ok).toBe(false);
  });

  it("does not export an auto that keeps a command of a kind this version does not know", () => {
    const autos = migrateAutoRecords({ newer: record("newer", root(drive([{ id: "a", phase: "whileNear", commandId: "cmd-aim" }]))) });
    const path = { ...structuredClone(DEPOT_RUN), id: "p" };
    const result = generateRoutineSource(autos.newer, "java", { composer: (id) => id === "p" ? path : undefined, setlist: () => undefined, namedCommands: COMMANDS });
    expect(result.ok).toBe(false);
    if (!result.ok) expect(result.issues.map((issue) => issue.code)).toContain("unknown_run_command");
    expect((autos.newer.root.children[0] as { commands?: RunCommand[] }).commands).toEqual([{ id: "a", phase: "whileNear", commandId: "cmd-aim" }]);
  });
});
