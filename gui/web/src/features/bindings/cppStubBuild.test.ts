// the C++ declarations Commands & Sensors hands out are what a C++ export
// refers to: every handle a path hook, a drive command or a fallback passes and
// every factory a Run step calls is declared by some command's stub, and the
// stubs pasted into one class compile, with the handle reading the command its
// class owns. Handles, owners, factories and sensors share one pool of names:
// a command labelled like another's owner (Spin up owner) takes the next
// number, and a new command's spelled factory keeps clear of every handle.
// Import from code reads only the factories back.
import { describe, expect, it } from "vitest";
import { CPP_COMPILER, cppStubErrors } from "../../test/stubToolchains";
import { generateRoutineSource } from "../../code/codegen";
import type { AutoProject, PathProject } from "../../workspace/projectStore";
import type { NormalizedNamedCommand } from "../robot/robotStore";
import { buildNamedCommandLookup } from "./commandLookup";
import { cppCommandHandles, cppCommandNames, cppCommandOwners, cppSensorNames } from "./cppNames";
import { withDerivedCodeNames } from "./codeNames";
import type { WorkspaceBindings } from "./bindingsModel";
import { mergeDiscovered, scanCppSource } from "./codeDiscovery";
import { robotCodeStub } from "./robotStub";
import { buildSensorLookup } from "./sensorLookup";

const command = (id: string, label: string, cpp: string): NormalizedNamedCommand => ({
  id, label, effect: { kind: "none" }, driveOwnership: "none", codeRefs: { java: `${id}Command`, python: `${id}_command`, cpp },
});
const COMMANDS = [command("spin", "Spin up", "makeSpinUp"), command("intake", "Intake", "makeIntake"), command("stow", "Stow", "makeStow"),
  command("spinOwner", "Spin up owner", "makeSpinUpOwner")];
const SENSORS = [{ id: "note", label: "Has note", codeRefs: { java: "hasNote", python: "has_note", cpp: "hasNote" } }];

const PATH: PathProject = {
  id: "depot", name: "Depot", createdAt: 0, updatedAt: 0, fieldLen: 16.541, fieldWid: 8.069, maxV: 4, maxA: 3, maxC: 8,
  waypoints: [
    { id: "a", x: 1, y: 1, heading: { fixedRad: 0 } },
    { id: "b", x: 3, y: 1, heading: { fixedRad: 0 }, events: [{ id: "e", name: "Intake", phase: "during" }] },
  ],
};

const AUTO = {
  id: "two", name: "Two", createdAt: 0, updatedAt: 0, semanticRevision: 1, startPose: null, resetOdometry: true,
  root: { kind: "group", id: "root", type: "sequence", children: [
    { kind: "composer", id: "d", composerId: "depot", commands: [
      { id: "c1", phase: "during", commandId: "spin" },
      { id: "c2", phase: "endWhen", untilSensor: "note" },
      { id: "c3", phase: "giveUpAfter", seconds: 3 },
      { id: "c4", phase: "onFailure", commandId: "stow" },
    ] },
    { kind: "command", id: "k", commandId: "spin" },
  ] },
} as unknown as AutoProject;

function exported(): string {
  const result = generateRoutineSource(AUTO, "cpp", {
    composer: () => PATH, setlist: () => undefined,
    namedCommands: buildNamedCommandLookup(COMMANDS), sensors: buildSensorLookup(SENSORS),
  });
  if (!result.ok) throw new Error(JSON.stringify(result.issues));
  return result.value.source;
}

const HANDLES = cppCommandHandles(COMMANDS, cppSensorNames(SENSORS));
const OWNERS = cppCommandOwners(COMMANDS, cppSensorNames(SENSORS));

/** every command's C++ stub, with the handle the export passes it by and the member that owns it. */
function stubs(): string[] {
  return COMMANDS.map((entry) => robotCodeStub(entry.codeRefs?.cpp ?? "", "cpp", "command",
    { handle: HANDLES.get(entry.id)!, owner: OWNERS.get(entry.id)! }));
}

const all = (text: string, pattern: RegExp, group = 1) => [...text.matchAll(pattern)].map((match) => match[group]);

describe("a C++ command's stub", () => {
  it("declares the factory, the command its class owns, and the handle to it, in that order", () => {
    expect(robotCodeStub("makeSpinUp", "cpp", "command", { handle: "spinUp", owner: "spinUpOwner" })).toBe([
      "TEMPO_COMMAND makeSpinUp() { return ::tempo::wpilib::cmd::None(); }",
      "::tempo::wpilib::commands::CommandPtr spinUpOwner = makeSpinUp();",
      "::tempo::CommandHandle spinUp = spinUpOwner.get();",
    ].join("\n"));
  });

  it("gives every owner a name no handle, factory, sensor or other owner has", () => {
    // Spin up, made first, keeps spinUpOwner; Spin up owner's handle takes the next number.
    expect(OWNERS.get("spin")).toBe("spinUpOwner");
    expect(HANDLES.get("spinOwner")).toBe("spinUpOwner2");
    expect(OWNERS.get("spinOwner")).toBe("spinUpOwner2Owner");
    const names = [...HANDLES.values(), ...OWNERS.values(), ...COMMANDS.map((entry) => entry.codeRefs.cpp), ...cppSensorNames(SENSORS)];
    expect(new Set(names).size).toBe(names.length);
  });

  it("reads back as each command's factory alone, through Import from code", () => {
    const source = `struct RobotContainer {\n${stubs().join("\n")}\n};\n`;
    const found = scanCppSource(source, "RobotContainer.h");
    expect(found).toEqual(COMMANDS.map((entry, index) => ({ kind: "command", name: entry.codeRefs.cpp, where: "RobotContainer.h", line: 2 + index * 3 })));
    const { bindings, report } = mergeDiscovered({ version: 1, commands: COMMANDS, sensors: [] }, found, "cpp");
    expect(report).toEqual({ added: [], skipped: [], missing: [], matched: COMMANDS.map((entry) => ({ kind: "command", name: entry.codeRefs.cpp })) });
    expect(bindings.commands).toEqual(COMMANDS);
  });

  it("declares every handle and factory the C++ export refers to", () => {
    const source = exported();
    const passed = new Set([
      ...all(source, /\.(?:run_before|run_after|run_on_failure)\(([A-Za-z_]\w*)\)/g),
      ...all(source, /\.run\([^;]*?,\s*([A-Za-z_]\w*)\)/g),
    ]);
    const called = new Set(all(source, /=\s*([A-Za-z_]\w*)\(\);/g));
    // the export passes all three commands by handle and calls one factory.
    expect([...passed].sort()).toEqual(["Intake", "Stow", "spinUp"]);
    expect([...called]).toEqual(["makeSpinUp"]);
    const declared = stubs().join("\n");
    const handles = new Set(all(declared, /::tempo::CommandHandle (\w+) =/g));
    const factories = new Set(all(declared, /TEMPO_COMMAND (\w+)\(\)/g));
    for (const name of passed) expect(handles, `${name} is passed but not declared`).toContain(name);
    for (const name of called) expect(factories, `${name}() is called but not declared`).toContain(name);
  });

  it.skipIf(CPP_COMPILER == null)("compiles pasted into one class, as the names the export passes and calls", () => {
    expect(cppStubErrors(stubs(), [...HANDLES.values()], "auto spinUpCommand = makeSpinUp();\n    (void)spinUpCommand;")).toBe("");
  });
});

describe("C++ names spelled for new commands and sensors", () => {
  /** `bindings` with `entry` added and its blank code names spelled, as adding one in the editor does. */
  const add = (bindings: WorkspaceBindings, kind: "command" | "sensor", id: string, label: string): WorkspaceBindings => {
    const codeRefs = { java: "", python: "", cpp: "" };
    const next = kind === "command"
      ? { ...bindings, commands: [...bindings.commands, { id, label, effect: { kind: "none" as const }, driveOwnership: "none" as const, codeRefs }] }
      : { ...bindings, sensors: [...bindings.sensors, { id, label, codeRefs }] };
    return withDerivedCodeNames(next, bindings);
  };

  /** every C++ identifier the stubs of `bindings` declare, with what declares it, and the stubs themselves. */
  const declared = (bindings: WorkspaceBindings) => {
    const names = cppCommandNames(bindings.commands, cppSensorNames(bindings.sensors));
    const ids: string[] = [];
    const stubs: string[] = [];
    for (const sensor of bindings.sensors) {
      if (!sensor.codeRefs.cpp) continue;
      ids.push(sensor.codeRefs.cpp);
      stubs.push(robotCodeStub(sensor.codeRefs.cpp, "cpp", "sensor"));
    }
    for (const entry of bindings.commands) {
      const hold = names.get(entry.id);
      if (!entry.codeRefs.cpp || !hold) continue;
      ids.push(entry.codeRefs.cpp, hold.handle, hold.owner);
      stubs.push(robotCodeStub(entry.codeRefs.cpp, "cpp", "command", hold));
    }
    return { names, ids, stubs };
  };

  it("keeps a new command's factory off an earlier command's handle", () => {
    let bindings: WorkspaceBindings = { version: 1, commands: [], sensors: [] };
    bindings = add(bindings, "command", "first", "makeIntake");
    bindings = add(bindings, "command", "second", "Intake");
    const { names, ids, stubs } = declared(bindings);
    expect(names.get("first")?.handle).toBe("makeIntake");
    expect(bindings.commands.map((entry) => entry.codeRefs.cpp)).toEqual(["makeMakeIntake", "makeIntake2"]);
    expect(new Set(ids).size).toBe(ids.length);
    if (CPP_COMPILER) expect(cppStubErrors(stubs, [...names.values()].map((hold) => hold.handle))).toBe("");
  });
});
