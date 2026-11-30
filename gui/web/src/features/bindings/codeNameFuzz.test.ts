// seeded runs of many commands and sensors whose labels spell into each
// other's names and into names robot code already has in scope, through both
// ways a registry gets its code names: adding entries one at a time, and
// loading a registry whose names are blank. In every language each code name
// is unique, none is a reserved name, adding an entry renames nothing made
// before it, both ways agree for the same order, and the stubs build and run
// with the language's own toolchain.
import { describe, expect, it } from "vitest";
import type { WorkspaceBindings } from "./bindingsModel";
import { allocateCodeNames, withDerivedCodeNames } from "./codeNames";
import { cppCommandNames, cppSensorNames } from "./cppNames";
import { RESERVED_NAMES } from "./reservedNames";
import { robotCodeStub } from "./robotStub";
import { CPP_COMPILER, JAVAC, PYTHON, cppStubErrors, javaStubErrors, pythonStubErrors } from "../../test/stubToolchains";

const LANGUAGES = ["java", "python", "cpp"] as const;
const EMPTY: WorkspaceBindings = { version: 1, commands: [], sensors: [] };
const blank = () => ({ java: "", python: "", cpp: "" });

const random = (seed: number) => () => {
  seed = (seed + 0x6d2b79f5) | 0;
  let t = Math.imul(seed ^ (seed >>> 15), 1 | seed);
  t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
  return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
};

/** labels that spell into Tempo's and the libraries' names, into each other's handles and
 *  owners, and that start with digits. */
const FIXED = ["123", "123 handle", "make 123", "Intake", "make Intake", "makeIntake", "Intake owner", "Spin up",
  "spin up owner", "Tempo command", "tempo sensor", "errno", "assert", "NULL", "EOF", "min", "max", "print", "list",
  "type", "class", "commands2", "units", "std", "sqrt", "2 piece", "piece 2", "  has   note ", "HAS NOTE", "hasNote"];

/** a label drawn from FIXED or from a reserved name in some language, in a variant of
 *  case, spacing or a leading number. */
function label(next: () => number): string {
  const reserved = LANGUAGES.flatMap((language) => [...RESERVED_NAMES[language]]);
  const base = next() < 0.5 ? FIXED[Math.floor(next() * FIXED.length)] : reserved[Math.floor(next() * reserved.length)];
  const words = base.replace(/_/g, " ");
  switch (Math.floor(next() * 6)) {
    case 0: return words.toUpperCase();
    case 1: return words.toLowerCase();
    case 2: return `  ${words}\t`;
    case 3: return `${Math.floor(next() * 10)} ${words}`;
    case 4: return words.replace(/ /g, "  ");
    default: return base;
  }
}

/** `bindings` with an entry named `name` added and its blank code names spelled, as adding one does. */
function add(bindings: WorkspaceBindings, kind: "command" | "sensor", id: string, name: string): WorkspaceBindings {
  const next = kind === "command"
    ? { ...bindings, commands: [...bindings.commands, { id, label: name, effect: { kind: "none" as const }, driveOwnership: "none" as const, codeRefs: blank() }] }
    : { ...bindings, sensors: [...bindings.sensors, { id, label: name, codeRefs: blank() }] };
  return withDerivedCodeNames(next, bindings);
}

/** every identifier `bindings` makes robot code declare, by language, with the stubs. */
function declared(bindings: WorkspaceBindings) {
  const cpp = cppCommandNames(bindings.commands, cppSensorNames(bindings.sensors));
  const ids: Record<(typeof LANGUAGES)[number], string[]> = { java: [], python: [], cpp: [] };
  const stubs: Record<(typeof LANGUAGES)[number], string[]> = { java: [], python: [], cpp: [] };
  for (const language of LANGUAGES) {
    for (const sensor of bindings.sensors) {
      if (!sensor.codeRefs[language]) continue;
      ids[language].push(sensor.codeRefs[language]);
      stubs[language].push(robotCodeStub(sensor.codeRefs[language], language, "sensor"));
    }
    for (const command of bindings.commands) {
      if (!command.codeRefs[language]) continue;
      ids[language].push(command.codeRefs[language]);
      const hold = language === "cpp" ? cpp.get(command.id) : undefined;
      if (hold) ids.cpp.push(hold.handle, hold.owner);
      stubs[language].push(robotCodeStub(command.codeRefs[language], language, "command", hold));
    }
  }
  return { cpp, ids, stubs };
}

function expectSound(bindings: WorkspaceBindings, context: string) {
  const { ids } = declared(bindings);
  for (const language of LANGUAGES) {
    expect(ids[language].filter((name, index) => ids[language].indexOf(name) !== index), `${language} repeats, ${context}`).toEqual([]);
    expect(ids[language].filter((name) => RESERVED_NAMES[language].has(name)), `${language} reserved, ${context}`).toEqual([]);
  }
}

function expectBuilds(bindings: WorkspaceBindings) {
  const { cpp, stubs } = declared(bindings);
  if (CPP_COMPILER) expect(cppStubErrors(stubs.cpp, [...cpp.values()].map((hold) => hold.handle))).toBe("");
  if (PYTHON) expect(pythonStubErrors(stubs.python)).toBe("");
  if (JAVAC) expect(javaStubErrors(stubs.java)).toBe("");
}

/** a seeded list of entries to add: [kind, id, label]. */
function entries(seed: number, count: number): ["command" | "sensor", string, string][] {
  const next = random(seed);
  return Array.from({ length: count }, (_, n) => [next() < 0.7 ? "command" : "sensor", `entry${n}`, label(next)]);
}

describe("code names for many colliding commands and sensors", () => {
  // a toolchain that accepted everything would pass every case below.
  it("has each toolchain refuse a stub that takes a name robot code already has", () => {
    if (CPP_COMPILER) {
      expect(cppStubErrors(["TEMPO_SENSOR errno = [] { return false; };"], [])).not.toBe("");
      expect(cppStubErrors(["TEMPO_SENSOR sqrt = [] { return false; };"], [])).not.toBe("");
    }
    if (PYTHON) expect(pythonStubErrors(["tempo_command = tempo_command(commands2.cmd.none())"])).toMatch(/TypeError/);
    if (JAVAC) expect(javaStubErrors(["@TempoSensor BooleanSupplier class = () -> false;"])).not.toBe("");
  });

  it("names the two that collided: a handle from a factory and a factory spelled from a label", () => {
    const loaded = allocateCodeNames({ version: 1, sensors: [], commands: ["123", "123 handle"].map((name, n) => ({
      id: `c${n}`, label: name, effect: { kind: "none" as const }, driveOwnership: "none" as const, codeRefs: blank() })) });
    expect(loaded.bindings.commands.map((command) => command.codeRefs.cpp)).toEqual(["make123", "make123Handle2"]);
    expect(loaded.cpp.get("c0")?.handle).toBe("make123Handle");
    expectSound(loaded.bindings, "loading 123 and 123 handle");
    expectBuilds(loaded.bindings);
  });

  it("keeps Tempo's own markers and a C library macro free", () => {
    const loaded = withDerivedCodeNames({ version: 1, commands: [{ id: "c", label: "Tempo command", effect: { kind: "none" }, driveOwnership: "none", codeRefs: blank() }],
      sensors: [{ id: "s", label: "errno", codeRefs: blank() }] });
    expect(loaded.commands[0].codeRefs.python).toBe("tempo_command2");
    expect(loaded.sensors[0].codeRefs.cpp).toBe("errno2");
    expectBuilds(loaded);
  });

  if (!CPP_COMPILER || !PYTHON || !JAVAC) {
    it.skip(`builds stubs only with the toolchains this machine has: ${[!CPP_COMPILER && "no C++ compiler", !PYTHON && "no python3", !JAVAC && "no javac"].filter(Boolean).join(", ")}`, () => {});
  }

  it.each([1, 2, 3, 4, 5, 6, 7, 8])("adds entries one at a time, renaming nothing, seed %i", (seed) => {
    let bindings = EMPTY;
    for (const [kind, id, name] of entries(seed, 36)) {
      const before = declared(bindings);
      bindings = add(bindings, kind, id, name);
      const after = declared(bindings);
      for (const [command, hold] of before.cpp) expect(after.cpp.get(command), `adding ${JSON.stringify(name)} renamed ${command}`).toEqual(hold);
      expectSound(bindings, `after adding ${JSON.stringify(name)}`);
    }
    expectBuilds(bindings);
  });

  it.each([1, 2, 3, 4, 5, 6, 7, 8])("loads a registry with blank names as adding them in its order does, seed %i", (seed) => {
    const list = entries(seed + 100, 36);
    // the allocator's order: commands as created, then sensors.
    const ordered = [...list.filter(([kind]) => kind === "command"), ...list.filter(([kind]) => kind === "sensor")];
    const loaded = allocateCodeNames({
      version: 1,
      commands: ordered.filter(([kind]) => kind === "command").map(([, id, name]) => ({ id, label: name, effect: { kind: "none" as const }, driveOwnership: "none" as const, codeRefs: blank() })),
      sensors: ordered.filter(([kind]) => kind === "sensor").map(([, id, name]) => ({ id, label: name, codeRefs: blank() })),
    }).bindings;
    let added = EMPTY;
    for (const [kind, id, name] of ordered) added = add(added, kind, id, name);
    expect(loaded).toEqual(added);
    expectSound(loaded, "loading blank names");
    expectBuilds(loaded);
  });
});
