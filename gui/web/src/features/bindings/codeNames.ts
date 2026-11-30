// code names a command or sensor gets from its name in Tempo, so a team can
// type "Spin up" and export at once. A blank code name is spelled from the
// name; one already set, typed or spelled, stays as it is when the name
// changes, so robot code that uses it keeps compiling.
import { codeReferenceName, isCodeReference, type CodeReferenceKind } from "../robot/robotStore";
import { capital } from "../../vocabulary/text";
import type { CommandCodeLanguage } from "./commandLookup";
import type { WorkspaceBindings } from "./bindingsModel";
import { allocateCppNames, cppSensorNames, type CppCommandNames } from "./cppNames";
import { RESERVED_NAMES } from "./reservedNames";

type CodeRefs = { java: string; python: string; cpp: string };

/** the words of a name: split on anything but letters and digits, and where a lowercase
 *  letter meets an uppercase one, so "Spin up", "spin_up" and "spinUp" read the same. */
function words(name: string): string[] {
  return name.replace(/([a-z0-9])([A-Z])/g, "$1 $2").split(/[^A-Za-z0-9]+/).filter(Boolean).map((word) => word.toLowerCase());
}


/** a code name in `language` built from a name's words, or "" when its words make none
 *  (a name with no letters, or one that starts with a digit in a language that forbids it).
 *  A reserved name is still returned; the allocator numbers it. */
function usable(candidate: string, language: CommandCodeLanguage, kind: CodeReferenceKind): string {
  return candidate && isCodeReference(candidate, language, kind) ? candidate : "";
}

/**
 * the code names Tempo writes for a command or sensor named `name`: Java and C++ use
 * lowerCamelCase and Python snake_case, the conventions of each language's robot code. A
 * C++ command is a factory that returns a fresh command each time it is called, so its
 * name starts with "make": make + SpinUp.
 */
export function derivedCodeRefs(name: string, kind: CodeReferenceKind): CodeRefs {
  const parts = words(name);
  if (parts.length === 0) return { java: "", python: "", cpp: "" };
  const camel = parts[0] + parts.slice(1).map(capital).join("");
  const snake = parts.join("_");
  const cpp = kind === "command" ? `make${parts.map(capital).join("")}` : camel;
  return {
    java: usable(camel, "java", kind),
    python: usable(snake, "python", kind),
    cpp: usable(cpp, "cpp", kind),
  };
}

const LANGUAGES: readonly CommandCodeLanguage[] = ["java", "python", "cpp"];

/** `candidate`, or with the first number from 2 that makes it free in `taken`. */
function unique(candidate: string, taken: ReadonlySet<string>): string {
  if (!taken.has(candidate)) return candidate;
  for (let n = 2; ; n++) if (!taken.has(`${candidate}${n}`)) return `${candidate}${n}`;
}

/** the languages whose code name `previous` had and `refs` has emptied. */
function emptied(refs: CodeRefs, previous: CodeRefs | undefined): Set<CommandCodeLanguage> {
  return new Set(previous ? LANGUAGES.filter((language) => previous[language].trim() !== "" && refs[language].trim() === "") : []);
}

/** what allocateCodeNames gives: `bindings` with every blank code name spelled, and each
 *  command's C++ handle and owner. */
export interface CodeNameAllocation {
  readonly bindings: WorkspaceBindings;
  readonly cpp: Map<string, CppCommandNames>;
}

/**
 * Fill blank command and sensor code names, including C++ handles and owners
 * (allocateCppNames). Registry loading and entry creation share this allocator.
 *
 * Each language's pool includes RESERVED_NAMES and existing code names, which
 * remain unchanged. Allocate commands in creation order, then sensors. Derive
 * blank names from labels and resolve collisions with suffixes starting at 2.
 * In C++, allocate each command's factory, handle and owner together, before
 * allocating sensor names. Later allocations cannot reuse earlier names.
 * `previous` identifies names cleared by an edit so they stay blank. Preserve
 * stored fields for languages outside the three supported here.
 */
export function allocateCodeNames(bindings: WorkspaceBindings, previous?: WorkspaceBindings): CodeNameAllocation {
  const commandRefs = new Map(previous?.commands.map((command) => [command.id, command.codeRefs]) ?? []);
  const sensorRefs = new Map(previous?.sensors.map((sensor) => [sensor.id, sensor.codeRefs]) ?? []);
  const pools = Object.fromEntries(LANGUAGES.map((language) => [language, new Set<string>([...RESERVED_NAMES[language],
    ...[...bindings.commands, ...bindings.sensors].map((entry) => entry.codeRefs[language].trim()).filter(Boolean).map(codeReferenceName)])])) as
    Record<CommandCodeLanguage, Set<string>>;
  const spell = (refs: CodeRefs, name: string, kind: CodeReferenceKind, cleared: ReadonlySet<CommandCodeLanguage>, language: CommandCodeLanguage,
    pool: ReadonlySet<string>): string => {
    if (refs[language].trim() !== "" || cleared.has(language)) return refs[language];
    const next = derivedCodeRefs(name, kind)[language];
    return next ? unique(next, pool) : "";
  };
  const fillJavaPython = <T extends { codeRefs: CodeRefs; label: string }>(entry: T, kind: CodeReferenceKind, cleared: ReadonlySet<CommandCodeLanguage>): T => {
    const codeRefs = { ...entry.codeRefs };
    for (const language of ["java", "python"] as const) {
      codeRefs[language] = spell(entry.codeRefs, entry.label, kind, cleared, language, pools[language]);
      if (codeRefs[language]) pools[language].add(codeReferenceName(codeRefs[language]));
    }
    return { ...entry, codeRefs };
  };

  const commands = bindings.commands.map((command) => fillJavaPython(command, "command", emptied(command.codeRefs, commandRefs.get(command.id))));
  const sensors = bindings.sensors.map((sensor) => fillJavaPython(sensor, "sensor", emptied(sensor.codeRefs, sensorRefs.get(sensor.id))));
  const cleared = new Map(commands.map((command) => [command.id, emptied(command.codeRefs, commandRefs.get(command.id))]));
  const allocation = allocateCppNames(commands, cppSensorNames(sensors), (command, taken) => {
    const entry = commands.find((item) => item.id === command.id)!;
    return spell(entry.codeRefs, entry.label, "command", cleared.get(entry.id) ?? new Set(), "cpp", taken);
  });
  const filledCommands = commands.map((command) => allocation.factories.has(command.id)
    ? { ...command, codeRefs: { ...command.codeRefs, cpp: allocation.factories.get(command.id)! } } : command);
  const filledSensors = sensors.map((sensor) => {
    const cpp = spell(sensor.codeRefs, sensor.label, "sensor", emptied(sensor.codeRefs, sensorRefs.get(sensor.id)), "cpp", allocation.taken);
    if (cpp) allocation.taken.add(cpp);
    return cpp === sensor.codeRefs.cpp ? sensor : { ...sensor, codeRefs: { ...sensor.codeRefs, cpp } };
  });
  return { bindings: { ...bindings, commands: filledCommands, sensors: filledSensors }, cpp: allocation.names };
}

/** the code names a new command or sensor named `name` would get, added after what
 *  `bindings` already holds (allocateCodeNames). */
export function spelledCodeRefs(bindings: WorkspaceBindings, name: string, kind: CodeReferenceKind): CodeRefs {
  const draft = { id: "\u0000draft", label: name, codeRefs: { java: "", python: "", cpp: "" } };
  const next: WorkspaceBindings = kind === "command"
    ? { ...bindings, commands: [...bindings.commands, { ...draft, effect: { kind: "none" }, driveOwnership: "none" }] }
    : { ...bindings, sensors: [...bindings.sensors, draft] };
  const filled = allocateCodeNames(next).bindings;
  const entry = kind === "command" ? filled.commands.at(-1)! : filled.sensors.at(-1)!;
  return { java: entry.codeRefs.java, python: entry.codeRefs.python, cpp: entry.codeRefs.cpp };
}

/** `bindings` with each blank code name spelled (allocateCodeNames). */
export function withDerivedCodeNames(bindings: WorkspaceBindings, previous?: WorkspaceBindings): WorkspaceBindings {
  return allocateCodeNames(bindings, previous).bindings;
}
