// codegen writes robot code against Tempo's Setlist wrappers, and those three
// wrappers have independent source definitions. A snapshot of the
// emitted string keeps passing while a wrapper is renamed underneath it, so it
// cannot catch a rename on the library side.
//
// the second half of this file therefore reads the real wrapper sources and
// asserts that every Setlist method the emitters can produce is declared there,
// per language. It matches declarations only, never call sites or comments, so
// a name that survives in prose alone does not keep the test green.
//
// the library lives at the repository root; TEMPO_CORE can select another
// checkout. Missing sources skip the parity half and fail the CI parity gate.
import { existsSync, readFileSync } from "node:fs";
import { resolve } from "node:path";
import { repoRoot } from "../test/paths";
import { describe, expect, it } from "vitest";
import { generateRoutineSource } from "./codegen";
import { buildNamedCommandLookup } from "../features/bindings/commandLookup";
import type { AutoCodegenLookup } from "./autoIr";
import { DEFAULT_ROBOT, type RobotConfig } from "../features/robot/robotStore";
import type { AutoProject } from "../workspace/projectStore";
import { DEPOT_RUN } from "./testFixtures";
import { buildSensorLookup } from "../features/bindings/sensorLookup";

type Lang = "java" | "python" | "cpp";

const robot: RobotConfig = {
  ...structuredClone(DEFAULT_ROBOT),
  commands: [{
    id: "cmd-intake", label: "Intake", effect: { kind: "none" },
    codeRefs: { java: "intakeCommand", python: "intake_command", cpp: "makeIntakeCommand" },
    driveOwnership: "none",
  }],
};
const commands = buildNamedCommandLookup(robot);

// another auto, run in place by the one under test.
const nestedAuto: AutoProject = {
  id: "nested-auto", name: "Nested Auto", createdAt: 0, updatedAt: 0, startPose: null,
  root: { kind: "group", id: "nested-root", type: "sequence", children: [
    { kind: "command", id: "nested-command", commandId: "cmd-intake" },
  ] },
};

const lookup: AutoCodegenLookup = {
  composer: (id) => (id === DEPOT_RUN.id ? DEPOT_RUN : undefined),
  setlist: (id) => (id === nestedAuto.id ? nestedAuto : undefined),
  namedCommands: commands,
};

// one step of each kind: a path, a drive to a target, a command, another auto, a wait and each group.
const everyStatementKind: AutoProject = {
  id: "parity-auto", name: "Parity Auto", createdAt: 0, updatedAt: 0, startPose: null,
  root: { kind: "group", id: "parity-root", type: "sequence", children: [
    { kind: "composer", id: "drive-use", composerId: DEPOT_RUN.id },
    { kind: "to", id: "to-use", x: 2, y: 6.5 },
    { kind: "command", id: "run-command-use", commandId: "cmd-intake" },
    { kind: "setlist", id: "run-auto-use", setlistId: nestedAuto.id },
    { kind: "wait", id: "wait-use", seconds: 0.5 },
    { kind: "group", id: "parallel-use", type: "parallel", children: [
      { kind: "command", id: "p-command", commandId: "cmd-intake" },
      { kind: "wait", id: "p-wait", seconds: 0.1 },
    ] },
    { kind: "group", id: "race-use", type: "race", children: [
      { kind: "command", id: "r-command", commandId: "cmd-intake" },
      { kind: "wait", id: "r-wait", seconds: 0.2 },
    ] },
    { kind: "group", id: "deadline-use", type: "deadline", children: [
      { kind: "command", id: "d-command", commandId: "cmd-intake" },
      { kind: "wait", id: "d-wait", seconds: 0.3 },
    ] },
  ] },
};

function generated(language: Lang): string {
  const result = generateRoutineSource(everyStatementKind, language, lookup);
  if (!result.ok) throw new Error(`codegen failed for ${language}: ${JSON.stringify(result.issues)}`);
  return result.value.source;
}

/** drop comments so a name mentioned only in prose is never read as code. */
function stripComments(source: string, language: Lang): string {
  const withoutBlocks = language === "python" ? source : source.replace(/\/\*[\s\S]*?\*\//g, " ");
  const line = language === "python" ? /#.*$/gm : /\/\/.*$/gm;
  return withoutBlocks.replace(line, " ");
}

/** the Setlist definitions of the emitted source, without its Composer definitions. */
function setlistBlocks(language: Lang): string {
  const blocks = generated(language).split(/^(?:\/\/|#) (?=(?:Composer|Setlist): )/m);
  return blocks.filter((block) => block.startsWith("Setlist: ")).map((block) => stripComments(block, language)).join("\n");
}

/** every Setlist method the emitted source calls, including its named factory. */
function emittedSetlistMethods(language: Lang): Set<string> {
  // a wait's `Seconds.of(...)` is a WPILib unit factory, not a Setlist call.
  const code = setlistBlocks(language).replace(/\bSeconds\.of\s*\(/g, "(");
  const names = new Set<string>();
  for (const [, name] of code.matchAll(/\.([A-Za-z_]\w*)\s*\(/g)) names.add(name);
  if (/\btempo::Setlist::named\s*\(/.test(code)) names.add("named");
  return names;
}

// pinned, so a change to the emitters shows up as an edit here and this file
// still guards something when the library checkout is absent.
const EXPECTED: Record<Lang, readonly string[]> = {
  java: ["deadline", "drive", "named", "parallel", "race", "then", "to", "wait"],
  python: ["deadline", "drive", "named", "parallel", "race", "then", "to", "wait"],
  cpp: ["deadline", "drive", "named", "parallel", "race", "then", "to", "wait"],
};

describe("the Setlist calls codegen emits", () => {
  for (const language of ["java", "python", "cpp"] as const) {
    it(`are exactly the pinned set for ${language}`, () => {
      expect([...emittedSetlistMethods(language)].sort()).toEqual([...EXPECTED[language]]);
    });

    it(`call neither a renamed step, a static sequence factory nor Step in ${language}`, () => {
      expect(stripComments(generated(language), language)).not.toMatch(/\.run\s*\(|\.wait_?[sS]econds\s*\(|Setlist(?:\.|::)sequence|\bStep\b/);
    });
  }
});

/** the wrapper sources a language's emitted calls have to resolve against. */
const WRAPPERS: Record<Lang, readonly string[]> = {
  java: ["java/src/main/java/com/tempo/wpi/Setlist.java"],
  python: ["python/tempo/wpi/setlist.py"],
  // the builder grammar lives on tempo::Setlist; the emitted source also
  // includes tempo::wpi::Setlist, which runs a Setlist as a WPILib command.
  cpp: ["cpp/include/tempo/Setlist.h", "cpp/include/tempo/wpi/Setlist.h"],
};

const JAVA_STEP_WRAPPER = "java/src/main/java/com/tempo/wpi/Step.java";

function wrapperSource(language: Lang): string | null {
  const paths = WRAPPERS[language].map((relative) => resolve(repoRoot, relative));
  if (!paths.every(existsSync)) return null;
  return paths.map((path) => stripComments(readFileSync(path, "utf8"), language)).join("\n");
}

/**
 * Match declarations of `name`. Java requires a modifier and a return type
 * ahead of the name, Python a method declaration, and C++ a return type
 * used by a Setlist builder or WPILib factory. Calls do not match.
 * `named` is a static factory on the Setlist class.
 */
function declares(source: string, name: string, language: Lang): boolean {
  if (name === "named") {
    if (language === "java") return /\bpublic\s+static\s+Setlist\s+named\s*\(\s*String\s+\w+\s*\)/.test(source);
    if (language === "python") {
      return /^class\s+Setlist\b(?:(?!^class\s)[\s\S])*?^[ \t]+@staticmethod\s+def\s+named\s*\(\s*name\b/m.test(source);
    }
    return /\bstatic\s+(?:tempo::)?Setlist\s+named\s*\(\s*std::string\s+\w+\s*\)/.test(source);
  }
  if (language === "java") {
    return new RegExp(String.raw`\bpublic\b[^(){};\n]*\b${name}\s*\(`).test(source);
  }
  if (language === "python") {
    return new RegExp(String.raw`^[ \t]*def\s+${name}\s*\(\s*(?:self|cls)\b`, "m").test(source);
  }
  return new RegExp(
    String.raw`\b(?:Setlist\s*&{0,2}|void|bool|CommandPtr)\s+${name}\s*\(`,
  ).test(source);
}

const libraryPresent = (["java", "python", "cpp"] as const).every((l) => wrapperSource(l) != null)
  && existsSync(resolve(repoRoot, JAVA_STEP_WRAPPER));

describe("every emitted Setlist call exists in the wrapper it targets", () => {
  it.skipIf(!libraryPresent)("passes grouped Java commands as they are, which the group verbs take", () => {
    const source = setlistBlocks("java");
    expect(source.match(/\.(?:parallel|race|deadline)\(\s*intakeCommand,\s*/g)).toHaveLength(3);
    const wrapper = wrapperSource("java") as string;
    for (const verb of ["parallel", "race", "deadline"]) {
      expect(wrapper).toMatch(new RegExp(String.raw`\bpublic\s+Setlist\s+${verb}\(\s*Object\s+\w+\s*,\s*Object\s+\w+\s*,\s*Object\.\.\.\s*\w+\s*\)`));
    }
    const step = stripComments(readFileSync(resolve(repoRoot, JAVA_STEP_WRAPPER), "utf8"), "java");
    expect(step).toMatch(/\bpublic\s+interface\s+Step\b/);
    expect(step).not.toMatch(/\bof\s*\(/);
  });

  for (const language of ["java", "python", "cpp"] as const) {
    it.skipIf(!libraryPresent)(`${language} wrapper declares each emitted name`, () => {
      const source = wrapperSource(language);
      expect(source).not.toBeNull();
      const missing = [...emittedSetlistMethods(language)]
        .filter((name) => !declares(source as string, name, language));
      expect(missing, `${language} codegen emits names the wrapper does not declare`).toEqual([]);
    });
  }

  // a drive to a target in a group is written `Step.to(...)`, which each language's Step declares.
  it.skipIf(!libraryPresent)("every Step declares the to(target) a group member is written with", () => {
    const read = (relative: string, language: Lang) => stripComments(readFileSync(resolve(repoRoot, relative), "utf8"), language);
    expect(read(JAVA_STEP_WRAPPER, "java")).toMatch(/\bstatic\s+DriveStep\s+to\s*\(\s*double\s+\w+\s*,\s*double\s+\w+\s*,\s*Rotation2d\s+\w+\s*,\s*Bias\s+\w+\s*\)/);
    expect(read("python/tempo/wpi/step.py", "python")).toMatch(/^[ \t]+@staticmethod\s+def\s+to\s*\(\s*target\b[^)]*\by\b[^)]*\bheading\b[^)]*\bbias\b/m);
    expect(read("cpp/include/tempo/Setlist.h", "cpp")).toMatch(/\bstatic\s+DriveStep\s+to\s*\(\s*double\s+\w+\s*,\s*double\s+\w+\s*,\s*double\s+\w+\s*,\s*const\s+Bias\s*&\s*\w+\s*\)/);
  });

  // An absent method name must not match a declaration; otherwise the parity
  // check could accept missing methods.
  it.skipIf(!libraryPresent)("rejects a name no wrapper declares", () => {
    for (const language of ["java", "python", "cpp"] as const) {
      expect(declares(wrapperSource(language) as string, "notARealSetlistMethod", language)).toBe(false);
    }
  });

  // the factory check reads its declaration, including the static qualifier.
  it("tells the named factory apart from other uses of the name", () => {
    expect(declares("public static Setlist named(String name) {", "named", "java")).toBe(true);
    expect(declares("public Setlist named(String name) {", "named", "java")).toBe(false);
    expect(declares("class Setlist:\n    @staticmethod\n    def named(name: str):\n", "named", "python")).toBe(true);
    expect(declares("class Other:\n    @staticmethod\n    def named(name):\nclass Setlist:\n    pass\n", "named", "python")).toBe(false);
    expect(declares("    static Setlist named(std::string name);", "named", "cpp")).toBe(true);
    expect(declares("    Setlist named(std::string name);", "named", "cpp")).toBe(false);
  });
});

// a drive's own commands on the whole run and on a waypoint, each phase once, a
// check on a sensor with both sides and one on the match time, and a sequence.
// Its code chains run commands onto `.drive(path)` and onto
// `Step.drive(path)`, and passes Condition factories to `run` and `when`.
const PICKUP = { ...DEPOT_RUN, id: "pickup", name: "Pickup", waypoints: DEPOT_RUN.waypoints.map((waypoint, index) => ({ ...waypoint, id: `pickup-${index}` })) };
const runLookup: AutoCodegenLookup = {
  composer: (id) => (id === PICKUP.id ? PICKUP : undefined),
  setlist: lookup.setlist,
  namedCommands: commands,
  sensors: buildSensorLookup([{ id: "note", label: "Has note", codeRefs: { java: "hasNote", python: "has_note", cpp: "hasNote" } }]),
};
const everyRunVerb: AutoProject = {
  id: "run-verbs", name: "Run Verbs", createdAt: 0, updatedAt: 0, startPose: null,
  root: { kind: "group", id: "run-root", type: "sequence", children: [
    { kind: "composer", id: "whole", composerId: PICKUP.id, commands: [
      { id: "v1", phase: "before", commandId: "cmd-intake" },
      { id: "v2", phase: "during", commandId: "cmd-intake" },
      { id: "v3", phase: "at", at: { kind: "matchTime", seconds: 2 }, commandId: "cmd-intake" },
      { id: "v4", phase: "at", at: { kind: "sensor", sensorId: "note" }, commandId: "cmd-intake" },
      { id: "v5", phase: "endWhen", untilSensor: "note" },
      { id: "v6", phase: "giveUpAfter", seconds: 3 },
      { id: "v7", phase: "onFailure", commandId: "cmd-intake" },
      { id: "v8", leg: "pickup-1", phase: "at", at: { kind: "progress", fraction: 0.5 }, commandId: "cmd-intake" },
      { id: "v9", leg: "pickup-2", phase: "after", commandId: "cmd-intake" },
    ] },
    { kind: "check", id: "sensor-check", condition: { kind: "sensor", sensorId: "note" },
      yes: { kind: "composer", id: "yes", composerId: PICKUP.id, commands: [
        { id: "v10", leg: "pickup-1", phase: "before", commandId: "cmd-intake" },
        { id: "v11", leg: "pickup-1", phase: "during", commandId: "cmd-intake" },
        { id: "v12", leg: "pickup-1", phase: "at", at: { kind: "progress", fraction: 0.25 }, commandId: "cmd-intake" },
        { id: "v13", leg: "pickup-1", phase: "after", commandId: "cmd-intake" },
        { id: "v14", leg: "pickup-1", phase: "endWhen", until: "atSpeed" },
        { id: "v15", leg: "pickup-1", phase: "giveUpAfter", seconds: 1 },
        { id: "v16", leg: "pickup-1", phase: "onFailure", commandId: "cmd-intake" },
      ] },
      no: { kind: "command", id: "no", commandId: "cmd-intake" } },
    { kind: "check", id: "clock-check", condition: { kind: "matchTime", seconds: 12 },
      yes: { kind: "setlist", id: "late", setlistId: nestedAuto.id }, no: null },
    { kind: "group", id: "in-order", type: "sequence", children: [
      { kind: "command", id: "first", commandId: "cmd-intake" },
      { kind: "wait", id: "then", seconds: 0.5 },
    ] },
  ] },
};

function runVerbCode(language: Lang): string {
  const result = generateRoutineSource(everyRunVerb, language, runLookup);
  if (!result.ok) throw new Error(`codegen failed for ${language}: ${JSON.stringify(result.issues)}`);
  const blocks = result.value.source.split(/^(?:\/\/|#) (?=(?:Composer|Setlist): )/m);
  return blocks.filter((block) => block.startsWith("Setlist: ")).map((block) => stripComments(block, language)).join("\n");
}

/** the text of each `Step.drive(...)` chain, from `Step` through its last call. */
function stepChains(code: string): string[] {
  const chains: string[] = [];
  for (const match of code.matchAll(/\bStep(?:\.|::)drive\s*\(/g)) {
    let index = match.index! + match[0].length, depth = 1;
    const close = () => { while (depth > 0 && index < code.length) { if (code[index] === "(") depth++; else if (code[index] === ")") depth--; index++; } };
    close();
    while (/^\s*\.\w+\s*\(/.test(code.slice(index))) {
      index = code.indexOf("(", index) + 1;
      depth = 1;
      close();
    }
    chains.push(code.slice(match.index!, index));
  }
  return chains;
}

/** the calls a run's code makes, sorted: those on a Setlist, those on a Step.drive chain, and the Condition factories. */
function runVerbCalls(language: Lang) {
  const code = runVerbCode(language);
  const names = (text: string) => new Set([...text.matchAll(/\.([A-Za-z_]\w*)\s*\(/g)].map((match) => match[1]));
  // a Condition or Seconds factory and a C++ owner's .get() are not chained onto a Setlist or a step.
  const plain = (text: string) => text.replace(/\b(?:Condition|Seconds)(?:\.|::)\w+\s*\(/g, "(").replace(/\.get\(\)/g, "");
  const chains = stepChains(code);
  const conditions = new Set([...code.matchAll(/\bCondition(?:\.|::)(\w+)\s*\(/g)].map((match) => match[1]));
  const outside = plain(chains.reduce((text, chain) => text.replace(chain, "Step"), code));
  const step = new Set(chains.flatMap((chain) => [...names(plain(chain.replace(/^Step(?:\.|::)drive/, "")))]));
  const setlist = names(outside);
  if (/\btempo::Setlist::named\s*\(/.test(outside)) setlist.add("named");
  return { setlist: [...setlist].sort(), step: [...step].sort(), conditions: [...conditions].sort() };
}

const EXPECTED_RUN: Record<Lang, ReturnType<typeof runVerbCalls>> = {
  java: {
    setlist: ["at", "drive", "endWhen", "giveUpAfter", "named", "otherwise", "run", "runAfter", "runBefore", "runOnFailure", "sequence", "then", "wait", "when"],
    step: ["at", "endWhen", "giveUpAfter", "run", "runAfter", "runBefore", "runOnFailure"],
    conditions: ["matchTime", "when"],
  },
  python: {
    setlist: ["at", "drive", "end_when", "give_up_after", "named", "otherwise", "run", "run_after", "run_before", "run_on_failure", "sequence", "then", "wait", "when"],
    step: ["at", "end_when", "give_up_after", "run", "run_after", "run_before", "run_on_failure"],
    conditions: ["match_time", "when"],
  },
  cpp: {
    setlist: ["at", "drive", "end_when", "give_up_after", "named", "otherwise", "run", "run_after", "run_before", "run_on_failure", "sequence", "then", "wait", "when"],
    step: ["at", "end_when", "give_up_after", "run", "run_after", "run_before", "run_on_failure"],
    conditions: ["match_time", "when"],
  },
};

/** where Step, DriveStep and Condition are declared, per language. */
const RUN_SOURCES: Record<Lang, { step: string; driveStep: string; condition: string }> = {
  java: {
    step: "java/src/main/java/com/tempo/wpi/Step.java", driveStep: "java/src/main/java/com/tempo/wpi/DriveStep.java",
    condition: "java/src/main/java/com/tempo/Condition.java",
  },
  python: { step: "python/tempo/wpi/step.py", driveStep: "python/tempo/wpi/step.py", condition: "python/tempo/condition.py" },
  cpp: { step: "cpp/include/tempo/Setlist.h", driveStep: "cpp/include/tempo/Setlist.h", condition: "cpp/include/tempo/Condition.h" },
};

function runSource(language: Lang, which: "step" | "driveStep" | "condition"): string | null {
  const path = resolve(repoRoot, RUN_SOURCES[language][which]);
  return existsSync(path) ? stripComments(readFileSync(path, "utf8"), language) : null;
}

/** a static `Step.drive`, a `DriveStep` verb, or a static Condition factory, declared in `language`. */
function declaresRunName(source: string, name: string, language: Lang, kind: "step" | "driveStep" | "condition"): boolean {
  const type = kind === "condition" ? "Condition" : "DriveStep";
  if (language === "python") {
    return kind === "driveStep"
      ? new RegExp(String.raw`^class\s+DriveStep\b(?:(?!^class\s)[\s\S])*?^[ \t]+def\s+${name}\s*\(\s*self\b`, "m").test(source)
      : new RegExp(String.raw`@staticmethod\s+def\s+${name}\s*\(`).test(source);
  }
  if (kind === "driveStep") {
    return new RegExp(language === "java" ? String.raw`\bpublic\s+DriveStep\s+${name}\s*\(` : String.raw`\bDriveStep\s*&\s*${name}\s*\(`).test(source);
  }
  return new RegExp(String.raw`\b${language === "java" && kind === "condition" ? String.raw`public\s+` : ""}static\s+${type}\s+${name}\s*\(`).test(source);
}

const runSourcesPresent = (["java", "python", "cpp"] as const).every((language) =>
  (["step", "driveStep", "condition"] as const).every((which) => runSource(language, which) != null));

describe("a run's commands, checks and sequences in code", () => {
  for (const language of ["java", "python", "cpp"] as const) {
    it(`make exactly the pinned calls in ${language}`, () => {
      expect(runVerbCalls(language)).toEqual(EXPECTED_RUN[language]);
    });

    it.skipIf(!libraryPresent)(`are each declared on the ${language} Setlist`, () => {
      const source = wrapperSource(language) as string;
      const missing = runVerbCalls(language).setlist.filter((name) => !declares(source, name, language));
      expect(missing, `${language} codegen chains names onto a Setlist that the wrapper does not declare`).toEqual([]);
    });

    it.skipIf(!runSourcesPresent)(`chain onto a ${language} Step.drive and pass Conditions its library declares`, () => {
      const step = runSource(language, "step") as string;
      expect(declaresRunName(step, "drive", language, "step")).toBe(true);
      const driveStep = runSource(language, "driveStep") as string;
      expect(runVerbCalls(language).step.filter((name) => !declaresRunName(driveStep, name, language, "driveStep"))).toEqual([]);
      const condition = runSource(language, "condition") as string;
      expect(runVerbCalls(language).conditions.filter((name) => !declaresRunName(condition, name, language, "condition"))).toEqual([]);
      expect(declaresRunName(driveStep, "notARealVerb", language, "driveStep")).toBe(false);
      expect(declaresRunName(condition, "notARealCondition", language, "condition")).toBe(false);
    });
  }
});
