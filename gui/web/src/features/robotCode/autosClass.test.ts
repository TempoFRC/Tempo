// a generated autos class declares every robot-code name its body uses: each
// Library command and sensor as a constructor or factory parameter, and each
// name typed into an auto or a path that Library does not list.
import { beforeEach, describe, expect, it } from "vitest";
import { useProjectStore, type AutoProject, type PathProject } from "../../workspace/projectStore";
import { useBindingsStore } from "../bindings/bindingsStore";
import type { WorkspaceBindings } from "../bindings/bindingsModel";
import { useSettingsStore } from "../settings/settingsStore";
import { autosFileCode } from "../sync/syncPayload";
import { sourceMask } from "../../code/existing";
import { CODE_RESERVED_NAMES, SOURCE_KEYWORDS, SOURCE_NAMES } from "../../code/codeName";
import { AUTOS, DEPOT_RUN, PATHS, ROBOT } from "../../code/testFixtures";
import type { Lang } from "../../planner/types";
import { autosClassSource } from "./autosClass";
import type { RobotCodeSettings } from "./destinations";
import { placement } from "./where";

const LANGS = ["java", "python", "cpp"] as const;

const BINDINGS: WorkspaceBindings = { version: 1,
  commands: [
    { id: "intake", label: "Intake", codeRefs: { java: "intake", python: "intake", cpp: "MakeIntake" }, effect: { kind: "none" }, driveOwnership: "none" },
    // the label waypoint commands store differs from every code name.
    { id: "deploy", label: "deploy", codeRefs: { java: "deployCommand", python: "deploy_command", cpp: "makeDeployCommand" }, effect: { kind: "none" }, driveOwnership: "none" },
    { id: "spin", label: "Spin up", codeRefs: { java: "spinUp", python: "spin_up", cpp: "MakeSpinUp" }, effect: { kind: "none" }, driveOwnership: "none" },
  ] as WorkspaceBindings["commands"],
  sensors: [{ id: "note", label: "Has note", codeRefs: { java: "hasNote", python: "has_note", cpp: "HasNote" } }],
};

/** The autos in a whole file that declares the class TeamAutos. */
const destinations: RobotCodeSettings = {
  java: { homes: { autos: { path: "team/robot/autos/TeamAutos.java", kind: "file", scope: "team.robot.autos" } } },
  python: { homes: { autos: { path: "team/robot/autos/team_autos.py", kind: "file" } } },
  cpp: { homes: { autos: { path: "autos/TeamAutos.h", kind: "file", scope: "team.robot.autos" } } },
};

/** Depot Run with `waypoint` merged into its first leg. */
const path = (waypoint: Partial<PathProject["waypoints"][number]>): PathProject => ({
  ...structuredClone(DEPOT_RUN),
  waypoints: DEPOT_RUN.waypoints.map((entry, index) => index === 1 ? { ...entry, ...waypoint } : { ...entry }),
});

/** an auto that drives Depot Run with `commands` on the run. */
const auto = (commands: NonNullable<Extract<AutoProject["root"]["children"][number], { kind: "composer" }>["commands"]>): AutoProject => ({
  id: "typed-auto", name: "Typed Auto", createdAt: 0, updatedAt: 0,
  root: { kind: "group", id: "root", type: "sequence", children: [{ kind: "composer", id: "drive", composerId: DEPOT_RUN.id, commands }] },
});

function classSource(lang: Lang): string {
  const payload = autosFileCode(lang);
  return autosClassSource(payload.imports, payload.body, lang, "2026", placement("autos", lang, destinations[lang])!, payload.typedNames);
}

/** the constructor or factory parameters, as `type name` in Java and C++ and `name` in Python. */
function parameters(source: string, lang: Lang): string[] {
  const signature = lang === "java" ? /public TeamAutos\((.*)\) \{/ : lang === "python" ? /def __init__\(self(?:, )?(.*)\):/ : /static auto create\((.*)\) \{/;
  return (signature.exec(source)?.[1] ?? "").split(/,(?![^<]*>)/).map((part) => part.trim()).filter(Boolean);
}

/**
 * every bare name the class body passes to a call that takes a command or a condition, less
 * the parameters and the body's own variables. An undeclared one fails a Java or C++ build
 * and raises NameError when a Python robot starts.
 */
function undeclared(source: string, lang: Lang): string[] {
  const code = sourceMask(source, lang).code;
  const declared = new Set([
    ...parameters(source, lang).map((parameter) => parameter.slice(parameter.lastIndexOf(" ") + 1)),
    ...[...code.matchAll(lang === "java" ? /\b(?:Composer|Setlist)\s+(\w+)\s*=/g : lang === "python" ? /^\s*(\w+)\s*=/gm : /\bauto\s+(\w+)\s*=/g)].map((match) => match[1]),
  ]);
  const calls = /\.(?:run|runBefore|run_before|runAfter|run_after|runOnFailure|run_on_failure|arriveWith|arrive_with|endWhen|end_when|then|when|drive)\(([^()]*(?:\([^()]*\)[^()]*)*)\)/g;
  const names = [...code.matchAll(calls)].flatMap((match) => [...match[1].matchAll(/(?<![\w.:])([A-Za-z_]\w*)(?![\w.:]|\s*\()|(?<![\w.:])([A-Za-z_]\w*)(?=\(\)|\.get)/g)]
    .map((name) => name[1] ?? name[2]));
  return [...new Set(names)].filter((name) => !declared.has(name) && !SOURCE_KEYWORDS[lang].has(name) && !CODE_RESERVED_NAMES.includes(name)
    && !["std", "move", "tempo", "True", "False", "true", "false"].includes(name));
}

/**
 * every name a class uses that it neither defines nor takes as a parameter: what its
 * imports, namespaces and class bring in. A name before `::` is a namespace or a class,
 * which no C++ variable hides.
 */
function borrowed(source: string, lang: Lang): string[] {
  const code = sourceMask(source, lang).code.split("\n")
    .filter((line) => !/^\s*(?:import|from|package|#include|#pragma)\b/.test(line) && !/^\s*public (?:final )?\w+(?:\(|\s+\w+;)/.test(line))
    .join("\n");
  const own = new Set([
    ...parameters(source, lang).map((parameter) => parameter.slice(parameter.lastIndexOf(" ") + 1)),
    ...[...code.matchAll(/([A-Za-z_]\w*)\s*=(?!=)/g)].map((match) => match[1]),
    "TeamAutos", "__init__", "create", "team", "robot", "autos",
  ]);
  const names = [...code.matchAll(/(?<![\w$.]|::)([A-Za-z_$][\w$]*)(?![\w$])(?!\s*::)/g)].map((match) => match[1]);
  return [...new Set(names)].filter((name) => !own.has(name) && !SOURCE_KEYWORDS[lang].has(name)).sort();
}

beforeEach(() => {
  useSettingsStore.setState(useSettingsStore.getInitialState(), true);
  useSettingsStore.getState().update({ robotCode: destinations });
  useBindingsStore.setState({ bindings: structuredClone(BINDINGS) });
});

describe("a generated autos class", () => {
  it.each(LANGS)("declares a typed End when in %s", (lang) => {
    useProjectStore.setState({ paths: { [DEPOT_RUN.id]: path({}) }, autos: { "typed-auto": auto([
      { id: "end", phase: "endWhen", until: "atGoal" },
    ]) } });
    const source = classSource(lang);
    expect(source).toContain(lang === "java" ? ".endWhen(atGoal)" : ".end_when(atGoal)");
    expect(parameters(source, lang)).toContain(lang === "java" ? "java.util.function.BooleanSupplier atGoal"
      : lang === "python" ? "atGoal" : "std::function<bool()> atGoal");
    expect(undeclared(source, lang)).toEqual([]);
  });

  it.each(LANGS)("declares a typed End when that names a method in %s", (lang) => {
    useProjectStore.setState({ paths: { [DEPOT_RUN.id]: path({ until: "atSpeed()" }) }, autos: { "typed-auto": auto([
      { id: "end", phase: "endWhen", until: "atGoal()" },
    ]) } });
    const source = classSource(lang);
    // Java calls the supplier it was handed; Python and C++ pass the function itself.
    expect(source).toContain(lang === "java" ? ".endWhen(() -> atGoal.getAsBoolean())" : ".end_when(atGoal)");
    expect(source).toContain(lang === "java" ? ".endWhen(() -> atSpeed.getAsBoolean())" : ".end_when(atSpeed)");
    expect(parameters(source, lang).map((parameter) => parameter.slice(parameter.lastIndexOf(" ") + 1))).toEqual(expect.arrayContaining(["atGoal", "atSpeed"]));
    expect(undeclared(source, lang)).toEqual([]);
  });

  it.each(LANGS)("declares the code name of a waypoint command whose label differs from it in %s", (lang) => {
    useProjectStore.setState({ paths: { [DEPOT_RUN.id]: path({
      events: [{ id: "e1", name: "deploy", phase: "during" }, { id: "e2", name: "Spin up", phase: "after" }],
      failCase: { timeoutSec: 2, command: "deploy" },
    }) }, autos: { "typed-auto": auto([]) } });
    const source = classSource(lang);
    const written = { java: ["deployCommand", "spinUp"], python: ["deploy_command", "spin_up"], cpp: ["deploy", "spinUp"] }[lang];
    expect(source).toContain(`.run(0, 1, ${written[0]})`);
    expect(source).toContain(`.${lang === "java" ? "runAfter" : "run_after"}(${written[1]})`);
    expect(source).toContain(`.${lang === "java" ? "runOnFailure" : "run_on_failure"}(${written[0]})`);
    expect(source).not.toMatch(/\.run\(0, 1, Spin up\)/);
    expect(parameters(source, lang).map((parameter) => parameter.slice(parameter.lastIndexOf(" ") + 1))).toEqual(expect.arrayContaining(written));
    expect(undeclared(source, lang)).toEqual([]);
  });

  it.each(LANGS)("declares a waypoint command Library does not list in %s", (lang) => {
    useProjectStore.setState({ paths: { [DEPOT_RUN.id]: path({ events: [{ id: "e1", name: "stow", phase: "before" }] }) },
      autos: { "typed-auto": auto([{ id: "run", phase: "during", commandId: "intake" }]) } });
    const source = classSource(lang);
    expect(source).toContain(`.${lang === "java" ? "runBefore" : "run_before"}(stow)`);
    expect(parameters(source, lang)).toContain(lang === "java" ? "edu.wpi.first.wpilibj2.command.Command stow"
      : lang === "python" ? "stow" : "::tempo::CommandHandle stow");
    expect(undeclared(source, lang)).toEqual([]);
  });

  it.each(LANGS)("takes no parameter for a Library entry named like a Tempo method no auto runs, in %s", (lang) => {
    const named = (id: string, name: string) => ({ id, label: name, codeRefs: { java: name, python: name, cpp: name },
      effect: { kind: "none" as const }, driveOwnership: "none" as const });
    useBindingsStore.setState({ bindings: { version: 1, sensors: [{ id: "when", label: "When", codeRefs: { java: "when", python: "when", cpp: "when" } }],
      commands: [named("to", "to"), named("run", "run"), named("drive", "drive"), named("then", "then"), named("at", "at"), named("wait", "wait")] } });
    const route: AutoProject = { id: "r", name: "Route", createdAt: 0, updatedAt: 0, root: { kind: "group", id: "root", type: "sequence", children: [
      { kind: "composer", id: "d", composerId: DEPOT_RUN.id, commands: [{ id: "c", leg: "w2", phase: "during", commandId: "run" }] },
      { kind: "to", id: "t", x: 3, y: 3 }, { kind: "wait", id: "w", seconds: 1 },
      { kind: "check", id: "k", condition: { kind: "matchTime", seconds: 3 }, yes: { kind: "command", id: "y", commandId: "then" }, no: null },
    ] } };
    useProjectStore.setState({ paths: { [DEPOT_RUN.id]: { ...path({}), waypoints: DEPOT_RUN.waypoints.map((entry, index) => ({ ...entry, id: `w${index}` })) } },
      autos: { r: route } });
    const source = classSource(lang);
    // `run` drives a waypoint command, which C++ passes by its handle, and `then` runs as a step;
    // `to`, `drive`, `at`, `wait` and `when` only name Tempo's methods.
    expect(parameters(source, lang).map((parameter) => parameter.slice(parameter.lastIndexOf(" ") + 1)).sort())
      .toEqual([lang === "cpp" ? "run2" : "run", "then"]);
    expect(undeclared(source, lang)).toEqual([]);
  });

  it("gives a Java method its own parameter where a field of its name is in the body too", () => {
    const entry = (id: string, java: string) => ({ id, label: id, codeRefs: { java, python: id, cpp: id }, effect: { kind: "none" as const }, driveOwnership: "none" as const });
    useBindingsStore.setState({ bindings: { version: 1, commands: [entry("intake", "intake"), entry("intakeLater", "intake()"), entry("ready", "ready")],
      sensors: [{ id: "readySensor", label: "Ready", codeRefs: { java: "ready()", python: "is_ready", cpp: "isReady" } }] } });
    const steps: AutoProject = { id: "s", name: "Steps", createdAt: 0, updatedAt: 0, root: { kind: "group", id: "root", type: "sequence", children: [
      { kind: "command", id: "a", commandId: "intake" }, { kind: "command", id: "b", commandId: "intakeLater" },
      { kind: "check", id: "k", condition: { kind: "sensor", sensorId: "readySensor" }, yes: { kind: "command", id: "y", commandId: "ready" }, no: null },
    ] } };
    useProjectStore.setState({ paths: {}, autos: { s: steps } });
    const source = classSource("java");
    expect(parameters(source, "java")).toEqual(["edu.wpi.first.wpilibj2.command.Command intake",
      "java.util.function.Supplier<edu.wpi.first.wpilibj2.command.Command> intakeSupplier",
      "edu.wpi.first.wpilibj2.command.Command ready", "java.util.function.BooleanSupplier readySupplier"]);
    expect(source).toContain(".then(intake)");
    expect(source).toContain(".then(intakeSupplier.get())");
    expect(source).toContain(".when(() -> readySupplier.getAsBoolean(), ready)");
    expect(undeclared(source, "java")).toEqual([]);
  });

  it.each(["2026", "2027"] as const)("takes from elsewhere only names a path or an auto can't have, in WPILib %s", (year) => {
    useSettingsStore.setState({ angularUnit: "deg", wpilibYear: year });
    useBindingsStore.setState({ bindings: { version: 1, commands: structuredClone(ROBOT.commands ?? []) as WorkspaceBindings["commands"], sensors: [
      { id: "note", label: "Has note", codeRefs: { java: "hasNote()", python: "has_note", cpp: "hasNote" } },
      { id: "beam", label: "Beam", codeRefs: { java: "beamBroken", python: "beam_broken", cpp: "beamBroken" } }] } });
    const depot: PathProject = { ...structuredClone(DEPOT_RUN), id: "depot", name: "Depot",
      waypoints: DEPOT_RUN.waypoints.map((waypoint, index) => ({ ...waypoint, id: `d${index}`,
        ...(index === 1 ? { bias: { dirRad: 0.5, reachM: 0.4 }, events: [{ id: "e", name: "deploy", phase: "at" as const, condition: { kind: "when" as const, name: "armReady()" } }] } : {}) })) };
    const every: AutoProject = { id: "every", name: "Every Command", createdAt: 0, updatedAt: 0, root: { kind: "group", id: "root", type: "sequence", children: [
      { kind: "composer", id: "a", composerId: "depot", commands: [
        { id: "r1", phase: "before", commandId: "cmd-aim" }, { id: "r2", phase: "during", commandId: "cmd-intake", from: 0.2, to: 0.8 },
        { id: "r3", phase: "at", at: { kind: "matchTime", seconds: 5 }, commandId: "cmd-shoot" },
        { id: "r4", phase: "at", at: { kind: "sensor", sensorId: "beam" }, commandId: "cmd-aim" },
        { id: "r5", phase: "endWhen", untilSensor: "note" }, { id: "r6", phase: "giveUpAfter", seconds: 4 },
        { id: "r7", phase: "onFailure", commandId: "cmd-deploy" }, { id: "r8", leg: "d2", phase: "endWhen", until: "hopperFull()" }] },
      { kind: "to", id: "t", x: 5, y: 4, headingRad: 1, bias: { dirRad: 0.3, reachM: 0.5 } },
      { kind: "wait", id: "w", seconds: 0.5 },
      { kind: "check", id: "k", condition: { kind: "sensor", sensorId: "note" },
        yes: { kind: "composer", id: "y", composerId: "depot", commands: [{ id: "r9", phase: "during", commandId: "cmd-shoot" }] },
        no: { kind: "command", id: "n", commandId: "cmd-aim" } },
      { kind: "check", id: "m", condition: { kind: "matchTime", seconds: 12 }, yes: { kind: "setlist", id: "s", setlistId: "back-out-auto" }, no: null },
    ] } };
    useProjectStore.setState({ paths: { ...PATHS, depot }, autos: { ...AUTOS, every } });
    for (const lang of LANGS) {
      const source = classSource(lang);
      expect(source).toContain(lang === "java" ? "Degrees.of(" : lang === "python" ? "math.radians(" : "tempo::angles::deg(");
      expect(borrowed(source, lang).filter((name) => !SOURCE_NAMES[lang].includes(name)), lang).toEqual([]);
    }
  });

  it.each(LANGS)("names a path and an auto apart from what a %s class takes from elsewhere", (lang) => {
    useSettingsStore.setState({ angularUnit: "deg" });
    const named = (name: string): PathProject => ({ ...path({}), id: name, name });
    const runs = (id: string, name: string): AutoProject => ({ id, name, createdAt: 0, updatedAt: 0,
      root: { kind: "group", id: `${id}-root`, type: "sequence", children: [{ kind: "composer", id: `${id}-drive`, composerId: "Math" }] } });
    useProjectStore.setState({ paths: { Math: named("Math"), Self: named("Self") }, autos: { a: runs("a", "Self"), b: runs("b", "Math") } });
    const source = classSource(lang);
    const symbols = [...sourceMask(source, lang).code.matchAll(lang === "java" ? /\b(?:Composer|Setlist)\s+(\w+)\s*=/g
      : lang === "python" ? /^\s*(\w+)\s*=\s*\(/gm : /\bauto\s+(\w+)\s*=/g)].map((match) => match[1]);
    expect(symbols).toHaveLength(4);
    // Python's `self` holds the class being built, and degrees convert through `math`.
    expect(symbols.filter((symbol) => ["math", "self", "Math", "Self"].includes(symbol))).toEqual([]);
    expect(undeclared(source, lang)).toEqual([]);
  });

  it("types a Java class's commands from the framework set for WPILib 2027, and writes Python and C++ alike for both", () => {
    useProjectStore.setState({ paths: { [DEPOT_RUN.id]: path({ events: [{ id: "e1", name: "stow", phase: "before" }] }) },
      autos: { "typed-auto": auto([{ id: "run", phase: "during", commandId: "intake" }]) } });
    const source = (lang: Lang, year: "2026" | "2027") => {
      useSettingsStore.setState({ wpilibYear: year });
      const payload = autosFileCode(lang);
      return autosClassSource(payload.imports, payload.body, lang, year, placement("autos", lang, destinations[lang])!, payload.typedNames);
    };
    const v2 = Object.fromEntries((["2026", "2027"] as const).flatMap((year) => LANGS.map((lang) => [`${lang}${year}`, source(lang, year)])));
    useSettingsStore.setState({ commandsVersion: "v3" });
    const v3 = source("java", "2027");
    expect(v3).toContain("import org.wpilib.command3.Command;");
    expect(parameters(v3, "java")).toEqual(["org.wpilib.command3.Command intake", "org.wpilib.command3.Command stow"]);
    expect(v3).not.toContain("command2");
    expect(v2.java2027).toContain("import org.wpilib.command2.Command;");
    expect(parameters(v2.java2027, "java")).toEqual(["org.wpilib.command2.Command intake", "org.wpilib.command2.Command stow"]);
    // 2026 has Commands v2 alone, and the Python and C++ bindings take Commands v2 alone.
    expect(source("java", "2026")).toBe(v2.java2026);
    for (const lang of ["python", "cpp"] as const) for (const year of ["2026", "2027"] as const) expect(source(lang, year)).toBe(v2[`${lang}${year}`]);
  });

  it("finds each name a class leaves undeclared", () => {
    useProjectStore.setState({ paths: { [DEPOT_RUN.id]: path({ events: [{ id: "e1", name: "stow", phase: "before" }], until: "atSpeed()" }) },
      autos: { "typed-auto": auto([{ id: "end", phase: "endWhen", until: "atGoal" }]) } });
    for (const lang of LANGS) {
      const payload = autosFileCode(lang);
      const source = autosClassSource(payload.imports, payload.body, lang, "2026", placement("autos", lang, destinations[lang])!);
      expect(undeclared(source, lang).sort()).toEqual(["atGoal", "atSpeed", "stow"]);
    }
  });
});
