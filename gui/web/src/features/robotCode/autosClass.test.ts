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
import { CODE_RESERVED_NAMES, SOURCE_KEYWORDS } from "../../code/codeName";
import { DEPOT_RUN } from "../../code/testFixtures";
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
