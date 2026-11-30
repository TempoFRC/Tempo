// every block of generated code, pasted where a team puts it (PASTE), into a
// skeleton robot project per language, with the generated setup file beside it and the configure call
// as it is copied, in the drivetrain constructor, then built: javac for Java, g++ or clang++ for C++, and Python run
// through its imports and constructors. Projects are fuzzed: paths, and autos
// of drives, waits, commands, every group kind, sensor and match-time checks,
// nested autos and commands run during a drive. Three projects per seed: the
// Robot Code page, every path's own Code tab, and one auto's own Code tab.
// The Tempo and WPILib names are stand-ins (robotProjectStandins.ts); a
// language whose toolchain is missing is skipped.
import { beforeEach, describe, expect, it } from "vitest";
import { useProjectStore } from "../../workspace/projectStore";
import { useBindingsStore } from "../bindings/bindingsStore";
import { useSettingsStore } from "../settings/settingsStore";
import { usePoseStore, sortedPoses } from "../poses/poseStore";
import { DEFAULT_ROBOT, type RobotConfig } from "../robot/robotStore";
import { poseConstants } from "../poses/PoseCodeMode";
import { autosFileCode } from "../sync/syncPayload";
import { findSourceDestinations, initializeAtDestination } from "../sync/sourceDestinations";
import { emitDocumentCode, type CodeLang } from "../../code";
import { buildNamedCommandLookup } from "../bindings/commandLookup";
import { buildSensorLookup } from "../bindings/sensorLookup";
import { buildCommandCallMap, buildEffectMap } from "../bindings/extensionResolve";
import { teamDeclarations } from "../../test/teamDeclarations";
import { placement, sourceLocation } from "./where";
import { fuzzProject, FUZZ_BINDINGS } from "../../test/robotProjectFuzz";
import { CPP_COMPILER, JAVAC, PYTHON, runAll } from "../../test/stubToolchains";
import { cppStandins, javaStandins, pythonStandin } from "../../test/robotProjectStandins";
import { robotProjectFiles, setupFileSource } from "./projectFiles";
import { configureSnippet } from "./configureCall";
import type { RobotCodeSettings } from "./destinations";
import { defaultPathLimits } from "../robot/defaultLimits";
import { repoRoot } from "../../test/paths";
import { ownFileDestinations } from "../../test/destinations";

const SEEDS = [1, 2, 3, 4, 5, 6];
const robot: RobotConfig = structuredClone(DEFAULT_ROBOT);
/** the drivetrain subsystem file of each skeleton, which the team owns. */
const DRIVETRAIN: Record<CodeLang, string> = { java: "Drivetrain.java", python: "drivetrain.py", cpp: "Drivetrain.cpp" };
/** where each skeleton keeps whole generated files: the WPILib template's package for Java, the source root otherwise. */
const skeletonDestinations = (lang: CodeLang) => ownFileDestinations()[lang];
const skeletonSetup = (lang: CodeLang) => placement("setup", lang, skeletonDestinations(lang))!;
/** the waypoints file of each skeleton, which declares the class or namespace FieldPoses. */
const POSE_FILE: Record<CodeLang, string> = { java: "FieldPoses.java", python: "FieldPoses.py", cpp: "FieldPoses.h" };
const POSE_CLASS = { className: "FieldPoses" };

/** what goes at each spot of each file. */
type Spots = { top: string[]; module: string[]; class: string[]; constructor: string[] };
type Project = Record<string, Spots>;
const SPOTS = ["top", "module", "class", "constructor"] as const;
const empty = (): Spots => ({ top: [], module: [], class: [], constructor: [] });
/** what is pasted by hand: the autos with their imports, and the team's own declarations (stubs) with theirs. */
type PasteKind = "autosImports" | "autos" | "stubsImports" | "stubs";
/**
 * the file and spot of each skeleton a team pastes each kind into. Autos go
 * among RobotContainer's members in Java and into its constructor in Python
 * and C++; the team's declarations are members of the class, in its header
 * for C++, and module-level names in Python.
 */
const PASTE: Record<CodeLang, Record<PasteKind, { file: string; spot: typeof SPOTS[number] }>> = {
  java: { autosImports: { file: "RobotContainer.java", spot: "top" }, autos: { file: "RobotContainer.java", spot: "class" },
    stubsImports: { file: "RobotContainer.java", spot: "top" }, stubs: { file: "RobotContainer.java", spot: "class" } },
  python: { autosImports: { file: "robotcontainer.py", spot: "top" }, autos: { file: "robotcontainer.py", spot: "constructor" },
    stubsImports: { file: "robotcontainer.py", spot: "top" }, stubs: { file: "robotcontainer.py", spot: "module" } },
  cpp: { autosImports: { file: "RobotContainer.cpp", spot: "top" }, autos: { file: "RobotContainer.cpp", spot: "constructor" },
    stubsImports: { file: "RobotContainer.h", spot: "top" }, stubs: { file: "RobotContainer.h", spot: "class" } },
};
/** whole files desktop sync wrote, which a project uses in place of its skeleton. */
const synced = new WeakMap<Project, Record<string, string>>();
/** each project's generated setup file. */
const setupFiles = new WeakMap<Project, string>();

const autosSections = (payload: { imports: string; body: string }) =>
  [{ id: "autos-imports" as const, text: payload.imports }, { id: "autos" as const, text: payload.body }];

function paste(project: Project, kind: PasteKind, lang: CodeLang, text: string): void {
  if (!text.trim()) return;
  const { file, spot } = PASTE[lang][kind];
  (project[file] ??= empty())[spot].push(text);
}

/** an auto's complete file, split as it is pasted: imports or includes at the top, the rest below. */
function pasteFull(project: Project, lang: CodeLang, full: string): void {
  const lines = full.split("\n");
  const imports = lines.filter((line) => /^\s*(?:import|from|#include)\b/.test(line));
  paste(project, "autosImports", lang, imports.join("\n"));
  paste(project, "autos", lang, lines.filter((line) => !imports.includes(line)).join("\n"));
}

function lookups() {
  const { paths, autos } = useProjectStore.getState();
  const { commands, sensors } = FUZZ_BINDINGS;
  return {
    path: { effects: buildEffectMap(commands, []), calls: buildCommandCallMap(commands, sensors), sensors: buildSensorLookup(sensors) },
    auto: { auto: { composer: (id: string) => paths[id], setlist: (id: string) => autos[id],
      namedCommands: buildNamedCommandLookup(commands), sensors: buildSensorLookup(sensors) }, year: "2026" as const },
  };
}

/** the autos file desktop sync writes its block into, the one autos are pasted into,
 *  with the declarations pasted by hand before the sync or after it. */
function syncedAutosFile(lang: CodeLang, declarationsFirst: boolean): string {
  const stubs = teamDeclarations(FUZZ_BINDINGS, lang);
  const byHand = lang !== "cpp";
  const withDeclarations = (source: string): string => {
    if (!byHand) return source;
    if (lang === "java") {
      return source.replace(/^package frc\.robot;\n/m, `$&${stubs.imports}\n`)
        .replace(/^public class RobotContainer \{\n/m, `$&${indent(stubs.declarations, "  ")}\n\n`);
    }
    const imported = `${stubs.imports}\n${source}`;
    // Python declarations are module-level names, below the imports.
    const lines = imported.split("\n");
    const last = lines.reduce((found, line, index) => /^(?:import|from)\s/.test(line) ? index : found, -1);
    lines.splice(last + 1, 0, "", stubs.declarations, "");
    return lines.join("\n");
  };
  const skeleton = lang === "java" ? "package frc.robot;\n\npublic class RobotContainer {\n  public RobotContainer() {\n  }\n}\n"
    : lang === "python" ? "class RobotContainer:\n    def __init__(self):\n        pass\n"
      : "#include \"RobotContainer.h\"\n\nRobotContainer::RobotContainer() {\n}\n";
  const before = declarationsFirst ? withDeclarations(skeleton) : skeleton;
  const { spot, file } = PASTE[lang].autos;
  const destination = findSourceDestinations(before, lang, "autos").find((entry) => entry.kind === spot);
  if (!destination) throw new Error(`no ${spot} destination in ${file}`);
  const { contents } = initializeAtDestination(before, lang, autosSections(autosFileCode(lang)), destination);
  return declarationsFirst ? contents : withDeclarations(contents);
}

/** the Robot Code page, every path's Code tab, the last auto's Code tab, and the autos written by
 *  desktop sync before and after the declarations are pasted, each with the setup file and the
 *  configure call copied into the drivetrain constructor. */
function projects(lang: CodeLang): Record<string, Project> {
  const base = (): Project => {
    const project: Project = {};
    const setup = setupFileSource(robot, lang, "2026", skeletonSetup(lang));
    expect(setup.ready).toBe(true);
    setupFiles.set(project, setup.text);
    const call = configureSnippet(lang, "2026", skeletonDestinations(lang));
    const drivetrain = project[DRIVETRAIN[lang]] ??= empty();
    drivetrain.top.push(call.imports);
    drivetrain.constructor.push(call.call);
    const stubs = teamDeclarations(FUZZ_BINDINGS, lang);
    paste(project, "stubsImports", lang, stubs.imports);
    paste(project, "stubs", lang, stubs.declarations);
    return project;
  };
  const page = base();
  const autos = autosFileCode(lang);
  paste(page, "autosImports", lang, autos.imports);
  paste(page, "autos", lang, autos.body);
  const { path, auto } = lookups();
  // a path is pasted with the autos imports it needs.
  const pathTabs = base();
  paste(pathTabs, "autosImports", lang, autos.imports);
  for (const document of Object.values(useProjectStore.getState().paths)) {
    const emitted = emitDocumentCode("path", document, lang, path);
    if (!emitted.ok) throw new Error(JSON.stringify(emitted.issues));
    pasteFull(pathTabs, lang, emitted.full);
  }
  const autoTab = base();
  const last = Object.values(useProjectStore.getState().autos).at(-1)!;
  const emitted = emitDocumentCode("auto", last, lang, auto);
  if (!emitted.ok) throw new Error(JSON.stringify(emitted.issues));
  pasteFull(autoTab, lang, emitted.full);
  const sync = (declarationsFirst: boolean): Project => {
    const project = base();
    // Java and Python declarations share the autos file, which sync writes whole here.
    if (lang !== "cpp") delete project[PASTE[lang].stubs.file];
    synced.set(project, { [PASTE[lang].autos.file]: syncedAutosFile(lang, declarationsFirst) });
    return project;
  };
  return { page, pathTabs, autoTab, syncThenPaste: sync(false), pasteThenSync: sync(true) };
}

const poses = (lang: CodeLang) => poseConstants(sortedPoses(usePoseStore.getState().poses), lang, "2026", POSE_CLASS);
const indent = (text: string, by: string) => text.split("\n").map((line) => line ? by + line : line).join("\n");
/** the spots of `file` a skeleton fills; a block placed anywhere the skeleton has no such spot fails the build. */
function spots(project: Project, file: string, has: readonly (typeof SPOTS[number])[]) {
  const entry = project[file] ?? empty();
  for (const spot of SPOTS) {
    if (!has.includes(spot) && entry[spot].length) throw new Error(`${file} has no ${spot} for: ${entry[spot][0].slice(0, 80)}`);
  }
  (read.get(project) ?? read.set(project, new Set()).get(project)!).add(file);
  return entry;
}

const read = new WeakMap<Project, Set<string>>();

/** every file a block was pasted into is one the skeleton reads. */
function allRead(project: Project): void {
  for (const file of Object.keys(project)) if (!read.get(project)?.has(file)) throw new Error(`no skeleton file ${file}`);
}

/** the file sync wrote, or the skeleton `make` fills from the pasted blocks. */
function source(project: Project, file: string, make: () => string): string {
  const written = synced.get(project)?.[file];
  if (written === undefined) return make();
  spots(project, file, []);
  return written;
}

function javaFiles(project: Project): Record<string, string> {
  const file = (name: string, members: string) => source(project, `${name}.java`, () => {
    const { top, class: body, constructor } = spots(project, `${name}.java`, ["top", "class", "constructor"]);
    return `package frc.robot;\n\n${top.join("\n")}\n\npublic class ${name} {\n${indent(body.join("\n\n"), "  ")}\n${members}\n  public ${name}() {\n${indent(constructor.join("\n\n"), "    ")}\n  }\n}\n`;
  });
  // the waypoints file declares no package of its own here; the skeleton adds the package line at the top.
  const sources: Record<string, string> = {
    "frc/robot/RobotContainer.java": file("RobotContainer", ""),
    "frc/robot/Drivetrain.java": file("Drivetrain", "  public Object getPose() { return null; }\n  public void resetPose(Object pose) {}\n  public Object getRobotRelativeSpeeds() { return null; }\n  public void driveRobotRelative(Object speeds) {}\n"),
    [`frc/robot/${POSE_FILE.java}`]: `package frc.robot;\n${poses("java")}\n`,
    [skeletonSetup("java").path]: setupFiles.get(project)!,
  };
  return { ...javaStandins(Object.values(sources)), ...sources };
}

function cppFiles(project: Project): Record<string, string> {
  const header = spots(project, "RobotContainer.h", ["top", "class"]);
  const drivetrain = spots(project, "Drivetrain.cpp", ["top", "constructor"]);
  const sources: Record<string, string> = {
    [POSE_FILE.cpp]: poses("cpp"),
    "RobotContainer.h": `#pragma once\n${header.top.join("\n")}\n#include "FieldPoses.h"\n\nclass RobotContainer {\n public:\n  RobotContainer();\n${indent(header.class.join("\n\n"), "  ")}\n};\n`,
    "RobotContainer.cpp": source(project, "RobotContainer.cpp", () => {
      const { top, constructor } = spots(project, "RobotContainer.cpp", ["top", "constructor"]);
      return `${top.join("\n")}\n#include "RobotContainer.h"\n\nRobotContainer::RobotContainer() {\n${indent(constructor.join("\n\n"), "  ")}\n}\n`;
    }),
    [skeletonSetup("cpp").path]: setupFiles.get(project)!,
    "Drivetrain.h": `#pragma once\n#include "FieldPoses.h"\n\nclass Drivetrain {\n public:\n  Drivetrain();\n  frc::Pose2d GetPose() const { return {}; }\n  void ResetPose(const frc::Pose2d&) {}\n  frc::ChassisSpeeds GetRobotRelativeSpeeds() const { return {}; }\n  void DriveRobotRelative(const frc::ChassisSpeeds&) {}\n};\n`,
    "Drivetrain.cpp": `${drivetrain.top.join("\n")}\n#include "Drivetrain.h"\n\nDrivetrain::Drivetrain() {\n${indent(drivetrain.constructor.join("\n\n"), "  ")}\n}\n`,
    // both headers include FieldPoses.h, so one translation unit reads it twice.
    "Robot.cpp": `#include "RobotContainer.h"\n#include "Drivetrain.h"\n\nint main() {\n  RobotContainer container;\n  Drivetrain drivetrain;\n}\n`,
  };
  return { ...cppStandins(Object.values(sources)), ...sources };
}

function pythonFiles(project: Project): Record<string, string> {
  const file = (name: string, cls: string, members: string) => source(project, `${name}.py`, () => {
    const { top, module, constructor } = spots(project, `${name}.py`, ["top", "module", "constructor"]);
    return `${top.join("\n")}\n\n${module.join("\n\n")}\n\n\nclass ${cls}:\n${members}    def __init__(self):\n${indent(constructor.join("\n\n"), "        ")}\n        pass\n`;
  });
  return {
    "standin.py": pythonStandin(repoRoot),
    [POSE_FILE.python]: poses("python"),
    [skeletonSetup("python").path]: setupFiles.get(project)!,
    "robotcontainer.py": file("robotcontainer", "RobotContainer", ""),
    "drivetrain.py": file("drivetrain", "Drivetrain", "    def get_pose(self):\n        return None\n\n    def reset_pose(self, pose):\n        pass\n\n    def get_robot_relative_speeds(self):\n        return None\n\n    def drive_robot_relative(self, speeds):\n        pass\n\n"),
    "robot.py": "import standin\nfrom FieldPoses import *\nimport robotcontainer\nimport drivetrain\nrobotcontainer.RobotContainer()\ndrivetrain.Drivetrain()\n",
  };
}

const builds: Record<CodeLang, { tool: string | null; build: (project: Project) => string }> = {
  java: { tool: JAVAC, build: (project) => {
    const files = javaFiles(project);
    allRead(project);
    return runAll(files, (dir) => [[JAVAC!, ["-d", `${dir}/out`, ...Object.keys(files).map((name) => `${dir}/${name}`)]]]);
  } },
  cpp: { tool: CPP_COMPILER, build: (project) => {
    const files = cppFiles(project);
    allRead(project);
    return runAll(files, (dir) => ["RobotContainer.cpp", "Drivetrain.cpp", "Robot.cpp"].map((source) =>
      [CPP_COMPILER!, ["-std=c++20", "-fsyntax-only", "-Wall", "-Werror", `-I${dir}/standin`, `${dir}/${source}`]]));
  } },
  python: { tool: PYTHON, build: (project) => {
    const files = pythonFiles(project);
    allRead(project);
    return runAll(files, (dir) => [[PYTHON!, ["-B", `${dir}/robot.py`]]]);
  } },
};

beforeEach(() => {
  useSettingsStore.setState(useSettingsStore.getInitialState(), true);
  useBindingsStore.setState({ bindings: structuredClone(FUZZ_BINDINGS) });
  usePoseStore.setState({ poses: {
    a: { id: "a", name: "Depot", kind: "waypoint", x: 0.6, y: 1.2, headingRad: Math.PI / 2, createdAt: 1, updatedAt: 1 },
    b: { id: "b", name: "Speaker", kind: "waypoint", x: 1.5, y: 5.5, headingRad: 0, createdAt: 2, updatedAt: 2 },
    c: { id: "c", name: "Hub", kind: "landmark", x: 4.6, y: 4, createdAt: 3, updatedAt: 3 },
  } });
});

describe.each(["java", "cpp", "python"] as const)("%s robot project built from generated code", (lang) => {
  it.skipIf(!builds[lang].tool).each(SEEDS)("builds seed %i with every block pasted where it goes", (seed) => {
    useProjectStore.setState(fuzzProject(seed));
    for (const [name, project] of Object.entries(projects(lang))) {
      expect(builds[lang].build(project), `${name}, seed ${seed}`).toBe("");
    }
  }, 120_000);
});


/** the fuzz bindings and a command whose label, which waypoint commands store, differs from each of its code names. */
const TEAM_BINDINGS: typeof FUZZ_BINDINGS = { ...FUZZ_BINDINGS, commands: [...FUZZ_BINDINGS.commands,
  { id: "deploy", label: "deploy", codeRefs: { java: "deployCommand", python: "deploy_command", cpp: "MakeDeploy" }, effect: { kind: "none" }, driveOwnership: "none" },
] as typeof FUZZ_BINDINGS["commands"] };

/**
 * seed 1 with a path and an auto that name robot code Library does not list: a typed End
 * when on the auto's drive (`atGoal`) and on a waypoint (`atSpeed()`), and a waypoint
 * command no Library command is named by (`stow`), beside one whose label is not its code name.
 */
function typedProject(): ReturnType<typeof fuzzProject> {
  const project = fuzzProject(1);
  const first = Object.values(project.paths)[0];
  const typed = { ...structuredClone(first), id: "typed-path", name: "Typed run",
    waypoints: first.waypoints.map((waypoint, index) => index !== 1 ? { ...waypoint } : { ...waypoint, until: "atSpeed()",
      events: [{ id: "e1", name: "deploy", phase: "during" as const }, { id: "e2", name: "stow", phase: "before" as const }] }) };
  return { paths: { ...project.paths, [typed.id]: typed }, autos: { ...project.autos, "typed-auto": {
    id: "typed-auto", name: "Typed auto", createdAt: 0, updatedAt: 0,
    root: { kind: "group", type: "sequence", id: "typed-root", children: [
      { kind: "composer", id: "typed-drive", composerId: typed.id, commands: [{ id: "typed-end", phase: "endWhen", until: "atGoal" }] }] },
  } } };
}

/** what a team declares by hand for the names typedProject types. */
const TYPED_DECLARATIONS: Record<CodeLang, string> = {
  java: 'public final BooleanSupplier atGoal = () -> true;\n\npublic boolean atSpeed() {\n  return true;\n}\n\npublic final Command stow = Commands.print("stow");',
  python: "atGoal = lambda: True\n\n\ndef atSpeed():\n    return True\n\n\nstow = commands2.InstantCommand(lambda: None)",
  cpp: 'TEMPO_SENSOR atGoal = [] { return true; };\nTEMPO_SENSOR atSpeed = [] { return true; };\n'
    + '::tempo::wpilib::commands::CommandPtr stowOwner = ::tempo::wpilib::cmd::Print("stow");\n::tempo::CommandHandle stow = stowOwner.get();',
};

/** every piece in a whole file of its own below `team/robot`, each in a package or namespace of its folder. */
const TEAM_FILES: RobotCodeSettings = {
  java: { homes: {
    setup: { path: "team/robot/setup/TeamSetup.java", kind: "file", scope: "team.robot.setup" },
    autos: { path: "team/robot/autos/TeamAutos.java", kind: "file", scope: "team.robot.autos" },
    poses: { path: "team/robot/AutoPoses.java", kind: "file", scope: "team.robot" },
  } },
  python: { homes: {
    setup: { path: "team/robot/setup/team_setup.py", kind: "file" },
    autos: { path: "team/robot/autos/team_autos.py", kind: "file" },
    poses: { path: "team/robot/AutoPoses.py", kind: "file" },
  } },
  cpp: { homes: {
    setup: { path: "team/robot/setup/TeamSetup.h", kind: "file", scope: "team.robot.setup" },
    autos: { path: "team/robot/autos/TeamAutos.h", kind: "file", scope: "team.robot.autos" },
    poses: { path: "team/robot/AutoPoses.h", kind: "file", scope: "team.robot" },
  } },
};

describe.each(["java", "cpp", "python"] as const)("%s configured robot project", (lang) => {
  it.skipIf(!builds[lang].tool).each((["rad", "deg"] as const).flatMap((angularUnit) =>
    (["2026", "2027"] as const).map((year) => ({ angularUnit, year }))))
    ("builds custom destinations with $angularUnit and $year", ({ angularUnit, year }) => {
    useSettingsStore.setState({ angularUnit, wpilibYear: year });
    useBindingsStore.setState({ bindings: structuredClone(TEAM_BINDINGS) });
    useProjectStore.setState(typedProject());
    const destinations = TEAM_FILES[lang];
    useSettingsStore.getState().update({ defaultLang: lang, robotCode: TEAM_FILES });
    // the drive subsystem is the team's own file; it holds the configure call as the editor shows it to copy.
    const call = configureSnippet(lang, year, destinations);
    const drive = { path: lang === "java" ? "team/robot/subsystems/Drivebase.java" : lang === "cpp" ? "team/robot/subsystems/Drivebase.cpp" : "team/robot/subsystems/drivebase.py" };
    const generated = robotProjectFiles(robot, lang, year, destinations, autosFileCode(lang), sortedPoses(usePoseStore.getState().poses),
      defaultPathLimits(useSettingsStore.getState(), robot), { angleUnit: angularUnit });
    expect(generated.map((file) => file.id)).toEqual(["setup", "autos", "poses"]);
    const autos = generated.find((file) => file.id === "autos")!;
    const declared = teamDeclarations(TEAM_BINDINGS, lang, year);
    const team = { imports: declared.imports, declarations: `${declared.declarations}\n\n${TYPED_DECLARATIONS[lang]}` };
    // C++ files go where GradleRIO compiles them: sources in cpp/, headers in include/.
    const at = (path: string) => {
      if (lang !== "cpp") return path;
      const location = sourceLocation("/robot/src/main/cpp", lang, path);
      return location.root === "/robot/src/main" ? location.path : `cpp/${location.path}`;
    };
    const files: Record<string, string> = Object.fromEntries(generated.filter((file) => file.wholeFile).map((file) => [at(file.destination.path), file.text]));
    // the parameters the autos class asks for, in order, as `type name`.
    const parameters = (signature: RegExp) => (signature.exec(autos.text)?.[1] ?? "").split(/,(?![^<]*>)/).map((part) => part.trim()).filter(Boolean)
      .map((part) => ({ type: part.slice(0, part.lastIndexOf(" ")), name: part.slice(part.lastIndexOf(" ") + 1) }));
    if (lang === "java") {
      files[drive.path] = `package team.robot.subsystems;\n${call.imports}\npublic class Drivebase {\n  public Object getPose() { return null; }\n  public void resetPose(Object pose) {}\n  public Object getRobotRelativeSpeeds() { return null; }\n  public void driveRobotRelative(Object speeds) {}\n  public Drivebase() {\n${indent(call.call, "    ")}\n  }\n}\n`;
      files["team/robot/Superstructure.java"] = `package team.robot;\n\n${team.imports}\n\npublic class Superstructure {\n${indent(team.declarations, "  ")}\n}\n`;
      const methods = new Set([...FUZZ_BINDINGS.sensors.map((sensor) => sensor.codeRefs.java).filter((ref) => ref.endsWith("()")).map((ref) => ref.slice(0, -2)), "atSpeed"]);
      const args = parameters(/public TeamAutos\((.*)\) \{/).map(({ type, name }) =>
        type.includes("Supplier<") || type.endsWith("BooleanSupplier") && methods.has(name) ? `superstructure::${name}` : `superstructure.${name}`);
      files["team/robot/Robot.java"] = `package team.robot;\n\npublic class Robot {\n  public static void main(String[] args) {\n    Superstructure superstructure = new Superstructure();\n    new team.robot.subsystems.Drivebase();\n    new team.robot.autos.TeamAutos(${args.join(", ")});\n  }\n}\n`;
      Object.assign(files, javaStandins(Object.values(files)));
      expect(runAll(files, (dir) => [[JAVAC!, ["-d", `${dir}/out`, ...Object.keys(files).map((name) => `${dir}/${name}`)]]])).toBe("");
    } else if (lang === "cpp") {
      const header = drive.path.replace(/\.cpp$/, ".h");
      const [pose, speeds] = year === "2027" ? ["wpi::math::Pose2d", "wpi::math::ChassisVelocities"] : ["frc::Pose2d", "frc::ChassisSpeeds"];
      files[at(header)] = `#pragma once\n#include <tempo/wpi/Setlist.h>\nnamespace team::robot::subsystems {\nclass Drivebase {\n public:\n  Drivebase();\n  ${pose} GetPose() const { return {}; }\n  void ResetPose(const ${pose}&) {}\n  ${speeds} GetRobotRelativeSpeeds() const { return {}; }\n  void DriveRobotRelative(const ${speeds}&) {}\n};\n}\n`;
      files[at(drive.path)] = `${call.imports}\n#include "${header}"\nnamespace team::robot::subsystems {\nDrivebase::Drivebase() {\n${call.call}\n}\n}\n`;
      files["include/team/robot/Superstructure.h"] = `#pragma once\n${team.imports}\nnamespace team::robot {\nstruct Superstructure {\n${indent(team.declarations, "  ")}\n};\n}\n`;
      const args = parameters(/static auto create\((.*)\) \{/).map(({ type, name }) =>
        type.startsWith("std::function") ? `[&] { return superstructure.${name}(); }` : `superstructure.${name}`);
      const autosHeader = autos.destination.path, posesHeader = generated.find((file) => file.id === "poses")!.destination.path;
      files["cpp/team/robot/Robot.cpp"] = `#include "${autosHeader}"\n#include "${posesHeader}"\n#include "team/robot/Superstructure.h"\n\nint main() {\n  team::robot::Superstructure superstructure;\n  auto routines = team::robot::autos::TeamAutos::create(${args.join(", ")});\n  (void)routines;\n}\n`;
      Object.assign(files, cppStandins(Object.values(files)));
      expect(runAll(files, (dir) => Object.keys(files).filter((name) => /^cpp\/.*\.cpp$/.test(name)).map((name) =>
        [CPP_COMPILER!, ["-std=c++20", "-fsyntax-only", "-Wall", "-Werror", `-I${dir}/include`, `-I${dir}/standin`, `${dir}/${name}`]]))).toBe("");
    } else {
      files[drive.path] = `${call.imports}\nclass Drivebase:\n    def get_pose(self): pass\n    def reset_pose(self, pose): pass\n    def get_robot_relative_speeds(self): pass\n    def drive_robot_relative(self, speeds): pass\n    def __init__(self):\n${indent(call.call, "        ")}\n`;
      files["standin.py"] = pythonStandin(repoRoot, year);
      files["superstructure.py"] = `${team.imports}\n\n\n${team.declarations}\n`;
      // constructing the autos class runs its __init__, where every path and auto is built.
      files["robot.py"] = 'import inspect\nimport standin\nimport superstructure\nfrom team.robot.subsystems.drivebase import Drivebase\nfrom team.robot.autos.team_autos import TeamAutos\nfrom team.robot.AutoPoses import *\n'
        + 'Drivebase()\nnames = list(inspect.signature(TeamAutos.__init__).parameters)[1:]\nTeamAutos(*[getattr(superstructure, name) for name in names])\n';
      expect(runAll(files, (dir) => [[PYTHON!, ["-B", `${dir}/robot.py`]]])).toBe("");
    }
  }, 120_000);
});
