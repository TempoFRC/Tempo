// Add to a file on the example robot projects' own files: each block goes in
// through the functions the Code screen calls, over a stand-in for the
// desktop shell's file commands, and the file it leaves still parses (Python
// through python3, C++ through g++ or clang++ with the Tempo and WPILib
// includes stubbed). A language whose toolchain is missing skips the parse.
import { readdirSync, readFileSync } from "node:fs";
import { join, relative } from "node:path";
import { afterEach, describe, expect, it, vi } from "vitest";
import { addToFile, createFile, fileSpots, suggestedFileName, type TeamFile } from "./homes";
import { defaultDestinations, destinationIssue, type Piece } from "./destinations";
import { fileLocation } from "./where";
import { writeRobotProject } from "./projectSync";
import { workspaceRobotFiles } from "./workspaceFiles";
import { useWorkspaceTracking } from "./writtenFiles";
import { readBackAutosFile, useReadBackStore } from "./readBack";
import { useCodeActivity } from "./codeActivity";
import { scanConfigure } from "./configureScan";
import { useProjectFactsStore, type ProjectFacts } from "./projectFacts";
import { useSettingsStore } from "../settings/settingsStore";
import { DEFAULT_ROBOT, useRobotStore } from "../robot/robotStore";
import { useBindingsStore } from "../bindings/bindingsStore";
import { useCodeSyncStore } from "../sync/syncStore";
import { usePoseStore, type NamedPose } from "../poses/poseStore";
import { useProjectStore, type AutoProject } from "../../workspace/projectStore";
import { setWorkspaceActivity } from "../../workspace/activity";
import { DEPOT_RUN, DEPOT_SWEEP } from "../../code/testFixtures";
import { CPP_COMPILER, PYTHON, runAll } from "../../test/stubToolchains";
import { repoRoot } from "../../test/paths";
import type { Lang } from "../../planner/types";

const POSE: NamedPose = { id: "hub", name: "Hub shot", kind: "waypoint", x: 1.5, y: 2.25, headingRad: 0, createdAt: 0, updatedAt: 0 } as NamedPose;
const ROOTS: Record<Lang, string> = { java: "/robot/src/main/java", python: "/robot", cpp: "/robot/src/main/cpp" };

/** the robot project's files by absolute path. */
const disk = new Map<string, string>();
const writes: string[] = [];
const bridge = vi.fn(async (command: string, args: Record<string, string>) => {
  const at = `${args.root}/${args.path}`;
  if (command === "list_code_files") return [...disk.keys()].filter((key) => key.startsWith(`${args.root}/`)).map((key) => key.slice(args.root.length + 1));
  if (command === "read_code_file") {
    if (!disk.has(at)) throw new Error("missing");
    return disk.get(at);
  }
  if (command === "create_code_file" || command === "write_code_file") {
    if (command === "write_code_file") expect(disk.get(at)).toBe(args.expectedContents);
    disk.set(at, args.contents); writes.push(at);
    return { changed: true, backupPath: null };
  }
  if (command === "pick_new_code_file") return picked && { path: picked, existed: disk.has(`${args.codebaseDir}/${picked}`) };
  if (command === "read_file") throw new Error("(os error 2)");
  return undefined;
});
/** what the save dialog answers. */
let picked: string | null = null;

function reset(lang: Lang) {
  localStorage.clear(); disk.clear(); writes.length = 0; bridge.mockClear(); picked = null;
  vi.stubGlobal("__TAURI__", { core: { invoke: bridge } });
  setWorkspaceActivity("workspace");
  useSettingsStore.setState({ ...useSettingsStore.getInitialState(), robotCode: defaultDestinations(), codebaseDir: ROOTS[lang], defaultLang: lang, wpilibYear: "2026" }, true);
  useRobotStore.setState({ config: structuredClone(DEFAULT_ROBOT) });
  useBindingsStore.setState(useBindingsStore.getInitialState(), true);
  useCodeSyncStore.setState({ master: true, live: {}, status: {}, pending: {} });
  useReadBackStore.setState({ status: {}, removed: null, found: null });
  useWorkspaceTracking.setState({ files: {} });
  useCodeActivity.setState({ entries: [] });
  usePoseStore.setState({ poses: { [POSE.id]: POSE } });
  useProjectStore.setState({ paths: { [DEPOT_RUN.id]: structuredClone(DEPOT_RUN) }, autos: { [DEPOT_SWEEP.id]: structuredClone(DEPOT_SWEEP) } });
  useProjectFactsStore.setState({ facts: null, key: "", reading: false });
}
afterEach(() => { vi.unstubAllGlobals(); setWorkspaceActivity("workspace"); });

const example = (path: string) => readFileSync(join(repoRoot, "examples", path), "utf8");
const lang = () => useSettingsStore.getState().defaultLang;

/** puts `source` in the project at `path` and returns it as the Add to a file dialog holds it. */
function teamFile(path: string, source: string): TeamFile {
  const location = fileLocation(useSettingsStore.getState().codebaseDir, lang(), { path });
  disk.set(`${location.root}/${location.path}`, source);
  return { path, name: path.split("/").at(-1)!, source };
}
const onDisk = (file: TeamFile) => {
  const location = fileLocation(useSettingsStore.getState().codebaseDir, lang(), file);
  return disk.get(`${location.root}/${location.path}`)!;
};
const spotKey = (piece: Piece, file: TeamFile, label: RegExp) => {
  const all = fileSpots(piece, lang(), file);
  const found = all.find((entry) => label.test(entry.label));
  if (!found) throw new Error(`no spot ${label} among ${all.map((entry) => entry.label).join(" | ")}`);
  return found.key;
};
const writeAutos = () => writeRobotProject(workspaceRobotFiles().files.filter((file) => file.id === "autos"));

/** what python3 says of `source` as a module, or "" when it parses. */
const pythonErrors = (source: string) => runAll({ "module.py": source }, () => [[PYTHON!, ["-c", "import ast; ast.parse(open('module.py', 'rb').read())"]]]);
const CPP_STUBS = "namespace units { struct meter_t { meter_t(double) {} }; struct radian_t { radian_t(double) {} }; struct degree_t { degree_t(double) {} }; }\n"
  + "namespace frc { struct Pose2d { Pose2d(units::meter_t, units::meter_t, units::radian_t) {} }; }\n";
/** what the C++ compiler says of a header with its includes stubbed, or "" when it parses. */
const cppErrors = (source: string) => runAll({ "header.cpp": CPP_STUBS + source.replace(/^\s*#\s*include\b[^\n]*$/gm, "") },
  () => [[CPP_COMPILER!, ["-std=c++20", "-fsyntax-only", "header.cpp"]]]);

describe.skipIf(!PYTHON)("a Python module with decorated functions", () => {
  const helpers = "\n\nfrom functools import cache, wraps\n\n\n@cache\n@wraps(int)\ndef stacked():\n    return 1\n\n\n@wraps(\n    int\n)\ndef spread():\n    return 2\n\n\nLAST = 3\n";
  const source = example("python/2026/ctre_swerve/robot.py") + helpers;

  it("offers no spot between a decorator and its function", () => {
    reset("python");
    const file = teamFile("robot.py", source);
    const lines = source.split("\n");
    const lineOf = (text: string) => lines.indexOf(text) + 1;
    const decorated = [[lineOf("@cache"), lineOf("def stacked():")], [lineOf("@wraps("), lineOf("def spread():")]];
    const spots = fileSpots("poses", "python", file);
    expect(spots.map((entry) => entry.label)).toEqual(expect.arrayContaining(["After @cache", "After @wraps("]));
    expect(spots.filter((entry) => decorated.some(([first, def]) => entry.line > first && entry.line <= def))).toEqual([]);
  });

  it.each(["setup", "poses"] as const)("still parses with the %s block at every spot offered", async (piece) => {
    expect(pythonErrors(source)).toBe("");
    reset("python");
    for (const spot of fileSpots(piece, "python", teamFile("robot.py", source))) {
      reset("python");
      const file = teamFile("robot.py", source);
      await addToFile(piece, file, spot.key);
      expect(pythonErrors(onDisk(file)), spot.label).toBe("");
    }
  });
});

describe.skipIf(!PYTHON)("a Python constructor with a decorated function in it", () => {
  const source = example("python/2026/rev_maxswerve/robotcontainer.py").replace("        # Configure the button bindings\n",
    "        @functools.cache\n        @functools.wraps(int)\n        def stacked():\n            return 1\n\n        # Configure the button bindings\n")
    .replace("import commands2\n", "import functools\n\nimport commands2\n");

  it("still parses with the autos at every spot offered in __init__", async () => {
    expect(pythonErrors(source)).toBe("");
    reset("python");
    const spots = fileSpots("autos", "python", teamFile("robotcontainer.py", source));
    expect(spots.map((entry) => entry.label)).toContain("In __init__, after @functools.cache");
    for (const spot of spots.filter((entry) => !entry.invalid)) {
      reset("python");
      const file = teamFile("robotcontainer.py", source);
      await addToFile("autos", file, spot.key);
      expect(pythonErrors(onDisk(file)), spot.label).toBe("");
    }
  });
});

describe("a Python class whose __init__ has @overload signatures", () => {
  it("offers the autos the __init__ that runs, after its overloads", () => {
    reset("python");
    const source = example("python/2026/ctre_swerve/subsystems/command_swerve_drivetrain.py");
    const spots = fileSpots("autos", "python", teamFile("subsystems/command_swerve_drivetrain.py", source));
    const lines = source.split("\n");
    const real = lines.findIndex((line, index) => /^ {4}def __init__\(/.test(line) && !/@overload/.test(lines[index - 1] ?? "")) + 1;
    expect(real).toBeGreaterThan(0);
    expect(spots.length).toBeGreaterThan(2);
    expect(spots.filter((spot) => spot.line <= real)).toEqual([]);
  });
});

describe("a C++ header with a class a macro declares", () => {
  const macro = "#define DECLARE_CONSTANTS(Name) \\\n  struct Name { \\\n    static constexpr int answer = 42; \\\n  };\nDECLARE_CONSTANTS(ShooterConstants)\n";
  const source = `${example("cpp/2026/wpilib_tank/src/main/include/RobotContainer.h")}\n${macro}`;
  const header = "RobotContainer.h";

  it("offers spots only in the classes the code declares, and keeps the macro whole", async () => {
    reset("cpp");
    const spots = fileSpots("poses", "cpp", teamFile(header, source));
    expect(spots.map((entry) => entry.label)).toEqual(["End of RobotContainer"]);
    for (const piece of ["setup", "poses"] as const) {
      reset("cpp");
      const file = teamFile(header, source);
      await addToFile(piece, file, spotKey(piece, file, /^End of RobotContainer/));
      expect(onDisk(file)).toContain(`\n${macro}`);
    }
  });

  it.skipIf(!CPP_COMPILER)("still compiles with the waypoints block in it", async () => {
    const alone = `#pragma once\n${macro}`;
    expect(cppErrors(alone)).toBe("");
    reset("cpp");
    const file = teamFile("Constants.h", alone);
    expect(fileSpots("poses", "cpp", file)).toEqual([]);
    const withClass = `${alone}\nclass Spots {\n public:\n  int x = 0;\n};\n`;
    reset("cpp");
    const spotted = teamFile("Constants.h", withClass);
    await addToFile("poses", spotted, spotKey("poses", spotted, /^End of Spots/));
    expect(cppErrors(onDisk(spotted))).toBe("");
  });

  it("names a class declared with an export macro by its own name", async () => {
    reset("cpp");
    const file = teamFile(header, source.replace("class RobotContainer {", "class TEAM_API RobotContainer final {"));
    expect(fileSpots("setup", "cpp", file).map((entry) => entry.label)).toEqual(["End of RobotContainer"]);
    await addToFile("setup", file, spotKey("setup", file, /^End of RobotContainer/));
    expect(useSettingsStore.getState().robotCode.cpp.homes.setup).toMatchObject({ holder: { classes: ["RobotContainer"] } });
  });
});

describe("Java autos as fields of a class with a superclass, interfaces or type parameters", () => {
  const ROBOT = "frc/robot/Robot.java";
  const speedUp = () => useProjectStore.getState().updatePath(DEPOT_RUN.id, { maxV: 3.9 });

  it.each(["wpilib_tank", "ctre_swerve", "akit_talonfx_swerve", "yagsl_swerve"])("are written again after an edit in the %s Robot.java", async (project) => {
    for (const label of [/^As fields at the top of the class/, /^As fields at the end of the class/]) {
      reset("java");
      const file = teamFile(ROBOT, example(`java/2026/${project}/src/main/java/${ROBOT}`));
      await addToFile("autos", file, spotKey("autos", file, label));
      speedUp();
      await writeAutos();
      expect(onDisk(file)).toContain("3.9");
    }
  });

  it.each([
    "public class RobotContainer implements java.io.Serializable {",
    "public final class RobotContainer extends Object implements Runnable, java.io.Serializable {",
    "public class RobotContainer<T extends Comparable<T>> {",
    "public class RobotContainer\n    extends Object {",
  ])("are written again after an edit under %j", async (head) => {
    reset("java");
    const source = `package frc.robot;\n\n${head}\n  private final int x = 1;\n\n  public RobotContainer() {\n    int y = x;\n  }\n\n  public void run() {}\n}\n`;
    const file = teamFile("frc/robot/RobotContainer.java", source);
    await addToFile("autos", file, spotKey("autos", file, /^As fields at the top of the class/));
    speedUp();
    await writeAutos();
    expect(onDisk(file)).toContain("3.9");
  });

  it("are not offered in a nested class, where a write could not find them", () => {
    reset("java");
    const source = "package frc.robot;\n\npublic class RobotContainer {\n  public RobotContainer() {}\n\n  static class Inner {\n    Inner() {\n      int y = 1;\n    }\n  }\n}\n";
    const labels = fileSpots("autos", "java", teamFile("frc/robot/RobotContainer.java", source)).map((entry) => entry.label);
    expect(labels.filter((label) => label.startsWith("Inner ·"))).not.toEqual([]);
    expect(labels.filter((label) => /^Inner · As fields/.test(label))).toEqual([]);
    expect(labels).toContain("RobotContainer · As fields at the top of the class");
  });
});

describe("the layout of a team file", () => {
  it("takes a Java file's member indent past its Javadoc's one-space lines", async () => {
    reset("java");
    const container = teamFile("frc/robot/RobotContainer.java", example("java/2026/rev_maxswerve/src/main/java/frc/robot/RobotContainer.java"));
    await addToFile("setup", container, spotKey("setup", container, /^End of RobotContainer/));
    expect(onDisk(container)).toMatch(/^ {2}\/\/ tempo:begin config$/m);
    const robot = teamFile("frc/robot/Robot.java", example("java/2026/wpilib_tank/src/main/java/frc/robot/Robot.java"));
    await addToFile("autos", robot, spotKey("autos", robot, /^As fields at the top of the class/));
    expect(onDisk(robot)).toMatch(/^ {2}public final Composer depotRun = Composer$/m);
  });

  it.skipIf(!PYTHON)("keeps a Python file's CRLF line breaks around a block", async () => {
    const source = example("python/2026/rev_maxswerve/robotcontainer.py").replace(/\r?\n/g, "\r\n");
    reset("python");
    for (const spot of fileSpots("poses", "python", teamFile("robotcontainer.py", source))) {
      reset("python");
      const file = teamFile("robotcontainer.py", source);
      await addToFile("poses", file, spot.key);
      expect(onDisk(file).match(/(?<!\r)\n/g) ?? [], spot.label).toEqual([]);
      expect(pythonErrors(onDisk(file)), spot.label).toBe("");
    }
  });

  it("reads a team comment that starts with tempo: as a comment", async () => {
    reset("java");
    const source = example("java/2026/wpilib_tank/src/main/java/frc/robot/RobotContainer.java")
      .replace("public class RobotContainer {", "public class RobotContainer {\n  // tempo: autos tuned at week 1");
    const file = teamFile("frc/robot/RobotContainer.java", source);
    await addToFile("setup", file, spotKey("setup", file, /^End of RobotContainer/));
    expect(onDisk(file)).toContain("// tempo: autos tuned at week 1");
    expect(onDisk(file)).toContain("// tempo:begin config");
  });

  it.skipIf(!PYTHON)("offers a spot after a module string that spans lines, below its last line", async () => {
    const source = example("python/2026/wpilib_tank/robotcontainer.py")
      .replace(/^class RobotContainer/m, 'HELP = """\nCONFIG = 1\n"""\n\n\nclass RobotContainer');
    reset("python");
    const spots = fileSpots("setup", "python", teamFile("robotcontainer.py", source));
    expect(spots.map((entry) => entry.label)).toContain('After HELP = """');
    for (const spot of spots) {
      reset("python");
      const file = teamFile("robotcontainer.py", source);
      await addToFile("setup", file, spot.key);
      expect(pythonErrors(onDisk(file)), spot.label).toBe("");
    }
  });
});

describe("a team file saved with a UTF-8 byte order mark", () => {
  const BOM = "﻿";

  it.each([
    { language: "python" as const, path: "robotcontainer.py", project: "python/2026/rev_maxswerve/robotcontainer.py", at: /^End of __init__/ },
    { language: "cpp" as const, path: "RobotContainer.cpp", project: "cpp/2026/rev_maxswerve/src/main/cpp/RobotContainer.cpp", at: /^End of the constructor/ },
  ])("keeps the mark first when the $language autos and their imports go in", async ({ language, path, project, at }) => {
    reset(language);
    const file = teamFile(path, BOM + example(project));
    await addToFile("autos", file, spotKey("autos", file, at));
    const written = onDisk(file);
    expect(written.lastIndexOf(BOM)).toBe(0);
    if (language === "python" && PYTHON) expect(pythonErrors(written)).toBe("");
  });

  it.each(["setup", "poses"] as const)("keeps the mark first when the Python %s block goes in", async (piece) => {
    reset("python");
    const file = teamFile("robotcontainer.py", BOM + example("python/2026/rev_maxswerve/robotcontainer.py"));
    await addToFile(piece, file, spotKey(piece, file, /^End of the file/));
    const written = onDisk(file);
    expect(written.lastIndexOf(BOM)).toBe(0);
    if (PYTHON) expect(pythonErrors(written)).toBe("");
  });
});

/**
 * The configure calls of an example project, as the Code screen's last read
 * of the project found them, with the files of `changed` (paths in the
 * project) read as given.
 */
async function readConfigureCalls(project: string, language: Lang, changed: Record<string, string> = {}) {
  const dir = join(repoRoot, "examples", project);
  const files = (readdirSync(dir, { recursive: true }) as string[]).map((entry) => entry.split("\\").join("/"));
  const configure = await scanConfigure(language === "python" ? dir : join(dir, `src/main/${language}`), language, useSettingsStore.getState().robotCode[language], {
    list: async (root, extensions) => files.filter((path) => extensions.some((extension) => path.endsWith(`.${extension}`)))
      .map((path) => relative(root, join(dir, path))).filter((path) => !path.startsWith("..")),
    read: async (root, path) => changed[relative(dir, join(root, path))] ?? readFileSync(join(root, path), "utf8"),
  });
  const facts: ProjectFacts = { root: dir, lang: language, gradle: null, gradleRio: null, robotpy: null, year: "2026", vendordeps: [], pyproject: null, configure };
  useProjectFactsStore.setState({ facts, key: project, reading: false });
}

describe("the autos' spots and the configure call", () => {
  it.each([
    { language: "python" as const, project: "python/2026/rev_maxswerve", path: "robotcontainer.py", first: /^Start of __init__/, safe: /^In __init__, after self\.robotDrive = DriveSubsystem\(\)/, holder: "drivesubsystem.py" },
    { language: "java" as const, project: "java/2026/rev_maxswerve", path: "frc/robot/RobotContainer.java", first: /^As fields at the top of the class/, safe: /^As fields at the end of the class/, holder: "DriveSubsystem.java" },
    { language: "java" as const, project: "java/2026/ctre_swerve", path: "frc/robot/RobotContainer.java", first: /^As fields at the top of the class/, safe: /^Start of the constructor/, holder: "CommandSwerveDrivetrain.java" },
    { language: "python" as const, project: "python/2026/ctre_swerve", path: "robotcontainer.py", first: /^In __init__, after self\._joystick = /, safe: /^In __init__, after self\.drivetrain = TunerConstants\.create/, holder: "command_swerve_drivetrain.py" },
  ])("are refused before the $language drivetrain that configures Tempo is created, in $project", async ({ language, project, path, first, safe, holder }) => {
    reset(language);
    await readConfigureCalls(project, language);
    const relativePath = language === "python" ? path : `src/main/java/${path}`;
    const file = teamFile(path, readFileSync(join(repoRoot, "examples", project, relativePath), "utf8"));
    const spots = fileSpots("autos", language, file);
    expect(spots.find((entry) => first.test(entry.label))).toMatchObject({ invalid: `Can't go here: Tempo is configured later, in ${holder}` });
    const usable = spots.find((entry) => safe.test(entry.label));
    expect(usable?.invalid).toBeUndefined();
    await addToFile("autos", file, usable!.key);
    expect(onDisk(file)).toContain('"Depot Sweep"');
  });

  it("are all open in a C++ constructor, which runs after the drivetrain member is created", async () => {
    reset("cpp");
    await readConfigureCalls("cpp/2026/rev_maxswerve", "cpp");
    expect(useProjectFactsStore.getState().facts?.configure?.calls[0]).toMatchObject({ file: "DriveSubsystem.cpp" });
    const file = teamFile("RobotContainer.cpp", example("cpp/2026/rev_maxswerve/src/main/cpp/RobotContainer.cpp"));
    const spots = fileSpots("autos", "cpp", file);
    expect(spots.length).toBeGreaterThan(1);
    expect(spots.filter((entry) => entry.invalid)).toEqual([]);
  });

  it("are refused before a configure call in the constructor itself", () => {
    reset("java");
    const source = "package frc.robot;\n\npublic class RobotContainer {\n  public RobotContainer() {\n    setUp();\n    Tempo.configure(drive::pose, drive::reset, drive::speeds, drive::drive, TempoSetup.CONFIG, drive);\n    bind();\n  }\n}\n";
    const file = teamFile("frc/robot/RobotContainer.java", source);
    useProjectFactsStore.setState({ facts: { root: "/robot", lang: "java", gradle: null, gradleRio: null, robotpy: null, year: "2026", vendordeps: [], pyproject: null,
      configure: { root: "/robot/src/main/java", marked: [], calls: [{ path: "frc/robot/RobotContainer.java", file: "RobotContainer.java", line: 6, config: { kind: "gui" }, alliance: { kind: "none" }, holder: "RobotContainer" }] } } as ProjectFacts });
    const spots = fileSpots("autos", "java", file).map((entry) => [entry.label, entry.invalid ?? ""]);
    expect(spots).toEqual(expect.arrayContaining([
      ["Start of the constructor, before setUp()", "Can't go here: Tempo is configured later, in RobotContainer.java"],
      ["In the constructor, after setUp()", "Can't go here: Tempo is configured later, in RobotContainer.java"],
      [expect.stringMatching(/^In the constructor, after Tempo\.configure/), ""],
    ]));
  });
});

describe("a Java file Tempo creates", () => {
  const ROBOT = example("java/2026/wpilib_tank/src/main/java/frc/robot/Robot.java");

  it("is asked for in the folder of the project's Robot.java", async () => {
    reset("java");
    disk.set("/robot/src/main/java/frc/robot/Robot.java", ROBOT);
    disk.set("/robot/src/main/java/frc/robot/subsystems/Robot.java", ROBOT);
    disk.set("/robot/src/main/java/Main.java", "");
    await createFile("autos");
    expect(bridge).toHaveBeenCalledWith("pick_new_code_file", { codebaseDir: "/robot/src/main/java", suggested: "TempoPaths.java", startDir: "/robot/src/main/java/frc/robot" });
  });

  it.each(["setup", "autos"] as const)("is refused as the %s in the default package, which the robot's classes can't import", async (piece) => {
    reset("java");
    disk.set("/robot/src/main/java/frc/robot/Robot.java", ROBOT);
    picked = suggestedFileName(piece, "java");
    await expect(createFile(piece)).rejects.toThrow(`${picked} has no package, so robot code in a package can't use it.`);
    expect(writes).toEqual([]);
    expect(useSettingsStore.getState().robotCode.java.homes[piece]).toBeUndefined();
  });

  it("is refused as the waypoints in the default package only while the autos are in a package", () => {
    const poses = { path: "FieldPoses.java", kind: "file" as const };
    expect(destinationIssue({ homes: { poses, autos: { path: "frc/robot/TempoPaths.java", kind: "file", scope: "frc.robot" } } }, "java")).toMatch(/^FieldPoses\.java has no package/);
    expect(destinationIssue({ homes: { poses, autos: { path: "frc/robot/RobotContainer.java", kind: "block" } } }, "java")).toMatch(/^FieldPoses\.java has no package/);
    expect(destinationIssue({ homes: { poses, autos: { path: "TempoPaths.java", kind: "file" } } }, "java")).toMatch(/^TempoPaths\.java has no package/);
    expect(destinationIssue({ homes: { poses: { ...poses, path: "frc/robot/FieldPoses.java", scope: "frc.robot" } } }, "java")).toBeNull();
  });
});

describe("the project's read of where it creates a whole autos file's class", () => {
  it.each([
    { language: "java" as const, project: "java/2026/rev_maxswerve", container: "src/main/java/frc/robot/RobotContainer.java", file: "RobotContainer.java",
      home: { path: "frc/robot/TempoPaths.java", kind: "file" as const, scope: "frc.robot" },
      add: (source: string) => source.replace("    configureButtonBindings();\n", "    configureButtonBindings();\n    TempoPaths autos = new TempoPaths(intake, this::spinUp);\n") },
    { language: "python" as const, project: "python/2026/rev_maxswerve", container: "robotcontainer.py", file: "robotcontainer.py",
      home: { path: "tempo_paths.py", kind: "file" as const },
      add: (source: string) => source.replace("        self.configureButtonBindings()\n", "        self.configureButtonBindings()\n        self.autos = TempoPaths(intake)\n") },
    { language: "cpp" as const, project: "cpp/2026/rev_maxswerve", container: "src/main/include/RobotContainer.h", file: "RobotContainer.h",
      home: { path: "TempoPaths.h", kind: "file" as const },
      add: (source: string) => source.replace("  DriveSubsystem m_drive;\n", "  DriveSubsystem m_drive;\n  decltype(TempoPaths::create()) m_autos = TempoPaths::create();\n") },
  ])("finds none in $project, then the one the team adds, with its arguments", async ({ language, project, container, file, home, add }) => {
    reset(language);
    useSettingsStore.getState().update({ robotCode: { ...defaultDestinations(), [language]: { homes: { autos: home } } } });
    await readConfigureCalls(project, language);
    expect(useProjectFactsStore.getState().facts?.configure?.creations).toEqual([]);
    const source = readFileSync(join(repoRoot, "examples", project, container), "utf8");
    expect(add(source)).not.toBe(source);
    await readConfigureCalls(project, language, { [container]: add(source) });
    expect(useProjectFactsStore.getState().facts?.configure?.creations).toEqual([
      expect.objectContaining({ file, arguments: { java: 2, python: 1, cpp: 0 }[language] })]);
  });

  it("is not made for autos in a block of a team class", async () => {
    reset("java");
    useSettingsStore.getState().update({ robotCode: { ...defaultDestinations(), java: { homes: { autos: { path: "frc/robot/RobotContainer.java", kind: "block" } } } } });
    await readConfigureCalls("java/2026/rev_maxswerve", "java");
    expect(useProjectFactsStore.getState().facts?.configure?.creations).toBeUndefined();
  });
});

describe("a Python autos file naming waypoints kept in robotcontainer.py", () => {
  /** Depot Run, then a drive to the saved waypoint. */
  const HUB_AUTO = { id: "hub-auto", name: "Hub Auto", createdAt: 0, updatedAt: 0, startPose: null, resetOdometry: true,
    root: { kind: "group", id: "root", type: "sequence", children: [
      { kind: "composer", id: "n1", composerId: DEPOT_RUN.id },
      { kind: "to", id: "n2", x: 1.5, y: 2.25, headingRad: 0, poseId: POSE.id },
    ] } } as AutoProject;

  async function layout() {
    reset("python");
    useProjectStore.setState({ autos: { [HUB_AUTO.id]: structuredClone(HUB_AUTO) } });
    const container = teamFile("robotcontainer.py", example("python/2026/wpilib_mecanum/robotcontainer.py"));
    await addToFile("poses", container, spotKey("poses", container, /^End of the file/));
    picked = "autos/tempo_paths.py";
    await createFile("autos");
    return disk.get("/robot/autos/tempo_paths.py")!;
  }

  it("imports them as its class is created, so robotcontainer.py can import it at its top", async () => {
    const autos = await layout();
    const [top, inside] = autos.split(/^class TempoPaths:\n/m);
    expect(top).not.toMatch(/robotcontainer/);
    expect(inside).toMatch(/^ {4}def __init__\(self\):\n {8}from robotcontainer import HUB_SHOT\n/);
    if (PYTHON) expect(pythonErrors(autos)).toBe("");
  });

  it("reads an edit of the file back with the import inside the class", async () => {
    const autos = await layout();
    disk.set("/robot/autos/tempo_paths.py", autos.replace(".to(3.45, 6.65, 0)", ".to(3.5, 6.65, 0)"));
    expect(await readBackAutosFile()).toMatchObject({ state: "imported" });
    expect(useProjectStore.getState().paths[DEPOT_RUN.id].waypoints[1]).toMatchObject({ x: 3.5 });
  });
});

describe("Python autos added to a module that binds a name Tempo's imports give", () => {
  const source = example("python/2026/rev_maxswerve/robotcontainer.py")
    .replace(/^from subsystems\.drivesubsystem import DriveSubsystem\n/m, "$&\nAlliance = wpilib.DriverStation.Alliance\n");

  async function added() {
    reset("python");
    const file = teamFile("robotcontainer.py", source);
    await addToFile("autos", file, spotKey("autos", file, /^End of __init__/));
    return file;
  }

  it("names it through tempo, so the autos keep Tempo's meaning and the module keeps its own", async () => {
    const file = await added();
    const written = onDisk(file);
    expect(written).toContain(".origin_alliance(tempo.Alliance.BLUE)");
    expect(written).toMatch(/^import tempo$/m);
    expect(written).toContain("Alliance = wpilib.DriverStation.Alliance");
    if (PYTHON) expect(pythonErrors(written)).toBe("");
  });

  it("writes an edit made in Tempo and reads one made in the file", async () => {
    const file = await added();
    useProjectStore.getState().updatePath(DEPOT_RUN.id, { maxV: 3.9 });
    await writeAutos();
    expect(onDisk(file)).toContain(".limits(3.9, ");
    expect(onDisk(file)).toContain("tempo.Alliance.BLUE");
    const path = `/robot/${file.path}`;
    disk.set(path, disk.get(path)!.replace(".to(3.45, 6.65, 0)", ".to(3.5, 6.65, 0)"));
    expect(await readBackAutosFile()).toMatchObject({ state: "imported" });
    expect(useProjectStore.getState().paths[DEPOT_RUN.id].waypoints[1]).toMatchObject({ x: 3.5 });
  });

  it("leaves the names alone in a module that imports them from tempo itself", async () => {
    reset("python");
    const file = teamFile("robotcontainer.py", example("python/2026/rev_maxswerve/robotcontainer.py"));
    await addToFile("autos", file, spotKey("autos", file, /^End of __init__/));
    expect(onDisk(file)).toContain(".origin_alliance(Alliance.BLUE)");
    expect(onDisk(file)).not.toMatch(/^import tempo$/m);
  });
});

describe("an import of Tempo's autos block that the team's code came to use", () => {
  /** Depot Sweep with a drive to a point in a parallel group beside a wait, which the autos write through Step. */
  const GROUPED = { ...DEPOT_SWEEP, root: { kind: "group", id: "root", type: "sequence", children: [{ kind: "composer", id: "drive", composerId: DEPOT_RUN.id },
    { kind: "group", id: "both", type: "parallel", children: [{ kind: "to", id: "to", x: 3, y: 3, headingRad: 0 }, { kind: "wait", id: "pause", seconds: 1 }] }] } } as AutoProject;

  it.each([
    { language: "java" as const, path: "frc/robot/RobotContainer.java", project: "java/2026/wpilib_tank/src/main/java/frc/robot/RobotContainer.java", spot: /^End of the constructor/,
      use: (source: string) => source.replace(/(public class RobotContainer \{\n)/, "$1  private final Class<?> stepType = Step.class;\n"), line: /^import com\.tempo\.wpi\.Step;$/m },
    { language: "python" as const, path: "robotcontainer.py", project: "python/2026/wpilib_tank/robotcontainer.py", spot: /^End of __init__/,
      use: (source: string) => source.replace(/^class RobotContainer:\n/m, "STEP_TYPE = Step\n\n\n$&"), line: /^from tempo\.wpi import (?:Setlist, )?Step$/m },
  ])("stays in $language once the autos no longer need it", async ({ language, path, project, spot, use, line }) => {
    reset(language);
    useProjectStore.setState({ autos: { [GROUPED.id]: structuredClone(GROUPED) } });
    const file = teamFile(path, example(project));
    await addToFile("autos", file, spotKey("autos", file, spot));
    expect(onDisk(file)).toMatch(language === "java" ? line : /^from tempo\.wpi import Setlist, Step$/m);
    const at = fileLocation(useSettingsStore.getState().codebaseDir, language, file);
    disk.set(`${at.root}/${at.path}`, use(onDisk(file)));
    useProjectStore.getState().updateAuto(GROUPED.id, { root: DEPOT_SWEEP.root });
    await writeAutos();
    expect(onDisk(file)).not.toContain(".parallel(");
    expect(onDisk(file)).toMatch(line);
    if (language === "python" && PYTHON) expect(pythonErrors(onDisk(file))).toBe("");
    const written = onDisk(file);
    useProjectStore.getState().updatePath(DEPOT_RUN.id, { maxV: 3.9 });
    await writeAutos();
    expect(onDisk(file)).toBe(written.replace(/\.limits\([\d.]+, /, ".limits(3.9, "));
  });
});
