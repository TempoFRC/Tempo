// The robot config as a marked block in a class of the team's: where it is
// written, that nothing else in the file changes, that edits inside it are
// read back like the setup file's, and that changing the choice moves it.
import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";
import { checkReadBack, useReadBackStore } from "./readBack";
import { ExternalEditsError, previewRobotProject, writeRobotProject } from "./projectSync";
import { writeCodeFileNow } from "./codeProject";
import { workspaceRobotFiles } from "./workspaceFiles";
import { codeFiles } from "./codeFiles";
import { setHome } from "./destinationEdits";
import { configureCalls, configureSnippet, setupReference } from "./configureCall";
import { scanConfigure, connection } from "./configureScan";
import { connectionCheck } from "./ConnectDrivetrain";
import { SETUP_BLOCK_NOTE } from "./projectFiles";
import { blockRegions, blockText, configHolder, configRegions, existingMembers, wrapMembers } from "./setupBlock";
import { hasMarkedSetup } from "./oldSetup";
import { placement } from "./where";
import { useCodeActivity } from "./codeActivity";
import { useImportStore } from "./importEvents";
import { useSettingsStore } from "../settings/settingsStore";
import { DEFAULT_ROBOT, useRobotStore } from "../robot/robotStore";
import { useCodeSyncStore } from "../sync/syncStore";
import { useBindingsStore } from "../bindings/bindingsStore";
import { useEditorStore } from "../paths/pathEditorStore";
import { useAutoEditorStore } from "../autos/autoEditorStore";
import { useProjectStore } from "../../workspace/projectStore";
import { setWorkspaceActivity } from "../../workspace/activity";
import { ownFileDestinations } from "../../test/destinations";

type Lang = "java" | "python" | "cpp";
const disk = new Map<string, string>();
const backups: string[] = [];
const bridge = vi.fn(async (command: string, args: Record<string, string>) => {
  if (command === "list_code_files") return [...disk.keys()];
  if (command === "read_code_file") {
    if (!disk.has(args.path)) throw new Error("missing");
    return disk.get(args.path);
  }
  if (command === "create_code_file" || command === "write_code_file") {
    if (command === "write_code_file") { expect(disk.get(args.path)).toBe(args.expectedContents); if (disk.get(args.path) !== args.contents) backups.push(args.path); }
    disk.set(args.path, args.contents);
    return { changed: true, backupPath: command === "write_code_file" ? `/backups/${args.path}` : null, backupId: null };
  }
  return undefined;
});

/** a class of the team's with its own code, which holds the configure call too. */
const TEAM: Record<Lang, { path: string; source: string; call: string }> = {
  java: { path: "frc/robot/subsystems/Drive.java", call: "Drive.CONFIG",
    source: "package frc.robot.subsystems;\n\nimport edu.wpi.first.wpilibj2.command.SubsystemBase;\n\npublic class Drive extends SubsystemBase {\n  private final Estimator estimator = new Estimator();\n\n  public Drive() {\n    Tempo.configure(this::getPose, this::resetPose, this::getSpeeds, this::run, Drive.CONFIG, this);\n  }\n\n  public Pose2d getPose() { return estimator.pose(); }\n}\n" },
  python: { path: "subsystems/drive.py", call: "CONFIG",
    source: "import commands2\n\n\nclass Drive(commands2.Subsystem):\n    def __init__(self):\n        self.estimator = Estimator()\n        Tempo.configure(self.get_pose, self.reset_pose, self.get_speeds, self.run, CONFIG, self)\n\n    def get_pose(self):\n        return self.estimator.pose()\n" },
  cpp: { path: "subsystems/Drive.h", call: "Drive::kConfig",
    source: "#pragma once\n\n#include <frc2/command/SubsystemBase.h>\n\nclass Drive : public frc2::SubsystemBase {\n public:\n  Drive();\n  frc::Pose2d GetPose() const;\n\n private:\n  Estimator m_estimator;\n};\n" },
};
/** Homes the config of the current language as a block in the class file at `path`, or (null) in a setup file of its own. */
const setConfigFile = (path: string | null) => setHome("setup",
  path ? { path, kind: "block" } : ownFileDestinations()[useSettingsStore.getState().defaultLang].homes.setup!);
const setupFile = () => workspaceRobotFiles().files.find((file) => file.id === "setup")!;
const robot = () => useRobotStore.getState().config;
const status = () => useReadBackStore.getState().status.config;
const massText = (lang: Lang, kilograms: number | string) => lang === "java" ? `.withMass(${kilograms})` : `.with_mass(${kilograms})`;
/** a mass call holding a second `TempoConfig`: read-back takes one chain per config, so it can't read this edit. */
const unreadableMass = (lang: Lang) => lang === "java" ? ".withMass(new TempoConfig().mass())" : lang === "python" ? ".with_mass(TempoConfig().mass())" : ".with_mass(tempo::TempoConfig{}.mass())";
const edit = (path: string, from: string, to: string) => { expect(disk.get(path)).toContain(from); disk.set(path, disk.get(path)!.replace(from, to)); };
/** the file with Tempo's two marked blocks cut out: what must stay as the team wrote it. */
const outside = (text: string) => text.replace(/[ \t]*(?:\/\/|#) tempo:begin (config(?:-imports)?)\n[\s\S]*?(?:\/\/|#) tempo:end \1\n/g, "").replace(/\n+$/, "\n");
async function card() {
  const previews = new Map((await previewRobotProject(workspaceRobotFiles().files)).map((preview) => [preview.id, preview]));
  const sync = useCodeSyncStore.getState();
  return codeFiles({ desktop: true, root: "/robot", lang: useSettingsStore.getState().defaultLang, generated: workspaceRobotFiles().files, pieces: workspaceRobotFiles().pieces, generationError: null, previews,
    master: sync.master, live: sync.live, status: sync.status, pending: sync.pending, statusText: (entry) => String(entry.message), readBack: useReadBackStore.getState().status,
    removed: null, forgettable: () => false, deploy: null, constants: [], bindings: null, paths: {}, autos: {} }).find((file) => file.id === "setup")!;
}

beforeEach(() => {
  localStorage.clear(); disk.clear(); backups.length = 0; bridge.mockClear();
  vi.stubGlobal("__TAURI__", { core: { invoke: bridge } });
  setWorkspaceActivity("workspace");
  useSettingsStore.setState({ ...useSettingsStore.getInitialState(), codebaseDir: "/robot" }, true);
  useRobotStore.setState({ config: { ...structuredClone(DEFAULT_ROBOT), mass: "62 kg" } });
  useBindingsStore.setState(useBindingsStore.getInitialState(), true);
  useEditorStore.setState(useEditorStore.getInitialState(), true);
  useAutoEditorStore.setState(useAutoEditorStore.getInitialState(), true);
  useCodeSyncStore.setState({ master: true, live: {}, status: {}, pending: {}, notices: [] });
  useReadBackStore.setState({ status: {}, removed: null });
  useImportStore.setState({ events: {}, toast: null, toastResult: null, askAgain: {} });
  useCodeActivity.setState({ entries: [] });
  useProjectStore.setState({ paths: {}, autos: {} });
});
afterEach(() => { vi.unstubAllGlobals(); setWorkspaceActivity("workspace"); });

describe.each(["java", "python", "cpp"] as const)("%s config in a class of the team's", (lang: Lang) => {
  const team = TEAM[lang];
  beforeEach(async () => {
    useSettingsStore.getState().update({ defaultLang: lang });
    disk.set(team.path, team.source);
    setConfigFile(team.path);
    await writeRobotProject([setupFile()]);
  });

  it("writes one marked block holding only the config, as a member of the class, and touches nothing else", () => {
    const written = disk.get(team.path)!;
    expect(outside(written)).toBe(team.source);
    expect([...disk.keys()]).toEqual([team.path]);
    const { config, imports } = configRegions(written, lang);
    const block = blockText(config!);
    expect(block.split("\n")[0]).toBe(`${lang === "python" ? "#" : "//"} ${SETUP_BLOCK_NOTE}`);
    expect(block).toContain(lang === "java" ? "public static final TempoConfig CONFIG = new TempoConfig()" : lang === "python" ? "CONFIG = (TempoConfig()" : "public:\ninline static const tempo::TempoConfig kConfig = tempo::TempoConfig{}");
    expect(block).toContain(massText(lang, 62));
    expect(block).not.toMatch(/(?:Tempo\.|wpi::)configure\(/);
    expect(imports!.body).toContain(lang === "java" ? "import com.tempo.config.TempoConfig;" : lang === "python" ? "from tempo import (" : "#include <tempo/TempoConfig.h>");
    // a member of the class: inside its braces, after its own members; Python's is a constant of the module, after the class.
    const at = written.indexOf("tempo:begin config\n");
    if (lang === "python") expect(written.slice(0, at)).toContain("return self.estimator.pose()");
    else {
      expect(written.slice(at)).toMatch(lang === "java" ? /tempo:end config\n\}\n$/ : /tempo:end config\n\};\n$/);
      expect(written.slice(0, at)).toContain(lang === "java" ? "public Pose2d getPose()" : "Estimator m_estimator;");
    }
    // the new form is not taken for an old setup block.
    expect(hasMarkedSetup(written, lang)).toBe(false);
    expect(setupFile()).toMatchObject({ wholeFile: false, destination: { path: team.path, connected: true } });
  });

  it("names the config where it is in the call to copy, and finds a call that passes it", async () => {
    const destinations = useSettingsStore.getState().robotCode[lang];
    const snippet = configureSnippet(lang, "2026", destinations);
    expect(snippet.call).toContain(lang === "java" ? "    Drive.CONFIG," : lang === "python" ? "    drive.CONFIG," : "    Drive::kConfig,");
    expect(snippet.imports).toContain(lang === "java" ? "import frc.robot.subsystems.Drive;" : lang === "python" ? "from subsystems import drive" : '#include "subsystems/Drive.h"');
    const reference = setupReference(lang, destinations);
    if (lang !== "cpp") expect(configureCalls(disk.get(team.path)!, lang, reference)).toMatchObject([{ config: { kind: "gui" } }]);
    // the class file is scanned for the call, since the call may live beside the config.
    const reader = { list: async () => [...disk.keys()], read: async (_root: string, path: string) => disk.get(path)! };
    const facts = await scanConfigure("/robot", lang, destinations, reader);
    if (lang !== "cpp") expect(connection(facts)).toMatchObject({ state: "connected", call: { file: team.path.split("/").at(-1) } });
    // back in its own file, the same call passes something else.
    setConfigFile(null);
    const own = setupReference(lang, useSettingsStore.getState().robotCode[lang]);
    if (lang !== "cpp") expect(configureCalls(disk.get(team.path)!, lang, own)[0].config).toMatchObject({ kind: "other", written: team.call });
    expect(configureSnippet(lang, "2026", useSettingsStore.getState().robotCode[lang]).call).toContain(lang === "java" ? "TempoSetup.CONFIG," : lang === "python" ? "tempo_setup.CONFIG," : "TempoSetup::kConfig,");
  });

  it("reads an edit inside the block back into Robot and keeps it on the next write", async () => {
    edit(team.path, massText(lang, 62), massText(lang, 57.5));
    const edited = disk.get(team.path)!;
    await checkReadBack(["config"]);
    expect(status(), status()?.message).toMatchObject({ state: "imported" });
    expect(robot().mass).toBe("57.5 kg");
    await writeCodeFileNow(setupFile());
    expect(disk.get(team.path)).toBe(edited);
    useRobotStore.getState().setRobot({ obstacleMarginM: 0.2 });
    await writeCodeFileNow(setupFile());
    expect(disk.get(team.path)).toContain(massText(lang, 57.5));
    expect(outside(disk.get(team.path)!)).toBe(team.source);
  });

  it("ignores edits to the team's own code around the block", async () => {
    edit(team.path, lang === "python" ? "self.estimator = Estimator()" : lang === "java" ? "new Estimator()" : "Estimator m_estimator;", lang === "python" ? "self.estimator = Estimator(2)" : lang === "java" ? "new Estimator(2)" : "Estimator m_estimator{2};");
    const edited = disk.get(team.path)!;
    await checkReadBack(["config"]);
    expect(status() ?? null).toBeNull();
    useRobotStore.getState().setRobot({ mass: "64 kg" });
    await writeCodeFileNow(setupFile());
    expect(disk.get(team.path)).toContain(massText(lang, 64));
    expect(outside(disk.get(team.path)!)).toBe(outside(edited));
  });

  it("leaves an edit it cannot read as it is, asks, and writes nothing until a version is chosen", async () => {
    edit(team.path, massText(lang, 62), unreadableMass(lang));
    const edited = disk.get(team.path)!;
    await checkReadBack(["config"]);
    expect(status()).toMatchObject({ state: "blocked" });
    expect(status()!.message).toMatch(/exactly one TempoConfig chain/);
    await expect(writeRobotProject([setupFile()])).rejects.toBeInstanceOf(ExternalEditsError);
    await expect(writeCodeFileNow(setupFile())).rejects.toThrow(/exactly one TempoConfig chain/);
    expect(disk.get(team.path)).toBe(edited);
    const shown = await card();
    expect(shown).toMatchObject({ needs: true, chip: { text: "Needs you" } });
    expect(shown.card!.actions.map((action) => action.label)).toEqual(["Use Tempo's version", "Keep my code"]);
    backups.length = 0;
    await writeCodeFileNow(setupFile(), { overwrite: team.path });
    expect(backups).toEqual([team.path]);
    expect(disk.get(team.path)).toContain(massText(lang, 62));
    expect(outside(disk.get(team.path)!)).toBe(team.source);
  });

  it("keeps a call whose value it cannot read as written, through read-back and the next write", async () => {
    const kept = massText(lang, lang === "java" ? "robotMass()" : "robot_mass()");
    edit(team.path, massText(lang, 62), kept);
    await checkReadBack(["config"]);
    expect(status(), status()?.message).toMatchObject({ state: "imported" });
    expect(robot().mass).toBe("62 kg");
    useRobotStore.getState().setRobot({ obstacleMarginM: 0.2 });
    await writeCodeFileNow(setupFile());
    expect(disk.get(team.path)).toContain(kept);
    expect(disk.get(team.path)).not.toContain(massText(lang, 62));
    expect(outside(disk.get(team.path)!)).toBe(team.source);
  });

  it("asks when Robot and the block both changed, naming what differs", async () => {
    useRobotStore.getState().setRobot({ mass: "70 kg" });
    edit(team.path, massText(lang, 62), massText(lang, 75));
    const edited = disk.get(team.path)!;
    await checkReadBack(["config"]);
    expect(status()).toMatchObject({ state: "conflict", versions: true });
    expect(status()!.message).toContain("Robot mass 70 kg → 75 kg");
    await expect(writeCodeFileNow(setupFile())).rejects.toThrow(/changed in both/);
    expect(disk.get(team.path)).toBe(edited);
    expect((await card()).card!.actions.map((action) => action.label)).toEqual(["Use the file's version", "Use Tempo's version", "Always use my code", "Keep my code"]);
  });

  it("moves the config to its own file when the choice changes: the block comes out with a backup, and the card says so first", async () => {
    setConfigFile(null);
    const shown = await card();
    expect(shown.movesFrom).toMatchObject([{ path: team.path, kind: "block" }]);
    expect(shown.card).toMatchObject({ title: `The robot config moves here from ${team.path.split("/").at(-1)}` });
    expect(shown.card!.lines.map((line) => `${line.key ?? ""} ${line.text}`).join(" ")).toMatch(/keeps a backup.*change the fifth argument of your configure call/);
    expect(disk.get(team.path)).toContain("tempo:begin config");
    backups.length = 0;
    const result = await writeRobotProject([setupFile()]);
    expect(result.moved).toEqual({ removed: [team.path.split("/").at(-1)], left: [] });
    expect(disk.get(team.path)).toBe(team.source);
    expect(backups).toEqual([team.path]);
    const own = placement("setup", lang, useSettingsStore.getState().robotCode[lang])!.path;
    expect(disk.get(own)).toBe(setupFile().text);
    expect((await card()).movesFrom).toBeUndefined();
    // and back into the class: the setup file is left for the team to delete, and is no longer written.
    setConfigFile(team.path);
    expect((await card()).movesFrom).toMatchObject([{ path: own, kind: "file" }]);
    const back = await writeRobotProject([setupFile()]);
    expect(back.moved).toEqual({ removed: [], left: [own.split("/").at(-1)] });
    expect(disk.has(own)).toBe(true);
    expect(disk.get(team.path)).toContain("tempo:begin config");
  });
});

it("asks for the file that declares the class when a file has none, and says when the file is missing", async () => {
  disk.set("frc/robot/Notes.java", "// nothing here\n");
  setConfigFile("frc/robot/Notes.java");
  await expect(writeRobotProject([setupFile()])).rejects.toThrow("This file declares no class to hold the block.");
  setConfigFile("frc/robot/Missing.java");
  await expect(writeRobotProject([setupFile()])).rejects.toThrow("frc/robot/Missing.java does not exist in the robot folder.");
  expect(disk.get("frc/robot/Notes.java")).toBe("// nothing here\n");
});

describe("the config named where its class is declared", () => {
  const reader = { list: async () => [...disk.keys()], read: async (_root: string, path: string) => disk.get(path)! };
  const destinations = () => useSettingsStore.getState().robotCode[useSettingsStore.getState().defaultLang];

  it.each([
    ["a namespace", "namespace robot {\n\nclass Constants {\n public:\n  static constexpr double kLoop = 0.02;\n};\n\n}  // namespace robot\n", "robot::Constants"],
    ["nested namespaces", "namespace team::robot {\nnamespace detail {\nstruct Constants {\n  int loops;\n};\n}\n}\n", "team::robot::detail::Constants"],
    ["a class nested in another", "enum class Mode { kAuto, kTeleop };\ntemplate <class T> struct Holder;\nclass Robot {\n public:\n  class Constants {\n   public:\n    int loops;\n  };\n};\n", "Robot::Constants"],
    ["no namespace", "class Constants {\n public:\n  int loops;\n};\n", "Constants"],
  ])("names a C++ class in %s by its qualified name in the call to copy, the project row and the check", async (_name, declared, qualified) => {
    useSettingsStore.getState().update({ defaultLang: "cpp" });
    disk.set("Constants.h", `#pragma once\n\n${declared}`);
    setConfigFile("Constants.h");
    await writeRobotProject([setupFile()]);
    // the block is a member of that class.
    const written = disk.get("Constants.h")!;
expect(configHolder(written, "cpp", "Constants")).not.toBeNull();
    const snippet = configureSnippet("cpp", "2026", destinations());
    expect(snippet.call).toContain(`    ${qualified}::kConfig,\n`);
    expect(snippet.imports).toContain('#include "Constants.h"');
    expect(setupReference("cpp", destinations()).expression).toBe(`${qualified}::kConfig`);
    // a call that passes it is found, written out in full or from inside the namespace.
    disk.set("cpp/Drive.cpp", `Drive::Drive() {\n  tempo::wpi::configure([this] { return GetPose(); }, [this](auto pose) { Reset(pose); }, [this] { return Speeds(); }, [this](auto speeds) { Run(speeds); }, ${qualified}::kConfig, {this});\n}\n`);
    const facts = await scanConfigure("/robot", "cpp", destinations(), reader);
    expect(connection(facts)).toMatchObject({ state: "connected" });
    expect(connectionCheck(facts, "cpp")).toMatchObject({ state: "connected", value: "Drive.cpp, line 2" });
    disk.set("cpp/Drive.cpp", disk.get("cpp/Drive.cpp")!.replace(`${qualified}::kConfig`, "Other::kConfig"));
    expect(connectionCheck(await scanConfigure("/robot", "cpp", destinations(), reader), "cpp")).toMatchObject({ state: "other", fix: `Change the fifth argument to ${qualified}::kConfig.` });
  });

  it("reads the class a block goes into with the scopes around it", () => {
    expect(configHolder("namespace a::b {\nnamespace {\nclass Outer {\n  struct Constants {\n  };\n};\n}\n}\n", "cpp", "Constants")).toEqual({ scope: ["a", "b"], classes: ["Outer", "Constants"] });
    expect(configHolder("// namespace gone {\nclass Other {};\nclass Constants {\n};\n", "cpp", "Constants")).toEqual({ scope: [], classes: ["Constants"] });
    expect(configHolder("package frc.robot;\nclass Constants {\n  static class Inner {\n  }\n}\n", "java", "Inner")).toEqual({ scope: ["frc", "robot"], classes: ["Constants", "Inner"] });
    expect(configHolder("x = 1\n", "python")).toBeNull();
    expect(configHolder("// no class\n", "java", "Constants")).toBeNull();
  });

  it("names a C++ class by its qualified name from a scan alone, before anything is written", async () => {
    useSettingsStore.getState().update({ defaultLang: "cpp" });
    disk.set("Constants.h", "#pragma once\nnamespace robot {\nclass Constants {\n};\n}\n");
    setConfigFile("Constants.h");
    await scanConfigure("/robot", "cpp", destinations(), reader);
    expect(configureSnippet("cpp", "2026", destinations()).call).toContain("    robot::Constants::kConfig,\n");
    expect(destinations().homes.setup?.holder).toEqual({ scope: ["robot"], classes: ["Constants"] });
    // another project's class of the same file name is not this one's: the home forgets what this project's file declared.
    useSettingsStore.getState().update({ codebaseDir: "/other" });
    expect(destinations().homes.setup).toEqual({ path: "Constants.h", kind: "block" });
    expect(configureSnippet("cpp", "2026", destinations()).call).toContain("    Constants::kConfig,\n");
  });

  it.each([
    ["a file in a subpackage", "frc/robot/subsystems/drive/Drive.java", "package frc.robot.subsystems.drive;\n\npublic class Drive {\n}\n", "Drive.CONFIG", "import frc.robot.subsystems.drive.Drive;"],
    ["a class that holds nested classes", "frc/robot/Constants.java", "package frc.robot;\n\npublic final class Constants {\n  public static final class DriveConstants {\n    public static final double LOOP = 0.02;\n  }\n}\n", "Constants.CONFIG", "import frc.robot.Constants;"],
    ["a file whose first class is not named for it", "frc/robot/Wiring.java", "package frc.robot;\n\nfinal class Ports {\n  static final class Drive {\n  }\n}\n", "Ports.CONFIG", "import frc.robot.Ports;"],
    ["a code folder below the source root", "Constants.java", "package frc.robot;\n\npublic final class Constants {\n}\n", "Constants.CONFIG", "import frc.robot.Constants;"],
    ["the default package", "Constants.java", "public final class Constants {\n}\n", "Constants.CONFIG", null],
  ])("names a Java class in %s by the package and class its file declares", async (_name, path, source, expression, imports) => {
    disk.set(path, source);
    setConfigFile(path);
    await writeRobotProject([setupFile()]);
    const snippet = configureSnippet("java", "2026", destinations());
    expect(snippet.call).toContain(`    ${expression},\n`);
    expect(snippet.imports).toBe(["import com.tempo.Tempo;", imports].filter(Boolean).join("\n"));
    // the block is a member of the class the call names.
    const written = disk.get(path)!;
    const holder = expression.split(".")[0];
    expect(written).toMatch(new RegExp(`class ${holder} \\{[\\s\\S]*tempo:end config\\n\\}\\n$`));
    disk.set("Drive2.java", `class Drive2 { Drive2() { Tempo.configure(this::a, this::b, this::c, this::d, ${expression}, this); } }`);
    expect(connectionCheck(await scanConfigure("/robot", "java", destinations(), reader), "java")).toMatchObject({ state: "connected", value: "Drive2.java, line 1" });
  });

  it.each([
    ["a module in a package", "subsystems/drive/constants.py", "constants.CONFIG", "from subsystems.drive import constants"],
    ["a module beside robot.py", "constants.py", "constants.CONFIG", "import constants"],
  ])("names a Python config by its module path for %s", async (_name, path, expression, imports) => {
    useSettingsStore.getState().update({ defaultLang: "python" });
    disk.set(path, "LOOP = 0.02\n");
    setConfigFile(path);
    await writeRobotProject([setupFile()]);
    const snippet = configureSnippet("python", "2026", destinations());
    expect(snippet.call).toContain(`    ${expression},\n`);
    expect(snippet.imports).toBe(`from tempo import Tempo\n${imports}`);
  });
});

describe("a config block in a file that gives a generated name a meaning of its own", () => {
  const block = (path: string) => blockText(configRegions(disk.get(path)!, useSettingsStore.getState().defaultLang).config!);
  const importsOf = (path: string) => configRegions(disk.get(path)!, useSettingsStore.getState().defaultLang).imports!.body;
  /** writes the block, checks a second write changes nothing, and that the block reads back as unchanged. */
  async function settle(path: string) {
    await writeRobotProject([setupFile()]);
    const written = disk.get(path)!;
    expect((await previewRobotProject([setupFile()]))[0]).not.toMatchObject({ edited: true });
    await writeRobotProject([setupFile()]);
    expect(disk.get(path)).toBe(written);
    await checkReadBack(["config"]);
    expect(status() ?? null, status()?.message).toBeNull();
  }
  /** an edit inside the block is imported, and the next write keeps both the edit and the names as written. */
  async function editsReadBack(path: string, lang: Lang) {
    edit(path, massText(lang, 62), massText(lang, 57.5));
    await checkReadBack(["config"]);
    expect(status(), status()?.message).toMatchObject({ state: "imported" });
    expect(robot().mass).toBe("57.5 kg");
    const edited = disk.get(path)!;
    await writeCodeFileNow(setupFile());
    expect(disk.get(path)).toBe(edited);
  }

  it.each([
    ["an import of a team type", "import frc.robot.geometry.Translation2d;\n", "  private final Translation2d corner = new Translation2d(1);\n", "new edu.wpi.first.math.geometry.Translation2d(0.279, 0.279)", "Translation2d"],
    ["a nested class", "", "  public static final class DCMotor {\n  }\n", "edu.wpi.first.math.system.plant.DCMotor.getKrakenX60Foc(1)", "DCMotor"],
    ["a class of its package, used without an import", "", "  private final Translation2d corner = Translation2d.origin();\n", "new edu.wpi.first.math.geometry.Translation2d(0.279, 0.279)", "Translation2d"],
    ["a wildcard import that brings a team type", "import frc.robot.geometry.*;\n", "  private final Translation2d corner = new Translation2d(1);\n", "new edu.wpi.first.math.geometry.Translation2d(0.279, 0.279)", "Translation2d"],
    ["a field named for a unit", "", "  public static final double Degrees = 2.2;\n", ".withTolerance(0.03, edu.wpi.first.units.Units.Degrees.of(2))", "Degrees"],
    ["a class named for a Tempo type", "", "  static class TempoConfig {\n  }\n", "public static final com.tempo.config.TempoConfig CONFIG = new com.tempo.config.TempoConfig()", "TempoConfig"],
  ])("names the generated Java type in full beside %s, and leaves its import out", async (_name, imports, member, written, name) => {
    const path = "frc/robot/Constants.java";
    const source = `package frc.robot;\n\n${imports}\npublic final class Constants {\n${member}}\n`;
    disk.set(path, source);
    setConfigFile(path);
    // the only unit a config writes is the angle of a stated tolerance.
    if (name === "Degrees") useRobotStore.getState().setRobot({ tuning: { toleranceM: 0.03, toleranceRad: Math.PI / 90 } });
    await settle(path);
    expect(block(path)).toContain(written);
    // no bare use of the name is left in the block, and the file's own code and imports are as they were.
    expect(block(path).replace(/[\w.]+\.(?=[A-Z])/g, (qualifier) => qualifier.startsWith("com.") || qualifier.startsWith("edu.") ? "" : qualifier)).toContain(name);
    expect(block(path)).not.toMatch(new RegExp(`(?<![\\w.])${name}\\b`));
    expect(importsOf(path)).not.toMatch(new RegExp(`\\.${name};`));
    expect(outside(disk.get(path)!)).toBe(source);
    await editsReadBack(path, "java");
    expect(block(path)).toContain(written);
  });

  it("keeps the short Java names and their imports in a file that uses none of them", async () => {
    const path = "frc/robot/Constants.java";
    disk.set(path, "package frc.robot;\n\nimport edu.wpi.first.math.geometry.Translation2d;\n\npublic final class Constants {\n  static final Translation2d ORIGIN = new Translation2d(0, 0);\n}\n");
    setConfigFile(path);
    await settle(path);
    expect(block(path)).toContain("new Translation2d(0.279, 0.279)");
    expect(block(path)).not.toMatch(/edu\.wpi|com\.tempo/);
    // the import the file already makes is not made twice.
    expect(disk.get(path)!.match(/import edu\.wpi\.first\.math\.geometry\.Translation2d;/g)).toHaveLength(1);
    expect(importsOf(path)).toContain("import com.tempo.config.TempoConfig;");
  });

  it("imports a Python name under an alias where the module binds it itself", async () => {
    useSettingsStore.getState().update({ defaultLang: "python" });
    const path = "constants.py";
    const source = "from mylib.motors import DCMotor\n\n\nclass SwerveModules:\n    COUNT = 4\n\n\nSHOOTER = DCMotor(2)\n";
    disk.set(path, source);
    setConfigFile(path);
    await settle(path);
    expect(importsOf(path)).toContain("from wpimath.system.plant import DCMotor as _tempo_DCMotor");
    expect(importsOf(path)).toContain("from tempo import SwerveModules as _tempo_SwerveModules");
    expect(importsOf(path)).toMatch(/from tempo import \(\n\s+TempoConfig,/);
    expect(importsOf(path)).not.toMatch(/^\s+SwerveModules[,)]/m);
    for (const named of ["_tempo_SwerveModules.SDS.MK4i(", "_tempo_SwerveModules.SdsMk4iGear.L3,", "_tempo_DCMotor.krakenX60FOC(1),"]) expect(block(path)).toContain(named);
    expect(block(path)).toContain("CONFIG = (TempoConfig()");
    expect(block(path)).not.toMatch(/(?<![\w.])(?:DCMotor|SwerveModules)\b/);
    expect(outside(disk.get(path)!)).toBe(source);
    await editsReadBack(path, "python");
  });

  it("names the C++ library namespace from the global one where the file declares a tempo of its own", async () => {
    useSettingsStore.getState().update({ defaultLang: "cpp" });
    const path = "Constants.h";
    const source = "#pragma once\n\nnamespace robot {\nnamespace tempo {\ninline constexpr double kBeatsPerMinute = 120;\n}\n\nclass Constants {\n public:\n  static constexpr double kLoop = 0.02;\n};\n}  // namespace robot\n";
    disk.set(path, source);
    setConfigFile(path);
    await settle(path);
    expect(block(path)).toContain("inline static const ::tempo::TempoConfig kConfig = ::tempo::TempoConfig{}");
    expect(block(path)).toContain(".with_module(::tempo::SwerveModules::SDS::MK4i(");
    expect(block(path)).not.toMatch(/(?<!::)\btempo::/);
    expect(outside(disk.get(path)!)).toBe(source);
    await editsReadBack(path, "cpp");
    // a file with no tempo of its own keeps the short form.
    disk.set("Other.h", "#pragma once\n\nusing namespace tempo;\n\nclass Other {\n};\n");
    setConfigFile("Other.h");
    await writeRobotProject([setupFile()]);
    expect(block("Other.h")).toContain("inline static const tempo::TempoConfig kConfig = tempo::TempoConfig{}");
    expect(block("Other.h")).not.toContain("::tempo::");
  });
});

describe("code a file holds outside Tempo's markers under a block's names", () => {
  const header = (members: string) => `#pragma once\n\nnamespace team {\nstruct Constants {\n${members}};\n}\n`;

  it("finds a C++ kConfig member after its access label, and wraps it without the label", () => {
    const source = header("  static constexpr double kGain = 2.0;\n public:\n  inline static const tempo::TempoConfig kConfig = tempo::TempoConfig{}\n      .with_mass(54)\n      .with_frame(0.66, 0.66);\n");
    const found = existingMembers(source, "cpp", "config");
    expect(found).toEqual({ names: ["kConfig"], lines: { first: 6, last: 8 } });
    const wrapped = wrapMembers(source, "cpp", "config", found!.lines!);
    expect(blockText(blockRegions(wrapped, "cpp", "config").block!)).toBe("inline static const tempo::TempoConfig kConfig = tempo::TempoConfig{}\n    .with_mass(54)\n    .with_frame(0.66, 0.66);");
    expect(wrapped.split("\n").filter((line) => !/tempo:(?:begin|end) /.test(line)).join("\n")).toBe(source);
    // a member that shares its line with the label, or with other code, is found and can't be wrapped.
    expect(existingMembers(header(" public: inline static const tempo::TempoConfig kConfig = Make();\n"), "cpp", "config")).toEqual({ names: ["kConfig"] });
    expect(existingMembers(header("  inline static const tempo::TempoConfig kConfig = Make(); int other;\n"), "cpp", "config")).toEqual({ names: ["kConfig"] });
    // a declaration alone is the member too; a use, a comment and a function of that name are not.
    expect(existingMembers(header("  static const tempo::TempoConfig kConfig;\n"), "cpp", "config")).toEqual({ names: ["kConfig"], lines: { first: 4, last: 4 } });
    expect(existingMembers(header("  // static const tempo::TempoConfig kConfig = Make();\n  int a = Other::kConfig;\n  static int kConfig(int scale);\n"), "cpp", "config")).toBeNull();
  });

  it("finds a C++ kConfig defined outside its class, which can't be wrapped, with or without its declaration", () => {
    const outside = "inline const tempo::TempoConfig team::Constants::kConfig = Make();\n";
    // below the class in a header: the declaration and the definition are one name declared twice.
    expect(existingMembers(`${header("  static const tempo::TempoConfig kConfig;\n")}\n${outside}`, "cpp", "config")).toEqual({ names: ["kConfig"] });
    // in a source file, with the class declared elsewhere.
    expect(existingMembers(`#include "Constants.h"\n\n${outside.replace("inline ", "")}`, "cpp", "config")).toEqual({ names: ["kConfig"] });
    expect(existingMembers("const tempo::TempoConfig Constants::kConfig{\n    Make()};\n", "cpp", "config")).toEqual({ names: ["kConfig"] });
    // a use, another class's function of that name and a definition in a comment are not it.
    expect(existingMembers("void Robot::Init() {\n  auto config = Constants::kConfig;\n  if (Ready(Constants::kConfig)) {\n  }\n}\nint Constants::kConfig(int scale) {\n  return scale;\n}\n// const tempo::TempoConfig Constants::kConfig = Make();\n", "cpp", "config")).toBeNull();
    // inside Tempo's own block it is Tempo's.
    expect(existingMembers("// tempo:begin config\nconst tempo::TempoConfig Constants::kConfig = Make();\n// tempo:end config\n", "cpp", "config")).toBeNull();
  });

  it("finds waypoint constants as one run, and not when other members stand between them or a name repeats", () => {
    const fields = (between: string) => `class Field {\n    static final Pose2d HUB = new Pose2d(1, 2, new Rotation2d(0)); // scoring\n${between}    static final Pose2d DEPOT = new Pose2d(3, 4, new Rotation2d(0));\n\n    int other;\n}\n`;
    expect(existingMembers(fields("    // the far one\n"), "java", "poses", ["HUB", "DEPOT", "ABSENT"])).toEqual({ names: ["HUB", "DEPOT"], lines: { first: 1, last: 3 } });
    expect(existingMembers(fields("    int between;\n"), "java", "poses", ["HUB", "DEPOT"])).toEqual({ names: ["HUB", "DEPOT"] });
    expect(existingMembers(fields(""), "java", "poses", ["OTHER"])).toBeNull();
    expect(existingMembers("class A {\n    int HUB = 1;\n}\nclass B {\n    int HUB = 2;\n}\n", "java", "poses", ["HUB"])).toEqual({ names: ["HUB"] });
    // a local of a method and a constant inside one of Tempo's blocks are not members to take over.
    expect(existingMembers("class A {\n    void run() {\n        int HUB = 1;\n    }\n    // tempo:begin poses\n    int HUB = 2;\n    // tempo:end poses\n}\n", "java", "poses", ["HUB"])).toBeNull();
  });

  it("finds a Python module's CONFIG over all its lines, past a decorated function, and constants at module level only", () => {
    const source = "import wpilib\n\n@cache\ndef make():\n    return 1\n\n\nCONFIG = (TempoConfig()\n    .with_mass(54)\n    .with_frame(0.66, 0.66))\n\n\nclass Robot:\n    HUB = 1\n    CONFIG = None\n\n    def config(self):\n        return None\n\n\nHUB = Pose2d(1, 2, Rotation2d(0))\n";
    expect(existingMembers(source, "python", "config")).toEqual({ names: ["CONFIG"], lines: { first: 7, last: 9 } });
    expect(existingMembers(source, "python", "poses", ["HUB"])).toEqual({ names: ["HUB"], lines: { first: 20, last: 20 } });
    expect(existingMembers("CONFIG = make()\n", "python", "config")).toEqual({ names: ["CONFIG"], lines: { first: 0, last: 0 } });
    expect(existingMembers("CONFIG: TempoConfig = make()\n", "python", "config")).toEqual({ names: ["CONFIG"], lines: { first: 0, last: 0 } });
    expect(existingMembers("if CONFIG == 1:\n    pass\n", "python", "config")).toBeNull();
    expect(existingMembers("@cache\ndef CONFIG():\n    return make()\n", "python", "config")).toBeNull();
  });
});
