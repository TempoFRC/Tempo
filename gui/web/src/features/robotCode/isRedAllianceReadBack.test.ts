// The alliance field beside the team's configure call: the call is read from the
// project and shown to copy, and no write of Tempo's changes it.
import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";
import { checkReadBack, useReadBackStore } from "./readBack";
import { writeRobotProject } from "./projectSync";
import { writeCodeFileNow } from "./codeProject";
import { workspaceRobotFiles } from "./workspaceFiles";
import { setHome } from "./destinationEdits";
import { allianceCheck, configureSnippet } from "./configureCall";
import { callDiffers, projectCall } from "./configureScan";
import { refreshProjectFacts, useProjectFactsStore } from "./projectFacts";
import { blockText, configRegions } from "./setupBlock";
import { useCodeActivity } from "./codeActivity";
import { useImportStore } from "./importEvents";
import { useSettingsStore } from "../settings/settingsStore";
import { DEFAULT_ROBOT, useRobotStore, type RobotConfig } from "../robot/robotStore";
import { useCodeSyncStore } from "../sync/syncStore";
import { useBindingsStore } from "../bindings/bindingsStore";
import { useEditorStore } from "../paths/pathEditorStore";
import { useAutoEditorStore } from "../autos/autoEditorStore";
import { useProjectStore } from "../../workspace/projectStore";
import { setWorkspaceActivity } from "../../workspace/activity";
import { workspaceIsRedAlliance } from "../../workspace/workspace";
import { ownFileDestinations } from "../../test/destinations";

type Lang = "java" | "python" | "cpp";
const disk = new Map<string, string>();
const bridge = vi.fn(async (command: string, args: Record<string, string>) => {
  if (command === "list_code_files") return [...disk.keys()];
  if (command === "read_code_file") {
    if (!disk.has(args.path)) throw new Error("missing");
    return disk.get(args.path);
  }
  if (command === "create_code_file" || command === "write_code_file") {
    disk.set(args.path, args.contents);
    return { changed: true, backupPath: null, backupId: null };
  }
  return undefined;
});

/** a team class that holds the configure call, its subsystem written after the config. */
const TEAM: Record<Lang, { path: string; source: string; config: string; subsystem: string; own: string; other: string; second: string }> = {
  java: {
    path: "frc/robot/subsystems/Drive.java",
    source: "package frc.robot.subsystems;\n\nimport com.tempo.Tempo;\nimport edu.wpi.first.wpilibj2.command.SubsystemBase;\n\npublic class Drive extends SubsystemBase {\n  public Drive() {\n    Tempo.configure(this::getPose, this::resetPose, this::getSpeeds, this::drive, Drive.CONFIG, this);\n  }\n}\n",
    config: "Drive.CONFIG", subsystem: "this", own: "() -> true", other: "() -> false",
    second: "\nclass Spare { Spare() { Tempo.configure(a, b, c, d, Drive.CONFIG, () -> false, this); } }\n",
  },
  python: {
    path: "subsystems/drive.py",
    source: "import commands2\nfrom tempo import Tempo\n\n\nclass Drive(commands2.Subsystem):\n    def __init__(self):\n        Tempo.configure(self.get_pose, self.reset_pose, self.get_speeds, self.drive, CONFIG, self)\n",
    config: "CONFIG", subsystem: "self", own: "lambda: True", other: "lambda: False",
    second: "\n\nclass Spare:\n    def __init__(self):\n        Tempo.configure(a, b, c, d, CONFIG, lambda: False, self)\n",
  },
  cpp: {
    path: "subsystems/Drive.h",
    source: "#pragma once\n\n#include <frc2/command/SubsystemBase.h>\n#include <tempo/wpi/Setlist.h>\n\nclass Drive : public frc2::SubsystemBase {\n public:\n  Drive() {\n    tempo::wpi::configure([this] { return Pose(); }, [this](const frc::Pose2d& pose) { Reset(pose); }, [this] { return Speeds(); }, [this](const frc::ChassisSpeeds& speeds) { Run(speeds); }, Drive::kConfig, {this});\n  }\n};\n",
    config: "Drive::kConfig", subsystem: "{this}", own: "[] { return true; }", other: "[] { return false; }",
    second: "\nstruct Spare { Spare() { tempo::wpi::configure(a, b, c, d, Drive::kConfig, [] { return false; }, {this}); } };\n",
  },
};

/** a named callback, the import that declares it, and that import after a move. */
const FLIP: Record<Lang, { code: string; line: string; moved: string; anchor: string }> = {
  java: { code: "AllianceFlipUtil::shouldFlip", line: "import frc.robot.util.AllianceFlipUtil;", moved: "import frc.robot.flip.AllianceFlipUtil;", anchor: "import com.tempo.Tempo;" },
  python: { code: "AllianceFlipUtil.should_flip", line: "from util.flip import AllianceFlipUtil", moved: "from flip.util import AllianceFlipUtil", anchor: "import commands2" },
  cpp: { code: "AllianceFlipUtil::ShouldFlip", line: '#include "util/AllianceFlipUtil.h"', moved: '#include "flip/AllianceFlipUtil.h"', anchor: "#include <frc2/command/SubsystemBase.h>" },
};

/** how a call names the config in a setup file of its own. */
const OWN_CONFIG: Record<Lang, string> = { java: "TempoSetup.CONFIG", python: "tempo_setup.CONFIG", cpp: "TempoSetup::kConfig" };

const LANGS = ["java", "python", "cpp"] as const;
const setConfigFile = (path: string | null) => setHome("setup",
  path ? { path, kind: "block" } : ownFileDestinations()[useSettingsStore.getState().defaultLang].homes.setup!);
const setupFile = () => workspaceRobotFiles().files.find((file) => file.id === "setup")!;
const robot = () => useRobotStore.getState().config;
const massText = (lang: Lang, kilograms: number | string) => lang === "java" ? `.withMass(${kilograms})` : `.with_mass(${kilograms})`;
const edit = (path: string, from: string, to: string) => { expect(disk.get(path)).toContain(from); disk.set(path, disk.get(path)!.replace(from, to)); };
const setField = (patch: Partial<RobotConfig>) => useRobotStore.setState({ config: { ...robot(), ...patch } });
/** the call's arguments from the config on, as the file spells them. */
const tail = (lang: Lang, check?: string) => `${TEAM[lang].config}, ${check ? `${check}, ` : ""}${TEAM[lang].subsystem})`;
const read = () => refreshProjectFacts(true);
/** whether the line under the field shows now. */
const differs = () => {
  const configure = useProjectFactsStore.getState().facts?.configure;
  const call = configure ? projectCall(configure) : null;
  return !!call && callDiffers(robot(), call);
};

/** the robot as a saved workspace brings it back: the check passes through the file boundary. */
function reloadWorkspace() {
  const { isRedAlliance, isRedAllianceImports, isRedAllianceWithheld, isRedAllianceRead, ...rest } = robot();
  useRobotStore.setState({ config: { ...rest, ...workspaceIsRedAlliance(isRedAlliance, isRedAllianceImports, isRedAllianceWithheld, isRedAllianceRead) } as RobotConfig });
}

beforeEach(() => {
  localStorage.clear(); disk.clear(); bridge.mockClear();
  vi.stubGlobal("__TAURI__", { core: { invoke: bridge } });
  setWorkspaceActivity("workspace");
  useSettingsStore.setState({ ...useSettingsStore.getInitialState(), codebaseDir: "/robot" }, true);
  useRobotStore.setState({ config: { ...structuredClone(DEFAULT_ROBOT), mass: "62 kg" }, hydrated: true });
  useBindingsStore.setState(useBindingsStore.getInitialState(), true);
  useEditorStore.setState(useEditorStore.getInitialState(), true);
  useAutoEditorStore.setState(useAutoEditorStore.getInitialState(), true);
  useCodeSyncStore.setState({ master: true, live: {}, status: {}, pending: {}, notices: [] });
  useReadBackStore.setState({ status: {}, removed: null });
  useImportStore.setState({ events: {}, toast: null, toastResult: null, askAgain: {} });
  useCodeActivity.setState({ entries: [] });
  useProjectStore.setState({ paths: {}, autos: {} });
  useProjectFactsStore.setState({ facts: null, key: "", reading: false });
});
afterEach(() => { vi.unstubAllGlobals(); setWorkspaceActivity("workspace"); });

describe.each(LANGS)("the %s field beside the team's call", (lang: Lang) => {
  const flip = FLIP[lang];
  // the config in a setup file of its own, which the call names by its class or module.
  const team = { ...TEAM[lang], config: OWN_CONFIG[lang], source: TEAM[lang].source.replace(TEAM[lang].config, OWN_CONFIG[lang]),
    second: TEAM[lang].second.replace(TEAM[lang].config, OWN_CONFIG[lang]) };
  const arguments_ = (check?: string) => tail(lang, check).replace(TEAM[lang].config, team.config);
  const withCheck = (check: string) => team.source.replace(arguments_(), arguments_(check));
  const withImport = (source: string, line: string) => source.replace(flip.anchor, `${flip.anchor}\n${line}`);
  beforeEach(() => {
    useSettingsStore.getState().update({ defaultLang: lang });
    setConfigFile(null);
  });

  it("is never written into the call or its file, whatever the field holds", async () => {
    disk.set(team.path, team.source);
    setField({ isRedAlliance: flip.code, isRedAllianceImports: [flip.line] });
    await writeRobotProject([setupFile()]);
    await writeCodeFileNow(setupFile());
    expect(disk.get(team.path)).toBe(team.source);
    expect(setupFile().text).not.toContain(flip.code);
    expect(setupFile().text).not.toContain(flip.line);
  });

  it("reads the call's check and its import into an empty field", async () => {
    const source = withImport(withCheck(flip.code), flip.line);
    disk.set(team.path, source);
    await read();
    expect(robot()).toMatchObject({ isRedAlliance: flip.code, isRedAllianceImports: [flip.line] });
    expect(differs()).toBe(false);
    expect(disk.get(team.path)).toBe(source);
  });

  it("keeps an edit in the field through later reads, and says the call differs", async () => {
    disk.set(team.path, withCheck(team.own));
    await read();
    useRobotStore.getState().setRobot({ isRedAlliance: team.other });
    await read();
    await read();
    expect(robot().isRedAlliance).toBe(team.other);
    expect(differs()).toBe(true);
    expect(disk.get(team.path)).toBe(withCheck(team.own));
  });

  it("follows the call when its argument changes", async () => {
    disk.set(team.path, withCheck(team.own));
    await read();
    useRobotStore.getState().setRobot({ isRedAlliance: flip.code });
    disk.set(team.path, withCheck(team.other));
    await read();
    expect(robot().isRedAlliance).toBe(team.other);
    expect(differs()).toBe(false);
  });

  it("empties when the team takes the check out of the call", async () => {
    disk.set(team.path, withCheck(team.own));
    await read();
    disk.set(team.path, team.source);
    await read();
    expect(robot().isRedAlliance).toBeUndefined();
    expect(differs()).toBe(false);
  });

  it("doesn't read an emptied field as the team removing its check", async () => {
    disk.set(team.path, withCheck(team.own));
    await read();
    useRobotStore.getState().setRobot({ isRedAlliance: undefined, isRedAllianceImports: undefined });
    await read();
    expect(robot().isRedAlliance).toBeUndefined();
    expect(differs()).toBe(true);
    expect(disk.get(team.path)).toBe(withCheck(team.own));
  });

  it("keeps an emptied field through a workspace reload", async () => {
    disk.set(team.path, withCheck(team.own));
    await read();
    useRobotStore.getState().setRobot({ isRedAlliance: undefined, isRedAllianceImports: undefined });
    reloadWorkspace();
    await read();
    expect(robot().isRedAlliance).toBeUndefined();
    expect(differs()).toBe(true);
  });

  it("keeps what was typed before the first read", async () => {
    disk.set(team.path, withCheck(team.own));
    setField({ isRedAlliance: team.other });
    await read();
    expect(robot().isRedAlliance).toBe(team.other);
    expect(differs()).toBe(true);
  });

  it("clears the line once the copied call is in the file", async () => {
    disk.set(team.path, team.source);
    await read();
    useRobotStore.getState().setRobot({ isRedAlliance: team.own });
    await read();
    expect(differs()).toBe(true);
    disk.set(team.path, withCheck(team.own));
    await read();
    expect(robot().isRedAlliance).toBe(team.own);
    expect(differs()).toBe(false);
  });

  it("takes an edit of only the check's import", async () => {
    disk.set(team.path, withImport(withCheck(flip.code), flip.line));
    await read();
    edit(team.path, flip.line, flip.moved);
    await read();
    expect(robot().isRedAllianceImports).toEqual([flip.moved]);
  });

  it("takes a withheld check from the call", async () => {
    disk.set(team.path, withImport(withCheck(flip.code), flip.line));
    setField({ isRedAllianceWithheld: true, isRedAllianceRead: team.other });
    await read();
    expect(robot()).toMatchObject({ isRedAlliance: flip.code, isRedAllianceImports: [flip.line] });
    expect(robot().isRedAllianceWithheld).toBeUndefined();
  });

  it("stays withheld with no call in the project", async () => {
    disk.set(team.path, team.source.replace(/^.*configure\(.*\n/m, ""));
    setField({ isRedAllianceWithheld: true });
    await read();
    expect(robot().isRedAlliance).toBeUndefined();
    expect(robot().isRedAllianceWithheld).toBe(true);
    expect(differs()).toBe(false);
  });

  it("reads nothing when two calls pass Tempo's config", async () => {
    disk.set(team.path, `${withCheck(team.own)}${team.second}`);
    setField({ isRedAllianceWithheld: true });
    await read();
    expect(robot().isRedAlliance).toBeUndefined();
    expect(robot().isRedAllianceWithheld).toBe(true);
    expect(differs()).toBe(false);
  });

  it("reads nothing from a call that passes another config", async () => {
    disk.set(team.path, withCheck(team.own).replace(team.config, "practiceConfig"));
    await read();
    expect(robot().isRedAlliance).toBeUndefined();
    expect(differs()).toBe(false);
  });

  it("reads nothing with Read edits back off, and still says the call differs", async () => {
    disk.set(team.path, withCheck(team.own));
    useCodeSyncStore.setState({ live: { setup: { enabled: false, scope: "", readBack: false } } });
    await read();
    expect(robot().isRedAlliance).toBeUndefined();
    expect(differs()).toBe(true);
  });

  it("reads nothing before the robot is loaded", async () => {
    disk.set(team.path, withCheck(team.own));
    useRobotStore.setState({ hydrated: false });
    await read();
    expect(robot().isRedAlliance).toBeUndefined();
  });

  it("shows the field's check and import in the call to copy", () => {
    setField({ isRedAlliance: flip.code, isRedAllianceImports: [flip.line] });
    const settings = useSettingsStore.getState();
    const snippet = configureSnippet(lang, settings.wpilibYear, settings.robotCode[lang], undefined, allianceCheck(robot(), lang));
    expect(snippet.call).toContain(`    ${flip.code},\n`);
    expect(snippet.imports).toContain(flip.line);
  });

  it("drops a kept import the field's code no longer names from the call to copy", () => {
    setField({ isRedAlliance: team.own, isRedAllianceImports: [flip.line] });
    expect(allianceCheck(robot(), lang)).toEqual({ code: team.own, imports: [] });
  });
});

describe.each(LANGS)("a %s config block in the file with the call", (lang: Lang) => {
  const team = TEAM[lang], flip = FLIP[lang];
  beforeEach(() => {
    useSettingsStore.getState().update({ defaultLang: lang });
    disk.set(team.path, team.source.replace(tail(lang), tail(lang, team.own)));
    setConfigFile(team.path);
  });

  it("is written and read back with the call left as it is", async () => {
    await read();
    setField({ mass: "60 kg" });
    await writeRobotProject([setupFile()]);
    expect(disk.get(team.path)).toContain(tail(lang, team.own));
    edit(team.path, massText(lang, 60), massText(lang, 57.5));
    await checkReadBack(["config"]);
    expect(useReadBackStore.getState().status.config).toMatchObject({ state: "imported" });
    expect(robot()).toMatchObject({ mass: "57.5 kg", isRedAlliance: team.own });
    expect(disk.get(team.path)).toContain(tail(lang, team.own));
  });

  it("stays writable while the field's code can't go in a call", async () => {
    setField({ isRedAlliance: "isRed(", mass: "60 kg" });
    expect(setupFile().ready).toBe(true);
    await writeRobotProject([setupFile()]);
    expect(disk.get(team.path)).toContain(massText(lang, 60));
    expect(disk.get(team.path)).toContain(tail(lang, team.own));
  });

  it("keeps an import of the call's check that sits in Tempo's imports block", async () => {
    await writeRobotProject([setupFile()]);
    edit(team.path, tail(lang, team.own), tail(lang, flip.code));
    const block = configRegions(disk.get(team.path)!, lang).imports!;
    const line = disk.get(team.path)!.split("\n")[block.startLine];
    edit(team.path, line, `${line}\n${flip.line}`);
    await read();
    useRobotStore.getState().setRobot({ mass: "60 kg" });
    await checkReadBack(["config"]);
    await writeRobotProject([setupFile()], { overwrite: [team.path] });
    expect(blockText(configRegions(disk.get(team.path)!, lang).imports!)).toContain(flip.line);
  });
});

describe("a Python parenthesized import through a workspace reload", () => {
  const team = TEAM.python, wrapped = "from util.flip import (\n    AllianceFlipUtil,\n)";
  const source = team.source.replace("import commands2", `import commands2\n${wrapped}`).replace(tail("python"), tail("python", FLIP.python.code)).replace(team.config, OWN_CONFIG.python);
  beforeEach(() => {
    useSettingsStore.getState().update({ defaultLang: "python" });
    setConfigFile(null);
    disk.set(team.path, source);
  });

  it("is carried by the workspace", async () => {
    await read();
    expect(robot()).toMatchObject({ isRedAlliance: FLIP.python.code, isRedAllianceImports: [wrapped] });
    reloadWorkspace();
    expect(robot().isRedAllianceWithheld).toBeUndefined();
    expect(robot().isRedAllianceImports).toEqual([wrapped]);
  });

  it("is read from the file again when a comment inside it can't be carried", async () => {
    const noted = "from util.flip import (\n    AllianceFlipUtil,  # team helper\n)";
    disk.set(team.path, source.replace(wrapped, noted));
    await read();
    reloadWorkspace();
    expect(robot().isRedAllianceWithheld).toBe(true);
    await read();
    expect(robot()).toMatchObject({ isRedAlliance: FLIP.python.code, isRedAllianceImports: [noted] });
  });
});

describe("a call in a CRLF file", () => {
  it("reads its check and import without the carriage returns, and stays as it is", async () => {
    useSettingsStore.getState().update({ defaultLang: "python" });
    setConfigFile(null);
    const path = "robotcontainer.py";
    const source = "from util.flip import (\r\n    AllianceFlipUtil,\r\n)\r\nfrom tempo import Tempo\r\n\r\nTempo.configure(\r\n    a,\r\n    b,\r\n    c,\r\n    d,\r\n    tempo_setup.CONFIG,\r\n    AllianceFlipUtil.should_flip,\r\n)\r\n";
    disk.set(path, source);
    await read();
    expect(robot()).toMatchObject({ isRedAlliance: "AllianceFlipUtil.should_flip", isRedAllianceImports: ["from util.flip import (\n    AllianceFlipUtil,\n)"] });
    expect(disk.get(path)).toBe(source);
  });
});
