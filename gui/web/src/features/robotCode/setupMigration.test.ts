// The one migration of a setup block an older Tempo wrote into a team class:
// the block becomes the configure call alone and the config is written in the
// same class as a marked member, only once asked, with a backup of each file
// replaced.
import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";
import { migrateOldSetup, UnreadSetupError, withoutOldSetup } from "./setupMigration";
import { hasMarkedSetup, OldSetupError, trackedOldSetup, useSetupMigration } from "./oldSetup";
import { previewRobotProject, writeRobotProject } from "./projectSync";
import { workspaceRobotFiles } from "./workspaceFiles";
import { codeFiles } from "./codeFiles";
import { blockText, configRegions } from "./setupBlock";
import { configureCalls, setupReference } from "./configureCall";
import { readTracking, saveTracking, trackingKey } from "./writtenFiles";
import { useCodeActivity } from "./codeActivity";
import { useReadBackStore } from "./readBack";
import { trackPlainSource, type OwnedRange } from "../sync/plainSource";
import { discoverRobotConfig } from "../sync/configSource";
import { useSettingsStore } from "../settings/settingsStore";
import { DEFAULT_ROBOT, useRobotStore } from "../robot/robotStore";
import { useCodeSyncStore } from "../sync/syncStore";
import { setWorkspaceActivity } from "../../workspace/activity";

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
    if (command === "write_code_file") { expect(disk.get(args.path)).toBe(args.expectedContents); backups.push(args.path); }
    disk.set(args.path, args.contents);
    return { changed: true, backupPath: command === "write_code_file" ? `/backups/${args.path}` : null, backupId: null };
  }
  return undefined;
});

/** the block an older Tempo wrote: its imports, then the config parts and the configure call at the end of the constructor. */
const OLD: Record<Lang, { path: string; imports: string; block: string; before: string; after: string }> = {
  java: { path: "frc/robot/subsystems/Drive.java",
    imports: "import com.tempo.Tempo;\nimport com.tempo.config.TempoConfig;\nimport com.tempo.config.TempoSwerveConfig;\n",
    before: "package frc.robot.subsystems;\n\nimport edu.wpi.first.wpilibj2.command.SubsystemBase;\n",
    block: "    TempoSwerveConfig swerve = TempoSwerveConfig.modules(module).mass(.withMass(54));\n\n    Tempo.configure(\n        this::readPose,\n        this::zeroPose,\n        this::measuredSpeeds,\n        this::runVelocity,\n        TempoConfig.of(swerve, footprint),\n        this);\n",
    after: "" },
  python: { path: "subsystems/drive.py", imports: "from tempo import (\n    Tempo,\n    TempoConfig)\n", before: "import commands2\n",
    block: "        swerve = (\n            TempoSwerveConfig.modules(module)\n            .mass(54))\n\n        Tempo.configure(\n            self.read_pose,\n            self.zero_pose,\n            self.measured_speeds,\n            self.run_velocity,\n            TempoConfig.of(swerve, footprint),\n            self)\n",
    after: "" },
  cpp: { path: "subsystems/Drive.cpp", imports: "#include <tempo/TempoConfig.h>\n#include <tempo/wpi/Setlist.h>\n", before: "",
    block: "  auto swerve = tempo::TempoSwerveConfig::modules(module).mass(54);\n\n  tempo::wpi::configure(\n      [this] {\n          return this->ReadPose();\n      },\n      [this](const tempo::wpilib::Pose2d& pose) {\n          this->ZeroPose(pose);\n      },\n      [this] {\n          return this->MeasuredSpeeds();\n      },\n      [this](const tempo::wpilib::ChassisSpeeds& speeds) {\n          this->RunVelocity(speeds);\n      },\n      tempo::TempoConfig::of({swerve, footprint}),\n      {this});\n",
    after: "" },
};
const classOf = (lang: Lang, body: string) => lang === "java" ? `\npublic class Drive extends SubsystemBase {\n  public Drive() {\n    estimator = makeEstimator();\n${body}  }\n\n  public Pose2d readPose() { return pose; }\n}\n`
  : lang === "python" ? `\n\nclass Drive(commands2.Subsystem):\n    def __init__(self):\n        self.estimator = make_estimator()\n${body}\n    def read_pose(self):\n        return self.pose\n`
    : `#include "subsystems/Drive.h"\n\nDrive::Drive() {\n  estimator = MakeEstimator();\n${body}}\n`;

/** the class each language's file declares around the config block, as its home stores it; a Python block is in no class. */
const HOLDER: Record<Lang, { scope: string[]; classes: string[] } | undefined> = {
  java: { scope: ["frc", "robot", "subsystems"], classes: ["Drive"] }, python: undefined, cpp: { scope: [], classes: ["Drive"] },
};
/** the header that declares the C++ class the old block's source file defines. */
const HEADER = "subsystems/Drive.h", HEADER_SOURCE = "#pragma once\n\nclass Drive {\n public:\n  Drive();\n};\n";

/** a team file holding `block` and Tempo's imports, with the slices Tempo tracked for them. */
function tracked(lang: Lang, block = OLD[lang].block) {
  const old = OLD[lang];
  const source = `${old.before}${old.imports}${classOf(lang, block)}`;
  const at = (text: string) => ({ start: source.indexOf(text), end: source.indexOf(text) + text.length });
  const ranges: OwnedRange[] = [{ id: "config-imports", ...at(old.imports), indent: "", newline: "\n" },
    { id: "config", ...at(block), indent: /^[ \t]*/.exec(block)![0], newline: "\n" }];
  return { source, slices: trackPlainSource(source, lang, ranges).slices };
}

beforeEach(() => {
  localStorage.clear(); disk.clear(); backups.length = 0; bridge.mockClear();
  vi.stubGlobal("__TAURI__", { core: { invoke: bridge } });
  setWorkspaceActivity("workspace");
  useSettingsStore.setState({ ...useSettingsStore.getInitialState(), codebaseDir: "/robot" }, true);
  useRobotStore.setState({ config: structuredClone(DEFAULT_ROBOT) });
  useCodeSyncStore.setState({ master: true, live: {}, status: {}, pending: {}, notices: [] });
  useReadBackStore.setState({ status: {}, removed: null });
  useCodeActivity.setState({ entries: [] });
  useSetupMigration.setState({ unread: null });
});
afterEach(() => { vi.unstubAllGlobals(); setWorkspaceActivity("workspace"); });

describe.each(["java", "python", "cpp"] as const)("%s old setup block", (lang) => {
  beforeEach(() => useSettingsStore.getState().update({ defaultLang: lang }));

  it("becomes the call alone, with the drivetrain arguments it had and the setup file's config", () => {
    const { source, slices } = tracked(lang);
    const migrated = withoutOldSetup(source, lang, slices, null)!;
    const reference = setupReference(lang, useSettingsStore.getState().robotCode[lang]);
    expect(configureCalls(migrated, lang, reference)).toMatchObject([{ config: { kind: "gui" } }]);
    expect(migrated).toContain(lang === "java" ? "    Tempo.configure(\n        this::readPose,\n        this::zeroPose,\n        this::measuredSpeeds,\n        this::runVelocity,\n        TempoSetup.CONFIG,\n        this);\n"
      : lang === "python" ? "        Tempo.configure(\n            self.read_pose,\n            self.zero_pose,\n            self.measured_speeds,\n            self.run_velocity,\n            tempo_setup.CONFIG,\n            self)\n"
        : "          this->RunVelocity(speeds);\n      },\n      TempoSetup::kConfig,\n      {this});\n");
    expect(migrated).not.toMatch(/TempoSwerveConfig|TempoConfig\s*(?:\.|::)\s*of/);
    expect(migrated).toContain(reference.imports);
    expect(migrated).toContain(lang === "java" ? "import com.tempo.Tempo;" : lang === "python" ? "from tempo import Tempo\n" : "#include <tempo/wpi/Setlist.h>");
    // the team's own code is where it was.
    expect(migrated).toContain(lang === "python" ? "self.estimator = make_estimator()" : lang === "cpp" ? "estimator = MakeEstimator();" : "estimator = makeEstimator();");
    if (lang === "java") expect(migrated).toContain("  public Pose2d readPose() { return pose; }");
  });

  it("is left alone when the block is not found as Tempo wrote it", () => {
    const { source, slices } = tracked(lang);
    expect(withoutOldSetup(source.replace("54", "55"), lang, slices, null)).toBeNull();
  });

  it("keeps the setup file unwritten, and shown as needing the migration, until it is asked for", async () => {
    const { source, slices } = tracked(lang);
    const old = OLD[lang];
    disk.set(old.path, source);
    if (lang === "cpp") disk.set(HEADER, HEADER_SOURCE);
    const before = new Map(disk);
    const key = trackingKey("/robot", lang, old.path);
    saveTracking({ ...readTracking(), [key]: { slices } });
    expect(trackedOldSetup()).toMatchObject({ path: old.path, name: old.path.split("/").at(-1), key });
    const setup = workspaceRobotFiles().files.find((file) => file.id === "setup")!;
    await expect(writeRobotProject([setup])).rejects.toBeInstanceOf(OldSetupError);
    expect(disk).toEqual(before);
    const previews = new Map((await previewRobotProject(workspaceRobotFiles().files)).map((preview) => [preview.id, preview]));
    const shown = codeFiles({ desktop: true, root: "/robot", lang, generated: workspaceRobotFiles().files, pieces: workspaceRobotFiles().pieces, generationError: null, previews, master: true,
      live: {}, status: {}, pending: {}, statusText: () => "", readBack: {}, removed: null, forgettable: () => false, deploy: null, constants: [], bindings: null,
      paths: {}, autos: {} }).find((file) => file.id === "setup")!;
    expect(shown).toMatchObject({ needs: true, oldSetup: { path: old.path } });
    expect(shown.card).toMatchObject({ title: `${old.path.split("/").at(-1)} still has Tempo's old setup block`, actions: [{ id: "migrate-setup", label: "Split the block…" }] });
    expect(disk).toEqual(before);

    const classFile = lang === "cpp" ? HEADER : old.path;
    const result = await migrateOldSetup(trackedOldSetup()!);
    expect(result).toEqual({ replaced: old.path.split("/").at(-1), setupFile: classFile.split("/").at(-1) });
    expect([...new Set(backups)].sort()).toEqual([...new Set([old.path, classFile])].sort());
    expect(useSettingsStore.getState().robotCode[lang].homes.setup).toEqual({ path: classFile, kind: "block", holder: HOLDER[lang] });
    const block = configRegions(disk.get(classFile)!, lang).config;
    expect(block).toBeDefined();
    expect(discoverRobotConfig(blockText(block!), lang, structuredClone(DEFAULT_ROBOT))).not.toBeNull();
    // the call is the team's from here: nothing tracks the old block, and the config block writes like any other.
    expect(readTracking()[key]?.slices).toBeUndefined();
    expect(readTracking()[trackingKey("/robot", lang, classFile)]?.block).toBe(blockText(block!));
    expect(trackedOldSetup()).toBeNull();
    const written = new Map(disk);
    await writeRobotProject([workspaceRobotFiles().files.find((file) => file.id === "setup")!]);
    expect(disk).toEqual(written);
    expect(useCodeActivity.getState().entries[0].title).toBe(`Kept the robot config in ${result.setupFile}, as its own block`);
  });
});

describe.each(["java", "python", "cpp"] as const)("%s old setup block kept in its class", (lang) => {
  it("leaves the config in the class as a marked member and releases the call, which names it there", async () => {
    useSettingsStore.getState().update({ defaultLang: lang });
    const { source, slices } = tracked(lang);
    const old = OLD[lang];
    disk.set(old.path, source);
    if (lang === "cpp") disk.set(HEADER, HEADER_SOURCE);
    saveTracking({ [trackingKey("/robot", lang, old.path)]: { slices } });
    await migrateOldSetup(trackedOldSetup()!);
    const classFile = lang === "cpp" ? HEADER : old.path;
    expect(useSettingsStore.getState().robotCode[lang].homes.setup).toEqual({ path: classFile, kind: "block", holder: HOLDER[lang] });
    const team = disk.get(old.path)!, holder = disk.get(classFile)!;
    const expression = lang === "java" ? "Drive.CONFIG" : lang === "python" ? "CONFIG" : "Drive::kConfig";
    expect(team).toContain(lang === "cpp" ? `      ${expression},\n      {this});` : `${expression},\n`);
    expect(team).not.toMatch(/TempoConfig\s*(?:\.|::)\s*of\(\{?swerve, footprint\}?\),/);
    expect(holder).toMatch(lang === "java" ? /tempo:begin config\n[\s\S]*public static final TempoConfig CONFIG = new TempoConfig\(\)[\s\S]*tempo:end config\n\}\n$/
      : lang === "python" ? /tempo:begin config\n[\s\S]*CONFIG = \(TempoConfig\(\)[\s\S]*tempo:end config\n$/ : /tempo:begin config\n[\s\S]*inline static const tempo::TempoConfig kConfig = tempo::TempoConfig\{\}[\s\S]*tempo:end config\n\};\n$/);
    // no setup file is written, and the block writes like any other from here.
    expect([...disk.keys()].sort()).toEqual([...new Set([old.path, classFile])].sort());
    expect(trackedOldSetup()).toBeNull();
    await writeRobotProject([workspaceRobotFiles().files.find((file) => file.id === "setup")!]);
  });

  it("stops, with nothing changed, when the file that declares the class can't be read", async () => {
    useSettingsStore.getState().update({ defaultLang: lang });
    const { source, slices } = tracked(lang);
    const old = OLD[lang];
    disk.set(old.path, source);
    saveTracking({ [trackingKey("/robot", lang, old.path)]: { slices } });
    const settings = useSettingsStore.getState().robotCode, tracking = structuredClone(readTracking());
    // C++ declares the class in the header beside the source; Java and Python declare it in the file the block is in.
    if (lang !== "cpp") disk.delete(old.path);
    const before = new Map(disk);
    await expect(migrateOldSetup(trackedOldSetup()!))
      .rejects.toThrow(lang === "cpp" ? "subsystems/Drive.h was not found. Add the robot config to a header of yours from the Code screen instead." : `${old.path} could not be read.`);
    expect(disk).toEqual(before);
    expect(backups).toEqual([]);
    expect(readTracking()).toEqual(tracking);
    expect(useSettingsStore.getState().robotCode).toEqual(settings);
  });
});

it("takes the call from an old setup class the block called, and leaves that class for the team to delete", async () => {
  const call = "    TempoSetup.configure(this);\n";
  const old = OLD.java;
  const source = `${old.before}import frc.robot.TempoSetup;\n${classOf("java", call)}`;
  const at = (text: string) => ({ start: source.indexOf(text), end: source.indexOf(text) + text.length });
  const slices = trackPlainSource(source, "java", [{ id: "config-imports", ...at("import frc.robot.TempoSetup;\n"), indent: "", newline: "\n" },
    { id: "config", ...at(call), indent: "    ", newline: "\n" }]).slices;
  const oldClass = "package frc.robot;\n\npublic final class TempoSetup {\n    private TempoSetup() {}\n\n    public static void configure(Drive drive) {\n        TempoSwerveConfig swerve = TempoSwerveConfig.modules(module);\n\n        Tempo.configure(\n            drive::readPose,\n            drive::zeroPose,\n            drive::measuredSpeeds,\n            drive::drive,\n            TempoConfig.of(swerve, footprint),\n            drive);\n    }\n}\n";
  const setupKey = trackingKey("/robot", "java", "frc/robot/TempoSetup.java");
  disk.set(old.path, source);
  disk.set("frc/robot/TempoSetup.java", oldClass);
  saveTracking({ [trackingKey("/robot", "java", old.path)]: { slices }, [setupKey]: { text: oldClass, setup: "old" } });
  const setup = workspaceRobotFiles().files.find((file) => file.id === "setup")!;
  await expect(writeRobotProject([setup])).rejects.toBeInstanceOf(OldSetupError);
  await migrateOldSetup(trackedOldSetup()!);
  expect(disk.get(old.path)).toContain("    Tempo.configure(\n        this::readPose,\n        this::zeroPose,\n        this::measuredSpeeds,\n        this::drive,\n        Drive.CONFIG,\n        this);\n");
  expect(disk.get(old.path)).not.toContain("TempoSetup.configure(this)");
  expect(disk.get(old.path)).not.toContain("import frc.robot.TempoSetup;");
  expect(disk.get(old.path)).toMatch(/tempo:begin config\n[\s\S]*public static final TempoConfig CONFIG = new TempoConfig\(\)[\s\S]*tempo:end config\n\}\n$/);
  // the old setup class is not written again, and nothing tracks it.
  expect(disk.get("frc/robot/TempoSetup.java")).toBe(oldClass);
  expect(readTracking()[setupKey]).toBeUndefined();
  expect([...new Set(backups)]).toEqual([old.path]);
  expect(useSettingsStore.getState().robotCode.java.homes.setup).toEqual({ path: old.path, kind: "block", holder: HOLDER.java });
});

it("finds a block a file still marks with comments, and migrates it without the comments", () => {
  const marked = "package frc.robot;\n// tempo:begin config-imports\nimport com.tempo.Tempo;\n// tempo:end config-imports\n\nclass Drive {\n  Drive() {\n    // tempo:begin config\n    TempoSwerveConfig swerve = make();\n    Tempo.configure(this::a, this::b, this::c, this::d, TempoConfig.of(swerve), this);\n    // tempo:end config\n  }\n}\n";
  expect(hasMarkedSetup(marked, "java")).toBe(true);
  expect(hasMarkedSetup("class Drive { Drive() { Tempo.configure(this::a, this::b, this::c, this::d, TempoSetup.CONFIG, this); } }", "java")).toBe(false);
  const migrated = withoutOldSetup(marked, "java", undefined, null)!;
  expect(migrated).toContain("    Tempo.configure(this::a, this::b, this::c, this::d, TempoSetup.CONFIG, this);\n");
  expect(migrated).not.toMatch(/tempo:begin|tempo:end|TempoSwerveConfig/);
  expect(migrated).toContain("import frc.robot.TempoSetup;");
});

describe("an old setup block the migration cannot read", () => {
  const old = OLD.java;
  const call = "    TempoSetup.configure(this);\n";
  const oldClass = "package frc.robot;\n\npublic final class TempoSetup {\n    private TempoSetup() {}\n\n    public static void configure(Drive drive) {\n        Tempo.configure(\n            drive::readPose,\n            drive::zeroPose,\n            drive::measuredSpeeds,\n            drive::drive,\n            TempoConfig.of(swerve, footprint),\n            drive);\n    }\n}\n";
  const setupPath = "frc/robot/TempoSetup.java";
  const key = trackingKey("/robot", "java", old.path);
  /** the team file as Tempo wrote it, then edited by hand inside the tracked call. */
  function seed(edit: (source: string) => string = (source) => source.replace("TempoSetup.configure(this);", "TempoSetup.configure(this /* robot drive */);")) {
    const source = `${old.before}import frc.robot.TempoSetup;\n${classOf("java", call)}`;
    const at = (text: string) => ({ start: source.indexOf(text), end: source.indexOf(text) + text.length });
    const slices = trackPlainSource(source, "java", [{ id: "config-imports", ...at("import frc.robot.TempoSetup;\n"), indent: "", newline: "\n" },
      { id: "config", ...at(call), indent: "    ", newline: "\n" }]).slices;
    disk.set(old.path, edit(source));
    disk.set(setupPath, oldClass);
    saveTracking({ [key]: { slices }, [trackingKey("/robot", "java", setupPath)]: { text: oldClass, setup: "old" } });
    return { edited: disk.get(old.path)!, tracking: structuredClone(readTracking()) };
  }
  async function card() {
    const previews = new Map((await previewRobotProject(workspaceRobotFiles().files)).map((preview) => [preview.id, preview]));
    return codeFiles({ desktop: true, root: "/robot", lang: "java", generated: workspaceRobotFiles().files, pieces: workspaceRobotFiles().pieces, generationError: null, previews, master: true,
      live: {}, status: {}, pending: {}, statusText: () => "", readBack: {}, removed: null, forgettable: () => false, deploy: null, constants: [], bindings: null,
      paths: {}, autos: {}, unreadSetup: useSetupMigration.getState().unread }).find((file) => file.id === "setup")!;
  }

  it("changes nothing, keeps tracking and names the line, then finishes once the call is pasted by hand", async () => {
    const { edited, tracking } = seed();
    const settings = useSettingsStore.getState().robotCode;
    const refused = await migrateOldSetup(trackedOldSetup()!).catch((cause: unknown) => cause);
    expect(refused).toBeInstanceOf(UnreadSetupError);
    expect((refused as UnreadSetupError).unread).toMatchObject({ path: old.path, line: 9, text: "TempoSetup.configure(this /* robot drive */);" });
    // nothing moved: both files, what Tempo tracks and where the config goes are as they were, and no backup was needed.
    expect(disk.get(old.path)).toBe(edited);
    expect(disk.get(setupPath)).toBe(oldClass);
    expect(backups).toEqual([]);
    expect(readTracking()).toEqual(tracking);
    expect(useSettingsStore.getState().robotCode).toEqual(settings);
    expect(trackedOldSetup()).toMatchObject({ path: old.path });
    expect(useCodeActivity.getState().entries).toEqual([]);

    const shown = await card();
    expect(shown).toMatchObject({ needs: true, chip: { text: "Needs you" } });
    expect(shown.card!.title).toBe("Tempo can't read its old setup block in Drive.java");
    expect(shown.card!.lines.map((line) => `${line.key ?? ""} ${line.text}`).join(" ")).toMatch(/Line 9: TempoSetup\.configure\(this \/\* robot drive \*\/\); .*Nothing was changed\..*by hand, then confirm/);
    expect(shown.card!.actions.map((action) => action.label)).toEqual(["I pasted the call", "Copy the call", "Try again…"]);
    // the call to paste names the config in the class the old block is in.
    expect(useSetupMigration.getState().unread!.call).toContain("    Drive.CONFIG,\n");

    // confirming before the old call is replaced is refused the same way.
    const early = await migrateOldSetup(trackedOldSetup()!, true).catch((cause: unknown) => cause);
    expect(early).toBeInstanceOf(UnreadSetupError);
    expect(disk.get(old.path)).toBe(edited);
    expect(disk.get(setupPath)).toBe(oldClass);
    expect(readTracking()).toEqual(tracking);

    const pasted = edited.replace("    TempoSetup.configure(this /* robot drive */);\n",
      "    Tempo.configure(this::readPose, this::zeroPose, this::measuredSpeeds, this::runVelocity, Drive.CONFIG, this);\n");
    disk.set(old.path, pasted);
    const result = await migrateOldSetup(trackedOldSetup()!, true);
    expect(result.replaced).toBeNull();
    expect(readTracking()[key]?.slices).toBeUndefined();
    expect(trackedOldSetup()).toBeNull();
    expect(useSetupMigration.getState().unread).toBeNull();
    // the team file keeps the pasted call and gains the config block; the old setup class is left as it is.
    expect(disk.get(old.path)).toContain("tempo:begin config");
    expect(disk.get(old.path)!.replace(/[ \t]*\/\/ tempo:begin (config(?:-imports)?)\n[\s\S]*?\/\/ tempo:end \1\n/g, "")).toBe(pasted);
    expect(disk.get(setupPath)).toBe(oldClass);
    expect(useSettingsStore.getState().robotCode.java.homes.setup).toEqual({ path: old.path, kind: "block", holder: HOLDER.java });
  });

  it("refuses when the setup class the block calls has no call to take the drivetrain arguments from", async () => {
    const { edited, tracking } = seed((source) => source);
    disk.set(setupPath, oldClass.replace("Tempo.configure(", "Wiring.connect("));
    const refused = await migrateOldSetup(trackedOldSetup()!).catch((cause: unknown) => cause);
    expect(refused).toBeInstanceOf(UnreadSetupError);
    expect((refused as UnreadSetupError).unread).toMatchObject({ line: 9, text: "TempoSetup.configure(this);" });
    expect((refused as Error).message).toMatch(/TempoSetup\.java/);
    expect(disk.get(old.path)).toBe(edited);
    expect(backups).toEqual([]);
    expect(readTracking()).toEqual(tracking);
  });

  it("puts the team file, the tracking and the destination back when the config cannot be written", async () => {
    // the class closes on the line of its last member, where no block can go.
    const { edited, tracking } = seed((source) => source.replace("{ return pose; }\n}\n", "{ return pose; } }\n"));
    disk.set(old.path, edited.replace("TempoSetup.configure(this);", "TempoSetup.configure(this);"));
    const settings = useSettingsStore.getState().robotCode;
    await expect(migrateOldSetup(trackedOldSetup()!)).rejects.toThrow(/closing brace of Drive/);
    expect(disk.get(old.path)).toBe(edited);
    expect(disk.get(setupPath)).toBe(oldClass);
    expect(readTracking()).toEqual(tracking);
    expect(useSettingsStore.getState().robotCode).toEqual(settings);
    expect(trackedOldSetup()).toMatchObject({ path: old.path });
  });
});
