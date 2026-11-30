import { describe, expect, it } from "vitest";
import { legacyDestinations } from "./destinations";
import { homesFromLegacy, legacyLiveScope, legacyPlace, legacyRecord, legacySettings, migrateLiveScopes, type MigrationContext } from "./homeMigration";
import { readBlockClasses } from "./homeHolders";
import { robotProjectFiles } from "./projectFiles";
import { liveScopeOf, parseSavedLive, sameFileScope, storedStopped } from "../sync/syncStore";
import type { WrittenFiles } from "./writtenFiles";
import { DEFAULT_ROBOT } from "../robot/robotStore";
import { defaultPathLimits } from "../robot/defaultLimits";
import { useSettingsStore } from "../settings/settingsStore";

const DIR = "/home/team/robot/src/main/java";
/** `tempo.settings.v2` as the release before homes saved a project that kept the defaults. */
const DEFAULTS_V2 = {
  java: { packageName: "frc.robot", setupClass: "TempoSetup", autosClass: "TempoPaths", posesClass: "FieldPoses" },
  python: { packageName: "", setupClass: "TempoSetup", autosClass: "TempoPaths", posesClass: "FieldPoses" },
  cpp: { packageName: "", setupClass: "TempoSetup", autosClass: "TempoPaths", posesClass: "FieldPoses" },
};
const context = (rest: Partial<MigrationContext> = {}): MigrationContext => ({ codebaseDir: DIR, lang: "java", local: {}, workspace: {}, stopped: [], ...rest });
const slice = { id: "autos", text: "    public final Setlist a = null;\n", before: "", after: "", indent: "    ", newline: "\n" };

describe("destinations stored before pieces had homes", () => {
  it("tells the stored shapes apart", () => {
    expect(legacyDestinations(DEFAULTS_V2)).toBe(true);
    expect(legacyDestinations({ java: { files: { setup: "frc/robot/Constants.java" } } })).toBe(true);
    expect(legacyDestinations({ java: { homes: {} }, python: { homes: {} }, cpp: { homes: {} } })).toBe(false);
    expect(legacyDestinations(undefined)).toBe(false);
  });

  it("spells each legacy file as the release before homes did", () => {
    const legacy = legacySettings({ ...DEFAULTS_V2, java: { ...DEFAULTS_V2.java, autosClass: "autos.TeamAutos" }, cpp: { ...DEFAULTS_V2.cpp, packageName: "team.bot", autosClass: "" } }, "java");
    expect(legacyPlace("setup", "java", legacy.java)).toMatchObject({ path: "frc/robot/TempoSetup.java", whole: true, className: "TempoSetup", packageName: "frc.robot" });
    expect(legacyPlace("autos", "java", legacy.java)).toMatchObject({ path: "frc/robot/autos/TeamAutos.java", whole: true, packageName: "frc.robot.autos" });
    expect(legacyPlace("setup", "python", legacy.python)).toMatchObject({ path: "tempo_setup.py", whole: true });
    expect(legacyPlace("autos", "python", legacy.python)).toMatchObject({ path: "tempo_paths.py", className: "TempoPaths" });
    expect(legacyPlace("poses", "python", legacy.python)).toMatchObject({ path: "FieldPoses.py" });
    expect(legacyPlace("autos", "cpp", legacy.cpp)).toMatchObject({ path: "team/bot/RobotContainer.cpp", whole: false });
    expect(legacyPlace("poses", "cpp", legacy.cpp)).toMatchObject({ path: "team/bot/FieldPoses.h", whole: true, packageName: "team.bot" });
  });

  it("gives a project that never wrote anything no homes", () => {
    expect(homesFromLegacy(legacySettings(DEFAULTS_V2, "java"), context())).toEqual({ java: { homes: {} }, python: { homes: {} }, cpp: { homes: {} } });
  });

  it("turns files this computer's record shows Tempo wrote into homes, keyed as tempo.robotCodeWrites.v1 keys them", () => {
    const local: WrittenFiles = {
      [`${DIR}\njava\nfrc/robot/TempoSetup.java`]: { text: "// setup", setup: "config" },
      [`${DIR}\njava\nfrc/robot/TempoPaths.java`]: { text: "// autos", generated: {} },
      // another robot project's file is no part of this one.
      [`/home/team/other/src/main/java\njava\nfrc/robot/FieldPoses.java`]: { text: "// poses" },
    };
    expect(homesFromLegacy(legacySettings(DEFAULTS_V2, "java"), context({ local })).java).toEqual({ homes: {
      setup: { path: "frc/robot/TempoSetup.java", kind: "file", scope: "frc.robot" },
      autos: { path: "frc/robot/TempoPaths.java", kind: "file", scope: "frc.robot" },
    } });
  });

  it("reads the workspace's record by language and path in the robot project, as tempo.codeTracking.v1 keys it", () => {
    const stored = { ...DEFAULTS_V2, java: { ...DEFAULTS_V2.java, autosClass: "" } };
    const workspace: WrittenFiles = {
      "java\nsrc/main/java/frc/robot/RobotContainer.java": { slices: [slice as never] },
      "java\nsrc/main/java/frc/robot/FieldPoses.java": { text: "// poses" },
    };
    expect(homesFromLegacy(legacySettings(stored, "java"), context({ workspace })).java).toEqual({ homes: {
      autos: { path: "frc/robot/RobotContainer.java", kind: "block" },
      poses: { path: "frc/robot/FieldPoses.java", kind: "file", scope: "frc.robot" },
    } });
  });

  it("takes the old setup block's record in RobotContainer for no proof that the autos were written there", () => {
    const stored = { ...DEFAULTS_V2, java: { ...DEFAULTS_V2.java, autosClass: "" } };
    const old = (id: string) => ({ ...slice, id, text: `    // ${id}\n` });
    const setupOnly: WrittenFiles = { [`${DIR}\njava\nfrc/robot/RobotContainer.java`]: { slices: [old("config-imports"), old("config-declaration"), old("config")] as never } };
    expect(homesFromLegacy(legacySettings(stored, "java"), context({ local: setupOnly })).java.homes.autos).toBeUndefined();
    expect(homesFromLegacy(legacySettings(stored, "java"), context({ workspace: { "java\nsrc/main/java/frc/robot/RobotContainer.java": setupOnly[`${DIR}\njava\nfrc/robot/RobotContainer.java`] } })).java.homes.autos).toBeUndefined();
    // the same file with an autos block beside the old setup block is one the autos were written to.
    const both: WrittenFiles = { [`${DIR}\njava\nfrc/robot/RobotContainer.java`]: { slices: [old("config"), old("autos-imports"), slice] as never } };
    expect(homesFromLegacy(legacySettings(stored, "java"), context({ local: both })).java.homes.autos).toEqual({ path: "frc/robot/RobotContainer.java", kind: "block" });
    // a config block or a waypoints block is proof of its own piece alone.
    const blocks: WrittenFiles = { [`${DIR}\njava\nfrc/robot/RobotContainer.java`]: { block: "config", setup: "config", poses: "poses" } };
    expect(homesFromLegacy(legacySettings(stored, "java"), context({ local: blocks })).java.homes.autos).toBeUndefined();
  });

  it("keeps a file a team named by path, written or not, and a config block in a class of the team's", () => {
    const stored = { ...DEFAULTS_V2, java: { ...DEFAULTS_V2.java, autosClass: "frc.robot.Autos", files: { setup: "frc/robot/Constants.java", autos: "frc/robot/Autos.java" }, chooser: false } };
    const local: WrittenFiles = { [`${DIR}\njava\nfrc/robot/Constants.java`]: { block: "public static TempoConfig config() {}", setup: "config" } };
    expect(homesFromLegacy(legacySettings(stored, "java"), context({ local })).java).toEqual({ chooser: false, homes: {
      setup: { path: "frc/robot/Constants.java", kind: "block" },
      autos: { path: "frc/robot/Autos.java", kind: "block" },
    } });
  });

  it("leaves a piece stopped by hand in tempo.codeSync.v3 with no home", () => {
    const local: WrittenFiles = { [`${DIR}\njava\nfrc/robot/TempoSetup.java`]: { text: "// setup" }, [`${DIR}\njava\nfrc/robot/FieldPoses.java`]: { text: "// poses" } };
    const stored = { version: 3, master: true, files: { setup: { enabled: false, scope: "", stopped: true }, poses: { enabled: true, scope: "" } } };
    expect(storedStopped(stored)).toEqual(["setup"]);
    expect(Object.keys(homesFromLegacy(legacySettings(DEFAULTS_V2, "java"), context({ local, stopped: storedStopped(stored) })).java.homes)).toEqual(["poses"]);
    // Live update itself carries no such flag: the entry loads as a switch that is off.
    expect(parseSavedLive(stored).files).toEqual({ setup: { enabled: false, scope: "" }, poses: { enabled: true, scope: "" } });
  });

  it("keeps C++ headers under include and Python modules in snake case, with the class and namespace they declared", () => {
    const stored = { ...DEFAULTS_V2, cpp: { ...DEFAULTS_V2.cpp, packageName: "team" }, python: { ...DEFAULTS_V2.python, autosClass: "MatchAUTOS" } };
    const root = "/home/team/robot/src/main/cpp";
    const cpp = homesFromLegacy(legacySettings(stored, "cpp"), context({ codebaseDir: root, lang: "cpp",
      local: { [`/home/team/robot/src/main\ncpp\ninclude/team/TempoSetup.h`]: { text: "// setup" } } })).cpp;
    expect(cpp).toEqual({ homes: { setup: { path: "team/TempoSetup.h", kind: "file", scope: "team" } } });
    const python = homesFromLegacy(legacySettings(stored, "python"), context({ codebaseDir: "/home/team/robot", lang: "python",
      local: { ["/home/team/robot\npython\nmatch_autos.py"]: { text: "# autos" }, ["/home/team/robot\npython\ntempo_setup.py"]: { text: "# setup" } } })).python;
    expect(python).toEqual({ homes: { setup: { path: "tempo_setup.py", kind: "file" }, autos: { path: "match_autos.py", kind: "file", className: "MatchAUTOS" } } });
  });

  it("generates the same files from the homes as the legacy destinations spelled", () => {
    const local: WrittenFiles = Object.fromEntries(["frc/robot/TempoSetup.java", "frc/robot/autos/TeamAutos.java", "frc/robot/FieldPoses.java"]
      .map((path) => [`${DIR}\njava\n${path}`, { text: "" }]));
    const homes = homesFromLegacy(legacySettings({ ...DEFAULTS_V2, java: { ...DEFAULTS_V2.java, autosClass: "autos.TeamAutos" } }, "java"), context({ local })).java;
    const settings = useSettingsStore.getState();
    const files = robotProjectFiles(DEFAULT_ROBOT, "java", "2026", homes, { imports: "", body: "" }, [], defaultPathLimits(settings, DEFAULT_ROBOT));
    expect(files.map((file) => [file.destination.path, file.wholeFile])).toEqual([["frc/robot/TempoSetup.java", true], ["frc/robot/autos/TeamAutos.java", true], ["frc/robot/FieldPoses.java", true]]);
    expect(files[0].text).toContain("package frc.robot;\n");
    expect(files[0].text).toContain("public final class TempoSetup {");
    expect(files[1].text).toContain("package frc.robot.autos;\n");
    expect(files[1].text).toContain("public final class TeamAutos {");
    expect(files[2].text).toContain("public final class FieldPoses {");
  });

  it("keeps Live update running for a file whose home is the file it was turned on for", () => {
    const legacy = legacySettings(DEFAULTS_V2, "java");
    const scope = legacyLiveScope(DIR, "java", legacy.java);
    const local: WrittenFiles = { [`${DIR}\njava\nfrc/robot/TempoSetup.java`]: { text: "" }, [`${DIR}\njava\nfrc/robot/TempoPaths.java`]: { text: "" } };
    const homes = homesFromLegacy(legacy, context({ local }));
    const next = liveScopeOf(DIR, "java", homes.java);
    const other = legacyLiveScope("/elsewhere", "java", legacy.java);
    const live = migrateLiveScopes({ setup: { enabled: true, scope }, autos: { enabled: true, scope: other }, deploy: { enabled: true, scope: "deploy" } }, scope, next);
    expect(live.setup).toEqual({ enabled: true, scope: next });
    expect(sameFileScope("setup", live.setup!.scope, next)).toBe(true);
    expect(live.autos!.scope).toBe(other);
    expect(sameFileScope("autos", live.autos!.scope, next)).toBe(false);
    expect(live.deploy).toEqual({ enabled: true, scope: "deploy" });
  });
});

describe("the class of a block home made from legacy destinations", () => {
  const CONSTANTS = "package frc.team;\n\npublic class Constants {\n    public static class Drive {\n        // tempo:begin config\n        // tempo:end config\n    }\n}\n";
  const CONTAINER = "class Helper:\n    pass\n\n\nclass RobotContainer:\n    def __init__(self):\n        self.a = None\n";
  const stored = { ...DEFAULTS_V2, java: { ...DEFAULTS_V2.java, files: { setup: "frc/robot/Constants.java" } }, python: { ...DEFAULTS_V2.python, autosClass: "" } };
  const tracked = { ...slice, text: "        self.a = None\n", indent: "        " };
  const records = context({ local: { [`${DIR}\npython\nrobotcontainer.py`]: { slices: [tracked as never] } } });
  const migrated = () => homesFromLegacy(legacySettings(stored, "java"), records);
  const autosText = (lang: "java" | "python" | "cpp", home: { path: string }) => legacyRecord("autos", lang, home.path, records)?.slices?.find((entry) => entry.id === "autos")?.text;

  it("is read from each block home's file once, and stored whole", async () => {
    const homes = migrated();
    expect(homes.java.homes.setup).toEqual({ path: "frc/robot/Constants.java", kind: "block" });
    expect(homes.python.homes.autos).toEqual({ path: "robotcontainer.py", kind: "block" });
    const reads: string[] = [];
    const read = async (root: string, path: string) => {
      reads.push(`${root}/${path}`);
      return path.endsWith(".java") ? CONSTANTS : CONTAINER;
    };
    const next = await readBlockClasses(homes, DIR, read, autosText);
    expect(reads).toEqual([`${DIR}/frc/robot/Constants.java`, `${DIR}/robotcontainer.py`]);
    expect(next.java.homes.setup).toEqual({ path: "frc/robot/Constants.java", kind: "block", holder: { scope: ["frc", "team"], classes: ["Constants", "Drive"] } });
    expect(next.python.homes.autos).toEqual({ path: "robotcontainer.py", kind: "block", className: "RobotContainer" });
    // homes that record their class are not read again, and the migration's own result is left as it was.
    reads.length = 0;
    expect(await readBlockClasses(next, DIR, read, autosText)).toEqual(next);
    expect(reads).toEqual([]);
    expect(homes.java.homes.setup).toEqual({ path: "frc/robot/Constants.java", kind: "block" });
  });

  it("keeps the home as it is when its file can't be read or declares no class", async () => {
    const homes = migrated();
    expect(await readBlockClasses(homes, DIR, async () => { throw new Error("missing"); }, autosText)).toEqual(homes);
    expect(await readBlockClasses(homes, DIR, async () => null, autosText)).toEqual(homes);
    expect(await readBlockClasses(homes, DIR, async () => "// nothing declared\n", autosText)).toEqual(homes);
  });
});
