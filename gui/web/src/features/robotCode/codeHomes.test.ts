import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";
import { defaultDestinations, destinationIssue, folderPackage, homeClassName, normalizeDestinations, type CodeDestinations } from "./destinations";
import { homePath, pickRoot, placement, withDestinationFiles } from "./where";
import { configureSnippet, setupReference } from "./configureCall";
import { copyPieces, robotProjectFiles } from "./projectFiles";
import { blockRegions, blockHolder, blockText, memberSlots, withBlock, withoutBlock } from "./setupBlock";
import { addToFile, createFile, fileSpots, removeHome, suggestedFileName, type TeamFile } from "./homes";
import { writeRobotProject } from "./projectSync";
import { workspaceRobotFiles } from "./workspaceFiles";
import { readTracking } from "./writtenFiles";
import { poseImport, poseReference } from "../../code/poseReferences";
import { useSettingsStore } from "../settings/settingsStore";
import { DEFAULT_ROBOT, useRobotStore } from "../robot/robotStore";
import { useBindingsStore } from "../bindings/bindingsStore";
import { useCodeSyncStore } from "../sync/syncStore";
import { usePoseStore, type NamedPose } from "../poses/poseStore";
import { defaultPathLimits } from "../robot/defaultLimits";
import { setWorkspaceActivity } from "../../workspace/activity";
import type { Lang } from "../../planner/types";

const LANGS = ["java", "python", "cpp"] as const;
const POSE: NamedPose = { id: "hub", name: "Hub shot", kind: "waypoint", x: 1.5, y: 2.25, headingRad: 0, createdAt: 0, updatedAt: 0 } as NamedPose;

const disk = new Map<string, string>();
const writes: string[] = [];
let picked: string | null = null;
const bridge = vi.fn(async (command: string, args: Record<string, string>) => {
  if (command === "list_code_files") return [...disk.keys()];
  if (command === "read_code_file") {
    if (!disk.has(args.path)) throw new Error("missing");
    return disk.get(args.path);
  }
  if (command === "create_code_file" || command === "write_code_file") {
    if (command === "write_code_file") expect(disk.get(args.path)).toBe(args.expectedContents);
    disk.set(args.path, args.contents); writes.push(args.path);
    return { changed: true, backupPath: command === "write_code_file" ? `/backups/${args.path.split("/").at(-1)}.bak` : null };
  }
  if (command === "pick_new_code_file") return picked && { path: picked, existed: disk.has(picked) };
  return undefined;
});

beforeEach(() => {
  localStorage.clear(); disk.clear(); writes.length = 0; picked = null; bridge.mockClear();
  vi.stubGlobal("__TAURI__", { core: { invoke: bridge } });
  setWorkspaceActivity("workspace");
  useSettingsStore.setState({ ...useSettingsStore.getInitialState(), robotCode: defaultDestinations(), codebaseDir: "/robot/src/main/java", defaultLang: "java" }, true);
  useRobotStore.setState({ config: { ...structuredClone(DEFAULT_ROBOT) } });
  useBindingsStore.setState(useBindingsStore.getInitialState(), true);
  useCodeSyncStore.setState({ live: {}, status: {}, pending: {} });
  usePoseStore.setState({ poses: { [POSE.id]: POSE } });
});
afterEach(() => { vi.unstubAllGlobals(); setWorkspaceActivity("workspace"); });

const generate = (lang: Lang, destinations: CodeDestinations) => {
  const settings = useSettingsStore.getState(), robot = useRobotStore.getState().config;
  const files = robotProjectFiles(robot, lang, "2026", destinations, { imports: "", body: "" }, [POSE], defaultPathLimits(settings, robot));
  return { files, pieces: copyPieces(files, robot, lang, "2026", { imports: "", body: "" }, [POSE], defaultPathLimits(settings, robot)) };
};

describe("a project with no homes", () => {
  it.each(LANGS)("writes nothing and shows every %s piece to copy with no class or file name", (lang) => {
    const { files, pieces } = generate(lang, defaultDestinations()[lang]);
    expect(files).toEqual([]);
    expect(pieces.map((piece) => piece.id)).toEqual(["setup", "autos", "poses"]);
    const text = pieces.map((piece) => piece.text).join("\n");
    expect(text).not.toMatch(/TempoSetup|TempoPaths|FieldPoses|RobotContainer|Constants|\bclass\b|\bstruct\b|\bpackage\b|namespace/);
    expect(pieces[0].text).toMatch(lang === "java" ? /public static final TempoConfig CONFIG = new TempoConfig\(\)/ : lang === "python" ? /^CONFIG = \(TempoConfig\(\)/m : /inline static const tempo::TempoConfig kConfig = tempo::TempoConfig\{\}/);
    expect(pieces[2].text).toMatch(lang === "java" ? /public static final Pose2d HUB_SHOT = / : lang === "python" ? /^HUB_SHOT = Pose2d\(/m : /static inline const frc::Pose2d kHubShot\{/);
    for (const piece of ["setup", "autos", "poses"] as const) expect(placement(piece, lang, defaultDestinations()[lang])).toBeNull();
  });

  it.each(LANGS)("names the config by its bare member in the %s configure call and says so", (lang) => {
    const reference = setupReference(lang, defaultDestinations()[lang]);
    expect(reference).toMatchObject({ expression: lang === "cpp" ? "kConfig" : "CONFIG", imports: "", placeholder: true });
    const snippet = configureSnippet(lang, "2026", defaultDestinations()[lang]);
    expect(snippet.placeholder).toBe(true);
    expect(snippet.call).toContain("is in the Robot config code.");
    expect(snippet.text).not.toMatch(/TempoSetup|Constants/);
  });

  it("writes saved waypoints out instead of naming a constant, and names pieces in lesson text", () => {
    const library = { poses: [POSE], destinations: defaultDestinations() };
    for (const lang of LANGS) {
      expect(poseReference(library, "hub", lang)).toBeNull();
      expect(poseImport(library, ["HUB_SHOT"], lang)).toBeNull();
    }
    expect(withDestinationFiles("Click {file:setup}, then {file:autos} and {file:poses}.", "java", defaultDestinations().java))
      .toBe("Click Robot config, then Autos and paths and Waypoints.");
  });
});

describe("names come from the file a home names", () => {
  it("reads the class from the file's name and the Java package from its folder", () => {
    expect(folderPackage("/robot/src/main/java", "frc/robot/subsystems/DriveConfig.java")).toBe("frc.robot.subsystems");
    expect(folderPackage("/robot/src/main/java/frc/robot", "DriveConfig.java")).toBe("frc.robot");
    expect(folderPackage("/robot/code", "team/DriveConfig.java")).toBe("team");
    expect(folderPackage("/robot/src/main/java", "DriveConfig.java")).toBe("");
    expect(homeClassName("setup", "java", { path: "frc/robot/DriveConfig.java", kind: "file" })).toBe("DriveConfig");
    expect(homeClassName("autos", "python", { path: "autos/match_autos.py", kind: "file" })).toBe("MatchAutos");
    expect(homeClassName("autos", "python", { path: "robotcontainer.py", kind: "block" })).toBe("robotcontainer");
    expect(homeClassName("poses", "cpp", { path: "field/Spots.h", kind: "file" })).toBe("Spots");
    expect(homeClassName("autos", "python", { path: "tempo_paths.py", kind: "file", className: "TempoPATHS" })).toBe("TempoPATHS");
  });

  it("generates each whole file under the names of the file picked for it", () => {
    const java: CodeDestinations = { homes: {
      setup: { path: "frc/robot/subsystems/DriveConfig.java", kind: "file", scope: "frc.robot.subsystems" },
      autos: { path: "frc/robot/MatchAutos.java", kind: "file", scope: "frc.robot" },
      poses: { path: "frc/robot/field/Spots.java", kind: "file", scope: "frc.robot.field" },
    } };
    const [setup, autos, poses] = generate("java", java).files;
    expect(setup.text).toContain("package frc.robot.subsystems;");
    expect(setup.text).toContain("public final class DriveConfig {");
    expect(autos.text).toContain("public final class MatchAutos {");
    expect(poses.text).toContain("package frc.robot.field;");
    expect(poses.text).toContain("public final class Spots {");
    expect(setupReference("java", java)).toMatchObject({ expression: "DriveConfig.CONFIG", imports: "import frc.robot.subsystems.DriveConfig;" });
    const library = { poses: [POSE], destinations: { java } };
    expect(poseReference(library, "hub", "java")).toBe("Spots.HUB_SHOT");
    expect(poseImport(library, ["Spots.HUB_SHOT"], "java")).toBe("import frc.robot.field.Spots;");

    const python: CodeDestinations = { homes: { setup: { path: "drive/drive_config.py", kind: "file" }, autos: { path: "match_autos.py", kind: "file" }, poses: { path: "spots.py", kind: "file" } } };
    const py = generate("python", python).files;
    expect(py[1].text).toContain("class MatchAutos:");
    expect(setupReference("python", python)).toMatchObject({ expression: "drive_config.CONFIG", imports: "from drive import drive_config" });
    expect(poseImport({ poses: [POSE], destinations: { python } }, ["HUB_SHOT"], "python")).toBe("from spots import HUB_SHOT");

    const cpp: CodeDestinations = { homes: { setup: { path: "drive/DriveConfig.h", kind: "file" }, autos: { path: "MatchAutos.h", kind: "file" }, poses: { path: "field/Spots.h", kind: "file" } } };
    const cc = generate("cpp", cpp).files;
    expect(cc[0].text).toContain("namespace DriveConfig {\ninline const tempo::TempoConfig kConfig = tempo::TempoConfig{}");
    expect(cc[1].text).toContain("struct MatchAutos {");
    expect(cc[2].text).toContain("namespace Spots {");
    expect(setupReference("cpp", cpp)).toMatchObject({ expression: "DriveConfig::kConfig", imports: '#include "drive/DriveConfig.h"' });
    expect(poseReference({ poses: [POSE], destinations: { cpp } }, "hub", "cpp")).toBe("Spots::kHubShot");
    expect(poseImport({ poses: [POSE], destinations: { cpp } }, ["Spots::kHubShot"], "cpp")).toBe('#include "field/Spots.h"');
  });

  it("keeps C++ headers under include and sources under cpp for a picked file", () => {
    const root = "/robot/src/main/cpp";
    expect(pickRoot(root, "cpp")).toBe("/robot/src/main");
    expect(pickRoot("/robot/src/main/java", "java")).toBe("/robot/src/main/java");
    expect(homePath(root, "cpp", "include/subsystems/Drive.h")).toEqual({ path: "subsystems/Drive.h" });
    expect(homePath(root, "cpp", "cpp/RobotContainer.cpp")).toEqual({ path: "RobotContainer.cpp" });
    expect(() => homePath(root, "cpp", "include/Drive.cpp")).toThrow(/src\/main\/cpp/);
    expect(homePath("/robot/src/main/java", "java", "frc/robot/Constants.java")).toEqual({ path: "frc/robot/Constants.java" });
  });

  it("refuses a whole file that can't name a class or that another piece shares", () => {
    expect(destinationIssue({ homes: { setup: { path: "frc/robot/drive-config.java", kind: "file" } } }, "java")).toMatch(/can't name a class/);
    expect(destinationIssue({ homes: { setup: { path: "drive-config.py", kind: "file" } } }, "python")).toMatch(/can't be imported as a module/);
    expect(destinationIssue({ homes: { setup: { path: "class.py", kind: "file" } } }, "python")).toMatch(/can't be imported as a module/);
    expect(destinationIssue({ homes: { setup: { path: "drive_config.py", kind: "file" } } }, "python")).toBeNull();
    expect(destinationIssue({ homes: { setup: { path: "A.java", kind: "file" }, poses: { path: "A.java", kind: "block" } } }, "java")).toMatch(/can hold one piece/);
    expect(destinationIssue({ homes: { setup: { path: "A.java", kind: "block" }, autos: { path: "A.java", kind: "block" }, poses: { path: "A.java", kind: "block" } } }, "java")).toBeNull();
  });

  it("drops malformed stored homes and keeps the rest", () => {
    const stored = { java: { homes: { setup: { path: "frc/robot/Constants.java", kind: "block" }, autos: { path: "../escape.java", kind: "file" }, poses: { path: "A.java", kind: "folder" } }, chooser: false } };
    expect(normalizeDestinations(stored)).toEqual({ java: { homes: { setup: { path: "frc/robot/Constants.java", kind: "block" } }, chooser: false }, python: { homes: {} }, cpp: { homes: {} } });
  });
});

const CONTAINER = `package frc.robot;

import frc.robot.subsystems.Drive;

public class RobotContainer {
    private final Drive drive = new Drive();

    public RobotContainer() {
        configureBindings();
    }

    private void configureBindings() {}
}
`;

describe("several pieces in one file", () => {
  it("lists the spots between a class's members and reads the class a block sits in", () => {
    const slots = memberSlots(CONTAINER, "java");
    expect(slots.map((slot) => slot.label)).toEqual(["Top of RobotContainer", "In RobotContainer, after private final Drive drive = new Drive()",
      "In RobotContainer, after public RobotContainer()", "End of RobotContainer"]);
    const placed = withBlock(CONTAINER, "java", "poses", "import edu.wpi.first.math.geometry.Pose2d;", "public static final int X = 1;", "RobotContainer", slots[1]);
    expect(placed.split("\n").indexOf("    // tempo:begin poses")).toBe(placed.split("\n").indexOf("    private final Drive drive = new Drive();") + 1);
    expect(blockHolder(placed, "java", "poses")).toEqual({ scope: ["frc", "robot"], classes: ["RobotContainer"] });
    expect(withoutBlock(placed, "java", "poses")).toBe(CONTAINER);
    const python = "import wpilib\n\n\nclass RobotContainer:\n    def __init__(self):\n        self.x = 1\n";
    expect(memberSlots(python, "python").map((slot) => slot.label)).toEqual(["After import wpilib", "End of the file"]);
    const header = "#pragma once\n\nclass RobotContainer {\n public:\n  RobotContainer();\n\n private:\n  int m_x = 0;\n};\n";
    expect(memberSlots(header, "cpp").map((slot) => slot.label)).toEqual(["End of RobotContainer"]);
  });

  it("adds the config, the waypoints and the autos to one file at chosen spots and rewrites each block on its own", async () => {
    disk.set("frc/robot/RobotContainer.java", CONTAINER);
    const file = (): TeamFile => ({ path: "frc/robot/RobotContainer.java", name: "RobotContainer.java", source: disk.get("frc/robot/RobotContainer.java")! });
    const spot = (piece: "setup" | "autos" | "poses", label: RegExp) => fileSpots(piece, "java", file()).find((entry) => label.test(entry.label))!.key;
    await addToFile("setup", file(), spot("setup", /^End of RobotContainer/));
    await addToFile("poses", file(), spot("poses", /^Top of RobotContainer/));
    await addToFile("autos", file(), spot("autos", /^End of the constructor/));
    // the config and the waypoints store the class their block is in with its package; the autos store the class whose constructor holds them.
    const marked = { path: "frc/robot/RobotContainer.java", kind: "block", holder: { scope: ["frc", "robot"], classes: ["RobotContainer"] } };
    expect(useSettingsStore.getState().robotCode.java.homes).toEqual({ setup: marked, poses: marked,
      autos: { path: "frc/robot/RobotContainer.java", kind: "block", className: "RobotContainer" } });
    const first = disk.get("frc/robot/RobotContainer.java")!;
    expect(first.indexOf("tempo:begin poses\n")).toBeLessThan(first.indexOf("private final Drive drive"));
    expect(first.indexOf("tempo:begin config\n")).toBeGreaterThan(first.indexOf("private void configureBindings"));
    expect(first).toContain("public static final Pose2d HUB_SHOT = new Pose2d(1.5, 2.25,");
    expect(first).toContain("public static final TempoConfig CONFIG = new TempoConfig()");
    const entry = Object.values(readTracking())[0];
    expect(Object.keys(readTracking())).toHaveLength(1);
    expect(entry.block).toBeDefined();
    expect(entry.poses).toBeDefined();
    expect(entry.slices).toBeDefined();
    expect(entry.text).toBeUndefined();
    // the call and the autos name the config and the waypoints through the class the file declares.
    expect(setupReference("java", useSettingsStore.getState().robotCode.java)).toMatchObject({ expression: "RobotContainer.CONFIG", imports: "import frc.robot.RobotContainer;" });
    const library = { poses: [POSE], destinations: useSettingsStore.getState().robotCode };
    expect(poseReference(library, "hub", "java")).toBe("RobotContainer.HUB_SHOT");
    expect(poseImport(library, ["RobotContainer.HUB_SHOT"], "java")).toBeNull();

    // a waypoint moves: only the waypoints block changes.
    usePoseStore.setState({ poses: { [POSE.id]: { ...POSE, x: 3 } } });
    const poses = workspaceRobotFiles().files.find((entry) => entry.id === "poses")!;
    await writeRobotProject([poses]);
    const second = disk.get("frc/robot/RobotContainer.java")!;
    expect(second).toContain("HUB_SHOT = new Pose2d(3, 2.25,");
    const config = (text: string) => blockText(blockRegions(text, "java", "config").block!);
    expect(config(second)).toBe(config(first));
    expect(second.replace(/HUB_SHOT = new Pose2d\(3,/, "HUB_SHOT = new Pose2d(1.5,")).toBe(first);

    // every piece written together goes through one write of the file.
    const robot = useRobotStore.getState().config;
    useRobotStore.setState({ config: { ...robot, drivetrain: { ...robot.drivetrain, length: "27 in" } } });
    writes.length = 0;
    await writeRobotProject(workspaceRobotFiles().files);
    expect(writes).toEqual(["frc/robot/RobotContainer.java"]);
    const third = disk.get("frc/robot/RobotContainer.java")!;
    expect(config(third)).not.toBe(config(first));
    expect(blockText(blockRegions(third, "java", "poses").block!)).toBe(blockText(blockRegions(second, "java", "poses").block!));
  });

  it("stops writing one piece and leaves the others and the file as they are", async () => {
    disk.set("frc/robot/RobotContainer.java", CONTAINER);
    const file = (): TeamFile => ({ path: "frc/robot/RobotContainer.java", name: "RobotContainer.java", source: disk.get("frc/robot/RobotContainer.java")! });
    await addToFile("setup", file(), fileSpots("setup", "java", file()).at(-1)!.key);
    await addToFile("poses", file(), fileSpots("poses", "java", file()).at(-1)!.key);
    const before = disk.get("frc/robot/RobotContainer.java");
    await removeHome("setup");
    expect(useSettingsStore.getState().robotCode.java.homes).toEqual({ poses: { path: "frc/robot/RobotContainer.java", kind: "block", holder: { scope: ["frc", "robot"], classes: ["RobotContainer"] } } });
    expect(disk.get("frc/robot/RobotContainer.java")).toBe(before);
    const entry = Object.values(readTracking())[0];
    expect(entry.block).toBeUndefined();
    expect(entry.poses).toBeDefined();
    expect(workspaceRobotFiles().files.map((entry) => entry.id)).toEqual(["poses"]);
    expect(workspaceRobotFiles().pieces.find((piece) => piece.id === "setup")!.text).toContain("public static final TempoConfig CONFIG = new TempoConfig()");
  });
});

describe("Create a file", () => {
  it("writes the whole file where the dialog named it and makes it the piece's home", async () => {
    picked = "frc/robot/subsystems/DriveConfig.java";
    expect(await createFile("setup")).toBe("DriveConfig.java");
    expect(bridge).toHaveBeenCalledWith("pick_new_code_file", { codebaseDir: "/robot/src/main/java", suggested: suggestedFileName("setup", "java") });
    expect(useSettingsStore.getState().robotCode.java.homes.setup).toEqual({ path: "frc/robot/subsystems/DriveConfig.java", kind: "file", scope: "frc.robot.subsystems" });
    expect(disk.get("frc/robot/subsystems/DriveConfig.java")).toContain("package frc.robot.subsystems;");
    expect(disk.get("frc/robot/subsystems/DriveConfig.java")).toContain("public final class DriveConfig {");
    expect(workspaceRobotFiles().files.map((entry) => entry.id)).toEqual(["setup"]);
  });

  it("gives the piece no home when the dialog is cancelled or the name can't be used", async () => {
    expect(await createFile("autos")).toBeNull();
    picked = "frc/robot/my-autos.java";
    await expect(createFile("autos")).rejects.toThrow(/can't name a class/);
    picked = "frc/robot/Autos.txt";
    await expect(createFile("autos")).rejects.toThrow(/not a Java source file/);
    expect(useSettingsStore.getState().robotCode.java.homes).toEqual({});
    expect(disk.size).toBe(0);
  });

  it("names C++ whole files as headers and keeps them under include", async () => {
    useSettingsStore.getState().update({ defaultLang: "cpp", codebaseDir: "/robot/src/main/cpp" });
    picked = "cpp/Spots.cpp";
    await expect(createFile("poses")).rejects.toThrow(/header/);
    picked = "include/field/Spots.h";
    expect(await createFile("poses")).toBe("Spots.h");
    expect(useSettingsStore.getState().robotCode.cpp.homes.poses).toEqual({ path: "field/Spots.h", kind: "file" });
    expect(disk.get("include/field/Spots.h")).toContain("namespace Spots {");
  });
});
