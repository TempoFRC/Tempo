import { readFileSync } from "node:fs";
import { join } from "node:path";
import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";
import { GOOGLE_JAVA_FORMAT } from "../../test/javaFormatter";
import { defaultDestinations, destinationIssue, normalizeDestinations } from "./destinations";
import { ownFileDestinations } from "../../test/destinations";
import { fileLocation, homePath, includePath, placement } from "./where";
import { configureSnippet, INCLUDE_NOTE, setupReference } from "./configureCall";
import { blockRegions, blockSpots, blockText, withBlock, withoutBlock } from "./setupBlock";
import { addToFile, createFile, fileSpots, heldAutos, heldBlock, heldDifference, pickTeamFile, removeHome, type TeamFile } from "./homes";
import { choosePlace, moveMarkedBlock } from "./placeActions";
import { previewRobotProject, writeRobotProject } from "./projectSync";
import { workspaceRobotFiles } from "./workspaceFiles";
import { hasWritten, pieceRecord, readTracking, saveTracking, setNewCodeTracking, trackedLocation, trackingKey, useWorkspaceTracking, validTracking } from "./writtenFiles";
import { checkReadBack, useReadBackStore } from "./readBack";
import { useCodeActivity } from "./codeActivity";
import { poseImport, poseReference, workspacePoseLibrary } from "../../code/poseReferences";
import { useSettingsStore } from "../settings/settingsStore";
import { DEFAULT_ROBOT, useRobotStore } from "../robot/robotStore";
import { useBindingsStore } from "../bindings/bindingsStore";
import { useCodeSyncStore } from "../sync/syncStore";
import { setLiveUpdate, updateFile } from "../sync/liveUpdate";
import { writeCodeFileNow, writeCodeFiles } from "./codeProject";
import { inspectPlainSource } from "../sync/plainSource";
import { blockSlots } from "../sync/sourceDestinations";
import { usePoseStore, type NamedPose } from "../poses/poseStore";
import { useProjectStore } from "../../workspace/projectStore";
import { setWorkspaceActivity } from "../../workspace/activity";
import { DEPOT_RUN, DEPOT_SWEEP } from "../../code/testFixtures";
import type { Lang } from "../../planner/types";
import type { Piece } from "./destinations";

const POSE: NamedPose = { id: "hub", name: "Hub shot", kind: "waypoint", x: 1.5, y: 2.25, headingRad: 0, createdAt: 0, updatedAt: 0 } as NamedPose;

/** the robot project's files by absolute path, so a file read or written in the wrong folder is not found. */
const disk = new Map<string, string>();
const writes: string[] = [];
const dialogs: { newFile: string | null; teamFile: string | null; existed?: boolean; afterPick?: () => void } = { newFile: null, teamFile: null };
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
    return { changed: true, backupPath: command === "write_code_file" ? `/backups/${args.path.split("/").at(-1)}.bak` : null };
  }
  if (command === "pick_new_code_file") {
    if (!dialogs.newFile) return null;
    const existed = dialogs.existed ?? disk.has(`${args.codebaseDir}/${dialogs.newFile}`);
    dialogs.afterPick?.();
    return { path: dialogs.newFile, existed };
  }
  if (command === "pick_codebase_path") return dialogs.teamFile;
  if (command === "read_file") throw new Error("(os error 2)");
  return undefined;
});

const ROOTS: Record<Lang, string> = { java: "/robot/src/main/java", python: "/robot", cpp: "/robot/src/main/cpp" };

function open(lang: Lang) {
  useSettingsStore.getState().update({ defaultLang: lang, codebaseDir: ROOTS[lang] });
}

beforeEach(() => {
  localStorage.clear(); disk.clear(); writes.length = 0; dialogs.newFile = null; dialogs.teamFile = null; delete dialogs.existed; delete dialogs.afterPick; bridge.mockClear();
  vi.stubGlobal("__TAURI__", { core: { invoke: bridge } });
  setWorkspaceActivity("workspace");
  useSettingsStore.setState({ ...useSettingsStore.getInitialState(), robotCode: defaultDestinations(), codebaseDir: ROOTS.java, defaultLang: "java" }, true);
  useRobotStore.setState({ config: { ...structuredClone(DEFAULT_ROBOT) } });
  useBindingsStore.setState(useBindingsStore.getInitialState(), true);
  useCodeSyncStore.setState({ master: true, live: {}, status: {}, pending: {} });
  useReadBackStore.setState({ status: {}, removed: null, found: null });
  useWorkspaceTracking.setState({ files: {} });
  useCodeActivity.setState({ entries: [] });
  usePoseStore.setState({ poses: { [POSE.id]: POSE } });
  useProjectStore.setState({ paths: { [DEPOT_RUN.id]: structuredClone(DEPOT_RUN) }, autos: {} });
});
afterEach(() => { vi.unstubAllGlobals(); setWorkspaceActivity("workspace"); });

const lang = () => useSettingsStore.getState().defaultLang;
const homes = () => useSettingsStore.getState().robotCode[lang()].homes;
const generated = (piece: Piece) => workspaceRobotFiles().files.find((entry) => entry.id === piece)!;
/** a team file as the Add to a file dialog holds it, read from disk at its home's location. */
function team(path: string, beside?: true): TeamFile {
  const location = fileLocation(useSettingsStore.getState().codebaseDir, lang(), { path, beside });
  return { path, name: path.split("/").at(-1)!, source: disk.get(`${location.root}/${location.path}`)!, ...(beside ? { beside } : {}) };
}
const spot = (piece: Piece, file: TeamFile, label: RegExp) => fileSpots(piece, lang(), file).find((entry) => label.test(entry.label))!.key;
/** the settings as a restart loads them: the stored homes, and nothing read from the robot project yet. */
function restart() {
  const settings = useSettingsStore.getState();
  useSettingsStore.setState({ robotCode: normalizeDestinations(JSON.parse(JSON.stringify(settings.robotCode))) });
}
const count = (text: string, pattern: RegExp) => text.match(pattern)?.length ?? 0;
const speedUp = () => useProjectStore.getState().updatePath(DEPOT_RUN.id, { maxV: 3.9 });

const JAVA = `package frc.robot;

import frc.robot.subsystems.Drive;

public class RobotContainer {
    private final Drive drive = new Drive();

    public RobotContainer() {
        configureBindings();
    }

    private void configureBindings() {}

    static class Tuning {
        static final double GAIN = 2.0;
    }
}
`;
const PYTHON = `import wpilib

SPEED = 3


class RobotContainer:
    def __init__(self):
        self.x = 1


def helper():
    return SPEED
`;

describe("moving a config or waypoints block in Place", () => {
  const cases = [
    { lang: "java" as const, path: "frc/robot/RobotContainer.java", source: JAVA, first: /^End of RobotContainer/, target: /^Top of RobotContainer/ },
    { lang: "python" as const, path: "robotcontainer.py", source: PYTHON, first: /^End of the file/, target: /^After SPEED = 3/ },
  ];
  const full = (entry: (typeof cases)[number]) => `${ROOTS[entry.lang]}/${entry.path}`;

  async function addAll(entry: (typeof cases)[number]) {
    open(entry.lang);
    disk.set(full(entry), entry.source);
    await addToFile("setup", team(entry.path), spot("setup", team(entry.path), entry.first));
    await addToFile("poses", team(entry.path), spot("poses", team(entry.path), entry.first));
    await addToFile("autos", team(entry.path), spot("autos", team(entry.path), /^End of /));
  }

  it.each(cases.flatMap((entry) => (["setup", "poses"] as const).flatMap((piece) => [false, true].map((tracking) => ({ ...entry, piece, tracking })))))(
    "moves the $lang $piece block alone, with New code tracking $tracking", async (entry) => {
      if (entry.tracking) setNewCodeTracking(true);
      await addAll(entry);
      const id = entry.piece === "setup" ? "config" : "poses";
      const other = id === "config" ? "poses" : "config";
      const before = disk.get(full(entry))!;
      const spots = blockSpots(before, entry.lang, id)!;
      // the block is listed where it is, and at no other spot.
      expect(spots.own).toBeGreaterThanOrEqual(0);
      const target = spots.slots.find((slot) => entry.target.test(slot.label))!;
      expect(spots.slots.indexOf(target)).not.toBe(spots.own);
      writes.length = 0;
      await moveMarkedBlock(generated(entry.piece), target, before);
      const after = disk.get(full(entry))!;
      expect(writes).toEqual([full(entry)]);
      expect(after).not.toBe(before);
      // the block sits right after the code its spot names.
      const marker = after.indexOf(`tempo:begin ${id}\n`);
      const anchorText = entry.lang === "java" ? "public class RobotContainer {" : "SPEED = 3";
      expect(marker).toBeGreaterThan(after.indexOf(anchorText));
      expect(marker).toBeLessThan(after.indexOf(entry.lang === "java" ? "private final Drive drive" : "class RobotContainer:"));
      // only the block moved: with it taken out, the file is what it was with it taken out, other blocks and team code included.
      expect(withoutBlock(after, entry.lang, id)).toBe(withoutBlock(before, entry.lang, id));
      const text = (source: string, block: "config" | "poses") => blockText(blockRegions(source, entry.lang, block).block!);
      expect(text(after, id)).toBe(text(before, id));
      expect(text(after, other)).toBe(text(before, other));
      expect(count(after, new RegExp(`tempo:begin ${id}\\n`, "g"))).toBe(1);
      // tracking holds each block as the file has it, and still finds the autos.
      const record = readTracking()[trackedLocation(generated(entry.piece)).key];
      expect(record.block).toBe(text(after, "config"));
      expect(record.poses).toBe(text(after, "poses"));
      expect(() => inspectPlainSource(after, entry.lang, record.slices!)).not.toThrow();
      expect(blockSpots(after, entry.lang, id)!.slots[blockSpots(after, entry.lang, id)!.own].label).toMatch(entry.target);
      expect(useCodeActivity.getState().entries[0].title).toBe(`Moved the ${entry.piece === "setup" ? "robot config" : "waypoints"} in ${entry.path.split("/").at(-1)}`);
      // the next write of every piece finds each block and changes nothing.
      const previews = await previewRobotProject(workspaceRobotFiles().files);
      expect(previews.map((preview) => preview.error)).toEqual([undefined, undefined, undefined]);
      await writeRobotProject(workspaceRobotFiles().files);
      expect(disk.get(full(entry))).toBe(after);
    });

  it("makes the class a block lands in the home's and the holder's, so the call names it", async () => {
    await addAll(cases[0]);
    expect(homes().setup).toMatchObject({ holder: { scope: ["frc", "robot"], classes: ["RobotContainer"] } });
    const before = disk.get(full(cases[0]))!;
    const target = blockSpots(before, "java", "config")!.slots.find((slot) => slot.label === "End of Tuning")!;
    await moveMarkedBlock(generated("setup"), target, before);
    expect(homes().setup).toEqual({ path: "frc/robot/RobotContainer.java", kind: "block", holder: { scope: ["frc", "robot"], classes: ["RobotContainer", "Tuning"] } });
    expect(placement("setup", "java", useSettingsStore.getState().robotCode.java)!.className).toBe("Tuning");
    expect(setupReference("java", useSettingsStore.getState().robotCode.java).expression).toBe("RobotContainer.Tuning.CONFIG");
    expect(withoutBlock(disk.get(full(cases[0]))!, "java", "config")).toBe(withoutBlock(before, "java", "config"));
    // the waypoints stay where they are, under the class they were added to.
    expect(homes().poses).toMatchObject({ holder: { scope: ["frc", "robot"], classes: ["RobotContainer"] } });
  });

  it("refuses a file changed since the spot was chosen, and writes nothing", async () => {
    await addAll(cases[0]);
    const shown = disk.get(full(cases[0]))!;
    const target = blockSpots(shown, "java", "config")!.slots[0];
    disk.set(full(cases[0]), `${shown}// edited\n`);
    writes.length = 0;
    await expect(moveMarkedBlock(generated("setup"), target, shown)).rejects.toThrow(/changed since it was shown/);
    expect(writes).toEqual([]);
  });
});

const WIRING = `package frc.robot;

public class Container {
    private final Drive drive = new Drive();

    public Container() {
        configureBindings();
    }

    private void configureBindings() {}
}
`;
const ROBOT_CPP = `#include "RobotContainer.h"

RobotContainer::RobotContainer() {
  ConfigureBindings();
}

void RobotContainer::ConfigureBindings() {}
`;

describe("the class a block went into", () => {
  it.each([
    { lang: "java" as const, path: "frc/robot/Wiring.java", source: WIRING, className: "Container" },
    { lang: "cpp" as const, path: "Robot.cpp", source: ROBOT_CPP, className: "RobotContainer" },
    { lang: "python" as const, path: "robotcontainer.py", source: PYTHON, className: "RobotContainer" },
  ])("is recorded for $lang autos in a file not named for it, and later writes and Place moves use it", async ({ lang: language, path, source, className }) => {
    open(language);
    setNewCodeTracking(true);
    const full = `${ROOTS[language]}/${path}`;
    disk.set(full, source);
    await addToFile("autos", team(path), spot("autos", team(path), /^End of /));
    expect(homes().autos).toEqual({ path, kind: "block", className });
    expect(placement("autos", language, useSettingsStore.getState().robotCode[language])!.className).toBe(className);
    const first = disk.get(full)!;
    expect(count(first, /depot_?[rR]un\b[^\n]*=/g)).toBe(1);
    // a later write finds the block in that class and changes the edited line only.
    speedUp();
    await writeRobotProject([generated("autos")]);
    const second = disk.get(full)!;
    expect(second).toContain("3.9");
    const changed = second.split("\n").filter((line, index) => line !== first.split("\n")[index]);
    expect(changed).toHaveLength(1);
    // Place moves it to the start of that class's constructor.
    const [preview] = await previewRobotProject([generated("autos")]);
    expect(preview.error).toBeUndefined();
    expect(preview.spot?.now).toMatchObject({ region: "constructor", className });
    const start = blockSlots(source, language, { className }).find((slot) => /^Start of /.test(slot.label))!;
    await choosePlace(generated("autos"), start.anchor, preview.spot!.now);
    await writeRobotProject([generated("autos")]);
    const third = disk.get(full)!;
    expect(third.search(/depot_?[rR]un/)).toBeLessThan(third.search(/[cC]onfigure[bB]indings\(\);|self\.x = 1/));
    expect(count(third, /depot_?[rR]un\b[^\n]*=/g)).toBe(1);
    expect(homes().autos).toEqual({ path, kind: "block", className });
  });

  it("offers the autos the constructor of every class in the file and records the one chosen", async () => {
    const two = `${WIRING}\nclass Helper {\n    Helper() {\n        int ready = 1;\n    }\n}\n`;
    disk.set(`${ROOTS.java}/frc/robot/Wiring.java`, two);
    const labels = fileSpots("autos", "java", team("frc/robot/Wiring.java")).map((entry) => entry.label);
    expect(labels.some((label) => /^Container · End of the constructor/.test(label))).toBe(true);
    expect(labels.some((label) => /^Helper · End of the constructor/.test(label))).toBe(true);
    await addToFile("autos", team("frc/robot/Wiring.java"), spot("autos", team("frc/robot/Wiring.java"), /^Helper · End of the constructor/));
    expect(homes().autos).toEqual({ path: "frc/robot/Wiring.java", kind: "block", className: "Helper" });
    const written = disk.get(`${ROOTS.java}/frc/robot/Wiring.java`)!;
    expect(written.indexOf("depotRun")).toBeGreaterThan(written.indexOf("int ready = 1;"));
    speedUp();
    await writeRobotProject([generated("autos")]);
    expect(disk.get(`${ROOTS.java}/frc/robot/Wiring.java`)).toContain("3.9");
  });

  it("is recorded for a config block in a file with two classes, and the call names it from the stored home", async () => {
    const two = `${WIRING}\nclass DriveConstants {\n    static final double TRACK = 0.6;\n}\n`;
    disk.set(`${ROOTS.java}/frc/robot/Wiring.java`, two);
    await addToFile("setup", team("frc/robot/Wiring.java"), spot("setup", team("frc/robot/Wiring.java"), /^End of DriveConstants/));
    expect(homes().setup).toEqual({ path: "frc/robot/Wiring.java", kind: "block", holder: { scope: ["frc", "robot"], classes: ["DriveConstants"] } });
    const written = disk.get(`${ROOTS.java}/frc/robot/Wiring.java`)!;
    expect(written.indexOf("tempo:begin config\n")).toBeGreaterThan(written.indexOf("class DriveConstants {"));
    expect(setupReference("java", useSettingsStore.getState().robotCode.java).expression).toBe("DriveConstants.CONFIG");
    // after a restart the stored class names the config, not the file's name.
    restart();
    expect(setupReference("java", useSettingsStore.getState().robotCode.java).expression).toBe("DriveConstants.CONFIG");
    // a later write puts the block back in that class when the file lost it.
    disk.set(`${ROOTS.java}/frc/robot/Wiring.java`, two);
    await writeRobotProject([generated("setup")]);
    const again = disk.get(`${ROOTS.java}/frc/robot/Wiring.java`)!;
    expect(again.indexOf("tempo:begin config\n")).toBeGreaterThan(again.indexOf("class DriveConstants {"));
  });

  it("is kept for a stored block home, and a home that stores none falls back to the file's name", () => {
    const holder = { scope: ["frc", "robot"], classes: ["DriveConstants"] };
    const stored = { java: { homes: { setup: { path: "frc/robot/Wiring.java", kind: "block", holder }, autos: { path: "frc/robot/Wiring.java", kind: "block" },
      poses: { path: "frc/robot/Wiring.java", kind: "block", className: "DriveConstants" } } } };
    const { java } = normalizeDestinations(stored);
    expect(java.homes.setup).toEqual({ path: "frc/robot/Wiring.java", kind: "block", holder });
    expect(placement("setup", "java", java)!.className).toBe("DriveConstants");
    expect(placement("autos", "java", java)!.className).toBe("Wiring");
    // a class name alone is no holder: the home keeps its file, and the class is read from that.
    expect(java.homes.poses).toEqual({ path: "frc/robot/Wiring.java", kind: "block" });
    expect(placement("poses", "java", java)!.className).toBe("Wiring");
    expect(placement("autos", "python", { homes: { autos: { path: "robotcontainer.py", kind: "block" } } })!.className).toBeUndefined();
  });
});

describe("adding the autos to a file that already holds them", () => {
  const PATH = "frc/robot/RobotContainer.java";
  const FULL = `${ROOTS.java}/${PATH}`;
  const KEY = trackingKey(ROOTS.java, "java", PATH);

  async function addThenStop() {
    disk.set(FULL, JAVA);
    await addToFile("autos", team(PATH), spot("autos", team(PATH), /^End of the constructor/));
    await removeHome("autos");
  }

  it("keeps what Tempo left in the file when it stops writing, as something it no longer writes", async () => {
    await addThenStop();
    const entry = readTracking()[KEY];
    expect(entry.slices).toBeUndefined();
    expect(entry.left?.slices.map((slice) => slice.id)).toEqual(["autos-imports", "autos"]);
    expect(entry.left?.generated).toHaveProperty("depotRun");
    expect(hasWritten(entry)).toBe(false);
    expect(pieceRecord(entry, "autos")).toBeUndefined();
    expect(validTracking({ [KEY]: entry })).toEqual({ [KEY]: entry });
    expect(validTracking({ [KEY]: { left: { slices: "no" } } })).toEqual({});
    // both stores keep it when New code tracking changes.
    setNewCodeTracking(true);
    expect(readTracking()[KEY].left?.slices).toHaveLength(2);
    setNewCodeTracking(false);
    expect(readTracking()[KEY].left?.slices).toHaveLength(2);
  });

  it("takes the left-behind autos over where they are, and the next write changes only the edited line", async () => {
    await addThenStop();
    const left = disk.get(FULL)!;
    expect(heldAutos("java", team(PATH))).toEqual({ kind: "left" });
    writes.length = 0;
    await addToFile("autos", team(PATH), null);
    expect(writes).toEqual([]);
    expect(disk.get(FULL)).toBe(left);
    expect(homes().autos).toEqual({ path: PATH, kind: "block", className: "RobotContainer" });
    const entry = readTracking()[KEY];
    expect(entry.left).toBeUndefined();
    expect(entry.slices?.map((slice) => slice.id)).toEqual(["autos-imports", "autos"]);
    expect(entry.generated).toHaveProperty("depotRun");
    speedUp();
    await writeRobotProject([generated("autos")]);
    const next = disk.get(FULL)!;
    const changed = next.split("\n").filter((line, index) => line !== left.split("\n")[index]);
    expect(changed).toHaveLength(1);
    expect(changed[0]).toContain("3.9");
    expect(count(next, /Composer depotRun\b/g)).toBe(1);
  });

  const path = () => useProjectStore.getState().paths[DEPOT_RUN.id];
  /** the autos Tempo left, with one path edited in the file since. */
  async function editedSince() {
    await addThenStop();
    const edited = disk.get(FULL)!.replace(".resetOdometry(true)", ".resetOdometry(false)");
    expect(edited).not.toBe(disk.get(FULL));
    disk.set(FULL, edited);
    writes.length = 0;
    return edited;
  }

  it("asks which version stays when the file was edited since, and changes nothing until one is chosen", async () => {
    const edited = await editedSince();
    expect(heldAutos("java", team(PATH))).toEqual({ kind: "replace", names: ["depotRun"] });
    expect(await heldDifference("autos", "java", team(PATH))).toEqual({ lines: ["Different: depotRun"] });
    await expect(addToFile("autos", team(PATH), null)).rejects.toThrow("RobotContainer.java and Tempo differ. Choose which version to keep.");
    expect(writes).toEqual([]);
    expect(disk.get(FULL)).toBe(edited);
    expect(homes().autos).toBeUndefined();
    expect(readTracking()[KEY].slices).toBeUndefined();
    expect(path().resetOdometry).toBe(true);
  });

  it.each([false, true])("keeps the file's edited autos by importing them, and leaves the file as it is, with New code tracking %s", async (tracking) => {
    if (tracking) setNewCodeTracking(true);
    const edited = await editedSince();
    await addToFile("autos", team(PATH), null, "file");
    expect(path().resetOdometry).toBe(false);
    expect(writes).toEqual([]);
    expect(disk.get(FULL)).toBe(edited);
    expect(homes().autos).toEqual({ path: PATH, kind: "block", className: "RobotContainer" });
    expect(useReadBackStore.getState().status.autos).toMatchObject({ state: "imported" });
    expect(useCodeActivity.getState().entries[0].detail).toBe("Kept the file's version. The file was not changed.");
    // the workspace and the file agree, so the next write changes nothing.
    await writeRobotProject([generated("autos")]);
    expect(disk.get(FULL)).toBe(edited);
  });

  it.each([false, true])("writes Tempo's autos over the file's edited ones, keeping a backup, and leaves the workspace as it is, with New code tracking %s", async (tracking) => {
    if (tracking) setNewCodeTracking(true);
    const edited = await editedSince();
    const before = path();
    await addToFile("autos", team(PATH), null, "tempo");
    expect(writes).toEqual([FULL]);
    expect(bridge.mock.calls.filter(([command]) => command === "write_code_file").at(-1)![1].expectedContents).toBe(edited);
    // Tempo's version goes where the file's was, at its indent, and nothing else in the file changes.
    expect(disk.get(FULL)).toBe(edited.replace(".resetOdometry(false)", ".resetOdometry(true)"));
    expect(path()).toBe(before);
    expect(useCodeActivity.getState().entries[0].detail).toBe("Tempo's version replaced the code there. A backup was kept.");
  });

  it("reports a path changed in Tempo while writing was stopped, and either version can stay", async () => {
    await addThenStop();
    const left = disk.get(FULL)!;
    speedUp();
    writes.length = 0;
    expect(heldAutos("java", team(PATH))).toEqual({ kind: "left" });
    expect(await heldDifference("autos", "java", team(PATH))).toEqual({ lines: ["Different: depotRun"] });
    await expect(addToFile("autos", team(PATH), null)).rejects.toThrow(/differ\. Choose which version to keep/);
    expect(path().maxV).toBe(3.9);
    expect(writes).toEqual([]);
    // the file's version: the workspace takes the speed the file states.
    await addToFile("autos", team(PATH), null, "file");
    expect(path().maxV).toBe(DEPOT_RUN.maxV);
    expect(disk.get(FULL)).toBe(left);
    expect(writes).toEqual([]);
    // Tempo's version: the file takes the speed set in Tempo.
    await removeHome("autos");
    speedUp();
    await addToFile("autos", team(PATH), null, "tempo");
    expect(path().maxV).toBe(3.9);
    expect(disk.get(FULL)).toContain("3.9");
    expect(writes).toEqual([FULL]);
    expect(count(disk.get(FULL)!, /Composer depotRun\b/g)).toBe(1);
  });

  it("can't keep autos it can't read, says why, and still writes Tempo's over them", async () => {
    await addThenStop();
    const edited = disk.get(FULL)!.replace(".resetOdometry(true)", ".resetOdometry(atStart())");
    disk.set(FULL, edited);
    writes.length = 0;
    const difference = (await heldDifference("autos", "java", team(PATH)))!;
    expect(difference.lines).toEqual(["Different: depotRun"]);
    expect(difference.unreadable).toMatch(/depotRun/);
    await expect(addToFile("autos", team(PATH), null, "file")).rejects.toThrow(difference.unreadable!);
    expect(writes).toEqual([]);
    expect(disk.get(FULL)).toBe(edited);
    expect(homes().autos).toBeUndefined();
    expect(readTracking()[KEY].slices).toBeUndefined();
    expect(readTracking()[KEY].left?.slices).toHaveLength(2);
    await addToFile("autos", team(PATH), null, "tempo");
    expect(disk.get(FULL)).toContain(".resetOdometry(true)");
    expect(writes).toEqual([FULL]);
  });

  it("refuses a file whose own code defines the same names among other code, naming them, and writes nothing", async () => {
    const own = JAVA.replace("        configureBindings();\n",
      "        Composer depotRun = Composer.startAt(new Pose2d(0, 0, new Rotation2d(0))).to(1, 1, new Rotation2d(0));\n        configureBindings();\n"
      + "        Composer backUp = Composer.startAt(new Pose2d(1, 1, new Rotation2d(0))).to(0, 0, new Rotation2d(0));\n");
    disk.set(FULL, own);
    expect(heldAutos("java", team(PATH))).toEqual({ kind: "clash", names: ["depotRun"] });
    await expect(addToFile("autos", team(PATH), spot("autos", team(PATH), /^End of the constructor/)))
      .rejects.toThrow("RobotContainer.java already defines depotRun. Remove or rename it there, then add the autos again.");
    expect(writes).toEqual([]);
    expect(disk.get(FULL)).toBe(own);
    expect(homes().autos).toBeUndefined();
    expect(readTracking()[KEY]).toBeUndefined();
  });

  it("finds nothing to take over in a file that defines none of the names", async () => {
    disk.set(FULL, JAVA);
    expect(heldAutos("java", team(PATH))).toBeNull();
  });
});

describe("a run's footprints bound in a team's class", () => {
  const PATH = "frc/robot/RobotContainer.java";
  const FULL = `${ROOTS.java}/${PATH}`;
  const BIND = 'Tempo.commands().bind("Intake", intakeCommand, CommandEffect.set(RobotExtension.rect(0.5, 0, 0, 0)));';

  beforeEach(() => {
    useBindingsStore.setState({ bindings: { version: 1, sensors: [], commands: [{ id: "intake", label: "Intake",
      effect: { kind: "set", target: { inline: { frontM: 0.5, backM: 0, leftM: 0, rightM: 0 } } }, driveOwnership: "none",
      codeRefs: { java: "intakeCommand", python: "intake_command", cpp: "makeIntake" } }] } });
    useProjectStore.setState({ autos: { [DEPOT_SWEEP.id]: { ...structuredClone(DEPOT_SWEEP), root: { kind: "group", id: "root", type: "sequence", children: [
      { kind: "composer", id: "drive", composerId: DEPOT_RUN.id, commands: [{ id: "c", phase: "before", commandId: "intake" }] }] } } } });
  });

  it.each([[/^End of the constructor/, `        ${BIND}`], [/^As fields at the top of the class/, `    {\n        ${BIND}\n    }`]] as const)(
    "writes them where the autos go (%s), reads the file back unchanged, and holds an edit to them", async (where, written) => {
      disk.set(FULL, JAVA);
      await addToFile("autos", team(PATH), spot("autos", team(PATH), where));
      const file = disk.get(FULL)!;
      expect(file).toContain(written);
      expect(file.indexOf(BIND)).toBeLessThan(file.indexOf("Setlist depotSweep"));
      await checkReadBack();
      expect(useReadBackStore.getState().status.autos ?? null).toBeNull();
      // the next write leaves the file as it is.
      writes.length = 0;
      await writeRobotProject([generated("autos")]);
      expect(disk.get(FULL)).toBe(file);
      disk.set(FULL, file.replace("rect(0.5, 0, 0, 0)", "rect(0.7, 0, 0, 0)"));
      await checkReadBack();
      expect(useReadBackStore.getState().status.autos).toMatchObject({ state: "blocked" });
    });
});

describe("C++ headers where the team keeps them", () => {
  const root = ROOTS.cpp;

  it("keeps where a picked file is and finds it there again", () => {
    const cases: [string, { path: string; beside?: true }, string][] = [
      ["include/subsystems/Drive.h", { path: "subsystems/Drive.h" }, "/robot/src/main/include/subsystems/Drive.h"],
      ["cpp/subsystems/Drive.h", { path: "subsystems/Drive.h", beside: true }, "/robot/src/main/cpp/subsystems/Drive.h"],
      ["cpp/Drive.hpp", { path: "Drive.hpp", beside: true }, "/robot/src/main/cpp/Drive.hpp"],
      ["cpp/RobotContainer.cpp", { path: "RobotContainer.cpp" }, "/robot/src/main/cpp/RobotContainer.cpp"],
    ];
    for (const [picked, home, onDisk] of cases) {
      expect(homePath(root, "cpp", picked)).toEqual(home);
      const location = fileLocation(root, "cpp", home);
      expect(`${location.root}/${location.path}`).toBe(onDisk);
    }
    // any other code folder holds every file picked in it, headers too.
    expect(homePath("/robot/code", "cpp", "lib/Drive.h")).toEqual({ path: "lib/Drive.h" });
    expect(fileLocation("/robot/code", "cpp", { path: "lib/Drive.h" })).toEqual({ root: "/robot/code", path: "lib/Drive.h" });
    expect(homePath("/robot/src/main/java", "java", "frc/robot/Constants.java")).toEqual({ path: "frc/robot/Constants.java" });
    // a stored home carries the mark only when it has it; one without names a header under include.
    expect(normalizeDestinations({ cpp: { homes: { poses: { path: "Spots.h", kind: "file" }, setup: { path: "Drive.h", kind: "block", beside: true } } } }).cpp.homes)
      .toEqual({ poses: { path: "Spots.h", kind: "file" }, setup: { path: "Drive.h", kind: "block", beside: true } });
  });

  it("refuses what GradleRIO would not build, and says why", async () => {
    expect(() => homePath(root, "cpp", "include/Drive.cpp")).toThrow("GradleRIO compiles sources only from src/main/cpp. Pick a source file there.");
    expect(() => homePath(root, "cpp", "deploy/Drive.h")).toThrow("GradleRIO builds only src/main/cpp and src/main/include. Pick a file in one of them.");
    expect(() => homePath(root, "cpp", "java/Drive.cpp")).toThrow(/only src\/main\/cpp and src\/main\/include/);
    open("cpp");
    dialogs.newFile = "cpp/Spots.cpp";
    await expect(createFile("poses")).rejects.toThrow("Tempo writes C++ code to a header. Name it .h or .hpp.");
    dialogs.newFile = "include/Spots.cpp";
    await expect(createFile("poses")).rejects.toThrow(/compiles sources only from src\/main\/cpp/);
    dialogs.teamFile = "test/RobotTest.cpp";
    await expect(pickTeamFile("autos")).rejects.toThrow(/only src\/main\/cpp and src\/main\/include/);
    expect(homes()).toEqual({});
    expect(disk.size).toBe(0);
  });

  it("writes a waypoints header beside the sources, and autos in a subfolder include it by the path from their folder", async () => {
    open("cpp");
    dialogs.newFile = "cpp/field/Spots.h";
    expect(await createFile("poses")).toBe("Spots.h");
    expect(homes().poses).toEqual({ path: "field/Spots.h", kind: "file", beside: true });
    expect([...disk.keys()]).toEqual(["/robot/src/main/cpp/field/Spots.h"]);
    expect(disk.get("/robot/src/main/cpp/field/Spots.h")).toContain("namespace Spots {");
    disk.set("/robot/src/main/cpp/subsystems/Robot.cpp", ROBOT_CPP);
    dialogs.teamFile = "cpp/subsystems/Robot.cpp";
    const picked = (await pickTeamFile("autos"))!;
    expect(picked).toMatchObject({ path: "subsystems/Robot.cpp", name: "Robot.cpp" });
    await addToFile("autos", picked, spot("autos", picked, /^End of the constructor/));
    const library = { poses: [POSE], destinations: useSettingsStore.getState().robotCode };
    expect(poseImport(library, ["Spots::kHubShot"], "cpp")).toBe('#include "../field/Spots.h"');
    // tracking keys the header where it is, and a preview and a read-back find it there.
    const poses = generated("poses");
    expect(trackedLocation(poses)).toMatchObject({ root: "/robot/src/main/cpp", path: "field/Spots.h" });
    expect(readTracking()[trackingKey("/robot/src/main/cpp", "cpp", "field/Spots.h")]?.text).toBe(disk.get("/robot/src/main/cpp/field/Spots.h"));
    const [preview] = await previewRobotProject([poses]);
    expect(preview).toMatchObject({ location: { root: "/robot/src/main/cpp", path: "field/Spots.h" }, source: disk.get("/robot/src/main/cpp/field/Spots.h") });
    expect(preview.error).toBeUndefined();
    disk.set("/robot/src/main/cpp/field/Spots.h", disk.get("/robot/src/main/cpp/field/Spots.h")!.replace("units::meter_t{1.5}", "units::meter_t{3.25}"));
    await checkReadBack(["poses"]);
    expect(usePoseStore.getState().poses.hub.x).toBe(3.25);
    // a later write goes to the same file and creates none under include.
    usePoseStore.setState({ poses: { [POSE.id]: { ...POSE, x: 4 } } });
    await writeRobotProject([generated("poses")]);
    expect(disk.get("/robot/src/main/cpp/field/Spots.h")).toContain("units::meter_t{4}");
    expect([...disk.keys()].sort()).toEqual(["/robot/src/main/cpp/field/Spots.h", "/robot/src/main/cpp/subsystems/Robot.cpp"]);
  });

  it("names a header beside the sources from each including file, and one under include by its path there", () => {
    const beside = { path: "field/Spots.h", beside: true };
    expect(includePath(beside, { path: "Robot.cpp" })).toBe("field/Spots.h");
    expect(includePath(beside, { path: "field/Autos.cpp" })).toBe("Spots.h");
    expect(includePath(beside, { path: "subsystems/drive/Autos.cpp" })).toBe("../../field/Spots.h");
    expect(includePath(beside, { path: "autos/Autos.h" })).toBe("../../cpp/field/Spots.h");
    expect(includePath(beside, { path: "autos/Autos.h", beside: true })).toBe("../field/Spots.h");
    expect(includePath(beside)).toBe("field/Spots.h");
    expect(includePath({ path: "field/Spots.h" }, { path: "subsystems/Autos.cpp" })).toBe("field/Spots.h");
    const cpp = { homes: { poses: { path: "field/Spots.h", kind: "file" as const }, autos: { path: "subsystems/Robot.cpp", kind: "block" as const } } };
    expect(poseImport({ poses: [POSE], destinations: { cpp } }, ["Spots::kHubShot"], "cpp")).toBe('#include "field/Spots.h"');
  });

  it("writes the configure call's include of a config header beside the sources relative to the source folder, and says so", () => {
    const beside = { homes: { setup: { path: "drive/DriveConfig.h", kind: "file" as const, beside: true as const } } };
    expect(setupReference("cpp", beside)).toMatchObject({ expression: "DriveConfig::kConfig", imports: '#include "drive/DriveConfig.h"', fromSources: true });
    const snippet = configureSnippet("cpp", "2026", beside);
    expect(snippet.fromSources).toBe(true);
    expect(snippet.call).toContain(`// ${INCLUDE_NOTE}`);
    const under = configureSnippet("cpp", "2026", { homes: { setup: { path: "drive/DriveConfig.h", kind: "file" } } });
    expect(under.fromSources).toBeUndefined();
    expect(under.call).not.toContain(INCLUDE_NOTE);
    expect(under.imports).toContain('#include "drive/DriveConfig.h"');
  });
});

const withoutMarkers = (text: string) => text.split("\n").filter((line) => !/tempo:(?:begin|end) /.test(line)).join("\n");

describe("taking over a block a file already holds", () => {
  const PATH = "frc/robot/RobotContainer.java";
  const FULL = `${ROOTS.java}/${PATH}`;
  const KEY = trackingKey(ROOTS.java, "java", PATH);
  const DEPOT: NamedPose = { ...POSE, id: "depot", name: "Depot" };
  const mass = () => useRobotStore.getState().config.mass;
  const lastWrite = () => bridge.mock.calls.filter(([command]) => command === "write_code_file").at(-1)![1];

  async function addThenStop(piece: "setup" | "poses") {
    disk.set(FULL, JAVA);
    await addToFile(piece, team(PATH), spot(piece, team(PATH), /^End of RobotContainer/));
    await removeHome(piece);
    writes.length = 0;
  }
  /** the block Tempo left, with `from` changed to `to` in the file since. */
  async function editedSince(piece: "setup" | "poses", from: string, to: string) {
    await addThenStop(piece);
    const edited = disk.get(FULL)!.replace(from, to);
    expect(edited).not.toBe(disk.get(FULL));
    disk.set(FULL, edited);
    return edited;
  }
  /** nothing a take-over would change has changed. */
  function untouched(piece: "setup" | "poses", file: string) {
    expect(writes).toEqual([]);
    expect(disk.get(FULL)).toBe(file);
    expect(homes()[piece]).toBeUndefined();
    expect(readTracking()[KEY]).toBeUndefined();
  }

  it.each(["setup", "poses"] as const)("takes a %s block that is as Tempo would write it without asking and without writing", async (piece) => {
    await addThenStop(piece);
    const left = disk.get(FULL)!;
    expect(heldBlock(piece, "java", team(PATH))).toEqual({ kind: "block" });
    expect(await heldDifference(piece, "java", team(PATH))).toBeNull();
    await addToFile(piece, team(PATH), null);
    expect(writes).toEqual([]);
    expect(disk.get(FULL)).toBe(left);
    expect(homes()[piece]).toMatchObject({ path: PATH, kind: "block" });
    expect(useCodeActivity.getState().entries[0].detail).toBe("The file was not changed.");
    expect(await checkReadBack(["config", "poses"])).toBe(true);
    expect(useReadBackStore.getState().status).toEqual({});
  });

  it("takes a config block that states Tempo's config in other words without asking", async () => {
    // the block without Tempo's comment line, and laid out differently.
    await addThenStop("setup");
    const lines = disk.get(FULL)!.split("\n");
    const note = lines.findIndex((line) => line.includes("Tempo's GUI writes this block"));
    expect(note).toBeGreaterThan(0);
    const reworded = [...lines.slice(0, note), ...lines.slice(note + 1)].join("\n").replace(".withMass(54)", ".withMass( 54 )");
    disk.set(FULL, reworded);
    expect(await heldDifference("setup", "java", team(PATH))).toBeNull();
    await addToFile("setup", team(PATH), null);
    expect(writes).toEqual([]);
    expect(disk.get(FULL)).toBe(reworded);
    expect(mass()).toBe(DEFAULT_ROBOT.mass);
  });

  it("asks which config stays when the file's was edited since, and changes nothing until one is chosen", async () => {
    const edited = await editedSince("setup", ".withMass(54)", ".withMass(51)");
    expect(heldBlock("setup", "java", team(PATH))).toEqual({ kind: "block" });
    const difference = (await heldDifference("setup", "java", team(PATH)))!;
    expect(difference.unreadable).toBeUndefined();
    expect(difference.lines).toHaveLength(1);
    expect(difference.lines[0]).toMatch(/^Robot mass: 54 kg in Tempo, 51 kg in RobotContainer\.java$/);
    await expect(addToFile("setup", team(PATH), null)).rejects.toThrow("RobotContainer.java and Tempo differ. Choose which version to keep.");
    untouched("setup", edited);
    expect(mass()).toBe(DEFAULT_ROBOT.mass);
  });

  it("keeps the file's edited config by importing it, and leaves the file as it is", async () => {
    const edited = await editedSince("setup", ".withMass(54)", ".withMass(51)");
    await addToFile("setup", team(PATH), null, "file");
    expect(mass()).toBe("51 kg");
    expect(writes).toEqual([]);
    expect(disk.get(FULL)).toBe(edited);
    expect(homes().setup).toMatchObject({ path: PATH, kind: "block" });
    expect(useReadBackStore.getState().status.config).toMatchObject({ state: "imported" });
    expect(useCodeActivity.getState().entries[0].detail).toBe("Kept the file's version. The file was not changed.");
    await writeRobotProject([generated("setup")]);
    expect(disk.get(FULL)).toBe(edited);
  });

  it("writes Tempo's config over the file's edited one, keeping a backup, and leaves the workspace as it is", async () => {
    const edited = await editedSince("setup", ".withMass(54)", ".withMass(51)");
    const before = useRobotStore.getState().config;
    await addToFile("setup", team(PATH), null, "tempo");
    expect(writes).toEqual([FULL]);
    expect(lastWrite().expectedContents).toBe(edited);
    expect(disk.get(FULL)).toBe(edited.replace(".withMass(51)", ".withMass(54)"));
    expect(useRobotStore.getState().config).toBe(before);
    expect(useCodeActivity.getState().entries[0].detail).toBe("Tempo's version replaced the code there. A backup was kept.");
    expect(await checkReadBack(["config"])).toBe(true);
    expect(useReadBackStore.getState().status.config ?? null).toBeNull();
    expect(useRobotStore.getState().config).toBe(before);
  });

  it("reports a config changed in Tempo while writing was stopped, and either version can stay", async () => {
    await addThenStop("setup");
    const left = disk.get(FULL)!;
    const heavier = () => useRobotStore.setState({ config: { ...useRobotStore.getState().config, mass: "60 kg" } });
    heavier();
    expect((await heldDifference("setup", "java", team(PATH)))!.lines).toEqual(["Robot mass: 60 kg in Tempo, 54 kg in RobotContainer.java"]);
    await expect(addToFile("setup", team(PATH), null)).rejects.toThrow(/differ\. Choose which version to keep/);
    untouched("setup", left);
    expect(mass()).toBe("60 kg");
    await addToFile("setup", team(PATH), null, "file");
    expect(mass()).toBe("54 kg");
    expect(disk.get(FULL)).toBe(left);
    expect(writes).toEqual([]);
    await removeHome("setup");
    heavier();
    await addToFile("setup", team(PATH), null, "tempo");
    expect(mass()).toBe("60 kg");
    expect(disk.get(FULL)).toBe(left.replace(".withMass(54)", ".withMass(60)"));
    expect(writes).toEqual([FULL]);
  });

  it("can't keep a config it can't read, says why, and still writes Tempo's over it", async () => {
    const edited = await editedSince("setup", ".withMass(54)", ".withMass(new TempoConfig().mass())");
    const difference = (await heldDifference("setup", "java", team(PATH)))!;
    expect(difference.lines).toEqual(["The robot config differs."]);
    expect(difference.unreadable).toBeTruthy();
    await expect(addToFile("setup", team(PATH), null, "file")).rejects.toThrow(difference.unreadable!);
    untouched("setup", edited);
    await addToFile("setup", team(PATH), null, "tempo");
    expect(disk.get(FULL)).toBe(edited.replace(".withMass(new TempoConfig().mass())", ".withMass(54)"));
    expect(lastWrite().expectedContents).toBe(edited);
    expect(mass()).toBe(DEFAULT_ROBOT.mass);
  });

  it("asks which waypoints stay when the file's were edited since, and changes nothing until one is chosen", async () => {
    const edited = await editedSince("poses", "new Pose2d(1.5, 2.25,", "new Pose2d(1.75, 2.25,");
    expect(await heldDifference("poses", "java", team(PATH))).toEqual({ lines: ["Different: HUB_SHOT"] });
    await expect(addToFile("poses", team(PATH), null)).rejects.toThrow("RobotContainer.java and Tempo differ. Choose which version to keep.");
    untouched("poses", edited);
    expect(usePoseStore.getState().poses.hub.x).toBe(1.5);
  });

  it("keeps the file's edited waypoints by importing them, and leaves the file as it is", async () => {
    const edited = await editedSince("poses", "new Pose2d(1.5, 2.25,", "new Pose2d(1.75, 2.25,");
    await addToFile("poses", team(PATH), null, "file");
    expect(usePoseStore.getState().poses.hub.x).toBe(1.75);
    expect(writes).toEqual([]);
    expect(disk.get(FULL)).toBe(edited);
    expect(useReadBackStore.getState().status.poses).toMatchObject({ state: "imported" });
    await writeRobotProject([generated("poses")]);
    expect(disk.get(FULL)).toBe(edited);
  });

  it("writes Tempo's waypoints over the file's edited ones, keeping a backup, and leaves the workspace as it is", async () => {
    const edited = await editedSince("poses", "new Pose2d(1.5, 2.25,", "new Pose2d(1.75, 2.25,");
    const before = usePoseStore.getState().poses;
    await addToFile("poses", team(PATH), null, "tempo");
    expect(writes).toEqual([FULL]);
    expect(lastWrite().expectedContents).toBe(edited);
    expect(disk.get(FULL)).toBe(edited.replace("new Pose2d(1.75, 2.25,", "new Pose2d(1.5, 2.25,"));
    expect(usePoseStore.getState().poses).toBe(before);
    expect(await checkReadBack(["poses"])).toBe(true);
    expect(usePoseStore.getState().poses).toBe(before);
  });

  it("reports a waypoint added in Tempo while writing was stopped, and either version can stay", async () => {
    await addThenStop("poses");
    const left = disk.get(FULL)!;
    const addDepot = () => usePoseStore.setState({ poses: { ...usePoseStore.getState().poses, [DEPOT.id]: DEPOT } });
    addDepot();
    expect(await heldDifference("poses", "java", team(PATH))).toEqual({ lines: ["Only in Tempo: DEPOT"] });
    await expect(addToFile("poses", team(PATH), null)).rejects.toThrow(/differ\. Choose which version to keep/);
    untouched("poses", left);
    expect(Object.keys(usePoseStore.getState().poses)).toEqual(["hub", "depot"]);
    // the file's version: the waypoint the file does not declare leaves the workspace, by the choice made.
    await addToFile("poses", team(PATH), null, "file");
    expect(Object.keys(usePoseStore.getState().poses)).toEqual(["hub"]);
    expect(disk.get(FULL)).toBe(left);
    expect(writes).toEqual([]);
    // Tempo's version: the file declares the added waypoint.
    await removeHome("poses");
    addDepot();
    await addToFile("poses", team(PATH), null, "tempo");
    expect(Object.keys(usePoseStore.getState().poses)).toEqual(["hub", "depot"]);
    expect(disk.get(FULL)).toMatch(/Pose2d DEPOT = /);
    expect(disk.get(FULL)).toMatch(/Pose2d HUB_SHOT = /);
    expect(writes).toEqual([FULL]);
  });

  it("can't keep waypoints it can't read, says why, and still writes Tempo's over them", async () => {
    await addThenStop("poses");
    const edited = disk.get(FULL)!.replace(/^(\s*)(public static final Pose2d HUB_SHOT = [^\n]*\n)/m, "$1$2$1static final int SPOTS = 1;\n");
    expect(edited).not.toBe(disk.get(FULL));
    disk.set(FULL, edited);
    const difference = (await heldDifference("poses", "java", team(PATH)))!;
    expect(difference.unreadable).toBe("Only the poses in RobotContainer.java can be edited outside Tempo.");
    await expect(addToFile("poses", team(PATH), null, "file")).rejects.toThrow(difference.unreadable!);
    untouched("poses", edited);
    await addToFile("poses", team(PATH), null, "tempo");
    expect(disk.get(FULL)).not.toContain("SPOTS");
    expect(lastWrite().expectedContents).toBe(edited);
    expect(usePoseStore.getState().poses.hub.x).toBe(1.5);
  });

  it("puts the file and the record back when the import of the file's version fails", async () => {
    usePoseStore.setState({ poses: { ...usePoseStore.getState().poses, [DEPOT.id]: DEPOT } });
    useSettingsStore.getState().update({ robotCode: defaultDestinations() });
    const own = JAVA.replace("    private final Drive drive", "    public static final Pose2d HUB_SHOT = new Pose2d(9, 2.25, new Rotation2d(0));\n    private final Drive drive");
    disk.set(FULL, own);
    const picked = team(PATH);
    // a path takes up the waypoint the file does not declare after the dialog compared the two.
    const linked = structuredClone(DEPOT_RUN);
    linked.waypoints[0] = { ...linked.waypoints[0], poseId: DEPOT.id };
    const original = useProjectStore.getState().paths;
    expect((await heldDifference("poses", "java", picked))!.unreadable).toBeUndefined();
    useProjectStore.setState({ paths: { [DEPOT_RUN.id]: linked } });
    await expect(addToFile("poses", picked, null, "file")).rejects.toThrow(/still uses it/);
    useProjectStore.setState({ paths: original });
    expect(disk.get(FULL)).toBe(own);
    expect(homes().poses).toBeUndefined();
    expect(readTracking()[KEY]).toBeUndefined();
    expect(usePoseStore.getState().poses.hub.x).toBe(1.5);
  });
});

describe("the class a config or waypoints block is in, after a restart", () => {
  const HEADER = "#pragma once\n\nnamespace team {\nstruct Constants {\n  static constexpr double kGain = 2.0;\n};\n}\n";
  const FIELD = "package frc.lib;\n\npublic class Field {\n    public static class Spots {\n        static final int COUNT = 1;\n    }\n}\n";

  it("names a C++ block by its namespaces, with nothing read from the project", async () => {
    open("cpp");
    disk.set("/robot/src/main/include/Constants.h", HEADER);
    await addToFile("poses", team("Constants.h"), spot("poses", team("Constants.h"), /^End of Constants/));
    await addToFile("setup", team("Constants.h"), spot("setup", team("Constants.h"), /^End of Constants/));
    expect(homes().poses).toEqual({ path: "Constants.h", kind: "block", holder: { scope: ["team"], classes: ["Constants"] } });
    restart();
    expect(poseReference(workspacePoseLibrary(), "hub", "cpp")).toBe("team::Constants::kHubShot");
    expect(setupReference("cpp", useSettingsStore.getState().robotCode.cpp).expression).toBe("team::Constants::kConfig");
  });

  it("names a Java block in a nested class of another package through its outer class, and imports that", async () => {
    disk.set(`${ROOTS.java}/frc/lib/Field.java`, FIELD);
    useSettingsStore.getState().update({ robotCode: { ...useSettingsStore.getState().robotCode, java: { homes: { autos: { path: "frc/robot/TempoPaths.java", kind: "file", scope: "frc.robot" } } } } });
    await addToFile("poses", team("frc/lib/Field.java"), spot("poses", team("frc/lib/Field.java"), /^End of Spots/));
    await addToFile("setup", team("frc/lib/Field.java"), spot("setup", team("frc/lib/Field.java"), /^End of Spots/));
    expect(homes().setup).toEqual({ path: "frc/lib/Field.java", kind: "block", holder: { scope: ["frc", "lib"], classes: ["Field", "Spots"] } });
    restart();
    const library = workspacePoseLibrary();
    expect(poseReference(library, "hub", "java")).toBe("Field.Spots.HUB_SHOT");
    expect(poseImport(library, ["HUB_SHOT"], "java")).toBe("import frc.lib.Field;");
    const reference = setupReference("java", useSettingsStore.getState().robotCode.java);
    expect(reference.expression).toBe("Field.Spots.CONFIG");
    expect(reference.imports).toBe("import frc.lib.Field;");
  });

  it("follows the file when a write or a preview reads another class or namespace around the block", async () => {
    open("cpp");
    disk.set("/robot/src/main/include/Constants.h", HEADER);
    await addToFile("poses", team("Constants.h"), spot("poses", team("Constants.h"), /^End of Constants/));
    disk.set("/robot/src/main/include/Constants.h", disk.get("/robot/src/main/include/Constants.h")!.replace("namespace team {", "namespace frc2 {"));
    await previewRobotProject(workspaceRobotFiles().files);
    expect(homes().poses).toEqual({ path: "Constants.h", kind: "block", holder: { scope: ["frc2"], classes: ["Constants"] } });
    disk.set("/robot/src/main/include/Constants.h", disk.get("/robot/src/main/include/Constants.h")!.replace("struct Constants {", "struct Field {"));
    await writeRobotProject(workspaceRobotFiles().files);
    expect(homes().poses).toEqual({ path: "Constants.h", kind: "block", holder: { scope: ["frc2"], classes: ["Field"] } });
    expect(poseReference(workspacePoseLibrary(), "hub", "cpp")).toBe("frc2::Field::kHubShot");
  });

  it("keeps a stored holder that is well formed and drops one that is not", () => {
    const home = (holder: unknown) => normalizeDestinations({ java: { homes: { poses: { path: "frc/lib/Field.java", kind: "block", holder } } } }).java.homes.poses;
    expect(home({ scope: ["frc", "lib"], classes: ["Field", "Spots"] })).toEqual({ path: "frc/lib/Field.java", kind: "block", holder: { scope: ["frc", "lib"], classes: ["Field", "Spots"] } });
    for (const bad of [{ scope: ["frc"], classes: [] }, { scope: "frc", classes: ["Field"] }, { scope: ["a-b"], classes: ["Field"] }, { scope: [], classes: ["Field", 3] }, "Field", null]) {
      expect(home(bad)).toEqual({ path: "frc/lib/Field.java", kind: "block" });
    }
    // the autos' block is in a constructor of one class, which its home names; a whole file has no holder.
    const stored = normalizeDestinations({ java: { homes: {
      autos: { path: "frc/robot/Wiring.java", kind: "block", className: "Container", holder: { scope: [], classes: ["Container"] } },
      setup: { path: "frc/robot/TempoSetup.java", kind: "file", holder: { scope: [], classes: ["TempoSetup"] } } } } }).java.homes;
    expect(stored.autos).toEqual({ path: "frc/robot/Wiring.java", kind: "block", className: "Container" });
    expect(stored.setup).toEqual({ path: "frc/robot/TempoSetup.java", kind: "file" });
  });
});

describe("a waypoints block cut and pasted into another class by hand", () => {
  const FIELD = "package frc.robot;\n\npublic class Field {\n    static final int COUNT = 1;\n\n    public static class Spots {\n        static final int MORE = 2;\n    }\n}\n";
  const HEADER = "#pragma once\n\nnamespace team {\nstruct Constants {\n  static constexpr double kGain = 2.0;\n};\nstruct Spots {\n  int count = 1;\n};\n}\n";
  const cases = [
    { lang: "java" as const, poses: "frc/robot/Field.java", source: FIELD, autos: "frc/robot/RobotContainer.java", container: JAVA, first: /^End of Field/, into: "        static final int MORE = 2;\n",
      from: { holder: { scope: ["frc", "robot"], classes: ["Field"] }, name: "Field.HUB_SHOT" },
      to: { holder: { scope: ["frc", "robot"], classes: ["Field", "Spots"] }, name: "Field.Spots.HUB_SHOT" } },
    { lang: "cpp" as const, poses: "Constants.h", source: HEADER, autos: "Robot.cpp", container: ROBOT_CPP, first: /^End of Constants/, into: "  int count = 1;\n",
      from: { holder: { scope: ["team"], classes: ["Constants"] }, name: "team::Constants::kHubShot" },
      to: { holder: { scope: ["team"], classes: ["Spots"] }, name: "team::Spots::kHubShot" } },
  ];
  type Case = (typeof cases)[number];
  const posesFull = (entry: Case) => { const at = fileLocation(ROOTS[entry.lang], entry.lang, { path: entry.poses }); return `${at.root}/${at.path}`; };
  const autosFull = (entry: Case) => `${ROOTS[entry.lang]}/${entry.autos}`;

  /** the waypoints in a class of one file and the autos in another, with an auto that drives to the saved waypoint. */
  async function written(entry: Case) {
    open(entry.lang);
    useProjectStore.setState({ autos: { shoot: { id: "shoot", name: "Shoot", createdAt: 0, updatedAt: 0, startPose: null, resetOdometry: true, semanticRevision: 0,
      root: { kind: "group", id: "root", type: "sequence", children: [{ kind: "composer", id: "run", composerId: DEPOT_RUN.id },
        { kind: "to", id: "to-hub", x: POSE.x, y: POSE.y, headingRad: 0, poseId: POSE.id }] } } } });
    disk.set(posesFull(entry), entry.source);
    disk.set(autosFull(entry), entry.container);
    await addToFile("poses", team(entry.poses), spot("poses", team(entry.poses), entry.first));
    await addToFile("autos", team(entry.autos), spot("autos", team(entry.autos), /^End of the constructor/));
    expect(homes().poses).toMatchObject({ holder: entry.from.holder });
    expect(disk.get(autosFull(entry))).toContain(entry.from.name);
  }
  /** the marked block, with its marker lines, moved in the file as an editor's cut and paste moves it. */
  function moveByHand(entry: Case) {
    const lines = disk.get(posesFull(entry))!.split(/(?<=\n)/);
    const first = lines.findIndex((line) => /tempo:begin poses\n/.test(line)), last = lines.findIndex((line) => /tempo:end poses\n/.test(line));
    const block = lines.splice(first, last - first + 1);
    lines.splice(lines.indexOf(entry.into) + 1, 0, ...block);
    disk.set(posesFull(entry), lines.join(""));
    expect(blockRegions(disk.get(posesFull(entry))!, entry.lang, "poses").block).toBeDefined();
  }

  it.each(cases)("is named by the class it is in now when Live update writes the $lang autos, with no preview read", async (entry) => {
    await written(entry);
    await setLiveUpdate("autos", true);
    moveByHand(entry);
    const moved = disk.get(posesFull(entry));
    speedUp();
    writes.length = 0;
    await updateFile("autos");
    expect(useCodeSyncStore.getState().status.autos).toMatchObject({ state: "synced" });
    expect(writes).toEqual([autosFull(entry)]);
    const autos = disk.get(autosFull(entry))!;
    expect(autos).toContain("3.9");
    expect(autos).toContain(entry.to.name);
    expect(autos).not.toContain(entry.from.name);
    expect(homes().poses).toMatchObject({ path: entry.poses, kind: "block", holder: entry.to.holder });
    expect(disk.get(posesFull(entry))).toBe(moved);
  });

  it.each(cases)("is named by the class it is in now when the $lang autos are written by hand", async (entry) => {
    await written(entry);
    moveByHand(entry);
    speedUp();
    await writeCodeFileNow(generated("autos"));
    expect(disk.get(autosFull(entry))).toContain(entry.to.name);
    expect(disk.get(autosFull(entry))).not.toContain(entry.from.name);
    expect(homes().poses).toMatchObject({ holder: entry.to.holder });
  });

  it("is named by the class it is in now by every file of one batch of writes, none of which the correction stops", async () => {
    const entry = cases[0];
    await written(entry);
    moveByHand(entry);
    speedUp();
    const report = await writeCodeFiles(workspaceRobotFiles().files);
    expect(report.failed).toEqual([]);
    expect(report.written).toEqual(["RobotContainer.java", "Field.java"]);
    expect(disk.get(autosFull(entry))).toContain(entry.to.name);
    expect(homes().poses).toMatchObject({ holder: entry.to.holder });
  });

  it("keeps the class its home stores while its file can't be read, and the autos are still written", async () => {
    const entry = cases[0];
    await written(entry);
    await setLiveUpdate("autos", true);
    disk.delete(posesFull(entry));
    speedUp();
    writes.length = 0;
    await updateFile("autos");
    expect(useCodeSyncStore.getState().status.autos).toMatchObject({ state: "synced" });
    expect(writes).toEqual([autosFull(entry)]);
    expect(disk.get(autosFull(entry))).toContain("3.9");
    expect(disk.get(autosFull(entry))).toContain(entry.from.name);
    expect(homes().poses).toMatchObject({ holder: entry.from.holder });
  });
});

describe("adding the config or the waypoints to a file that already defines them", () => {
  const PATH = "frc/robot/RobotContainer.java";
  const FULL = `${ROOTS.java}/${PATH}`;
  const member = (indent: string) => {
    const text = workspaceRobotFiles().pieces.find((piece) => piece.id === "setup")!.text;
    return text.slice(text.search(/^(?:public static final TempoConfig|CONFIG =|inline const) /m)).split("\n").map((line) => line ? indent + line : line).join("\n");
  };

  it("takes a pasted Java CONFIG as its block without changing the code, and never writes a second one", async () => {
    useSettingsStore.getState().update({ robotCode: defaultDestinations() });
    const own = JAVA.replace("    static class Tuning {", `${member("    ").replace(".withMass(54)", ".withMass(51)")}\n\n    static class Tuning {`);
    expect(count(own, /TempoConfig CONFIG =/g)).toBe(1);
    disk.set(FULL, own);
    expect(heldBlock("setup", "java", team(PATH))).toEqual({ kind: "replace", names: ["CONFIG"] });
    await addToFile("setup", team(PATH), null, "file");
    expect(useRobotStore.getState().config.mass).toBe("51 kg");
    expect(useCodeActivity.getState().entries[0].detail).toBe("Kept the file's version and added Tempo's marker comments. A backup was kept.");
    const wrapped = disk.get(FULL)!;
    expect(writes).toEqual([FULL]);
    expect(withoutMarkers(wrapped)).toBe(own);
    const region = blockRegions(wrapped, "java", "config").block!;
    expect(blockText(region)).toMatch(/^public static final TempoConfig CONFIG = new TempoConfig\(\)[\s\S]*;$/);
    expect(homes().setup).toEqual({ path: PATH, kind: "block", holder: { scope: ["frc", "robot"], classes: ["RobotContainer"] } });
    expect(await checkReadBack(["config"])).toBe(true);
    expect(useRobotStore.getState().config.mass).toBe("51 kg");
    await writeRobotProject([generated("setup")]);
    expect(count(disk.get(FULL)!, /TempoConfig CONFIG =/g)).toBe(1);
    expect(disk.get(FULL)).toContain(".withMass(51)");
  });

  it("takes a Python module's CONFIG and a run of waypoint constants the same way", async () => {
    open("python");
    useSettingsStore.getState().update({ robotCode: defaultDestinations() });
    const own = `${PYTHON}\n\n${member("")}\n\n\nHUB_SHOT = Pose2d(9, 2.25, Rotation2d(0))\n`;
    disk.set("/robot/robotcontainer.py", own);
    expect(heldBlock("setup", "python", team("robotcontainer.py"))).toEqual({ kind: "replace", names: ["CONFIG"] });
    expect(heldBlock("poses", "python", team("robotcontainer.py"))).toEqual({ kind: "replace", names: ["HUB_SHOT"] });
    // the config constant is as Tempo would write it, so no version is asked for; the constant differs.
    expect(await heldDifference("setup", "python", team("robotcontainer.py"))).toBeNull();
    await addToFile("setup", team("robotcontainer.py"), null);
    expect(await heldDifference("poses", "python", team("robotcontainer.py"))).toEqual({ lines: ["Different: HUB_SHOT"] });
    await addToFile("poses", team("robotcontainer.py"), null, "file");
    expect(usePoseStore.getState().poses.hub.x).toBe(9);
    const wrapped = disk.get("/robot/robotcontainer.py")!;
    expect(withoutMarkers(wrapped)).toBe(own);
    expect(blockText(blockRegions(wrapped, "python", "poses").block!)).toBe("HUB_SHOT = Pose2d(9, 2.25, Rotation2d(0))");
    expect(blockText(blockRegions(wrapped, "python", "config").block!)).toMatch(/^CONFIG = \(TempoConfig\(\)/);
    expect(await checkReadBack(["config", "poses"])).toBe(true);
    expect(useReadBackStore.getState().status.config ?? null).toBeNull();
    expect(usePoseStore.getState().poses.hub.x).toBe(9);
    await writeRobotProject(workspaceRobotFiles().files);
    expect(count(disk.get("/robot/robotcontainer.py")!, /^HUB_SHOT = /gm)).toBe(1);
    expect(count(disk.get("/robot/robotcontainer.py")!, /^CONFIG = /gm)).toBe(1);
  });

  it("takes a Java waypoint field under the name Tempo declares", async () => {
    const own = JAVA.replace("    private final Drive drive", "    public static final Pose2d HUB_SHOT = new Pose2d(9, 2.25, new Rotation2d(0));\n    private final Drive drive");
    disk.set(FULL, own);
    expect(heldBlock("poses", "java", team(PATH))).toEqual({ kind: "replace", names: ["HUB_SHOT"] });
    await addToFile("poses", team(PATH), null, "file");
    expect(usePoseStore.getState().poses.hub.x).toBe(9);
    expect(withoutMarkers(disk.get(FULL)!)).toBe(own);
    expect(await checkReadBack(["poses"])).toBe(true);
    expect(usePoseStore.getState().poses.hub.x).toBe(9);
    await writeRobotProject([generated("poses")]);
    expect(count(disk.get(FULL)!, /\bHUB_SHOT =/g)).toBe(1);
  });

  it("refuses code it can't wrap as one block, naming it, and writes nothing", async () => {
    const shared = JAVA.replace("    private final Drive drive", "    public static final Pose2d HUB_SHOT = new Pose2d(9, 2.25, new Rotation2d(0)); int other = 1;\n    private final Drive drive");
    disk.set(FULL, shared);
    expect(heldBlock("poses", "java", team(PATH))).toEqual({ kind: "clash", names: ["HUB_SHOT"] });
    await expect(addToFile("poses", team(PATH), spot("poses", team(PATH), /^End of RobotContainer/)))
      .rejects.toThrow("RobotContainer.java already defines HUB_SHOT. Remove or rename it there, then add the waypoints again.");
    const twice = JAVA.replace("    static class Tuning {", "    static final TempoConfig CONFIG = null;\n\n    static class Tuning {\n        static final TempoConfig CONFIG = null;");
    disk.set(FULL, twice);
    expect(heldBlock("setup", "java", team(PATH))).toEqual({ kind: "clash", names: ["CONFIG"] });
    await expect(addToFile("setup", team(PATH), spot("setup", team(PATH), /^End of RobotContainer/))).rejects.toThrow(/already defines CONFIG/);
    expect(writes).toEqual([]);
    expect(homes()).toEqual({});
    // a file that defines neither takes each block at a spot.
    disk.set(FULL, JAVA);
    expect(heldBlock("setup", "java", team(PATH))).toBeNull();
    expect(heldBlock("poses", "java", team(PATH))).toBeNull();
  });
});

describe("a C++ header whose kConfig is defined below its class", () => {
  it("is refused the config by name, and nothing is written", async () => {
    open("cpp");
    const header = "#pragma once\n\nstruct Constants {\n  static const tempo::TempoConfig kConfig;\n};\n\ninline const tempo::TempoConfig Constants::kConfig = Make();\n";
    disk.set("/robot/src/main/include/Constants.h", header);
    expect(heldBlock("setup", "cpp", team("Constants.h"))).toEqual({ kind: "clash", names: ["kConfig"] });
    await expect(addToFile("setup", team("Constants.h"), "0", "tempo")).rejects.toThrow("Constants.h already defines kConfig. Remove or rename it there, then add the robot config again.");
    expect(writes).toEqual([]);
    expect(disk.get("/robot/src/main/include/Constants.h")).toBe(header);
    expect(homes()).toEqual({});
  });
});

describe("a C++ piece other code includes", () => {
  it("is refused a source file, and the autos are not", async () => {
    open("cpp");
    disk.set("/robot/src/main/cpp/Constants.cpp", "struct Constants {\n  int gain = 2;\n};\n\nConstants::Constants() {\n}\n");
    dialogs.teamFile = "cpp/Constants.cpp";
    for (const piece of ["setup", "poses"] as const) {
      await expect(pickTeamFile(piece)).rejects.toThrow(/The (?:robot config goes|waypoints go) in a header so other files can include (?:it|them)\. Pick a \.h or \.hpp file\./);
      await expect(addToFile(piece, team("Constants.cpp"), "0")).rejects.toThrow(/go(?:es)? in a header/);
      expect(destinationIssue({ homes: { [piece]: { path: "Constants.cpp", kind: "block" } } }, "cpp")).toMatch(/go(?:es)? in a header/);
    }
    await expect(pickTeamFile("autos")).resolves.toMatchObject({ path: "Constants.cpp" });
    expect(destinationIssue({ homes: { autos: { path: "Constants.cpp", kind: "block" } } }, "cpp")).toBeNull();
    expect(writes).toEqual([]);
    expect(homes()).toEqual({});
  });
});

describe("Create a file and a file the dialog did not see", () => {
  it("replaces a file the save dialog confirmed, and stops at one that appeared after it", async () => {
    disk.set(`${ROOTS.java}/frc/robot/DriveConfig.java`, "// the team's own\n");
    dialogs.newFile = "frc/robot/DriveConfig.java";
    expect(await createFile("setup")).toBe("DriveConfig.java");
    expect(disk.get(`${ROOTS.java}/frc/robot/DriveConfig.java`)).toContain("public final class DriveConfig {");
    await removeHome("setup");
    writes.length = 0;
    dialogs.newFile = "frc/robot/Spots.java";
    // the dialog named a file that was not there, and something else wrote one before Tempo did.
    dialogs.existed = false;
    dialogs.afterPick = () => disk.set(`${ROOTS.java}/frc/robot/Spots.java`, "// written meanwhile\n");
    for (const piece of ["setup", "autos", "poses"] as const) {
      await expect(createFile(piece)).rejects.toThrow("Spots.java was created by something else after it was named. Nothing was written. Create the file again to replace it.");
      expect(homes()[piece]).toBeUndefined();
    }
    expect(disk.get(`${ROOTS.java}/frc/robot/Spots.java`)).toBe("// written meanwhile\n");
    expect(writes).toEqual([]);
  });
});

describe("a Python file in a folder that can't be imported", () => {
  it("is refused when it is picked, naming the folder", async () => {
    open("python");
    disk.set("/robot/sub-systems/constants.py", "GAIN = 2\n");
    disk.set("/robot/class/constants.py", "GAIN = 2\n");
    dialogs.newFile = "sub-systems/setup.py";
    await expect(createFile("setup")).rejects.toThrow("The folder sub-systems in sub-systems/setup.py can't be imported as a package. Use letters, digits and underscores, starting with a letter.");
    for (const piece of ["setup", "poses"] as const) {
      dialogs.teamFile = "sub-systems/constants.py";
      await expect(pickTeamFile(piece)).rejects.toThrow(/The folder sub-systems in sub-systems\/constants.py can't be imported/);
      dialogs.teamFile = "class/constants.py";
      await expect(pickTeamFile(piece)).rejects.toThrow(/The folder class in class\/constants.py can't be imported/);
      await expect(addToFile(piece, team("class/constants.py"), "0")).rejects.toThrow(/The folder class /);
      expect(destinationIssue({ homes: { [piece]: { path: "sub-systems/constants.py", kind: "block" } } }, "python")).toMatch(/The folder sub-systems /);
      expect(destinationIssue({ homes: { [piece]: { path: "my-constants.py", kind: "block" } } }, "python")).toMatch(/can't be imported as a module/);
    }
    // the autos' block in a team file is imported by nothing Tempo writes.
    expect(destinationIssue({ homes: { autos: { path: "sub-systems/container.py", kind: "block" } } }, "python")).toBeNull();
    expect(homes()).toEqual({});
    expect(writes).toEqual([]);
  });
});

describe("blank lines in a block Tempo writes", () => {
  const PATH = "frc/robot/RobotContainer.java";
  const FULL = `${ROOTS.java}/${PATH}`;
  const KEY = trackingKey(ROOTS.java, "java", PATH);
  const indentedBlank = /^[ \t]+$/m;

  it("carry no indent in the autos, on the first write and on later ones", async () => {
    useProjectStore.setState({ autos: { [DEPOT_SWEEP.id]: structuredClone(DEPOT_SWEEP) } });
    disk.set(FULL, JAVA);
    await addToFile("autos", team(PATH), spot("autos", team(PATH), /^End of the constructor/));
    const first = disk.get(FULL)!;
    expect(readTracking()[KEY].slices!.find((slice) => slice.id === "autos")!.text).toMatch(/\n\n/);
    expect(first).not.toMatch(indentedBlank);
    speedUp();
    await writeRobotProject([generated("autos")]);
    expect(disk.get(FULL)).toContain("3.9");
    expect(disk.get(FULL)).not.toMatch(indentedBlank);
    expect(disk.get(FULL)!.split("\n").filter((line, index) => line !== first.split("\n")[index])).toHaveLength(1);
  });

  it("are emptied once in an autos block tracked with indented ones, which read-back does not take for an edit", async () => {
    useProjectStore.setState({ autos: { [DEPOT_SWEEP.id]: structuredClone(DEPOT_SWEEP) } });
    disk.set(FULL, JAVA);
    await addToFile("autos", team(PATH), spot("autos", team(PATH), /^End of the constructor/));
    // the file and the record as a release that indented blank lines left them.
    const tracking = readTracking();
    const main = tracking[KEY].slices!.find((slice) => slice.id === "autos")!;
    const filled = main.text.split(/(?<=\n)/).map((line) => line === "\n" ? `${main.indent}\n` : line).join("");
    expect(filled).not.toBe(main.text);
    const old = disk.get(FULL)!.replace(main.text, filled);
    disk.set(FULL, old);
    main.text = filled;
    saveTracking(tracking);
    expect(readTracking()[KEY].slices!.find((slice) => slice.id === "autos")!.text).toBe(filled);
    expect(await checkReadBack(["autos"])).toBe(true);
    expect(useReadBackStore.getState().status.autos ?? null).toBeNull();
    const [preview] = await previewRobotProject([generated("autos")]);
    expect(preview.error).toBeUndefined();
    expect(preview.edited).toBeUndefined();
    expect(preview.contents).not.toBe(old);
    await writeRobotProject([generated("autos")]);
    const next = disk.get(FULL)!;
    expect(next).not.toMatch(indentedBlank);
    expect(next.replace(/\s/g, "")).toBe(old.replace(/\s/g, ""));
    const [again] = await previewRobotProject([generated("autos")]);
    expect(again.contents).toBe(next);
  });

  it("carry no indent in a marked block, and one written with indented ones is rewritten without reading as edited", () => {
    const source = "class Constants {\n}\n";
    const written = withBlock(source, "java", "config", "import a.B;", "int a = 1;\n\nint b = 2;", "Constants");
    expect(written).toContain("    int a = 1;\n\n    int b = 2;\n");
    expect(written).not.toMatch(indentedBlank);
    const old = written.replace("    int a = 1;\n\n", "    int a = 1;\n    \n");
    expect(blockText(blockRegions(old, "java", "config").block!)).toBe(blockText(blockRegions(written, "java", "config").block!));
    expect(withBlock(old, "java", "config", "import a.B;", "int a = 1;\n\nint b = 2;", "Constants")).toBe(written);
  });
});

describe("a whole file Tempo writes", () => {
  it.each(["java", "python", "cpp"] as const)("ends with one newline in %s, whichever piece it holds", (language) => {
    open(language);
    useSettingsStore.getState().update({ robotCode: ownFileDestinations() });
    const files = workspaceRobotFiles().files;
    expect(files.map((file) => file.id)).toEqual(["setup", "autos", "poses"]);
    for (const file of files) {
      expect(file.wholeFile).toBe(true);
      expect(file.text, file.id).toMatch(/[^\n]\n$/);
    }
  });

  it.each(["java", "python", "cpp"] as const)("gives a %s waypoints file tracked without its last newline one as a pending change, and still reads its edits back", async (language) => {
    open(language);
    useSettingsStore.getState().update({ robotCode: { ...defaultDestinations(), [language]: { homes: { poses: ownFileDestinations()[language].homes.poses } } } });
    const file = generated("poses");
    const at = trackedLocation(file);
    const full = `${at.root}/${at.path}`;
    // the file and the record as a release that ended the file without a newline left them.
    const old = file.text.replace(/\n$/, "");
    disk.set(full, old);
    saveTracking({ [at.key]: { text: old } });
    expect(await checkReadBack(["poses"])).toBe(true);
    expect(useReadBackStore.getState().status.poses ?? null).toBeNull();
    const [preview] = await previewRobotProject([file]);
    expect(preview).toMatchObject({ source: old, contents: `${old}\n` });
    expect(preview.edited).toBeUndefined();
    expect(preview.error).toBeUndefined();
    // an edit made in the old file is imported, and the next write ends the file with its newline.
    const edited = old.replace("1.5", "1.75");
    expect(edited).not.toBe(old);
    disk.set(full, edited);
    expect(await checkReadBack(["poses"])).toBe(true);
    expect(useReadBackStore.getState().status.poses).toMatchObject({ state: "imported" });
    expect(usePoseStore.getState().poses.hub.x).toBe(1.75);
    await writeRobotProject([generated("poses")]);
    expect(disk.get(full)).toBe(`${edited}\n`);
  });
});

describe("a team file its formatter rewrites", () => {
  const PATH = "frc/robot/RobotContainer.java";
  const full = () => `${ROOTS.java}/${PATH}`;
  const AKIT = readFileSync(join(__dirname, "../../../../../examples/java/2026/akit_talonfx_swerve/src/main/java", PATH), "utf8");
  const PIECES: Piece[] = ["setup", "poses", "autos"];
  /** each piece of Tempo's added to the AdvantageKit template's RobotContainer at the end of its class or constructor. */
  async function added(tracking: boolean) {
    open("java");
    if (tracking) setNewCodeTracking(true);
    disk.set(full(), AKIT);
    for (const piece of PIECES) await addToFile(piece, team(PATH), spot(piece, team(PATH), piece === "autos" ? /^End of the constructor/ : /^End of/));
  }
  /** a change to every piece: the path's speed, the waypoint and the robot's mass. */
  function edit(step: number) {
    useProjectStore.getState().updatePath(DEPOT_RUN.id, { maxV: 3 + step / 10 });
    usePoseStore.setState({ poses: { [POSE.id]: { ...POSE, x: 2 + step / 4 } } });
    useRobotStore.getState().setRobot({ mass: `${60 + step} kg` });
  }
  const writeAll = async () => { for (const piece of PIECES) await writeCodeFileNow(generated(piece)); };

  it.skipIf(!GOOGLE_JAVA_FORMAT).each([false, true])("writes every piece again after each Spotless build of an AdvantageKit RobotContainer, New code tracking %s", async (tracking) => {
    await added(tracking);
    for (const step of [1, 2, 3]) {
      disk.set(full(), GOOGLE_JAVA_FORMAT!(disk.get(full())!));
      edit(step);
      await writeAll();
      const written = disk.get(full())!;
      expect(written).toContain(`.limits(${3 + step / 10}, `);
      expect(written).toContain(`.withMass(${60 + step})`);
      expect(written).toContain(`HUB_SHOT = new Pose2d(${2 + step / 4}, `);
    }
    // a build and a write with nothing changed in Tempo leave the imports as the build left them.
    const built = GOOGLE_JAVA_FORMAT!(disk.get(full())!);
    disk.set(full(), built);
    await writeAll();
    const imports = (text: string) => text.slice(0, text.indexOf("\n/**"));
    expect(imports(disk.get(full())!)).toBe(imports(built));
    expect([undefined, "imported"]).toContain(useReadBackStore.getState().status.autos?.state);
  });

  it.each([false, true])("finds the autos again after the imports were sorted and an unused one removed, New code tracking %s", async (tracking) => {
    await added(tracking);
    const written = disk.get(full())!;
    // the autos' imports block holds only what the autos and the file name.
    expect(written).not.toContain("import java.util.List;");
    const lines = written.split("\n");
    const imports = lines.filter((line) => line.startsWith("import "));
    const first = lines.findIndex((line) => line.startsWith("import "));
    const sorted = [...lines.slice(0, first), ...[...imports].sort().filter((line) => !line.endsWith(".Translation2d;") || imports.indexOf(line) !== imports.lastIndexOf(line)),
      ...lines.slice(first).filter((line) => !line.startsWith("import "))];
    disk.set(full(), sorted.join("\n"));
    edit(1);
    await writeAll();
    expect(disk.get(full())).toContain(".limits(3.1, ");
    expect([undefined, "imported"]).toContain(useReadBackStore.getState().status.autos?.state);
  });
});

describe("imports of Tempo's blocks the team's own code came to use", () => {
  const JAVA = "frc/robot/RobotContainer.java";
  const javaFull = () => `${ROOTS.java}/${JAVA}`;
  const SOURCE = "package frc.robot;\n\npublic class RobotContainer {\n  public RobotContainer() {}\n}\n";
  /** the file with a method of the team's after its constructor, which names `type` without importing it. */
  const withTeamMethod = (text: string, type: string) =>
    text.replace("  public RobotContainer() {}", `  public RobotContainer() {}\n\n  public ${type} start() {\n    return new ${type}();\n  }`);

  it("keeps the waypoints' Pose2d import and its short name once the team's code uses it", async () => {
    open("java");
    disk.set(javaFull(), SOURCE);
    await addToFile("poses", team(JAVA), spot("poses", team(JAVA), /^End of RobotContainer/));
    expect(disk.get(javaFull())).toContain("import edu.wpi.first.math.geometry.Pose2d;");
    disk.set(javaFull(), withTeamMethod(disk.get(javaFull())!, "Pose2d"));
    usePoseStore.setState({ poses: { [POSE.id]: { ...POSE, x: 2.5 } } });
    await writeRobotProject([generated("poses")]);
    const written = disk.get(javaFull())!;
    expect(written).toContain("import edu.wpi.first.math.geometry.Pose2d;");
    expect(written).toContain("HUB_SHOT = new Pose2d(2.5, ");
    // with no waypoint left the block imports nothing of its own, and the line the team's code names stays.
    usePoseStore.setState({ poses: {} });
    await writeRobotProject([generated("poses")]);
    expect(disk.get(javaFull())).toContain("import edu.wpi.first.math.geometry.Pose2d;");
  });

  it("saves a config edit with the Translation2d import the team's code uses left in place", async () => {
    open("java");
    disk.set(javaFull(), SOURCE);
    await addToFile("setup", team(JAVA), spot("setup", team(JAVA), /^End of RobotContainer/));
    disk.set(javaFull(), withTeamMethod(disk.get(javaFull())!, "Translation2d"));
    useRobotStore.getState().setRobot({ mass: "63 kg" });
    await writeRobotProject([generated("setup")]);
    const written = disk.get(javaFull())!;
    expect(written).toContain(".withMass(63)");
    expect(written).toContain("import edu.wpi.first.math.geometry.Translation2d;");
    expect(written).not.toContain("edu.wpi.first.math.geometry.Translation2d(");
  });

  it("keeps the config's import of a Tempo type a Python module's own code uses after the config stops naming it", async () => {
    open("python");
    const full = "/robot/robotcontainer.py";
    disk.set(full, readFileSync(join(__dirname, "../../../../../examples/python/2026/wpilib_tank/robotcontainer.py"), "utf8"));
    useRobotStore.getState().setRobot((config) => ({ ...config, tuning: { ...config.tuning, measured: { maxVelocity: 4.2 } } }));
    await addToFile("setup", team("robotcontainer.py"), spot("setup", team("robotcontainer.py"), /^End of the file/));
    expect(disk.get(full)).toMatch(/^# tempo:begin config-imports\nfrom tempo import \([^)]*\bMeasuredConfigs\b/m);
    disk.set(full, `${disk.get(full)!}\n\ndef calibrated():\n    return MeasuredConfigs()\n`);
    useRobotStore.getState().setRobot((config) => ({ ...config, tuning: { ...config.tuning, measured: undefined } }));
    await writeRobotProject([generated("setup")]);
    const written = disk.get(full)!;
    expect(written).not.toContain(".with_measured(");
    expect(blockText(blockRegions(written, "python", "config").imports!)).toMatch(/^from tempo import\b.*\bMeasuredConfigs\b/ms);
  });

  it("writes a waypoint's heading type in full once the team's Java code declares a field of that name", async () => {
    open("java");
    useSettingsStore.getState().update({ angularUnit: "deg" });
    disk.set(javaFull(), readFileSync(join(__dirname, "../../../../../examples/java/2026/wpilib_tank/src/main/java", JAVA), "utf8"));
    await addToFile("poses", team(JAVA), spot("poses", team(JAVA), /^End of RobotContainer/));
    expect(disk.get(javaFull())).toContain("Rotation2d.fromDegrees(0)");
    disk.set(javaFull(), disk.get(javaFull())!.replace("public class RobotContainer {\n", "public class RobotContainer {\n  private final double Rotation2d = 0;\n"));
    usePoseStore.setState({ poses: { [POSE.id]: { ...POSE, x: 2.5 } } });
    await writeRobotProject([generated("poses")]);
    expect(disk.get(javaFull())).toContain("HUB_SHOT = new Pose2d(2.5, 2.25, edu.wpi.first.math.geometry.Rotation2d.fromDegrees(0));");
    expect(disk.get(javaFull())).not.toContain("import edu.wpi.first.math.geometry.Rotation2d;");
  });

  it("imports a waypoint's heading type under an alias once the team's Python module binds that name", async () => {
    open("python");
    useSettingsStore.getState().update({ angularUnit: "deg" });
    const full = "/robot/robotcontainer.py";
    disk.set(full, readFileSync(join(__dirname, "../../../../../examples/python/2026/wpilib_tank/robotcontainer.py"), "utf8"));
    await addToFile("poses", team("robotcontainer.py"), spot("poses", team("robotcontainer.py"), /^End of the file/));
    expect(disk.get(full)).toContain("Rotation2d.fromDegrees(0)");
    disk.set(full, disk.get(full)!.replace("import constants\n", "import constants\n\nRotation2d = \"the team's heading\"\n"));
    usePoseStore.setState({ poses: { [POSE.id]: { ...POSE, x: 2.5 } } });
    await writeRobotProject([generated("poses")]);
    const written = disk.get(full)!;
    expect(written).toContain("HUB_SHOT = Pose2d(2.5, 2.25, _tempo_Rotation2d.fromDegrees(0))");
    expect(written).toMatch(/^from wpimath\.geometry import Rotation2d as _tempo_Rotation2d$/m);
    expect(written).not.toMatch(/^from wpimath\.geometry import .*\bRotation2d\b(?! as)/m);
  });

  it("keeps the waypoints' Rotation2d import for a Java parameter type beside a parameter of that name", async () => {
    open("java");
    useSettingsStore.getState().update({ angularUnit: "deg" });
    disk.set(javaFull(), readFileSync(join(__dirname, "../../../../../examples/java/2026/wpilib_tank/src/main/java", JAVA), "utf8"));
    await addToFile("poses", team(JAVA), spot("poses", team(JAVA), /^End of RobotContainer/));
    expect(disk.get(javaFull())).toContain("import edu.wpi.first.math.geometry.Rotation2d;");
    disk.set(javaFull(), disk.get(javaFull())!.replace("public class RobotContainer {\n",
      "public class RobotContainer {\n  void turn(Rotation2d heading, double Rotation2d) {}\n"));
    usePoseStore.setState({ poses: { [POSE.id]: { ...POSE, x: 2.5 } } });
    await writeRobotProject([generated("poses")]);
    const written = disk.get(javaFull())!;
    expect(written).toContain("import edu.wpi.first.math.geometry.Rotation2d;");
    expect(written).toMatch(/HUB_SHOT = new Pose2d\(2\.5, 2\.25, (?:edu\.wpi\.first\.math\.geometry\.)?Rotation2d\.fromDegrees\(0\)\);/);
  });

  it("keeps the waypoints' Pose2d import, unaliased, for a Python default value that constructs one", async () => {
    open("python");
    const full = "/robot/robotcontainer.py";
    disk.set(full, readFileSync(join(__dirname, "../../../../../examples/python/2026/wpilib_tank/robotcontainer.py"), "utf8"));
    await addToFile("poses", team("robotcontainer.py"), spot("poses", team("robotcontainer.py"), /^End of the file/));
    disk.set(full, `${disk.get(full)!}\n\ndef reset(pose=Pose2d()):\n    return pose\n`);
    usePoseStore.setState({ poses: { [POSE.id]: { ...POSE, x: 2.5 } } });
    await writeRobotProject([generated("poses")]);
    const written = disk.get(full)!;
    expect(written).toMatch(/^from wpimath\.geometry import .*\bPose2d\b(?! as)/m);
    expect(written).not.toContain("_tempo_Pose2d");
    expect(written).toContain("HUB_SHOT = Pose2d(2.5, ");
  });

  it("keeps a Python module's Pose2d import unaliased once the module's own code uses it", async () => {
    open("python");
    disk.set("/robot/robotcontainer.py", "class RobotContainer:\n    def __init__(self):\n        pass\n");
    await addToFile("poses", team("robotcontainer.py"), spot("poses", team("robotcontainer.py"), /^End of the file/));
    const added = disk.get("/robot/robotcontainer.py")!;
    disk.set("/robot/robotcontainer.py", added.replace("        pass\n", "        pass\n\n    def start(self):\n        return Pose2d()\n"));
    usePoseStore.setState({ poses: { [POSE.id]: { ...POSE, x: 2.5 } } });
    await writeRobotProject([generated("poses")]);
    const written = disk.get("/robot/robotcontainer.py")!;
    expect(written).toMatch(/^from wpimath\.geometry import .*\bPose2d\b(?! as)/m);
    expect(written).not.toContain("_tempo_Pose2d");
    expect(written).toContain("HUB_SHOT = Pose2d(2.5, ");
  });
});
