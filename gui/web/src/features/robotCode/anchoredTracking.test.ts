import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";
import { previewRobotProject, writeRobotProject } from "./projectSync";
import { workspaceRobotFiles } from "./workspaceFiles";

import { checkReadBack, useReadBackStore } from "./readBack";
import { choosePlace, placeAgain, pointToBlock } from "./placeActions";
import { useCodeActivity } from "./codeActivity";
import { LOCAL_TRACKING_KEY, readTracking, setNewCodeTracking, trackingKey, useWorkspaceTracking } from "./writtenFiles";
import { useSettingsStore } from "../settings/settingsStore";
import { DEFAULT_ROBOT, useRobotStore } from "../robot/robotStore";
import { useBindingsStore } from "../bindings/bindingsStore";
import { useCodeSyncStore } from "../sync/syncStore";
import { useProjectStore } from "../../workspace/projectStore";
import { setPracticeFolder, setWorkspaceActivity } from "../../workspace/activity";
import { buildWorkspace } from "../../workspace/workspace";
import { DEPOT_RUN } from "../../code/testFixtures";
import type { BlockAnchor } from "../sync/plainSource";
import { insertedDestinations } from "../../test/destinations";

const disk = new Map<string, string>();
const backups: string[] = [];
const bridge = vi.fn(async (command: string, args: Record<string, string>) => {
  if (command === "list_code_files") return [...disk.keys()];
  if (command === "read_code_file") {
    if (!disk.has(args.path)) throw new Error("missing");
    return disk.get(args.path);
  }
  if (command === "create_code_file" || command === "write_code_file") {
    if (command === "write_code_file") expect(disk.get(args.path)).toBe(args.expectedContents);
    const changed = disk.get(args.path) !== args.contents;
    if (command === "write_code_file" && changed) backups.push(disk.get(args.path)!);
    disk.set(args.path, args.contents);
    return { changed, backupPath: changed ? `/backups/${backups.length}` : null, backupId: changed ? String(backups.length) : null };
  }
  if (command === "read_file") throw new Error("(os error 2)");
  return undefined;
});

const CONTAINER = "frc/robot/RobotContainer.java";
const KEY = trackingKey("/robot", "java", CONTAINER);
const REL = `java\n${CONTAINER}`;
const team = "package frc.robot;\n\npublic class RobotContainer {\n  private final Intake intake = new Intake();\n\n  public RobotContainer() {\n    configureBindings();\n  }\n\n  private void configureBindings() {\n  }\n}\n";
const autosFile = () => workspaceRobotFiles().files.filter((file) => file.id === "autos");
const file = () => disk.get(CONTAINER)!;
const count = (pattern: RegExp) => file().match(pattern)?.length ?? 0;
const constructorEnd: BlockAnchor = { region: "constructor", className: "RobotContainer", before: "" };
const classTop: BlockAnchor = { region: "class", className: "RobotContainer", after: "" };
const ownMethod: BlockAnchor = { region: "method", className: "RobotContainer", method: "buildAutos" };
const classEnd: BlockAnchor = { region: "class", className: "RobotContainer", before: "" };
const titles = () => useCodeActivity.getState().entries.map((entry) => entry.title);
const movePath = (x: number) => useProjectStore.getState().updatePath(DEPOT_RUN.id,
  { waypoints: DEPOT_RUN.waypoints.map((point, index) => index === 2 ? { ...point, x } : point) });

beforeEach(() => {
  localStorage.clear(); disk.clear(); backups.length = 0; bridge.mockClear();
  vi.stubGlobal("__TAURI__", { core: { invoke: bridge } });
  setWorkspaceActivity("workspace");
  useSettingsStore.setState({ ...useSettingsStore.getInitialState(), robotCode: insertedDestinations(), codebaseDir: "/robot" }, true);
  useSettingsStore.getState().update({ defaultLang: "java", robotCode: { ...useSettingsStore.getState().robotCode, java: insertedDestinations().java } });
  useRobotStore.setState({ config: { ...structuredClone(DEFAULT_ROBOT) } });
  useBindingsStore.setState(useBindingsStore.getInitialState(), true);
  useCodeSyncStore.setState({ master: true, live: {}, status: {}, pending: {} });
  useReadBackStore.setState({ status: {}, removed: null, found: null });
  useWorkspaceTracking.setState({ files: {} });
  useCodeActivity.setState({ entries: [] });
  useProjectStore.setState({ paths: { [DEPOT_RUN.id]: structuredClone(DEPOT_RUN) }, autos: {} });
  disk.set(CONTAINER, team);
});
afterEach(() => { vi.unstubAllGlobals(); setPracticeFolder(null); setWorkspaceActivity("workspace"); });

/** the team adds a method on each side of Tempo's fields: the code on both sides of the block changes. */
const moveAround = () => disk.set(CONTAINER, file().replace("  public final Composer depotRun", "  private void configureButtons() {\n  }\n\n  public final Composer depotRun")
  .replace(/\n}\n$/, "\n\n  private void configureTriggers() {\n  }\n}\n"));

describe("migration from tracking kept before anchors", () => {
  it("adds anchors to this computer's record and finds the block after both of its neighbours changed", async () => {
    await writeRobotProject(autosFile());
    expect(JSON.parse(localStorage.getItem(LOCAL_TRACKING_KEY)!)[KEY].slices.every((slice: object) => !("anchor" in slice))).toBe(true);
    setNewCodeTracking(true);
    moveAround();
    await checkReadBack(["autos"]);
    expect(useReadBackStore.getState().status.autos ?? null).toBeNull();
    expect(useWorkspaceTracking.getState().files[REL].slices!.find((slice) => slice.id === "autos")!.anchor)
      .toEqual({ region: "class", className: "RobotContainer", after: "privatevoidconfigureButtons(){}", before: "privatevoidconfigureTriggers(){}" });
    expect(titles()).toContain("Found Tempo's autos after a move");
    movePath(4.6);
    await writeRobotProject(autosFile());
    expect(count(/public final Composer depotRun/g)).toBe(1);
    expect(file()).toContain("4.6, 5.05");
    expect(file()).toContain("configureTriggers()");
  });

  it("leaves tracking with New code tracking off as it was: the same move stops the write", async () => {
    await writeRobotProject(autosFile());
    moveAround();
    movePath(4.6);
    await expect(writeRobotProject(autosFile())).rejects.toThrow("was edited, moved, or is ambiguous");
  });

  it("strips old marker comments silently and tracks the block with anchors", async () => {
    setNewCodeTracking(true);
    await writeRobotProject(autosFile());
    const written = file();
    const [imports, body] = readTracking()[KEY].slices!.map((slice) => slice.text);
    disk.set(CONTAINER, written.replace(imports, `// tempo:begin autos-imports\n${imports}// tempo:end autos-imports\n`)
      .replace(body, `  // tempo:begin autos\n${body}  // tempo:end autos\n`));
    useWorkspaceTracking.setState({ files: {} });
    movePath(4.6);
    await writeRobotProject(autosFile());
    expect(file()).not.toMatch(/tempo:(begin|end)/);
    expect(count(/public final Composer depotRun/g)).toBe(1);
    expect(readTracking()[KEY].slices!.every((slice) => slice.anchor)).toBe(true);
  });
});

describe("project-relative keys", () => {
  it("finds the record from another laptop whose robot project lives elsewhere", async () => {
    setNewCodeTracking(true);
    await writeRobotProject(autosFile());
    const record = structuredClone(useWorkspaceTracking.getState().files);
    expect(Object.keys(record)).toEqual([REL]);
    // the same workspace opened on a laptop with the project in another folder.
    useWorkspaceTracking.setState({ files: record });
    useSettingsStore.getState().update({ codebaseDir: "C:\\Users\\team\\Robot2026" });
    expect(Object.keys(readTracking())).toEqual([trackingKey("C:\\Users\\team\\Robot2026", "java", CONTAINER)]);
    movePath(4.6);
    await writeRobotProject(autosFile());
    expect(count(/public final Composer depotRun/g)).toBe(1);
  });

  it("leaves the workspace's record as it is while no robot project is chosen", async () => {
    setNewCodeTracking(true);
    await writeRobotProject(autosFile());
    const record = structuredClone(useWorkspaceTracking.getState().files);
    useSettingsStore.getState().update({ codebaseDir: "" });
    setNewCodeTracking(false);
    setNewCodeTracking(true);
    const { saveTracking } = await import("./writtenFiles");
    saveTracking({});
    expect(useWorkspaceTracking.getState().files).toEqual(record);
  });

  it("reads the poses file back from a laptop whose robot project lives elsewhere", async () => {
    const { usePoseStore } = await import("../poses/poseStore");
    const { readBackPosesFile } = await import("./readBack");
    usePoseStore.setState({ poses: { hub: { id: "hub", name: "Hub shot", kind: "waypoint", x: 3, y: 4, headingRad: 0.5, createdAt: 1, updatedAt: 1 } } });
    setNewCodeTracking(true);
    await writeRobotProject(workspaceRobotFiles().files.filter((entry) => entry.id === "poses"));
    const poses = [...disk.keys()].find((path) => path.endsWith("FieldPoses.java"))!;
    expect(Object.keys(useWorkspaceTracking.getState().files)).toEqual([`java\n${poses}`]);
    useSettingsStore.getState().update({ codebaseDir: "/laptop/Robot2026" });
    disk.set(poses, disk.get(poses)!.replace("new Pose2d(3, 4", "new Pose2d(3.25, 4"));
    expect(await readBackPosesFile()).toMatchObject({ state: "imported" });
    expect(usePoseStore.getState().poses.hub.x).toBe(3.25);
  });

  it("keys Java files by their path under src/main/java", async () => {
    useSettingsStore.getState().update({ codebaseDir: "/home/a/Robot/src/main/java", newCodeTracking: true });
    await writeRobotProject(autosFile());
    expect(Object.keys(useWorkspaceTracking.getState().files)).toEqual([`java\nsrc/main/java/${CONTAINER}`]);
    expect(Object.keys(readTracking())).toEqual([trackingKey("/home/a/Robot/src/main/java", "java", CONTAINER)]);
  });

  it("moves a record kept with absolute keys to relative ones, and exports no absolute path", async () => {
    await writeRobotProject(autosFile());
    const entry = JSON.parse(localStorage.getItem(LOCAL_TRACKING_KEY)!)[KEY];
    // a workspace record from before keys were relative, with another project's entry beside it.
    useWorkspaceTracking.setState({ files: { [KEY]: entry, [trackingKey("/other", "java", CONTAINER)]: entry } });
    useSettingsStore.setState({ newCodeTracking: true });
    expect(Object.keys(readTracking())).toEqual([KEY]);
    expect(Object.keys(buildWorkspace(0).codeTracking!)).toEqual([REL]);
    movePath(4.6);
    await writeRobotProject(autosFile());
    expect(Object.keys(useWorkspaceTracking.getState().files)).toEqual([REL]);
    expect(count(/public final Composer depotRun/g)).toBe(1);
  });

  it("keeps entries for files outside a code folder chosen narrower than the project", async () => {
    useSettingsStore.getState().update({ codebaseDir: "/home/a/Robot/src/main/java", newCodeTracking: true });
    await writeRobotProject(autosFile());
    const helper = "java\nsrc/main/java/lib/Helper.java";
    useWorkspaceTracking.setState({ files: { ...useWorkspaceTracking.getState().files, [helper]: { text: "class Helper {}\n" } } });
    useSettingsStore.getState().update({ codebaseDir: "/home/a/Robot/src/main/java/frc/robot" });
    const { saveTracking } = await import("./writtenFiles");
    saveTracking(readTracking());
    expect(useWorkspaceTracking.getState().files[helper]).toEqual({ text: "class Helper {}\n" });
    setNewCodeTracking(false);
    setNewCodeTracking(true);
    expect(useWorkspaceTracking.getState().files[helper]).toEqual({ text: "class Helper {}\n" });
  });

  it("changes nothing when New code tracking is turned off while a Place action waits for the source lock", async () => {
    setNewCodeTracking(true);
    await writeRobotProject(autosFile());
    const { withSourceLock } = await import("../sync/codeSync");
    let release!: () => void;
    let entered!: () => void;
    const inside = new Promise<void>((resolve) => { entered = resolve; });
    const held = withSourceLock(() => new Promise<void>((resolve) => { release = resolve; entered(); }));
    await inside;
    const queued = choosePlace(autosFile()[0], constructorEnd);
    setNewCodeTracking(false);
    release();
    await held;
    await expect(queued).rejects.toThrow("New code tracking was turned off");
    const local = JSON.parse(localStorage.getItem(LOCAL_TRACKING_KEY)!);
    expect(local[KEY].place).toBeUndefined();
    expect(local[KEY].slices.some((slice: object) => "anchor" in slice)).toBe(false);
  });

  it("records a write into the store in use when New code tracking is turned off during it", async () => {
    const other = trackingKey("/other", "java", CONTAINER);
    localStorage.setItem(LOCAL_TRACKING_KEY, JSON.stringify({ [other]: { text: "kept" } }));
    setNewCodeTracking(true);
    await writeRobotProject(autosFile());
    movePath(4.6);
    let open!: () => void;
    const gate = new Promise<void>((resolve) => { open = resolve; });
    const passthrough = bridge.getMockImplementation()!;
    bridge.mockClear();
    bridge.mockImplementation(async (command, args) => {
      if (command === "write_code_file") { await gate; bridge.mockImplementation(passthrough); }
      return passthrough(command, args);
    });
    const writing = writeRobotProject(autosFile());
    await vi.waitFor(() => expect(bridge.mock.calls.some(([command]) => command === "write_code_file")).toBe(true));
    setNewCodeTracking(false);
    open();
    await writing;
    const local = JSON.parse(localStorage.getItem(LOCAL_TRACKING_KEY)!);
    expect(local[other]).toEqual({ text: "kept" });
    expect(local[KEY].slices.some((slice: object) => "anchor" in slice)).toBe(false);
    expect(local[KEY].slices.find((slice: { id: string }) => slice.id === "autos").text).toContain("4.6, 5.05");
  });

  it("drops anchors and chosen spots when turned off, and keeps this computer's entries for other projects", async () => {
    const other = trackingKey("/other", "java", CONTAINER);
    localStorage.setItem(LOCAL_TRACKING_KEY, JSON.stringify({ [other]: { text: "kept" } }));
    setNewCodeTracking(true);
    await writeRobotProject(autosFile());
    await choosePlace(autosFile()[0], constructorEnd);
    setNewCodeTracking(false);
    const local = JSON.parse(localStorage.getItem(LOCAL_TRACKING_KEY)!);
    expect(local[other]).toEqual({ text: "kept" });
    expect(local[KEY].place).toBeUndefined();
    expect(local[KEY].slices.some((slice: object) => "anchor" in slice)).toBe(false);
    movePath(4.6);
    await writeRobotProject(autosFile());
    expect(count(/public final Composer depotRun/g)).toBe(1);
  });
});

describe("moving a block", () => {
  beforeEach(() => setNewCodeTracking(true));

  it("moves Java autos into the constructor on the next write, as locals, keeping a backup", async () => {
    await writeRobotProject(autosFile());
    await choosePlace(autosFile()[0], constructorEnd);
    const [preview] = await previewRobotProject(autosFile());
    expect(preview).toMatchObject({ moves: true, spot: { now: { region: "class" }, next: { region: "constructor", before: "" } } });
    const before = file();
    await writeRobotProject(autosFile());
    expect(backups.at(-1)).toBe(before);
    expect(file()).not.toContain("public final Composer");
    expect(file()).toMatch(/configureBindings\(\);\n    Composer depotRun = Composer\n/);
    expect(readTracking()[KEY].place).toBeUndefined();
    // later writes and read-back work where it is now.
    movePath(4.6);
    await writeRobotProject(autosFile());
    expect(count(/Composer depotRun = /g)).toBe(1);
    disk.set(CONTAINER, file().replace("4.6, 5.05", "4.9, 5.05"));
    await checkReadBack(["autos"]);
    expect(useProjectStore.getState().paths[DEPOT_RUN.id].waypoints[2].x).toBe(4.9);
    // with New code tracking off again, writing goes on in place.
    setNewCodeTracking(false);
    movePath(4.4);
    await writeRobotProject(autosFile());
    expect(count(/Composer depotRun = /g)).toBe(1);
    expect(file()).toContain("4.4, 5.05");
  });

  it("puts Java autos in a buildAutos() method called at the end of the constructor, and back as fields", async () => {
    await writeRobotProject(autosFile());
    await choosePlace(autosFile()[0], ownMethod);
    await writeRobotProject(autosFile());
    expect(file()).toMatch(/configureBindings\(\);\n    buildAutos\(\);\n  }/);
    expect(file()).toMatch(/\n\n  private void buildAutos\(\) {\n    Composer depotRun = Composer\n[\s\S]*\n  }\n}\n$/);
    movePath(4.6);
    await writeRobotProject(autosFile());
    expect(file()).toContain("4.6, 5.05");
    disk.set(CONTAINER, file().replace("4.6, 5.05", "4.9, 5.05"));
    await checkReadBack(["autos"]);
    expect(useProjectStore.getState().paths[DEPOT_RUN.id].waypoints[2].x).toBe(4.9);
    await choosePlace(autosFile()[0], classEnd);
    await writeRobotProject(autosFile());
    expect(file()).not.toContain("buildAutos");
    expect(count(/public final Composer depotRun/g)).toBe(1);
  });

  it("moves unnamed autos with the chooser off, and refuses spots where they would be locals", async () => {
    const robotCode = useSettingsStore.getState().robotCode;
    useSettingsStore.getState().update({ robotCode: { ...robotCode, java: { ...robotCode.java, chooser: false } } });
    await writeRobotProject(autosFile());
    expect(file()).not.toContain("Setlist.named");
    await choosePlace(autosFile()[0], constructorEnd);
    const [preview] = await previewRobotProject(autosFile());
    expect(preview.unplaced).toBe("Can't go here: autos in a constructor or method last only through the auto chooser, which is off. Choose another spot in Place.");
    await choosePlace(autosFile()[0], classTop);
    await writeRobotProject(autosFile());
    expect(file()).toMatch(/public class RobotContainer {\n  public final Composer depotRun/);
    moveAround();
    await checkReadBack(["autos"]);
    expect(useReadBackStore.getState().status.autos ?? null).toBeNull();
  });

  it("moves Java autos to the top of the class as fields", async () => {
    await writeRobotProject(autosFile());
    await choosePlace(autosFile()[0], classTop);
    await writeRobotProject(autosFile());
    expect(file()).toMatch(/public class RobotContainer {\n  public final Composer depotRun/);
    expect(count(/public final Composer depotRun/g)).toBe(1);
  });

  it("places the first write at the spot chosen before it", async () => {
    await choosePlace(autosFile()[0], constructorEnd);
    expect(useWorkspaceTracking.getState().files[REL]).toEqual({ place: constructorEnd });
    await checkReadBack(["autos"]);
    await writeRobotProject(autosFile());
    expect(file()).toMatch(/configureBindings\(\);\n    Composer depotRun = Composer\n/);
    expect(readTracking()[KEY].place).toBeUndefined();
  });

  it("writes the block where it is, keeping the spot chosen, when that spot can't take it", async () => {
    await writeRobotProject(autosFile());
    const gone: BlockAnchor = { region: "constructor", className: "Elsewhere", before: "" };
    await choosePlace(autosFile()[0], gone);
    const [preview] = await previewRobotProject(autosFile());
    expect(preview.unplaced).toBe("The spot chosen in Place is gone. Choose a spot again in Place.");
    expect(preview.spot?.next).toMatchObject({ region: "class" });
    movePath(4.6);
    await writeRobotProject(autosFile());
    expect(count(/public final Composer depotRun/g)).toBe(1);
    expect(readTracking()[KEY].place).toEqual(gone);
  });

  it("writes nothing for a first write whose chosen spot can't take the block", async () => {
    await choosePlace(autosFile()[0], { region: "constructor", className: "Elsewhere", before: "" });
    const [preview] = await previewRobotProject(autosFile());
    expect(preview).toMatchObject({ unplaced: "The spot chosen in Place is gone. Choose a spot again in Place." });
    await expect(writeRobotProject(autosFile())).rejects.toThrow("The spot chosen in Place is gone");
    expect(file()).toBe(team);
  });

  it("clears a move not yet written when the spot it is in now is chosen", async () => {
    await writeRobotProject(autosFile());
    await choosePlace(autosFile()[0], constructorEnd);
    const [preview] = await previewRobotProject(autosFile());
    await choosePlace(autosFile()[0], preview.spot!.now!, preview.spot!.now);
    expect(readTracking()[KEY].place).toBeUndefined();
  });

  it("moves Python autos within __init__ and C++ autos within the constructor", async () => {
    for (const [lang, path, source] of [
      ["python", "robotcontainer.py", "class RobotContainer:\n    def __init__(self):\n        super().__init__()\n        self.configure_bindings()\n"],
      ["cpp", "RobotContainer.cpp", "#include \"RobotContainer.h\"\n\nRobotContainer::RobotContainer() {\n  ConfigureBindings();\n}\n"],
    ] as const) {
      useSettingsStore.getState().update({ defaultLang: lang, robotCode: { ...useSettingsStore.getState().robotCode, [lang]: insertedDestinations()[lang] } });
      disk.clear();
      disk.set(path, source);
      await writeRobotProject(autosFile());
      const start: BlockAnchor = { region: "constructor", className: "RobotContainer", after: "" };
      await choosePlace(autosFile()[0], start);
      await writeRobotProject(autosFile());
      const text = disk.get(path)!;
      const call = lang === "python" ? "self.configure_bindings()" : "ConfigureBindings();";
      expect(text.indexOf("depot")).toBeLessThan(text.indexOf(call));
      if (lang === "python") expect(text.indexOf("super().__init__()")).toBeLessThan(text.indexOf("depot"));
    }
  });
});

describe("a block Tempo can't find", () => {
  beforeEach(() => setNewCodeTracking(true));

  /** the block cut from RobotContainer, edited, and pasted into another class in the file. */
  const cutAndPaste = () => {
    const written = file();
    const start = written.indexOf("  public final Composer depotRun");
    const end = written.lastIndexOf("}\n");
    const block = written.slice(start, end).replace("4.7, 5.05", "4.9, 5.05");
    disk.set(CONTAINER, `${written.slice(0, start)}}\n\nclass Helpers {\n${block}}\n`);
    return block;
  };

  it("pauses only that file, and reads the edit back once pointed to", async () => {
    await writeRobotProject(autosFile());
    const block = cutAndPaste();
    await checkReadBack(["autos"]);
    expect(useReadBackStore.getState().status.autos).toMatchObject({ state: "blocked", lost: true,
      message: "Tempo can't find its autos in RobotContainer.java. Point to it in Place, or place it again." });
    const [preview] = await previewRobotProject(autosFile());
    expect(preview.lost).toBe(true);
    const at = file().indexOf(block);
    await pointToBlock(autosFile()[0], { start: at, end: at + block.length }, file());
    await checkReadBack(["autos"]);
    expect(useReadBackStore.getState().status.autos).toMatchObject({ state: "imported" });
    expect(useProjectStore.getState().paths[DEPOT_RUN.id].waypoints[2].x).toBe(4.9);
    movePath(4.4);
    await writeRobotProject(autosFile());
    expect(file()).toMatch(/class Helpers {\n  public final Composer depotRun[\s\S]*4\.4, 5\.05/);
    expect(titles()).toContain("Pointed Tempo to its autos in RobotContainer.java");
  });

  it("places the block again at a spot when it was deleted", async () => {
    await writeRobotProject(autosFile());
    const written = file();
    disk.set(CONTAINER, written.slice(0, written.indexOf("  public final Composer depotRun")) + "  private int other;\n}\n");
    await checkReadBack(["autos"]);
    expect(useReadBackStore.getState().status.autos).toMatchObject({ lost: true });
    await placeAgain(autosFile()[0], constructorEnd, "End of the constructor, after configureBindings()");
    await checkReadBack(["autos"]);
    expect(useReadBackStore.getState().status.autos ?? null).toBeNull();
    await writeRobotProject(autosFile());
    expect(file()).toMatch(/configureBindings\(\);\n    Composer depotRun = Composer\n/);
    expect(count(/Composer depotRun/g)).toBe(1);
  });
});
