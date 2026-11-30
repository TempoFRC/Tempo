import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";
import { ExternalEditsError, writeRobotProject } from "./projectSync";
import { robotProjectFiles } from "./projectFiles";
import { destinationIssue, type CodeDestinations, type RobotCodeSettings } from "./destinations";
import { homesFromLegacy, legacySettings } from "./homeMigration";
import { fileSpots } from "./homes";
import { placement } from "./where";
import { useSettingsStore } from "../settings/settingsStore";
import { DEFAULT_ROBOT, useRobotStore } from "../robot/robotStore";
import { useBindingsStore } from "../bindings/bindingsStore";
import { useCodeSyncStore } from "../sync/syncStore";
import { defaultPathLimits } from "../robot/defaultLimits";
import { setWorkspaceActivity } from "../../workspace/activity";
import { validRelativeSource } from "./destinations";
import { insertedDestinations } from "../../test/destinations";

const disk = new Map<string, string>();
const writes: string[] = [];
const bridge = vi.fn(async (command: string, args: Record<string, string>) => {
  if (command === "list_code_files") return [...disk.keys()];
  if (command === "read_code_file") {
    if (!disk.has(args.path)) throw new Error("missing");
    return disk.get(args.path);
  }
  if (command === "create_code_file" || command === "write_code_file") {
    expect(args.root).toBe("/robot");
    expect(validRelativeSource(args.path)).toBe(true);
    if (command === "create_code_file") expect(disk.has(args.path)).toBe(false);
    else expect(disk.get(args.path)).toBe(args.expectedContents);
    disk.set(args.path, args.contents); writes.push(args.path);
    return { changed: true, backupPath: command === "write_code_file" ? `/backups/${args.path.split("/").at(-1)}.bak` : null };
  }
  return undefined;
});

beforeEach(() => {
  localStorage.clear(); disk.clear(); writes.length = 0; bridge.mockClear();
  vi.stubGlobal("__TAURI__", { core: { invoke: bridge } });
  setWorkspaceActivity("workspace");
  useSettingsStore.setState({ ...useSettingsStore.getInitialState(), robotCode: insertedDestinations(), codebaseDir: "/robot" }, true);
  useRobotStore.setState({ config: { ...structuredClone(DEFAULT_ROBOT) } });
  useBindingsStore.setState(useBindingsStore.getInitialState(), true);
  useCodeSyncStore.setState({ live: {}, status: {} });
});
afterEach(() => { vi.unstubAllGlobals(); setWorkspaceActivity("workspace"); });

/** Every piece in a whole file of its own, in a package or namespace `team`. */
const TEAM_FILES: RobotCodeSettings = {
  java: { homes: {
    setup: { path: "team/TempoSetup.java", kind: "file", scope: "team" },
    autos: { path: "team/autos/TeamAutos.java", kind: "file", scope: "team.autos" },
    poses: { path: "team/AutoPoses.java", kind: "file", scope: "team" },
  } },
  python: { homes: {
    setup: { path: "team/tempo_setup.py", kind: "file" },
    autos: { path: "team/autos/team_autos.py", kind: "file" },
    poses: { path: "team/AutoPoses.py", kind: "file" },
  } },
  cpp: { homes: {
    setup: { path: "team/TempoSetup.h", kind: "file", scope: "team" },
    autos: { path: "team/autos/TeamAutos.h", kind: "file", scope: "team.autos" },
    poses: { path: "team/AutoPoses.h", kind: "file", scope: "team" },
  } },
};

describe.each(["java", "python", "cpp"] as const)("%s configured writes", (lang) => {
  const files = () => {
    const settings = useSettingsStore.getState();
    const destinations: CodeDestinations = TEAM_FILES[lang];
    settings.update({ defaultLang: lang, robotCode: { ...settings.robotCode, [lang]: destinations } });
    const state = useSettingsStore.getState(), robot = useRobotStore.getState().config;
    return robotProjectFiles(robot, lang, "2026", destinations, { imports: "", body: "" }, [], defaultPathLimits(state, robot));
  };
  const drivebase = lang === "java" ? "team/Drivebase.java" : lang === "python" ? "team/drivebase.py" : "team/Drivebase.cpp";
  /** the team's drive subsystem, with its own configure call. */
  const seed = () => disk.set(drivebase, lang === "java" ? "package team;\nclass Drivebase {\n  Drivebase() {\n    initializeHardware();\n    Tempo.configure(this::getPose, this::resetPose, this::getSpeeds, this::drive, TempoSetup.CONFIG, this);\n  }\n}\n"
    : lang === "python" ? "class Drivebase:\n    def __init__(self):\n        self.initialize_hardware()\n        Tempo.configure(self.get_pose, self.reset_pose, self.get_speeds, self.drive, tempo_setup.CONFIG, self)\n"
      : "Drivebase::Drivebase() {\n  InitializeHardware();\n  tempo::wpi::configure([this] { return GetPose(); }, [this](auto pose) { ResetPose(pose); }, [this] { return GetSpeeds(); }, [this](auto speeds) { Drive(speeds); }, team::TempoSetup::kConfig, {this});\n}\n");

  it("writes and updates all destinations and never the drive subsystem", async () => {
    const generated = files();
    expect(generated.map((file) => file.id)).toEqual(["setup", "autos", "poses"]);
    expect(generated.every((file) => file.wholeFile)).toBe(true);
    seed();
    const team = disk.get(drivebase);
    await writeRobotProject(generated);
    expect(new Set(writes).size).toBe(generated.length);
    const first = new Map(disk);
    await writeRobotProject(generated);
    expect(disk).toEqual(first);
    useRobotStore.getState().setRobot({ mass: "63 kg" });
    await writeRobotProject(files());
    const setup = generated.find((file) => file.id === "setup")!;
    expect(disk.get(setup.destination.path!)).toContain(lang === "java" ? ".withMass(63)" : ".with_mass(63)");
    expect(disk.get(setup.destination.path!)).not.toMatch(/(?:Tempo\.|wpi::)configure\(/);
    expect(disk.get(drivebase)).toBe(team);
    expect(writes).not.toContain(drivebase);
  });

  it("prepares every destination before writing and preserves external edits", async () => {
    const generated = files();
    const poses = generated.find((file) => file.id === "poses")!;
    disk.set(poses.destination.path!, "team-owned file");
    await expect(writeRobotProject(generated)).rejects.toThrow("already exists");
    expect(writes).toEqual([]);
    disk.delete(poses.destination.path!);
    await writeRobotProject(generated);
    disk.set(poses.destination.path!, "external edit");
    writes.length = 0;
    await expect(writeRobotProject(generated)).rejects.toThrow("changed outside Tempo");
    expect(writes).toEqual([]);
  });

  it("leaves a setup file it does not track as it is, and takes it on an Overwrite with a backup", async () => {
    const generated = files();
    const setup = generated.find((file) => file.id === "setup")!;
    disk.set(setup.destination.path!, "a team file of the same name");
    await expect(writeRobotProject([setup])).rejects.toBeInstanceOf(ExternalEditsError);
    expect(writes).toEqual([]);
    const result = await writeRobotProject([setup], { overwrite: [setup.destination.path!] });
    expect(disk.get(setup.destination.path!)).toBe(setup.text);
    expect(result.backups.map((backup) => backup.path)).toEqual([`/backups/${setup.destination.path!.split("/").at(-1)}.bak`]);
  });

  it("overwrites a formatted generated file only when asked, and names its backup", async () => {
    const generated = files();
    await writeRobotProject(generated);
    const setup = generated.find((file) => file.id === "setup")!.destination.path!;
    const poses = generated.find((file) => file.id === "poses")!.destination.path!;
    disk.set(setup, disk.get(setup)!.replace(/\n/g, "\n\n"));
    disk.set(poses, disk.get(poses)! + "\n");
    writes.length = 0;
    const refused = await writeRobotProject(generated).catch((error: unknown) => error);
    expect(refused).toBeInstanceOf(ExternalEditsError);
    expect((refused as ExternalEditsError).paths).toEqual([setup, poses]);
    expect((refused as Error).message).toMatch(/Overwrite replaces their edits with Tempo's and keeps a backup, or revert them/);
    expect(writes).toEqual([]);
    const result = await writeRobotProject(generated, { overwrite: [setup, poses] });
    expect(result.backups.map((backup) => backup.path).sort()).toEqual([`/backups/${setup.split("/").at(-1)}.bak`, `/backups/${poses.split("/").at(-1)}.bak`].sort());
    expect(disk.get(setup)).toBe(generated.find((file) => file.id === "setup")!.text);
    await writeRobotProject(generated);
  });

  it("rejects a path that leaves the robot folder, and two whole files at one path, without file access", async () => {
    const generated = files();
    for (const path of ["../out.java", "/out.java", "a/../../out.java", generated[1].destination.path!]) {
      bridge.mockClear();
      await expect(writeRobotProject([{ ...generated[0], destination: { ...generated[0].destination, path } }, ...generated.slice(1)]))
        .rejects.toThrow(path === generated[1].destination.path ? "so it can hold one piece" : "Each file must be inside the robot folder.");
      expect(bridge.mock.calls.filter(([command]) => command !== "write_file")).toEqual([]);
    }
  });
});

it("keeps Java autos in RobotContainer as public final fields on every write", async () => {
  const settings = useSettingsStore.getState();
  const destinations = insertedDestinations().java;
  settings.update({ defaultLang: "java", robotCode: { ...settings.robotCode, java: destinations } });
  const state = useSettingsStore.getState(), robot = useRobotStore.getState().config;
  const autos = (start: number) => robotProjectFiles(robot, "java", "2026", destinations,
    { imports: "import com.tempo.Composer;", body: `Composer route = Composer.startAt(${start}, 0, 0);` }, [], defaultPathLimits(state, robot))
    .find((file) => file.id === "autos")!;
  disk.set("frc/robot/RobotContainer.java", "package frc.robot;\n\npublic class RobotContainer {\n  public RobotContainer() {\n  }\n}\n");
  await writeRobotProject([autos(0)]);
  expect(disk.get("frc/robot/RobotContainer.java")).toContain("public final Composer route = Composer.startAt(0, 0, 0);");
  await writeRobotProject([autos(1)]);
  expect(disk.get("frc/robot/RobotContainer.java")).toContain("public final Composer route = Composer.startAt(1, 0, 0);");
  expect(disk.get("frc/robot/RobotContainer.java")).not.toMatch(/^\s*Composer route/m);
});

it("offers Python autos the spots of __init__ in a module that is not named for its class", () => {
  const source = "class RobotContainer:\n    def __init__(self):\n        super().__init__()\n        self.configure_bindings()\n";
  useSettingsStore.getState().update({ defaultLang: "python" });
  expect(fileSpots("autos", "python", { path: "robotcontainer.py", name: "robotcontainer.py", source }).map((spot) => spot.label))
    .toEqual(["Start of __init__, before self.configure_bindings()", "End of __init__, after self.configure_bindings()"]);
  expect(placement("autos", "python", insertedDestinations().python)).not.toHaveProperty("className");
  // a Java or C++ file is named for the class it declares, and the Python config and waypoints name their module.
  expect(placement("autos", "java", insertedDestinations().java)!.className).toBe("RobotContainer");
  expect(placement("autos", "cpp", insertedDestinations().cpp)!.className).toBe("RobotContainer");
  expect(placement("poses", "python", { homes: { poses: { path: "constants.py", kind: "block" } } })!.className).toBe("constants");
});

describe("settings migrated from a connected autos file", () => {
  it.each([
    ["python", "my-autos.py", "class RobotContainer:\n    def __init__(self):\n        self.drive = None\n"],
    ["cpp", "auto/RobotContainer.cpp", "#include \"RobotContainer.h\"\n\nRobotContainer::RobotContainer() {\n}\n"],
  ] as const)("keeps generating and writing %s autos into %s", async (lang, path, existing) => {
    const migrated = homesFromLegacy(legacySettings(undefined, lang, path), { codebaseDir: "/robot", lang, local: {}, workspace: {}, stopped: [] });
    expect(migrated[lang].homes).toEqual({ autos: { path, kind: "block" } });
    expect(destinationIssue(migrated[lang], lang)).toBeNull();
    const settings = useSettingsStore.getState();
    settings.update({ defaultLang: lang, robotCode: { ...settings.robotCode, [lang]: migrated[lang] } });
    const state = useSettingsStore.getState(), robot = useRobotStore.getState().config;
    const files = robotProjectFiles(robot, lang, "2026", migrated[lang], { imports: "", body: lang === "python" ? "x = 1" : "int x = 1;" }, [], defaultPathLimits(state, robot));
    const autos = files.find((file) => file.id === "autos")!;
    expect(autos).toMatchObject({ wholeFile: false, destination: { path, connected: true } });
    disk.set(path, existing);
    await writeRobotProject([autos]);
    expect(disk.get(path)).toContain(lang === "python" ? "x = 1" : "int x = 1;");
    expect(bridge).toHaveBeenCalledWith("list_code_files", expect.objectContaining({ extensions: expect.arrayContaining(["cc", "cxx", "hpp", "hh"]) }));
  });
});
