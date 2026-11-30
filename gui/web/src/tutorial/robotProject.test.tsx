import { act, cleanup, fireEvent, render, waitFor } from "@testing-library/react";
import { RobotCodeScreen } from "../features/robotCode/RobotCodeScreen";
import { SettingsModal } from "../features/settings/SettingsModal";
import { existsSync, mkdtempSync, readFileSync, rmSync, writeFileSync } from "node:fs";
import { tmpdir } from "node:os";
import { join } from "node:path";
import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";
import { fakeDesktop, type FakeDesktop } from "../test/fakeDesktop";
import { currentPracticeFolder, setWorkspaceActivity } from "../workspace/activity";
import { insidePracticeFolder, invoke, isTauri } from "../platform/tauriBridge";
import { availableLessons, LESSONS, type LessonStep } from "./lessons";
import { TutorialRuntime } from "./runtime";
import { extendedIssue } from "./extendedChecks";
import { practiceControls } from "./controlState";
import { mode, stepInUnits } from "./stepModel";
import {
  endPracticeProject, practicePaths, practiceProject, readPracticeProject,
  ROBOT_PROJECT_LESSON, startPracticeProject,
} from "./practiceProject";
import { useEditorStore } from "../features/paths/pathEditorStore";
import { useSettingsStore } from "../features/settings/settingsStore";
import { useRobotStore } from "../features/robot/robotStore";
import { useProjectStore } from "../workspace/projectStore";
import { usePackStore } from "../features/packs/packStore";
import { useCodeSyncStore } from "../features/sync/syncStore";
import { setLiveUpdate, updateFile } from "../features/sync/liveUpdate";
import { checkReadBack } from "../features/robotCode/readBack";
import { writeRobotProject } from "../features/robotCode/projectSync";
import { workspaceRobotFiles } from "../features/robotCode/workspaceFiles";
import { configureSnippet } from "../features/robotCode/configureCall";
import { createFile, suggestedFileName } from "../features/robotCode/homes";
import { PIECES, PIECE_NAME, type Piece } from "../features/robotCode/destinations";
import { withDestinationFiles } from "../features/robotCode/where";
import { formatQuantityText } from "../units/measurements";
import { pickProjectPath } from "../platform/projectPicker";
import { capturePractice, decodePractice } from "./practiceWorkspace";

const planner = { init: vi.fn(), parsePack: vi.fn(), loadPack: vi.fn(), planRouted: vi.fn(), planPreview: vi.fn() };
const lesson = LESSONS.find((item) => item.id === ROBOT_PROJECT_LESSON)!;
const step = (id: string) => stepInUnits(lesson.steps.find((item) => item.id === id)!, useSettingsStore.getState());
const issue = (id: string) => {
  const authored = step(id);
  return extendedIssue(authored, useEditorStore.getState().currentProject()!, {});
};
let desktop: FakeDesktop;
let runtime: TutorialRuntime;

beforeEach(() => {
  localStorage.clear();
  useSettingsStore.setState({ units: "m", angularUnit: "deg", massUnit: "kg", speedUnit: undefined, accelerationUnit: undefined, robotUnits: "editor" });
  setWorkspaceActivity("practice");
  useEditorStore.setState(useEditorStore.getInitialState(), true);
});
afterEach(async () => {
  cleanup();
  runtime?.dispose();
  await endPracticeProject();
  setWorkspaceActivity("workspace");
  vi.unstubAllGlobals();
  desktop?.dispose();
});

describe("in the browser", () => {
  beforeEach(() => { runtime = new TutorialRuntime(planner); });

  it("is not listed and does not open", () => {
    expect(LESSONS.map((item) => item.id)).toContain(ROBOT_PROJECT_LESSON);
    expect(availableLessons().map((item) => item.id)).not.toContain(ROBOT_PROJECT_LESSON);
    runtime.open(ROBOT_PROJECT_LESSON);
    expect(runtime.state.getState().lesson).toBeNull();
    expect(runtime.progress.notice).toMatch(/not available/);
    expect(currentPracticeFolder()).toBeNull();
  });

  it("keeps desktop file commands closed to practice", async () => {
    expect(isTauri()).toBe(false);
    await expect(invoke("read_code_file", { root: "/robot", path: "Robot.java" })).rejects.toThrow(/unavailable/);
  });
});

describe("in the desktop app", () => {
  beforeEach(() => {
    desktop = fakeDesktop();
    vi.stubGlobal("__TAURI__", { core: { invoke: desktop.invoke } });
    runtime = new TutorialRuntime(planner);
  });
  const opened = async () => {
    runtime.open(ROBOT_PROJECT_LESSON, true);
    await waitFor(() => expect(practiceProject.getState().read).toBe(true));
    return practiceProject.getState().folder!;
  };

  it("is listed after Save, export and integrate", () => {
    const ids = availableLessons().map((item) => item.id);
    expect(ids.indexOf(ROBOT_PROJECT_LESSON)).toBe(ids.indexOf("save-and-deploy") + 1);
  });

  it("creates a practice copy of the command-based template and removes it when the lesson ends", async () => {
    const folder = await opened();
    expect(desktop.practice()).toBe(folder);
    const files = Object.keys(practiceProject.getState().files);
    for (const name of ["Main.java", "Robot.java", "RobotContainer.java", "Drivetrain.java", "commands/Autos.java", "subsystems/ExampleSubsystem.java"]) {
      expect(files).toContain(`PracticeRobot/src/main/java/frc/robot/${name}`);
    }
    expect(existsSync(join(folder, "PracticeRobot", "build.gradle"))).toBe(true);
    expect(isTauri()).toBe(true);
    // Back keeps the files the earlier steps wrote.
    runtime.state.setState((state) => ({ record: { ...state.record!, stepId: "copy-call" } }));
    runtime.back();
    expect(desktop.practice()).toBe(folder);
    // Reset starts over in a new folder.
    runtime.open(ROBOT_PROJECT_LESSON, true);
    await waitFor(() => expect(practiceProject.getState().folder).not.toBe(folder));
    expect(existsSync(folder)).toBe(false);
    const second = practiceProject.getState().folder!;
    runtime.picker();
    await waitFor(() => expect(existsSync(second)).toBe(false));
    expect(desktop.practice()).toBeNull();
    expect(currentPracticeFolder()).toBeNull();
    expect(isTauri()).toBe(false);
  });

  it("leaves nothing locked when the lesson closes while its project is being created", async () => {
    let finish!: () => void;
    desktop.hold.create = new Promise<void>((resolve) => { finish = resolve; });
    runtime.open(ROBOT_PROJECT_LESSON, true);
    await waitFor(() => expect(desktop.calls.some((call) => call.cmd === "create_practice_project")).toBe(true));
    // the host page closes the lesson, as Exit lesson or a reload does.
    await desktop.invoke("set_practice_lesson", { open: false });
    finish();
    await waitFor(() => expect(practiceProject.getState().error).toMatch(/closed/));
    expect(practiceProject.getState().folder).toBeNull();
    expect(currentPracticeFolder()).toBeNull();
    expect(desktop.practice()).toBeNull();
    // a team folder is reachable again.
    const team = mkdtempSync(join(tmpdir(), "tempo-team-"));
    try {
      writeFileSync(join(team, "Robot.java"), "team");
      await expect(desktop.invoke("read_code_file", { root: team, path: "Robot.java" })).resolves.toBe("team");
    } finally { rmSync(team, { recursive: true, force: true }); }
    // no lesson is open, so no later create runs either.
    await expect(desktop.invoke("create_practice_project", { files: [] })).rejects.toThrow(/lesson is open/);
  });

  it("removes the practice project when another lesson opens", async () => {
    const folder = await opened();
    runtime.open("first-motion");
    await waitFor(() => expect(existsSync(folder)).toBe(false));
    expect(currentPracticeFolder()).toBeNull();
  });

  it("keeps every write inside the practice folder", async () => {
    const folder = await opened();
    const outside = join(folder, "..");
    const before = desktop.calls.length;
    for (const root of [outside, "/", `${folder}-sibling`, join(folder, "PracticeRobot", "..", "..", "team")]) {
      for (const [cmd, args] of [["write_code_file", { path: "Robot.java", expectedContents: "", contents: "x" }],
        ["create_code_file", { path: "Robot.java", contents: "x" }], ["write_deploy_pack", { expectedContents: null, contents: "x" }],
        ["read_code_file", { path: "Robot.java" }]] as const) {
        await expect(invoke(cmd, { root, ...args }), `${cmd} ${root}`).rejects.toThrow(/unavailable/);
      }
    }
    for (const cmd of ["write_file", "read_file", "pick_codebase_path", "open_external_url"]) {
      await expect(invoke(cmd, { path: join(folder, "x.java"), contents: "x" })).rejects.toThrow(/unavailable/);
    }
    expect(desktop.calls.length).toBe(before);
    expect(insidePracticeFolder(join(folder, "PracticeRobot"))).toBe(true);
    expect(insidePracticeFolder(`${folder}/PracticeRobot/../../team`)).toBe(false);
    // a path that reaches the shell is checked there too.
    await expect(desktop.invoke("write_code_file", { root: outside, path: "x.java", expectedContents: "", contents: "x" })).rejects.toThrow(/locked/);
  });

  it("chooses only inside the practice project, as its Java source folder", async () => {
    const folder = await opened();
    expect(await pickProjectPath(true, "")).toBe(practicePaths(folder).robot);
    expect(await pickProjectPath(false, practicePaths(folder).robot)).toBeNull();
    desktop.pick.folder = "/home/team/robot";
    await expect(pickProjectPath(true, "")).rejects.toThrow(/PracticeRobot/);
  });

  it.each([["LF", false], ["CRLF with a byte order mark", true]] as const)("passes each check on the practice project's files, the outside edit saved %s", async (_saved, windows) => {
    const folder = await opened();
    const { robot } = practicePaths(folder);
    const read = async () => { await readPracticeProject(); };
    // the Code mode button as the editor registers it while Code is shown.
    const codeMode = (id: string) => {
      useEditorStore.setState({ screen: { view: "path", id } });
      const group = document.createElement("div");
      group.setAttribute("aria-label", "Panel");
      const button = group.appendChild(document.createElement("button"));
      button.setAttribute("role", "tab");
      button.dataset.value = "code";
      document.body.append(group);
      practiceControls.setState({ entries: new Map([[{}, { element: button, state: { active: true } }]]) });
      expect(button.matches(mode("code"))).toBe(true);
    };
    const homeFile = (piece: Piece) => join(robot, useSettingsStore.getState().robotCode.java.homes[piece]!.path);

    // the practice workspace starts with no piece in a file.
    expect(useSettingsStore.getState().robotCode.java.homes).toEqual({});
    expect(issue("folder")).not.toBeNull();
    const codeDir = (await pickProjectPath(true, ""))!;
    useSettingsStore.getState().update({ codebaseDir: codeDir });
    expect(issue("folder")).toBeNull();

    // Create a file names the file itself in a practice project and writes all of it.
    for (const piece of PIECES) {
      expect(issue(`create-${piece}`)).not.toBeNull();
      expect(await createFile(piece)).toBe(suggestedFileName(piece, "java"));
      await read();
      expect(issue(`create-${piece}`)).toBeNull();
      expect(existsSync(homeFile(piece))).toBe(true);
    }
    expect(desktop.calls.some((call) => call.cmd === "pick_new_code_file")).toBe(false);
    expect(readFileSync(homeFile("setup"), "utf8")).toMatch(/public static final TempoConfig CONFIG = new TempoConfig\(\)/);
    const drivetrain = join(robot, "frc/robot/Drivetrain.java");
    // Tempo leaves the drive subsystem alone; the learner pastes the copied call into it.
    expect(readFileSync(drivetrain, "utf8")).not.toMatch(/Tempo\.configure/);
    expect(issue("paste-call")).not.toBeNull();
    const call = configureSnippet("java", "2026", useSettingsStore.getState().robotCode.java).call.split("\n").map((line) => `    ${line}`).join("\n");
    writeFileSync(drivetrain, readFileSync(drivetrain, "utf8").replace("    // Motors, gyro and pose estimator are created here.\n", `    // Motors, gyro and pose estimator are created here.\n${call}\n`));
    await read();
    expect(issue("paste-call")).toBeNull();

    useEditorStore.getState().loadProject(useProjectStore.getState().paths["tutorial-route"]);
    useEditorStore.getState().moveWaypoint(1, 8.5, 4); useEditorStore.getState().saveProject();
    codeMode("tutorial-route");
    expect(issue("changed")).toBeNull();
    codeMode("tutorial-return");
    expect(issue("same")).toBeNull();

    expect(issue("mass")).not.toBeNull();
    useRobotStore.getState().setRobot({ mass: "60 kg" });
    expect(issue("mass")).toBeNull();
    useEditorStore.setState({ screen: { view: "robot" } });
    expect(issue("setup-tab")).not.toBeNull();
    useEditorStore.setState({ screen: { view: "code", id: "setup" } });
    expect(issue("setup-tab")).toBeNull();

    // Write puts the moved waypoint and the new mass into their files.
    expect(issue("write")).not.toBeNull();
    await writeRobotProject(workspaceRobotFiles().files);
    await read();
    expect(issue("write")).toBeNull();
    expect(readFileSync(homeFile("autos"), "utf8")).toMatch(/\.to\(8\.5, 4\)/);

    expect(issue("copy-confirm")).not.toBeNull();
    await invoke("write_deploy_pack", { root: practicePaths(folder).project, expectedContents: null, contents: usePackStore.getState().getActivePackToml() });
    await read();
    expect(issue("copy-confirm")).toBeNull();

    const autos = homeFile("autos");
    expect(issue("edit-file")).not.toBeNull();
    const edited = readFileSync(autos, "utf8").replace(/\.to\(8\.5, 4\)/, ".to(9.5, 4)");
    // an editor on Windows may save with CRLF line ends and a byte order mark.
    writeFileSync(autos, windows ? `\uFEFF${edited.replace(/\n/g, "\r\n")}` : edited);
    await checkReadBack(); await read();
    expect(useProjectStore.getState().paths["tutorial-route"].waypoints[1].x).toBe(9.5);
    expect(issue("edit-file")).toBeNull();

    expect(issue("sync-live")).not.toBeNull();
    await act(async () => { await setLiveUpdate("autos", true); });
    expect(useCodeSyncStore.getState().live.autos?.enabled).toBe(true);
    await read();
    expect(issue("sync-live")).toBeNull();

    expect(issue("live-x")).not.toBeNull();
    useEditorStore.getState().loadProject(useProjectStore.getState().paths["tutorial-route"]);
    await act(async () => { useEditorStore.getState().moveWaypoint(1, 9, 4); useEditorStore.getState().saveProject(); });
    await updateFile("autos"); await read();
    expect(readFileSync(autos, "utf8")).toMatch(/\.to\(9, 4\)/);
    expect(issue("live-x")).toBeNull();
  }, 20_000);

  it("finds each Code screen and Settings step's target where its context leads, and the clicks pass its checks", async () => {
    await opened();
    Object.defineProperty(navigator, "clipboard", { configurable: true, value: { writeText: vi.fn().mockResolvedValue(undefined) } });
    useEditorStore.setState({ screen: { view: "code" } });
    // Settings stays open beside the Code screen, as the coach leads between them.
    render(<><RobotCodeScreen /><SettingsModal onClose={() => {}} /></>);
    const target = (id: string) => document.querySelector<HTMLElement>(step(id).target);
    // each access control in turn, as the coach leads; a click inside act() would not render until it ends.
    const reach = (id: string) => {
      for (const control of step(id).access ?? []) {
        if (!document.querySelector(control.ready)) fireEvent.click(document.querySelector<HTMLElement>(control.target)!);
        expect(document.querySelector(control.ready), `${id}: ${control.goal}`).not.toBeNull();
      }
      const found = target(id);
      expect(found, id).not.toBeNull();
      return found!;
    };

    const click = async (id: string) => {
      const found = reach(id);
      await act(async () => { fireEvent.click(found); });
    };
    await click("folder");
    await waitFor(() => expect(issue("folder")).toBeNull());
    // each piece is shown to copy, then gets its file from the card's Create a file.
    for (const piece of PIECES) {
      const name = () => withDestinationFiles(step(`${piece}-piece`).goal, "java", useSettingsStore.getState().robotCode.java);
      expect(name()).toBe(`Click ${PIECE_NAME[piece]}.`);
      await click(`${piece}-piece`);
      if (piece === "setup") await click("copy-setup");
      await click(`create-${piece}`);
      await waitFor(async () => { await readPracticeProject(); expect(issue(`create-${piece}`)).toBeNull(); });
      expect(name()).toBe(`Click ${suggestedFileName(piece, "java")}.`);
      expect(target(`create-${piece}`)).toBeNull();
    }
    await click("call-row");
    await click("copy-call");
    expect(vi.mocked(navigator.clipboard.writeText).mock.lastCall![0]).toMatch(/TempoSetup\.CONFIG/);

    act(() => useRobotStore.getState().setRobot({ mass: "60 kg" }));
    fireEvent.click(reach("setup-tab"));
    expect(issue("setup-tab")).toBeNull();
    await waitFor(() => expect(reach("write")).toBeEnabled());
    await click("write");
    await waitFor(async () => { await readPracticeProject(); expect(issue("write")).toBeNull(); });
    fireEvent.click(reach("copy-field"));
    expect(useEditorStore.getState().screen).toEqual({ view: "code", id: "deploy" });
    await waitFor(() => expect(target("copy-confirm")).not.toBeNull());
    await click("copy-confirm");
    await waitFor(async () => { await readPracticeProject(); expect(issue("copy-confirm")).toBeNull(); });

    await click("sync-live");
    await waitFor(() => expect(useCodeSyncStore.getState().live.autos?.enabled).toBe(true));
  }, 20_000);

  it("names every robot-project step's target with a lesson hook", () => {
    const hooks: Partial<Record<string, string>> = { folder: "robot-folder", write: "robot-code-write", "copy-call": "code-file-copy",
      "create-setup": "code-create-setup", "create-autos": "code-create-autos", "create-poses": "code-create-poses",
      "copy-field": 'data-code-section="deploy"', "copy-confirm": "code-copy-field", "edit-file": "practice-open-file", "sync-live": "sync-live-autos" };
    for (const [id, hook] of Object.entries(hooks)) expect((lesson.steps.find((item) => item.id === id) as LessonStep).target).toContain(hook!);
  });
});

it("names no file in lesson text before the learner creates it", () => {
  const none = { homes: {} };
  const said = (text: string) => withDestinationFiles(text, "java", none);
  const names = new RegExp(PIECES.map((piece) => suggestedFileName(piece, "java").replace(".java", "")).join("|"));
  for (const item of lesson.steps) {
    const text = [item.goal, formatQuantityText(item.why, useSettingsStore.getState()), ...(item.access ?? []).map((control) => control.goal)].join(" ");
    expect(text, item.id).not.toMatch(names);
    expect(said(text), item.id).not.toMatch(/\{file:/);
  }
  // every step up to a piece's Create a file names the piece, as its row does.
  for (const piece of PIECES) {
    const created = lesson.steps.findIndex((item) => item.id === `create-${piece}`);
    expect(created).toBeGreaterThan(0);
    const before = lesson.steps.slice(0, created + 1).flatMap((item) => [item.goal, formatQuantityText(item.why, useSettingsStore.getState())]).join(" ");
    expect(said(before)).not.toMatch(/\.java\b(?<!Drivetrain\.java)/);
    expect(said(lesson.steps.find((item) => item.id === `${piece}-piece`)!.goal)).toBe(`Click ${PIECE_NAME[piece]}.`);
  }
});

it("reads a practice workspace stored with class names per piece as one with no files", () => {
  setWorkspaceActivity("practice");
  runtime = new TutorialRuntime(planner);
  runtime.open("first-motion");
  const stored = capturePractice();
  const old = { java: { packageName: "frc.robot", setupClass: "TempoSetup", autosClass: "autos.TempoPaths", posesClass: "FieldPoses" } };
  expect(decodePractice({ ...stored, settings: { ...stored.settings, robotCode: old } })?.settings.robotCode)
    .toEqual({ java: { homes: {} }, python: { homes: {} }, cpp: { homes: {} } });
  const home = { path: "TempoSetup.java", kind: "file" as const };
  expect(decodePractice({ ...stored, settings: { ...stored.settings, robotCode: { java: { homes: { setup: home } } } } })?.settings.robotCode.java.homes)
    .toEqual({ setup: home });
});

it("starts no practice project outside a practice realm", async () => {
  setWorkspaceActivity("workspace");
  await startPracticeProject(true);
  expect(practiceProject.getState().folder).toBeNull();
  expect(() => setWorkspaceActivity("workspace")).not.toThrow();
});
