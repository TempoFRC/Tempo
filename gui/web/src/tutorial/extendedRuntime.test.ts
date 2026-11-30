import { afterEach, beforeEach, expect, it, vi } from "vitest";
import { TutorialRuntime } from "./runtime";
import { LESSONS } from "./lessons";
import { TutorialProgress, decodeProgress, PROGRESS_KEY } from "./progress";
import { practiceGeneration, practiceSignal } from "./signals";
import { capturePractice, decodePractice, practiceStamp } from "./practiceWorkspace";
import { applyPracticePreferences } from "./practicePreferences";
import { rememberPracticeCode } from "./codeDrafts";
import { useEditorStore } from "../features/paths/pathEditorStore";
import { useAutoEditorStore } from "../features/autos/autoEditorStore";
import { useRobotStore } from "../features/robot/robotStore";
import { useSettingsStore } from "../features/settings/settingsStore";
import { usePackStore } from "../features/packs/packStore";
import { usePackEditorStore } from "../features/packs/packEditorStore";
import { usePoseStore } from "../features/poses/poseStore";
import { useProjectStore } from "../workspace/projectStore";
import { useColorStore } from "../features/colors/colorStore";
import { useKeybindStore } from "../features/keybinds/keybindStore";
import { persistBindings, useBindingsStore } from "../features/bindings/bindingsStore";
import { applyWorkspace, buildWorkspace } from "../workspace/workspace";
import { setWorkspaceActivity } from "../workspace/activity";

let runtime: TutorialRuntime;
const planner = { init: vi.fn(), parsePack: vi.fn(), loadPack: vi.fn(), planRouted: vi.fn(), planPreview: vi.fn() };
beforeEach(() => {
  useSettingsStore.setState({ units: "m", angularUnit: "deg", massUnit: "kg", speedUnit: undefined, accelerationUnit: undefined, robotUnits: "editor" });
  localStorage.clear(); setWorkspaceActivity("practice");
  useEditorStore.setState(useEditorStore.getInitialState(), true);
  runtime = new TutorialRuntime(planner);
});
afterEach(() => { runtime.dispose(); setWorkspaceActivity("workspace"); vi.unstubAllGlobals(); });
function at(id: string, step: string) {
  runtime.open(id, true);
  expect(LESSONS.find((lesson) => lesson.id === id)?.steps.some((item) => item.id === step)).toBe(true);
  runtime.state.setState((state) => ({ record: { ...state.record!, stepId: step } }));
  if (id === "autos" || id === "auto-control") useAutoEditorStore.getState().loadAuto("tutorial-auto");
  useEditorStore.getState().select(1);
}
function readyAuto(routed = true) {
  const timeline = { ...useAutoEditorStore.getState().timeline, totalS: 2 };
  useAutoEditorStore.setState({ timeline });
  const receipt = { kind: "auto-plan" as const, generation: practiceGeneration(), stamp: practiceStamp(), timeline, routed };
  practiceSignal(receipt); return receipt;
}
function perform() { runtime.evaluate(); }
function autoReplay() {
  useAutoEditorStore.setState({ playing: true });
  perform(); useAutoEditorStore.getState().setCursorS(2);
}
function solvedAuto() {
  at("autos", "replay-auto");
  const store = useAutoEditorStore.getState();
  store.updateTyped("practice-return", { composerId: "tutorial-return" });
  store.updateTyped("practice-wait", { seconds: 1.5 });
  store.updateTyped("practice-run", { commandId: "practice-stow", estDurationS: 0.8 });
}

it("accepts a routed current auto as soon as it plays", () => {
  solvedAuto(); readyAuto(false); autoReplay(); expect(runtime.state.getState().passed).toBe(false);
  useAutoEditorStore.setState({ playing: false, cursorS: 0 }); readyAuto();
  expect(runtime.state.getState().passed).toBe(false);
  useAutoEditorStore.setState({ playing: true }); expect(runtime.state.getState().passed).toBe(true);
  useAutoEditorStore.setState({ playing: false, cursorS: 2 }); expect(runtime.state.getState().passed).toBe(true);
  useAutoEditorStore.getState().updateTyped("practice-wait", { seconds: 7 });
  readyAuto(); autoReplay(); expect(runtime.state.getState().passed).toBe(false);
});

it("keeps current playback when the same accepted auto timeline is reported again", () => {
  solvedAuto(); const receipt = readyAuto();
  useAutoEditorStore.setState({ playing: true, cursorS: 1 });
  practiceSignal(receipt);
  perform(); useAutoEditorStore.getState().setCursorS(2);
  expect(runtime.state.getState().passed).toBe(true);
});

it("keeps the current auto plan when an older request reports late", () => {
  solvedAuto(); const old = readyAuto();
  runtime.retry(); readyAuto(); autoReplay();
  expect(runtime.state.getState().passed).toBe(true);
  practiceSignal(old);
  expect(runtime.state.getState().passed).toBe(true);
});

it.each(["robot", "pack", "path", "binding", "retry", "timeline"])("rejects auto playback after a %s change", (kind) => {
  solvedAuto(); const old = readyAuto(); autoReplay(); expect(runtime.state.getState().passed).toBe(true);
  if (kind === "robot") useRobotStore.getState().setRobot({ mass: "56 kg" });
  if (kind === "pack") usePackStore.setState({ activePackId: null });
  if (kind === "path") useProjectStore.getState().updatePath("tutorial-return", { maxV: 2 });
  if (kind === "binding") useBindingsStore.setState({ bindings: { ...useBindingsStore.getState().bindings, commands: [] } });
  if (kind === "retry") runtime.retry();
  if (kind === "timeline") useAutoEditorStore.setState({ timeline: { ...old.timeline } });
  practiceSignal(old); autoReplay(); expect(runtime.state.getState().passed).toBe(false);
});

it("restores supporting stores and invalid code together without restoring playback", () => {
  at("robot-settings", "defaults");
  useRobotStore.getState().setRobot({ mass: "55 kg" });
  useSettingsStore.getState().update({ maxV: 2.5, showLearn: false });
  const pose = usePoseStore.getState().newPose("Pickup", { x: 8.5, y: 4, headingRad: 0 });
  useColorStore.getState().choose("highContrast");
  const draft = { document: "tutorial-route", language: "cpp" as const, text: "unfinished(?", valid: false };
  rememberPracticeCode(draft); practiceSignal({ kind: "code", draft });
  runtime.dispose(); runtime = new TutorialRuntime(planner); runtime.open("robot-settings");
  expect(useRobotStore.getState().config.mass).toBe("55 kg");
  expect(useSettingsStore.getState()).toMatchObject({ maxV: 2.5, showLearn: false });
  expect(usePoseStore.getState().poses[pose.id].x).toBe(8.5);
  expect(useColorStore.getState().active).toBe("highContrast");
  expect(runtime.progress.value.lessons["robot-settings"].codeDrafts?.["tutorial-route:cpp"]).toEqual(draft);
});

it("opens and resumes lessons in the names supplied by the host", () => {
  // the frame's store starts with Simple names off, as an unhydrated store does.
  useSettingsStore.setState({ simpleNames: false });
  applyPracticePreferences("?practice=1&names=simple");
  runtime.open("arrivals", true);
  expect(useSettingsStore.getState().simpleNames).toBe(true);
  useSettingsStore.getState().update({ simpleNames: false });
  runtime.dispose(); runtime = new TutorialRuntime(planner);
  applyPracticePreferences("?practice=1&names=simple");
  runtime.open("arrivals");
  expect(useSettingsStore.getState().simpleNames).toBe(true);
  applyPracticePreferences("?practice=1&names=other");
  expect(useSettingsStore.getState().simpleNames).toBe(true);
});

it("keeps Simple names out of practice snapshots and ignores legacy saved names", () => {
  useSettingsStore.setState({ simpleNames: true });
  runtime.open("arrivals", true);
  expect(useSettingsStore.getState().simpleNames).toBe(true);
  expect(capturePractice().settings).not.toHaveProperty("simpleNames");
  useSettingsStore.getState().update({ simpleNames: false });
  runtime.dispose(); runtime = new TutorialRuntime(planner);
  useSettingsStore.setState({ simpleNames: true });
  runtime.open("arrivals");
  expect(useSettingsStore.getState().simpleNames).toBe(true);
  expect(decodePractice({ ...capturePractice(), settings: { ...capturePractice().settings, simpleNames: "yes" } })?.settings).not.toHaveProperty("simpleNames");
  useSettingsStore.setState({ simpleNames: false });
});

it("requires the bumper edit and rejects the untouched seed again after reverting it", () => {
  at("robot-settings", "bumpers");
  const { bumper } = useRobotStore.getState().config;
  expect(runtime.state.getState().passed).toBe(false);
  useRobotStore.getState().setRobot({ bumper: { ...bumper, front: "0.09 m" } }); perform();
  expect(runtime.state.getState().passed).toBe(true);
  useRobotStore.getState().setRobot({ bumper });
  expect(runtime.state.getState().passed).toBe(false);
});

it("checks the parsed destination without an input receipt", () => {
  at("code-round-trip", "python");
  useEditorStore.getState().moveWaypoint(1, 9, 4);
  expect(runtime.state.getState().passed).toBe(true);
  useEditorStore.getState().moveWaypoint(1, 8, 4); expect(runtime.state.getState().passed).toBe(false);
  useEditorStore.getState().moveWaypoint(1, 9, 4); expect(runtime.state.getState().passed).toBe(true);
});

it("keeps workspace imports and preferences in memory without recovery, desktop or storage writes", async () => {
  localStorage.setItem("tempo.workspace-import.v1", "owner recovery");
  localStorage.setItem("tempo.settings.v2", "owner settings");
  const invoke = vi.fn(); vi.stubGlobal("__TAURI__", { core: { invoke } });
  at("save-and-deploy", "export");
  const bundle = buildWorkspace(0), contents = JSON.stringify(bundle);
  practiceSignal({ kind: "workspace-export", contents });
  await applyWorkspace(bundle); practiceSignal({ kind: "workspace-import", contents }); perform();
  expect(runtime.state.getState().passed).toBe(true);
  expect(useBindingsStore.getState().recoveryRequired).toBe(false);
  expect(localStorage.getItem("tempo.workspace-import.v1")).toBe("owner recovery");
  expect(localStorage.getItem("tempo.settings.v2")).toBe("owner settings");
  expect(Object.keys(localStorage).sort()).toEqual(["tempo-tutorial-progress:v1", "tempo.settings.v2", "tempo.workspace-import.v1"]);
  expect(invoke).not.toHaveBeenCalled();
  useSettingsStore.getState().update({ showLearn: false }); expect(runtime.state.getState().passed).toBe(true);
});

it("holds all seventeen untouched lesson snapshots within the progress bound", () => {
  for (const lesson of LESSONS) runtime.open(lesson.id);
  const raw = localStorage.getItem(PROGRESS_KEY)!;
  expect(raw.length).toBeLessThan(256_000);
  expect(Object.keys(decodeProgress(raw).lessons)).toHaveLength(17);
  expect(runtime.progress.sessionOnly).toBe(false);
});

it("observes document Undo and Redo separately from their geometry restoration", () => {
  at("editor-tools", "redo");
  const path = useEditorStore.getState();
  path.moveWaypoint(1, 8.5, 4); path.undo(); path.redo();
  expect(runtime.state.getState().passed).toBe(false);
  path.nudgeSelection(0.05, 0);
  expect(runtime.state.getState().passed).toBe(false);
  path.undo(); expect(runtime.state.getState().passed).toBe(false);
  path.redo(); perform(); expect(runtime.state.getState().passed).toBe(true);
});

it("does not treat an edit that clears redo history as Redo", () => {
  at("editor-tools", "redo");
  const path = useEditorStore.getState();
  path.nudgeSelection(0.05, 0);
  const nudged = useEditorStore.getState().waypoints[1];
  path.undo();
  path.moveWaypoint(1, nudged.x, nudged.y);
  expect(useEditorStore.getState().future).toHaveLength(0);
  expect(runtime.state.getState().passed).toBe(false);
  path.redo(); expect(runtime.state.getState().passed).toBe(false);
  path.undo(); path.redo(); expect(runtime.state.getState().passed).toBe(false);
  path.nudgeSelection(0.05, 0); path.undo(); path.redo(); perform();
  expect(runtime.state.getState().passed).toBe(true);
  path.moveWaypoint(1, 9, 4); expect(runtime.state.getState().passed).toBe(false);
});

it("requires Redo to restore the nudged revision after multiple history actions", () => {
  at("editor-tools", "redo");
  const path = useEditorStore.getState();
  path.moveWaypoint(1, 8.5, 4);
  path.nudgeSelection(0.05, 0);
  path.undo(); path.undo(); path.redo();
  expect(runtime.state.getState().passed).toBe(false);
  path.redo(); perform(); expect(runtime.state.getState().passed).toBe(true);
});

it("accepts validated practice binding edits without a persistence error or normal write", async () => {
  runtime.open("robot-actions");
  const write = vi.spyOn(Storage.prototype, "setItem");
  useBindingsStore.getState().setBindings((bindings) => ({ ...bindings,
    commands: bindings.commands.map((command) => ({ ...command, codeRefs: { ...command.codeRefs, java: "collectPiece" } })) }));
  await persistBindings(useBindingsStore.getState().bindings);
  expect(useBindingsStore.getState().migrationError).toBeNull();
  expect(write.mock.calls.every(([key]) => key === PROGRESS_KEY)).toBe(true);
  write.mockRestore();
});

it("resets every supporting store when changing lessons, including invalid pack text and shortcuts", () => {
  at("packs-and-zones", "toml");
  usePackEditorStore.setState({ id: "practice-rebuilt-2026", toml: "invalid(", revision: 1 });
  useKeybindStore.setState({ overrides: { "playback.toggle": { 1: "Ctrl+Alt+p" } } });
  const snapshot = capturePractice(); expect(decodePractice(snapshot)).toBeDefined();
  runtime.open("first-motion");
  expect(usePackEditorStore.getState().id).toBeNull();
  expect(useKeybindStore.getState().overrides).toEqual({});
  expect(useSettingsStore.getState()).toMatchObject({ showLearn: true, maxV: 4.5, maxA: 6, maxC: 8.1 });
  expect(new TutorialProgress().value.lessons["packs-and-zones"].workspace?.bundle.packs["practice-rebuilt-2026"].toml).toBe("invalid(");
});

it("keeps an invalid saved draft blocking repair before its code view mounts", () => {
  at("code-round-trip", "repair");
  useEditorStore.getState().moveWaypoint(1, 8.5, 4);
  const draft = { document: "tutorial-route", language: "java" as const, text: ".to(?, 4)", valid: false };
  rememberPracticeCode(draft); practiceSignal({ kind: "code", draft });
  runtime.open("code-round-trip");
  expect(useEditorStore.getState().codeBlocked).toBe(false);
  expect(useEditorStore.getState().waypoints[1].x).toBe(8.5);
  expect(runtime.state.getState().record?.stepId).toBe("repair");
  expect(runtime.state.getState().passed).toBe(false);
  rememberPracticeCode({ ...draft, text: ".to(8.5, 4)", valid: true });
  expect(runtime.state.getState().passed).toBe(true);
});

it("checks the step's path even when another open path already has the requested pose", () => {
  at("saved-poses", "link");
  const pose = usePoseStore.getState().newPose("Pickup", { x: 8, y: 4, headingRad: 0 });
  const projects = useProjectStore.getState();
  const first = projects.paths["tutorial-route"], returning = projects.paths["tutorial-return"];
  const waypoints = first.waypoints.map((waypoint, index) => index === 1 ? { ...waypoint, poseId: pose.id } : waypoint);
  projects.updatePath(first.id, { waypoints });
  useEditorStore.getState().loadProject({ ...first, waypoints });
  expect(runtime.state.getState().passed).toBe(false);
  projects.updatePath(returning.id, { waypoints: returning.waypoints.map((waypoint, index) => index === 1
    ? { ...waypoint, poseId: pose.id, x: pose.x, y: pose.y } : waypoint) });
  expect(runtime.state.getState().passed).toBe(true);
  expect(useEditorStore.getState().pathId).toBe(first.id);
});
