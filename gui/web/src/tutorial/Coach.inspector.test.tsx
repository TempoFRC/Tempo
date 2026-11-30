import { quantize } from "../units/precision";
import { parseMeasurementInput, roundCommittedValue } from "../units/measurements";
import { practiceQuantity } from "./quantities";
import { scopedUnits } from "../units/preferences";
import { act, cleanup, fireEvent, render, screen, waitFor, within } from "@testing-library/react";
import { afterEach, beforeEach, expect, it, vi } from "vitest";
import { EditorShell } from "../app/EditorShell";
import { PathPanel } from "../features/paths/PathPanel";
import { RobotConfig } from "../features/robot/RobotConfig";
import { UNIT_CHOICES, SCOPED_UNIT_CHOICES } from "../test/quantityDrafts";
import { stepInUnits } from "./stepModel";
import { WaypointInspector } from "../features/paths/WaypointInspector";
import { useSettingsStore } from "../features/settings/settingsStore";
import { useEditorStore } from "../features/paths/pathEditorStore";
import { useAutoEditorStore } from "../features/autos/autoEditorStore";
import { AutoPage } from "../test/autoPage";
import { usePoseStore } from "../features/poses/poseStore";
import { SettingsModal } from "../features/settings/SettingsModal";
import { setWorkspaceActivity } from "../workspace/activity";
import { useProjectStore } from "../workspace/projectStore";
import { Coach } from "./Coach";
import { TutorialRuntime } from "./runtime";

let runtime: TutorialRuntime;
beforeEach(() => {
  localStorage.clear(); setWorkspaceActivity("practice");
  useSettingsStore.setState({ units: "m", angularUnit: "deg" });
  runtime = new TutorialRuntime({ init: vi.fn(), parsePack: vi.fn(), loadPack: vi.fn(), planPreview: vi.fn(), planRouted: vi.fn() });
  vi.spyOn(Element.prototype, "getBoundingClientRect").mockReturnValue({ x: 500, y: 400, left: 500, top: 400, right: 600, bottom: 430, width: 100, height: 30, toJSON() {} });
  Element.prototype.scrollIntoView = vi.fn();
});
afterEach(() => { cleanup(); runtime.dispose(); setWorkspaceActivity("workspace"); vi.restoreAllMocks(); vi.unstubAllGlobals(); });

function start(lesson: string, step: string, document = "tutorial-route") {
  runtime.open(lesson);
  for (let remaining = 100; runtime.state.getState().record?.stepId !== step && remaining > 0; remaining--) runtime.advance(true);
  useEditorStore.getState().loadProject(useProjectStore.getState().paths[document]);
  useEditorStore.getState().setScreen({ view: "path", id: document });
}
function Inspector() {
  return <>    <div aria-label="Panel"><button role="tab" data-value="list" aria-selected="true" /></div>
    <div data-waypoint-head="1" /><div data-section="position"><button aria-expanded="true" /></div><div data-section="leg"><button aria-expanded="true" /></div>
    <WaypointInspector index={1} /><Coach runtime={runtime} /></>;
}
const target = () => document.querySelector<HTMLElement>('[data-tutorial-target="true"]')!;
const at = (step: string) => waitFor(() => expect(runtime.state.getState().record?.stepId).toBe(step));

it("opens the position source menu before detaching a saved waypoint", async () => {
  start("saved-poses", "unlink-menu", "tutorial-return");
  const pose = usePoseStore.getState().newPose("Pickup", { x: 8.5, y: 4 });
  useEditorStore.getState().updateWaypoint(1, { poseId: pose.id, x: pose.x, y: pose.y });
  render(<Inspector />);
  expect(screen.queryByRole("button", { name: "Use coordinates" })).toBeNull();
  expect(target()).toBe(screen.getByRole("combobox", { name: "position source" }));
  fireEvent.click(target()); await at("unlink");
  expect(target()).toBe(screen.getByRole("option", { name: "Custom position" }));
  fireEvent.click(target()); await at("independent-x");
  expect(useEditorStore.getState().waypoints[1]).toMatchObject({ poseId: null, x: 8.5, y: 4 });
  expect(target()).toBe(screen.getByLabelText("waypoint x"));
});

function RotationEditor() {
  return <><EditorShell header={null} listLabel="The path" mode="list" onModeChange={vi.fn()}
    properties={<PathPanel issues={[]} onShowCode={() => {}} />} code={null} canvas={null} /><Coach runtime={runtime} /></>;
}

it("adds Stow from Waypoint 1's Commands without leaving the waypoint", async () => {
  vi.stubGlobal("matchMedia", () => ({ matches: true, addEventListener() {}, removeEventListener() {} }));
  start("events-and-hooks", "open-commands");
  useEditorStore.getState().select(1);
  render(<RotationEditor />);
  const coach = () => document.querySelector<HTMLElement>(".tutorial-coach")!;
  const direct = () => waitFor(() => { expect(target()).not.toBeNull(); expect(coach().getAttribute("data-recovery")).toBeNull(); });
  const section = screen.getByTestId("wp-commands");
  await direct();
  expect(target()).toBe(section.querySelector(":scope > button"));
  fireEvent.click(target()); await at("add-command"); await direct();
  expect(target()).toBe(within(section).getByRole("button", { name: "Add command" }));
  fireEvent.click(target()); await at("stow-menu"); await direct();
  expect(useEditorStore.getState().selected).toBe(1);
  expect(target()).toBe(within(section).getByRole("combobox", { name: "command 2" }));
  fireEvent.click(target()); await at("stow"); await direct();
  expect(target()).toBe(screen.getByRole("option", { name: "Stow" }));
  fireEvent.click(target()); await at("after-event");
  expect(within(section).getByRole("combobox", { name: "command 2 timing" })).toHaveTextContent("After arriving");
  expect(useEditorStore.getState().waypoints[1].events).toMatchObject([{ name: "Collect" }, { name: "Stow", phase: "after" }]);
});

it.each(UNIT_CHOICES)("teaches rotation editing in the panel and returns to the code replay under %j", async (preferences) => {
  vi.stubGlobal("matchMedia", () => ({ matches: true, addEventListener() {}, removeEventListener() {} }));
  useSettingsStore.setState(preferences);
  start("code-round-trip", "rotation");
  useEditorStore.getState().select(1);
  render(<RotationEditor />);
  const section = screen.getByTestId("wp-rotation");
  // a closed section is opened first, then the coach points at its add button.
  const head = section.querySelector<HTMLButtonElement>(":scope > button")!;
  if (head.getAttribute("aria-expanded") === "false") { expect(target()).toBe(head); fireEvent.click(target()); }
  await waitFor(() => expect(target()).toBe(within(section).getByRole("button", { name: "Add rotation target" })));
  expect(useEditorStore.getState().rotTargets).toHaveLength(0);
  fireEvent.click(target()); await at("rotation-angle");
  const editor = document.querySelector<HTMLElement>('[data-item-panel^="rot:"]')!;
  expect(editor).toContainElement(target());
  expect(document.querySelector(".tutorial-coach")).not.toHaveAttribute("data-recovery");
  const step = stepInUnits(runtime.state.getState().lesson!.steps.find((step) => step.id === "rotation-angle")!, useSettingsStore.getState());
  if (step.action.kind !== "type") throw new Error("Expected rotation entry");
  fireEvent.change(target(), { target: { value: step.action.value } }); await at("close-rotation");
  expect(useEditorStore.getState().rotTargets[0]).toMatchObject({ segment: 1, at: 0.5,
    rad: roundCommittedValue(parseMeasurementInput(step.action.value, "rad", preferences)!, "rad", preferences) });
  expect(target()).toBe(screen.getByRole("button", { name: "Deselect" }));
  fireEvent.click(target()); await at("replay-code");
  expect(document.querySelector('[data-item-panel]')).toBeNull();
});

it.each(SCOPED_UNIT_CHOICES)("shows and accepts robot lesson values in Robot units under %j", async (preferences) => {
  useSettingsStore.setState(preferences);
  runtime.open("robot-settings");
  for (let remaining = 100; runtime.state.getState().record?.stepId !== "length" && remaining > 0; remaining--) runtime.advance(true);
  useEditorStore.getState().setScreen({ view: "robot" });
  render(<><RobotConfig /><Coach runtime={runtime} /></>);
  const shown = scopedUnits(preferences, "robot").units;
  const coach = screen.getByRole("region", { name: "Lesson coach" });
  const instruction = within(coach).getByRole("heading").textContent!;
  const text = /^Enter (.+) in Length\.$/.exec(instruction)![1];
  expect(quantize(Number(text) * (shown === "m" ? 1 : 0.0254))).toBeCloseTo(practiceQuantity(0.7, "m", scopedUnits(preferences, "robot")).value, 14);
  expect(screen.getByRole("combobox", { name: "Length unit" })).toHaveTextContent(shown);
  fireEvent.change(target(), { target: { value: text } });
  await at("mass");
  expect(useSettingsStore.getState()).toMatchObject(preferences);
});

it("opens Ending early on the auto's drive step before exposing its End when", async () => {
  runtime.open("robot-actions");
  useEditorStore.getState().setScreen({ view: "auto", id: "tutorial-auto" });
  useAutoEditorStore.getState().loadAuto("tutorial-auto");
  act(() => useAutoEditorStore.getState().selectNode("practice-drive"));
  render(<>    <AutoPage /><Coach runtime={runtime} /></>);
  // the section was closed when it was last left, so the step must open it.
  const opener = within(screen.getByTestId("drive-ending")).getAllByRole("button")[0];
  if (opener.getAttribute("aria-expanded") === "true") fireEvent.click(opener);
  expect(opener).toHaveAttribute("aria-expanded", "false");
  for (let remaining = 100; runtime.state.getState().record?.stepId !== "open-auto.ending" && remaining > 0; remaining--) act(() => runtime.advance(true));
  expect(target()).toBe(opener);
  fireEvent.click(target()); await at("end-when-menu");
  expect(target()).toBe(screen.getByRole("combobox", { name: "End when" }));
  expect(target()).toBeVisible();
});


it.each(["ArrowRight", "ArrowDown", "End"])("credits Tolerance Custom only after %s selects it", async (key) => {
  start("robot-actions", "tolerance"); render(<Inspector />);
  const group = screen.getByRole("radiogroup", { name: "Arrive within" });
  const custom = within(group).getByRole("radio", { name: "Custom" });
  const defaults = within(group).getByRole("radio", { name: "Default" });
  expect(target()).toBe(custom);
  expect(custom).toHaveAttribute("aria-checked", "false");
  const curve = within(screen.getByRole("radiogroup", { name: "curve" })).getByRole("radio", { name: "Smooth" });
  curve.focus(); fireEvent.keyDown(curve, { key: "ArrowRight" });
  defaults.focus(); fireEvent.keyDown(defaults, { key: "Home" });
  fireEvent.keyDown(defaults, { key: "ArrowRight", shiftKey: true });
  await act(async () => { await new Promise((resolve) => setTimeout(resolve, 250)); });
  expect(runtime.state.getState().record?.stepId).toBe("tolerance");
  expect(runtime.state.getState().passed).toBe(false);
  fireEvent.keyDown(defaults, { key }); await at("translation");
  expect(custom).toHaveAttribute("aria-checked", "true");
  expect(useEditorStore.getState().waypoints[1].tolerance).toEqual({ transM: 0.05, rotRad: 0.0349 });
  expect(target()).toBe(screen.getByLabelText("Arrive within position error"));
});

it("recovers Workspace through its tab before highlighting Backup Export", async () => {
  runtime.open("save-and-deploy");
  for (let remaining = 100; runtime.state.getState().record?.stepId !== "export" && remaining > 0; remaining--) runtime.advance(true);
  render(<><SettingsModal initialTab="appearance" onClose={vi.fn()} /><Coach runtime={runtime} /></>);
  const workspace = screen.getByRole("tab", { name: "Workspace" });
  expect(target()).toBe(workspace);
  expect(workspace).toHaveAttribute("aria-selected", "false");
  fireEvent.click(workspace);
  await waitFor(() => expect(target()).toBe(screen.getByRole("button", { name: "Export" })));
  expect(screen.getByRole("region", { name: "Backup" })).toContainElement(target());
  expect(screen.getByRole("dialog")).toContainElement(screen.getByRole("region", { name: "Lesson coach" }));
  expect(runtime.state.getState().passed).toBe(false);
});
