import { act, cleanup, fireEvent, render, screen, waitFor } from "@testing-library/react";
import { afterEach, beforeEach, expect, it, vi } from "vitest";
import { Coach, coachPlacement } from "./Coach";
import { TutorialRuntime } from "./runtime";
import { LESSONS } from "./lessons";
import { revealControl, resolveControl } from "./revealControl";
import { setWorkspaceActivity } from "../workspace/activity";
import { useEditorStore } from "../features/paths/pathEditorStore";

let runtime: TutorialRuntime;
beforeEach(() => {
  localStorage.clear(); setWorkspaceActivity("practice");
  runtime = new TutorialRuntime({ init: vi.fn(), parsePack: vi.fn(), loadPack: vi.fn(), planPreview: vi.fn(), planRouted: vi.fn() });
  vi.spyOn(Element.prototype, "getBoundingClientRect").mockReturnValue({ x: 500, y: 400, left: 500, top: 400, right: 600, bottom: 430, width: 100, height: 30, toJSON() {} });
  Element.prototype.scrollIntoView = vi.fn();
});
afterEach(() => { cleanup(); runtime.dispose(); setWorkspaceActivity("workspace"); vi.restoreAllMocks(); });

it("waits for the destination screen and advances without Continue", async () => {
  runtime.open("first-motion");
  const correct = vi.fn(() => useEditorStore.getState().setScreen({ view: "path", id: "tutorial-route" })), wrong = vi.fn();
  render(<><div data-testid="card-tutorial-route"><button className="project-card__open" onClick={correct}>Open Across REBUILT</button></div>
    <button onClick={wrong}>Unrelated control</button><Coach runtime={runtime} /></>);
  expect(correct).not.toHaveBeenCalled();
  expect(screen.queryByRole("button", { name: "Continue" })).toBeNull();
  fireEvent.click(screen.getByRole("button", { name: "Unrelated control" }));
  expect(runtime.state.getState().passed).toBe(false);
  fireEvent.click(screen.getByRole("button", { name: "Open Across REBUILT" }));
  await waitFor(() => expect(runtime.state.getState().record?.stepId).toBe("play-route"));
  expect(correct).toHaveBeenCalledTimes(1);
});

it("resolving a missing page highlights its Home control without opening it", () => {
  runtime.open("robot-settings");
  const click = vi.fn();
  render(<button data-nav="robot" onClick={click}>Robot Configuration</button>);
  const step = LESSONS.find((lesson) => lesson.id === "robot-settings")!.steps.find((step) => step.id === "length")!;
  const target = resolveControl(step);
  expect(target.recovery).toBe(true);
  expect(target.element).toBe(screen.getByRole("button"));
  expect(click).not.toHaveBeenCalled();
  expect(useEditorStore.getState().screen).toEqual({ view: "home" });
});

it("Show me highlights navigation before opening it without changing a field", async () => {
  runtime.open("robot-settings");
  const step = LESSONS.find((lesson) => lesson.id === "robot-settings")!.steps.find((step) => step.id === "length")!;
  runtime.state.setState((state) => ({ record: { ...state.record!, stepId: "length" } }));
  const events: string[] = [];
  render(<><button data-nav="robot" onClick={() => { events.push("click"); useEditorStore.getState().setScreen({ view: "robot" }); }}>Robot Configuration</button><input aria-label="Length" defaultValue="0.6" /></>);
  const controller = new AbortController();
  const pending = revealControl(step, (active) => events.push(active.recovery ? "highlight opener" : "highlight input"), controller.signal);
  expect(events).toEqual(["highlight opener"]);
  await act(async () => pending);
  expect(events).toEqual(["highlight opener", "click", "highlight input"]);
  expect(screen.getByLabelText("Length")).toHaveValue("0.6");
  expect(runtime.state.getState().passed).toBe(false);
});

it("cancels a pending Show me before its opening click", async () => {
  runtime.open("robot-settings");
  const step = LESSONS.find((lesson) => lesson.id === "robot-settings")!.steps.find((step) => step.id === "length")!;
  const click = vi.fn(); render(<button data-nav="robot" onClick={click}>Robot Configuration</button>);
  const controller = new AbortController();
  const pending = revealControl(step, () => {}, controller.signal); controller.abort(); await pending;
  expect(click).not.toHaveBeenCalled();
});

it.each([
  { left: 10, top: 945, width: 80, height: 34 },
  { left: 1260, top: 50, width: 140, height: 32 },
  { left: 900, top: 500, width: 200, height: 38 },
])("places the coach beside the control at $left,$top", (target) => {
  const card = coachPlacement(target, 288, 210, { width: 1440, height: 1000 });
  expect(card.left >= target.left + target.width || card.left + card.width <= target.left
    || card.top >= target.top + target.height || card.top + card.height <= target.top).toBe(true);
  expect(card.top + card.height).toBeLessThanOrEqual(1000);
});

it("coaches Settings after resume, where the workspace export is, without clicking it", () => {
  runtime.open("save-and-deploy");
  useEditorStore.getState().setScreen({ view: "robot" });
  const open = vi.fn();
  render(<button type="button" aria-label="Settings" data-nav="settings" onClick={open}>Settings</button>);
  const step = LESSONS.find((lesson) => lesson.id === "save-and-deploy")!.steps.find((step) => step.id === "workspace")!;
  expect(resolveControl(step)).toMatchObject({ element: screen.getByRole("button", { name: "Settings" }), goal: "Click Settings.", recovery: true });
  expect(open).not.toHaveBeenCalled();
});

it("coaches the way back to Waypoint 1's Commands after resume before showing the added command", () => {
  runtime.open("events-and-hooks");
  useEditorStore.getState().setScreen({ view: "path", id: "tutorial-route" });
  const open = vi.fn();
  // Collect is open: the added command's row is in Waypoint 1's panel.
  const view = render(<><div aria-label="Panel"><button role="tab" data-value="list" aria-selected="true">Properties</button></div>
    <div data-item-panel="cmd:practice-collect"><button aria-label="command name">Collect</button></div>
    <button data-testid="leg-bar-1">Waypoint 1</button></>);
  const step = LESSONS.find((lesson) => lesson.id === "events-and-hooks")!.steps.find((step) => step.id === "stow-menu")!;
  expect(resolveControl(step)).toMatchObject({ element: screen.getByRole("button", { name: "Waypoint 1" }), goal: "Click Waypoint 1.", recovery: true });
  // with Waypoint 1 selected and its Commands closed, the section's header.
  view.rerender(<><div aria-label="Panel"><button role="tab" data-value="list" aria-selected="true">Properties</button></div>
    <div data-waypoint-head="1" /><div data-section="commands"><button aria-expanded="false">Commands</button></div></>);
  expect(resolveControl(step)).toMatchObject({ element: screen.getByRole("button", { name: "Commands" }), goal: "Open Commands.", recovery: true });
  // with Commands open, the added command's own picker.
  view.rerender(<><div aria-label="Panel"><button role="tab" data-value="list" aria-selected="true">Properties</button></div>
    <div data-waypoint-head="1" /><div data-section="commands"><button aria-expanded="true">Commands</button>
      <button aria-label="command 1">Collect</button><button aria-label="command 2" onClick={open}>Pick a command</button></div></>);
  expect(resolveControl(step)).toMatchObject({ element: screen.getByRole("button", { name: "command 2" }), recovery: false });
  expect(open).not.toHaveBeenCalled();
});

it("points to the quick switch, then the practice pack in it, while another pack is open", () => {
  runtime.open("packs-and-zones");
  useEditorStore.getState().setScreen({ view: "packs", id: "other-pack" });
  const step = LESSONS.find((lesson) => lesson.id === "packs-and-zones")!.steps.find((step) => step.id === "toml-tab")!;
  const view = render(<button data-doc-switch aria-expanded="false">Other pack</button>);
  expect(resolveControl(step)).toMatchObject({ element: screen.getByRole("button"), recovery: true, goal: "Click the game pack name." });
  view.rerender(<><button data-doc-switch aria-expanded="true">Other pack</button>
    <button data-switch-item="practice-rebuilt-2026">REBUILT practice pack</button></>);
  expect(resolveControl(step)).toMatchObject({ element: screen.getByRole("button", { name: "REBUILT practice pack" }), recovery: true });
  const open = LESSONS.find((lesson) => lesson.id === "packs-and-zones")!.steps.find((step) => step.id === "open-pack")!;
  expect(resolveControl(open)).toMatchObject({ element: screen.getByRole("button", { name: "REBUILT practice pack" }), recovery: false });
});
