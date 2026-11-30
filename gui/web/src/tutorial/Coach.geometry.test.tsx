import { act, cleanup, fireEvent, render } from "@testing-library/react";
import { EditorShell } from "../app/EditorShell";
import { WaypointInspector } from "../features/paths/WaypointInspector";
import { afterEach, beforeEach, expect, it, vi } from "vitest";
import { useEditorStore } from "../features/paths/pathEditorStore";
import { setWorkspaceActivity } from "../workspace/activity";
import { Coach } from "./Coach";
import { TutorialRuntime } from "./runtime";

let runtime: TutorialRuntime;
let rect: DOMRect;
let resize: () => void, intersect: () => void;
const disconnected = vi.fn();
beforeEach(() => {
  vi.useFakeTimers(); localStorage.clear(); setWorkspaceActivity("practice");
  rect = new DOMRect(300, 300, 100, 30);
  vi.stubGlobal("ResizeObserver", class { constructor(callback: () => void) { resize = callback; } observe() {} disconnect = disconnected; });
  vi.stubGlobal("IntersectionObserver", class { constructor(callback: () => void) { intersect = callback; } observe() {} disconnect = disconnected; });
  vi.spyOn(Element.prototype, "getBoundingClientRect").mockImplementation(() => rect);
  Element.prototype.scrollIntoView = vi.fn();
  runtime = new TutorialRuntime({ init: vi.fn(), parsePack: vi.fn(), loadPack: vi.fn(), planPreview: vi.fn(), planRouted: vi.fn() });
  runtime.open("first-motion");
  runtime.state.setState((state) => ({ record: { ...state.record!, stepId: "select-leg" } }));
  useEditorStore.setState({ screen: { view: "path", id: "tutorial-route" }, selected: null });
});
afterEach(() => { cleanup(); runtime.dispose(); setWorkspaceActivity("workspace"); vi.restoreAllMocks(); vi.unstubAllGlobals(); vi.useRealTimers(); });

const scene = (key: string) => <><div><button key={key} data-testid="leg-bar-1">Leg 1</button></div><Coach runtime={runtime} /></>;
const outline = () => document.querySelector(".tutorial-spotlight")!;

it.each(["resize", "intersection", "scroll"])("updates the spotlight on %s and releases its observers", async (event) => {
  const view = render(scene("first"));
  expect(outline()).toHaveStyle({ left: "297px" });
  rect = new DOMRect(400, 450, 120, 30);
  await act(async () => {
    if (event === "resize") resize();
    else if (event === "intersection") intersect();
    else fireEvent.scroll(window);
    await vi.advanceTimersByTimeAsync(20);
  });
  expect(outline()).toHaveStyle({ left: "397px" });
  expect(outline()).toHaveStyle({ top: "447px" });
  disconnected.mockClear(); view.unmount();
  expect(disconnected).toHaveBeenCalledTimes(2);
  expect(vi.getTimerCount()).toBe(0);
});

it("finds a replacement target without polling", async () => {
  const view = render(scene("first"));
  const first = document.querySelector('[data-tutorial-target="true"]');
  view.rerender(scene("replacement"));
  await act(async () => {
    await vi.advanceTimersByTimeAsync(20);
  });
  const replacement = document.querySelector('[data-tutorial-target="true"]');
  expect(replacement).not.toBe(first);
  expect(replacement).toBe(document.querySelector('[data-testid="leg-bar-1"]'));
  expect(first).not.toHaveAttribute("data-tutorial-target");
});

it.each(["transitionend", "animationend"])("measures an ancestor's final position on %s after the settling window", async (event) => {
  render(scene("first"));
  await act(async () => { await vi.advanceTimersByTimeAsync(500); });
  rect = new DOMRect(410, 350, 100, 30);
  await act(async () => {
    document.querySelector('[data-testid="leg-bar-1"]')!.parentElement!.dispatchEvent(new Event(event, { bubbles: true }));
    await vi.advanceTimersByTimeAsync(20);
  });
  expect(outline()).toHaveStyle({ left: "407px" });
  expect(outline()).toHaveStyle({ top: "347px" });
});

it("follows a target the panel moves below 900px and stops measuring after it settles", async () => {
  vi.stubGlobal("innerWidth", 800);
  vi.stubGlobal("matchMedia", () => ({ matches: false, addEventListener() {}, removeEventListener() {} }));
  runtime.open("draw-route");
  useEditorStore.getState().addWaypoint(8, 4);
  useEditorStore.setState({ screen: { view: "path", id: "tutorial-route" }, selected: 2 });
  runtime.state.setState((state) => ({ record: { ...state.record!, stepId: "place-x" } }));
  const view = render(<><EditorShell header={null} listLabel="Waypoints" mode="list" onModeChange={vi.fn()}
    properties={<><div data-waypoint-head="2" /><div data-section="position"><button aria-expanded="true" /></div><div data-section="leg"><button aria-expanded="true" /></div><WaypointInspector index={2} /></>} code={null} canvas={null} /><Coach runtime={runtime} /></>);
  const panel = document.querySelector('[aria-label="Selection"]')!;
  await act(async () => { await vi.advanceTimersByTimeAsync(500); });
  expect(document.querySelector('[data-tutorial-target="true"]')).toBe(document.querySelector('input[aria-label="waypoint x"]'));
  // the panel moves the input while it animates: the spotlight follows it, then settles.
  act(() => { panel.dispatchEvent(new Event("transitionrun", { bubbles: true })); });
  for (const left of [750, 650, 550]) {
    rect = new DOMRect(left, 250, 100, 30);
    await act(async () => { await vi.advanceTimersByTimeAsync(32); });
    expect(outline()).toHaveStyle({ left: `${left - 3}px` });
  }
  await act(async () => { await vi.advanceTimersByTimeAsync(500); });
  rect = new DOMRect(450, 250, 100, 30);
  await act(async () => {
    panel.dispatchEvent(new Event("transitionend", { bubbles: true }));
    await vi.advanceTimersByTimeAsync(20);
  });
  expect(outline()).toHaveStyle({ left: `${rect.left - 3}px` });
  const reads = vi.mocked(Element.prototype.getBoundingClientRect); reads.mockClear();
  await act(async () => { await vi.advanceTimersByTimeAsync(1000); });
  expect(reads).not.toHaveBeenCalled();
  view.unmount();
  expect(vi.getTimerCount()).toBe(0);
});
