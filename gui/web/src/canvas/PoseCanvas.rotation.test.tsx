import { UNIT_CHOICES } from "../test/quantityDrafts";
import { useSettingsStore } from "../features/settings/settingsStore";
import { act, cleanup, fireEvent, render, screen } from "@testing-library/react";
import { afterEach, beforeEach, expect, it, vi } from "vitest";
import { PoseCanvas } from "./PoseCanvas";
import { usePoseStore } from "../features/poses/poseStore";
import { usePoseEditorStore } from "../features/poses/poseEditorStore";
import { useEditorStore } from "../features/paths/pathEditorStore";
import { useProjectStore } from "../workspace/projectStore";
import { trackPoseHistory, undoPose, usePoseHistoryStore } from "../features/poses/poseHistory";

/** the turn ring as the field last drew it: its center and radius, and the angle its handle sits at. */
interface Ring { x: number; y: number; radius: number; angle: number }
let arcs: number[][] = [];
const ring = (): Ring => {
  const circle = [...arcs].reverse().find((call) => call[2] === 38)!;
  const handle = [...arcs].reverse().find((call) => call[2] === 7 || call[2] === 8.5)!;
  return { x: circle[0], y: circle[1], radius: 38, angle: Math.atan2(handle[1] - circle[1], handle[0] - circle[0]) };
};

const frames = new Map<number, FrameRequestCallback>();
let nextFrame = 0;
const frame = () => act(() => { const pending = [...frames.values()]; frames.clear(); pending.forEach(f => f(16)); });
const state = () => usePoseStore.getState();
const pose = () => state().poses.saved;
const pointer = (canvas: HTMLElement, type: string, arc: Ring, angle: number, pointerId = 1) => {
  const event = new MouseEvent(type, { bubbles: true, clientX: arc.x + arc.radius * Math.cos(angle), clientY: arc.y + arc.radius * Math.sin(angle) });
  Object.defineProperty(event, "pointerId", { value: pointerId });
  fireEvent(canvas, event);
};
let stopHistory = () => {};
const setup = () => {
  stopHistory = trackPoseHistory();
  const view = render(<PoseCanvas />); frame();
  return { ...view, canvas: screen.getByTestId("pose-canvas"), arc: ring() };
};

beforeEach(() => {
  frames.clear(); nextFrame = 0;
  vi.stubGlobal("requestAnimationFrame", (callback: FrameRequestCallback) => { frames.set(++nextFrame, callback); return nextFrame; });
  vi.stubGlobal("cancelAnimationFrame", (id: number) => frames.delete(id));
  vi.spyOn(HTMLCanvasElement.prototype, "getBoundingClientRect").mockReturnValue(new DOMRect(0, 0, 800, 600));
  const context = document.createElement("canvas").getContext("2d")!;
  context.roundRect = vi.fn();
  arcs = [];
  vi.spyOn(context, "arc").mockImplementation((x: number, y: number, radius: number) => { arcs.push([x, y, radius]); });
  vi.spyOn(HTMLCanvasElement.prototype, "getContext").mockReturnValue(context);
  vi.spyOn(window, "devicePixelRatio", "get").mockReturnValue(1);
  usePoseStore.setState(usePoseStore.getInitialState(), true);
  usePoseEditorStore.setState({ selectedId: "saved", hoverId: null });
  useEditorStore.setState(useEditorStore.getInitialState(), true);
  useProjectStore.setState(useProjectStore.getInitialState(), true);
  usePoseStore.setState({ poses: { saved: { id: "saved", name: "Scoring", kind: "waypoint", x: 4, y: 4, headingRad: 0, createdAt: 0, updatedAt: 0 } } });
  useEditorStore.setState({ waypoints: [{ id: "wp", x: 4, y: 4, heading: { fixedRad: 0 }, poseId: "saved" }] });
});
afterEach(() => { cleanup(); stopHistory(); vi.restoreAllMocks(); vi.unstubAllGlobals(); });

it("turns the pose and its linked paths live, as one undo step", () => {
  const { canvas, arc } = setup();
  const apply = vi.spyOn(useEditorStore.getState(), "applyPose");
  pointer(canvas, "pointerdown", arc, arc.angle);
  pointer(canvas, "pointermove", arc, arc.angle - 0.5); frame();
  expect(pose().headingRad).toBeCloseTo(0.5);
  expect((useEditorStore.getState().waypoints[0].heading as { fixedRad: number }).fixedRad).toBeCloseTo(0.5);
  pointer(canvas, "pointermove", arc, arc.angle - 1); frame();
  // the handle follows the heading: a turn by 1 rad counterclockwise on the field is -1 rad on screen.
  expect(ring().angle).toBeCloseTo(arc.angle - 1);
  expect(pose().headingRad).toBeCloseTo(1);
  expect(apply).toHaveBeenCalledTimes(2);
  pointer(canvas, "pointerup", arc, arc.angle - 1);
  expect(pose()).toMatchObject({ x: 4, y: 4, name: "Scoring" });
  expect(usePoseHistoryStore.getState().past).toHaveLength(1);
  act(() => undoPose());
  expect(pose().headingRad).toBe(0);
  expect((useEditorStore.getState().waypoints[0].heading as { fixedRad: number }).fixedRad).toBe(0);
});

it.each(["pointercancel", "lostpointercapture", "blur", "Escape", "Ctrl+z", "unmount"])("puts the saved pose back on %s", reason => {
  const { canvas, arc, unmount } = setup();
  const original = pose();
  pointer(canvas, "pointerdown", arc, arc.angle);
  pointer(canvas, "pointermove", arc, arc.angle - 1);
  expect(pose().headingRad).toBeCloseTo(1);
  if (reason === "Escape") fireEvent.keyDown(window, { key: "Escape" });
  else if (reason === "Ctrl+z") fireEvent.keyDown(window, { key: "z", code: "KeyZ", ctrlKey: true });
  else if (reason === "unmount") unmount();
  else if (reason === "blur") fireEvent(window, new Event("blur"));
  else pointer(canvas, reason, arc, arc.angle - 1);
  pointer(canvas, "pointerup", arc, arc.angle - 1);
  expect(pose()).toEqual(original);
  expect(usePoseHistoryStore.getState().past).toHaveLength(0);
  expect((useEditorStore.getState().waypoints[0].heading as { fixedRad: number }).fixedRad).toBe(0);
});

it("does not save a click or accept moves and releases from a second pointer", () => {
  const { canvas, arc } = setup();
  const original = pose();
  pointer(canvas, "pointerdown", arc, arc.angle);
  pointer(canvas, "pointermove", arc, arc.angle - 1, 2);
  pointer(canvas, "pointerup", arc, arc.angle - 1, 2);
  pointer(canvas, "pointercancel", arc, arc.angle - 1, 2);
  pointer(canvas, "pointerup", arc, arc.angle);
  expect(pose()).toBe(original);
  expect(usePoseHistoryStore.getState().past).toHaveLength(0);
});

it("retains the active rotation when a different pointer is cancelled", () => {
  const { canvas, arc } = setup();
  pointer(canvas, "pointerdown", arc, arc.angle);
  pointer(canvas, "pointermove", arc, arc.angle - 1);
  pointer(canvas, "pointercancel", arc, arc.angle - 1, 2);
  pointer(canvas, "pointerup", arc, arc.angle - 1);
  expect(pose().headingRad).toBeCloseTo(1);
});

it("ends the turn when the pose is deleted during it", () => {
  const { canvas, arc } = setup();
  pointer(canvas, "pointerdown", arc, arc.angle);
  pointer(canvas, "pointermove", arc, arc.angle - 1);
  act(() => state().deletePose("saved"));
  pointer(canvas, "pointermove", arc, arc.angle - 2);
  pointer(canvas, "pointerup", arc, arc.angle - 2);
  expect(state().poses.saved).toBeUndefined();
});

it("keeps center dragging as a position edit", () => {
  const { canvas, arc } = setup();
  fireEvent(canvas, new MouseEvent("pointerdown", { bubbles: true, clientX: arc.x, clientY: arc.y }));
  fireEvent(canvas, new MouseEvent("pointermove", { bubbles: true, clientX: arc.x + 60, clientY: arc.y + 20 }));
  fireEvent(canvas, new MouseEvent("pointerup", { bubbles: true, clientX: arc.x + 60, clientY: arc.y }));
  expect(pose().x).toBeGreaterThan(4);
  expect(pose().y).toBeLessThan(4);
  expect(pose().headingRad).toBe(0);
});

it("refreshes the rotation tooltip when units change without pointer movement", () => {
  useSettingsStore.setState({ units: "m", angularUnit: "deg", massUnit: "kg" });
  const { canvas, arc } = setup();
  pointer(canvas, "pointermove", arc, arc.angle);
  expect(canvas).toHaveAttribute("title", "Drag to turn (Shift snaps to 15°)");
  for (const preferences of [...UNIT_CHOICES, ...[...UNIT_CHOICES].reverse()]) {
    act(() => useSettingsStore.setState(preferences));
    frame();
    expect(canvas).toHaveAttribute("title", `Drag to turn (Shift snaps to ${preferences.angularUnit === "deg" ? "15°" : "0.262 rad"})`);
  }
});
