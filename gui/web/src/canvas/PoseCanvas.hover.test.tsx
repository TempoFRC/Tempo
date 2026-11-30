import { act, cleanup, fireEvent, render, screen } from "@testing-library/react";
import { afterEach, beforeEach, expect, it, vi } from "vitest";
import { PoseCanvas } from "./PoseCanvas";
import { makeTransform } from "./view/transform";
import { usePoseStore } from "../features/poses/poseStore";
import { usePoseEditorStore } from "../features/poses/poseEditorStore";


const frames = new Map<number, FrameRequestCallback>();
let nextFrame = 0;
const frame = () => act(() => { const pending = [...frames.values()]; frames.clear(); pending.forEach(f => f(16)); });
const move = (canvas: HTMLElement, clientX: number, clientY: number) => {
  const event = new MouseEvent("pointermove", { bubbles: true, clientX, clientY });
  Object.defineProperty(event, "pointerId", { value: 1 });
  fireEvent(canvas, event);
};
let clears = 0;
const painted = () => clears;

beforeEach(() => {
  frames.clear(); nextFrame = 0;
  vi.stubGlobal("requestAnimationFrame", (callback: FrameRequestCallback) => { frames.set(++nextFrame, callback); return nextFrame; });
  vi.stubGlobal("cancelAnimationFrame", (id: number) => frames.delete(id));
  vi.spyOn(HTMLCanvasElement.prototype, "getBoundingClientRect").mockReturnValue(new DOMRect(0, 0, 800, 600));
  const context = document.createElement("canvas").getContext("2d")!;
  context.roundRect = vi.fn();
  vi.spyOn(context, "clearRect").mockImplementation(() => { clears++; });
  vi.spyOn(HTMLCanvasElement.prototype, "getContext").mockReturnValue(context);
  vi.spyOn(window, "devicePixelRatio", "get").mockReturnValue(1);
  usePoseStore.setState(usePoseStore.getInitialState(), true);
  usePoseEditorStore.setState({ selectedId: "saved", hoverId: null });
  usePoseStore.setState({ poses: { saved: { id: "saved", name: "Scoring", kind: "waypoint", x: 4, y: 4, headingRad: 0, createdAt: 0, updatedAt: 0 } } });
});
afterEach(() => { cleanup(); vi.restoreAllMocks(); vi.unstubAllGlobals(); });

it("repaints on a hover change and on nothing else the pointer does", () => {
  render(<PoseCanvas />); frame();
  const canvas = screen.getByTestId("pose-canvas");
  const [x, y] = makeTransform(800, 600, 16.541, 8.069, 16).fieldToPx(4, 4);
  const center = { x, y };
  clears = 0;

  frame();
  expect(painted()).toBe(0);

  move(canvas, 10, 10); frame();
  move(canvas, 12, 14); frame();
  expect(usePoseEditorStore.getState().hoverId).toBeNull();
  expect(painted()).toBe(0);

  move(canvas, center.x, center.y); frame();
  expect(usePoseEditorStore.getState().hoverId).toBe("saved");
  expect(painted()).toBe(1);

  move(canvas, center.x + 2, center.y + 2); frame();
  expect(painted()).toBe(1);

  fireEvent.pointerLeave(canvas); frame();
  expect(usePoseEditorStore.getState().hoverId).toBeNull();
  expect(painted()).toBe(2);

  fireEvent.pointerLeave(canvas); frame();
  expect(painted()).toBe(2);
});
