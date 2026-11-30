import { useRef } from "react";
import { act, cleanup, fireEvent, render, screen } from "@testing-library/react";
import { afterEach, beforeEach, expect, test, vi } from "vitest";
import { FieldCoordinates } from "./FieldCoordinates";
import { makeTransform, type FieldTransform } from "./transform";
import { cameraTransform, fitFieldCamera, panFieldCamera, zoomFieldCamera } from "./fieldCamera";
import { useSettingsStore } from "../../features/settings/settingsStore";

const bounds = new DOMRect(20, 40, 800, 600);
const frames = new Map<number, FrameRequestCallback>();
let frameId = 0;
let transform: FieldTransform | null;

function Harness({ documentKey = "route" }: { documentKey?: string }) {
  const canvasRef = useRef<HTMLCanvasElement>(null);
  return <><canvas ref={canvasRef} width={1600} height={1200} data-testid="canvas" />
    <button>Other control</button>
    <FieldCoordinates canvasRef={canvasRef} getTransform={() => transform} documentKey={documentKey} /></>;
}

function pointer(target: HTMLElement, type: string, x: number, y: number, ctrlKey = false, pointerType = "mouse") {
  const event = new MouseEvent(type, { bubbles: true, cancelable: true, clientX: x, clientY: y, ctrlKey });
  Object.defineProperties(event, { pointerId: { value: 1 }, pointerType: { value: pointerType }, isPrimary: { value: true } });
  fireEvent(target, event);
  return event;
}

function fieldPointer(x: number, y: number, ctrlKey = false) {
  const [px, py] = transform!.fieldToPx(x, y);
  return pointer(screen.getByTestId("canvas"), "pointermove", bounds.left + px / 2, bounds.top + py / 2, ctrlKey);
}

function drawFrame() {
  act(() => {
    const callbacks = [...frames.values()];
    frames.clear();
    callbacks.forEach((callback) => callback(16));
  });
}

beforeEach(() => {
  frames.clear(); frameId = 0;
  vi.stubGlobal("requestAnimationFrame", (callback: FrameRequestCallback) => {
    const id = ++frameId; frames.set(id, callback); return id;
  });
  vi.stubGlobal("cancelAnimationFrame", (id: number) => frames.delete(id));
  vi.spyOn(HTMLCanvasElement.prototype, "getBoundingClientRect").mockReturnValue(bounds);
  vi.spyOn(window, "devicePixelRatio", "get").mockReturnValue(3);
  useSettingsStore.setState({ ...useSettingsStore.getInitialState(), units: "m" }, true);
  transform = makeTransform(1600, 1200, 16, 8, 32);
});

afterEach(() => { cleanup(); vi.restoreAllMocks(); vi.unstubAllGlobals(); });

test("Ctrl pressed over a stationary pointer shows field coordinates in backing-store pixels", () => {
  render(<Harness />);
  fieldPointer(4, 6);
  expect(screen.queryByLabelText("Field coordinates")).toBeNull();
  expect(frames.size).toBe(0);
  fireEvent.keyDown(window, { key: "Control", ctrlKey: true });
  expect(screen.getByLabelText("Field coordinates")).toHaveTextContent("X: 4 m Y: 6 m");
  expect(frames.size).toBe(1);
  fireEvent.keyUp(window, { key: "Control", ctrlKey: false });
  expect(screen.queryByLabelText("Field coordinates")).toBeNull();
  expect(frames.size).toBe(0);
});

test("entering the canvas with Ctrl already held shows the coordinates", () => {
  render(<Harness />);
  const canvas = screen.getByTestId("canvas");
  pointer(canvas, "pointerenter", 420, 340, true);
  expect(screen.getByLabelText("Field coordinates")).toHaveTextContent("X: 8 m Y: 4 m");
  pointer(canvas, "pointermove", 228, 244, true);
  expect(screen.getByLabelText("Field coordinates")).toHaveTextContent("X: 4 m Y: 6 m");
});

test("live unit changes update a stationary readout", () => {
  render(<Harness />);
  fieldPointer(2.54, 1.27, true);
  act(() => useSettingsStore.getState().update({ units: "in" }));
  drawFrame();
  expect(screen.getByLabelText("Field coordinates")).toHaveTextContent("X: 100 in Y: 50 in");
  act(() => useSettingsStore.getState().update({ units: "m" }));
  drawFrame();
  expect(screen.getByLabelText("Field coordinates")).toHaveTextContent("X: 2.54 m Y: 1.27 m");
});

test("center-origin fields retain negative coordinates", () => {
  transform = makeTransform(1600, 1200, 16, 8, 32, "fieldCenter");
  render(<Harness />);
  fieldPointer(-3, -1.25, true);
  expect(screen.getByLabelText("Field coordinates")).toHaveTextContent("X: -3 m Y: -1.25 m");
});

test("rounding to zero does not display a negative sign", () => {
  render(<Harness />);
  fieldPointer(-0.00001, -0.00001, true);
  expect(screen.getByLabelText("Field coordinates")).toHaveTextContent("X: 0 m Y: 0 m");
});

test("focus, zoom and pan update the live inverse transform without moving the pointer", () => {
  const frame = { width: 1600, height: 1200, fieldLen: 16, fieldWid: 8, margin: 32 };
  let camera = fitFieldCamera(frame);
  transform = cameraTransform(frame, camera);
  render(<Harness />);
  fieldPointer(8, 4, true);
  camera = fitFieldCamera(frame, "alliance", "red");
  transform = cameraTransform(frame, camera);
  drawFrame();
  expect(screen.getByLabelText("Field coordinates")).toHaveTextContent("X: 12 m Y: 4 m");
  camera = zoomFieldCamera(frame, camera, 1.25, [800, 600]);
  transform = cameraTransform(frame, camera);
  const scale = transform.scale;
  camera = panFieldCamera(frame, camera, scale, -scale / 2);
  transform = cameraTransform(frame, camera);
  drawFrame();
  expect(screen.getByLabelText("Field coordinates")).toHaveTextContent("X: 11 m Y: 3.5 m");
});

test.each(["pointerleave", "pointercancel"])("%s hides the readout and forgets the pointer", (event) => {
  render(<Harness />);
  fieldPointer(4, 6, true);
  pointer(screen.getByTestId("canvas"), event, 228, 244, true);
  expect(screen.queryByLabelText("Field coordinates")).toBeNull();
  fireEvent.keyDown(window, { key: "Control", ctrlKey: true });
  expect(screen.queryByLabelText("Field coordinates")).toBeNull();
  expect(frames.size).toBe(0);
});

test("window blur hides the readout until a new pointer arrives", () => {
  render(<Harness />);
  fieldPointer(4, 6, true);
  fireEvent.blur(window);
  fireEvent.focus(window);
  fireEvent.keyDown(window, { key: "Control", ctrlKey: true });
  expect(screen.queryByLabelText("Field coordinates")).toBeNull();
  expect(frames.size).toBe(0);
});

test.each(["pointerdown", "pointermove"])("touch %s clears a previous mouse position", (event) => {
  render(<Harness />);
  fieldPointer(4, 6, true);
  pointer(screen.getByTestId("canvas"), event, 228, 244, true, "touch");
  fireEvent.keyDown(window, { key: "Control", ctrlKey: true });
  expect(screen.queryByLabelText("Field coordinates")).toBeNull();
  expect(frames.size).toBe(0);
});

test("other modifier keys do not enable the readout", () => {
  render(<Harness />);
  fieldPointer(4, 6);
  fireEvent.keyDown(window, { key: "Shift", shiftKey: true });
  fireEvent.keyDown(window, { key: "Meta", metaKey: true });
  expect(screen.queryByLabelText("Field coordinates")).toBeNull();
});

test("releasing another key while Ctrl is held keeps the readout visible", () => {
  render(<Harness />);
  fieldPointer(4, 6, true);
  fireEvent.keyUp(window, { key: "Shift", ctrlKey: true });
  expect(screen.getByLabelText("Field coordinates")).toHaveTextContent("X: 4 m Y: 6 m");
});

test("a canvas pan handler consuming pointermove cannot block the readout", () => {
  render(<Harness />);
  const canvas = screen.getByTestId("canvas");
  const consume = (event: Event) => event.stopImmediatePropagation();
  canvas.addEventListener("pointermove", consume, true);
  fieldPointer(4, 6, true);
  expect(screen.getByLabelText("Field coordinates")).toHaveTextContent("X: 4 m Y: 6 m");
  canvas.removeEventListener("pointermove", consume, true);
});

test("a pan handler consuming pointercancel cannot leave coordinates visible", () => {
  render(<Harness />);
  const canvas = screen.getByTestId("canvas");
  const consume = (event: Event) => event.stopImmediatePropagation();
  canvas.addEventListener("pointercancel", consume, true);
  fieldPointer(4, 6, true);
  pointer(canvas, "pointercancel", 228, 244, true);
  expect(screen.queryByLabelText("Field coordinates")).toBeNull();
  canvas.removeEventListener("pointercancel", consume, true);
});

test("switching documents clears the previous pointer and pending animation frame", () => {
  const { rerender } = render(<Harness />);
  fieldPointer(4, 6, true);
  rerender(<Harness documentKey="another-route" />);
  expect(screen.queryByLabelText("Field coordinates")).toBeNull();
  expect(frames.size).toBe(0);
  fireEvent.keyDown(window, { key: "Control", ctrlKey: true });
  expect(screen.queryByLabelText("Field coordinates")).toBeNull();
  fieldPointer(2, 3, true);
  expect(screen.getByLabelText("Field coordinates")).toHaveTextContent("X: 2 m Y: 3 m");
});

test("unmounting removes the readout, scheduled frame and listeners", () => {
  const { unmount } = render(<Harness />);
  const canvas = screen.getByTestId("canvas");
  fieldPointer(4, 6, true);
  unmount();
  expect(screen.queryByLabelText("Field coordinates")).toBeNull();
  expect(frames.size).toBe(0);
  pointer(canvas, "pointerenter", 228, 244, true);
  fireEvent.keyDown(window, { key: "Control", ctrlKey: true });
  expect(frames.size).toBe(0);
});

test("moving over another control hides the readout even without pointerleave", () => {
  render(<Harness />);
  fieldPointer(4, 6, true);
  pointer(screen.getByRole("button"), "pointermove", 228, 244, true);
  expect(screen.queryByLabelText("Field coordinates")).toBeNull();
  expect(frames.size).toBe(0);
});

test("a control covering the stationary pointer hides the readout", () => {
  render(<Harness />);
  fieldPointer(4, 6, true);
  const original = Object.getOwnPropertyDescriptor(document, "elementFromPoint");
  Object.defineProperty(document, "elementFromPoint", { configurable: true, value: () => screen.getByRole("button") });
  try {
    drawFrame();
    expect(screen.queryByLabelText("Field coordinates")).toBeNull();
    expect(frames.size).toBe(0);
  } finally {
    if (original) Object.defineProperty(document, "elementFromPoint", original);
    else Reflect.deleteProperty(document, "elementFromPoint");
  }
});

test("dragging outside the canvas hides the readout", () => {
  render(<Harness />);
  fieldPointer(4, 6, true);
  pointer(screen.getByTestId("canvas"), "pointermove", 900, 700, true);
  expect(screen.queryByLabelText("Field coordinates")).toBeNull();
  expect(frames.size).toBe(0);
});

test("readout placement stays inside the visible canvas near its bottom-right corner", () => {
  render(<Harness />);
  pointer(screen.getByTestId("canvas"), "pointermove", 818, 638, true);
  const readout = screen.getByLabelText("Field coordinates");
  expect(Number.parseFloat(readout.style.left)).toBeGreaterThanOrEqual(bounds.left + 4);
  expect(Number.parseFloat(readout.style.left) + readout.textContent!.length * 7).toBeLessThan(818);
  expect(Number.parseFloat(readout.style.top)).toBeGreaterThanOrEqual(bounds.top + 4);
  expect(Number.parseFloat(readout.style.top) + 24).toBeLessThan(638);
  expect(readout).toHaveAttribute("aria-live", "off");
  expect(readout).toHaveClass("field-coordinates");
});

test("unavailable or non-finite transforms do not display invalid numbers", () => {
  render(<Harness />);
  fieldPointer(4, 6, true);
  const valid = transform;
  transform = null;
  drawFrame();
  expect(screen.queryByLabelText("Field coordinates")).toBeNull();
  transform = { ...valid!, pxToField: () => [NaN, Infinity] };
  drawFrame();
  expect(screen.queryByLabelText("Field coordinates")).toBeNull();
  transform = valid;
  drawFrame();
  expect(screen.getByLabelText("Field coordinates")).toHaveTextContent("X: 4 m Y: 6 m");
});
