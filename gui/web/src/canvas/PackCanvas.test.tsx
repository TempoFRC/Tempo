import { act, cleanup, fireEvent, render, screen } from "@testing-library/react";
import { afterEach, beforeEach, expect, test, vi } from "vitest";
import { PackCanvas, derivedShapes } from "./PackCanvas";
import { drawShape } from "./field/drawShape";
import { usePackEditorStore } from "../features/packs/packEditorStore";
import { useSettingsStore } from "../features/settings/settingsStore";
import type { FieldImage, PackDoc } from "../features/packs/packStore";

const image: FieldImage = { dataUrl: "/field.png", align: { p0: [0, 0], p1: [16, 8] }, opacity: 0.6, locked: false };
const doc: PackDoc = { id: "pack", toml: "[field]\nlengthM = 16\nwidthM = 8\n", fieldImage: image, createdAt: 0, updatedAt: 0 };
const state = () => usePackEditorStore.getState();
const frames = new Map<number, FrameRequestCallback>();
let frameId = 0;

vi.mock("./field/drawShape", async original => ({ ...await original<typeof import("./field/drawShape")>(), drawShape: vi.fn() }));
const drawFrame = () => act(() => {
  const callbacks = [...frames.values()];
  frames.clear();
  callbacks.forEach(callback => callback(16));
});
const transform = () => vi.mocked(drawShape).mock.lastCall![1];
const withShape = () => state().setDerived({ length: 16, width: 8,
  shapes: [{ id: "block", cat: "obstacle", alliance: null, shape: { kind: "rect", min: [6, 2], max: [8, 4] } }] }, doc.toml);

const pointer = (canvas: HTMLElement, type: string, x: number, y: number, options: MouseEventInit & { pointerId?: number } = {}) => {
  const event = new MouseEvent(type, { bubbles: true, cancelable: true, clientX: x, clientY: y, button: 0, buttons: 1, ...options });
  Object.defineProperties(event, { pointerId: { value: options.pointerId ?? 1 }, isPrimary: { value: true } });
  fireEvent(canvas, event);
};

function mountCanvas() {
  const rendered = render(<PackCanvas />);
  const wrap = screen.getByTestId("pack-canvas-wrap");
  Object.defineProperties(wrap, { clientWidth: { value: 800, configurable: true }, clientHeight: { value: 600, configurable: true } });
  const canvas = screen.getByTestId("pack-canvas");
  let captured: number | null = null;
  Object.assign(canvas, {
    setPointerCapture: vi.fn((id: number) => { captured = id; }),
    hasPointerCapture: vi.fn((id: number) => captured === id),
    releasePointerCapture: vi.fn(() => { captured = null; }),
  });
  drawFrame();
  return { ...rendered, canvas };
}

beforeEach(() => {
  frames.clear(); frameId = 0;
  vi.stubGlobal("requestAnimationFrame", (callback: FrameRequestCallback) => { const id = ++frameId; frames.set(id, callback); return id; });
  vi.stubGlobal("cancelAnimationFrame", (id: number) => frames.delete(id));
  vi.spyOn(window, "devicePixelRatio", "get").mockReturnValue(1);
  vi.spyOn(HTMLCanvasElement.prototype, "getBoundingClientRect").mockReturnValue(new DOMRect(0, 0, 800, 600));
  usePackEditorStore.setState(usePackEditorStore.getInitialState(), true);
  useSettingsStore.setState(useSettingsStore.getInitialState(), true);
  vi.mocked(drawShape).mockClear();
  state().load(doc);
  state().setDerived({ length: 16, width: 8, shapes: [] }, doc.toml);
  state().setAlignBackdrop(true);
});
afterEach(() => { cleanup(); vi.restoreAllMocks(); vi.unstubAllGlobals(); });

test("an idle pack field retains its pixels; edits and zoom each repaint once, and Overlays leaves it drawn", () => {
  withShape(); const { canvas } = mountCanvas();
  const painted = () => vi.mocked(drawShape).mock.calls.length;
  const settled = painted();
  drawFrame(); drawFrame(); drawFrame();
  expect(painted()).toBe(settled);
  pointer(canvas, "pointermove", 20, 20); drawFrame();
  expect(painted()).toBe(settled);
  act(() => state().hoverShape("block")); drawFrame(); drawFrame();
  expect(painted()).toBe(settled + 1);
  expect(vi.mocked(drawShape).mock.lastCall![3].stroke).toBe("#ffffff");
  // the pack is the Field screen's subject: the paths' Overlays setting neither hides nor repaints it.
  act(() => useSettingsStore.setState({ showFieldOverlays: false })); drawFrame(); drawFrame();
  expect(painted()).toBe(settled + 1);
  act(() => state().hoverShape(null)); drawFrame(); drawFrame();
  expect(painted()).toBe(settled + 2);
  act(() => useSettingsStore.setState({ showFieldOverlays: true }));
  fireEvent.click(screen.getByRole("button", { name: "Zoom in" })); drawFrame(); drawFrame();
  expect(painted()).toBe(settled + 3);
  Object.defineProperties(screen.getByTestId("pack-canvas-wrap"), { clientWidth: { value: 1000 }, clientHeight: { value: 700 } });
  drawFrame(); drawFrame();
  expect(painted()).toBe(settled + 4);
});

test("derivedShapes returns one list per parse result", () => {
  const derived = { length: 16, width: 8, shapes: [{ id: "a", cat: "obstacle", alliance: null, shape: { kind: "circle", c: [1, 1], r: 0.5 } }] };
  expect(derivedShapes(derived)).toBe(derivedShapes(derived));
  expect(derivedShapes(derived)).toEqual([{ id: "a", cat: "obstacle", alliance: null, geom: { kind: "circle", centerM: [1, 1], radiusM: 0.5 } }]);
  expect(derivedShapes({ ...derived })).not.toBe(derivedShapes(derived));
  expect(derivedShapes(null)).toEqual([]);
});

test("selecting a shape highlights only its category and alliance copy", () => {
  const blue = { id: "bump", cat: "terrain", alliance: "Blue", shape: { kind: "rect", min: [4, 1], max: [5, 3] } };
  state().setDerived({ length: 16, width: 8, shapes: [blue,
    { ...blue, alliance: "Red", shape: { kind: "rect", min: [11, 5], max: [12, 7] } },
    { ...blue, cat: "obstacle" },
  ] }, doc.toml);
  state().setAlignBackdrop(false);
  const { canvas } = mountCanvas();
  const [x, y] = transform().fieldToPx(11.5, 6);
  pointer(canvas, "pointerdown", x, y);
  expect(state().selectedShape).toEqual({ id: "bump", cat: "terrain", alliance: "Red" });
  vi.mocked(drawShape).mockClear();
  drawFrame();
  const selected = vi.mocked(drawShape).mock.calls.filter(call => call[3].stroke === "#ffc544");
  expect(selected).toHaveLength(1);
  expect(selected[0][2]).toEqual({ kind: "rect", minM: [11, 5], maxM: [12, 7] });
});

test("all pointer moves in one backdrop drag are one undo step", () => {
  const { canvas } = mountCanvas();
  pointer(canvas, "pointerdown", 200, 200);
  pointer(canvas, "pointermove", 240, 210);
  pointer(canvas, "pointermove", 280, 220);
  pointer(canvas, "pointermove", 320, 230);
  pointer(canvas, "pointerup", 320, 230);
  const moved = state().fieldImage;
  expect(moved?.align.p0[0]).toBeGreaterThan(0);
  expect(state().past).toHaveLength(1);
  act(() => state().undo());
  expect(state().fieldImage).toBe(image);
  act(() => state().redo());
  expect(state().fieldImage).toBe(moved);
});

test("shift-drag resizing is one undoable calibration", () => {
  const { canvas } = mountCanvas();
  pointer(canvas, "pointerdown", 600, 300, { shiftKey: true });
  pointer(canvas, "pointermove", 650, 300);
  pointer(canvas, "pointermove", 700, 300);
  pointer(canvas, "pointerup", 700, 300);
  expect(state().fieldImage?.align.p0[0]).toBeCloseTo(-4);
  expect(state().fieldImage?.align.p1[0]).toBeCloseTo(20);
  expect(state().past).toHaveLength(1);
  act(() => state().undo());
  expect(state().fieldImage).toBe(image);
});

test.each(["pointercancel", "lostpointercapture"])("%s ends the current gesture", (event) => {
  const { canvas } = mountCanvas();
  pointer(canvas, "pointerdown", 200, 200);
  pointer(canvas, "pointermove", 240, 210);
  pointer(canvas, event, 240, 210);
  expect(state().gestureId).toBeNull();
  expect(state().past).toHaveLength(1);
  const ended = state().fieldImage;
  pointer(canvas, "pointermove", 320, 230);
  expect(state().fieldImage).toBe(ended);
});

test("undo during a drag prevents late pointer events from moving the restored image", () => {
  const { canvas } = mountCanvas();
  pointer(canvas, "pointerdown", 200, 200);
  pointer(canvas, "pointermove", 240, 210);
  act(() => state().undo());
  pointer(canvas, "pointermove", 320, 230);
  pointer(canvas, "pointerup", 320, 230);
  expect(state().fieldImage).toBe(image);
  expect(state().past).toHaveLength(0);
  expect(state().future).toHaveLength(1);
});

test("switching packs terminates a drag without moving the next pack's image", () => {
  const { canvas } = mountCanvas();
  pointer(canvas, "pointerdown", 200, 200);
  pointer(canvas, "pointermove", 240, 210);
  const nextImage = { ...image, dataUrl: "/next-field.png" };
  act(() => state().load({ ...doc, id: "next", fieldImage: nextImage }));
  pointer(canvas, "pointermove", 320, 230);
  pointer(canvas, "pointerup", 320, 230);
  expect(state().fieldImage).toBe(nextImage);
  expect(state().past).toHaveLength(0);
});

test("another pointer and the right mouse button cannot edit a backdrop gesture", () => {
  const { canvas } = mountCanvas();
  pointer(canvas, "pointerdown", 200, 200, { button: 2 });
  pointer(canvas, "pointermove", 240, 210, { button: 2 });
  pointer(canvas, "pointerup", 240, 210, { button: 2 });
  expect(state().fieldImage).toBe(image);
  pointer(canvas, "pointerdown", 200, 200);
  pointer(canvas, "pointermove", 320, 230, { pointerId: 2 });
  pointer(canvas, "pointerup", 320, 230, { pointerId: 2 });
  expect(state().fieldImage).toBe(image);
  expect(state().gestureId).not.toBeNull();
  pointer(canvas, "pointerup", 200, 200);
  expect(state().past).toHaveLength(0);
});

test("unmounting the canvas finishes its drag as one undo step", () => {
  const { canvas, unmount } = mountCanvas();
  pointer(canvas, "pointerdown", 200, 200);
  pointer(canvas, "pointermove", 240, 210);
  unmount();
  expect(state().gestureId).toBeNull();
  expect(state().past).toHaveLength(1);
  act(() => state().undo());
  expect(state().fieldImage).toBe(image);
});

test("offers zoom, fit and pan without an authored-alliance selector", () => {
  useSettingsStore.setState({ defaultFieldFocus: "alliance" });
  withShape(); mountCanvas();
  expect(screen.getByLabelText("Field zoom")).toHaveTextContent("100%");
  expect(transform().pxToField(400, 300)).toEqual([8, 4]);
  expect(screen.getByRole("button", { name: "Fit field" })).toBeEnabled();
  expect(screen.getByRole("button", { name: "Pan" })).toHaveAttribute("aria-pressed", "false");
  expect(screen.queryByRole("button", { name: /Full field|Blue side|Red side|Fit path/ })).toBeNull();
});

test("zoom and fit preserve the document and image calibration", () => {
  withShape(); mountCanvas();
  const original = state();
  const scale = transform().scale;
  fireEvent.click(screen.getByRole("button", { name: "Zoom in" })); drawFrame();
  expect(screen.getByLabelText("Field zoom")).toHaveTextContent("125%");
  expect(transform().scale).toBeCloseTo(scale * 1.25);
  fireEvent.click(screen.getByRole("button", { name: "Zoom out" })); drawFrame();
  expect(transform().scale).toBeCloseTo(scale);
  fireEvent.click(screen.getByRole("button", { name: "Zoom in" }));
  fireEvent.click(screen.getByRole("button", { name: "Fit field" })); drawFrame();
  expect(transform().scale).toBeCloseTo(scale);
  expect(state()).toBe(original);
});

test.each([1, 1.25, 2, 3])("scroll zoom keeps the pointer's field position at DPR %s", dpr => {
  vi.spyOn(window, "devicePixelRatio", "get").mockReturnValue(dpr);
  useSettingsStore.setState({ units: "m" });
  withShape(); const { canvas } = mountCanvas();
  const [px, py] = transform().fieldToPx(7, 3);
  const wheel = new WheelEvent("wheel", { bubbles: true, cancelable: true, deltaY: -100, clientX: px / dpr, clientY: py / dpr, ctrlKey: true });
  fireEvent(canvas, wheel); drawFrame();
  const after = transform().pxToField(px, py);
  expect(after[0]).toBeCloseTo(7); expect(after[1]).toBeCloseTo(3);
  expect(wheel.defaultPrevented).toBe(true);
  pointer(canvas, "pointermove", px / dpr, py / dpr, { ctrlKey: true });
  expect(screen.getByLabelText("Field coordinates")).toHaveTextContent("X: 7 m Y: 3 m");
  expect(state().fieldImage).toBe(image);
  expect(state().past).toHaveLength(0);
});

test("middle-button panning keeps image alignment and selected shapes untouched", () => {
  withShape(); const { canvas } = mountCanvas();
  act(() => state().selectShape({ id: "block", cat: "obstacle", alliance: null }));
  const scale = transform().scale;
  pointer(canvas, "pointerdown", 400, 300, { button: 1 });
  pointer(canvas, "pointermove", 500, 350, { button: 1 });
  pointer(canvas, "pointerup", 500, 350, { button: 1 }); drawFrame();
  const [x, y] = transform().pxToField(400, 300);
  expect(x).toBeCloseTo(8 - 100 / scale); expect(y).toBeCloseTo(4 + 50 / scale);
  expect(state()).toMatchObject({ fieldImage: image, alignBackdrop: true, selectedShape: { id: "block", cat: "obstacle", alliance: null }, past: [], gestureId: null });
});

test("Pan and Drag into place switch tools without editing the document", () => {
  withShape(); const { canvas } = mountCanvas();
  fireEvent.click(screen.getByRole("button", { name: "Pan" }));
  expect(state().alignBackdrop).toBe(false);
  pointer(canvas, "pointerdown", 400, 300);
  pointer(canvas, "pointermove", 500, 350);
  pointer(canvas, "pointerup", 500, 350); drawFrame();
  expect(transform().pxToField(400, 300)[0]).toBeLessThan(8);
  expect(state().fieldImage).toBe(image);
  act(() => state().setAlignBackdrop(true));
  expect(screen.getByRole("button", { name: "Pan" })).toHaveAttribute("aria-pressed", "false");
  expect(state().past).toHaveLength(0);
});

test("shape hit-testing follows zoom and pan", () => {
  withShape(); const { canvas } = mountCanvas();
  act(() => state().setAlignBackdrop(false));
  fireEvent.click(screen.getByRole("button", { name: "Zoom in" }));
  pointer(canvas, "pointerdown", 400, 300, { button: 1 });
  pointer(canvas, "pointermove", 500, 350, { button: 1 });
  pointer(canvas, "pointerup", 500, 350, { button: 1 }); drawFrame();
  const [x, y] = transform().fieldToPx(7, 3);
  pointer(canvas, "pointermove", x, y);
  expect(state().hoveredShapeId).toBe("block");
  pointer(canvas, "pointerdown", x, y);
  pointer(canvas, "pointerup", x, y);
  expect(state().selectedShape).toEqual({ id: "block", cat: "obstacle", alliance: null });
  expect(state().past).toHaveLength(0);
});

test("calibration uses the zoomed scale and remains one undo step", () => {
  withShape(); const { canvas } = mountCanvas();
  fireEvent.click(screen.getByRole("button", { name: "Zoom in" })); drawFrame();
  const scale = transform().scale;
  pointer(canvas, "pointerdown", 300, 300);
  pointer(canvas, "pointermove", 300 + scale, 300);
  pointer(canvas, "pointerup", 300 + scale, 300);
  expect(state().fieldImage?.align.p0[0]).toBeCloseTo(1);
  expect(state().fieldImage?.align.p1[0]).toBeCloseTo(17);
  expect(state().past).toHaveLength(1);
  act(() => state().undo());
  expect(state().fieldImage).toBe(image);
  expect(screen.getByLabelText("Field zoom")).toHaveTextContent("125%");
});

test("shift-drag scales around the image center after zoom and pan", () => {
  withShape(); const { canvas } = mountCanvas();
  fireEvent.click(screen.getByRole("button", { name: "Zoom in" }));
  pointer(canvas, "pointerdown", 400, 300, { button: 1 });
  pointer(canvas, "pointermove", 460, 310, { button: 1 });
  pointer(canvas, "pointerup", 460, 310, { button: 1 }); drawFrame();
  const [x0, y0] = transform().fieldToPx(12, 4);
  const [x1, y1] = transform().fieldToPx(14, 4);
  pointer(canvas, "pointerdown", x0, y0, { shiftKey: true });
  pointer(canvas, "pointermove", x1, y1, { shiftKey: true });
  pointer(canvas, "pointerup", x1, y1, { shiftKey: true });
  const align = state().fieldImage!.align;
  expect(align.p0[0]).toBeCloseTo(-4); expect(align.p0[1]).toBeCloseTo(-2);
  expect(align.p1[0]).toBeCloseTo(20); expect(align.p1[1]).toBeCloseTo(10);
  expect(state().past).toHaveLength(1);
  act(() => state().undo());
  expect(state().fieldImage).toBe(image);
  expect(screen.getByLabelText("Field zoom")).toHaveTextContent("125%");
});

test("wheel and keyboard zoom cannot change the scale during an image drag", () => {
  const { canvas } = mountCanvas();
  pointer(canvas, "pointerdown", 200, 200);
  fireEvent.wheel(canvas, { deltaY: -100, clientX: 200, clientY: 200 });
  fireEvent.keyDown(canvas, { key: "+" });
  expect(screen.getByLabelText("Field zoom")).toHaveTextContent("100%");
  pointer(canvas, "pointerup", 200, 200);
  fireEvent.keyDown(canvas, { key: "+" });
  expect(screen.getByLabelText("Field zoom")).toHaveTextContent("125%");
  fireEvent.keyDown(canvas, { key: "0" });
  expect(screen.getByLabelText("Field zoom")).toHaveTextContent("100%");
});

test("reparsing keeps the view, while new dimensions or another pack refit it", () => {
  withShape(); mountCanvas();
  fireEvent.click(screen.getByRole("button", { name: "Zoom in" }));
  act(withShape); drawFrame();
  expect(screen.getByLabelText("Field zoom")).toHaveTextContent("125%");
  act(() => state().setDerived({ ...state().derived!, length: 20 }, doc.toml)); drawFrame();
  expect(screen.getByLabelText("Field zoom")).toHaveTextContent("100%");
  expect(transform().pxToField(400, 300)).toEqual([10, 4]);
  fireEvent.click(screen.getByRole("button", { name: "Zoom in" }));
  fireEvent.click(screen.getByRole("button", { name: "Pan" }));
  act(() => state().load({ ...doc, id: "next" }));
  expect(screen.getByLabelText("Field zoom")).toHaveTextContent("100%");
  expect(screen.getByRole("button", { name: "Pan" })).toHaveAttribute("aria-pressed", "false");
});

test("fit keeps the backdrop surround visible at wide viewport sizes", () => {
  withShape(); const { canvas } = mountCanvas();
  Object.defineProperties(screen.getByTestId("pack-canvas-wrap"), { clientWidth: { value: 1600 }, clientHeight: { value: 900 } });
  drawFrame();
  expect(transform().fieldToPx(0, 0)[0]).toBeCloseTo(40);
  expect((canvas as HTMLCanvasElement).width).toBe(1600);
});

test("losing window focus ends calibration and prevents late image edits", () => {
  const { canvas } = mountCanvas();
  pointer(canvas, "pointerdown", 200, 200);
  pointer(canvas, "pointermove", 240, 210);
  fireEvent.blur(window);
  const ended = state().fieldImage;
  pointer(canvas, "pointermove", 400, 300);
  expect(state().fieldImage).toBe(ended);
  expect(state()).toMatchObject({ gestureId: null, past: [expect.anything()] });
});

test("draws a center-origin pack's field around (0, 0)", () => {
  const centerToml = "[field]\nlengthM = 16\nwidthM = 8\norigin = \"fieldCenter\"\n";
  state().load({ ...doc, toml: centerToml });
  state().setDerived({ length: 16, width: 8,
    shapes: [{ id: "block", cat: "obstacle", alliance: null, shape: { kind: "rect", min: [-1, -1], max: [1, 1] } }] }, centerToml);
  mountCanvas();
  const t = transform();
  expect(t).toMatchObject({ minX: -8, maxX: 8, minY: -4, maxY: 4 });
  const [cx, cy] = t.fieldToPx(0, 0);
  expect(cx).toBeCloseTo(400, 6);
  expect(cy).toBeCloseTo(300, 6);
});

test("keeps a corner-origin pack's field from (0, 0)", () => {
  withShape();
  mountCanvas();
  const t = transform();
  expect(t).toMatchObject({ minX: 0, maxX: 16, minY: 0, maxY: 8 });
  const [cx, cy] = t.fieldToPx(8, 4);
  expect(cx).toBeCloseTo(400, 6);
  expect(cy).toBeCloseTo(300, 6);
});
