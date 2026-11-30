import { act, fireEvent, render, screen } from "@testing-library/react";
import { afterEach, beforeEach, describe, expect, it } from "vitest";
import { CanvasStage } from "./CanvasStage";
import { makeTransform } from "./view/transform";
import { useEditorStore } from "../features/paths/pathEditorStore";
import { useProjectStore, type PathProject } from "../workspace/projectStore";
import { useSettingsStore } from "../features/settings/settingsStore";
import { packDocFromGamePack, usePackStore } from "../features/packs/packStore";
import { centerPack } from "../features/packs/centerPackFixture";

const path: PathProject = { id: "route", name: "Route", createdAt: 1, updatedAt: 1, origin: "red",
  fieldLen: 16, fieldWid: 8, maxV: 2, maxA: 2, maxC: 2,
  waypoints: [{ id: "a", x: 12, y: 4, heading: "any" }] };

beforeEach(() => {
  useEditorStore.setState(useEditorStore.getInitialState(), true);
  useProjectStore.setState(useProjectStore.getInitialState(), true);
  useSettingsStore.setState(useSettingsStore.getInitialState(), true);
  useProjectStore.setState({ paths: { route: structuredClone(path) } });
  useEditorStore.getState().loadProject(path);
});

function setup() {
  const result = render(<CanvasStage />);
  const canvas = screen.getByTestId("field-canvas") as HTMLCanvasElement;
  canvas.width = 800; canvas.height = 800;
  canvas.getBoundingClientRect = () => ({ left: 0, top: 0, width: 800, height: 800, right: 800, bottom: 800, x: 0, y: 0, toJSON: () => {} });
  return { ...result, canvas };
}

function pointer(canvas: HTMLCanvasElement, type: string, x: number, y: number, button = 0) {
  fireEvent(canvas, new MouseEvent(type, { clientX: x, clientY: y, button, bubbles: true, cancelable: true }));
}

it("changes focus, zoom and pan without dirtying the path or adding undo history", () => {
  const { canvas } = setup();
  const before = useEditorStore.getState();
  fireEvent.click(screen.getByRole("button", { name: "Red side" }));
  fireEvent.wheel(canvas, { deltaY: -100, clientX: 400, clientY: 400 });
  pointer(canvas, "pointerdown", 400, 400, 1);
  pointer(canvas, "pointermove", 460, 430, 1);
  pointer(canvas, "pointerup", 460, 430, 1);
  fireEvent.click(screen.getByRole("button", { name: "Fit path" }));
  const after = useEditorStore.getState();
  expect(after.waypoints).toBe(before.waypoints);
  expect(after.past).toBe(before.past); expect(after.future).toBe(before.future);
  expect(after.dirty).toBe(false); expect(after.selected).toBe(before.selected);
  expect(useProjectStore.getState().paths.route).toEqual(path);
  expect(useSettingsStore.getState().defaultFieldFocus).toBe("full");
});

it("selects and drags the actual red-half waypoint after focus, zoom and pan", () => {
  const { canvas } = setup();
  fireEvent.click(screen.getByRole("button", { name: "Red side" }));
  fireEvent.click(screen.getByRole("button", { name: "Zoom in" }));
  pointer(canvas, "pointerdown", 400, 400, 1);
  pointer(canvas, "pointermove", 460, 400, 1);
  pointer(canvas, "pointerup", 460, 400, 1);
  pointer(canvas, "pointerdown", 460, 400);
  expect(useEditorStore.getState().selected).toBe(0);
  expect(useEditorStore.getState().waypoints).toHaveLength(1);
  pointer(canvas, "pointermove", 580, 400);
  pointer(canvas, "pointerup", 580, 400);
  expect(useEditorStore.getState().waypoints[0].x).toBeCloseTo(13, 8);
  expect(useEditorStore.getState().waypoints[0].y).toBeCloseTo(4, 8);
  expect(useEditorStore.getState().past).toHaveLength(1);
});

it("adds at the inverse-transformed field coordinate after zoom", () => {
  useEditorStore.setState({ waypoints: [] });
  const { canvas } = setup();
  fireEvent.click(screen.getByRole("button", { name: "Red side" }));
  fireEvent.click(screen.getByRole("button", { name: "Zoom in" }));
  pointer(canvas, "pointerdown", 520, 520);
  pointer(canvas, "pointerup", 520, 520);
  expect(useEditorStore.getState().waypoints[0]).toMatchObject({ x: 13, y: 3 });
});

it("does not add or select a waypoint while Pan is enabled", () => {
  const { canvas } = setup();
  fireEvent.click(screen.getByRole("button", { name: "Red side" }));
  fireEvent.click(screen.getByRole("button", { name: "Pan" }));
  const before = useEditorStore.getState();
  pointer(canvas, "pointerdown", 400, 400);
  pointer(canvas, "pointermove", 300, 200);
  pointer(canvas, "pointerup", 300, 200);
  expect(useEditorStore.getState().waypoints).toBe(before.waypoints);
  expect(useEditorStore.getState().selected).toBe(before.selected);
  expect(useEditorStore.getState().past).toBe(before.past);
});

it("ignores right clicks", () => {
  const { canvas } = setup();
  const before = useEditorStore.getState();
  pointer(canvas, "pointerdown", 200, 200, 2);
  expect(useEditorStore.getState().waypoints).toBe(before.waypoints);
  expect(useEditorStore.getState().selected).toBe(before.selected);
});

it.each(["pointercancel", "lostpointercapture"])("ends waypoint dragging on %s and permits zoom afterwards", (event) => {
  const { canvas } = setup();
  fireEvent.click(screen.getByRole("button", { name: "Red side" }));
  pointer(canvas, "pointerdown", 400, 400);
  pointer(canvas, event, 400, 400);
  pointer(canvas, "pointermove", 650, 700);
  expect(useEditorStore.getState().waypoints[0]).toMatchObject({ x: 12, y: 4 });
  fireEvent.click(screen.getByRole("button", { name: "Zoom in" }));
  expect(screen.getByLabelText("Field zoom")).toHaveTextContent("250%");
});

it("does not change the viewport in the middle of waypoint dragging", () => {
  const { canvas } = setup();
  fireEvent.click(screen.getByRole("button", { name: "Red side" }));
  pointer(canvas, "pointerdown", 400, 400);
  fireEvent.wheel(canvas, { deltaY: -200, clientX: 400, clientY: 400 });
  pointer(canvas, "pointermove", 496, 400);
  pointer(canvas, "pointerup", 496, 400);
  expect(useEditorStore.getState().waypoints[0].x).toBeCloseTo(13);
  expect(screen.getByLabelText("Field zoom")).toHaveTextContent("200%");
});

it("the alliance focus follows an alliance change without moving stored geometry", () => {
  useSettingsStore.setState({ defaultFieldFocus: "alliance" });
  const { canvas } = setup();
  expect(screen.getByRole("button", { name: "Red side" })).toHaveAttribute("aria-pressed", "true");
  act(() => useEditorStore.getState().setPathOrigin("blue"));
  expect(screen.getByRole("button", { name: "Blue side" })).toHaveAttribute("aria-pressed", "true");
  expect(useEditorStore.getState().waypoints[0]).toMatchObject({ x: 12, y: 4 });
  pointer(canvas, "pointerdown", 400, 400); pointer(canvas, "pointerup", 400, 400);
  expect(useEditorStore.getState().waypoints[1]).toMatchObject({ x: 4, y: 4 });
});

it("fits the rendered plan as well as waypoint positions", () => {
  useEditorStore.setState({ waypoints: [{ x: 2, y: 4, heading: "any" }, { x: 4, y: 4, heading: "any" }],
    plan: { count: 3, stride: 5, duration: 2, samples: new Float64Array([0, 2, 4, 0, 0, 1, 8, 4, 0, 1, 2, 4, 4, 0, 0]) } });
  setup();
  fireEvent.click(screen.getByRole("button", { name: "Fit path" }));
  expect(screen.getByLabelText("Field zoom")).toHaveTextContent("229%");
});

it("shift-click extends the selection to a second waypoint", () => {
  useEditorStore.setState({ waypoints: [{ id: "a", x: 4, y: 4, heading: "any" }, { id: "b", x: 12, y: 4, heading: "any" }], selected: 0 });
  const { canvas } = setup();
  const transform = makeTransform(800, 800, 16, 8, 16);
  const [bx, by] = transform.fieldToPx(12, 4);
  fireEvent(canvas, new MouseEvent("pointerdown", { clientX: bx, clientY: by, button: 0, shiftKey: true, bubbles: true, cancelable: true }));
  expect(useEditorStore.getState().selected).toBe(0);
  expect(useEditorStore.getState().multi).toContain(1);
  expect(useEditorStore.getState().waypoints).toHaveLength(2);
  pointer(canvas, "pointerup", bx, by);
  fireEvent(canvas, new MouseEvent("pointerdown", { clientX: bx, clientY: by, button: 0, shiftKey: true, bubbles: true, cancelable: true }));
  expect(useEditorStore.getState().multi).not.toContain(1);
});

it("a drag snaps to another waypoint's axis with a guide, and Ctrl inverts the snap", () => {
  useEditorStore.setState({ waypoints: [{ id: "a", x: 4, y: 4, heading: "any" }, { id: "b", x: 12, y: 6, heading: "any" }] });
  const { canvas } = setup();
  const transform = makeTransform(800, 800, 16, 8, 16);
  const [bx, by] = transform.fieldToPx(12, 6);
  const [nearX, nearY] = transform.fieldToPx(4.05, 6.5);
  pointer(canvas, "pointerdown", bx, by);
  pointer(canvas, "pointermove", nearX, nearY);
  expect(useEditorStore.getState().waypoints[1].x).toBe(4);
  expect(useEditorStore.getState().waypoints[1].y).toBeCloseTo(6.5, 6);
  expect(useEditorStore.getState().activeGuides).toEqual([{ axis: "x", at: 4, throughX: 4, throughY: 4 }]);
  fireEvent(canvas, new MouseEvent("pointermove", { clientX: nearX, clientY: nearY, ctrlKey: true, bubbles: true, cancelable: true }));
  expect(useEditorStore.getState().waypoints[1].x).toBeCloseTo(4.05, 6);
  expect(useEditorStore.getState().activeGuides).toEqual([]);
  pointer(canvas, "pointerup", nearX, nearY);
  expect(useEditorStore.getState().past).toHaveLength(1);
});

it("leaving the canvas clears the hover and its hint", () => {
  useEditorStore.setState({ waypoints: [{ id: "a", x: 4, y: 4, heading: "any" }] });
  const { canvas } = setup();
  const [x, y] = makeTransform(800, 800, 16, 8, 16).fieldToPx(4, 4);
  pointer(canvas, "pointermove", x, y);
  expect(useEditorStore.getState().hover).toEqual({ kind: "wp", index: 0 });
  fireEvent.pointerLeave(canvas);
  expect(useEditorStore.getState().hover).toBeNull();
  expect(canvas.title).toBe("");
});

describe("on a center-origin pack whose blue structures are at +x", () => {
  beforeEach(() => {
    const pack = { ...centerPack(), fieldLen: 16, fieldWid: 8, shapes: centerPack().shapes.filter((shape) => shape.id === "hub") };
    usePackStore.setState({ packs: { [pack.id]: packDocFromGamePack(pack) }, activePackId: pack.id });
  });
  afterEach(() => usePackStore.setState(usePackStore.getInitialState(), true));

  it("draws the field around (0, 0)", () => {
    const { canvas } = setup();
    fireEvent.click(screen.getByRole("button", { name: "Full field" }));
    pointer(canvas, "pointerdown", 400, 400); pointer(canvas, "pointerup", 400, 400);
    expect(useEditorStore.getState().waypoints[1]).toMatchObject({ x: 0, y: 0 });
  });

  it("focuses each side on the half its alliance's structures are on", () => {
    const { canvas } = setup();
    fireEvent.click(screen.getByRole("button", { name: "Red side" }));
    pointer(canvas, "pointerdown", 400, 400); pointer(canvas, "pointerup", 400, 400);
    expect(useEditorStore.getState().waypoints[1]).toMatchObject({ x: -4, y: 0 });
    act(() => useEditorStore.getState().setPathOrigin("blue"));
    fireEvent.click(screen.getByRole("button", { name: "Blue side" }));
    pointer(canvas, "pointerdown", 400, 400); pointer(canvas, "pointerup", 400, 400);
    expect(useEditorStore.getState().waypoints[2]).toMatchObject({ x: 4, y: 0 });
  });
});
