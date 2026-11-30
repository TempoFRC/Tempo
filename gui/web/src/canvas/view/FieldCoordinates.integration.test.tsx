import { act, cleanup, fireEvent, render, screen } from "@testing-library/react";
import { afterEach, beforeEach, expect, test, vi } from "vitest";
import { CanvasStage } from "../CanvasStage";
import { AutoCanvas } from "../AutoCanvas";
import { PackCanvas } from "../PackCanvas";
import { PoseCanvas } from "../PoseCanvas";
import { drawFieldBackdrop } from "../field/fieldRender";
import { useEditorStore } from "../../features/paths/pathEditorStore";
import { useAutoEditorStore } from "../../features/autos/autoEditorStore";
import { usePackEditorStore } from "../../features/packs/packEditorStore";
import { packDocFromGamePack, usePackStore } from "../../features/packs/packStore";
import { usePoseStore } from "../../features/poses/poseStore";
import { usePoseEditorStore } from "../../features/poses/poseEditorStore";
import { useProjectStore, type PathProject } from "../../workspace/projectStore";
import { useSettingsStore } from "../../features/settings/settingsStore";

vi.mock("../field/fieldRender", () => ({ drawFieldBackdrop: vi.fn() }));
vi.mock("../robot/robotArt", async (importOriginal) => ({ ...await importOriginal<typeof import("../robot/robotArt")>(), draw: vi.fn() }));

const bounds = new DOMRect(20, 40, 800, 600);
const frames = new Map<number, FrameRequestCallback>();
let frameId = 0;
const path: PathProject = { id: "route", name: "Route", createdAt: 0, updatedAt: 0, fieldLen: 16, fieldWid: 8,
  maxV: 3, maxA: 3, maxC: 3, waypoints: [
    { x: 12, y: 4, heading: "any" }, { x: 13, y: 4, heading: "any" },
  ], origin: "red" };
const pack = packDocFromGamePack({ id: "field", name: "Field", year: 2026, version: 1, fieldLen: 16, fieldWid: 8,
  origin: "alwaysBlue", symmetry: "none", shapes: [], createdAt: 0, updatedAt: 0 });

function drawFrame() {
  act(() => {
    const callbacks = [...frames.values()];
    frames.clear();
    callbacks.forEach((callback) => callback(16));
  });
}

function pointer(canvas: HTMLElement, x: number, y: number, options: MouseEventInit = {}) {
  const event = new MouseEvent("pointermove", { bubbles: true, cancelable: true, clientX: x, clientY: y, ...options });
  Object.defineProperties(event, { pointerType: { value: "mouse" }, pointerId: { value: 1 }, isPrimary: { value: true } });
  fireEvent(canvas, event);
}

beforeEach(() => {
  frames.clear(); frameId = 0;
  vi.stubGlobal("requestAnimationFrame", (callback: FrameRequestCallback) => { const id = ++frameId; frames.set(id, callback); return id; });
  vi.stubGlobal("cancelAnimationFrame", (id: number) => frames.delete(id));
  vi.spyOn(HTMLCanvasElement.prototype, "getBoundingClientRect").mockReturnValue(bounds);
  vi.spyOn(window, "devicePixelRatio", "get").mockReturnValue(2);
  useSettingsStore.setState({ ...useSettingsStore.getInitialState(), units: "m", defaultFieldFocus: "alliance" }, true);
  useProjectStore.setState({ ...useProjectStore.getInitialState(), paths: { route: path } }, true);
  useEditorStore.setState(useEditorStore.getInitialState(), true);
  useEditorStore.getState().loadProject(path);
  useAutoEditorStore.setState(useAutoEditorStore.getInitialState(), true);
  const auto = useProjectStore.getState().newAuto("Auto");
  useAutoEditorStore.getState().loadAuto(auto.id);
  useAutoEditorStore.getState().addComposer(auto.root.id, path.id);
  usePackStore.setState({ ...usePackStore.getInitialState(), packs: { field: pack }, activePackId: "field" }, true);
  usePackEditorStore.setState(usePackEditorStore.getInitialState(), true);
  usePackEditorStore.getState().load(pack);
  usePackEditorStore.getState().setDerived({ length: 16, width: 8, shapes: [] }, pack.toml);
  usePoseStore.setState(usePoseStore.getInitialState(), true);
  usePoseEditorStore.setState(usePoseEditorStore.getInitialState(), true);
  vi.mocked(drawFieldBackdrop).mockClear();
});

afterEach(() => { cleanup(); vi.restoreAllMocks(); vi.unstubAllGlobals(); });

const editors = [
  { name: "path", canvas: "field-canvas", element: () => <CanvasStage />,
    document: () => useEditorStore.getState().waypoints,
    switchDocument: () => useEditorStore.getState().loadProject({ ...path, id: "other-route" }) },
  { name: "auto", canvas: "auto-canvas", element: () => <AutoCanvas />,
    document: () => useAutoEditorStore.getState().auto,
    switchDocument: () => useAutoEditorStore.getState().loadAuto(useProjectStore.getState().newAuto("Other auto").id) },
];

test.each(editors)("$name coordinates follow focus and zoom without changing the document", ({ element, canvas: testId, document, switchDocument }) => {
  render(element());
  drawFrame();
  const canvas = screen.getByTestId(testId);
  const before = document();
  pointer(canvas, 420, 340);
  fireEvent.keyDown(window, { key: "Control", ctrlKey: true });
  expect(screen.getByLabelText("Field coordinates")).toHaveTextContent("X: 12 m Y: 4 m");
  fireEvent.click(screen.getByRole("button", { name: "Full field" }));
  drawFrame();
  expect(screen.getByLabelText("Field coordinates")).toHaveTextContent("X: 8 m Y: 4 m");
  fireEvent.click(screen.getByRole("button", { name: "Zoom in" }));
  drawFrame();
  const transform = vi.mocked(drawFieldBackdrop).mock.calls.at(-1)![1];
  const [x, y] = transform.fieldToPx(10, 3);
  pointer(canvas, bounds.left + x / 2, bounds.top + y / 2, { ctrlKey: true });
  expect(screen.getByLabelText("Field coordinates")).toHaveTextContent("X: 10 m Y: 3 m");
  expect(document()).toBe(before);
  act(switchDocument);
  expect(screen.queryByLabelText("Field coordinates")).toBeNull();
  fireEvent.keyDown(window, { key: "Control", ctrlKey: true });
  expect(screen.queryByLabelText("Field coordinates")).toBeNull();
});

test("the game-pack readout uses field coordinates without modifying image calibration or history", () => {
  const image = { dataUrl: "/image.png", align: { p0: [-1, -1] as [number, number], p1: [17, 9] as [number, number] } };
  usePackEditorStore.getState().setFieldImage(image);
  render(<PackCanvas />);
  const wrap = screen.getByTestId("pack-canvas-wrap");
  Object.defineProperties(wrap, { clientWidth: { value: 800 }, clientHeight: { value: 600 } });
  drawFrame();
  const before = usePackEditorStore.getState();
  pointer(screen.getByTestId("pack-canvas"), bounds.left + bounds.width / 2, bounds.top + bounds.height / 2);
  fireEvent.keyDown(window, { key: "Control", ctrlKey: true });
  expect(screen.getByLabelText("Field coordinates")).toHaveTextContent("X: 8 m Y: 4 m");
  expect(usePackEditorStore.getState()).toMatchObject({ toml: before.toml, fieldImage: image, past: before.past, future: before.future });
  act(() => usePackEditorStore.getState().load({ ...pack, id: "another-pack" }));
  expect(screen.queryByLabelText("Field coordinates")).toBeNull();
});

test("the poses readout respects center-origin fields and clears when the active pack changes", () => {
  const centered = packDocFromGamePack({ id: "centered", name: "Centered", year: 2026, version: 1, fieldLen: 16, fieldWid: 8,
    origin: "fieldCenter", symmetry: "none", shapes: [], createdAt: 0, updatedAt: 0 });
  usePackStore.setState({ packs: { centered, field: pack }, activePackId: "centered" });
  render(<PoseCanvas />);
  drawFrame();
  const before = usePoseStore.getState().poses;
  const transform = vi.mocked(drawFieldBackdrop).mock.calls.at(-1)![1];
  const [x, y] = transform.fieldToPx(-3, -1.5);
  pointer(screen.getByTestId("pose-canvas"), bounds.left + x / 2, bounds.top + y / 2, { ctrlKey: true });
  expect(screen.getByLabelText("Field coordinates")).toHaveTextContent("X: -3 m Y: -1.5 m");
  expect(usePoseStore.getState().poses).toBe(before);
  act(() => usePackStore.setState({ activePackId: "field" }));
  expect(screen.queryByLabelText("Field coordinates")).toBeNull();
});
