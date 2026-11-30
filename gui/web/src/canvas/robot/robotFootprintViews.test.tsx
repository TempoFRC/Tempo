import { act, cleanup, fireEvent, render } from "@testing-library/react";
import { afterEach, beforeEach, expect, it, vi } from "vitest";
import { CanvasStage } from "../CanvasStage";
import { PoseCanvas } from "../PoseCanvas";
import { draw as drawRobot, parse } from "./robotArt";
import { drawFieldBackdrop } from "../field/fieldRender";
import { useEditorStore } from "../../features/paths/pathEditorStore";
import { usePoseStore } from "../../features/poses/poseStore";
import { usePoseEditorStore } from "../../features/poses/poseEditorStore";
import { useProjectStore } from "../../workspace/projectStore";
import { useRobotStore } from "../../features/robot/robotStore";
import { useSettingsStore } from "../../features/settings/settingsStore";

vi.mock("../field/fieldRender", () => ({ drawFieldBackdrop: vi.fn() }));
vi.mock("./robotArt", async (importOriginal) => ({
  ...await importOriginal<typeof import("./robotArt")>(), draw: vi.fn(),
}));

const frames = new Map<number, FrameRequestCallback>();
let frameId = 0;
const context = document.createElement("canvas").getContext("2d")!;

beforeEach(() => {
  frames.clear(); frameId = 0;
  vi.stubGlobal("requestAnimationFrame", (callback: FrameRequestCallback) => { const id = ++frameId; frames.set(id, callback); return id; });
  vi.stubGlobal("cancelAnimationFrame", (id: number) => frames.delete(id));
  vi.spyOn(HTMLCanvasElement.prototype, "getBoundingClientRect").mockReturnValue(new DOMRect(0, 0, 800, 600));
  vi.spyOn(window, "devicePixelRatio", "get").mockReturnValue(1);
  vi.spyOn(HTMLCanvasElement.prototype, "getContext").mockReturnValue({
    ...context, roundRect: vi.fn(), fillText: vi.fn(),
  } as CanvasRenderingContext2D);
  vi.mocked(drawRobot).mockClear();
  vi.mocked(drawFieldBackdrop).mockClear();
  useEditorStore.setState(useEditorStore.getInitialState(), true);
  usePoseStore.setState(usePoseStore.getInitialState(), true);
  usePoseEditorStore.setState(usePoseEditorStore.getInitialState(), true);
  useProjectStore.setState(useProjectStore.getInitialState(), true);
  useSettingsStore.setState(useSettingsStore.getInitialState(), true);
  useRobotStore.setState(useRobotStore.getInitialState(), true);
  useRobotStore.setState(({ config }) => ({ config: { ...config,
    bumper: { ...config.bumper, front: "0.4 m", back: "0 m", left: "0.1 m", right: "0.2 m",
      radius: "0.05 m", chamfer: "0.08 m", perCorner: true,
      corners: { fl: "round", fr: "chamfer", bl: "square", br: "round" } },
  } }));
});

afterEach(() => { cleanup(); vi.restoreAllMocks(); vi.unstubAllGlobals(); });

function drawFrame() {
  act(() => {
    const callbacks = [...frames.values()];
    frames.clear();
    callbacks.forEach((callback) => callback(16));
  });
}

function expectFootprints(count: number) {
  const calls = vi.mocked(drawRobot).mock.calls;
  expect(calls).toHaveLength(count);
  for (const call of calls) {
    expect(call[5]).toEqual(parse(useRobotStore.getState().config));
    expect(call[6]?.view).toBe("footprint");
  }
  return calls;
}

it("retains idle pose pixels and redraws a live drag as it saves each step", () => {
  usePoseStore.setState({ poses: { pickup: { id: "pickup", name: "Pickup", kind: "waypoint", x: 5, y: 4, headingRad: 0, createdAt: 0, updatedAt: 0 } } });
  const view = render(<PoseCanvas />); drawFrame();
  expectFootprints(1);
  drawFrame(); drawFrame();
  expectFootprints(1);
  const transform = vi.mocked(drawFieldBackdrop).mock.lastCall![1];
  const [x, y] = transform.fieldToPx(5, 4);
  const canvas = view.getByTestId("pose-canvas");
  canvas.setPointerCapture = vi.fn(); canvas.hasPointerCapture = () => false;
  const saved = usePoseStore.getState().poses;
  fireEvent(canvas, new MouseEvent("pointerdown", { clientX: x, clientY: y, bubbles: true }));
  fireEvent(canvas, new MouseEvent("pointermove", { clientX: x + 30, clientY: y, bubbles: true }));
  drawFrame();
  // the library stores millimetres, so the drawn footprint lands within a fraction of a pixel.
  expect(vi.mocked(drawRobot).mock.lastCall![1]).toBeCloseTo(x + 30, 1);
  expect(usePoseStore.getState().poses).not.toBe(saved);
  expect(usePoseStore.getState().poses.pickup.x).toBeGreaterThan(5);
  expect(drawFieldBackdrop).toHaveBeenCalledOnce();
  fireEvent(canvas, new MouseEvent("pointerup", { clientX: x + 30, clientY: y, bubbles: true }));
  drawFrame();
  expect(usePoseStore.getState().poses.pickup.x).toBeGreaterThan(5);
});

it("pointer moves that do not change the hovered pose leave its pixels untouched", () => {
  usePoseStore.setState({ poses: { pickup: { id: "pickup", name: "Pickup", kind: "waypoint", x: 5, y: 4, headingRad: 0, createdAt: 0, updatedAt: 0 } } });
  const view = render(<PoseCanvas />); drawFrame();
  const canvas = view.getByTestId("pose-canvas");
  const transform = vi.mocked(drawFieldBackdrop).mock.lastCall![1];
  const move = (x: number, y: number) => fireEvent(canvas, new MouseEvent("pointermove", { clientX: x, clientY: y, bubbles: true }));
  for (let i = 0; i < 5; i++) { move(700 + i, 550); drawFrame(); }
  expectFootprints(1);
  expect(usePoseEditorStore.getState().hoverId).toBeNull();
  const [x, y] = transform.fieldToPx(5, 4);
  move(x, y); drawFrame();
  expect(usePoseEditorStore.getState().hoverId).toBe("pickup");
  expectFootprints(2);
  move(x + 1, y); drawFrame();
  expectFootprints(2);
  fireEvent.pointerLeave(canvas); drawFrame();
  expect(usePoseEditorStore.getState().hoverId).toBeNull();
  expectFootprints(3);
  fireEvent.pointerLeave(canvas); drawFrame();
  expectFootprints(3);
});

it("the first path waypoint shows the configured bumper outline before planning", () => {
  useEditorStore.setState({ waypoints: [{ x: 3, y: 4, heading: { fixedRad: 0.7 } }] });
  render(<CanvasStage />);
  drawFrame();
  expect(expectFootprints(1)[0][4]).toBe(0.7);
});

it("path waypoints, playback, and rotation targets all use the same bumper shape", () => {
  useEditorStore.setState({
    waypoints: [{ x: 2, y: 4, heading: "any" }, { x: 8, y: 4, heading: "any" }],
    plan: { samples: new Float64Array([0, 2, 4, 0, 1, 1, 5, 4, 0, 1, 2, 8, 4, 0, 0]), count: 3, stride: 5, duration: 2 },
    rotTargets: [{ id: "turn", kind: "angle", segment: 1, at: 0.5, rad: 90 * (Math.PI / 180) }], cursorT: 1,
  });
  render(<CanvasStage />);
  drawFrame();
  const calls = expectFootprints(4);
  expect(calls[3][4]).toBeCloseTo(Math.PI / 2);
});

it("bumper and corner edits update the path outline without reopening the editor", () => {
  useEditorStore.setState({ waypoints: [{ x: 3, y: 4, heading: "any" }] });
  render(<CanvasStage />);
  drawFrame();
  const before = expectFootprints(1)[0][5];
  act(() => useRobotStore.setState(({ config }) => ({ config: { ...config,
    bumper: { ...config.bumper, front: "0 m", back: "0.4 m", radius: "0.09 m", chamfer: "0.03 m",
      corners: { fl: "chamfer", fr: "round", bl: "round", br: "square" } },
  } })));
  vi.mocked(drawRobot).mockClear();
  drawFrame();
  const after = expectFootprints(1)[0][5];
  expect(after.bumper).not.toEqual(before.bumper);
  expect(after.bumper).toMatchObject({ front: 0, back: 0.4, radiusM: 0.09, chamferM: 0.03 });
});
