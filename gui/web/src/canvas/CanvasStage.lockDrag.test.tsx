import { act, cleanup, fireEvent, render, screen } from "@testing-library/react";
import { afterEach, beforeEach, expect, it, vi } from "vitest";
import { CanvasStage } from "./CanvasStage";
import { drawRotationMarkers } from "./path/rotationMarkers";
import { useEditorStore } from "../features/paths/pathEditorStore";
import { DEFAULT_ROBOT, useRobotStore } from "../features/robot/robotStore";
import { useProjectStore } from "../workspace/projectStore";
import { useSettingsStore } from "../features/settings/settingsStore";

vi.mock("./path/rotationMarkers", async original => ({ ...await original<typeof import("./path/rotationMarkers")>(), drawRotationMarkers: vi.fn() }));
vi.mock("./robot/robotArt", async original => ({ ...await original<typeof import("./robot/robotArt")>(), draw: vi.fn() }));

const frames = new Map<number, FrameRequestCallback>();
let nextFrame = 0;
const state = () => useEditorStore.getState();
const frame = () => act(() => { const pending = [...frames.values()]; frames.clear(); pending.forEach(f => f(16)); });
// one leg along y = 4, from x = 2 to x = 8 at a steady speed
const PLAN = { count: 3, stride: 5, duration: 2, samples: new Float64Array([0, 2, 4, 0, 3, 1, 5, 4, 0, 3, 2, 8, 4, 0, 3]) };

function at(canvas: HTMLElement, type: string, x: number, y = 4) {
  const transform = vi.mocked(drawRotationMarkers).mock.lastCall![2];
  const [px, py] = transform.fieldToPx(x, y);
  fireEvent(canvas, new MouseEvent(type, { bubbles: true, clientX: px, clientY: py }));
}

beforeEach(() => {
  frames.clear(); nextFrame = 0;
  vi.stubGlobal("requestAnimationFrame", (callback: FrameRequestCallback) => { frames.set(++nextFrame, callback); return nextFrame; });
  vi.stubGlobal("cancelAnimationFrame", (id: number) => frames.delete(id));
  vi.spyOn(HTMLCanvasElement.prototype, "getBoundingClientRect").mockReturnValue(new DOMRect(0, 0, 800, 600));
  vi.spyOn(window, "devicePixelRatio", "get").mockImplementation(() => 1);
  useEditorStore.setState(useEditorStore.getInitialState(), true);
  useProjectStore.setState(useProjectStore.getInitialState(), true);
  useSettingsStore.setState(useSettingsStore.getInitialState(), true);
  useRobotStore.setState({ config: structuredClone(DEFAULT_ROBOT) });
  useEditorStore.setState({ fieldLen: 16, fieldWid: 8, selected: null,
    waypoints: [{ id: "a", x: 2, y: 4, heading: { fixedRad: 0 } }, { id: "b", x: 8, y: 4, heading: { fixedRad: Math.PI / 2 } }],
    rotTargets: [{ id: "lock", kind: "lock", segment: 1, at: 0.3 }],
    plan: PLAN });
  vi.mocked(drawRotationMarkers).mockClear();
});
afterEach(() => { cleanup(); vi.restoreAllMocks(); vi.unstubAllGlobals(); });

it("a click on an authored Lock selects it and a drag moves it along its leg", () => {
  render(<CanvasStage />); frame();
  const canvas = screen.getByTestId("field-canvas");
  at(canvas, "pointerdown", 3.8);
  expect(state().selectedRot).toBe("lock");
  at(canvas, "pointermove", 6); frame();
  at(canvas, "pointerup", 6);
  const lock = state().rotTargets.find((r) => r.id === "lock")!;
  expect(lock.segment).toBe(1);
  expect(lock.at).toBeCloseTo(4 / 6, 3);
});
