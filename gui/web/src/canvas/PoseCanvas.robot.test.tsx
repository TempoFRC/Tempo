import { act, cleanup, fireEvent, render, screen } from "@testing-library/react";
import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";
import { PoseCanvas, nameTagCorner, ringHandle } from "./PoseCanvas";
import { draw as drawRobot, parse as parseRobot } from "./robot/robotArt";
import { footprintReachM } from "./input/rotationHandle";
import { makeTransform } from "./view/transform";
import { usePoseStore, type NamedPose, type WaypointPose } from "../features/poses/poseStore";
import { usePoseEditorStore } from "../features/poses/poseEditorStore";
import { trackPoseHistory } from "../features/poses/poseHistory";
import { useEditorStore } from "../features/paths/pathEditorStore";
import { useProjectStore } from "../workspace/projectStore";
import { usePackStore } from "../features/packs/packStore";
import { useRobotStore } from "../features/robot/robotStore";
import { useSettingsStore } from "../features/settings/settingsStore";
import { activeTheme } from "../features/colors/colorStore";

vi.mock("./robot/robotArt", async (original) => {
  const module = await original<typeof import("./robot/robotArt")>();
  return { ...module, draw: vi.fn(module.draw) };
});

const W = 800, H = 600;
const frames = new Map<number, FrameRequestCallback>();
let nextFrame = 0;
let arcs: number[][] = [];
const frame = () => act(() => { const pending = [...frames.values()]; frames.clear(); pending.forEach(f => f(16)); });
/** the field at its first view: the whole default field fitted with the shared 16 px margin. */
const base = makeTransform(W, H, 16.541, 8.069, 16);
const px = (x: number, y: number) => base.fieldToPx(x, y);
const waypoint = (id: string, x: number, y: number, headingRad: number): WaypointPose =>
  ({ id, name: id, kind: "waypoint", x, y, headingRad, createdAt: 0, updatedAt: 0 });
const landmark = (id: string, x: number, y: number): NamedPose => ({ id, name: id, kind: "landmark", x, y, createdAt: 0, updatedAt: 0 });
/** each drawRobot call as where and how it drew: canvas center, field heading, front marking and outline. */
const robots = () => vi.mocked(drawRobot).mock.calls.map(([, x, y, , heading, , opts]) =>
  ({ x, y, heading, front: opts?.front, view: opts?.view, stroke: opts?.chassisStroke }));
/** the robot drawn centered on field point (x, y), if any. */
const robotAt = (x: number, y: number) => robots().find((robot) => Math.hypot(robot.x - px(x, y)[0], robot.y - px(x, y)[1]) < 0.5);
const pointer = (canvas: HTMLElement, type: string, x: number, y: number) => {
  const event = new MouseEvent(type, { bubbles: true, cancelable: true, clientX: x, clientY: y, button: 0 });
  Object.defineProperty(event, "pointerId", { value: 1 });
  fireEvent(canvas, event);
};
/** a robot 40 in square with 6 in bumpers, whose corners reach past the smallest turn ring at the first view. */
const bigRobot = () => useRobotStore.getState().setRobot((c) => ({ ...c, drivetrain: { length: "40 in", width: "40 in" },
  bumper: { ...c.bumper, front: "6 in", back: "6 in", left: "6 in", right: "6 in" } }));

let stopHistory = () => {};
const setup = () => {
  stopHistory = trackPoseHistory();
  render(<PoseCanvas />); frame();
  return screen.getByTestId("pose-canvas");
};

beforeEach(() => {
  frames.clear(); nextFrame = 0;
  vi.clearAllMocks();
  vi.stubGlobal("requestAnimationFrame", (callback: FrameRequestCallback) => { frames.set(++nextFrame, callback); return nextFrame; });
  vi.stubGlobal("cancelAnimationFrame", (id: number) => frames.delete(id));
  vi.spyOn(HTMLCanvasElement.prototype, "getBoundingClientRect").mockReturnValue(new DOMRect(0, 0, W, H));
  const context = document.createElement("canvas").getContext("2d")!;
  context.roundRect = vi.fn();
  arcs = [];
  vi.spyOn(context, "arc").mockImplementation((x: number, y: number, radius: number) => { arcs.push([x, y, radius]); });
  vi.spyOn(HTMLCanvasElement.prototype, "getContext").mockReturnValue(context);
  vi.spyOn(window, "devicePixelRatio", "get").mockReturnValue(1);
  usePackStore.setState({ packs: {}, activePackId: null, hydrated: true });
  useSettingsStore.setState({ units: "m", defaultFieldFocus: "full" });
  useRobotStore.setState(useRobotStore.getInitialState(), true);
  useEditorStore.setState(useEditorStore.getInitialState(), true);
  useProjectStore.setState(useProjectStore.getInitialState(), true);
  usePoseStore.setState(usePoseStore.getInitialState(), true);
  usePoseStore.setState({ hydrated: true, poses: {
    shot: waypoint("shot", 3, 2, -0.6),
    start: waypoint("start", 6, 6, 1.5),
    hub: landmark("hub", 9, 4),
  } });
  usePoseEditorStore.setState({ selectedId: null, hoverId: null, tool: "select", showUses: true });
});
afterEach(() => { cleanup(); stopHistory(); vi.restoreAllMocks(); vi.unstubAllGlobals(); });

describe("the robot on each saved waypoint", () => {
  it("draws the configured footprint at every waypoint's position and heading, front edge marked, and none on a landmark", () => {
    setup();
    expect(robotAt(3, 2)).toMatchObject({ heading: -0.6, front: true, view: "footprint" });
    expect(robotAt(6, 6)).toMatchObject({ heading: 1.5, front: true, view: "footprint" });
    expect(robots()).toHaveLength(2);
    expect(robotAt(9, 4)).toBeUndefined();
  });

  it("draws the selected waypoint's robot in the selection color and last, and a hovered one in white", () => {
    const accent = activeTheme().colors.selection;
    usePoseEditorStore.setState({ selectedId: "shot", hoverId: "start" });
    setup();
    expect(robots().at(-1)).toEqual(robotAt(3, 2));
    expect(robotAt(3, 2)?.stroke).toBe(accent);
    expect(robotAt(6, 6)?.stroke).toBe("#ffffff");
  });

  it("redraws the robots when the robot configuration changes", () => {
    setup();
    vi.mocked(drawRobot).mockClear();
    frame();
    expect(drawRobot).not.toHaveBeenCalled();
    act(() => bigRobot()); frame();
    expect(robots()).toHaveLength(2);
    expect(vi.mocked(drawRobot).mock.lastCall![5]).toBe(parseRobot(useRobotStore.getState().config));
  });

  it("puts the turn ring outside every bumper corner of a large robot, and turns the waypoint from there", () => {
    bigRobot();
    usePoseEditorStore.setState({ selectedId: "shot" });
    const canvas = setup();
    const reach = footprintReachM(parseRobot(useRobotStore.getState().config)) * base.scale;
    const ring = ringHandle(usePoseStore.getState().poses.shot as WaypointPose, parseRobot(useRobotStore.getState().config), base, 1);
    expect(ring.radius).toBeCloseTo(reach + 10);
    expect(ring.radius).toBeGreaterThan(38);
    const [cx, cy] = px(3, 2);
    expect(arcs.some(([x, y, r]) => Math.abs(x - cx) < 0.5 && Math.abs(y - cy) < 0.5 && Math.abs(r - ring.radius) < 1e-9)).toBe(true);

    // the handle sits at the heading, -0.6 rad on the field and 0.6 rad clockwise on screen.
    pointer(canvas, "pointerdown", ring.x, ring.y);
    const turned = 0.6 - 0.5;
    pointer(canvas, "pointermove", cx + ring.radius * Math.cos(turned), cy + ring.radius * Math.sin(turned)); frame();
    pointer(canvas, "pointerup", cx + ring.radius * Math.cos(turned), cy + ring.radius * Math.sin(turned));
    expect(usePoseStore.getState().poses.shot).toMatchObject({ x: 3, y: 2 });
    expect((usePoseStore.getState().poses.shot as WaypointPose).headingRad).toBeCloseTo(-0.1);
  });

  it("keeps the shared hit radius at the center: a press on the robot's body away from it selects nothing", () => {
    bigRobot();
    const canvas = setup();
    const [cx, cy] = px(3, 2);
    pointer(canvas, "pointerdown", cx + 30, cy);
    pointer(canvas, "pointerup", cx + 30, cy);
    expect(usePoseEditorStore.getState().selectedId).toBeNull();
    pointer(canvas, "pointerdown", cx, cy);
    pointer(canvas, "pointerup", cx, cy);
    expect(usePoseEditorStore.getState().selectedId).toBe("shot");
  });
});

describe("nameTagCorner", () => {
  it("sits up and to the right of a small mark at a fixed offset", () => {
    expect(nameTagCorner(100, 100, 0, 1)).toEqual({ x: 114, bottom: 88 });
    expect(nameTagCorner(100, 100, 0, 2)).toEqual({ x: 128, bottom: 76 });
  });

  it("clears a footprint corner at any heading", () => {
    const reach = 60;
    const tag = nameTagCorner(0, 0, reach, 1);
    for (let i = 0; i < 64; i++) {
      const angle = (i / 64) * Math.PI * 2;
      const x = reach * Math.cos(angle), y = reach * Math.sin(angle);
      // a corner is inside the tag's quadrant only if it is both right of its left edge and above its bottom edge.
      expect(x >= tag.x && y <= tag.bottom).toBe(false);
    }
  });
});
