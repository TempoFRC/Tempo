import { act, cleanup, fireEvent, render, screen } from "@testing-library/react";
import { afterEach, beforeEach, expect, test, vi } from "vitest";
import { AutoCanvas } from "./AutoCanvas";
import { drawFieldBackdrop } from "./field/fieldRender";
import { drawEventMarks } from "./path/routeEventArt";
import { useAutoEditorStore } from "../features/autos/autoEditorStore";
import { useProjectStore, type PathProject } from "../workspace/projectStore";
import { useSettingsStore } from "../features/settings/settingsStore";
import { useRobotStore } from "../features/robot/robotStore";
import { useBindingsStore } from "../features/bindings/bindingsStore";
import type { PlanResult } from "../planner/types";
import { STEP_PALETTE } from "../features/autos/stepStyle";
import { connectorKey } from "../features/autos/connectors";
import { usePoseStore } from "../features/poses/poseStore";
import { toPathId, type ToNode } from "../features/autos/tree";
import { biasHandles, defaultBias } from "../features/paths/bias";
import { rotationHandle } from "./input/rotationHandle";
import { parse as robotArtParse } from "./robot/robotArt";
import type { FieldTransform } from "./view/transform";

vi.mock("./field/fieldRender", () => ({ drawFieldBackdrop: vi.fn() }));
vi.mock("./path/routeEventArt", async (original) => {
  const actual = await original<typeof import("./path/routeEventArt")>();
  return { ...actual, drawEventMarks: vi.fn(actual.drawEventMarks) };
});

const frames = new Map<number, FrameRequestCallback>();
let frameId = 0;
const drawFrame = () => act(() => {
  const callbacks = [...frames.values()];
  frames.clear();
  callbacks.forEach((callback) => callback(16));
});
const path = (id: string, points: [number, number][], events: PathProject["waypoints"][number]["events"] = []): PathProject => ({
  id, name: id, createdAt: 0, updatedAt: 0, fieldLen: 16, fieldWid: 8, maxV: 4, maxA: 3, maxC: 8, origin: "blue",
  waypoints: points.map(([x, y], i) => ({ id: `${id}-${i}`, x, y, heading: "any", ...(i === points.length - 1 ? { events } : {}) })),
});
const plan = (points: [number, number][]): PlanResult => ({
  samples: new Float64Array(points.flatMap(([x, y], index) => [index, x, y, 0, 1])), count: points.length, stride: 5, duration: points.length - 1,
});
const marks = () => vi.mocked(drawEventMarks).mock.lastCall![1];

beforeEach(() => {
  frames.clear(); frameId = 0;
  vi.stubGlobal("requestAnimationFrame", (callback: FrameRequestCallback) => { const id = ++frameId; frames.set(id, callback); return id; });
  vi.stubGlobal("cancelAnimationFrame", (id: number) => frames.delete(id));
  vi.spyOn(window, "devicePixelRatio", "get").mockReturnValue(1);
  vi.spyOn(HTMLCanvasElement.prototype, "getBoundingClientRect").mockReturnValue(new DOMRect(0, 0, 800, 600));
  useSettingsStore.setState(useSettingsStore.getInitialState(), true);
  useRobotStore.setState(useRobotStore.getInitialState(), true);
  useBindingsStore.setState({ ...useBindingsStore.getInitialState(), bindings: { version: 1, sensors: [], commands: [
    { id: "aim", label: "Aim", effect: { kind: "none" }, driveOwnership: "none", codeRefs: { java: "aim", python: "aim", cpp: "aim" } },
  ] } }, true);
  useProjectStore.setState(useProjectStore.getInitialState(), true);
  useAutoEditorStore.setState(useAutoEditorStore.getInitialState(), true);
  usePoseStore.setState({ poses: {} });
  useProjectStore.setState({ paths: {
    one: path("one", [[2, 2], [6, 2]], [{ id: "e1", name: "Intake", phase: "during" }]),
    two: path("two", [[6, 2], [10, 2]]),
  } });
  const auto = useProjectStore.getState().newAuto("Events");
  useProjectStore.getState().updateAuto(auto.id, { root: { id: "root", kind: "group", type: "sequence", children: [
    { id: "d1", kind: "composer", composerId: "one" },
    { id: "d2", kind: "composer", composerId: "two", commands: [{ id: "r1", phase: "at", commandId: "aim", at: { kind: "progress", fraction: 0.5 }, leg: "two-1" }] },
  ] } });
  useAutoEditorStore.getState().loadAuto(auto.id);
  useAutoEditorStore.getState().setPlan("one", plan([[2, 2], [4, 2], [6, 2]]));
  useAutoEditorStore.getState().setPlan("two", plan([[6, 2], [8, 2], [10, 2]]));
  vi.mocked(drawEventMarks).mockClear();
});

afterEach(() => { cleanup(); vi.restoreAllMocks(); vi.unstubAllGlobals(); });

test("marks each drive's path commands and its step's own commands, with chips only for the selected step", () => {
  render(<AutoCanvas />); drawFrame();
  // with nothing selected, ticks alone: Intake, during the leg, is a tick at its start.
  expect(marks().map((m) => [m.label, m.owner, m.band != null, m.chip != null])).toEqual([
    ["Intake", "d1", false, false], ["Aim", "d2", false, false],
  ]);
  act(() => useAutoEditorStore.getState().selectNode("d2")); drawFrame();
  expect(marks().map((m) => [m.label, m.band != null, m.chip != null])).toEqual([["Intake", false, false], ["Aim", false, true]]);
  // the step's own command is edged in its step's color.
  expect(marks()[1].accent).toBe(STEP_PALETTE[1]);
  act(() => useAutoEditorStore.getState().selectNode("d1")); drawFrame();
  // a selected step's routes draw last, so its marks come after the rest.
  const byLabel = (label: string) => marks().find((m) => m.label === label)!;
  expect([byLabel("Intake").band != null, byLabel("Intake").chip != null]).toEqual([true, true]);
  expect([byLabel("Aim").band != null, byLabel("Aim").chip != null]).toEqual([false, false]);
  // the step's own at command sits halfway along its leg.
  const t = vi.mocked(drawFieldBackdrop).mock.lastCall![1];
  expect(byLabel("Aim").x).toBeCloseTo(t.fieldToPx(8, 2)[0], 6);
});

test("opens a step's own command in its Drive commands when its chip is pressed", () => {
  render(<AutoCanvas />); drawFrame();
  act(() => useAutoEditorStore.getState().selectNode("d2")); drawFrame();
  const chip = marks()[1].chip!;
  fireEvent.click(screen.getByTestId("auto-canvas"), { clientX: (chip.x0 + chip.x1) / 2, clientY: (chip.y0 + chip.y1) / 2 });
  expect(useAutoEditorStore.getState().selectedRunCommandId).toBe("r1");
});

test("whole-run commands mark the connecting drive at their scheduled start", () => {
  const state = useAutoEditorStore.getState();
  const root = { ...state.auto!.root, children: state.auto!.root.children.map((node) => node.id === "d2"
    ? { ...node, commands: [{ id: "r1", phase: "before" as const, commandId: "aim" }] } : node) };
  useAutoEditorStore.setState({ auto: { ...state.auto!, root } });
  useProjectStore.setState({ paths: { ...useProjectStore.getState().paths, two: path("two", [[8, 2], [10, 2]]) } });
  state.setPlan("two", plan([[8, 2], [9, 2], [10, 2]]));
  state.setConnections([{ nodeId: "d2", routeNodeId: "d2", composerId: "two", toName: "Two",
    from: { xM: 6, yM: 2, headingRad: 0 }, to: { xM: 8, yM: 2, headingRad: 0 }, fromName: "One", distanceM: 2, headingRad: 0 }]);
  state.setPlan(connectorKey("d2"), plan([[6, 2], [8, 2]]));
  render(<AutoCanvas />); drawFrame();
  const mark = marks().find((item) => item.keys.includes("run:r1"))!;
  const t = vi.mocked(drawFieldBackdrop).mock.lastCall![1];
  expect(mark.x).toBeCloseTo(t.fieldToPx(6, 2)[0], 6);
  expect(useAutoEditorStore.getState().timeline.commands.find((command) => command.id === "r1")!.startS).toBe(2);
  act(() => state.selectNode("d2")); drawFrame();
  const chip = marks().find((item) => item.keys.includes("run:r1"))!.chip!;
  fireEvent.click(screen.getByTestId("auto-canvas"), { clientX: (chip.x0 + chip.x1) / 2, clientY: (chip.y0 + chip.y1) / 2 });
  expect(useAutoEditorStore.getState().selectedRunCommandId).toBe("r1");
});

test("a drive-to step's target shows where no leg is planned, and a drag moves it as one undo step", () => {
  act(() => { useAutoEditorStore.getState().insertStep({ kind: "to", id: "t", x: 12, y: 5 }, null); });
  render(<AutoCanvas />); drawFrame();
  const t = vi.mocked(drawFieldBackdrop).mock.lastCall![1];
  const canvas = screen.getByTestId("auto-canvas");
  const pointer = (type: string, x: number, y: number) => {
    const [clientX, clientY] = t.fieldToPx(x, y);
    fireEvent(canvas, new MouseEvent(type, { clientX, clientY, bubbles: true }));
  };
  const target = () => useAutoEditorStore.getState().auto!.root.children.find((node) => node.id === "t");
  const past = useAutoEditorStore.getState().past.length;
  // the target answers the pointer where it is drawn: over it the canvas offers a drag.
  pointer("pointermove", 12, 5);
  expect(canvas.style.cursor).toBe("grab");
  expect(useAutoEditorStore.getState().hoverNodeId).toBe("t");
  pointer("pointerdown", 12, 5);
  expect(useAutoEditorStore.getState().selectedNodeId).toBe("t");
  pointer("pointermove", 12.5, 5.5);
  pointer("pointermove", 13, 6);
  pointer("pointerup", 13, 6);
  expect(target()).toMatchObject({ kind: "to", x: expect.closeTo(13, 2), y: expect.closeTo(6, 2) });
  expect(useAutoEditorStore.getState().past.length).toBe(past + 1);
  // a target past the field's edge stays on the field.
  drawFrame();
  pointer("pointerdown", 13, 6);
  pointer("pointermove", 40, 6);
  pointer("pointerup", 40, 6);
  expect(target()).toMatchObject({ x: expect.closeTo(16, 2), y: expect.closeTo(6, 2) });
  // while the code does not parse, the target holds still.
  act(() => useAutoEditorStore.getState().setCodeBlocked(true));
  drawFrame();
  pointer("pointerdown", 16, 6);
  pointer("pointermove", 10, 3);
  pointer("pointerup", 10, 3);
  expect(target()).toMatchObject({ x: expect.closeTo(16, 2), y: expect.closeTo(6, 2) });
});

/** the pointer, placed by field position, as the drive-to tests move it. */
function fieldPointer() {
  const t = vi.mocked(drawFieldBackdrop).mock.lastCall![1];
  const canvas = screen.getByTestId("auto-canvas");
  const at = (type: string, clientX: number, clientY: number, more: MouseEventInit = {}) =>
    fireEvent(canvas, new MouseEvent(type, { clientX, clientY, bubbles: true, ...more }));
  return {
    t, canvas, at,
    field: (type: string, x: number, y: number, more: MouseEventInit = {}) => at(type, ...t.fieldToPx(x, y), more),
  };
}
const toNode = (id: string) => useAutoEditorStore.getState().auto!.root.children.find((node) => node.id === id) as ToNode;
/** the middle of the rotation arc of a target at (x, y) facing `headingRad`, in px. */
const arcAt = (t: FieldTransform, x: number, y: number, headingRad: number): [number, number] => {
  const arc = rotationHandle({ x, y, headingRad }, robotArtParse(useRobotStore.getState().config), t, 1);
  return [arc.x + arc.radius * Math.cos(arc.angle), arc.y + arc.radius * Math.sin(arc.angle)];
};

test("a drag of a target linked to a saved waypoint moves the waypoint, and everything else on it", () => {
  usePoseStore.setState({ poses: { hub: { id: "hub", name: "Hub", kind: "waypoint", x: 12, y: 5, headingRad: 0, createdAt: 1, updatedAt: 1 } } });
  useProjectStore.setState({ paths: { ...useProjectStore.getState().paths,
    score: { ...path("score", [[9, 6], [12, 5]]), waypoints: [{ id: "s0", x: 9, y: 6, heading: "any" }, { id: "s1", x: 12, y: 5, heading: { fixedRad: 0 }, poseId: "hub" }] } } });
  const other = useProjectStore.getState().newAuto("Other");
  useProjectStore.getState().updateAuto(other.id, { root: { id: "root", kind: "group", type: "sequence", children: [
    { kind: "to", id: "o", x: 12, y: 5, headingRad: 0, poseId: "hub" }] } });
  act(() => { useAutoEditorStore.getState().insertStep({ kind: "to", id: "t", x: 12, y: 5, headingRad: 0, poseId: "hub" }, null); });
  render(<AutoCanvas />); drawFrame();
  const pointer = fieldPointer();
  const past = useAutoEditorStore.getState().past.length;
  pointer.field("pointerdown", 12, 5);
  pointer.field("pointermove", 12.5, 5.5);
  pointer.field("pointermove", 13, 6);
  pointer.field("pointerup", 13, 6);
  expect(usePoseStore.getState().poses.hub).toMatchObject({ x: expect.closeTo(13, 2), y: expect.closeTo(6, 2), headingRad: 0 });
  expect(toNode("t")).toMatchObject({ x: expect.closeTo(13, 2), y: expect.closeTo(6, 2), poseId: "hub" });
  expect(useProjectStore.getState().paths.score.waypoints[1]).toMatchObject({ x: expect.closeTo(13, 2), y: expect.closeTo(6, 2), poseId: "hub" });
  expect(useProjectStore.getState().autos[other.id].root.children[0]).toMatchObject({ x: expect.closeTo(13, 2), y: expect.closeTo(6, 2) });
  // the whole drag is one undo step, and undo puts the waypoint back with the step.
  expect(useAutoEditorStore.getState().past.length).toBe(past + 1);
  act(() => useAutoEditorStore.getState().undo());
  expect(usePoseStore.getState().poses.hub).toMatchObject({ x: 12, y: 5 });
  expect(toNode("t")).toMatchObject({ x: 12, y: 5 });
});

test("the selected target's arc turns its heading, a linked one's its waypoint's, and Escape puts the heading back", () => {
  usePoseStore.setState({ poses: { hub: { id: "hub", name: "Hub", kind: "waypoint", x: 12, y: 2, headingRad: 0, createdAt: 1, updatedAt: 1 } } });
  act(() => {
    useAutoEditorStore.getState().insertStep({ kind: "to", id: "t", x: 12, y: 5, headingRad: 0 }, null);
    useAutoEditorStore.getState().insertStep({ kind: "to", id: "l", x: 12, y: 2, headingRad: 0, poseId: "hub" }, null);
    useAutoEditorStore.getState().selectNode("t");
  });
  render(<AutoCanvas />); drawFrame();
  const pointer = fieldPointer();
  const past = useAutoEditorStore.getState().past.length;
  const [ax, ay] = arcAt(pointer.t, 12, 5, 0);
  pointer.at("pointermove", ax, ay);
  expect(pointer.canvas.style.cursor).toBe("grab");
  expect(pointer.canvas.title).toContain("Drag to rotate");
  pointer.at("pointerdown", ax, ay);
  // a quarter turn counterclockwise: the pointer goes from ahead of the target to its left.
  pointer.field("pointermove", 12.9, 5.9);
  pointer.field("pointermove", 12, 6.2);
  pointer.field("pointerup", 12, 6.2);
  expect(toNode("t").headingRad).toBeCloseTo(Math.PI / 2, 2);
  expect(useAutoEditorStore.getState().past.length).toBe(past + 1);
  // the click that ends the drag keeps the step selected, though it lands off the step.
  fireEvent.click(pointer.canvas, { clientX: pointer.t.fieldToPx(12, 6.2)[0], clientY: pointer.t.fieldToPx(12, 6.2)[1] });
  expect(useAutoEditorStore.getState().selectedNodeId).toBe("t");
  // Shift snaps to 15 degrees, stored to the four decimals a heading keeps.
  drawFrame();
  const [bx, by] = arcAt(pointer.t, 12, 5, toNode("t").headingRad!);
  pointer.at("pointerdown", bx, by);
  pointer.field("pointermove", 11.2, 5.9, { shiftKey: true });
  pointer.field("pointerup", 11.2, 5.9, { shiftKey: true });
  expect(toNode("t").headingRad! / (Math.PI / 12)).toBeCloseTo(Math.round(toNode("t").headingRad! / (Math.PI / 12)), 3);
  // Escape while the arc is held puts the heading back.
  const before = toNode("t").headingRad!;
  drawFrame();
  const [cx, cy] = arcAt(pointer.t, 12, 5, before);
  pointer.at("pointerdown", cx, cy);
  pointer.field("pointermove", 12.9, 4.1);
  expect(toNode("t").headingRad).not.toBeCloseTo(before, 3);
  fireEvent.keyDown(window, { key: "Escape" });
  expect(toNode("t").headingRad).toBeCloseTo(before, 6);
  pointer.field("pointerup", 12.9, 4.1);
  // a linked target's arc turns the saved waypoint.
  act(() => useAutoEditorStore.getState().selectNode("l")); drawFrame();
  const [lx, ly] = arcAt(pointer.t, 12, 2, 0);
  pointer.at("pointerdown", lx, ly);
  pointer.field("pointermove", 12.9, 2.9);
  pointer.field("pointermove", 12, 3.2);
  pointer.field("pointerup", 12, 3.2);
  expect(usePoseStore.getState().poses.hub.headingRad).toBeCloseTo(Math.PI / 2, 2);
  expect(toNode("l")).toMatchObject({ headingRad: expect.closeTo(Math.PI / 2, 2), poseId: "hub" });
});

test("the selected target's bias handle sets the bias, faint until a drag starts one, and a double-click clears it", () => {
  act(() => {
    useAutoEditorStore.getState().insertStep({ kind: "to", id: "t", x: 12, y: 5, headingRad: 0 }, null);
    useAutoEditorStore.getState().selectNode("t");
    // the leg the preview drives to the target, from where the path before leaves the robot.
    useAutoEditorStore.getState().setToPaths(new Map([[toPathId("t"), { ...path(toPathId("t"), [[10, 2], [12, 5]]),
      waypoints: [{ id: "start", x: 10, y: 2, heading: { fixedRad: 0 } }, { id: "target", x: 12, y: 5, heading: { fixedRad: 0 } }] }]]));
  });
  render(<AutoCanvas />); drawFrame();
  const pointer = fieldPointer();
  // with no bias set the handle sits where the leg already arrives: back along the chord from the start.
  const ghost = defaultBias([{ x: 10, y: 2 }, { x: 12, y: 5 }], 1);
  const tip = biasHandles({ x: 12, y: 5 }, ghost).behind;
  pointer.field("pointermove", tip.x, tip.y);
  expect(pointer.canvas.title).toContain("Drag to add");
  // a press that does not move stores nothing.
  pointer.field("pointerdown", tip.x, tip.y);
  pointer.field("pointerup", tip.x, tip.y);
  expect(toNode("t").bias).toBeUndefined();
  const past = useAutoEditorStore.getState().past.length;
  pointer.field("pointerdown", tip.x, tip.y);
  pointer.field("pointermove", 11.5, 5);
  pointer.field("pointermove", 11, 5);
  pointer.field("pointerup", 11, 5);
  // the arriving end sits against the direction: a handle one meter behind the target on x arrives heading +x.
  expect(toNode("t").bias).toEqual({ dirRad: expect.closeTo(0, 2), reachM: expect.closeTo(1, 2) });
  expect(useAutoEditorStore.getState().past.length).toBe(past + 1);
  expect(useAutoEditorStore.getState().selectedNodeId).toBe("t");
  // Escape while the handle is held puts the bias back.
  act(() => useAutoEditorStore.getState().setToPaths(new Map([[toPathId("t"), { ...path(toPathId("t"), [[10, 2], [12, 5]]),
    waypoints: [{ id: "start", x: 10, y: 2, heading: { fixedRad: 0 } }, { id: "target", x: 12, y: 5, heading: { fixedRad: 0 }, bias: toNode("t").bias }] }]])));
  drawFrame();
  pointer.field("pointerdown", 11, 5);
  pointer.field("pointermove", 12, 4);
  expect(toNode("t").bias!.dirRad).toBeCloseTo(Math.PI / 2, 2);
  fireEvent.keyDown(window, { key: "Escape" });
  expect(toNode("t").bias).toEqual({ dirRad: expect.closeTo(0, 2), reachM: expect.closeTo(1, 2) });
  pointer.field("pointerup", 12, 4);
  drawFrame();
  pointer.field("pointermove", 11, 5);
  expect(pointer.canvas.title).toContain("Double-click clears");
  pointer.field("dblclick", 11, 5);
  expect(toNode("t").bias).toBeUndefined();
});

test("a target shows no handles until its step is selected, and none while the code holds edits", () => {
  act(() => { useAutoEditorStore.getState().insertStep({ kind: "to", id: "t", x: 12, y: 5, headingRad: 0 }, null); });
  render(<AutoCanvas />); drawFrame();
  const pointer = fieldPointer();
  const [ax, ay] = arcAt(pointer.t, 12, 5, 0);
  act(() => useAutoEditorStore.getState().selectNode(null)); drawFrame();
  pointer.at("pointermove", ax, ay);
  expect(pointer.canvas.title).toBe("");
  act(() => useAutoEditorStore.getState().selectNode("t")); drawFrame();
  pointer.at("pointermove", ax, ay);
  expect(pointer.canvas.title).toContain("Drag to rotate");
  act(() => useAutoEditorStore.getState().setCodeBlocked(true)); drawFrame();
  pointer.at("pointerdown", ax, ay);
  pointer.field("pointermove", 12, 6.2);
  pointer.field("pointerup", 12, 6.2);
  expect(toNode("t").headingRad).toBe(0);
});
