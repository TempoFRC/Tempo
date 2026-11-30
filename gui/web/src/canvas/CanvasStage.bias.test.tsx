import { act, cleanup, fireEvent, render, screen } from "@testing-library/react";
import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";
import { CanvasStage } from "./CanvasStage";
import { drawBiasHandles } from "./input/biasHandle";
import { drawRouteLine } from "./path/routeArt";
import { currentEditorPlanStamp } from "../features/paths/pathEditorStore";
import { toPlanResult } from "../planner/types";
import { useRobotStore } from "../features/robot/robotStore";
import type { FieldTransform } from "./view/transform";
import { useEditorStore, type Waypoint } from "../features/paths/pathEditorStore";
import { useProjectStore, type PathProject } from "../workspace/projectStore";
import { useSettingsStore } from "../features/settings/settingsStore";
import { usePackStore } from "../features/packs/packStore";

vi.mock("./field/fieldRender", () => ({ drawFieldBackdrop: vi.fn() }));
vi.mock("./input/biasHandle", async (original) => {
  const actual = await original<typeof import("./input/biasHandle")>();
  return { ...actual, drawBiasHandles: vi.fn() };
});
vi.mock("./path/routeArt", async (original) => {
  const actual = await original<typeof import("./path/routeArt")>();
  return { ...actual, drawRouteLine: vi.fn() };
});

const frames = new Map<number, FrameRequestCallback>();
let nextFrame = 0;
const frame = () => act(() => { const pending = [...frames.values()]; frames.clear(); pending.forEach((f) => f(16)); });
const state = () => useEditorStore.getState();
/** the path-frame transform the handles were last drawn with, and whether they were labelled. */
const drawn = () => {
  const call = vi.mocked(drawBiasHandles).mock.lastCall;
  return call ? { t: call[3] as FieldTransform, w: call[1], bias: call[2], active: call[7], ghost: call[8] ?? false, ends: call[9] ?? "both",
    use: call[10] ?? null } : null;
};
/** a pointer event at path-frame point (x, y). */
const at = (type: string, x: number, y: number, init: MouseEventInit = {}) => {
  const [px, py] = drawn()!.t.fieldToPx(x, y);
  fireEvent(screen.getByTestId("field-canvas"), new MouseEvent(type, { bubbles: true, clientX: px, clientY: py, ...init }));
};

const path = (origin: "blue" | "red", waypoints: Waypoint[]): PathProject => ({
  id: "p", name: "P", origin, createdAt: 0, updatedAt: 0, fieldLen: 16, fieldWid: 8, maxV: 4, maxA: 3, maxC: 8, waypoints,
});
const route: Waypoint[] = [
  { id: "a", x: 2, y: 4, heading: { fixedRad: 0 } },
  { id: "b", x: 8, y: 4, heading: "any", bias: { dirRad: 0, reachM: 2 } },
  { id: "c", x: 14, y: 6, heading: "any" },
];
const load = (origin: "blue" | "red" = "blue", waypoints = route) => {
  useProjectStore.setState({ ...useProjectStore.getInitialState(), paths: { p: path(origin, structuredClone(waypoints)) } }, true);
  state().loadProject(path(origin, structuredClone(waypoints)));
};

beforeEach(() => {
  frames.clear(); nextFrame = 0;
  vi.stubGlobal("requestAnimationFrame", (callback: FrameRequestCallback) => { frames.set(++nextFrame, callback); return nextFrame; });
  vi.stubGlobal("cancelAnimationFrame", (id: number) => frames.delete(id));
  vi.spyOn(HTMLCanvasElement.prototype, "getBoundingClientRect").mockReturnValue(new DOMRect(0, 0, 800, 600));
  vi.spyOn(window, "devicePixelRatio", "get").mockReturnValue(1);
  useEditorStore.setState(useEditorStore.getInitialState(), true);
  useSettingsStore.setState(useSettingsStore.getInitialState(), true);
  usePackStore.setState(usePackStore.getInitialState(), true);
  vi.mocked(drawBiasHandles).mockClear();
  vi.mocked(drawRouteLine).mockClear();
});
afterEach(() => { cleanup(); vi.restoreAllMocks(); vi.unstubAllGlobals(); });

describe("bias handles", () => {
  it("show only for the selected waypoint, faint where it has no bias", () => {
    load();
    render(<CanvasStage />); frame();
    expect(drawn()).toBeNull();
    act(() => state().select(2)); frame();
    expect(drawn()).toMatchObject({ w: { x: 14, y: 6 }, ghost: true, active: false });
    expect(drawn()!.bias.dirRad).toBeCloseTo(Math.atan2(2, 6), 3);
    act(() => state().select(1)); frame();
    expect(drawn()).toMatchObject({ w: { x: 8, y: 4 }, bias: { dirRad: 0, reachM: 2 }, ghost: false, active: false });
    vi.mocked(drawBiasHandles).mockClear();
    act(() => { state().select(null); }); frame();
    expect(drawn()).toBeNull();
    act(() => { state().select(1); state().toggleMulti(2); }); frame();
    expect(drawn()).toBeNull();
  });

  it("show only the leaving handle on the start and only the arriving one on the last waypoint", () => {
    load("blue", [{ ...route[0], bias: { dirRad: 0, reachM: 2 } }, ...route.slice(1)]);
    render(<CanvasStage />); frame();
    act(() => state().select(0)); frame();
    expect(drawn()).toMatchObject({ w: { x: 2, y: 4 }, bias: { dirRad: 0, reachM: 2 }, ghost: false, ends: "ahead" });
    act(() => state().select(1)); frame();
    expect(drawn()!.ends).toBe("both");
    act(() => state().select(2)); frame();
    expect(drawn()).toMatchObject({ w: { x: 14, y: 6 }, ghost: true, ends: "behind" });
  });

  it("the start's handle sets the start bias; a press where a back handle would be is a press on the field", () => {
    load("blue", [{ ...route[0], bias: { dirRad: 0, reachM: 2 } }, ...route.slice(1)]);
    render(<CanvasStage />); frame();
    act(() => state().select(0)); frame();
    at("pointerdown", 0, 4);
    at("pointermove", 0, 6);
    at("pointerup", 0, 6);
    expect(state().waypoints[0].bias).toEqual({ dirRad: 0, reachM: 2 });
    // the field under it takes the press, as anywhere off a handle: it adds a waypoint after the selected start
    expect(state().waypoints.map((w) => [w.x, w.y])).toEqual([[route[0].x, route[0].y], [0, 6], ...route.slice(1).map((w) => [w.x, w.y])]);
    act(() => state().select(0)); frame();
    at("pointerdown", 4, 4);
    at("pointermove", 2, 6);
    at("pointerup", 2, 6);
    const w = state().waypoints[0];
    expect([w.x, w.y]).toEqual([2, 4]);
    expect(w.bias!.dirRad).toBeCloseTo(Math.PI / 2, 4);
    expect(w.bias!.reachM).toBeCloseTo(2, 3);
  });

  it("a differential drive's start handle stays on the start heading", () => {
    useRobotStore.setState((s) => ({ config: { ...s.config, drivetrainType: "differential" } }));
    try {
      load("blue", [{ ...route[0], bias: { dirRad: 0, reachM: 2 } }, ...route.slice(1)]);
      render(<CanvasStage />); frame();
      act(() => state().select(0)); frame();
      at("pointerdown", 4, 4);
      at("pointermove", 3, 5);
      at("pointerup", 3, 5);
      expect(state().waypoints[0].bias!.dirRad).toBe(0);
      expect(state().waypoints[0].bias!.reachM).toBeCloseTo(1, 3);
    } finally {
      useRobotStore.setState(useRobotStore.getInitialState(), true);
    }
  });

  it("dragging the front handle sets direction and reach and leaves the waypoint in place, as one undo step", () => {
    load();
    render(<CanvasStage />); frame();
    act(() => state().select(1)); frame();
    const before = state().past.length;
    at("pointerdown", 10, 4);
    expect(state()._gesture).toBe(false);
    at("pointermove", 9, 5);
    expect(state()._gesture).toBe(true);
    at("pointermove", 9, 7);
    at("pointerup", 9, 7);
    const w = state().waypoints[1];
    expect([w.x, w.y]).toEqual([8, 4]);
    expect(w.bias!.dirRad).toBeCloseTo(Math.atan2(3, 1), 4);
    expect(w.bias!.reachM).toBeCloseTo(Math.hypot(1, 3), 3);
    expect(state().past.length).toBe(before + 1);
    act(() => state().undo());
    expect(state().waypoints[1].bias).toEqual({ dirRad: 0, reachM: 2 });
  });

  it("dragging the back handle mirrors the front one", () => {
    load();
    render(<CanvasStage />); frame();
    act(() => state().select(1)); frame();
    at("pointerdown", 6, 4);
    at("pointermove", 8, 1);
    at("pointerup", 8, 1);
    const w = state().waypoints[1];
    expect([w.x, w.y]).toEqual([8, 4]);
    // the back handle is opposite the direction: a pointer below the waypoint points it up.
    expect(w.bias!.dirRad).toBeCloseTo(Math.PI / 2, 4);
    expect(w.bias!.reachM).toBeCloseTo(3, 3);
  });

  it("Shift snaps the direction", () => {
    load();
    render(<CanvasStage />); frame();
    act(() => state().select(1)); frame();
    at("pointerdown", 10, 4);
    at("pointermove", 10, 4.3, { shiftKey: true });
    at("pointerup", 10, 4.3);
    expect(state().waypoints[1].bias!.dirRad).toBeCloseTo(Math.PI / 12, 4);
  });

  it("Escape puts the bias back with no undo entry", () => {
    load();
    render(<CanvasStage />); frame();
    act(() => state().select(1)); frame();
    const before = state().past.length;
    at("pointerdown", 10, 4);
    at("pointermove", 9, 6);
    act(() => { window.dispatchEvent(new KeyboardEvent("keydown", { key: "Escape", bubbles: true })); });
    expect(state().waypoints[1].bias).toEqual({ dirRad: 0, reachM: 2 });
    expect(state().past.length).toBe(before);
    expect(state()._gesture).toBe(false);
  });

  it("a neighbouring waypoint nearer the pointer than the handle takes the press", () => {
    load("blue", [route[0], route[1], { ...route[2], x: 10.2, y: 4 }]);
    render(<CanvasStage />); frame();
    act(() => state().select(1)); frame();
    at("pointerdown", 10.15, 4);
    at("pointermove", 10.15, 5);
    at("pointerup", 10.15, 5);
    expect(state().waypoints[2]).toMatchObject({ y: 5 });
    expect(state().waypoints[1].bias).toEqual({ dirRad: 0, reachM: 2 });
  });

  it("the handle takes the press when it is nearer than a neighbouring waypoint", () => {
    load("blue", [route[0], route[1], { ...route[2], x: 10.2, y: 4 }]);
    render(<CanvasStage />); frame();
    act(() => state().select(1)); frame();
    at("pointerdown", 9.95, 4);
    at("pointermove", 8, 6);
    at("pointerup", 8, 6);
    expect(state().waypoints[2]).toMatchObject({ x: 10.2, y: 4 });
    // the handle keeps the 5 cm it sat from the pointer when pressed
    expect(state().waypoints[1].bias!.dirRad).toBeCloseTo(Math.atan2(2, 0.05), 4);
  });

  it("a waypoint exactly under the handle wins the tie", () => {
    load("blue", [route[0], route[1], { ...route[2], x: 10, y: 4 }]);
    render(<CanvasStage />); frame();
    act(() => state().select(1)); frame();
    at("pointerdown", 10, 4);
    at("pointermove", 10, 5);
    at("pointerup", 10, 5);
    expect(state().waypoints[2]).toMatchObject({ x: 10, y: 5 });
    expect(state().waypoints[1].bias).toEqual({ dirRad: 0, reachM: 2 });
  });

  it("a press on the waypoint itself still drags the waypoint", () => {
    load("blue", [route[0], { ...route[1], bias: { dirRad: 0, reachM: 0.05 } }, route[2]]);
    render(<CanvasStage />); frame();
    act(() => state().select(1)); frame();
    at("pointerdown", 8, 4);
    at("pointermove", 8, 5);
    at("pointerup", 8, 5);
    expect(state().waypoints[1]).toMatchObject({ x: 8, y: 5, bias: { dirRad: 0, reachM: 0.05 } });
  });

  it("a path shown for the other alliance stores the direction in its own frame", () => {
    load("red");
    render(<CanvasStage viewAlliance="blue" />); frame();
    act(() => state().select(1)); frame();
    // the drawn transform maps the path's own coordinates, so a press in them lands on the handle.
    const [hx, hy] = drawn()!.t.fieldToPx(10, 4);
    const [wx, wy] = drawn()!.t.fieldToPx(8, 4);
    expect(Math.sign(hx - wx)).toBe(-1);
    expect(hy).toBeCloseTo(wy, 6);
    at("pointerdown", 10, 4);
    at("pointermove", 8, 6);
    at("pointerup", 8, 6);
    expect(state().waypoints[1].bias!.dirRad).toBeCloseTo(Math.PI / 2, 4);
    expect(state().waypoints[1]).toMatchObject({ x: 8, y: 4 });
  });
});

describe("a bias the plan used less of", () => {
  const plan = (reaches: number[], reasons = reaches.map(() => "")) => ({
    ...toPlanResult(new Float64Array([0, 2, 4, 0, 1, 1, 8, 4, 0, 1, 2, 14, 6, 0, 1]), 5, new Float64Array([0, 1, 2])),
    biasReaches: reaches, biasReasons: reasons });
  /** a plan reporting by side: [arriving, leaving] a waypoint, start first. */
  const sided = (reaches: number[], reasons: string[]) => ({ ...plan(reaches.filter((_, i) => i % 2 === 1)), biasSideReaches: reaches, biasSideReasons: reasons });
  const canvas = () => screen.getByTestId("field-canvas");
  const hub = { usedM: 0.5, reason: "would hit the hub" };

  it("keeps its handles where they were set, marks the part the plan used, and names why on hover", () => {
    load();
    render(<CanvasStage />);
    act(() => { state().setPlan(plan([NaN, 0.5, NaN], ["", "would hit the hub", ""])); state().setPlanStamp(currentEditorPlanStamp()); state().select(1); }); frame();
    // a plan that reports one reach a waypoint marks both ends with it
    expect(drawn()).toMatchObject({ bias: { dirRad: 0, reachM: 2 }, use: { ahead: hub, behind: hub }, ghost: false, active: false });
    // over the dashed part, past the used half meter: the reason, as tooltip and label
    at("pointermove", 9.2, 4);
    expect(canvas().title).toBe("Shortened: would hit the hub");
    frame();
    expect(drawn()!.active).toBe(true);
    // the mirrored behind handle is marked the same way
    at("pointermove", 6.8, 4);
    expect(canvas().title).toBe("Shortened: would hit the hub");
    // over the grab dot at the stored tip: the reason, then what a drag does
    at("pointermove", 10, 4);
    expect(canvas().title).toMatch(/^Shortened: would hit the hub\. Drag to move the curve's control point/);
    // a press there takes the handle where it was set, and a drag sets the stored bias
    at("pointerdown", 10, 4);
    at("pointermove", 8, 5);
    at("pointerup", 8, 5);
    expect(state().waypoints[1].bias!.dirRad).toBeCloseTo(Math.PI / 2, 4);
    expect(state().waypoints[1].bias!.reachM).toBeCloseTo(1, 3);
  });

  it("marks each end by the leg on its side: a detour arriving never marks the leaving end", () => {
    load();
    render(<CanvasStage />);
    act(() => { state().setPlan(sided([NaN, NaN, 0.5, 2, NaN, NaN], ["", "", "would hit the trench right", "", "", ""]));
      state().setPlanStamp(currentEditorPlanStamp()); state().select(1); }); frame();
    expect(drawn()).toMatchObject({ bias: { reachM: 2 }, use: { ahead: null, behind: { usedM: 0.5, reason: "would hit the trench right" } } });
    at("pointermove", 6.8, 4);
    expect(canvas().title).toBe("Shortened: would hit the trench right");
    at("pointermove", 9.2, 4);
    expect(canvas().title).not.toMatch(/Shortened/);
    // over the leaving end's grab dot: what a drag does, with no reason
    at("pointermove", 10, 4);
    expect(canvas().title).toMatch(/^Drag to move the curve's control point/);
  });

  it("draws a dropped bias all dashed, named as not used", () => {
    load();
    render(<CanvasStage />);
    act(() => { state().setPlan(plan([NaN, 0, NaN], ["", "would loop back", ""])); state().setPlanStamp(currentEditorPlanStamp()); state().select(1); }); frame();
    expect(drawn()).toMatchObject({ bias: { reachM: 2 }, use: { ahead: { usedM: 0, reason: "would loop back" } } });
    at("pointermove", 8.6, 4);
    expect(canvas().title).toBe("Not used: would loop back");
  });

  it("while a handle is held, marks it from the latest plan, a plan behind the pointer, and never moves it", () => {
    load();
    render(<CanvasStage />);
    act(() => { state().setPlan(sided([NaN, NaN, 2, 2, NaN, NaN], ["", "", "", "", "", ""])); state().setPlanStamp(currentEditorPlanStamp()); state().select(1); }); frame();
    at("pointerdown", 10, 4);
    at("pointermove", 8, 6);
    frame();
    // the plan drawn is for where the handle was: a side it kept whole stays unmarked
    expect(drawn()).toMatchObject({ bias: { dirRad: expect.closeTo(Math.PI / 2, 3), reachM: expect.closeTo(2, 3) }, use: null });
    // a plan for an older pointer lands, the arriving leg cut to half a meter
    act(() => { state().setPlan(sided([NaN, NaN, 0.5, 2, NaN, NaN], ["", "", "would hit the hub", "", "", ""])); });
    frame();
    expect(drawn()).toMatchObject({ bias: { reachM: expect.closeTo(2, 3) }, use: { ahead: null, behind: hub } });
    // the pointer goes on in: no end is marked longer than the handle
    at("pointermove", 8, 4.3);
    frame();
    expect(drawn()).toMatchObject({ bias: { reachM: expect.closeTo(0.3, 3) }, use: { behind: { usedM: expect.closeTo(0.3, 3) } } });
    at("pointerup", 8, 4.3);
  });

  it("a faint handle pressed and not yet moved stays where the press found it", () => {
    load("blue", [route[0], { ...route[1], bias: undefined }, route[2]]);
    render(<CanvasStage />);
    // a plan that crosses waypoint 1 heading up and to the right
    const flat: number[] = [];
    for (let i = 0; i <= 8; i++) flat.push(i, 6 + 0.5 * i, 2 + 0.5 * i, 0, 1);
    act(() => { state().setPlan(toPlanResult(new Float64Array(flat), 5, new Float64Array([0, 4, 8]))); state().setPlanStamp(currentEditorPlanStamp());
      state().select(1); }); frame();
    const before = drawn()!.bias;
    expect(before.dirRad).toBeCloseTo(Math.PI / 4, 6);
    const tip = { x: 8 + before.reachM * Math.cos(before.dirRad), y: 4 + before.reachM * Math.sin(before.dirRad) };
    at("pointerdown", tip.x, tip.y);
    frame();
    expect(drawn()!.bias).toEqual(before);
    at("pointerup", tip.x, tip.y);
  });

  it("marks nothing where the plan kept it whole or is stale", () => {
    load();
    render(<CanvasStage />);
    act(() => { state().setPlan(plan([NaN, 2, NaN])); state().setPlanStamp(currentEditorPlanStamp()); state().select(1); }); frame();
    expect(drawn()).toMatchObject({ bias: { reachM: 2 }, use: null });
    act(() => { state().setPlan(plan([NaN, 0.5, NaN])); state().setPlanStamp("older"); }); frame();
    expect(drawn()).toMatchObject({ bias: { reachM: 2 }, use: null });
  });
});

describe("faint bias handles", () => {
  const plain: Waypoint[] = [
    { id: "a", x: 2, y: 4, heading: { fixedRad: 0 } },
    { id: "b", x: 8, y: 4, heading: "any" },
    { id: "c", x: 14, y: 4, heading: "any" },
  ];

  it("sit where the core puts the curve's control point with no bias, and are not stored", () => {
    load("blue", plain);
    render(<CanvasStage />); frame();
    act(() => state().select(1)); frame();
    // the automatic tangent is half the 12 m chord through the neighbors, cut to the 6 m chord; a third of it is 2 m
    expect(drawn()).toMatchObject({ w: { x: 8, y: 4 }, bias: { dirRad: 0, reachM: 2 }, ghost: true });
    expect(state().waypoints[1].bias).toBeUndefined();
  });

  it("follow the drawn plan's direction where the plan is current, and the automatic one where it is stale", () => {
    load("blue", plain);
    render(<CanvasStage />); frame();
    // a plan that crosses waypoint 1 heading up and to the right
    const flat: number[] = [];
    for (let i = 0; i <= 20; i++) flat.push(i * 0.1, 2 + 0.6 * i, 4 + (i - 10) * 0.1 * (i <= 10 ? 1 : 1), 0, 1);
    const plan = toPlanResult(new Float64Array(flat), 5, new Float64Array([0, 1, 2]));
    act(() => { state().setPlan(plan); state().setPlanStamp(currentEditorPlanStamp()); state().select(1); }); frame();
    expect(drawn()!.bias.dirRad).toBeCloseTo(Math.atan2(0.1, 0.6), 6);
    act(() => state().setPlanStamp("older")); frame();
    expect(drawn()!.bias.dirRad).toBeCloseTo(0, 12);
  });

  it("dragging one adds the bias, as one undo step", () => {
    load("blue", plain);
    render(<CanvasStage />); frame();
    act(() => state().select(1)); frame();
    const before = state().past.length;
    at("pointerdown", 10, 4);
    at("pointermove", 8, 6);
    at("pointerup", 8, 6);
    const w = state().waypoints[1];
    expect([w.x, w.y]).toEqual([8, 4]);
    expect(w.bias!.dirRad).toBeCloseTo(Math.PI / 2, 4);
    expect(w.bias!.reachM).toBeCloseTo(2, 3);
    expect(state().past.length).toBe(before + 1);
    frame();
    expect(drawn()!.ghost).toBe(false);
    act(() => state().undo());
    expect(state().waypoints[1].bias).toBeUndefined();
  });

  it("a press that does not move adds no bias and no undo step", () => {
    load("blue", plain);
    render(<CanvasStage />); frame();
    act(() => state().select(1)); frame();
    const before = state().past.length;
    at("pointerdown", 6, 4);
    at("pointerup", 6, 4);
    expect(state().waypoints[1].bias).toBeUndefined();
    expect(state().waypoints).toHaveLength(3);
    expect(state().past.length).toBe(before);
  });

  it("show on the start waypoint along the chord to the next", () => {
    load("blue", plain);
    render(<CanvasStage />); frame();
    act(() => state().select(0)); frame();
    expect(drawn()).toMatchObject({ w: { x: 2, y: 4 }, bias: { dirRad: 0, reachM: 2 }, ghost: true, ends: "ahead" });
  });
});

describe("the field during a drag", () => {
  /** a plan along x from (2, 4), a sample a meter, stamped with a time at each of `waypoints`' x. */
  const planAlong = (waypoints: Waypoint[]) => {
    const flat: number[] = [];
    for (let i = 0; i <= 12; i++) flat.push(i, 2 + i, 4, 0, 1);
    return toPlanResult(new Float64Array(flat), 5, new Float64Array(waypoints.map((w) => w.x - 2)));
  };
  const lines = () => vi.mocked(drawRouteLine).mock.calls.map((call) => call[2]);

  it("draws the whole real plan while a handle is dragged, the latest one until the next lands", () => {
    load();
    render(<CanvasStage />);
    act(() => { state().setPlan(planAlong(route)); state().setPlanStamp(currentEditorPlanStamp()); state().select(1); }); frame();
    at("pointerdown", 10, 4);
    vi.mocked(drawRouteLine).mockClear();
    at("pointermove", 8, 6);
    frame();
    // the plan behind the pointer stays drawn whole: nothing is left out or drawn over it
    expect(lines().length).toBeGreaterThan(0);
    expect(lines().every((count) => count === 13)).toBe(true);
    act(() => { state().setPlan(planAlong(route)); state().setPlanStamp(currentEditorPlanStamp()); });
    vi.mocked(drawRouteLine).mockClear();
    frame();
    expect(lines()).toEqual([13]);
    // letting go draws the same plan, whole
    vi.mocked(drawRouteLine).mockClear();
    at("pointerup", 8, 6);
    frame();
    expect(lines().every((count) => count === 13)).toBe(true);
  });

  it("a dragged waypoint's faint handles ignore plans landing mid-drag", () => {
    const plain: Waypoint[] = [route[0], { ...route[1], bias: undefined }, route[2]];
    load("blue", plain);
    render(<CanvasStage />);
    act(() => state().select(1)); frame();
    at("pointerdown", 8, 4);
    at("pointermove", 8, 4.5);
    frame();
    const before = drawn()!.bias;
    // a plan that crosses the waypoint heading straight up lands for the current inputs
    const flat = [0, 2, 4, 0, 1, 1, 8, 3.5, 0, 1, 2, 8, 5.5, 0, 1, 3, 14, 6, 0, 1];
    act(() => { state().setPlan(toPlanResult(new Float64Array(flat), 5, new Float64Array([0, 1.5, 3]))); state().setPlanStamp(currentEditorPlanStamp()); });
    frame();
    expect(drawn()!.bias).toEqual(before);
    at("pointerup", 8, 4.5);
  });
});

describe("double-clicking a bias handle", () => {
  it("clears the bias as one undo step, and the handles go faint", () => {
    load();
    render(<CanvasStage />); frame();
    act(() => state().select(1)); frame();
    const before = state().past.length;
    for (const type of ["pointerdown", "pointerup", "pointerdown", "pointerup", "dblclick"]) at(type, 10, 4);
    expect(state().waypoints[1].bias).toBeUndefined();
    expect(state().waypoints[1]).toMatchObject({ x: 8, y: 4 });
    expect(state().waypoints).toHaveLength(3);
    expect(state().past.length).toBe(before + 1);
    frame();
    expect(drawn()!.ghost).toBe(true);
    act(() => state().undo());
    expect(state().waypoints[1].bias).toEqual({ dirRad: 0, reachM: 2 });
  });

  it("clears it from the back handle too", () => {
    load();
    render(<CanvasStage />); frame();
    act(() => state().select(1)); frame();
    at("dblclick", 6, 4);
    expect(state().waypoints[1].bias).toBeUndefined();
  });

  it("does nothing on a faint handle, and a double-click away from the handles keeps the bias", () => {
    load();
    render(<CanvasStage />); frame();
    act(() => state().select(1)); frame();
    at("dblclick", 8, 7);
    expect(state().waypoints[1].bias).toEqual({ dirRad: 0, reachM: 2 });
    act(() => state().select(2)); frame();
    const before = state().past.length;
    const ghost = drawn()!;
    const end = { x: ghost.w.x + ghost.bias.reachM * Math.cos(ghost.bias.dirRad), y: ghost.w.y + ghost.bias.reachM * Math.sin(ghost.bias.dirRad) };
    at("dblclick", end.x, end.y);
    expect(state().waypoints[2].bias).toBeUndefined();
    expect(state().past.length).toBe(before);
  });
});
