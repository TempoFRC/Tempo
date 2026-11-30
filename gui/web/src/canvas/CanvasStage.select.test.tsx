import { act, cleanup, fireEvent, render, screen } from "@testing-library/react";
import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";
import { CanvasStage } from "./CanvasStage";
import { drawFieldBackdrop } from "./field/fieldRender";
import { drawEventMarks } from "./path/routeEventArt";
import type { FieldTransform } from "./view/transform";
import { selectPathItem, useEditorStore, type Waypoint } from "../features/paths/pathEditorStore";
import { DEFAULT_ROBOT, useRobotStore } from "../features/robot/robotStore";
import { useProjectStore } from "../workspace/projectStore";
import { useSettingsStore } from "../features/settings/settingsStore";
import { usePackStore } from "../features/packs/packStore";

vi.mock("./field/fieldRender", () => ({ drawFieldBackdrop: vi.fn() }));
vi.mock("./robot/robotArt", async (original) => ({ ...await original<typeof import("./robot/robotArt")>(), draw: vi.fn() }));
vi.mock("./path/routeEventArt", async (original) => {
  const actual = await original<typeof import("./path/routeEventArt")>();
  return { ...actual, drawEventMarks: vi.fn(actual.drawEventMarks) };
});

const frames = new Map<number, FrameRequestCallback>();
let nextFrame = 0;
const state = () => useEditorStore.getState();
const frame = () => act(() => { const pending = [...frames.values()]; frames.clear(); pending.forEach((f) => f(16)); });
const field = (): FieldTransform => vi.mocked(drawFieldBackdrop).mock.lastCall![1] as FieldTransform;
const drawn = () => vi.mocked(drawEventMarks).mock.lastCall!;
const marks = () => drawn()[1];
const mark = (key: string) => marks().find((m) => m.keys.includes(key))!;
const canvas = () => screen.getByTestId("field-canvas");
const firePx = (type: string, px: number, py: number) => fireEvent(canvas(), new MouseEvent(type, { bubbles: true, clientX: px, clientY: py }));
const at = (type: string, x: number, y: number) => firePx(type, ...field().fieldToPx(x, y));
/** a click with no drag at device pixel (px, py). */
const clickPx = (px: number, py: number) => { firePx("pointerdown", px, py); firePx("pointerup", px, py); frame(); };
const click = (x: number, y: number) => clickPx(...field().fieldToPx(x, y));
const hoverPx = (px: number, py: number) => { firePx("pointermove", px, py); frame(); };

// two legs along y = 4, (2, 4) -> (8, 4) -> (14, 4), one sample a metre at 1 m/s
const PLAN = {
  count: 13, stride: 5, duration: 12,
  samples: new Float64Array(Array.from({ length: 13 }, (_, i) => [i, 2 + i, 4, 0, 1]).flat()),
};
const route = (): Waypoint[] => [
  { id: "a", x: 2, y: 4, heading: { fixedRad: 0 } },
  { id: "b", x: 8, y: 4, heading: "any" },
  { id: "c", x: 14, y: 4, heading: "any" },
];
const withLeg = (leg: number, patch: Partial<Waypoint>) => route().map((w, i) => i === leg ? { ...w, ...patch } : w);

function setUp(patch: Partial<ReturnType<typeof state>> = {}) {
  useEditorStore.setState({ fieldLen: 16, fieldWid: 8, waypoints: route(), plan: PLAN, tool: "select", snapEnabled: false, ...patch });
  render(<CanvasStage tools />); frame();
}

beforeEach(() => {
  frames.clear(); nextFrame = 0;
  vi.stubGlobal("requestAnimationFrame", (callback: FrameRequestCallback) => { frames.set(++nextFrame, callback); return nextFrame; });
  vi.stubGlobal("cancelAnimationFrame", (id: number) => frames.delete(id));
  vi.spyOn(HTMLCanvasElement.prototype, "getBoundingClientRect").mockReturnValue(new DOMRect(0, 0, 800, 600));
  vi.spyOn(window, "devicePixelRatio", "get").mockReturnValue(1);
  useEditorStore.setState(useEditorStore.getInitialState(), true);
  useProjectStore.setState(useProjectStore.getInitialState(), true);
  useSettingsStore.setState(useSettingsStore.getInitialState(), true);
  usePackStore.setState(usePackStore.getInitialState(), true);
  useRobotStore.setState({ config: structuredClone(DEFAULT_ROBOT) });
  vi.mocked(drawFieldBackdrop).mockClear();
  vi.mocked(drawEventMarks).mockClear();
});
afterEach(() => { cleanup(); vi.restoreAllMocks(); vi.unstubAllGlobals(); });

describe("the Select tool picks the item drawn under the pointer", () => {
  it("a terrain crossing's tick selects the crossing, not the waypoint its leg ends at", () => {
    setUp({ waypoints: withLeg(1, { crossings: [{ terrainId: "bump", allowanceM: 0, target: { xM: 5, yM: 4 } }] }) });
    click(5, 4);
    expect(state().selectedItem).toEqual({ kind: "crossing", waypointId: "b", index: 0 });
    expect(selectPathItem(state())).toEqual({ kind: "crossing", waypointId: "b", index: 0 });
    expect(state().selected).toBeNull();
    // the selected crossing's mark draws lit.
    expect(drawn()[2].selected.has("crossing:1:0")).toBe(true);
  });

  it("a crossing's icon plate selects that crossing, the second of two on one leg included", () => {
    setUp({ waypoints: withLeg(2, { crossings: [{ terrainId: "bump", allowanceM: 0, target: { xM: 9.5, yM: 4 } }, { terrainId: "ramp", allowanceM: 0, target: { xM: 12, yM: 4 } }] }) });
    const plate = mark("crossing:2:1").plate!;
    clickPx(plate.x, plate.y);
    expect(state().selectedItem).toEqual({ kind: "crossing", waypointId: "c", index: 1 });
    expect(state().selected).toBeNull();
  });

  it("hovering a crossing lights the crossing with a pointer cursor and leaves the waypoints unlit", () => {
    setUp({ waypoints: withLeg(1, { crossings: [{ terrainId: "bump", allowanceM: 0, target: { xM: 5, yM: 4 } }] }) });
    at("pointermove", 5, 4); frame();
    expect(state().hover).toEqual({ kind: "crossing", waypointId: "b", index: 0 });
    expect(canvas().style.cursor).toBe("pointer");
    expect(drawn()[2].hovered).toBe("crossing:1:0");
  });

  it("a waypoint drawn over a crossing's tick still takes the press", () => {
    setUp({ waypoints: withLeg(2, { crossings: [{ terrainId: "bump", allowanceM: 0, target: { xM: 8, yM: 4 } }] }) });
    click(8, 4);
    expect(state().selected).toBe(1);
    expect(state().selectedItem).toBeNull();
  });

  it("an arrival hold's mark still selects the waypoint whose arrival it is", () => {
    setUp({ waypoints: withLeg(1, { junction: { type: "stop" } }) });
    const plate = mark("hold:1").plate!;
    clickPx(plate.x, plate.y);
    expect(state().selected).toBe(1);
    expect(state().selectedItem).toBeNull();
  });

  it("a rotation target selects itself", () => {
    setUp({ rotTargets: [{ id: "rt", kind: "angle", segment: 1, at: 0.5, rad: 1 }] });
    at("pointermove", 5, 4); frame();
    expect(state().hover).toEqual({ kind: "rot", id: "rt" });
    expect(canvas().style.cursor).toBe("grab");
    click(5, 4);
    expect(selectPathItem(state())).toEqual({ kind: "rot", id: "rt" });
    expect(state().selected).toBeNull();
  });

  it("a Rotation Lock and a Rotation Key each select themselves", () => {
    setUp({ rotTargets: [{ id: "lock", kind: "lock", segment: 2, at: 0.25 }, { id: "key", kind: "key", segment: 2, at: 0.75 }] });
    click(9.5, 4);
    expect(selectPathItem(state())).toEqual({ kind: "rot", id: "lock" });
    click(12.5, 4);
    expect(selectPathItem(state())).toEqual({ kind: "rot", id: "key" });
    expect(state().selected).toBeNull();
  });

  it("an aim's window selects the aim", () => {
    setUp({ rotTargets: [{ id: "aim", kind: "aim", segment: 1, at: 0.2, until: 0.8, aimX: 5, aimY: 6 }] });
    at("pointermove", 5, 4); frame();
    expect(state().hover).toEqual({ kind: "rot", id: "aim" });
    click(5, 4);
    expect(selectPathItem(state())).toEqual({ kind: "rot", id: "aim" });
    expect(state().selected).toBeNull();
  });

  it("a command's tick selects the command", () => {
    setUp({ waypoints: withLeg(1, { events: [{ id: "e1", name: "Score", phase: "at", fraction: 0.5 }] }) });
    at("pointermove", 5, 4); frame();
    expect(state().hover).toEqual({ kind: "marker", index: 1, eventId: "e1" });
    click(5, 4);
    expect(selectPathItem(state())).toEqual({ kind: "command", index: 1, eventId: "e1" });
    expect(state().selected).toBeNull();
  });

  it("a speed zone's band selects the zone", () => {
    setUp({ constraintZones: [{ id: "z", name: "Slow", startT: 0, endT: 0.5, maxVel: 1 }], selected: 1 });
    const band = mark("zone:z").band!;
    // a quarter of the way along the band, clear of its grips.
    const k = 2 * Math.floor(band.length / 8);
    hoverPx(band[k], band[k + 1]);
    expect(state().hover).toEqual({ kind: "zone", id: "z" });
    clickPx(band[k], band[k + 1]);
    expect(selectPathItem(state())).toEqual({ kind: "zone", id: "z" });
    expect(state().selected).toBeNull();
  });

  it("an avoid zone selects itself from its center", () => {
    setUp({ avoidZones: [{ kind: "rect", minX: 4, minY: 1, maxX: 6, maxY: 3 }] });
    at("pointermove", 5, 2); frame();
    expect(canvas().style.cursor).toBe("move");
    click(5, 2);
    expect(selectPathItem(state())).toEqual({ kind: "avoid", index: 0 });
  });

  it("a keep-in selects itself from its center on the path, not the waypoint its leg ends at", () => {
    setUp({ waypoints: withLeg(2, { keepIn: { kind: "rect", minX: 10, minY: 3, maxX: 12, maxY: 5 } }) });
    at("pointermove", 11, 4); frame();
    expect(canvas().style.cursor).toBe("move");
    click(11, 4);
    expect(selectPathItem(state())).toEqual({ kind: "keepIn", waypointId: "c" });
    expect(state().selected).toBeNull();
  });

  it("the selected waypoint's bias handle takes the press over the line under it", () => {
    setUp({ waypoints: withLeg(1, { bias: { dirRad: 0, reachM: 2 } }), selected: 1 });
    at("pointermove", 10, 4); frame();
    expect(canvas().style.cursor).toBe("grab");
    at("pointerdown", 10, 4);
    at("pointermove", 10, 5);
    at("pointerup", 10, 5); frame();
    // the line under the handle would have selected waypoint 2.
    expect(state().selected).toBe(1);
    expect(state().waypoints[1].bias!.dirRad).toBeCloseTo(Math.atan2(1, 2), 3);
  });
});
