import { beforeEach } from "vitest";
import { act, fireEvent, render } from "@testing-library/react";
import { CanvasStage } from "./CanvasStage";
import { makeTransform } from "./view/transform";
import { useEditorStore } from "../features/paths/pathEditorStore";

beforeEach(() => useEditorStore.setState(useEditorStore.getInitialState(), true));

function setupCanvasGeometry(canvas: HTMLCanvasElement) {
  Object.defineProperty(canvas, "width", { value: 800, writable: true });
  Object.defineProperty(canvas, "height", { value: 400, writable: true });
  canvas.getBoundingClientRect = () => ({ left: 0, top: 0, width: 800, height: 400, right: 800, bottom: 400, x: 0, y: 0, toJSON: () => {} }) as DOMRect;
}

test("direct-manip: pointer-down on empty field adds a waypoint there and selects it", () => {
  const { getByTestId } = render(<CanvasStage />);
  const canvas = getByTestId("field-canvas") as HTMLCanvasElement;
  setupCanvasGeometry(canvas);
  fireEvent(canvas, new MouseEvent("pointerdown", { clientX: 400, clientY: 200, bubbles: true }));
  const s = useEditorStore.getState();
  expect(s.waypoints).toHaveLength(1);
  expect(s.selected).toBe(0);
});

test("direct-manip: pointer-down on an existing waypoint selects it", () => {
  useEditorStore.setState({ fieldLen: 16.541, fieldWid: 8.069, waypoints: [{ x: 8, y: 4, heading: "any" }] });
  const { getByTestId } = render(<CanvasStage />);
  const canvas = getByTestId("field-canvas") as HTMLCanvasElement;
  setupCanvasGeometry(canvas);
  // compute the waypoint's exact pixel via the same transform the canvas uses (dpr=1, margin=16).
  const t = makeTransform(800, 400, 16.541, 8.069, 16);
  const [px, py] = t.fieldToPx(8, 4);
  fireEvent(canvas, new MouseEvent("pointerdown", { clientX: px, clientY: py, bubbles: true }));
  expect(useEditorStore.getState().selected).toBe(0);
});

test("direct-manip: pointercancel abandons the drag, so a later pointermove does not move the waypoint", () => {
  useEditorStore.setState({ fieldLen: 16.541, fieldWid: 8.069, waypoints: [{ x: 8, y: 4, heading: "any" }] });
  const { getByTestId } = render(<CanvasStage />);
  const canvas = getByTestId("field-canvas") as HTMLCanvasElement;
  setupCanvasGeometry(canvas);
  const t = makeTransform(800, 400, 16.541, 8.069, 16);
  const [px, py] = t.fieldToPx(8, 4);
  // begin drag on the waypoint.
  fireEvent(canvas, new MouseEvent("pointerdown", { clientX: px, clientY: py, bubbles: true }));
  // simulate system cancel (e.g., touch interrupted).
  fireEvent(canvas, new MouseEvent("pointercancel", { bubbles: true }));
  // move far away; the drag is over.
  fireEvent(canvas, new MouseEvent("pointermove", { clientX: px + 200, clientY: py + 100, bubbles: true }));
  const wp = useEditorStore.getState().waypoints[0];
  expect(wp.x).toBeCloseTo(8, 3);
  expect(wp.y).toBeCloseTo(4, 3);
});

test("clicking the chord away from the rotation arc inserts a waypoint", () => {
  useEditorStore.setState({
    fieldLen: 16, fieldWid: 8, selected: 1,
    waypoints: [
      { id: "a", x: 2, y: 4, heading: "any" },
      { id: "b", x: 8, y: 4, heading: { fixedRad: Math.PI / 2 } },
      { id: "c", x: 14, y: 4, heading: "any" },
    ],
  });
  const { getByTestId } = render(<CanvasStage />);
  const canvas = getByTestId("field-canvas") as HTMLCanvasElement;
  setupCanvasGeometry(canvas);
  const t = makeTransform(800, 400, 16, 8, 16);
  const [kx, ky] = t.fieldToPx(8.8, 4);
  fireEvent(canvas, new MouseEvent("pointerdown", { clientX: kx, clientY: ky, bubbles: true }));
  const s = useEditorStore.getState();
  expect(s.waypoints).toHaveLength(4); // inserted on the wp1->wp2 segment
  expect(s.waypoints[2].x).toBeCloseTo(8.8, 2);
  expect(s.waypoints.every((w) => !("tangent" in w))).toBe(true);
});

test("direct-manip: clicking on a segment inserts a waypoint there", () => {
  useEditorStore.setState({
    fieldLen: 16, fieldWid: 8,
    waypoints: [{ id: "a", x: 2, y: 4, heading: { fixedRad: 0 } }, { id: "b", x: 14, y: 4, heading: "any" }],
  });
  const { getByTestId } = render(<CanvasStage />);
  const canvas = getByTestId("field-canvas") as HTMLCanvasElement;
  setupCanvasGeometry(canvas);
  const t = makeTransform(800, 400, 16, 8, 16);
  const [px, py] = t.fieldToPx(8, 4); // on the chord between the two waypoints
  fireEvent(canvas, new MouseEvent("pointerdown", { clientX: px, clientY: py, bubbles: true }));
  const wps = useEditorStore.getState().waypoints;
  expect(wps).toHaveLength(3);
  expect(wps[1]).toMatchObject({ heading: "any" }); // inserted in the middle
});

test("a command dot on the field selects its command and clears the waypoint selection", () => {
  useEditorStore.setState({
    fieldLen: 16, fieldWid: 8, selected: 1,
    waypoints: [
      { id: "a", x: 2, y: 4, heading: { fixedRad: 0 } },
      { id: "b", x: 12, y: 4, heading: "any", events: [{ id: "ev", name: "score", phase: "at", fraction: 0.5 }] },
    ],
  });
  const { getByTestId } = render(<CanvasStage />);
  const canvas = getByTestId("field-canvas") as HTMLCanvasElement;
  setupCanvasGeometry(canvas);
  const t = makeTransform(800, 400, 16, 8, 16);
  const [px, py] = t.fieldToPx(7, 4); // the dot sits halfway along the leg
  fireEvent(canvas, new MouseEvent("pointerdown", { clientX: px, clientY: py, bubbles: true }));
  const s = useEditorStore.getState();
  expect(s.selectedHook).toEqual({ index: 1, eventId: "ev" });
  expect(s.selected).toBeNull();
  expect(s.waypoints).toHaveLength(2); // no insert happened
});

test("a speed-zone band on the planned line selects the zone instead of inserting", () => {
  // plan runs straight along y=4 from x=2 to x=14 in 5 samples.
  const plan = { samples: new Float64Array([0,2,4,0,0, 1,5,4,0,1, 2,8,4,0,1, 3,11,4,0,1, 4,14,4,0,0]), stride: 5, count: 5, duration: 4 };
  useEditorStore.setState({
    fieldLen: 16, fieldWid: 8, plan,
    waypoints: [{ id: "a", x: 2, y: 4, heading: { fixedRad: 0 } }, { id: "b", x: 14, y: 4, heading: "any" }],
    constraintZones: [{ id: "z1", name: "Slow", startT: 0.4, endT: 0.6, maxVel: 1, maxAccel: null, maxAngVel: null }],
  });
  const { getByTestId } = render(<CanvasStage />);
  const canvas = getByTestId("field-canvas") as HTMLCanvasElement;
  setupCanvasGeometry(canvas);
  const t = makeTransform(800, 400, 16, 8, 16);
  const [zx, zy] = t.fieldToPx(8, 4); // inside the zone
  fireEvent(canvas, new MouseEvent("pointerdown", { clientX: zx, clientY: zy, bubbles: true }));
  expect(useEditorStore.getState().selectedZone).toBe("z1");
  expect(useEditorStore.getState().waypoints).toHaveLength(2);
  // A partially covered leg is constrained throughout, so its full band selects the zone.
  const [ix, iy] = t.fieldToPx(4, 4);
  fireEvent(canvas, new MouseEvent("pointerdown", { clientX: ix, clientY: iy, bubbles: true }));
  expect(useEditorStore.getState().waypoints).toHaveLength(2);
  expect(useEditorStore.getState().selectedZone).toBe("z1");
});

test("clicking a return-leg rotation marker selects it on a closed path", () => {
  useEditorStore.setState({
    fieldLen: 16, fieldWid: 8,
    plan: {
      samples: new Float64Array([
        0, 1, 4, 0, 0,
        1, 4, 6, 0, 2,
        2, 8, 4, 0, 0,
        3, 4.5, 2, 0, 2,
        4, 1, 4, 0, 0,
      ]),
      stride: 5, count: 5, duration: 4,
    },
    // the return leg bends at (4.5, 2), halfway along its path.
    waypoints: [
      { id: "start", x: 1, y: 4, heading: "any" },
      { id: "turn", x: 8, y: 4, heading: "any" },
      { id: "end", x: 1, y: 4, heading: "any" },
    ],
    rotTargets: [{ id: "return", kind: "angle", segment: 2, at: 0.5, rad: 90 * (Math.PI / 180) }],
  });
  const { getByTestId } = render(<CanvasStage />);
  const canvas = getByTestId("field-canvas") as HTMLCanvasElement;
  setupCanvasGeometry(canvas);
  const t = makeTransform(800, 400, 16, 8, 16);
  const [px, py] = t.fieldToPx(4.5, 2);
  fireEvent(canvas, new MouseEvent("pointerdown", { clientX: px, clientY: py, bubbles: true }));
  expect(useEditorStore.getState().selectedRot).toBe("return");
  expect(useEditorStore.getState().waypoints).toHaveLength(3);
});

describe("while the Code view's draft is blocked", () => {
  const blocked = () => useEditorStore.getState().setCodeBlocked(true);
  const press = (canvas: HTMLCanvasElement, type: string, x: number, y: number) => {
    const [px, py] = makeTransform(800, 400, 16, 8, 16).fieldToPx(x, y);
    fireEvent(canvas, new MouseEvent(type, { clientX: px, clientY: py, bubbles: true }));
  };
  const mount = () => {
    const { getByTestId } = render(<CanvasStage />);
    const canvas = getByTestId("field-canvas") as HTMLCanvasElement;
    setupCanvasGeometry(canvas);
    return canvas;
  };
  beforeEach(() => {
    useEditorStore.setState({ fieldLen: 16, fieldWid: 8,
      waypoints: [{ id: "a", x: 2, y: 4, heading: { fixedRad: 0 } }, { id: "b", x: 14, y: 4, heading: "any" }] });
  });

  test("dragging a waypoint selects it and leaves it in place, until the draft parses", () => {
    blocked();
    const canvas = mount();
    const before = useEditorStore.getState().waypoints;
    const drag = () => {
      press(canvas, "pointerdown", 14, 4);
      press(canvas, "pointermove", 10, 6);
      press(canvas, "pointerup", 10, 6);
    };
    drag();
    const s = useEditorStore.getState();
    expect(s.selected).toBe(1);
    expect(s.waypoints).toBe(before);
    expect(s.past).toHaveLength(0);
    expect(s._gesture).toBe(false);
    act(() => useEditorStore.getState().setCodeBlocked(false));
    drag();
    expect(useEditorStore.getState().waypoints[1]).toMatchObject({ x: expect.closeTo(10), y: expect.closeTo(6) });
  });

  test("a press on the empty field or on a leg adds nothing and clears the selection", () => {
    useEditorStore.setState({ selected: 1 });
    blocked();
    const canvas = mount();
    const before = useEditorStore.getState().waypoints;
    for (const [x, y] of [[8, 4], [8, 7]]) {
      press(canvas, "pointerdown", x, y);
      press(canvas, "pointerup", x, y);
    }
    const s = useEditorStore.getState();
    expect(s.waypoints).toBe(before);
    expect(s.selected).toBeNull();
    expect(s.past).toHaveLength(0);
  });

  test("the pointer offers no edit over the field", () => {
    blocked();
    const canvas = mount();
    press(canvas, "pointermove", 8, 7);
    expect(canvas.style.cursor).toBe("default");
    act(() => useEditorStore.getState().setCodeBlocked(false));
    press(canvas, "pointermove", 8, 7);
    expect(canvas.style.cursor).toBe("crosshair");
  });
});

test("with the Waypoint tool, Enter on the field places the start, then the next waypoint, then hands back to Select", () => {
  useEditorStore.setState({ fieldLen: 16, fieldWid: 8, tool: "waypoint", waypoints: [] });
  const { getByTestId } = render(<CanvasStage tools />);
  const canvas = getByTestId("field-canvas") as HTMLCanvasElement;
  setupCanvasGeometry(canvas);
  fireEvent.keyDown(canvas, { key: "Enter" });
  expect(useEditorStore.getState()).toMatchObject({ selected: 0, tool: "waypoint" });
  expect(useEditorStore.getState().waypoints).toHaveLength(1);
  fireEvent.keyDown(canvas, { key: "Enter" });
  expect(useEditorStore.getState()).toMatchObject({ selected: 1, tool: "select" });
  expect(useEditorStore.getState().waypoints).toHaveLength(2);
});

test("with the Waypoint tool and a waypoint selected, a click off the path inserts the new waypoint after the selected one", () => {
  useEditorStore.setState({
    fieldLen: 16, fieldWid: 8, tool: "waypoint", selected: 0,
    waypoints: [{ id: "a", x: 2, y: 2, heading: { fixedRad: 0 } }, { id: "b", x: 6, y: 2, heading: "any" }, { id: "c", x: 10, y: 2, heading: "any" }],
  });
  const { getByTestId } = render(<CanvasStage tools />);
  const canvas = getByTestId("field-canvas") as HTMLCanvasElement;
  setupCanvasGeometry(canvas);
  const t = makeTransform(800, 400, 16, 8, 16);
  const [px, py] = t.fieldToPx(4, 6);
  fireEvent(canvas, new MouseEvent("pointerdown", { clientX: px, clientY: py, bubbles: true }));
  fireEvent(canvas, new MouseEvent("pointerup", { clientX: px, clientY: py, bubbles: true }));
  const s = useEditorStore.getState();
  expect(s.waypoints.map((w) => w.id)).toEqual(["a", s.waypoints[1].id, "b", "c"]);
  expect(s.waypoints[1].x).toBeCloseTo(4, 1);
  expect(s.waypoints[1].y).toBeCloseTo(6, 1);
  expect(s.selected).toBe(1);
});

test("with the Select tool, a press on a line selects its waypoint and a small move leaves it in place", () => {
  useEditorStore.setState({
    fieldLen: 16, fieldWid: 8, tool: "select",
    waypoints: [{ id: "a", x: 4, y: 4, heading: { fixedRad: 0 } }, { id: "b", x: 12, y: 4, heading: "any" }],
  });
  const { getByTestId } = render(<CanvasStage tools />);
  const canvas = getByTestId("field-canvas") as HTMLCanvasElement;
  setupCanvasGeometry(canvas);
  const t = makeTransform(800, 400, 16, 8, 16);
  const [px, py] = t.fieldToPx(8, 4);
  fireEvent(canvas, new MouseEvent("pointerdown", { clientX: px, clientY: py, bubbles: true }));
  fireEvent(canvas, new MouseEvent("pointermove", { clientX: px + 1, clientY: py, bubbles: true }));
  fireEvent(canvas, new MouseEvent("pointerup", { clientX: px + 1, clientY: py, bubbles: true }));
  const s = useEditorStore.getState();
  expect(s.selected).toBe(1);
  expect(s.waypoints).toHaveLength(2);
  expect(s.waypoints[1]).toMatchObject({ x: 12, y: 4 });
});
