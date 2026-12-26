import { quantizeDocument } from "../../units/documentPrecision";
import { afterEach, beforeEach, vi } from "vitest";
import { render, screen, fireEvent, within, act } from "@testing-library/react";
import { WaypointList, moveWaypointTo, addWaypointAfterSelection } from "./WaypointList";
import { useKeybindStore } from "../keybinds/keybindStore";
import { parseChord } from "../keybinds/chord";
import { useEditorStore } from "./pathEditorStore";
import { useSettingsStore } from "../settings/settingsStore";
import { usePoseStore } from "../poses/poseStore";
import { expectRowRemoveButton } from "../../test/rowRemoveButton";

beforeEach(() => {
  useEditorStore.setState(useEditorStore.getInitialState(), true);
  useSettingsStore.setState({ units: "m", angularUnit: "deg" });
  useKeybindStore.setState({ overrides: {} });
});

afterEach(() => { vi.restoreAllMocks(); vi.unstubAllGlobals(); });

function layoutRows() {
  vi.spyOn(HTMLElement.prototype, "getBoundingClientRect").mockImplementation(function (this: HTMLElement) {
    const row = this.closest<HTMLElement>("[data-waypoint-row]");
    return new DOMRect(0, row ? Number(row.dataset.waypointRow) * 40 : 0, 240, row ? 40 : 240);
  });
}

function pointer(element: HTMLElement, type: string, x: number, y: number, pointerType = "mouse", pointerId = 1) {
  const event = new MouseEvent(type, { bubbles: true, cancelable: true, clientX: x, clientY: y, button: 0, buttons: type === "pointerup" ? 0 : 1 });
  Object.defineProperties(event, { pointerId: { value: pointerId }, pointerType: { value: pointerType }, isPrimary: { value: true } });
  fireEvent(element, event);
}

const two = () => useEditorStore.setState({ waypoints: [
  { id: "a", x: 1.5, y: 2.5, heading: { fixedRad: 0 } },
  { id: "b", x: 3, y: 4, heading: "any" },
] });

test("renders one outline row per waypoint: index badge, Start / Waypoint N, position in the user's unit", () => {
  two();
  render(<WaypointList />);
  const start = screen.getByTestId("wp-row-0");
  expect(start).toHaveTextContent("Start");
  expect(start).toHaveTextContent("(1.5, 2.5) m");
  expect(screen.getByTestId("wp-row-1")).toHaveTextContent("Waypoint 1");
  expect(screen.getByRole("listbox", { name: "Waypoints" })).toBeInTheDocument();
  expect(screen.queryByText(/^Steps/)).toBeNull();
});

test("positions follow the units setting", () => {
  two();
  useSettingsStore.setState({ units: "in" });
  render(<WaypointList />);
  expect(screen.getByTestId("wp-row-0")).toHaveTextContent("(59.1, 98.4) in");
});

test("clicking a row selects it and clears any zone or command selection", () => {
  two();
  useEditorStore.setState({ selectedZone: "z", selectedHook: { index: 1, eventId: "e" } });
  render(<WaypointList />);
  fireEvent.click(screen.getByTestId("wp-row-1"));
  const s = useEditorStore.getState();
  expect(s.selected).toBe(1);
  expect(s.selectedZone).toBeNull();
  expect(s.selectedHook).toBeNull();
  expect(screen.getByTestId("wp-row-1")).toHaveAttribute("aria-selected", "true");
});

test("shift-click extends the selection instead of replacing it", () => {
  two();
  render(<WaypointList />);
  fireEvent.click(screen.getByTestId("wp-row-0"));
  fireEvent.click(screen.getByTestId("wp-row-1"), { shiftKey: true });
  const s = useEditorStore.getState();
  expect(s.selected).toBe(0);
  expect(s.multi).toEqual([1]);
  expect(screen.getByTestId("wp-row-1")).toHaveAttribute("aria-selected", "true");
});

test("the inspector is not nested in the list", () => {
  two();
  useEditorStore.setState({ selected: 1 });
  render(<WaypointList />);
  expect(screen.queryByTestId("wp-position")).toBeNull();
  expect(screen.queryByTestId("wp-getting-here")).toBeNull();
  expect(screen.queryByText(/^heading$/i)).toBeNull();
});

test("row actions remove waypoints and use the grip for reordering", () => {
  two();
  render(<WaypointList />);
  expect(screen.queryByLabelText("move waypoint up")).toBeNull();
  expect(screen.queryByLabelText("move waypoint down")).toBeNull();
  expect(screen.getByRole("button", { name: "Reorder Start" })).toHaveAttribute("title", expect.stringContaining("arrow keys"));
  expect(within(screen.getByTestId("wp-row-1")).getByRole("button", { name: "Remove Waypoint 1" })).toBeInTheDocument();
  fireEvent.click(within(screen.getByTestId("wp-row-0")).getByRole("button", { name: "Remove Start" }));
  expect(useEditorStore.getState().waypoints).toHaveLength(1);
  expect(useEditorStore.getState().waypoints[0].id).toBe("b");
});

test.each([0, 1, 2])("the X removes waypoint %i without changing the remaining order", (index) => {
  const waypoints = ["a", "b", "c"].map((id, x) => ({ id, x, y: 2, heading: "any" as const }));
  useEditorStore.setState({ waypoints, selected: index });
  render(<WaypointList />);
  const buttons = screen.getAllByRole("button", { name: /^Remove / });
  expect(buttons).toHaveLength(waypoints.length);
  buttons.forEach(expectRowRemoveButton);
  fireEvent.click(buttons[index]);
  expect(useEditorStore.getState().waypoints.map((waypoint) => waypoint.id))
    .toEqual(waypoints.filter((_, i) => i !== index).map((waypoint) => waypoint.id));
  expect(screen.getAllByRole("option")).toHaveLength(2);
  act(() => useEditorStore.getState().undo());
  expect(useEditorStore.getState().waypoints.map((waypoint) => waypoint.id)).toEqual(["a", "b", "c"]);
});

test("the X keeps a later rotation target on the leg to its own waypoint", () => {
  const editor = useEditorStore.getState();
  for (let x = 1; x <= 5; x++) editor.addWaypoint(x, 2);
  editor.addRotTarget(3, 0.5, Math.PI / 2);
  const destination = useEditorStore.getState().waypoints[3].id;
  render(<WaypointList />);
  fireEvent.click(screen.getByRole("button", { name: "Remove Waypoint 1" }));
  const state = useEditorStore.getState();
  expect(state.rotTargets[0].segment).toBe(state.waypoints.findIndex((waypoint) => waypoint.id === destination));
});

test("the X and the Delete key remove a waypoint with the same rotation targets, Locks and Keys", () => {
  const editor = useEditorStore.getState();
  for (let x = 1; x <= 4; x++) editor.addWaypoint(x, 2);
  editor.addRotTarget(3, 0.5, Math.PI / 2);
  editor.addLockMarker(2, 0.5, "lock");
  render(<WaypointList />);
  fireEvent.click(screen.getByRole("button", { name: "Remove Waypoint 1" }));
  const byButton = useEditorStore.getState().rotTargets;
  act(() => {
    useEditorStore.getState().undo();
    useEditorStore.getState().select(1);
    useEditorStore.getState().deleteSelection();
  });
  expect(byButton).toEqual(useEditorStore.getState().rotTargets);
  expect(byButton).toEqual([expect.objectContaining({ kind: "angle", segment: 2 }), expect.objectContaining({ kind: "lock", segment: 1, at: 0.75 })]);
});

test("the X renumbers the other selected waypoints and the selected command", () => {
  useEditorStore.setState({ waypoints: ["a", "b", "c", "d"].map((id, x) => ({ id, x, y: 2, heading: "any" as const,
    ...(id === "d" ? { events: [{ id: "e", name: "Intake", phase: "after" as const }] } : {}) })),
  selected: 2, multi: [1, 3], selectedHook: { index: 3, eventId: "e" } });
  render(<WaypointList />);
  fireEvent.click(screen.getByRole("button", { name: "Remove Waypoint 1" }));
  const state = useEditorStore.getState();
  expect(state.selected).toBe(1);
  expect(state.multi).toEqual([2]);
  expect(state.selectedHook).toEqual({ index: 2, eventId: "e" });
});

test("one row is in the tab order and the arrow keys walk the list with the selection", () => {
  useEditorStore.setState({ waypoints: ["a", "b", "c"].map((id, index) => ({ id, x: index, y: 2, heading: "any" })), selected: 1 });
  render(<WaypointList />);
  const tabbable = () => screen.getAllByRole("option").filter((row) => row.tabIndex === 0).map((row) => row.dataset.testid);
  expect(tabbable()).toEqual(["wp-row-1"]);
  expect(screen.getByRole("button", { name: "Reorder Start" })).toHaveAttribute("tabindex", "-1");
  expect(screen.getByRole("button", { name: "Reorder Waypoint 1" })).not.toHaveAttribute("tabindex");
  const row = screen.getByTestId("wp-row-1");
  row.focus();
  fireEvent.keyDown(row, { key: "ArrowDown" });
  expect(useEditorStore.getState().selected).toBe(2);
  expect(screen.getByTestId("wp-row-2")).toHaveFocus();
  expect(tabbable()).toEqual(["wp-row-2"]);
  fireEvent.keyDown(screen.getByTestId("wp-row-2"), { key: "ArrowDown" });
  expect(useEditorStore.getState().selected).toBe(2);
  fireEvent.keyDown(screen.getByTestId("wp-row-2"), { key: "Home" });
  expect(useEditorStore.getState().selected).toBe(0);
  expect(screen.getByTestId("wp-row-0")).toHaveFocus();
  fireEvent.keyDown(screen.getByTestId("wp-row-0"), { key: "End" });
  expect(useEditorStore.getState().selected).toBe(2);
  fireEvent.keyDown(screen.getByTestId("wp-row-2"), { key: "ArrowUp", shiftKey: true });
  expect(useEditorStore.getState()).toMatchObject({ selected: 2, multi: [1] });
  expect(screen.getByTestId("wp-row-1")).toHaveFocus();
});

test("arrow keys on a grip reorder instead of walking the list", () => {
  two();
  render(<WaypointList />);
  const grip = screen.getByRole("button", { name: "Reorder Start" });
  grip.focus();
  fireEvent.keyDown(grip, { key: "ArrowDown" });
  expect(useEditorStore.getState().waypoints.map((w) => w.id)).toEqual(["b", "a"]);
  expect(useEditorStore.getState().selected).toBeNull();
});

test("shift with Enter extends the selection from the keyboard", () => {
  two();
  render(<WaypointList />);
  fireEvent.click(screen.getByTestId("wp-row-0"));
  fireEvent.keyDown(screen.getByTestId("wp-row-1"), { key: "Enter", shiftKey: true });
  expect(useEditorStore.getState()).toMatchObject({ selected: 0, multi: [1] });
});

test("hover is shared with the canvas both ways", () => {
  two();
  render(<WaypointList />);
  fireEvent.mouseEnter(screen.getByTestId("wp-row-1"));
  expect(useEditorStore.getState().hover).toEqual({ kind: "wp", index: 1 });
  fireEvent.mouseLeave(screen.getByTestId("wp-row-1"));
  expect(useEditorStore.getState().hover).toBeNull();
  act(() => { useEditorStore.getState().setHover({ kind: "wp", index: 0 }); });
  expect(screen.getByTestId("wp-row-0")).toHaveAttribute("data-hot", "true");
});

test("a row with an issue carries the red dot", () => {
  two();
  render(<WaypointList issues={[{ waypoint: 1 }]} />);
  expect(within(screen.getByTestId("wp-row-1")).getByRole("img", { name: "has an issue" })).toBeInTheDocument();
  expect(within(screen.getByTestId("wp-row-0")).queryByRole("img", { name: "has an issue" })).toBeNull();
});

test("an empty list names its state, and inside an auto its hint says each click on the field adds a waypoint", () => {
  render(<WaypointList />);
  // the state is the only visible text; what to do sits behind the "?".
  expect(screen.getByRole("status")).toHaveTextContent(/^No waypoints yet\?$/);
  expect(screen.getByRole("note")).toHaveAccessibleName("Click the field to drop the start point, then again for each waypoint.");
  expect(screen.getByRole("note")).toHaveAttribute("title", "Click the field to drop the start point, then again for each waypoint.");
  expect(screen.queryByRole("button", { name: /add waypoint/i })).toBeNull();
});

test("an empty list's hint on the Paths page says the Waypoint tool stops after the first waypoint and how to add more, by the key as bound", () => {
  render(<WaypointList panel />);
  const hint = () => screen.getByRole("note").getAttribute("title");
  expect(screen.getByRole("status")).toHaveTextContent(/^No waypoints yet\?$/);
  expect(hint()).toBe("Click the field with the Waypoint tool to place the start, then the first waypoint. The tool then returns to Select. Press W or + Waypoint to add more.");
  expect(screen.getByRole("note")).toHaveAccessibleName(hint()!);
  act(() => useKeybindStore.getState().setChord("paths.toolWaypoint", 0, parseChord("p")));
  expect(hint()).toContain("Press P or + Waypoint to add more.");
  act(() => useKeybindStore.getState().setChord("paths.toolWaypoint", 0, null));
  expect(hint()).toContain("Pick it again or press + Waypoint to add more.");
});

test("Add waypoint appends a waypoint on from the last one and selects it", () => {
  two();
  render(<WaypointList />);
  fireEvent.click(screen.getByRole("button", { name: /add waypoint/i }));
  const s = useEditorStore.getState();
  expect(s.waypoints).toHaveLength(3);
  expect(s.selected).toBe(2);
  // one metre along the last leg's direction (1.5,2.5)->(3,4).
  expect(s.waypoints[2].x).toBeCloseTo(3 + 1.5 / Math.hypot(1.5, 1.5), 3);
  expect(s.waypoints[2].y).toBeCloseTo(4 + 1.5 / Math.hypot(1.5, 1.5), 3);
});

test("Add waypoint with a waypoint selected inserts the new one right after it, halfway to the next", () => {
  useEditorStore.setState({ waypoints: [
    { id: "a", x: 0, y: 0, heading: { fixedRad: 0 } }, { id: "b", x: 2, y: 0, heading: "any" },
    { id: "c", x: 4, y: 2, heading: "any" }, { id: "d", x: 6, y: 2, heading: "any" }, { id: "e", x: 8, y: 2, heading: "any" },
  ], rotTargets: [{ id: "r", kind: "angle", segment: 3, at: 0.5, rad: 1 }], selected: 1 });
  addWaypointAfterSelection();
  const s = useEditorStore.getState();
  expect(s.waypoints.map((w) => w.id)).toEqual(["a", "b", s.waypoints[2].id, "c", "d", "e"]);
  expect(s.waypoints[2]).toMatchObject({ x: 3, y: 1 });
  expect(s.selected).toBe(2);
  // a marker on a later leg stays on that leg.
  expect(s.rotTargets[0].segment).toBe(4);
});

test("Add waypoint with the last waypoint selected appends, as with none selected", () => {
  two();
  useEditorStore.setState({ selected: 1 });
  addWaypointAfterSelection();
  expect(useEditorStore.getState().waypoints).toHaveLength(3);
  expect(useEditorStore.getState().selected).toBe(2);
});

test("Add waypoint continues one metre in x from a lone start point", () => {
  useEditorStore.setState({ waypoints: [{ id: "a", x: 1.5, y: 2.5, heading: { fixedRad: 0 } }] });
  addWaypointAfterSelection();
  const s = useEditorStore.getState();
  expect(s.waypoints).toHaveLength(2);
  expect(s.waypoints[1]).toMatchObject({ x: 2.5, y: 2.5 });
  expect(s.selected).toBe(1);
});

test("Add waypoint stays 0.3 m inside the field edge", () => {
  useEditorStore.setState({ fieldLen: 10, fieldWid: 5, waypoints: [
    { id: "a", x: 8, y: 4.9, heading: { fixedRad: 0 } }, { id: "b", x: 9.9, y: 4.9, heading: "any" },
  ] });
  addWaypointAfterSelection();
  expect(useEditorStore.getState().waypoints[2]).toMatchObject({ x: 9.7, y: 4.7 });
});

test("Add waypoint after two coincident points falls back to the +x direction", () => {
  useEditorStore.setState({ waypoints: [
    { id: "a", x: 3, y: 3, heading: { fixedRad: 0 } }, { id: "b", x: 3, y: 3, heading: "any" },
  ] });
  addWaypointAfterSelection();
  expect(useEditorStore.getState().waypoints[2]).toMatchObject({ x: 4, y: 3 });
});

test("moveWaypointTo walks a waypoint to its new index as one undo step", () => {
  useEditorStore.setState({ waypoints: [
    { id: "a", x: 0, y: 0, heading: { fixedRad: 0 } }, { id: "b", x: 1, y: 1, heading: "any" },
    { id: "c", x: 2, y: 2, heading: "any" }, { id: "d", x: 3, y: 3, heading: "any" },
  ], rotTargets: [{ id: "r", kind: "angle", segment: 1, at: 0.5, rad: 90 * (Math.PI / 180) }] });
  moveWaypointTo(0, 2);
  const s = useEditorStore.getState();
  expect(s.waypoints.map((w) => w.id)).toEqual(["b", "c", "a", "d"]);
  expect(s.past).toHaveLength(1);
  s.undo();
  expect(useEditorStore.getState().waypoints.map((w) => w.id)).toEqual(["a", "b", "c", "d"]);
});

test.each(["mouse", "touch"])("%s grip dragging commits one reorder on release and preserves leg associations", (pointerType) => {
  useEditorStore.setState({ waypoints: [
    { id: "a", x: 0, y: 0, heading: { fixedRad: 0 } },
    { id: "b", x: 1, y: 1, heading: "any" },
    { id: "c", x: 2, y: 2, heading: "any" },
    { id: "d", x: 3, y: 3, heading: "any", events: [{ id: "command", name: "Intake", phase: "after" }] },
  ], selected: 3, multi: [1, 2], selectedHook: { index: 3, eventId: "command" }, selectedRot: "rotation",
  rotTargets: [{ id: "rotation", kind: "angle", segment: 3, at: 0.5, rad: 90 * (Math.PI / 180) }] });
  render(<WaypointList />);
  layoutRows();
  const before = useEditorStore.getState();
  const grip = screen.getByRole("button", { name: "Reorder Waypoint 3" });
  const list = screen.getByTestId("waypoint-list");
  pointer(grip, "pointerdown", 16, 140, pointerType);
  pointer(list, "pointermove", 16, 44, pointerType);
  expect(useEditorStore.getState().waypoints).toBe(before.waypoints);
  expect(useEditorStore.getState().past).toHaveLength(0);
  expect(screen.getByTestId("wp-row-1")).toHaveAttribute("data-drop-position", "before");
  pointer(list, "pointerup", 16, 44, pointerType);
  const after = useEditorStore.getState();
  expect(after.waypoints.map((w) => w.id)).toEqual(["a", "d", "b", "c"]);
  expect(after).toMatchObject({ selected: 1, multi: [2, 3], selectedHook: { index: 1, eventId: "command" }, selectedRot: "rotation" });
  expect(after.waypoints[1].events).toEqual(before.waypoints[3].events);
  expect(after.rotTargets).toEqual(quantizeDocument([{ id: "rotation", kind: "angle", segment: 1, at: 0.5, rad: 90 * (Math.PI / 180) }]));
  expect(after.past).toHaveLength(1);
  expect(screen.getByTestId("wp-row-1")).not.toHaveAttribute("data-drop-position");
  act(() => after.undo());
  expect(useEditorStore.getState()).toMatchObject({ waypoints: before.waypoints, rotTargets: before.rotTargets, selected: 3, multi: [1, 2] });
});

test.each(["Escape", "pointercancel", "lostpointercapture", "blur"])("%s cancels a grip drag without editing", (event) => {
  two();
  render(<WaypointList />);
  layoutRows();
  const before = useEditorStore.getState();
  const list = screen.getByTestId("waypoint-list");
  const grip = screen.getByRole("button", { name: "Reorder Waypoint 1" });
  pointer(grip, "pointerdown", 16, 60);
  pointer(list, "pointermove", 16, 4);
  if (event === "Escape") fireEvent.keyDown(grip, { key: "Escape" });
  else if (event === "blur") fireEvent(window, new Event("blur"));
  else pointer(list, event, 16, 4);
  pointer(list, "pointerup", 16, 4);
  expect(useEditorStore.getState()).toMatchObject({ waypoints: before.waypoints, past: before.past, selected: before.selected });
  expect(screen.getByTestId("wp-row-0")).not.toHaveAttribute("data-drop-position");
});

test("a drop outside the list and an unmoved grip leave the path unchanged", () => {
  two();
  render(<WaypointList />);
  layoutRows();
  const grip = screen.getByRole("button", { name: "Reorder Waypoint 1" });
  const list = screen.getByTestId("waypoint-list");
  const before = useEditorStore.getState();
  pointer(grip, "pointerdown", 16, 60);
  pointer(list, "pointerup", 16, 60);
  pointer(grip, "pointerdown", 16, 60);
  pointer(list, "pointermove", 16, 4);
  pointer(list, "pointerup", 300, 4);
  expect(useEditorStore.getState()).toMatchObject({ waypoints: before.waypoints, past: before.past });
});

test("focused grips reorder with arrow keys without moving waypoint coordinates", () => {
  two();
  render(<WaypointList />);
  const before = useEditorStore.getState().waypoints;
  const grip = screen.getByRole("button", { name: "Reorder Waypoint 1" });
  grip.focus();
  fireEvent.keyDown(grip, { key: "ArrowUp" });
  expect(useEditorStore.getState().waypoints).toEqual([before[1], before[0]]);
  expect(useEditorStore.getState().past).toHaveLength(1);
  expect(screen.getByRole("button", { name: "Reorder Start" })).toHaveFocus();
  fireEvent.keyDown(screen.getByRole("button", { name: "Reorder Start" }), { key: "ArrowUp" });
  expect(useEditorStore.getState().past).toHaveLength(1);
  fireEvent.keyDown(screen.getByRole("button", { name: "Reorder Start" }), { key: "ArrowDown" });
  expect(useEditorStore.getState().waypoints).toEqual(before);
  expect(screen.getByRole("button", { name: "Reorder Waypoint 1" })).toHaveFocus();
});

test("another pointer cannot complete an active grip drag", () => {
  two();
  render(<WaypointList />);
  layoutRows();
  const grip = screen.getByRole("button", { name: "Reorder Waypoint 1" });
  const list = screen.getByTestId("waypoint-list");
  pointer(grip, "pointerdown", 16, 60, "touch", 1);
  pointer(list, "pointermove", 16, 4, "touch", 1);
  pointer(list, "pointerup", 16, 4, "touch", 2);
  expect(useEditorStore.getState().past).toHaveLength(0);
  pointer(list, "pointerup", 16, 4, "touch", 1);
  expect(useEditorStore.getState().waypoints.map((waypoint) => waypoint.id)).toEqual(["b", "a"]);
});

test("a path edit during a drag cancels the pending reorder", () => {
  two();
  render(<WaypointList />);
  layoutRows();
  const grip = screen.getByRole("button", { name: "Reorder Waypoint 1" });
  const list = screen.getByTestId("waypoint-list");
  pointer(grip, "pointerdown", 16, 60);
  pointer(list, "pointermove", 16, 4);
  act(() => useEditorStore.getState().updateWaypoint(0, { x: 2 }));
  const afterEdit = useEditorStore.getState();
  pointer(list, "pointerup", 16, 4);
  expect(useEditorStore.getState()).toMatchObject({ waypoints: afterEdit.waypoints, past: afterEdit.past });
  expect(screen.getByTestId("wp-row-0")).not.toHaveAttribute("data-drop-position");
});

test("holding a grip near the scroll edge reveals later legs without editing until drop", () => {
  useEditorStore.setState({ waypoints: ["a", "b", "c", "d", "e", "f"].map((id, index) => ({ id, x: index, y: 2, heading: "any" })) });
  const frames = new Map<number, FrameRequestCallback>();
  let frameId = 0;
  vi.stubGlobal("requestAnimationFrame", (callback: FrameRequestCallback) => { const id = ++frameId; frames.set(id, callback); return id; });
  vi.stubGlobal("cancelAnimationFrame", (id: number) => frames.delete(id));
  render(<div data-testid="scroll" style={{ overflowY: "auto", height: 120 }}><WaypointList /></div>);
  const scroll = screen.getByTestId("scroll");
  Object.defineProperties(scroll, { clientHeight: { value: 120 }, scrollHeight: { value: 240 } });
  vi.spyOn(HTMLElement.prototype, "getBoundingClientRect").mockImplementation(function (this: HTMLElement) {
    if (this === scroll) return new DOMRect(0, 0, 240, 120);
    const row = this.closest<HTMLElement>("[data-waypoint-row]");
    return new DOMRect(0, (row ? Number(row.dataset.waypointRow) * 40 : 0) - scroll.scrollTop, 240, row ? 40 : 240);
  });
  const before = useEditorStore.getState().waypoints;
  const grip = screen.getByRole("button", { name: "Reorder Waypoint 1" });
  const list = screen.getByTestId("waypoint-list");
  pointer(grip, "pointerdown", 16, 60);
  pointer(list, "pointermove", 16, 118);
  for (let frame = 0; frame < 4; frame += 1) act(() => {
    const callbacks = [...frames.values()];
    frames.clear();
    callbacks.forEach((callback) => callback(frame * 16));
  });
  expect(scroll.scrollTop).toBe(40);
  expect(useEditorStore.getState().waypoints).toBe(before);
  pointer(list, "pointerup", 16, 118);
  expect(useEditorStore.getState().waypoints.map((waypoint) => waypoint.id)).toEqual(["a", "c", "d", "b", "e", "f"]);
  expect(useEditorStore.getState().past).toHaveLength(1);
  expect(frames.size).toBe(0);
});

test("a linked waypoint's pose name follows its label", () => {
  usePoseStore.setState({ poses: { depot: { id: "depot", name: "Depot pickup corner left side", kind: "waypoint", x: 3, y: 4, headingRad: 0, createdAt: 0, updatedAt: 0 } } });
  useEditorStore.setState({ waypoints: [
    { id: "a", x: 1.5, y: 2.5, heading: { fixedRad: 0 } },
    { id: "b", x: 3, y: 4, heading: { fixedRad: 0 }, poseId: "depot" },
  ] });
  render(<WaypointList />);
  const label = screen.getByRole("option", { name: "Waypoint 1" }).querySelector("[data-row-label]")!;
  expect([...label.childNodes].map((node) => node.textContent)).toEqual(["Waypoint 1", "Depot pickup corner left side"]);
  usePoseStore.setState({ poses: {} });
});
