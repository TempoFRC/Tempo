import { describe, it, expect, beforeEach, vi } from "vitest";
import { render, screen, fireEvent, within, act } from "@testing-library/react";
import { AutoPage } from "../../test/autoPage";
import { useProjectStore, type PathProject } from "../../workspace/projectStore";
import { useAutoEditorStore } from "./autoEditorStore";
import { useRobotStore, DEFAULT_ROBOT } from "../robot/robotStore";
import { useBindingsStore } from "../bindings/bindingsStore";
import { useEditorStore } from "../paths/pathEditorStore";
import { usePackStore } from "../packs/packStore";
import { useSettingsStore } from "../settings/settingsStore";
import type { PlanResult } from "../../planner/types";
import type { SetlistNode } from "./tree";

const path = (id: string, name: string): PathProject => ({
  id, name, createdAt: 0, updatedAt: 0, fieldLen: 16.541, fieldWid: 8.069, maxV: 4, maxA: 3, maxC: 8,
  waypoints: [{ id: `${id}-0`, x: 1, y: 1, heading: { fixedRad: 0 } }, { id: `${id}-1`, x: 3, y: 1, heading: { fixedRad: 0 } }],
});
const plan = (duration: number): PlanResult => ({ samples: new Float64Array([0, 1, 1, 0, 0, duration, 5, 1, 0, 4]), stride: 5, count: 2, duration });
const command = (id: string, label: string) => ({ id, label, name: label, effect: { kind: "none" as const }, driveOwnership: "none" as const,
  codeRefs: { java: id, python: id, cpp: id } });

function seed(children: SetlistNode[]) {
  localStorage.clear();
  useSettingsStore.setState({ units: "m", simpleNames: false });
  useProjectStore.setState({ paths: { a: path("a", "Pickup"), b: path("b", "Score") }, autos: {}, hydrated: true });
  useRobotStore.setState({ config: structuredClone(DEFAULT_ROBOT), hydrated: true });
  useBindingsStore.setState({ bindings: { version: 1, commands: [command("shoot", "Shoot"), command("intake", "Intake")], sensors: [] }, hydrated: true });
  useEditorStore.setState(useEditorStore.getInitialState(), true);
  usePackStore.setState(usePackStore.getInitialState(), true);
  useAutoEditorStore.setState(useAutoEditorStore.getInitialState(), true);
  const auto = useProjectStore.getState().newAuto("Steps");
  useProjectStore.getState().updateAuto(auto.id, { root: { kind: "group", id: "root", type: "sequence", children } });
  useAutoEditorStore.getState().loadAuto(auto.id);
}

const state = () => useAutoEditorStore.getState();
const ids = () => state().auto!.root.children.map((child) => child.id);
const node = (id: string) => screen.getByTestId(`step-${id}`);
const key = (id: string, init: KeyboardEventInit) => fireEvent.keyDown(node(id), init);
const drive = (id: string, composerId = "a"): SetlistNode => ({ kind: "composer", id, composerId });
const wait = (id: string, seconds = 1): SetlistNode => ({ kind: "wait", id, seconds });
const GROUPED: SetlistNode[] = [drive("d1"),
  { kind: "group", id: "g", type: "deadline", children: [drive("lead", "b"), { kind: "command", id: "c", commandId: "intake" }] }, wait("w")];

describe("the step graph", () => {
  beforeEach(() => seed(GROUPED));

  it("draws each step with its number, color, name and time, and names a missing target", () => {
    act(() => { state().setPlan("a", plan(2)); state().setPlan("b", plan(3)); });
    render(<AutoPage />);
    expect(node("d1")).toHaveAccessibleName("Step 1: Pickup, 2 s");
    expect(node("d1").querySelector(".auto-graph__swatch")).toBeTruthy();
    expect(node("w")).toHaveTextContent("Wait 1 s");
    expect(node("g")).toHaveAccessibleName(/group$/);
    act(() => { state().updateTyped("c", { kind: "command", commandId: "gone" }); });
    expect(node("c")).toHaveTextContent("Missing command");
  });

  it("keeps one node in the tab order: the selected one, else the first", () => {
    render(<AutoPage />);
    expect(node("d1")).toHaveAttribute("tabindex", "0");
    expect(node("w")).toHaveAttribute("tabindex", "-1");
    act(() => state().selectNode("w"));
    expect(node("w")).toHaveAttribute("tabindex", "0");
    expect(node("d1")).toHaveAttribute("tabindex", "-1");
  });

  it("walks the steps with the arrow keys, Home and End, into and out of a group, selecting as it goes", () => {
    render(<AutoPage />);
    act(() => node("d1").focus());
    key("d1", { key: "ArrowDown" });
    expect(state().selectedNodeId).toBe("g");
    expect(document.activeElement).toBe(node("g"));
    key("g", { key: "ArrowRight" });
    expect(state().selectedNodeId).toBe("lead");
    key("lead", { key: "ArrowLeft" });
    expect(state().selectedNodeId).toBe("g");
    key("g", { key: "End" });
    expect(state().selectedNodeId).toBe("w");
    key("w", { key: "Home" });
    expect(state().selectedNodeId).toBe("d1");
    key("d1", { key: "ArrowUp" });
    expect(state().selectedNodeId).toBe("d1");
    act(() => state().selectNode(null));
    key("d1", { key: " " });
    expect(state().selectedNodeId).toBe("d1");
  });

  it("moves focus into the step's settings on Enter or F2", () => {
    render(<AutoPage />);
    act(() => node("w").focus());
    key("w", { key: "Enter" });
    expect(state().selectedNodeId).toBe("w");
    expect(document.activeElement).toHaveAccessibleName("wait seconds");
    act(() => node("d1").focus());
    key("d1", { key: "F2" });
    expect(document.activeElement).toHaveAccessibleName("Path");
  });

  it("moves the focused step within its group with Alt and an arrow, as one undo step, keeping focus", () => {
    render(<AutoPage />);
    act(() => node("w").focus());
    key("w", { key: "ArrowUp", altKey: true });
    expect(ids()).toEqual(["d1", "w", "g"]);
    return new Promise<void>((resolve) => requestAnimationFrame(() => {
      expect(document.activeElement).toBe(node("w"));
      act(() => state().undo());
      expect(ids()).toEqual(["d1", "g", "w"]);
      resolve();
    }));
  });

  it("duplicates the focused step with Ctrl+D, selecting and focusing the copy", () => {
    render(<AutoPage />);
    act(() => node("w").focus());
    key("w", { key: "d", ctrlKey: true });
    expect(ids()).toHaveLength(4);
    const copy = ids()[3];
    expect(state().selectedNodeId).toBe(copy);
    expect(document.activeElement).toBe(node(copy));
  });

  it("hands focus to the step that takes a deleted one's place, else the one before it", () => {
    render(<AutoPage />);
    act(() => { state().selectNode("d1"); node("d1").focus(); });
    act(() => { state().removeNodeAt("d1"); });
    expect(document.activeElement).toBe(node("g"));
    // the step before the last one is the group's last member.
    act(() => { state().selectNode("w"); node("w").focus(); });
    act(() => { state().removeNodeAt("w"); });
    expect(document.activeElement).toBe(node("c"));
  });

  it("selects a group from its label and from its frame, and the auto from empty space or Start", () => {
    render(<AutoPage />);
    fireEvent.click(node("g"));
    expect(state().selectedNodeId).toBe("g");
    expect(node("g")).toHaveAttribute("aria-pressed", "true");
    fireEvent.click(screen.getByRole("button", { name: "Start: the auto's settings" }));
    expect(state().selectedNodeId).toBeNull();
    fireEvent.click(document.querySelector<HTMLElement>('[data-step-box="g"]')!);
    expect(state().selectedNodeId).toBe("g");
    fireEvent.click(document.querySelector<HTMLElement>("[data-graph-canvas]")!);
    expect(state().selectedNodeId).toBeNull();
  });

  it("lights the step the field or the bar hovers, hovers it from a node, and lights a focused node apart from the pointer", () => {
    render(<AutoPage />);
    act(() => state().setHover("w"));
    expect(node("w")).toHaveAttribute("data-hot");
    fireEvent.mouseEnter(node("d1"));
    expect(state().hoverNodeId).toBe("d1");
    fireEvent.mouseLeave(node("d1"));
    expect(state().hoverNodeId).toBeNull();
    act(() => node("d1").focus());
    expect(state().focusedNodeId).toBe("d1");
    act(() => node("d1").blur());
    expect(state().focusedNodeId).toBeNull();
  });

  it("scrolls a step selected elsewhere into view", () => {
    render(<AutoPage />);
    const scroll = vi.fn();
    node("w").scrollIntoView = scroll;
    act(() => state().selectNode("w"));
    expect(scroll).toHaveBeenCalled();
  });

  it("shows Start and the add button alone for an auto with no steps", () => {
    seed([]);
    render(<AutoPage />);
    expect(screen.getByRole("button", { name: "Start: the auto's settings" })).toBeVisible();
    expect(screen.getByRole("button", { name: "Add a step" })).toBeVisible();
    expect(within(screen.getByTestId("playback-track")).getByText("No steps")).toBeVisible();
  });
});

describe("the add-step menu", () => {
  beforeEach(() => seed(GROUPED));
  const open = () => { fireEvent.click(screen.getByRole("button", { name: "Add step" })); return screen.getByRole("menu", { name: "Add a step" }); };
  const item = (label: string) => within(screen.getByRole("menu", { name: "Add a step" })).getByRole("menuitem", { name: new RegExp(`^${label} (?!to )`) });

  it("offers every kind and group rule, each saying what it adds, with no reactive step", () => {
    render(<AutoPage />);
    const menu = open();
    const items = within(menu).getAllByRole("menuitem").map((entry) => entry.textContent);
    expect(items).toEqual(["DriveFollow a path", "Drive toDrive to one target from wherever the robot is", "Run commandA command from the Library", "Run autoRuns that auto's steps in place",
      "WaitPause for a set time", "WhenCheck a sensor or the match time, then branch", "SequenceSteps run one after another",
      "ParallelAll steps start together", "RaceEnds when the first step finishes", "DeadlineEnds when the leader finishes"]);
    expect(item("Run auto")).toHaveAttribute("title", "An auto cannot contain itself.");
    expect(within(menu).getByText("Then")).toBeVisible();
    expect(within(menu).queryByText(/Conductor|state machine/i)).toBeNull();
  });

  it("says where a step lands for each kind of selection, and puts it there", () => {
    render(<AutoPage />);
    expect(within(open()).getByTestId("add-place")).toHaveTextContent("Adds at the end of the auto");
    fireEvent.keyDown(window, { key: "Escape" });
    act(() => state().selectNode("d1"));
    expect(within(open()).getByTestId("add-place")).toHaveTextContent("Adds after step 1");
    fireEvent.click(item("Wait"));
    expect(ids()[1]).not.toBe("g");
    expect(state().auto!.root.children[1]).toMatchObject({ kind: "wait", seconds: 1 });
    act(() => state().selectNode("g"));
    expect(within(open()).getByTestId("add-place")).toHaveTextContent("Adds at the end of the selected group");
    fireEvent.click(item("Run command"));
    const group = state().auto!.root.children.find((child) => child.id === "g") as Extract<SetlistNode, { kind: "group" }>;
    expect(group.children.at(-1)).toMatchObject({ kind: "command", commandId: "" });
  });

  it("adds a step selected, with focus in its first control", () => {
    render(<AutoPage />);
    open();
    fireEvent.click(item("Drive"));
    const added = state().auto!.root.children.at(-1)!;
    expect(added).toMatchObject({ kind: "composer", composerId: "" });
    expect(state().selectedNodeId).toBe(added.id);
    expect(document.activeElement).toHaveAccessibleName("Path");
  });

  it("walks its items with the arrow keys, Home and End, and closes on Escape, Tab or a press outside, giving Add step its focus back", () => {
    render(<AutoPage />);
    const menu = open();
    expect(document.activeElement).toBe(item("Drive"));
    fireEvent.keyDown(menu, { key: "ArrowDown" });
    expect(document.activeElement).toBe(item("Drive to"));
    fireEvent.keyDown(menu, { key: "End" });
    expect(document.activeElement).toBe(item("Deadline"));
    fireEvent.keyDown(menu, { key: "ArrowDown" });
    expect(document.activeElement).toBe(item("Drive"));
    fireEvent.keyDown(menu, { key: "Home" });
    expect(document.activeElement).toBe(item("Drive"));
    act(() => state().selectNode("w"));
    fireEvent.keyDown(window, { key: "Escape" });
    expect(screen.queryByRole("menu")).toBeNull();
    // Escape closes the menu before the page hears it, so the selection stays.
    expect(state().selectedNodeId).toBe("w");
    expect(document.activeElement).toHaveAccessibleName("Add step");
    fireEvent.keyDown(open(), { key: "Tab" });
    expect(screen.queryByRole("menu")).toBeNull();
    open();
    fireEvent.pointerDown(document.body);
    expect(screen.queryByRole("menu")).toBeNull();
    open();
    fireEvent.click(screen.getByRole("button", { name: "Add step" }));
    expect(screen.queryByRole("menu")).toBeNull();
  });

  it("is off while the code does not parse", () => {
    render(<AutoPage />);
    act(() => state().setCodeBlocked(true, true));
    expect(screen.getByRole("button", { name: "Add step" })).toBeDisabled();
    expect(screen.getByRole("button", { name: /^Add step after/ })).toBeDisabled();
  });

  it("opens from the add button after the last step, adding at the end of the auto", () => {
    render(<AutoPage />);
    act(() => state().selectNode("d1"));
    fireEvent.click(screen.getByRole("button", { name: "Add step after Wait 1 s" }));
    expect(state().selectedNodeId).toBeNull();
    expect(within(screen.getByRole("menu", { name: "Add a step" })).getByTestId("add-place")).toHaveTextContent("Adds at the end of the auto");
  });
});

describe("the step bar and the playback row", () => {
  beforeEach(() => {
    seed(GROUPED);
    act(() => { state().setPlan("a", plan(2)); state().setPlan("b", plan(3)); });
  });
  const bar = (id: string) => screen.getByTestId(`bar-${id}`);

  it("draws one segment per step on the path, sized by its time, with a deadline's other members in a lane under its leader", () => {
    render(<AutoPage />);
    expect(bar("d1")).toHaveTextContent("Pickup2 s");
    expect(bar("lead")).toHaveTextContent("Score3 s");
    expect(bar("c")).toHaveTextContent("Intakeuntil stopped");
    expect(bar("c")).toHaveAttribute("title", "Runs alongside Score; stopped when the leader finishes");
    expect(bar("w")).toHaveTextContent("Wait 1 s1 s");
    const column = (id: string) => bar(id).closest<HTMLElement>("[data-column]")!;
    // each segment asks for its name's room first (segmentBasis), then grows by its time.
    expect(column("d1").style.flex).toMatch(/^2 1 calc/);
    expect(column("lead").style.flex).toMatch(/^3 1 calc/);
    expect(screen.getByTestId("playback-total")).toHaveTextContent(/^6\.000 s$/);
  });

  it("selects the step whose segment is clicked, and lights the hovered one", () => {
    render(<AutoPage />);
    fireEvent.click(bar("c"));
    expect(state().selectedNodeId).toBe("c");
    expect(bar("c")).toHaveAttribute("aria-pressed", "true");
    act(() => state().setHover("w"));
    expect(bar("w")).toHaveAttribute("data-hot");
  });

  function layoutBar() {
    render(<StepsOnly blocked={false} />);
    const track = screen.getByTestId("playback-track");
    Object.assign(track, { setPointerCapture: vi.fn() });
    for (const [index, cell] of [...track.querySelectorAll<HTMLElement>("[data-column]")].entries()) {
      cell.getBoundingClientRect = () => new DOMRect(index * 102, 0, 100, 28);
    }
    return track;
  }

  function pointer(target: Element, type: string, clientX: number, pointerId = 1) {
    const event = new MouseEvent(type, { bubbles: true, clientX });
    Object.defineProperty(event, "pointerId", { value: pointerId });
    fireEvent(target, event);
  }

  it("holds the boundary in each gap while scrubbing across the steps and clamps outside the bar", () => {
    const track = layoutBar();
    pointer(bar("d1"), "pointerdown", 40);
    for (const [x, time] of [[-1, 0], [50, 1], [101, 2], [152, 3.5], [203, 5], [254, 5.5], [310, 6]]) {
      pointer(track, "pointermove", x);
      expect(state().cursorS).toBeCloseTo(time);
    }
    pointer(track, "pointerup", 310);
    expect(state().selectedNodeId).toBeNull();
  });

  it("locates a late step without measuring the entire bar or pausing an already paused auto", () => {
    seed(Array.from({ length: 64 }, (_, i) => wait(`w${i}`)));
    const track = layoutBar();
    const reads = [...track.querySelectorAll<HTMLElement>("[data-column]")].map((cell) => vi.spyOn(cell, "getBoundingClientRect"));
    pointer(bar("w0"), "pointerdown", 10);
    const changed = vi.fn();
    const stop = useAutoEditorStore.subscribe(changed);
    pointer(track, "pointermove", 63 * 102 + 50);
    stop();
    pointer(track, "pointerup", 63 * 102 + 50);
    expect(state().cursorS).toBeCloseTo(63.5);
    expect(changed).toHaveBeenCalledTimes(1);
    expect(reads.reduce((sum, read) => sum + read.mock.calls.length, 0)).toBeLessThanOrEqual(8);
  });

  it("ignores a hover after a press released off the bar", () => {
    const track = layoutBar();
    pointer(bar("d1"), "pointerdown", 40);
    pointer(document.body, "pointerup", 40);
    pointer(track, "pointermove", 152);
    expect(state().cursorS).toBe(0);
    expect(track.setPointerCapture).not.toHaveBeenCalled();
  });

  it.each(["pointercancel", "lostpointercapture", "blur"])("ends the scrub on %s", (cause) => {
    const track = layoutBar();
    pointer(bar("d1"), "pointerdown", 40);
    pointer(track, "pointermove", 50);
    expect(track).toHaveAttribute("data-scrubbing");
    if (cause === "blur") fireEvent(window, new Event("blur"));
    else pointer(track, cause, 50);
    pointer(track, "pointermove", 152);
    expect(track).not.toHaveAttribute("data-scrubbing");
    expect(state().cursorS).toBeCloseTo(1);
  });

  it("keeps the drag with its pointer and accepts the first click on a parallel step after release", () => {
    const track = layoutBar();
    pointer(bar("d1"), "pointerdown", 40);
    pointer(track, "pointermove", 80);
    pointer(track, "pointerup", 80, 2);
    pointer(track, "pointermove", 152);
    expect(state().cursorS).toBeCloseTo(3.5);
    pointer(track, "pointerup", 152);
    expect(track).not.toHaveAttribute("data-scrubbing");
    pointer(bar("c"), "pointerdown", 140);
    pointer(bar("c"), "pointerup", 140);
    fireEvent.click(bar("c"), { detail: 1 });
    expect(state().selectedNodeId).toBe("c");
  });

  it("allows keyboard selection after the playhead is released without a click", () => {
    const track = layoutBar();
    pointer(screen.getByRole("slider", { name: "playback position" }), "pointerdown", 0);
    pointer(track, "pointermove", 50);
    pointer(track, "pointerup", 50);
    fireEvent.click(bar("w"), { detail: 0 });
    expect(state().selectedNodeId).toBe("w");
  });

  it("names a step just selected until the playhead moves, and the step under the playhead from then on", () => {
    render(<AutoPage />);
    act(() => state().selectNode("w"));
    expect(screen.getByTestId("timeline-step")).toHaveTextContent("Step4 · Wait 1 s");
    act(() => state().setCursorS(1));
    expect(screen.getByTestId("timeline-step")).toHaveTextContent("Step1 · Pickup");
  });

  it("samples the pose once while scrubbing through a wait before the first drive", () => {
    seed([wait("pause"), drive("d1")]);
    state().setPlan("a", plan(2));
    render(<StepsOnly blocked={false} />);
    const sample = vi.spyOn(state().timeline, "poseAt");
    act(() => state().setCursorS(0.5));
    expect(sample).toHaveBeenCalledTimes(1);
    expect(screen.getByTestId("playback-stats")).toHaveTextContent(/Position.*1.000, 1.000 m.*Speed.*0.000 m\/s/);
    sample.mockRestore();
  });

  it("reads the position, speed, time left and the total at the playhead, and goes back to the start", () => {
    render(<AutoPage />);
    act(() => state().setCursorS(1));
    expect(screen.getByTestId("playback-clock")).toHaveTextContent(/^1\.000 s$/);
    expect(screen.getByTestId("playback-stats")).toHaveTextContent(/Position.*m/);
    expect(screen.getByTestId("playback-stats")).toHaveTextContent(/Speed.*m\/s/);
    expect(screen.getByTestId("playback-left")).toHaveTextContent(/^5\.000 s left$/);
    fireEvent.click(screen.getByRole("button", { name: "Back to start" }));
    expect(state().cursorS).toBe(0);
  });

  it("scrubs from the playhead with the arrow keys, Home and End, keeping its focus across steps", () => {
    render(<AutoPage />);
    act(() => state().setCursorS(1.95));
    const knob = screen.getByRole("slider", { name: "playback position" });
    act(() => knob.focus());
    fireEvent.keyDown(knob, { key: "ArrowRight" });
    expect(state().cursorS).toBeCloseTo(2.05);
    expect(document.activeElement).toBe(screen.getByRole("slider", { name: "playback position" }));
    fireEvent.keyDown(document.activeElement!, { key: "End" });
    expect(state().cursorS).toBe(6);
    fireEvent.keyDown(document.activeElement!, { key: "Home" });
    expect(state().cursorS).toBe(0);
  });

  it("holds Play and Back to start while the auto is blocked", () => {
    render(<StepsOnly blocked />);
    expect(screen.getByRole("button", { name: "Play auto" })).toBeDisabled();
    expect(screen.getByRole("button", { name: "Back to start" })).toBeDisabled();
  });

  it("leaves a new auto's row blank: no playhead, no clock, nothing to read", () => {
    seed([]);
    render(<AutoPage />);
    expect(screen.queryByRole("slider")).toBeNull();
    expect(screen.getByTestId("playback-clock")).toHaveTextContent("");
    expect(screen.queryByTestId("playback-total")).toBeNull();
  });
});

import { StepsSection, segmentBasis } from "./StepsSection";
function StepsOnly({ blocked }: { blocked: boolean }) {
  return <StepsSection blocked={blocked} />;
}

describe("segmentBasis", () => {
  it("asks for a step's name up to a cap, then its time, swatch and padding", () => {
    expect(segmentBasis("Pick a path", "", false)).toBe("calc(min(11ch, 120px) + 0ch + 16px)");
    expect(segmentBasis("Drive to Depot", "0.7 s", true)).toBe("calc(min(14ch, 120px) + 5ch + 36px)");
  });
});
