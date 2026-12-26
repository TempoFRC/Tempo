import { beforeEach, vi } from "vitest";
import { act, render, screen, fireEvent } from "@testing-library/react";
import { usePlaybackPrefs } from "../../components/playback/playbackPrefs";
import { selectOption } from "../../test/select";
import { PlaybackBar } from "./PlaybackBar";
import { useEditorStore } from "./pathEditorStore";
import { usePoseStore } from "../poses/poseStore";
import { readFileSync } from "node:fs";
import { dirname, join } from "node:path";
import { fileURLToPath } from "node:url";

/** the timeline's stylesheet, whose width rules jsdom does not lay out. */
const timelineCss = readFileSync(join(dirname(fileURLToPath(import.meta.url)), "timeline.css"), "utf8");

const PLAN = { samples: new Float64Array([0,1,1,0,0, 2,5,4,0,3]), stride: 5, count: 2, duration: 2 };
// three waypoints along y=1: leg 1 takes 1 s, leg 2 takes 2 s.
const THREE = [
  { id: "a", x: 1, y: 1, heading: { fixedRad: 0 } as const },
  { id: "b", x: 3, y: 1, heading: "any" as const },
  { id: "c", x: 5, y: 1, heading: "any" as const },
];
const PLAN3 = { samples: new Float64Array([0,1,1,0,0, 1,3,1,0,2, 3,5,1,0,0]), stride: 5, count: 3, duration: 3 };
const grow = (el: HTMLElement) => parseFloat(el.style.flexGrow);
/** the leg row laid out `width` px wide from x = 0. */
function layout(width: number) {
  const track = screen.getByTestId("playback-track");
  Object.assign(track, { setPointerCapture: vi.fn(),
    getBoundingClientRect: () => ({ left: 0, top: 0, right: width, bottom: 28, width, height: 28, x: 0, y: 0 }) });
  return track;
}

beforeEach(() => {
  useEditorStore.setState(useEditorStore.getInitialState(), true);
  usePlaybackPrefs.setState(usePlaybackPrefs.getInitialState(), true);
  usePoseStore.setState(usePoseStore.getInitialState(), true);
});

test("play button toggles playing, and the timeline is a labelled region", () => {
  useEditorStore.setState({ plan: PLAN });
  render(<PlaybackBar />);
  expect(screen.getByRole("region", { name: "Timeline" })).toHaveAttribute("data-testid", "path-timeline");
  fireEvent.click(screen.getByRole("button", { name: "play" }));
  expect(useEditorStore.getState().playing).toBe(true);
  expect(screen.getByRole("button", { name: "pause" })).toBeInTheDocument();
});

test("Back to start puts the playhead at zero and pauses", () => {
  useEditorStore.setState({ plan: PLAN, cursorT: 1.4, playing: true });
  render(<PlaybackBar />);
  fireEvent.click(screen.getByRole("button", { name: "Back to start" }));
  expect(useEditorStore.getState()).toMatchObject({ cursorT: 0, playing: false });
});

test("reads the time, the time left and the plan's length to three places", () => {
  useEditorStore.setState({ plan: PLAN, cursorT: 0.5 });
  render(<PlaybackBar />);
  expect(screen.getByTestId("playback-clock")).toHaveTextContent(/^0.500 s$/);
  expect(screen.getByTestId("playback-left")).toHaveTextContent(/^1.500 s left$/);
  expect(screen.getByTestId("playback-total")).toHaveTextContent(/^2.000 s$/);
});

test("the readouts keep their width as the playhead moves", () => {
  useEditorStore.setState({ plan: PLAN3, waypoints: THREE, cursorT: 0 });
  render(<PlaybackBar />);
  const numbers = () => [...screen.getByTestId("path-timeline").querySelectorAll<HTMLElement>(".playback-steady")];
  const widths = numbers().map((element) => element.style.minWidth);
  expect(widths).toHaveLength(6);
  for (const t of [0.123, 1, 2.5, 3]) {
    act(() => useEditorStore.setState({ cursorT: t }));
    expect(numbers().map((element) => element.style.minWidth)).toEqual(widths);
    for (const element of numbers()) expect(element.textContent).toMatch(/^-?\d+\.\d{3}$/);
  }
});

test("the step buttons jump between waypoint arrivals and pause", () => {
  useEditorStore.setState({ plan: { ...PLAN3, waypointTimes: new Float64Array([0, 1, 3]) }, waypoints: THREE, cursorT: 0.4, playing: true });
  render(<PlaybackBar />);
  fireEvent.click(screen.getByRole("button", { name: "Next waypoint" }));
  expect(useEditorStore.getState()).toMatchObject({ cursorT: 1, playing: false });
  fireEvent.click(screen.getByRole("button", { name: "Next waypoint" }));
  expect(useEditorStore.getState().cursorT).toBe(3);
  expect(screen.getByRole("button", { name: "Next waypoint" })).toBeDisabled();
  fireEvent.click(screen.getByRole("button", { name: "Previous waypoint" }));
  expect(useEditorStore.getState().cursorT).toBe(1);
  fireEvent.click(screen.getByRole("button", { name: "Previous waypoint" }));
  expect(useEditorStore.getState().cursorT).toBe(0);
  expect(screen.getByRole("button", { name: "Previous waypoint" })).toBeDisabled();
});

test("Loop and the playback speed are shared choices of the timeline", () => {
  useEditorStore.setState({ plan: PLAN });
  render(<PlaybackBar />);
  const loop = screen.getByRole("button", { name: "Loop" });
  expect(loop).toHaveAttribute("aria-pressed", "true");
  fireEvent.click(loop);
  expect(usePlaybackPrefs.getState().loop).toEqual({ path: false, auto: false });
  expect(loop).toHaveAttribute("aria-pressed", "false");
  selectOption(screen.getByLabelText("Playback speed"), "2");
  expect(usePlaybackPrefs.getState().speed).toBe(2);
});

test("a press along the row off a bar seeks cursorT and pauses", () => {
  useEditorStore.setState({ plan: PLAN, playing: true });
  render(<PlaybackBar />);
  const track = layout(200);
  fireEvent(track, new MouseEvent("pointerdown", { bubbles: true, clientX: 100, button: 0 }));
  const s = useEditorStore.getState();
  expect(s.playing).toBe(false);
  expect(s.cursorT).toBeCloseTo(1.0, 3);
});

test("a drag along the bars seeks, and its release selects no leg", () => {
  useEditorStore.setState({ plan: PLAN3, waypoints: THREE, cursorT: 0.5 });
  render(<PlaybackBar />);
  const track = layout(300);
  const bar = screen.getByTestId("leg-bar-2");
  fireEvent(bar, new MouseEvent("pointerdown", { bubbles: true, clientX: 150, button: 0 }));
  // a press that has not moved yet leaves the playhead for the click.
  expect(useEditorStore.getState().cursorT).toBe(0.5);
  fireEvent(track, new MouseEvent("pointermove", { bubbles: true, clientX: 250 }));
  expect(useEditorStore.getState().cursorT).toBeCloseTo(2.5, 3);
  fireEvent(track, new MouseEvent("pointerup", { bubbles: true, clientX: 250 }));
  fireEvent.click(bar, { detail: 1 });
  expect(useEditorStore.getState().selected).toBeNull();
});

test("the first waypoint click after dragging the playhead selects the waypoint", () => {
  useEditorStore.setState({ plan: PLAN3, waypoints: THREE });
  render(<PlaybackBar />);
  const track = layout(300), bar = screen.getByTestId("leg-bar-2");
  const knob = screen.getByRole("slider", { name: "playback position" });
  fireEvent(knob, new MouseEvent("pointerdown", { bubbles: true, clientX: 0 }));
  fireEvent(track, new MouseEvent("pointermove", { bubbles: true, clientX: 100 }));
  fireEvent(track, new MouseEvent("pointerup", { bubbles: true, clientX: 100 }));
  fireEvent(bar, new MouseEvent("pointerdown", { bubbles: true, clientX: 150 }));
  fireEvent(bar, new MouseEvent("pointerup", { bubbles: true, clientX: 150 }));
  fireEvent.click(bar, { detail: 1 });
  expect(useEditorStore.getState().selected).toBe(2);
});

test("a press on a bar leaves the pointer with the bar until a drag scrubs, so its click selects the waypoint", () => {
  useEditorStore.setState({ plan: PLAN3, waypoints: THREE, cursorT: 0.5 });
  render(<PlaybackBar />);
  const track = layout(300);
  const bar = screen.getByTestId("leg-bar-2");
  fireEvent(bar, new MouseEvent("pointerdown", { bubbles: true, clientX: 150, button: 0 }));
  expect(track.setPointerCapture).not.toHaveBeenCalled();
  fireEvent(track, new MouseEvent("pointerup", { bubbles: true, clientX: 150 }));
  fireEvent.click(bar);
  expect(useEditorStore.getState().selected).toBe(2);
  fireEvent(bar, new MouseEvent("pointerdown", { bubbles: true, clientX: 150, button: 0 }));
  fireEvent(track, new MouseEvent("pointermove", { bubbles: true, clientX: 200 }));
  expect(track.setPointerCapture).toHaveBeenCalledTimes(1);
});

test("a press on a bar released outside the timeline leaves no drag behind for a later hover", () => {
  useEditorStore.setState({ plan: PLAN3, waypoints: THREE, cursorT: 0.5 });
  render(<PlaybackBar />);
  const track = layout(300);
  fireEvent(screen.getByTestId("leg-bar-2"), new MouseEvent("pointerdown", { bubbles: true, clientX: 150, button: 0 }));
  fireEvent(document.body, new MouseEvent("pointerup", { bubbles: true, clientX: 150 }));
  fireEvent(track, new MouseEvent("pointermove", { bubbles: true, clientX: 250 }));
  expect(useEditorStore.getState().cursorT).toBe(0.5);
  expect(track.setPointerCapture).not.toHaveBeenCalled();
});

test("the playhead steps from the keyboard", () => {
  useEditorStore.setState({ plan: PLAN, playing: true });
  render(<PlaybackBar />);
  const knob = screen.getByRole("slider", { name: "playback position" });
  fireEvent.keyDown(knob, { key: "ArrowRight" });
  expect(useEditorStore.getState().playing).toBe(false);
  expect(useEditorStore.getState().cursorT).toBeCloseTo(0.1, 5);
  fireEvent.keyDown(knob, { key: "End" });
  expect(useEditorStore.getState().cursorT).toBe(2);
});

test("blank with no plan: no playhead, clock or readouts, and no bars with no legs", () => {
  render(<PlaybackBar />);
  expect(screen.queryByRole("slider", { name: "playback position" })).toBeNull();
  expect(screen.getByTestId("playback-clock")).toBeEmptyDOMElement();
  expect(screen.getByTestId("playback-stats")).toBeEmptyDOMElement();
  expect(screen.queryByTestId("playback-left")).toBeNull();
  expect(screen.queryByTestId("leg-bars")).toBeNull();
  expect(screen.getByRole("button", { name: "play" })).toBeDisabled();
  expect(screen.getByRole("button", { name: "Back to start" })).toBeDisabled();
});

test("reads Position and Speed, Position left out when the field column leaves the timeline under 820 px", () => {
  useEditorStore.setState({ plan: PLAN });
  render(<PlaybackBar />);
  const stats = screen.getByTestId("playback-stats");
  expect(stats.querySelector(".path-timeline__stat--position")).toHaveTextContent(/^Position/);
  expect(stats.querySelector(".path-timeline__stat--speed")).toHaveTextContent(/^Speed/);
  expect(timelineCss).toMatch(/@container path-timeline \(max-width: 820px\) \{ \.path-timeline__stat--position \{ display: none; \} \}/);
});

test("one bar per leg, as wide as its share of the plan and named for its waypoint; clicking selects it", () => {
  useEditorStore.setState({ plan: PLAN3, waypoints: THREE });
  render(<PlaybackBar />);
  const b1 = screen.getByTestId("leg-bar-1"), b2 = screen.getByTestId("leg-bar-2");
  expect(screen.queryByTestId("leg-bar-0")).toBeNull();
  expect(grow(b2) / grow(b1)).toBeCloseTo(2, 2);
  expect(b1).toHaveTextContent(/^Waypoint 1\s*1 s$/);
  expect(b2).toHaveTextContent(/^Waypoint 2\s*2 s$/);
  expect(b1).toHaveAttribute("aria-selected", "false");
  fireEvent.click(b2);
  expect(useEditorStore.getState().selected).toBe(2);
  expect(screen.getByTestId("leg-bar-2")).toHaveAttribute("aria-selected", "true");
  expect(timelineCss).toMatch(/\.path-timeline__leg\[aria-selected="true"\] \{ box-shadow: inset 0 0 0 1px var\(--tempo-accent\); \}/);
});

test("a leg to a saved waypoint takes its name", () => {
  const pose = usePoseStore.getState().newPose("Pickup", { x: 3, y: 1, headingRad: 0 });
  useEditorStore.setState({ plan: PLAN3, waypoints: [THREE[0], { ...THREE[1], poseId: pose.id }, THREE[2]] });
  render(<PlaybackBar />);
  expect(screen.getByTestId("leg-bar-1")).toHaveTextContent(/^Pickup/);
});

test("the playhead sits at its share of the row, past the gaps before its bar", () => {
  useEditorStore.setState({ plan: PLAN3, waypoints: THREE, cursorT: 1.5 });
  render(<PlaybackBar />);
  expect(screen.getByRole("slider", { name: "playback position" }).style.left).toBe("calc(2px + 0.5 * (100% - 2px))");
});

test("bars share hover with the list and canvas", () => {
  useEditorStore.setState({ plan: PLAN3, waypoints: THREE });
  render(<PlaybackBar />);
  fireEvent.mouseEnter(screen.getByTestId("leg-bar-1"));
  expect(useEditorStore.getState().hover).toEqual({ kind: "wp", index: 1 });
  fireEvent.mouseLeave(screen.getByTestId("leg-bar-1"));
  expect(useEditorStore.getState().hover).toBeNull();
});

test("until the plan lands the bars share the row evenly", () => {
  useEditorStore.setState({ plan: null, waypoints: THREE });
  render(<PlaybackBar />);
  expect(screen.getByTestId("leg-bars")).toHaveAttribute("data-skeleton", "true");
  expect(grow(screen.getByTestId("leg-bar-1"))).toBe(grow(screen.getByTestId("leg-bar-2")));
});
