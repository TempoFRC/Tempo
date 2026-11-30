import { act, cleanup, fireEvent, render, screen } from "@testing-library/react";
import { afterEach, beforeEach, expect, test, vi } from "vitest";
import { CanvasStage } from "./CanvasStage";
import { AutoCanvas } from "./AutoCanvas";
import { createPlaybackFramePlayer } from "./path/playback";
import { draw } from "./robot/robotArt";
import { useEditorStore } from "../features/paths/pathEditorStore";
import { useAutoEditorStore } from "../features/autos/autoEditorStore";
import { StepsSection } from "../features/autos/StepsSection";
import { advanceAutoPlayback } from "../features/autos/useAutoPlayback";
import { PlaybackBar } from "../features/paths/PlaybackBar";
import { useProjectStore, type PathProject } from "../workspace/projectStore";
import { usePackStore } from "../features/packs/packStore";
import { useBindingsStore } from "../features/bindings/bindingsStore";
import { commandColor } from "../features/bindings/commandColor";
import { setWorkspaceActivity } from "../workspace/activity";

vi.mock("./robot/robotArt", async (original) => ({ ...await original<typeof import("./robot/robotArt")>(), draw: vi.fn() }));
vi.mock("./path/playback", async (original) => {
  const module = await original<typeof import("./path/playback")>();
  return { ...module, createPlaybackFramePlayer: vi.fn(() => {
    const player = module.createPlaybackFramePlayer();
    return { ...player, sample: vi.fn(player.sample) };
  }) };
});
const frames = new Map<number, FrameRequestCallback>();
let next = 0;
const plan = { samples: new Float64Array([0, 1, 2, 0, 1, 1, 2, 2, 0, 1, 2, 3, 2, 0, 0]), count: 3, stride: 5, duration: 2 };
const path: PathProject = { id: "path", name: "Path", createdAt: 0, updatedAt: 0, fieldLen: 16, fieldWid: 8, maxV: 4, maxA: 3, maxC: 8,
  waypoints: [{ id: "a", x: 1, y: 2, heading: { fixedRad: 0 } }, { id: "b", x: 3, y: 2, heading: "any",
    events: [{ id: "event", name: "Intake", phase: "during" }] }] };
const frame = (time: number) => act(() => {
  const callbacks = [...frames.values()]; frames.clear();
  callbacks.forEach((callback) => callback(time));
});
const cue = () => vi.mocked(draw).mock.calls.filter((call) => call[6]?.commandFlash).at(-1)![6]!.commandFlash!;

beforeEach(() => {
  next = 0; frames.clear(); vi.mocked(draw).mockClear(); vi.mocked(createPlaybackFramePlayer).mockClear();
  vi.stubGlobal("requestAnimationFrame", (callback: FrameRequestCallback) => { frames.set(++next, callback); return next; });
  vi.stubGlobal("cancelAnimationFrame", (id: number) => frames.delete(id));
  vi.spyOn(HTMLCanvasElement.prototype, "getBoundingClientRect").mockReturnValue(new DOMRect(0, 0, 800, 600));
  useProjectStore.setState({ ...useProjectStore.getInitialState(), paths: { path } }, true);
  usePackStore.setState(usePackStore.getInitialState(), true);
  useEditorStore.setState(useEditorStore.getInitialState(), true);
  useAutoEditorStore.setState(useAutoEditorStore.getInitialState(), true);
  useBindingsStore.setState({ ...useBindingsStore.getInitialState(), bindings: { version: 1, sensors: [], commands: [
    { id: "intake", label: "Intake", effect: { kind: "none" }, driveOwnership: "none", codeRefs: { java: "intake", python: "intake", cpp: "intake" } },
  ] } }, true);
});
afterEach(() => { cleanup(); setWorkspaceActivity("workspace"); vi.restoreAllMocks(); vi.unstubAllGlobals(); });

test.each(["path", "auto"].flatMap((view) => [false, true].map((reduced) => ({ view, reduced })) ))(
  "$view draws command cues and observes reduced motion=$reduced", ({ view, reduced }) => {
    vi.stubGlobal("matchMedia", (query: string) => ({ matches: query === "(prefers-reduced-motion: reduce)" && reduced,
      addEventListener() {}, removeEventListener() {} }));
    if (view === "path") {
      useEditorStore.getState().loadProject(path);
      useEditorStore.getState().setPlan(plan);
      render(<CanvasStage />);
    } else {
      const auto = useProjectStore.getState().newAuto("Auto");
      useProjectStore.getState().updateAuto(auto.id, { root: { id: "root", kind: "group", type: "sequence", children: [
        { id: "drive", kind: "composer", composerId: "path" },
      ] } });
      useAutoEditorStore.getState().loadAuto(auto.id);
      useAutoEditorStore.getState().setPlan("path", plan);
      render(<AutoCanvas />);
    }
    const store = view === "path" ? useEditorStore : useAutoEditorStore;
    frame(0);
    act(() => store.getState().setPlaying(true));
    frame(0);
    expect(cue()).toEqual({ color: commandColor("intake"), alpha: reduced ? 0.2 : 0.7 });
    const retained = cue();
    act(() => {
      if (view === "path") useEditorStore.getState().setCursorT(1);
      else useAutoEditorStore.getState().setCursorS(1);
    });
    frame(1);
    expect(cue()).toBe(retained);
    expect(cue().alpha).toBe(0.2);
    act(() => {
      store.getState().setPlaying(false);
      if (view === "path") useEditorStore.getState().setCursorT(0);
      else useAutoEditorStore.getState().setCursorS(0);
    });
    frame(2);
    expect(retained.alpha).toBe(0);
  },
);

test("auto playback reads saved hooks when a live plan carries stale events", () => {
  useProjectStore.setState({ paths: { path: { ...path, waypoints: path.waypoints.map((waypoint) => ({ ...waypoint, events: [] })) } } });
  const auto = useProjectStore.getState().newAuto("Auto");
  useProjectStore.getState().updateAuto(auto.id, { root: { id: "root", kind: "group", type: "sequence", children: [
    { id: "drive", kind: "composer", composerId: "path" },
  ] } });
  useAutoEditorStore.getState().loadAuto(auto.id);
  useAutoEditorStore.getState().setLivePlan("path", plan, path);
  render(<AutoCanvas />);
  act(() => useAutoEditorStore.getState().setPlaying(true));
  frame(0);
  expect(cue().alpha).toBe(0);
  expect(useAutoEditorStore.getState().timeline.commands).toEqual([]);
  expect(useAutoEditorStore.getState().livePaths.get("path")!.waypoints[1].events).toHaveLength(1);
  expect(useProjectStore.getState().paths.path.waypoints[1].events).toEqual([]);
});

test("practice playback preserves the final command flash", () => {
  setWorkspaceActivity("practice");
  const ending = structuredClone(path);
  ending.waypoints[1].events![0].phase = "after";
  useEditorStore.getState().loadProject(ending);
  useEditorStore.getState().setPlan(plan);
  render(<CanvasStage />);
  frame(1);
  act(() => useEditorStore.getState().setPlaying(true));
  frame(2001);
  frame(2001);
  expect(cue().color).toBe(commandColor("intake"));
  expect(cue().alpha).toBeGreaterThan(0);
  expect(useEditorStore.getState().cursorT).toBe(plan.duration);
  expect(useEditorStore.getState().playing).toBe(false);
  frame(3001);
  expect(useEditorStore.getState().cursorT).toBe(plan.duration);
  expect(cue().alpha).toBe(0);
});

test.each([false, true])("stationary autos draw their own command at its start with practice=%s", (practice) => {
  setWorkspaceActivity(practice ? "practice" : "workspace");
  const auto = useProjectStore.getState().newAuto("Stationary");
  useProjectStore.getState().updateAuto(auto.id, { startPose: { x: 4, y: 3, headingRad: 0.2 },
    root: { kind: "group", id: "root", type: "sequence", children: [
      { kind: "wait", id: "wait", seconds: 0.5 }, { kind: "command", id: "collect", commandId: "intake", estDurationS: 1 },
    ] } });
  useAutoEditorStore.getState().loadAuto(auto.id);
  render(<AutoCanvas />);
  frame(0);
  act(() => { useAutoEditorStore.getState().setPlaying(true); useAutoEditorStore.getState().setCursorS(0.49); });
  frame(100);
  expect(cue().alpha).toBe(0);
  const unlit = vi.mocked(draw).mock.calls.at(-1)!;
  act(() => useAutoEditorStore.getState().setCursorS(0.5));
  frame(116);
  expect(cue().alpha).toBeGreaterThan(0);
  const lit = vi.mocked(draw).mock.calls.at(-1)!;
  expect(lit.slice(1, 5)).toEqual(unlit.slice(1, 5));
  expect(useAutoEditorStore.getState().timeline.poseAt(0.5)).toEqual({ x: 4, y: 3, headingRad: 0.2, speed: 0 });
});

test.each([null, { x: 0, y: 0, headingRad: 0 }])("instant commands play and fade at time zero with start pose %j", (startPose) => {
  const auto = useProjectStore.getState().newAuto("Instant");
  useProjectStore.getState().updateAuto(auto.id, { startPose, root: { kind: "group", id: "root", type: "sequence", children: [
    { kind: "command", id: "collect", commandId: "intake" },
  ] } });
  useAutoEditorStore.getState().loadAuto(auto.id);
  render(<><AutoCanvas /><StepsSection blocked={false} /></>);
  frame(0);
  const flash = vi.mocked(createPlaybackFramePlayer).mock.results[0].value.frame.flash;
  const play = screen.getByRole("button", { name: "Play auto" });
  expect(play).toBeEnabled();
  fireEvent.click(play);
  frame(10);
  expect(flash.alpha).toBeGreaterThan(0);
  frame(26);
  expect(useAutoEditorStore.getState().playing).toBe(false);
  expect(flash.alpha).toBeGreaterThan(0);
  frame(700);
  expect(flash.alpha).toBe(0);
  if (startPose) expect(cue()).toBe(flash);
  else expect(draw).not.toHaveBeenCalled();
});

const seekKinds = ["forward", "backward", "track", "scrub", "Home", "End", "PageUp", "PageDown", "ArrowRight", "ArrowLeft", "alliance", "path"] as const;
test.each(["path", "auto"].flatMap((view) => seekKinds.map((kind) => ({ view, kind }))))(
  "$view samples the destination without replaying skipped commands after $kind", ({ view, kind }) => {
    const triggered = structuredClone(path);
    triggered.waypoints[1].events = [{ id: "event", name: "Intake", phase: "at", fraction: 0.25 }];
    useProjectStore.setState({ paths: { path: triggered } });
    if (view === "path") {
      useEditorStore.getState().loadProject(triggered);
      useEditorStore.getState().setPlan(plan);
      render(<><CanvasStage /><PlaybackBar /></>);
    } else {
      const auto = useProjectStore.getState().newAuto("Auto");
      useProjectStore.getState().updateAuto(auto.id, { root: { kind: "group", id: "root", type: "sequence", children: [{ kind: "composer", id: "drive", composerId: "path" }] } });
      useAutoEditorStore.getState().loadAuto(auto.id);
      useAutoEditorStore.getState().setPlan("path", plan);
      render(<><AutoCanvas /><StepsSection blocked={false} /></>);
    }
    const setPlaying = (playing: boolean) => (view === "path" ? useEditorStore : useAutoEditorStore).getState().setPlaying(playing);
    const seek = (time: number) => view === "path" ? useEditorStore.getState().setCursorT(time) : useAutoEditorStore.getState().setCursorS(time);
    frame(1000);
    act(() => setPlaying(true));
    frame(1000); frame(1400);
    expect(cue().alpha).toBe(0);
    const knob = screen.getByRole("slider", { name: "playback position" });
    if (kind === "track" || kind === "scrub") {
      const track = screen.getByTestId("playback-track");
      Object.assign(track, { setPointerCapture: vi.fn(), getBoundingClientRect: () => new DOMRect(0, 0, 224, 60) });
      fireEvent(track, new MouseEvent("pointerdown", { bubbles: true, clientX: kind === "scrub" ? 52 : 162 }));
      if (kind === "scrub") fireEvent(track, new MouseEvent("pointermove", { bubbles: true, clientX: 162 }));
      fireEvent(track, new MouseEvent("pointerup", { bubbles: true }));
    } else if (["Home", "End", "PageUp", "PageDown", "ArrowRight", "ArrowLeft"].includes(kind)) {
      fireEvent.keyDown(knob, { key: kind, shiftKey: true });
    } else act(() => {
      if (kind === "alliance") {
        useProjectStore.getState().updatePath("path", { origin: "red" });
        if (view === "auto") useAutoEditorStore.getState().rebuildTimeline();
      } else if (kind === "path") {
        const replacement = { ...triggered, id: "other", name: "Other" };
        useProjectStore.setState({ paths: { path: triggered, other: replacement } });
        if (view === "path") {
          useEditorStore.getState().loadProject(replacement);
          useEditorStore.getState().setPlan(plan);
        } else {
          const auto = useProjectStore.getState().newAuto("Other");
          useProjectStore.getState().updateAuto(auto.id, { root: { kind: "group", id: "root", type: "sequence", children: [{ kind: "composer", id: "other-drive", composerId: "other" }] } });
          useAutoEditorStore.getState().loadAuto(auto.id);
          useAutoEditorStore.getState().setPlan("other", plan);
        }
      }
      // Programmatic seeks can leave playback enabled.
      seek(kind === "backward" ? 0.1 : 1.5);
    });
    frame(1416);
    expect(cue().alpha).toBe(0);
    frame(1432);
    expect(cue().alpha).toBe(0);
  },
);

test.each([{ view: "path", clockFirst: false }, { view: "auto", clockFirst: false }, { view: "auto", clockFirst: true }])(
  "$view flashes a command crossed by an elapsed final frame with clockFirst=$clockFirst", ({ view, clockFirst }) => {
  const triggered = structuredClone(path);
  triggered.waypoints[1].events = [{ id: "event", name: "Intake", phase: "at", fraction: 0.25 }];
  useProjectStore.setState({ paths: { path: triggered } });
  if (view === "path") {
    setWorkspaceActivity("practice");
    useEditorStore.getState().loadProject(triggered);
    useEditorStore.getState().setPlan(plan);
    render(<CanvasStage />);
  } else {
    const auto = useProjectStore.getState().newAuto("Auto");
    useProjectStore.getState().updateAuto(auto.id, { root: { kind: "group", id: "root", type: "sequence", children: [{ kind: "composer", id: "drive", composerId: "path" }] } });
    useAutoEditorStore.getState().loadAuto(auto.id);
    useAutoEditorStore.getState().setLivePlan("path", plan, { ...triggered });
    render(<><AutoCanvas /><StepsSection blocked={false} /></>);
  }
  frame(1000);
  act(() => (view === "path" ? useEditorStore : useAutoEditorStore).getState().setPlaying(true));
  frame(1000); frame(1400);
  expect(cue().alpha).toBe(0);
  if (clockFirst) act(() => { advanceAutoPlayback(3000); });
  frame(3000);
  expect(cue().alpha).toBeGreaterThan(0);
});

test("a loop wrap cannot replay a command from the completed loop", () => {
  const triggered = structuredClone(path);
  triggered.waypoints[1].events = [{ id: "event", name: "Intake", phase: "at", fraction: 0.25 }];
  useEditorStore.getState().loadProject(triggered);
  useEditorStore.getState().setPlan(plan);
  render(<CanvasStage />);
  frame(1000);
  act(() => useEditorStore.getState().setPlaying(true));
  frame(1400);
  frame(4450);
  expect(useEditorStore.getState().cursorT).toBeCloseTo(1.45);
  expect(cue().alpha).toBe(0);
  frame(4500);
  expect(useEditorStore.getState().cursorT).toBeCloseTo(1.5);
  expect(cue().alpha).toBe(0);
});

test.each(["path", "auto"])("%s discards elapsed time from the previous alliance or document", (view) => {
  const triggered = structuredClone(path);
  triggered.waypoints[1].events = [{ id: "event", name: "Intake", phase: "at", fraction: 0.25 }];
  useProjectStore.setState({ paths: { path: triggered } });
  if (view === "path") {
    useEditorStore.getState().loadProject(triggered);
    useEditorStore.getState().setPlan(plan);
    render(<CanvasStage />);
  } else {
    const auto = useProjectStore.getState().newAuto("Auto");
    useProjectStore.getState().updateAuto(auto.id, { root: { kind: "group", id: "root", type: "sequence", children: [{ kind: "composer", id: "drive", composerId: "path" }] } });
    useAutoEditorStore.getState().loadAuto(auto.id);
    useAutoEditorStore.getState().setPlan("path", plan);
    render(<><AutoCanvas /><StepsSection blocked={false} /></>);
  }
  const store = view === "path" ? useEditorStore : useAutoEditorStore;
  const cursor = () => view === "path" ? useEditorStore.getState().cursorT : useAutoEditorStore.getState().cursorS;
  frame(1000);
  act(() => store.getState().setPlaying(true));
  frame(1000); frame(1400);
  expect(cursor()).toBeCloseTo(0.4);
  act(() => {
    useProjectStore.getState().updatePath("path", { origin: "red" });
    if (view === "auto") useAutoEditorStore.getState().rebuildTimeline();
  });
  frame(2900);
  expect(cursor()).toBeCloseTo(0.4);
  expect(cue().alpha).toBe(0);
  act(() => {
    if (view === "path") useEditorStore.getState().loadProject({ ...triggered, id: "other" });
    else useAutoEditorStore.getState().loadAuto(useAutoEditorStore.getState().auto!.id);
    if (view === "path") useEditorStore.getState().setPlan(plan);
    else useAutoEditorStore.getState().setPlan("path", plan);
    store.getState().setPlaying(true);
  });
  frame(4400);
  expect(cursor()).toBe(0);
  expect(cue().alpha).toBe(0);
});


test.each(["path", "auto"])("%s skips frame sampling on unchanged paused RAFs", (view) => {
  if (view === "path") {
    useEditorStore.getState().loadProject(path);
    useEditorStore.getState().setPlan(plan);
    render(<CanvasStage />);
  } else {
    const auto = useProjectStore.getState().newAuto("Auto");
    useProjectStore.getState().updateAuto(auto.id, { root: { kind: "group", id: "root", type: "sequence", children: [{ kind: "composer", id: "drive", composerId: "path" }] } });
    useAutoEditorStore.getState().loadAuto(auto.id);
    useAutoEditorStore.getState().setPlan("path", plan);
    render(<><AutoCanvas /><StepsSection blocked={false} /></>);
  }
  frame(1000);
  const player = vi.mocked(createPlaybackFramePlayer).mock.results.at(-1)!.value as ReturnType<typeof createPlaybackFramePlayer>;
  act(() => (view === "path" ? useEditorStore : useAutoEditorStore).getState().setPlaying(true));
  frame(1000);
  const sampledFrames = new Set(), poses = new Set();
  for (let i = 1; i <= 100; i++) {
    frame(1000 + i * 10);
    sampledFrames.add(player.frame); poses.add(player.frame.pose);
  }
  expect(sampledFrames.size).toBe(1);
  expect(poses.size).toBe(1);
  act(() => (view === "path" ? useEditorStore : useAutoEditorStore).getState().setPlaying(false));
  frame(2001);
  const count = vi.mocked(player.sample).mock.calls.length;
  for (let i = 0; i < 100; i++) frame(2002 + i * 16);
  expect(player.sample).toHaveBeenCalledTimes(count);
  act(() => {
    if (view === "path") useEditorStore.getState().setCursorT(0.4);
    else useAutoEditorStore.getState().setCursorS(0.4);
  });
  frame(4000);
  expect(player.sample).toHaveBeenCalledTimes(count + 1);
  expect(poses.has(player.frame.pose)).toBe(true);
});
