import { act, cleanup, render } from "@testing-library/react";
import { afterEach, beforeEach, describe, expect, test, vi } from "vitest";
import { AutoCanvas, useAutoUnderlay } from "./AutoCanvas";
import { CanvasStage } from "./CanvasStage";
import { PackCanvas } from "./PackCanvas";
import { PoseCanvas } from "./PoseCanvas";
import { draw as drawRobot } from "./robot/robotArt";
import { drawFieldBackdrop } from "./field/fieldRender";
import { FieldThumb } from "../features/home/FieldThumb";
import { PackThumb } from "../features/packs/PackThumb";
import { RobotDiagram } from "../features/robot/RobotDiagram";
import { activeTheme } from "../features/colors/colorStore";
import { rgba } from "../features/colors/theme";
import { useAutoEditorStore } from "../features/autos/autoEditorStore";
import { connectorKey } from "../features/autos/connectors";
import { useEditorStore } from "../features/paths/pathEditorStore";
import { usePoseEditorStore } from "../features/poses/poseEditorStore";
import { usePoseStore } from "../features/poses/poseStore";
import { usePackEditorStore } from "../features/packs/packEditorStore";
import { packDocView, usePackStore } from "../features/packs/packStore";
import { useRobotStore } from "../features/robot/robotStore";
import { useSettingsStore } from "../features/settings/settingsStore";
import { useBindingsStore } from "../features/bindings/bindingsStore";
import { useProjectStore, type PathProject } from "../workspace/projectStore";
import { setWorkspaceActivity } from "../workspace/activity";
import type { PlanResult } from "../planner/types";
import { recordCanvases, type CanvasRecording } from "../test/recordingCanvas";

vi.mock("./field/fieldRender", () => ({ drawFieldBackdrop: vi.fn() }));
vi.mock("./robot/robotArt", async (original) => {
  const module = await original<typeof import("./robot/robotArt")>();
  return { ...module, draw: vi.fn(module.draw) };
});

const emptyPlan: PlanResult = { samples: new Float64Array(), count: 0, stride: 5, duration: 0 };
const plan: PlanResult = { samples: new Float64Array([0, 2, 3, 0, 1, 1, 4, 3, 0, 1, 2, 6, 3, 0, 0]),
  count: 3, stride: 5, duration: 2 };
const path: PathProject = { id: "route", name: "Route", createdAt: 0, updatedAt: 0,
  fieldLen: 16, fieldWid: 8, maxV: 4, maxA: 3, maxC: 8,
  waypoints: [{ x: 2, y: 3, heading: { fixedRad: 0 } }, { x: 6, y: 3, heading: "any" }] };
const frames = new Map<number, FrameRequestCallback>();
let frameId = 0;
let recording: CanvasRecording;

beforeEach(() => {
  localStorage.clear();
  frames.clear(); frameId = 0;
  vi.clearAllMocks();
  vi.stubGlobal("requestAnimationFrame", (callback: FrameRequestCallback) => { frames.set(++frameId, callback); return frameId; });
  vi.stubGlobal("cancelAnimationFrame", (id: number) => frames.delete(id));
  vi.spyOn(HTMLCanvasElement.prototype, "getBoundingClientRect").mockReturnValue(new DOMRect(0, 0, 800, 600));
  vi.spyOn(window, "devicePixelRatio", "get").mockReturnValue(1);
  recording = recordCanvases();
  useEditorStore.setState(useEditorStore.getInitialState(), true);
  useAutoEditorStore.setState(useAutoEditorStore.getInitialState(), true);
  useProjectStore.setState(useProjectStore.getInitialState(), true);
  usePoseStore.setState(usePoseStore.getInitialState(), true);
  usePoseEditorStore.setState(usePoseEditorStore.getInitialState(), true);
  usePackStore.setState(usePackStore.getInitialState(), true);
  usePackEditorStore.setState(usePackEditorStore.getInitialState(), true);
  useRobotStore.setState(useRobotStore.getInitialState(), true);
  useSettingsStore.setState(useSettingsStore.getInitialState(), true);
  useBindingsStore.setState(useBindingsStore.getInitialState(), true);
});

afterEach(() => {
  cleanup();
  setWorkspaceActivity("workspace");
  vi.restoreAllMocks(); vi.unstubAllGlobals();
});

function drawFrame() {
  act(() => {
    const callbacks = [...frames.values()]; frames.clear();
    callbacks.forEach((callback) => callback(16));
  });
}

function sizeContainer(element: HTMLElement) {
  Object.defineProperties(element, {
    clientWidth: { value: 800, configurable: true }, clientHeight: { value: 600, configurable: true },
  });
}

function expectNoRobotOrMarker(authoredFills: string[] = []) {
  expect(drawRobot).not.toHaveBeenCalled();
  // Filled markers and labels include waypoint dots, start flags and auto step badges.
  expect(recording.picture().flat().filter((entry) => /(?:^| > )(?:fill|text) /.test(entry))).toEqual(authoredFills);
}

function openAuto(kind: "empty" | "wait" | "command" | "drive" | "nested" = "empty") {
  const auto = useProjectStore.getState().newAuto("Auto");
  useAutoEditorStore.getState().loadAuto(auto.id);
  const editor = useAutoEditorStore.getState();
  if (kind === "wait") editor.addWait(auto.root.id, 2);
  if (kind === "command") editor.addCommand(auto.root.id, "intake", 2);
  if (kind === "drive") editor.addComposer(auto.root.id, path.id);
  if (kind === "nested") editor.addSetlist(auto.root.id, "missing");
  editor.selectNode(null);
}

const hidden = new Set<string>();
function AutoPathCanvas() {
  const underlay = useAutoUnderlay(hidden, 0.35);
  return <CanvasStage underlay={underlay} startFlag />;
}

describe.each(["workspace", "practice"] as const)("%s field pose rendering", (activity) => {
  beforeEach(() => setWorkspaceActivity(activity));

  test.each([
    ["no auto", () => {}],
    ["empty auto", () => openAuto()],
    ["wait without a start", () => openAuto("wait")],
    ["command without a start", () => openAuto("command")],
    ["unresolved nested auto", () => openAuto("nested")],
    ["missing path", () => openAuto("drive")],
    ["empty path", () => { useProjectStore.setState({ paths: { route: { ...path, waypoints: [] } } }); openAuto("drive"); }],
    ["path awaiting its plan", () => { useProjectStore.setState({ paths: { route: path } }); openAuto("drive"); }],
    ["path with zero samples", () => { openAuto("drive"); useAutoEditorStore.getState().setPlan(path.id, emptyPlan); }],
    ["connector with zero samples", () => {
      openAuto("drive");
      const editor = useAutoEditorStore.getState(), drive = editor.auto!.root.children[0].id;
      editor.setConnections([{ nodeId: drive, routeNodeId: drive, composerId: path.id, toName: path.name,
        from: null, fromName: null, to: { xM: 2, yM: 3, headingRad: 0 }, distanceM: null, headingRad: null }]);
      editor.setPlan(connectorKey(drive), emptyPlan);
    }],
  ] as const)("auto and embedded path fields omit robots and markers for %s", (_name, setup) => {
    setup();
    const view = render(<><AutoCanvas /><AutoPathCanvas /></>);
    expect(view.container.querySelectorAll("canvas").length).toBeGreaterThan(0);
    drawFrame();
    expectNoRobotOrMarker();
    act(() => useAutoEditorStore.getState().setCursorS(1));
    drawFrame();
    expectNoRobotOrMarker();
  });

  test.each([
    ["no path", () => {}],
    ["empty path", () => useEditorStore.getState().loadProject({ ...path, waypoints: [] })],
    ["empty plan", () => useEditorStore.setState({ plan: emptyPlan })],
    ["missing waypoint selection", () => useEditorStore.setState({ selected: 0 })],
    ["rotation target without a plan", () => useEditorStore.setState({ selectedRot: "turn",
      rotTargets: [{ id: "turn", kind: "angle", segment: 1, at: 0.5, rad: 1 }] })],
  ] as const)("path field omits robots and markers for %s", (_name, setup) => {
    setup(); render(<CanvasStage startFlag />); drawFrame();
    expectNoRobotOrMarker();
  });

  test.each([null, "missing"])("empty poses field has no robot with selection %s", (selectedId) => {
    usePoseEditorStore.setState({ selectedId });
    render(<PoseCanvas />); drawFrame(); expectNoRobotOrMarker();
  });

  test.each([false, true])("pack field and pack previews have no robot with a document=%s", (loaded) => {
    if (loaded) usePackEditorStore.getState().load(usePackStore.getState().newPack("Empty field"));
    const previews = Object.values(usePackStore.getState().packs).map(packDocView).filter((pack) => pack != null);
    const view = render(<><PackCanvas />{previews.map((pack) => <div key={pack.id} style={{ width: 160, height: 80 }}><PackThumb pack={pack} /></div>)}</>);
    sizeContainer(view.getByTestId("pack-canvas-wrap"));
    drawFrame();
    expect(recording.picture().flat()).toContain("fillRect #101826 1 source-over");
    if (loaded) expect(drawFieldBackdrop).toHaveBeenCalled();
    expectNoRobotOrMarker();
  });

  test.each([false, true])("populated pack paints its geometry without a robot with selection=%s", (selected) => {
    const doc = usePackStore.getState().newPack("Field");
    const store = usePackEditorStore.getState();
    store.load(doc);
    store.setDerived({ length: 16, width: 8,
      shapes: [{ id: "block", cat: "obstacle", alliance: null, shape: { kind: "rect", min: [6, 2], max: [8, 4] } }] }, doc.toml);
    if (selected) store.selectShape({ id: "block", cat: "obstacle", alliance: null });
    const view = render(<PackCanvas />);
    sizeContainer(view.getByTestId("pack-canvas-wrap"));
    drawFrame();
    const colors = activeTheme().colors;
    expect(recording.picture().flat()).toContain("fillRect #101826 1 source-over");
    expect(recording.picture().flat()).toContain(`stroke ${selected ? colors.selection : colors.obstacle} 2 1 source-over`);
    expectNoRobotOrMarker(selected ? [`fill ${rgba(colors.selection, 0.1)} 1 source-over`] : []);
  });

  test.each([undefined, null, []])("empty path and auto thumbnails have no marker with samples=%s", (samples) => {
    render(<><FieldThumb fieldLen={16} fieldWid={8} samples={samples} />
      <FieldThumb fieldLen={16} fieldWid={8} routes={[]} label="Auto preview" /></>);
    drawFrame(); expectNoRobotOrMarker();
  });

  test.each([null, emptyPlan, plan])("authored waypoints remain visible with plan=%j", (planned) => {
    useEditorStore.getState().loadProject(path);
    useEditorStore.setState({ plan: planned, selected: null, cursorT: 1 });
    render(<CanvasStage />); drawFrame();
    const transform = vi.mocked(drawFieldBackdrop).mock.lastCall![1];
    const positions = vi.mocked(drawRobot).mock.calls.map((call) => call.slice(1, 3));
    const expected = path.waypoints.map((point) => transform.fieldToPx(point.x, point.y));
    if (planned === plan) expected.push(transform.fieldToPx(4, 3));
    expect(positions).toHaveLength(expected.length);
    expect(positions).toEqual(expect.arrayContaining(expected));
  });

  test.each([null, emptyPlan])("a one-waypoint path draws its authored origin pose with plan=%j", (planned) => {
    useEditorStore.getState().loadProject({ ...path, waypoints: [{ x: 0, y: 0, heading: { fixedRad: 0.75 } }] });
    useEditorStore.setState({ plan: planned, selected: null });
    render(<CanvasStage />); drawFrame();
    const transform = vi.mocked(drawFieldBackdrop).mock.lastCall![1];
    expect(drawRobot).toHaveBeenCalledOnce();
    const call = vi.mocked(drawRobot).mock.calls[0];
    expect(call.slice(1, 3)).toEqual(transform.fieldToPx(0, 0));
    expect(call[4]).toBe(0.75);
    expect(recording.picture().flat()).toContain(`fill ${call[6]!.chassisFill} 0.9 source-over`);
  });

  test("embedded auto draws its planned endpoint robots with no path or drive selected", () => {
    useProjectStore.setState({ paths: { route: path } }); openAuto("drive");
    useAutoEditorStore.getState().setPlan(path.id, plan);
    render(<AutoPathCanvas />); drawFrame();
    const transform = vi.mocked(drawFieldBackdrop).mock.lastCall![1];
    expect(drawRobot).toHaveBeenCalledTimes(2);
    const calls = vi.mocked(drawRobot).mock.calls;
    expect(calls.map((call) => call.slice(1, 3))).toEqual(expect.arrayContaining([
      transform.fieldToPx(2, 3), transform.fieldToPx(6, 3),
    ]));
    calls.forEach((call) => expect(call[4]).toBe(0));
    expect(recording.picture().flat().some((entry) => entry.includes("0.35 source-over > ") && entry.includes(`fill ${calls[0][6]!.chassisFill} `))).toBe(true);
  });

  test.each([{ sel: "", readOnly: false }, { sel: "FL", readOnly: false }, { sel: "", readOnly: true }])(
    "robot diagram draws the configured robot at its diagram pose with %j", (props) => {
      const container = document.createElement("div");
      sizeContainer(container);
      document.body.appendChild(container);
      render(<RobotDiagram cfg={useRobotStore.getState().config} team="10219" onPick={() => {}} {...props} />, { container });
      drawFrame();
      expect(drawRobot).toHaveBeenCalled();
      vi.mocked(drawRobot).mock.calls.forEach((call) => {
        expect(call.slice(1, 3)).toEqual([400, 300]);
        expect(call[3]).toBeGreaterThan(0);
        expect(call[4]).toBe(Math.PI / 2);
        expect(call[6]?.view).toBe("diagram");
      });
      expect(recording.picture().flat().filter((entry) => entry.startsWith("text 10219 "))).toHaveLength(4);
    },
  );

  test.each([{ x: 0, y: 0, headingRad: 0 }, { x: 3, y: 2, headingRad: 0.5 }])(
    "saved starts and named poses draw at %j without a selection", (pose) => {
      openAuto("wait");
      useAutoEditorStore.getState().setAutoField({ startPose: pose });
      useAutoEditorStore.getState().rebuildTimeline();
      usePoseStore.setState({ poses: { saved: { id: "saved", name: "Saved", kind: "waypoint", ...pose, createdAt: 0, updatedAt: 0 } } });
      render(<><AutoCanvas /><PoseCanvas /></>); drawFrame();
      const transforms = vi.mocked(drawFieldBackdrop).mock.calls.map((call) => call[1]);
      const calls = vi.mocked(drawRobot).mock.calls;
      // the auto draws its start robot and the Waypoints field the robot on the saved waypoint, each tagged by its name.
      expect(calls).toHaveLength(2);
      calls.forEach((call, index) => {
        expect(call.slice(1, 3)).toEqual(transforms[index].fieldToPx(pose.x, pose.y));
        expect(call[4]).toBe(pose.headingRad);
      });
      expect(recording.picture().flat().some((entry) => entry.startsWith("text Saved "))).toBe(true);
    },
  );

  test("a planned auto stays visible after deselection and clears when an empty auto opens", () => {
    useProjectStore.setState({ paths: { route: path } }); openAuto("drive");
    const store = useAutoEditorStore.getState();
    store.setPlan(path.id, plan); store.selectNode(store.auto!.root.children[0].id);
    render(<AutoCanvas />); drawFrame(); expect(drawRobot).toHaveBeenCalled();
    vi.mocked(drawRobot).mockClear();
    act(() => { store.selectNode(null); store.setCursorS(1); });
    drawFrame();
    const transform = vi.mocked(drawFieldBackdrop).mock.lastCall![1];
    expect(vi.mocked(drawRobot).mock.calls.map((call) => call.slice(1, 3))).toContainEqual(transform.fieldToPx(4, 3));
    vi.mocked(drawRobot).mockClear();
    act(() => openAuto()); drawFrame(); expectNoRobotOrMarker();
  });

  test("removing a plan clears the playback robot and step badges", () => {
    openAuto("drive");
    const store = useAutoEditorStore.getState();
    store.addWait(store.auto!.root.id, 1); store.setPlan(path.id, plan); store.setCursorS(1);
    render(<AutoCanvas />); drawFrame(); expect(drawRobot).toHaveBeenCalled();
    vi.mocked(drawRobot).mockClear();
    act(() => store.setPlan(path.id, null)); drawFrame(); expectNoRobotOrMarker();
  });

  test("clearing a path removes its robots and waypoint markers", () => {
    useEditorStore.getState().loadProject(path); useEditorStore.setState({ plan, cursorT: 1 });
    render(<CanvasStage />); drawFrame(); expect(drawRobot).toHaveBeenCalled();
    vi.mocked(drawRobot).mockClear();
    act(() => useEditorStore.getState().loadProject({ ...path, waypoints: [] }));
    drawFrame(); expectNoRobotOrMarker();
  });

  test("clearing named poses removes their robots and labels", () => {
    usePoseStore.setState({ poses: { saved: { id: "saved", name: "Saved", kind: "waypoint", x: 2, y: 3, headingRad: 0, createdAt: 0, updatedAt: 0 } } });
    render(<PoseCanvas />); drawFrame(); expect(drawRobot).toHaveBeenCalled();
    expect(recording.picture().flat().some((entry) => entry.startsWith("text Saved "))).toBe(true);
    vi.mocked(drawRobot).mockClear();
    act(() => usePoseStore.setState({ poses: {} })); drawFrame(); expectNoRobotOrMarker();
  });

  test("preview waypoint dots disappear when the route is cleared", () => {
    const view = render(<FieldThumb fieldLen={16} fieldWid={8} waypoints={path.waypoints} />);
    expect(recording.picture().flat().some((entry) => entry.startsWith("fill "))).toBe(true);
    view.rerender(<FieldThumb fieldLen={16} fieldWid={8} waypoints={[]} />);
    expectNoRobotOrMarker();
  });
});
