// a colour theme chosen while a field is open draws what opening the field in
// that theme draws: every cached layer (field, route, drives, underlay) is
// keyed on the theme.
import { act, cleanup, render } from "@testing-library/react";
import { afterEach, beforeEach, expect, it, vi } from "vitest";
import type { ReactElement } from "react";
import { CanvasStage } from "./CanvasStage";
import { AutoCanvas } from "./AutoCanvas";
import { useEditorStore } from "../features/paths/pathEditorStore";
import { useAutoEditorStore } from "../features/autos/autoEditorStore";
import { useProjectStore, type PathProject } from "../workspace/projectStore";
import { usePackStore } from "../features/packs/packStore";
import { useRobotStore } from "../features/robot/robotStore";
import { useSettingsStore } from "../features/settings/settingsStore";
import { useBindingsStore } from "../features/bindings/bindingsStore";
import { useColorStore } from "../features/colors/colorStore";
import { recordCanvases, type CanvasRecording } from "../test/recordingCanvas";

const frames = new Map<number, FrameRequestCallback>();
let nextFrame = 0, now = 0;
const frame = () => act(() => {
  const pending = [...frames.values()];
  frames.clear(); now += 16;
  pending.forEach((callback) => callback(now));
});
let canvases: CanvasRecording;

beforeEach(() => {
  localStorage.clear(); frames.clear(); nextFrame = 0; now = 0;
  vi.stubGlobal("requestAnimationFrame", (callback: FrameRequestCallback) => { frames.set(++nextFrame, callback); return nextFrame; });
  vi.stubGlobal("cancelAnimationFrame", (id: number) => frames.delete(id));
  vi.spyOn(HTMLCanvasElement.prototype, "getBoundingClientRect").mockReturnValue(new DOMRect(0, 0, 800, 600));
  vi.spyOn(window, "devicePixelRatio", "get").mockReturnValue(1);
  canvases = recordCanvases();
  useEditorStore.setState(useEditorStore.getInitialState(), true);
  useAutoEditorStore.setState(useAutoEditorStore.getInitialState(), true);
  useProjectStore.setState(useProjectStore.getInitialState(), true);
  usePackStore.setState(usePackStore.getInitialState(), true);
  useRobotStore.setState(useRobotStore.getInitialState(), true);
  useSettingsStore.setState(useSettingsStore.getInitialState(), true);
  useBindingsStore.setState(useBindingsStore.getInitialState(), true);
  useColorStore.setState(useColorStore.getInitialState(), true);
});

afterEach(() => { cleanup(); act(() => useColorStore.getState().choose("default")); vi.restoreAllMocks(); vi.unstubAllGlobals(); });

/** the picture `view` shows after a switch from `from` to `to`, and the one it shows opened in `to`. */
function switchedAndFresh(view: () => ReactElement, from: string, to: string) {
  act(() => useColorStore.getState().choose(from));
  const first = render(view()); frame();
  const before = canvases.picture();
  act(() => useColorStore.getState().choose(to)); frame();
  const switched = canvases.picture();
  first.unmount(); canvases.reset();
  render(view()); frame();
  return { before, switched, fresh: canvases.picture() };
}

const path = (id: string, points: [number, number][]): PathProject => ({
  id, name: id, createdAt: 0, updatedAt: 0, fieldLen: 16, fieldWid: 8, maxV: 4, maxA: 3, maxC: 8, origin: "blue",
  waypoints: points.map(([x, y]) => ({ x, y, heading: "any" })),
});

it("the path field with a path open", () => {
  useEditorStore.setState({ fieldLen: 16, fieldWid: 8,
    waypoints: [{ x: 2, y: 4, heading: "any" }, { x: 5, y: 2, heading: "any" }, { x: 8, y: 4, heading: "any" }],
    plan: { count: 3, stride: 5, duration: 2, samples: new Float64Array([0, 2, 4, 0, 0, 1, 5, 2, 0, 2, 2, 8, 4, 0, 0]) },
  });
  const { before, switched, fresh } = switchedAndFresh(() => <CanvasStage />, "deuteranopia", "tritanopia");
  expect(switched).not.toEqual(before);
  expect(switched).toEqual(fresh);
});

it("the path field with a path open over the rest of its auto", () => {
  useEditorStore.setState({ fieldLen: 16, fieldWid: 8,
    waypoints: [{ x: 2, y: 4, heading: "any" }, { x: 8, y: 4, heading: "any" }],
    plan: { count: 2, stride: 5, duration: 2, samples: new Float64Array([0, 2, 4, 0, 0, 2, 8, 4, 0, 0]) },
  });
  const underlay = { draw: (ctx: CanvasRenderingContext2D) => { ctx.strokeStyle = useColorStore.getState().theme.steps[1]; ctx.stroke(); }, opacity: 0.4 };
  const { switched, fresh } = switchedAndFresh(() => <CanvasStage underlay={underlay} />, "protanopia", "highContrast");
  expect(switched).toEqual(fresh);
});

it("the auto field with an auto open", () => {
  useProjectStore.setState({ paths: { route: path("route", [[2, 2], [4, 3], [6, 2]]) } });
  const auto = useProjectStore.getState().newAuto("Route auto");
  useProjectStore.getState().updateAuto(auto.id, {
    root: { id: "root", kind: "group", type: "sequence", children: [
      { id: "drive", kind: "composer", composerId: "route" }, { id: "wait", kind: "wait", seconds: 1 }] },
  });
  useAutoEditorStore.getState().loadAuto(auto.id);
  useAutoEditorStore.getState().setPlan("route", { count: 3, stride: 5, duration: 2,
    samples: new Float64Array([0, 2, 2, 0, 1, 1, 4, 3, 0, 1, 2, 6, 2, 0, 1]) });
  const { before, switched, fresh } = switchedAndFresh(() => <AutoCanvas />, "deuteranopia", "tritanopia");
  expect(switched).not.toEqual(before);
  expect(switched).toEqual(fresh);
});
