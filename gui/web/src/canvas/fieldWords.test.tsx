// the words both fields draw: command names on their chips, a speed zone's
// name, step numbers and the team number on the bumpers. A hold, an end
// condition and a terrain crossing carry no words on either field.
import { act, cleanup, render } from "@testing-library/react";
import { afterEach, beforeEach, expect, it, vi } from "vitest";
import { CanvasStage } from "./CanvasStage";
import { AutoCanvas } from "./AutoCanvas";
import { useEditorStore } from "../features/paths/pathEditorStore";
import { useAutoEditorStore } from "../features/autos/autoEditorStore";
import { useProjectStore, type PathProject } from "../workspace/projectStore";
import { usePackStore } from "../features/packs/packStore";
import { useRobotStore } from "../features/robot/robotStore";
import { useSettingsStore } from "../features/settings/settingsStore";
import { useBindingsStore } from "../features/bindings/bindingsStore";
import { recordCanvases, type CanvasRecording } from "../test/recordingCanvas";

const frames = new Map<number, FrameRequestCallback>();
let nextFrame = 0, now = 0;
const frame = () => act(() => {
  const pending = [...frames.values()];
  frames.clear(); now += 16;
  pending.forEach((callback) => callback(now));
});
let canvases: CanvasRecording;

/**
 * every text the visible canvases show, each once. A recorded text is its
 * words, then its fill, alpha and compositing, after the alpha and
 * compositing of each offscreen canvas it was copied through.
 */
const words = () => [...new Set(canvases.picture().flat().map((entry) => entry.replace(/^(?:[\d.]+ \S+ > )+/, ""))
  .filter((entry) => entry.startsWith("text ")).map((entry) => entry.split(" ").slice(1, -3).join(" ")))].sort();

const PLAN = { count: 3, stride: 5, duration: 2, samples: new Float64Array([0, 2, 4, 0, 0, 1, 5, 4, 0, 1, 2, 8, 4, 0, 0]) };

beforeEach(() => {
  localStorage.clear(); frames.clear(); nextFrame = 0; now = 0;
  vi.stubGlobal("requestAnimationFrame", (callback: FrameRequestCallback) => { frames.set(++nextFrame, callback); return nextFrame; });
  vi.stubGlobal("cancelAnimationFrame", (id: number) => frames.delete(id));
  vi.spyOn(HTMLCanvasElement.prototype, "getBoundingClientRect").mockReturnValue(new DOMRect(0, 0, 800, 600));
  vi.spyOn(window, "devicePixelRatio", "get").mockReturnValue(1);
  canvases = recordCanvases();
  for (const store of [useEditorStore, useAutoEditorStore, useProjectStore, usePackStore, useRobotStore, useSettingsStore, useBindingsStore]) {
    (store as unknown as { setState: (s: unknown, r: boolean) => void; getInitialState: () => unknown }).setState(
      (store as unknown as { getInitialState: () => unknown }).getInitialState(), true);
  }
  useSettingsStore.setState({ team: "" });
  useBindingsStore.setState({ bindings: { version: 1, sensors: [{ id: "piece", label: "Has piece", codeRefs: { java: "hasPiece", python: "has_piece", cpp: "hasPiece" } }],
    commands: [{ id: "aim", label: "Aim", effect: { kind: "none" }, driveOwnership: "none", codeRefs: { java: "aim", python: "aim", cpp: "aim" } },
      { id: "stow", label: "Stow", effect: { kind: "none" }, driveOwnership: "none", codeRefs: { java: "stow", python: "stow", cpp: "stow" } }] } });
});

afterEach(() => { cleanup(); vi.restoreAllMocks(); vi.unstubAllGlobals(); });

it("the path field names a leg's commands and nothing else it marks along the leg", () => {
  useEditorStore.setState({ fieldLen: 16, fieldWid: 8, plan: PLAN,
    waypoints: [
      { id: "a", x: 2, y: 4, heading: { fixedRad: 0 } },
      { id: "b", x: 5, y: 4, heading: { fixedRad: 0 }, junction: { type: "wait", seconds: 1 }, timeout: 4, untilSensor: "piece",
        failCase: { timeoutSec: null, command: "Stow" }, crossings: [{ terrainId: "bump", allowanceM: 0, target: { xM: 3.5, yM: 4, headingRad: 0 } }],
        events: [{ id: "e1", name: "Intake", phase: "during" }] },
      { id: "c", x: 8, y: 4, heading: { fixedRad: 0 } },
    ],
  });
  render(<CanvasStage />); frame();
  act(() => useEditorStore.getState().select(1)); frame();
  expect(words()).toEqual(["Intake"]);
});

const path = (id: string, points: [number, number][]): PathProject => ({
  id, name: id, createdAt: 0, updatedAt: 0, fieldLen: 16, fieldWid: 8, maxV: 4, maxA: 3, maxC: 8, origin: "blue",
  waypoints: points.map(([x, y], i) => ({ id: `${id}-${i}`, x, y, heading: "any" })),
});

it("the auto field names a drive's own commands, with no condition, and no end condition", () => {
  useProjectStore.setState({ paths: { route: path("route", [[2, 4], [5, 4], [8, 4]]) } });
  const auto = useProjectStore.getState().newAuto("Route auto");
  useProjectStore.getState().updateAuto(auto.id, {
    root: { id: "root", kind: "group", type: "sequence", children: [
      { id: "drive", kind: "composer", composerId: "route", commands: [
        { id: "r1", phase: "at", commandId: "aim", at: { kind: "sensor", sensorId: "piece" } },
        { id: "r2", phase: "giveUpAfter", seconds: 4 },
        { id: "r3", phase: "endWhen", untilSensor: "piece" },
        { id: "r4", phase: "onFailure", commandId: "stow" },
      ] }] },
  });
  useAutoEditorStore.getState().loadAuto(auto.id);
  useAutoEditorStore.getState().setPlan("route", PLAN);
  render(<AutoCanvas />); frame();
  act(() => useAutoEditorStore.getState().selectNode("drive")); frame();
  expect(words()).toEqual(["1", "Aim"]);
});
