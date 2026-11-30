import { act, cleanup, fireEvent, render, screen, waitFor } from "@testing-library/react";
import { afterEach, beforeEach, expect, test, vi } from "vitest";
import { AutoBuilder } from "../features/autos/AutoBuilder";
import { useAutoEditorStore } from "../features/autos/autoEditorStore";
import { useEditorStore } from "../features/paths/pathEditorStore";
import { useSettingsStore } from "../features/settings/settingsStore";
import { useProjectStore } from "../workspace/projectStore";
import { usePackStore } from "../features/packs/packStore";
import { useBindingsStore } from "../features/bindings/bindingsStore";
import { PlannerContext } from "../planner/plannerContext";
import type { PlannerService } from "../planner/types";
import { drawFieldBackdrop } from "./field/fieldRender";

vi.mock("./field/fieldRender", () => ({ drawFieldBackdrop: vi.fn() }));
const frames = new Map<number, FrameRequestCallback>();
let frameId = 0;
const plan = { samples: new Float64Array([0, 1, 2, 0, 1, 1, 2, 2, 0, 1, 2, 3, 2, 0, 0]), count: 3, stride: 5, duration: 2 };
const planner: PlannerService = {
  init: async () => {}, planPreview: async () => plan, planRouted: async () => plan,
  parsePack: async () => ({ length: 16, width: 8, shapes: [] }),
  loadPack: async () => ({ length: 16, width: 8, fieldCenter: [8, 4], symmetry: 0, shapes: [] }),
};
const frame = (t: number) => act(() => {
  const callbacks = [...frames.values()]; frames.clear();
  callbacks.forEach((callback) => callback(t));
});
const transform = () => {
  const t = vi.mocked(drawFieldBackdrop).mock.calls.at(-1)![1];
  return [t.scale, ...t.fieldToPx(0, 0), ...t.fieldToPx(4, 3)];
};

beforeEach(() => {
  frames.clear(); frameId = 0;
  vi.stubGlobal("requestAnimationFrame", (callback: FrameRequestCallback) => { frames.set(++frameId, callback); return frameId; });
  vi.stubGlobal("cancelAnimationFrame", (id: number) => frames.delete(id));
  vi.spyOn(HTMLCanvasElement.prototype, "getBoundingClientRect").mockReturnValue(new DOMRect(0, 0, 800, 600));
  vi.spyOn(window, "devicePixelRatio", "get").mockReturnValue(1);
  vi.mocked(drawFieldBackdrop).mockClear();
  useEditorStore.setState(useEditorStore.getInitialState(), true);
  useAutoEditorStore.setState(useAutoEditorStore.getInitialState(), true);
  useProjectStore.setState(useProjectStore.getInitialState(), true);
  usePackStore.setState(usePackStore.getInitialState(), true);
  useBindingsStore.setState(useBindingsStore.getInitialState(), true);
});
afterEach(() => { cleanup(); vi.restoreAllMocks(); vi.unstubAllGlobals(); });

test.each(["blue", "red"].flatMap((alliance) => ["full", "alliance"].flatMap((focus) =>
  ["none", "drive", "waypoint"].map((selection) => ({ alliance, focus, selection })))))(
  "preserves the camera across playback and editing with $alliance/$focus/$selection", async ({ alliance, focus, selection }) => {
    useSettingsStore.setState({ defaultFieldFocus: focus as "full" | "alliance" });
    const path = useProjectStore.getState().newPath("Route");
    useProjectStore.getState().updatePath(path.id, { fieldLen: 16, fieldWid: 8, origin: alliance as "blue" | "red", waypoints: [
      { id: "a", x: 1, y: 2, heading: { fixedRad: 0 } }, { id: "b", x: 3, y: 2, heading: "any" },
    ] });
    const auto = useProjectStore.getState().newAuto("Auto");
    useProjectStore.getState().updateAuto(auto.id, { root: { id: "root", kind: "group", type: "sequence", children: [
      { id: "drive", kind: "composer", composerId: path.id },
    ] } });
    useEditorStore.getState().setScreen({ view: "auto", id: auto.id });
    render(<PlannerContext.Provider value={planner}><AutoBuilder /></PlannerContext.Provider>);
    await waitFor(() => expect(useAutoEditorStore.getState().timeline.totalS).toBe(2));
    if (selection !== "none") act(() => useAutoEditorStore.getState().startPathEditing("drive"));
    if (selection === "waypoint") act(() => useEditorStore.getState().select(1));
    await waitFor(() => expect(screen.getByRole("button", { name: "Play auto" })).toBeEnabled());
    frame(0);
    const canvas = screen.getByTestId(selection === "none" ? "auto-canvas" : "field-canvas");
    fireEvent.wheel(canvas, { deltaY: -180, clientX: 240, clientY: 170 });
    for (const [type, x, y, buttons] of [["pointerdown", 350, 300, 4], ["pointermove", 410, 340, 4], ["pointerup", 410, 340, 0]] as const) {
      const event = new MouseEvent(type, { bubbles: true, clientX: x, clientY: y, button: 1, buttons });
      Object.defineProperty(event, "pointerId", { value: 1 });
      fireEvent(canvas, event);
    }
    frame(10);
    const before = transform();
    fireEvent.click(screen.getByRole("button", { name: "Play auto" }));
    frame(20); frame(500);
    expect(transform()).toEqual(before);
    fireEvent.click(screen.getByRole("button", { name: "Pause auto" }));
    frame(510);
    expect(transform()).toEqual(before);
    act(() => { useAutoEditorStore.getState().setPlaying(false); useAutoEditorStore.getState().setCursorS(0); });
    frame(520);
    expect(transform()).toEqual(before);
    fireEvent.click(screen.getByRole("button", { name: "Play auto" }));
    frame(530); frame(3000); frame(3010);
    expect(useAutoEditorStore.getState().playing).toBe(false);
    expect(transform()).toEqual(before);
    if (selection !== "none") {
      fireEvent.click(screen.getByRole("button", { name: "Done" }));
      frame(3020);
      expect(transform()).toEqual(before);
      expect(useAutoEditorStore.getState().selectedNodeId).toBe("drive");
      expect(document.activeElement).toHaveAttribute("data-step-id", "drive");
    }
  },
);
