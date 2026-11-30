import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";
import { act, cleanup, render } from "@testing-library/react";
import type { CanvasStageProps } from "../../canvas/CanvasStage";
import { AutoPathField } from "./AutoPathEditing";
import { useAutoEditorStore } from "./autoEditorStore";
import { useEditorStore } from "../paths/pathEditorStore";
import { useProjectStore, type PathProject } from "../../workspace/projectStore";
import { DEFAULT_ROBOT, useRobotStore } from "../robot/robotStore";
import { useBindingsStore } from "../bindings/bindingsStore";
import { PlannerContext } from "../../planner/plannerContext";
import type { PlannerService } from "../../planner/types";
import { STEP_PALETTE } from "./stepStyle";

const stage = vi.hoisted(() => ({ props: null as CanvasStageProps | null }));
vi.mock("../../canvas/CanvasStage", () => ({ CanvasStage: (props: CanvasStageProps) => { stage.props = props; return null; } }));

const planner: PlannerService = {
  init: async () => {},
  planPreview: async () => ({ samples: new Float64Array(), stride: 5, count: 0, duration: 0 }),
  parsePack: async () => ({ length: 16, width: 8, shapes: [] }),
  loadPack: async () => ({ length: 16.541, width: 8.0693, fieldCenter: [8.2705, 4.03465], symmetry: 0, shapes: [] }),
  planRouted: async () => ({ samples: new Float64Array(), stride: 5, count: 0, duration: 0 }),
};
const path = (id: string): PathProject => ({
  id, name: id, createdAt: 0, updatedAt: 0, fieldLen: 16.541, fieldWid: 8.069, maxV: 4, maxA: 3, maxC: 8,
  waypoints: [{ id: `${id}-0`, x: 1, y: 4, heading: { fixedRad: 0 } }, { id: `${id}-1`, x: 5, y: 4, heading: "any" }],
});

describe("the field of a path edited in place", () => {
  beforeEach(() => {
    vi.stubGlobal("requestAnimationFrame", () => 0);
    vi.stubGlobal("cancelAnimationFrame", () => {});
    useProjectStore.setState({ paths: { first: path("first"), second: path("second") }, autos: {}, hydrated: true });
    useRobotStore.setState({ config: structuredClone(DEFAULT_ROBOT), hydrated: true });
    useBindingsStore.setState({ bindings: { version: 1, commands: [], sensors: [] }, hydrated: true });
    useEditorStore.setState(useEditorStore.getInitialState(), true);
    useAutoEditorStore.setState(useAutoEditorStore.getInitialState(), true);
    const auto = useProjectStore.getState().newAuto("Two drives");
    useProjectStore.getState().updateAuto(auto.id, { root: { kind: "group", id: "root", type: "sequence", children: [
      { kind: "composer", id: "d1", composerId: "first" },
      { kind: "composer", id: "d2", composerId: "second", commands: [{ id: "c1", phase: "during", commandId: "" }] },
    ] } });
    useAutoEditorStore.getState().loadAuto(auto.id);
    stage.props = null;
  });
  afterEach(() => { cleanup(); vi.unstubAllGlobals(); });

  const field = (pathId: string, stepId: string) =>
    render(<PlannerContext.Provider value={planner}><AutoPathField pathId={pathId} stepId={stepId} alliance="blue" /></PlannerContext.Provider>);

  it("flies the start flag only for the step that starts the auto", () => {
    const first = field("first", "d1");
    expect(stage.props?.startFlag).toBe(true);
    first.unmount();
    field("second", "d2");
    expect(stage.props?.startFlag).toBe(false);
  });

  it("draws the edited drive in its own step color, its commands edged in it, with the rest of the auto dimmed behind it", () => {
    field("first", "d1");
    expect(stage.props?.routeColor).toBe(STEP_PALETTE[0]);
    cleanup();
    field("second", "d2");
    expect(stage.props?.routeColor).toBe(STEP_PALETTE[1]);
    expect(stage.props?.runCommands?.color).toBe(STEP_PALETTE[1]);
    // the rest of the auto is drawn under the path, faint.
    expect(stage.props?.underlay?.opacity).toBeGreaterThan(0);
    expect(stage.props?.underlay?.opacity).toBeLessThan(0.5);
  });

  it("marks the step's own waypoint commands, lights the open one, and opens one pressed on the field", () => {
    field("second", "d2");
    expect(stage.props?.runCommands?.commands.map((command) => command.id)).toEqual(["c1"]);
    expect(stage.props?.runCommands?.open).toBeNull();
    act(() => stage.props!.runCommands!.onOpen("c1"));
    expect(useAutoEditorStore.getState()).toMatchObject({ selectedNodeId: "d2", selectedRunCommandId: "c1" });
    expect(stage.props?.runCommands?.open).toBe("c1");
  });
});
