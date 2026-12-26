// the issue list comes from running the emitter for three languages, so what
// matters during a drag is how often it runs and whether the list is right
// again once the pointer is released.
import { StrictMode } from "react";
import { beforeEach, expect, test, vi } from "vitest";
import { act, render, screen, waitFor, within } from "@testing-library/react";
import { PathScreen } from "./PathScreen";
import { PlannerContext } from "../../planner/plannerContext";
import { useEditorStore } from "./pathEditorStore";
import { useProjectStore, type PathProject } from "../../workspace/projectStore";
import { usePackStore } from "../packs/packStore";
import { useRobotStore } from "../robot/robotStore";
import { useSettingsStore } from "../settings/settingsStore";
import { useBindingsStore } from "../bindings/bindingsStore";
import { generatePathCode } from "../../code/codegen";
import type { PlannerService } from "../../planner/types";

vi.mock("../../canvas/CanvasStage", () => ({ CanvasStage: () => null }));
vi.mock("./PathCodeMode", () => ({ PathCodeMode: () => null }));
vi.mock("../../code/codegen", async (original) => {
  const actual = await original<typeof import("../../code/codegen")>();
  return { ...actual, generatePathCode: vi.fn(actual.generatePathCode) };
});

const project: PathProject = {
  id: "p1", name: "Depot Run", createdAt: 0, updatedAt: 0,
  waypoints: [{ id: "start", x: 2, y: 2, heading: { fixedRad: 0 } },
    { id: "mid", x: 5, y: 4, heading: "any" }, { id: "end", x: 8, y: 6, heading: "any" }],
  fieldLen: 16.541, fieldWid: 8.069, maxV: 4.5, maxA: 3, maxC: 8.1,
};
const planner = {
  init: async () => {},
  planPreview: async () => ({ samples: new Float64Array([0, 2, 2, 0, 0, 1, 8, 6, 0, 0]), stride: 5, count: 2, duration: 1 }),
  parsePack: async () => ({ length: 16, width: 8, shapes: [] }),
  loadPack: async () => ({ length: 16.541, width: 8.0693, fieldCenter: [8.2705, 4.03465] as [number, number], symmetry: 0, shapes: [] }),
  planRouted: async () => ({ samples: new Float64Array([0, 2, 2, 0, 0, 1, 8, 6, 0, 0]), stride: 5, count: 2, duration: 1 }),
} as unknown as PlannerService;
const codegen = vi.mocked(generatePathCode);

beforeEach(() => {
  localStorage.clear();
  useProjectStore.setState({ paths: { p1: project }, autos: {}, hydrated: true });
  useEditorStore.setState(useEditorStore.getInitialState(), true);
  usePackStore.setState(usePackStore.getInitialState(), true);
  useRobotStore.setState(useRobotStore.getInitialState(), true);
  useBindingsStore.setState(useBindingsStore.getInitialState(), true);
  useSettingsStore.setState({ units: "m" });
  useEditorStore.getState().setScreen({ view: "path", id: "p1" });
});

test("dragging a waypoint runs the emitter once, when the gesture ends", () => {
  render(<StrictMode><PlannerContext.Provider value={planner}><PathScreen /></PlannerContext.Provider></StrictMode>);
  codegen.mockClear();
  act(() => useEditorStore.getState().beginGesture());
  for (let frame = 0; frame < 20; frame++) {
    act(() => useEditorStore.getState().moveWaypoint(1, 5 + frame * 0.05, 4));
  }
  const during = codegen.mock.calls.length;
  act(() => useEditorStore.getState().endGesture());
  const total = codegen.mock.calls.length;
  expect(during).toBe(0);
  // one run per language, doubled by StrictMode's second render pass.
  expect(total).toBe(6);
  expect(useEditorStore.getState().waypoints[1].x).toBeCloseTo(5.95);
});

test("an issue raised during a drag is counted on the Code tab once the gesture ends", () => {
  render(<StrictMode><PlannerContext.Provider value={planner}><PathScreen /></PlannerContext.Provider></StrictMode>);
  act(() => useEditorStore.getState().beginGesture());
  act(() => useEditorStore.getState().updateWaypoint(1, { until: "not a name" }));
  act(() => useEditorStore.getState().endGesture());
  expect(screen.getByRole("tab", { name: /to fix/ })).toBeInTheDocument();
});

test("an issue cleared during a drag disappears once the gesture ends", () => {
  render(<StrictMode><PlannerContext.Provider value={planner}><PathScreen /></PlannerContext.Provider></StrictMode>);
  act(() => useEditorStore.getState().updateWaypoint(1, { until: "not a name" }));
  expect(screen.getByRole("tab", { name: /to fix/ })).toBeInTheDocument();
  act(() => useEditorStore.getState().beginGesture());
  act(() => useEditorStore.getState().updateWaypoint(1, { until: undefined }));
  act(() => useEditorStore.getState().endGesture());
  expect(screen.queryByRole("tab", { name: /to fix/ })).toBeNull();
});

test.each([
  ["an angular limit", { maxAngVel: -1 }, "Waypoint 1: Angular limits must be finite and nonnegative. Zero inherits the robot limit."],
  ["an acceleration limit", { inheritLimits: false, maxAccel: 0 }, "Waypoint 1: Acceleration limit must be finite and greater than zero."],
] as const)("a leg's %s issue marks its row and shows under Needs attention", (_kind, limits, message) => {
  useProjectStore.setState({ paths: { p1: { ...project, waypoints: [project.waypoints[0], { ...project.waypoints[1], ...limits }, project.waypoints[2]] } } });
  render(<PlannerContext.Provider value={planner}><PathScreen /></PlannerContext.Provider>);
  const row = (index: number) => screen.getByTestId("waypoint-list").querySelector<HTMLElement>(`[data-waypoint-row="${index}"]`)!;
  expect(within(row(1)).getByRole("img", { name: "has an issue" })).toBeInTheDocument();
  expect(within(row(2)).queryByRole("img", { name: "has an issue" })).toBeNull();
  act(() => useEditorStore.getState().select(1));
  expect(within(screen.getByTestId("wp-attention")).getByRole("alert")).toHaveTextContent(message);
});

test("a waypoint off the field says so in full once, under its position, and Needs attention names the field in the danger color", () => {
  useProjectStore.setState({ paths: { p1: { ...project, waypoints: [project.waypoints[0], { ...project.waypoints[1], x: 99 }, project.waypoints[2]] } } });
  render(<PlannerContext.Provider value={planner}><PathScreen /></PlannerContext.Provider>);
  act(() => useEditorStore.getState().select(1));
  const attention = within(screen.getByTestId("wp-attention")).getByRole("alert");
  expect(attention).toHaveTextContent(/^Position: off the field$/);
  expect(attention).toHaveClass("isec__error");
  expect(attention).not.toHaveClass("right-panel__note--warning");
  const full = screen.getAllByText(/Waypoint 1 is off the field \(x = 99 m\)\. The field is/);
  expect(full).toHaveLength(1);
  expect(screen.getByTestId("wp-position")).toContainElement(full[0]);
  for (const axis of ["waypoint x", "waypoint y"]) {
    expect(screen.getByLabelText(axis)).toHaveAttribute("aria-invalid", "true");
    expect(screen.getByLabelText(axis)).toHaveAccessibleDescription(/Waypoint 1 is off the field/);
  }
});

test("a leg's issue names the keep-in in the form Simple names picks, and follows a change", () => {
  useProjectStore.setState({ paths: { p1: { ...project, waypoints: [project.waypoints[0],
    { ...project.waypoints[1], keepIn: { kind: "near", id: "hub", distM: 1 } }, project.waypoints[2]] } } });
  render(<PlannerContext.Provider value={planner}><PathScreen /></PlannerContext.Provider>);
  act(() => useEditorStore.getState().select(1));
  const alert = () => within(screen.getByTestId("wp-attention")).getAllByRole("alert").map((entry) => entry.textContent).join(" ");
  expect(alert()).toContain("Stay within 'near zone'");
  act(() => useSettingsStore.getState().update({ simpleNames: true }));
  expect(alert()).toContain("Keep-in 'near zone'");
  act(() => useSettingsStore.getState().update({ simpleNames: false }));
  expect(alert()).toContain("Stay within 'near zone'");
});

test("a differential drivetrain's start off the drawn plan marks the start waypoint and counts on the Code tab", async () => {
  // the plan leaves (2, 2) toward (5, 4), 33.7 degrees off the start heading of 0.
  const along = Math.atan2(2, 3);
  const turned = {
    ...planner,
    planPreview: async () => ({ samples: new Float64Array([0, 2, 2, along, 0, 0.5, 5, 4, along, 0, 1, 8, 6, along, 0]), stride: 5, count: 3, duration: 1,
      waypointTimes: new Float64Array([0, 0.5, 1]) }),
    planRouted: async () => ({ samples: new Float64Array([0, 2, 2, along, 0, 0.5, 5, 4, along, 0, 1, 8, 6, along, 0]), stride: 5, count: 3, duration: 1,
      waypointTimes: new Float64Array([0, 0.5, 1]) }),
  } as PlannerService;
  useRobotStore.setState({ config: { ...useRobotStore.getState().config, drivetrainType: "differential" } });
  render(<PlannerContext.Provider value={turned}><PathScreen /></PlannerContext.Provider>);
  const start = () => screen.getByTestId("waypoint-list").querySelector<HTMLElement>('[data-waypoint-row="0"]')!;
  await waitFor(() => expect(within(start()).getByRole("img", { name: "has an issue" })).toBeInTheDocument());
  expect(screen.getByRole("tab", { name: /to fix/ })).toBeInTheDocument();
  act(() => useRobotStore.setState({ config: { ...useRobotStore.getState().config, drivetrainType: "swerve" } }));
  await waitFor(() => expect(within(start()).queryByRole("img", { name: "has an issue" })).toBeNull());
});
