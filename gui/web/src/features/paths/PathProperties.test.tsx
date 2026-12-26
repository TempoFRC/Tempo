import { quantizeDocument } from "../../units/documentPrecision";
import { useSettingsStore } from "../settings/settingsStore";
import { beforeEach, describe, it, expect, test } from "vitest";
import { act, render, screen, fireEvent, within } from "@testing-library/react";
import { PathProperties, sharedLegCurve, sharedLegSpeed } from "./PathProperties";
import { acceptLimit } from "./pathLimitIssues";
import { selectPathItem, useEditorStore, type Waypoint } from "./pathEditorStore";
import { useProjectStore, type PathProject } from "../../workspace/projectStore";
import { useRobotStore, DEFAULT_ROBOT } from "../robot/robotStore";
import { usePackStore } from "../packs/packStore";
import { selectOption, selectedOption } from "../../test/select";

const project: PathProject = {
  id: "p1", name: "Depot Run", createdAt: 0, updatedAt: 0,
  waypoints: [{ id: "start", x: 2, y: 2, heading: { fixedRad: 0 } }, { id: "one", x: 8, y: 6, heading: "any" },
    { id: "two", x: 10, y: 6, heading: "any" }],
  fieldLen: 16.541, fieldWid: 8.069, maxV: 4.5, maxA: 3, maxC: 8.1, thumb: null,
};

beforeEach(() => {
  useSettingsStore.setState({ units: "m", angularUnit: "deg", maxV: 4.5, maxA: 3, maxC: 8.1, autoPathLimits: { maxV: true, maxA: true, maxC: true } });
  localStorage.clear();
  usePackStore.setState(usePackStore.getInitialState(), true);
  useProjectStore.setState({ paths: { p1: structuredClone(project) }, autos: {}, hydrated: true });
  useEditorStore.setState(useEditorStore.getInitialState(), true);
  useRobotStore.setState({ config: structuredClone(DEFAULT_ROBOT), hydrated: true });
  useEditorStore.getState().loadProject(project);
});

const show = () => render(<PathProperties issues={[]} onShowCode={() => {}} />);
/** opens a section by its title; sections remember being open or closed across renders. */
function open(title: RegExp) {
  const head = screen.getByRole("button", { name: title });
  if (head.getAttribute("aria-expanded") !== "true") fireEvent.click(head);
  return head;
}
const commit = (label: string, value: string) => {
  const el = screen.getByLabelText(label) as HTMLInputElement;
  fireEvent.change(el, { target: { value } });
  fireEvent.blur(el);
  return el;
};

describe("default limits", () => {
  it("show the limits the path runs where the robot's Speed.FULL is under its own", () => {
    useSettingsStore.setState({ maxV: 3, autoPathLimits: { maxV: false, maxA: true, maxC: true } });
    useEditorStore.setState({ maxV: 4.5, maxA: 3, maxC: 8.1, robotLimits: false });
    show();
    open(/^Default limits/);
    expect(screen.getByLabelText("max velocity")).toHaveValue("4.5");
    const status = screen.getByTestId("robot-default-limits");
    expect(status).toHaveTextContent("Robot limits");
    expect(status).toHaveTextContent("Velocity3 m/sAcceleration3 m/s²Centripetal8.1 m/s²");
    // a path on the robot's defaults holds them already
    act(() => useEditorStore.getState().useRobotLimits());
    expect(screen.getByLabelText("max velocity")).toHaveValue("3");
    expect(screen.queryByTestId("robot-default-limits")).toBeNull();
  });

  it("refuse a limit that is not a positive number and snap the field back", () => {
    show();
    open(/^Default limits/);
    for (const value of ["0", "-5", "-0.01", "abc", ""]) {
      const el = commit("max velocity", value);
      expect(useEditorStore.getState().maxV, `accepted ${value}`).toBe(4.5);
      expect(el.value).toBe("4.5");
    }
    commit("max velocity", "2.5");
    commit("max acceleration", "4");
    commit("max centripetal", "6");
    expect(useEditorStore.getState()).toMatchObject({ maxV: 2.5, maxA: 4, maxC: 6 });
    for (const bad of [0, -5, NaN, Infinity]) expect(acceptLimit(bad)).toBe(false);
    expect(acceptLimit(0.1)).toBe(true);
  });

  it.each([
    { name: "absent", maxOmega: undefined, maxAlpha: undefined },
    { name: "authored", maxOmega: Math.PI / 2, maxAlpha: Math.PI },
  ])("keep $name angular values while editing only the linear limits", ({ maxOmega, maxAlpha }) => {
    useEditorStore.getState().loadProject({ ...project, maxOmega, maxAlpha });
    const before = useEditorStore.getState();
    show();
    open(/^Default limits/);
    expect(screen.queryByLabelText("max angular velocity")).toBeNull();
    expect(useEditorStore.getState()).toBe(before);
    commit("max velocity", "2.5");
    expect(useEditorStore.getState()).toMatchObject(quantizeDocument({ maxV: 2.5, maxOmega, maxAlpha }));
    act(() => useEditorStore.getState().saveProject());
    expect(useProjectStore.getState().paths.p1).toMatchObject(quantizeDocument({ maxV: 2.5, maxOmega, maxAlpha }));
  });

  it("Use robot defaults returns the limits to the robot's and is undoable", () => {
    useEditorStore.setState({ maxOmega: Math.PI / 2, maxAlpha: Math.PI });
    show();
    open(/^Default limits/);
    const reset = screen.getByRole("button", { name: "Use robot defaults" });
    expect(reset).toBeEnabled();
    fireEvent.click(reset);
    expect(useEditorStore.getState()).toMatchObject({ robotLimits: true, maxOmega: undefined, maxAlpha: undefined });
    expect(reset).toBeDisabled();
    commit("max acceleration", "12");
    expect(useEditorStore.getState()).toMatchObject({ robotLimits: false, maxA: 12 });
    expect(reset).toBeEnabled();
    act(() => useEditorStore.getState().undo());
    expect(useEditorStore.getState().robotLimits).toBe(true);
    expect(reset).toBeDisabled();
  });
});

describe("the Path section", () => {
  it("shows the project's alliance and writes it back", () => {
    show();
    const group = screen.getByRole("radiogroup", { name: "Alliance" });
    expect(within(group).getByRole("radio", { name: "Blue" })).toHaveAttribute("aria-checked", "true");
    fireEvent.click(within(group).getByRole("radio", { name: "Neutral" }));
    expect(useProjectStore.getState().paths.p1.origin).toBe("neutral");
    expect(within(group).getByRole("radio", { name: "Neutral" })).toHaveAttribute("aria-checked", "true");
  });

  it("reset odometry is path-wide and undoable", () => {
    show();
    const reset = screen.getByLabelText("path reset odometry");
    expect(reset).toBeChecked();
    fireEvent.click(reset);
    expect(useEditorStore.getState().resetOdometry).toBe(false);
    expect(reset).not.toBeChecked();
    act(() => useEditorStore.getState().undo());
    expect(reset).toBeChecked();
  });

  it("Speed sets every leg's preset as one undo step and reads Custom while the legs differ", () => {
    show();
    const speed = screen.getByLabelText("path speed");
    expect(selectedOption(speed)).toHaveTextContent("Default limits");
    selectOption(speed, "CAREFUL");
    expect(useEditorStore.getState().waypoints.slice(1).map((w) => w.preset)).toEqual(["CAREFUL", "CAREFUL"]);
    expect(selectedOption(speed)).toHaveTextContent("Careful");
    act(() => useEditorStore.getState().updateWaypoint(2, { preset: "HALF" }));
    expect(selectedOption(speed)).toHaveTextContent("Custom");
    act(() => useEditorStore.getState().undo());
    selectOption(speed, "defaults");
    expect(useEditorStore.getState().waypoints.slice(1).map((w) => w.preset ?? null)).toEqual([null, null]);
    act(() => useEditorStore.getState().undo());
    expect(useEditorStore.getState().waypoints.slice(1).map((w) => w.preset)).toEqual(["CAREFUL", "CAREFUL"]);
  });

  it("Curve sets every leg and shows no choice while the legs differ", () => {
    show();
    const curve = screen.getByRole("radiogroup", { name: "path curve" });
    fireEvent.click(within(curve).getByRole("radio", { name: "Straight" }));
    expect(useEditorStore.getState().waypoints.slice(1).map((w) => w.curve)).toEqual(["straight", "straight"]);
    act(() => useEditorStore.getState().updateWaypoint(1, { curve: "smooth" }));
    expect(within(curve).getAllByRole("radio").map((radio) => radio.getAttribute("aria-checked"))).toEqual(["false", "false"]);
  });

  test("the shared speed and curve read the legs only", () => {
    const leg = (patch: Partial<Waypoint>): Waypoint => ({ x: 0, y: 0, heading: "any", ...patch });
    expect(sharedLegSpeed([leg({ preset: "FULL" })])).toBe("defaults");
    expect(sharedLegSpeed([leg({}), leg({ preset: "FULL" }), leg({ preset: "FULL" })])).toBe("FULL");
    expect(sharedLegSpeed([leg({}), leg({ preset: "FULL" }), leg({})])).toBe("mixed");
    expect(sharedLegSpeed([leg({}), leg({ maxVel: 2 })])).toBe("mixed");
    expect(sharedLegCurve([leg({ curve: "straight" }), leg({})])).toBe("smooth");
    expect(sharedLegCurve([leg({}), leg({ curve: "straight" }), leg({})])).toBe("mixed");
  });

  it("a path with no leg offers no speed or curve", () => {
    useEditorStore.setState({ waypoints: [project.waypoints[0]] });
    show();
    expect(screen.getByLabelText("path speed")).toBeDisabled();
    expect(within(screen.getByRole("radiogroup", { name: "path curve" })).getByRole("radio", { name: "Straight" })).toBeDisabled();
  });
});

describe("the Waypoints section", () => {
  it("lists each waypoint with its badge and position, and its arrival time once planned", () => {
    show();
    open(/^Waypoints/);
    expect(screen.getByRole("button", { name: /^Waypoints/ })).toHaveTextContent("3");
    const start = screen.getByTestId("wp-row-0");
    expect(within(start).getByText("S")).toBeVisible();
    expect(start).toHaveTextContent("2, 2 m");
    expect(screen.getByTestId("wp-row-2")).toHaveTextContent("Waypoint 2");
    act(() => useEditorStore.setState({ plan: { samples: new Float64Array(15), stride: 5, count: 3, duration: 4,
      waypointTimes: new Float64Array([0, 1.5, 4]) } }));
    expect(screen.getByTestId("wp-row-1")).toHaveTextContent("1.5 s");
    expect(screen.getByTestId("wp-row-2")).toHaveTextContent("4 s");
  });

  it("adds a waypoint after the last and selects it", () => {
    show();
    open(/^Waypoints/);
    fireEvent.click(screen.getByRole("button", { name: "Add waypoint" }));
    expect(useEditorStore.getState().waypoints).toHaveLength(4);
    expect(useEditorStore.getState().selected).toBe(3);
  });

  it("comes first, open, and lists no per-leg chips", () => {
    useEditorStore.getState().updateWaypoint(1, { crossings: [{ terrainId: "bump", allowanceM: 0 }], junction: { type: "stop" },
      events: [{ id: "e", name: "intake", phase: "after" }] });
    const view = show();
    const sections = [...view.container.querySelectorAll("section[data-section]")].map((section) => section.getAttribute("data-section"));
    expect(sections).toEqual(["waypoints", "path", "limits", "items"]);
    expect(screen.getByRole("button", { name: /^Waypoints/ })).toHaveAttribute("aria-expanded", "true");
    expect(screen.queryByRole("button", { name: "Cross 1" })).toBeNull();
    expect(screen.queryByRole("button", { name: "Commands 1" })).toBeNull();
  });

  it("removes a waypoint from its row's trash button", () => {
    show();
    open(/^Waypoints/);
    fireEvent.click(within(screen.getByTestId("wp-row-1")).getByRole("button", { name: "Remove Waypoint 1" }));
    expect(useEditorStore.getState().waypoints.map((w) => w.id)).toEqual(["start", "two"]);
  });
});

describe("On this path", () => {
  it("lists every item and selects the one clicked", () => {
    useEditorStore.getState().updateWaypoint(2, { crossings: [{ terrainId: "bump", allowanceM: 0 }] });
    useEditorStore.getState().setAvoidance({ avoidZones: [{ kind: "circle", cx: 1, cy: 1, r: 1 }] });
    show();
    open(/^On this path/);
    const list = screen.getByRole("list", { name: "Items on this path" });
    expect(within(list).getAllByRole("listitem").map((item) => item.textContent)).toEqual(["Cross bumpleg 2", "Avoid · Circlepath"]);
    fireEvent.click(within(list).getByRole("button", { name: /^Avoid · Circle/ }));
    expect(selectPathItem(useEditorStore.getState())).toEqual({ kind: "avoid", index: 0 });
    expect(within(list).getByRole("button", { name: /^Avoid · Circle/ })).toHaveAttribute("aria-current", "true");
  });

  it("removes an item from its row's trash button", () => {
    useEditorStore.getState().setAvoidance({ avoidZones: [{ kind: "circle", cx: 1, cy: 1, r: 1 }] });
    show();
    open(/^On this path/);
    fireEvent.click(screen.getByRole("button", { name: "Remove Avoid · Circle" }));
    expect(useEditorStore.getState().avoidZones).toEqual([]);
  });

  it("names the empty state", () => {
    show();
    open(/^On this path/);
    expect(screen.getByText("Nothing on this path yet.")).toBeVisible();
  });
});
