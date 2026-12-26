import { quantizeDocument } from "../../units/documentPrecision";
import { selectOption, selectOptions, selectedOption } from "../../test/select";
import { beforeEach, expect, test } from "vitest";
import { render, screen, fireEvent, within, act } from "@testing-library/react";
import { WaypointInspector } from "./WaypointInspector";
import { AutoWaypointContext } from "./AutoWaypointContext";
import { currentEditorPlanStamp, useEditorStore, type Waypoint } from "./pathEditorStore";
import { usePoseStore } from "../poses/poseStore";
import { useBindingsStore } from "../bindings/bindingsStore";
import { useRobotStore, DEFAULT_ROBOT } from "../robot/robotStore";
import { useSettingsStore } from "../settings/settingsStore";
import { authoredLegLimits, pathLegLimits } from "./pathLimits";

beforeEach(() => {
  localStorage.clear();
  useEditorStore.setState(useEditorStore.getInitialState(), true);
  useRobotStore.setState({ config: structuredClone(DEFAULT_ROBOT), hydrated: true });
  usePoseStore.setState({ poses: {}, hydrated: true });
  useSettingsStore.setState({ units: "m", angularUnit: "deg", simpleNames: false, maxV: 4.5, maxA: 3, maxC: 8.1,
    autoPathLimits: { maxV: true, maxA: true, maxC: true } });
});

function seed() {
  useEditorStore.setState({ waypoints: [
    { id: "a", x: 0, y: 0, heading: { fixedRad: 0 } },
    { id: "b", x: 1.25, y: 2.5, heading: "any" },
  ] });
}
const radio = (group: string, name: string) =>
  fireEvent.click(within(screen.getByRole("radiogroup", { name: group })).getByRole("radio", { name }));
const commit = (label: string | RegExp, value: string) => {
  const el = screen.getByLabelText(label);
  fireEvent.change(el, { target: { value } });
  fireEvent.blur(el);
};
const legLimitFields = ["max vel", "max accel", "max centripetal here"];
/** a leg not on Custom shows no limit fields: its Speed choice lists the values it uses. */
const expectLegLimitsInherited = () => {
  expect(screen.queryByTestId("limit-values")).toBeNull();
  for (const label of legLimitFields) expect(screen.queryByLabelText(label)).toBeNull();
  expect(screen.queryByRole("group", { name: "Custom rotation limits", hidden: true })).toBeNull();
  expect(screen.queryByLabelText("max angular velocity")).toBeNull();
  expect(screen.queryByLabelText("max angular acceleration")).toBeNull();
};
/** clicks the option `value` of the segmented control named `label`. */
const pick = (label: string, value: string) =>
  fireEvent.click(screen.getByRole("radiogroup", { name: label }).querySelector(`[data-value="${value}"]`)!);
/** the checked option of the segmented control named `label`. */
const chosen = (label: string) =>
  screen.getByRole("radiogroup", { name: label }).querySelector('[aria-checked="true"]')?.getAttribute("data-value");
/** opens the panel section titled `title` when it is closed. */
const openSection = (title: RegExp | string) => {
  const head = screen.getByRole("button", { name: title });
  if (head.getAttribute("aria-expanded") === "false") fireEvent.click(head);
};

test("Rotation limits sit under the custom limits and store degree edits as SI with explicit robot resets", () => {
  seed();
  useEditorStore.setState({ maxOmega: 2, maxAlpha: 4 });
  render(<WaypointInspector index={1} />);
  expectLegLimitsInherited();
  selectOption(screen.getByLabelText("waypoint limits source"), "custom");
  expect(within(screen.getByTestId("waypoint-limits")).getByLabelText("max angular velocity")).toBeVisible();
  expect(screen.getByLabelText("max angular acceleration")).toBeVisible();
  commit("max angular velocity", "90");
  commit("max angular acceleration", "180");
  expect(useEditorStore.getState().waypoints[1]).toMatchObject(quantizeDocument({ maxAngVel: 1.5708, maxAngAccel: 3.1416 }));
  expect(screen.getByLabelText("max angular velocity")).toHaveValue("90");
  expect(screen.getByLabelText("max angular acceleration")).toHaveValue("180");
  commit("max angular velocity", "0");
  commit("max angular acceleration", "0");
  expect(useEditorStore.getState().waypoints[1]).toMatchObject({ maxAngVel: 0, maxAngAccel: 0 });
  selectOption(screen.getByLabelText("waypoint limits source"), "defaults");
  expectLegLimitsInherited();
  expect(useEditorStore.getState().waypoints[1]).toMatchObject({ maxAngVel: null, maxAngAccel: null });
  selectOption(screen.getByLabelText("waypoint limits source"), "custom");
  // the rotation limits come back blank.
  expect(screen.getByLabelText("max angular velocity")).toHaveValue("");
});

test("custom leg rotation limits use the angular preference without changing saved limits or headings", () => {
  seed();
  useEditorStore.setState({ maxOmega: 2, maxAlpha: 4 });
  useEditorStore.getState().updateWaypoint(1, { heading: { fixedRad: Math.PI / 4 } });
  useSettingsStore.setState({ angularUnit: "rad" });
  render(<WaypointInspector index={1} />);
  selectOption(screen.getByLabelText("waypoint limits source"), "custom");
  for (const [label, blank] of [["max angular velocity", "2"], ["max angular acceleration", "4"]]) {
    expect(screen.getByLabelText(label)).toHaveValue("");
    expect(screen.getByLabelText(label)).toHaveAttribute("placeholder", blank);
  }
  expect(screen.getByLabelText("max angular velocity").closest(".right-panel__row")!.textContent).toBe("Angular velocityrad/s");
  expect(screen.getByLabelText("max angular acceleration").closest(".right-panel__row")!.textContent).toBe("Angular accelerationrad/s²");
  expect(screen.getByLabelText("heading angle")).toHaveValue("0.785");
  commit("max angular velocity", "1.5");
  commit("max angular acceleration", "2.5");
  expect(useEditorStore.getState().waypoints[1]).toMatchObject(quantizeDocument({
    maxAngVel: 1.5, maxAngAccel: 2.5, heading: { fixedRad: Math.PI / 4 },
  }));
  const before = useEditorStore.getState();
  act(() => useSettingsStore.setState({ angularUnit: "deg" }));
  expect(screen.getByLabelText("max angular velocity")).toHaveValue("85.9");
  expect(screen.getByLabelText("max angular acceleration")).toHaveValue("143.2");
  expect(useEditorStore.getState()).toBe(before);
  act(() => useSettingsStore.setState({ angularUnit: "rad" }));
  expect(useEditorStore.getState()).toBe(before);
});

test.each([
  { maxAngVel: 0, maxAngAccel: 0 },
  { maxAngVel: 1.5708, maxAngAccel: 3.1416 },
])("saved angular limits $maxAngVel / $maxAngAccel survive linear edits", (angular) => {
  seed();
  useEditorStore.getState().updateWaypoint(1, { maxVel: 2, ...angular });
  const before = useEditorStore.getState();
  const view = render(<WaypointInspector index={1} />);
  expect(screen.getByLabelText("waypoint limits source")).toHaveValue("custom");
  expect(screen.getByLabelText("max angular velocity")).toBeVisible();
  expect(screen.getByLabelText("max angular acceleration")).toBeVisible();
  expect(useEditorStore.getState()).toBe(before);
  view.rerender(<WaypointInspector index={1} />);
  expect(useEditorStore.getState()).toBe(before);
  commit("max vel", "2.5");
  commit("max accel", "2");
  commit("max centripetal here", "3");
  expect(useEditorStore.getState().waypoints[1]).toMatchObject(quantizeDocument({ maxVel: 2.5, maxAccel: 2, maxCentripetal: 3, ...angular }));
});

test("differential custom limits hide rotation controls and preserve saved angular values", () => {
  seed();
  useRobotStore.getState().setRobot({ drivetrainType: "differential" });
  const angular = { maxAngVel: 1.5708, maxAngAccel: 3.1416 };
  useEditorStore.getState().updateWaypoint(1, { maxVel: 2, ...angular });
  render(<WaypointInspector index={1} />);
  expect(screen.getByLabelText("waypoint limits source")).toHaveValue("custom");
  expect(screen.queryByRole("group", { name: "Custom rotation limits", hidden: true })).toBeNull();
  expect(screen.queryByLabelText("max angular velocity")).toBeNull();
  expect(screen.queryByLabelText("max angular acceleration")).toBeNull();
  commit("max vel", "2.5");
  expect(useEditorStore.getState().waypoints[1]).toMatchObject(quantizeDocument({ maxVel: 2.5, ...angular }));
});

test("Position: X/Y fields move the waypoint, in the user's unit", () => {
  seed();
  render(<WaypointInspector index={1} />);
  commit("waypoint x", "3");
  expect(useEditorStore.getState().waypoints[1].x).toBeCloseTo(3);
  commit("waypoint y", "4");
  expect(useEditorStore.getState().waypoints[1].y).toBeCloseTo(4);
  act(() => useSettingsStore.setState({ units: "in" }));
  commit("waypoint x", "10");
  expect(useEditorStore.getState().waypoints[1].x).toBeCloseTo(0.254, 4);
});

test("linked positions stay synchronized until explicitly unlinked", () => {
  seed();
  const pickup = usePoseStore.getState().newPose("Pickup", { x: 5, y: 5, headingRad: Math.PI / 2 });
  render(<WaypointInspector index={1} />);
  selectOption(screen.getByLabelText("position source"), pickup.id);
  // A Hold heading stays the leg's own; only the position follows.
  expect(useEditorStore.getState().waypoints[1]).toMatchObject({ x: 5, y: 5, poseId: pickup.id, heading: "any" });
  selectOption(screen.getByLabelText("position source"), "__new");
  const saved = useEditorStore.getState().waypoints[1].poseId!;
  expect(saved).not.toBe(pickup.id);
  expect(usePoseStore.getState().poses[saved]).toMatchObject({ name: "Waypoint 1", x: 5, y: 5 });
  const name = screen.getByLabelText("waypoint name");
  fireEvent.change(name, { target: { value: "Pick up " } });
  expect(name).toHaveValue("Pick up ");
  fireEvent.change(name, { target: { value: "Pick up left" } });
  fireEvent.blur(name);
  expect(usePoseStore.getState().poses[saved].name).toBe("Pick up left");
  commit("waypoint x", "3");
  expect(useEditorStore.getState().waypoints[1]).toMatchObject({ x: 3, poseId: saved });
  expect(usePoseStore.getState().poses[saved].x).toBe(3);
  // Custom position in Source is the one way to unlink; there is no second button for it.
  expect(screen.queryByRole("button", { name: "Use coordinates" })).toBeNull();
  selectOption(screen.getByLabelText("position source"), "__custom");
  expect(useEditorStore.getState().waypoints[1]).toMatchObject({ x: 3, poseId: null });
  expect(screen.queryByLabelText("waypoint name")).toBeNull();
});

test("Position: a landmark is listed but cannot become a waypoint's destination", () => {
  seed();
  const hub = usePoseStore.getState().newLandmark("Hub", { x: 8, y: 4 });
  const before = useEditorStore.getState().waypoints[1];
  render(<WaypointInspector index={1} />);
  const option = selectOptions(screen.getByLabelText("position source")).find((item) => item.getAttribute("data-value") === hub.id)!;
  expect(option).toHaveAttribute("aria-disabled", "true");
  expect(option).toHaveTextContent("A landmark has no heading, so a path cannot drive to it.");
  expect(() => selectOption(screen.getByLabelText("position source"), hub.id)).toThrow(/disabled/);
  expect(useEditorStore.getState().waypoints[1]).toEqual(before);
});

test("Position: a pose that moves carries the waypoints set from it, heading included when fixed", () => {
  seed();
  const pose = usePoseStore.getState().newPose("Score", { x: 2, y: 2, headingRad: 0 });
  useEditorStore.getState().updateWaypoint(0, { poseId: pose.id });
  usePoseStore.getState().updatePose(pose.id, { x: 6, headingRad: Math.PI });
  expect(useEditorStore.getState().waypoints[0]).toMatchObject(quantizeDocument({ x: 6, y: 2, heading: { fixedRad: Math.PI } }));
  usePoseStore.getState().deletePose(pose.id);
  expect(useEditorStore.getState().waypoints[0]).toMatchObject({ x: 6, poseId: null });
});

test("start heading edits degrees without duplicating path-wide controls", () => {
  seed();
  render(<WaypointInspector index={0} />);
  expect(within(screen.getByTestId("wp-position")).getByText("Rotation (°)")).toBeInTheDocument();
  expect(screen.getByLabelText("heading angle")).toBeInTheDocument();
  expect(screen.queryByRole("radiogroup", { name: "heading mode" })).toBeNull();
  expect(screen.queryByLabelText("waypoint limits source")).toBeNull();
  commit("heading angle", "45");
  expect((useEditorStore.getState().waypoints[0].heading as { fixedRad: number }).fixedRad).toBeCloseTo(Math.PI / 4, 3);
  expect(screen.queryByTestId("wp-getting-here")).toBeNull();
  expect(screen.queryByTestId("wp-more")).toBeNull();
  expect(screen.queryByLabelText("path reset odometry")).toBeNull();
});

test("Start without a fixed heading says what to do and offers the one-click fix", () => {
  useEditorStore.setState({ waypoints: [{ id: "a", x: 0, y: 0, heading: "any" }, { id: "b", x: 1, y: 1, heading: "any" }] });
  render(<WaypointInspector index={0} />);
  expect(screen.getByRole("alert")).toHaveTextContent("Set a fixed start heading so autos can use this path.");
  fireEvent.click(screen.getByRole("button", { name: "Use zero rotation" }));
  expect(useEditorStore.getState().waypoints[0].heading).toEqual({ fixedRad: 0 });
  expect(screen.queryByRole("alert")).toBeNull();
});

test("position rotation switches between any, angle and field point without a separate heading section", () => {
  seed();
  render(<WaypointInspector index={1} />);
  const position = within(screen.getByTestId("wp-position"));
  expect(position.getByRole("radiogroup", { name: "heading mode" })).toBeVisible();
  expect(chosen("heading mode")).toBe("any");
  expect(screen.queryByLabelText("heading angle")).toBeNull();
  pick("heading mode", "fixed");
  expect(position.getByLabelText("heading angle")).toHaveValue("0");
  expect(useEditorStore.getState().waypoints[1].heading).toEqual({ fixedRad: 0 });
  commit("heading angle", "90");
  expect((useEditorStore.getState().waypoints[1].heading as { fixedRad: number }).fixedRad).toBeCloseTo(Math.PI / 2, 3);
  pick("heading mode", "face");
  expect(useEditorStore.getState().waypoints[1].heading).toEqual({ facePoint: { x: 2.25, y: 2.5 } });
  expect(position.getByRole("group", { name: "Aim target point" })).toBeVisible();
  expect(screen.queryByLabelText("heading angle")).toBeNull();
  commit("face x", "6");
  expect(useEditorStore.getState().waypoints[1].heading).toEqual({ facePoint: { x: 6, y: 2.5 } });
  pick("heading mode", "any");
  expect(useEditorStore.getState().waypoints[1].heading).toBe("any");
  expect(screen.queryByLabelText("face x")).toBeNull();
  expect(screen.queryByRole("region", { name: "Heading" })).toBeNull();
});

test("Heading offers Any, Angle and Point, with Any for a heading the planner picks", () => {
  seed();
  useSettingsStore.setState({ simpleNames: true });
  try {
    render(<WaypointInspector index={1} />);
    const radios = within(screen.getByRole("radiogroup", { name: "heading mode" })).getAllByRole("radio");
    expect(radios.map((option) => option.getAttribute("data-value"))).toEqual(["any", "fixed", "face"]);
    expect(radios.map((option) => option.textContent)).toEqual(["Any", "Angle", "Point"]);
    expect(chosen("heading mode")).toBe("any");
  } finally {
    useSettingsStore.setState({ simpleNames: false });
  }
});

test.each(["?", " ? ", ""])("entering %j in the heading angle sets the heading to Any", (entry) => {
  seed();
  useEditorStore.getState().updateWaypoint(1, { heading: { fixedRad: 1 } });
  render(<WaypointInspector index={1} />);
  commit("heading angle", entry);
  expect(useEditorStore.getState().waypoints[1].heading).toBe("any");
  expect(chosen("heading mode")).toBe("any");
  expect(screen.queryByLabelText("heading angle")).toBeNull();
});

test("typing ? in the heading angle sets Any before the field commits", () => {
  seed();
  useEditorStore.getState().updateWaypoint(1, { heading: { fixedRad: 1 } });
  render(<WaypointInspector index={1} />);
  fireEvent.change(screen.getByLabelText("heading angle"), { target: { value: "?" } });
  expect(useEditorStore.getState().waypoints[1].heading).toBe("any");
});

test("the start waypoint's heading angle keeps its value on a blank or ?", () => {
  seed();
  render(<WaypointInspector index={0} />);
  commit("heading angle", "?");
  expect(useEditorStore.getState().waypoints[0].heading).toEqual({ fixedRad: 0 });
  commit("heading angle", "");
  expect(useEditorStore.getState().waypoints[0].heading).toEqual({ fixedRad: 0 });
});

test("travel leg limits and final finish speed remain independently editable", () => {
  seed();
  render(<WaypointInspector index={1} />);
  expect(screen.getByRole("combobox", { name: "waypoint limits source" })).toHaveTextContent("Default limits");
  expectLegLimitsInherited();
  selectOption(screen.getByLabelText("waypoint limits source"), "custom");
  commit("max vel", "2.5");
  expect(useEditorStore.getState().waypoints[1].maxVel).toBeCloseTo(2.5);
  selectOption(screen.getByLabelText("waypoint limits source"), "HALF");
  expect(useEditorStore.getState().waypoints[1].preset).toBe("HALF");
  expectLegLimitsInherited();
  expect(chosen("waypoint transition")).toBe("stop");
  expect(screen.queryByLabelText("end vel")).toBeNull();
  pick("waypoint transition", "smooth");
  commit("end vel", "1.5");
  expect(useEditorStore.getState().waypoints[1].endVel).toBeCloseTo(1.5);
  commit("end vel", "");
  expect(useEditorStore.getState().waypoints[1].endVel).toBe(0);
  expect(chosen("waypoint transition")).toBe("stop");
  radio("curve", "Straight");
  expect(useEditorStore.getState().waypoints[1].curve).toBe("straight");
});

test("the limits selector shows the selected source and numeric choices with keyboard preset selection", () => {
  seed();
  render(<WaypointInspector index={1} />);
  const select = screen.getByRole("combobox", { name: "waypoint limits source" });
  expect(select).toHaveTextContent("Default limits");
  expect(select).toHaveValue("defaults");
  expect(screen.getAllByRole("combobox", { name: /limits source/ })).toEqual([select]);
  expect(screen.queryByRole("button", { name: /Reset|Path defaults|inherit previous limits/ })).toBeNull();
  expectLegLimitsInherited();
  fireEvent.click(select);
  const options = screen.getAllByRole("option");
  expect(options.map((option) => option.getAttribute("data-value"))).toEqual(["defaults", "FULL", "CAREFUL", "HALF", "CRAWL", "custom"]);
  // Custom names no values until one is typed.
  for (const option of options.filter((option) => option.getAttribute("data-value") !== "custom")) {
    expect(within(option).getByText("Velocity")).toBeVisible();
    expect(within(option).getByText("Acceleration")).toBeVisible();
    expect(within(option).getByText("Centripetal")).toBeVisible();
    expect(option).not.toHaveTextContent(/Angular|°\/s/);
  }
  expect(options[0]).toHaveTextContent("Default limitsVelocity4.5 m/sAcceleration3 m/s²Centripetal8.1 m/s²");
  expect(options.find((option) => option.getAttribute("data-value") === "custom")).toHaveTextContent(/^Custom$/);
  const careful = screen.getAllByRole("option").find((option) => option.getAttribute("data-value") === "CAREFUL")!;
  expect(careful).toHaveTextContent("CarefulVelocity4.79 m/sAcceleration7.94 m/s²Centripetal7.94 m/s²");
  fireEvent.keyDown(select, { key: "c" });
  fireEvent.keyDown(select, { key: "a" });
  fireEvent.keyDown(select, { key: "Enter" });
  expect(useEditorStore.getState().waypoints[1].preset).toBe("CAREFUL");
  expect(select).toHaveTextContent("Careful");
  expect(select).toHaveValue("CAREFUL");
  expectLegLimitsInherited();
  // Custom opens on the preset's own values, as one undo step.
  selectOption(select, "custom");
  expect(screen.getByLabelText("max vel")).toHaveValue("4.79");
  expect(screen.getByLabelText("max accel")).toHaveValue("7.94");
  expect(screen.getByLabelText("max centripetal here")).toHaveValue("7.94");
  expect(useEditorStore.getState().waypoints[1]).toMatchObject({ preset: null, maxVel: 4.79, maxAccel: 7.937, maxCentripetal: 7.937 });
  act(() => useEditorStore.getState().undo());
  expect(useEditorStore.getState().waypoints[1]).toMatchObject({ preset: "CAREFUL" });
  selectOption(select, "custom");
  commit("max accel", "2");
  commit("max centripetal here", "4");
  expect(useEditorStore.getState().waypoints[1]).toMatchObject({ preset: null, maxVel: 4.79, maxAccel: 2, maxCentripetal: 4 });
  expect(select).toHaveTextContent("Custom");
  expect(select).toHaveValue("custom");
});

test("presets with no net drive force are disabled and recover after a current change", () => {
  seed();
  const config = { ...structuredClone(DEFAULT_ROBOT), driveSpeedAt12V: "4", slip: "24",
    modules: DEFAULT_ROBOT.modules.map((m) => ({ ...m, motor: "NEO", gearing: "6", wheel: "0.05 m" })) };
  useRobotStore.setState({ config });
  render(<WaypointInspector index={1} />);
  const select = screen.getByRole("combobox", { name: "waypoint limits source" });
  fireEvent.click(select);
  const careful = screen.getByRole("option", { name: /Careful/ });
  expect(careful).toHaveAttribute("aria-disabled", "true");
  expect(careful).toHaveTextContent(/current.*drivetrain losses/i);
  fireEvent.click(careful);
  expect(useEditorStore.getState().waypoints[1].preset).toBeUndefined();
  fireEvent.keyDown(select, { key: "Escape" });
  act(() => useEditorStore.getState().updateWaypoint(1, { preset: "CAREFUL" }));
  expect(screen.getByRole("alert")).toHaveTextContent(/current.*drivetrain losses/i);
  act(() => useRobotStore.setState({ config: { ...config, slip: "80" } }));
  expect(screen.queryByRole("alert")).toBeNull();
  fireEvent.click(select);
  expect(screen.getByRole("option", { name: /Careful/ })).not.toHaveAttribute("aria-disabled", "true");
});

test("standard control has no per-leg mode or tuning selector", () => {
  seed();
  render(<WaypointInspector index={1} />);
  expect(screen.queryByLabelText("control type")).toBeNull();
  expect(screen.queryByLabelText("control argument")).toBeNull();
});

test("editing and switching limit sources updates following inherited legs and supports undo", () => {
  const store = useEditorStore.getState();
  for (let i = 0; i < 5; i++) store.addWaypoint(i, 1);
  store.updateWaypoint(3, { maxVel: 1.5 });
  const view = render(<WaypointInspector index={1} />);
  selectOption(screen.getByLabelText("waypoint limits source"), "custom");
  commit("max vel", "2");
  expect(pathLegLimits(useEditorStore.getState()).map((leg) => leg.maxV)).toEqual([4.5, 2, 2, 1.5, 1.5]);
  view.rerender(<WaypointInspector index={2} />);
  const select = screen.getByRole("combobox", { name: "waypoint limits source" });
  expect(select).toHaveTextContent("Same as Waypoint 1");
  expect(select).toHaveValue("previous");
  expectLegLimitsInherited();
  selectOption(select, "custom");
  commit("max vel", "3");
  expect(pathLegLimits(useEditorStore.getState()).map((leg) => leg.maxV)).toEqual([4.5, 2, 3, 1.5, 1.5]);
  selectOption(select, "previous");
  expectLegLimitsInherited();
  expect(pathLegLimits(useEditorStore.getState())[2].maxV).toBe(2);
  expect(useEditorStore.getState().waypoints[2]).toMatchObject({ inheritLimits: true, preset: null,
    maxVel: null, maxAccel: null, maxCentripetal: null });
  selectOption(select, "defaults");
  expectLegLimitsInherited();
  expect(useEditorStore.getState().waypoints[2]).toMatchObject({ inheritLimits: false, preset: null,
    maxVel: null, maxAccel: null, maxCentripetal: null });
  expect(pathLegLimits(useEditorStore.getState()).map((leg) => leg.maxV)).toEqual([4.5, 2, 4.5, 1.5, 1.5]);
  act(() => useEditorStore.getState().undo());
  expectLegLimitsInherited();
  expect(select).toHaveValue("previous");
  expect(pathLegLimits(useEditorStore.getState()).map((leg) => leg.maxV)).toEqual([4.5, 2, 2, 1.5, 1.5]);
  act(() => useEditorStore.getState().undo());
  expect(select).toHaveValue("custom");
  expect(screen.getByLabelText("max vel")).toHaveValue("3");
  act(() => useEditorStore.getState().redo());
  expect(select).toHaveValue("previous");
  expectLegLimitsInherited();
  view.rerender(<WaypointInspector index={1} />);
  commit("max vel", "2.25");
  expect(pathLegLimits(useEditorStore.getState()).map((leg) => leg.maxV)).toEqual([4.5, 2.25, 2.25, 1.5, 1.5]);
});

test.each([
  [1, undefined, "defaults", 4.5],
  [1, true, "defaults", 4.5],
  [1, false, "defaults", 4.5],
  [2, undefined, "defaults", 4.5],
  [2, false, "defaults", 4.5],
  [2, true, "previous", 2],
] as const)("leg %i with inheritLimits %s displays %s without changing saved limits", (index, inheritLimits, source, velocity) => {
  seed();
  useEditorStore.setState((s) => ({ waypoints: [s.waypoints[0],
    { ...s.waypoints[1], ...(index === 2 ? { maxVel: 2, maxAccel: 1, maxCentripetal: 3 } : { inheritLimits }) },
    { id: "c", x: 2.5, y: 5, heading: "any", inheritLimits },
  ] }));
  const before = useEditorStore.getState().waypoints;
  render(<WaypointInspector index={index} />);
  const select = screen.getByRole("combobox", { name: "waypoint limits source" });
  expect(select).toHaveValue(source);
  expectLegLimitsInherited();
  expect(pathLegLimits(useEditorStore.getState())[index].maxV).toBe(velocity);
  const previous = selectOptions(select).find((option) => option.getAttribute("data-value") === "previous");
  if (index === 1) expect(previous).toBeUndefined();
  else expect(previous).toHaveTextContent("Same as Waypoint 1Velocity2 m/sAcceleration1 m/s²Centripetal3 m/s²");
  expect(useEditorStore.getState().waypoints).toBe(before);
  expect(useEditorStore.getState().past).toHaveLength(0);
});

test("inherited path defaults display Default limits without breaking inheritance", () => {
  const store = useEditorStore.getState();
  for (let index = 0; index < 4; index++) store.addWaypoint(index, 0);
  const before = useEditorStore.getState().waypoints;
  const view = render(<WaypointInspector index={2} />);
  const select = screen.getByLabelText("waypoint limits source");
  expect(select).toHaveTextContent("Default limits");
  expect(select).not.toHaveTextContent("Same as Leg");
  expect(select).toHaveValue("defaults");
  expect(selectOptions(select).map((option) => option.getAttribute("data-value"))).not.toContain("previous");
  expectLegLimitsInherited();
  expect(useEditorStore.getState().waypoints).toBe(before);
  expect(useEditorStore.getState().waypoints[2].inheritLimits).toBe(true);

  act(() => store.setConstraints({ maxV: 3.25 }));
  expect(pathLegLimits(useEditorStore.getState())[2].maxV).toBe(3.25);
  expect(select).toHaveTextContent("Default limits");
  act(() => store.updateWaypoint(1, { inheritLimits: false, maxVel: 2 }));
  expect(select).toHaveTextContent("Same as Waypoint 1");
  expect(selectOptions(select).map((option) => option.getAttribute("data-value"))).toContain("previous");
  expect(pathLegLimits(useEditorStore.getState())[2].maxV).toBe(2);
  act(() => store.updateWaypoint(1, { maxVel: null }));
  expect(select).toHaveTextContent("Default limits");
  expectLegLimitsInherited();
  expect(selectOptions(select).map((option) => option.getAttribute("data-value"))).not.toContain("previous");

  view.rerender(<WaypointInspector index={3} />);
  expect(screen.getByLabelText("waypoint limits source")).toHaveTextContent("Default limits");
  expect(pathLegLimits(useEditorStore.getState())[3].maxV).toBe(3.25);
  expect(useEditorStore.getState().waypoints[3].inheritLimits).toBe(true);
});

test("default-valued preceding legs do not add a redundant inheritance option for custom or reset legs", () => {
  const store = useEditorStore.getState();
  for (let index = 0; index < 3; index++) store.addWaypoint(index, 0);
  store.updateWaypoint(2, { inheritLimits: false, maxVel: 2 });
  render(<WaypointInspector index={2} />);
  const select = screen.getByLabelText("waypoint limits source");
  expect(select).toHaveValue("custom");
  expect(selectOptions(select).map((option) => option.getAttribute("data-value"))).not.toContain("previous");
  selectOption(select, "defaults");
  expect(select).toHaveValue("defaults");
  expectLegLimitsInherited();
  expect(useEditorStore.getState().waypoints[2].inheritLimits).toBe(false);
  act(() => store.updateWaypoint(1, { inheritLimits: false, maxVel: 2.5 }));
  expect(select).toHaveValue("defaults");
  expect(pathLegLimits(useEditorStore.getState())[2].maxV).toBe(4.5);
});

test.each(["maxVel", "maxAccel", "maxCentripetal"] as const)(
  "the inheritance option appears only when preceding %s differs from defaults", (key) => {
  const store = useEditorStore.getState();
  for (let index = 0; index < 3; index++) store.addWaypoint(index, 0);
  store.updateWaypoint(1, { inheritLimits: false, maxVel: 4.5, maxAccel: 3, maxCentripetal: 8.1 });
  const before = useEditorStore.getState().waypoints;
  render(<WaypointInspector index={2} />);
  const select = screen.getByLabelText("waypoint limits source");
  expect(select).toHaveValue("defaults");
  expect(selectOptions(select).map((option) => option.getAttribute("data-value"))).not.toContain("previous");
  expect(useEditorStore.getState().waypoints).toBe(before);
  act(() => store.updateWaypoint(1, { [key]: 2 }));
  expect(select).toHaveValue("previous");
  expect(selectOptions(select).map((option) => option.getAttribute("data-value"))).toContain("previous");
  expect(useEditorStore.getState().waypoints[2].inheritLimits).toBe(true);
  expectLegLimitsInherited();
});

test("a default leg shows its limits; Custom starts blank with Default limits as placeholders, and blank ones keep them", () => {
  seed();
  render(<WaypointInspector index={1} />);
  const select = screen.getByLabelText("waypoint limits source");
  const before = useEditorStore.getState().waypoints;
  expectLegLimitsInherited();
  expect(useEditorStore.getState().waypoints).toBe(before);
  expect(useEditorStore.getState().past).toHaveLength(0);
  expect(select).toHaveValue("defaults");

  selectOption(select, "custom");
  expect(select).toHaveValue("custom");
  expect(useEditorStore.getState().waypoints).toBe(before);
  expect(useEditorStore.getState().past).toHaveLength(0);
  for (const label of legLimitFields) {
    expect(screen.getByLabelText(label)).toBeEnabled();
    expect(screen.getByLabelText(label)).toHaveValue("");
    // the placeholder is the Default limits value a blank field uses.
    expect(screen.getByLabelText(label)).toHaveAttribute("placeholder", expect.stringMatching(/^\d+(\.\d+)?$/));
  }
  commit("max vel", "2");
  expect(useEditorStore.getState().waypoints[1]).toMatchObject({ maxVel: 2 });
  expect(pathLegLimits(useEditorStore.getState())[1]).toMatchObject({ maxV: 2, maxA: 3, maxC: 8.1 });
  commit("max accel", "2");
  commit("max centripetal here", "2");
  expect(useEditorStore.getState().waypoints[1]).toMatchObject({ maxVel: 2, maxAccel: 2, maxCentripetal: 2 });
  // blanking a field returns that one limit to Default limits.
  commit("max accel", "");
  expect(useEditorStore.getState().waypoints[1].maxAccel).toBeNull();
  expect(screen.getByLabelText("max accel")).toHaveAttribute("placeholder", "3");
  expect(pathLegLimits(useEditorStore.getState())[1]).toMatchObject({ maxV: 2, maxA: 3, maxC: 2 });
  expect(useEditorStore.getState()).toMatchObject({ maxV: 4.5, maxA: 3, maxC: 8.1 });

  selectOption(select, "defaults");
  expectLegLimitsInherited();
  expect(selectedOption(select)).toHaveTextContent("Default limitsVelocity4.5 m/sAcceleration3 m/s²Centripetal8.1 m/s²");
  expect(pathLegLimits(useEditorStore.getState())[1]).toMatchObject({ maxV: 4.5, maxA: 3, maxC: 8.1 });
});

test.each(["defaults", "previous", "FULL", "CAREFUL", "HALF", "CRAWL"] as const)(
  "Custom from %s starts from that choice's limits, and undo/redo restores field visibility without hiding zone status", (source) => {
  const store = useEditorStore.getState();
  for (let index = 0; index < 4; index++) store.addWaypoint(index, 0);
  store.updateWaypoint(1, { maxVel: 2, maxAccel: 1, maxCentripetal: 3 });
  if (source !== "previous") store.updateWaypoint(2, { inheritLimits: false,
    preset: source === "defaults" ? null : source });
  useEditorStore.setState({ constraintZones: [{ id: "slow", name: "Slow", startT: 1 / 3, endT: 2 / 3,
    maxVel: 0.5, maxAccel: 0.25 }] });
  const original = useEditorStore.getState().waypoints[2];
  const defaults = { maxV: useEditorStore.getState().maxV, maxA: useEditorStore.getState().maxA, maxC: useEditorStore.getState().maxC };
  const chosen = authoredLegLimits(useEditorStore.getState())[2];
  render(<WaypointInspector index={2} />);
  const select = screen.getByRole("combobox", { name: "waypoint limits source" });
  expect(select).toHaveValue(source);
  expectLegLimitsInherited();
  const status = within(screen.getByTestId("waypoint-limits")).getByRole("status");
  expect(status).toHaveTextContent("Speed zone");
  expect(status).toHaveTextContent("Velocity0.5 m/sAcceleration0.25 m/s²");

  selectOption(select, "custom");
  expect(select).toHaveValue("custom");
  expect(useEditorStore.getState().waypoints[2]).toMatchObject({ inheritLimits: false });
  expect(useEditorStore.getState().waypoints[2].preset ?? null).toBeNull();
  expect(screen.getByTestId("limit-values")).toBeVisible();
  // Default limits opens blank, each blank taking Default limits; any other choice opens on its own values.
  if (source === "defaults") for (const label of legLimitFields) expect(screen.getByLabelText(label)).toHaveValue("");
  else expect(useEditorStore.getState().waypoints[2]).toMatchObject({ maxVel: chosen.maxV, maxAccel: chosen.maxA, maxCentripetal: chosen.maxC });
  expect(authoredLegLimits(useEditorStore.getState())[2]).toMatchObject(source === "defaults" ? defaults
    : { maxV: chosen.maxV, maxA: chosen.maxA, maxC: chosen.maxC });
  expect(within(screen.getByTestId("waypoint-limits")).getByRole("status")).toHaveTextContent("Speed zone");

  commit("max vel", "1.5");
  expect(useEditorStore.getState().waypoints[2].maxVel).toBe(1.5);
  act(() => useEditorStore.getState().undo());
  expect(useEditorStore.getState().waypoints[2].maxVel ?? null).toBe(source === "defaults" ? null : chosen.maxV);
  expect(select).toHaveValue("custom");
  act(() => useEditorStore.getState().redo());
  expect(screen.getByLabelText("max vel")).toHaveValue("1.5");

  selectOption(select, source);
  expect(select).toHaveValue(source);
  expectLegLimitsInherited();
  expect(within(screen.getByTestId("waypoint-limits")).getByRole("status")).toHaveTextContent("Speed zone");
  act(() => useEditorStore.getState().undo());
  expect(select).toHaveValue("custom");
  expect(screen.getByLabelText("max vel")).toHaveValue("1.5");
  act(() => useEditorStore.getState().undo());
  act(() => useEditorStore.getState().undo());
  if (source !== "defaults") {
    expect(select).toHaveValue(source);
    expect(useEditorStore.getState().waypoints[2]).toEqual(original);
    expectLegLimitsInherited();
  }
});

test("speed zone caps stay separate from authored values and do not propagate into inherited legs", () => {
  const store = useEditorStore.getState();
  for (let index = 0; index < 4; index++) store.addWaypoint(index, 0);
  store.updateWaypoint(1, { maxVel: 2, maxAccel: 1, maxCentripetal: 3 });
  useEditorStore.setState({ constraintZones: [{ id: "slow", name: "Slow", startT: 0, endT: 1 / 3, maxVel: 0.5, maxAccel: 0.25 }] });
  const view = render(<WaypointInspector index={1} />);
  const limits = within(screen.getByTestId("waypoint-limits"));
  expect(limits.getByLabelText("max vel")).toHaveValue("2");
  expect(limits.getByLabelText("max accel")).toHaveValue("1");
  expect(limits.getByLabelText("max centripetal here")).toHaveValue("3");
  expect(limits.getByRole("status")).toHaveTextContent("Speed zone");
  expect(limits.getByRole("status")).toHaveTextContent("Velocity0.5 m/sAcceleration0.25 m/s²Centripetal3 m/s²");
  commit("max vel", "2.5");
  expect(useEditorStore.getState().waypoints[1]).toMatchObject({ maxVel: 2.5, maxAccel: 1, maxCentripetal: 3 });
  expect(pathLegLimits(useEditorStore.getState()).slice(1).map((leg) => [leg.maxV, leg.maxA]))
    .toEqual([[0.5, 0.25], [2.5, 1], [2.5, 1]]);
  view.rerender(<WaypointInspector index={2} />);
  expect(screen.getByRole("combobox", { name: "waypoint limits source" })).toHaveValue("previous");
  expectLegLimitsInherited();
  expect(selectedOption(screen.getByLabelText("waypoint limits source")))
    .toHaveTextContent("Same as Waypoint 1Velocity2.5 m/sAcceleration1 m/s²Centripetal3 m/s²");
  expect(within(screen.getByTestId("waypoint-limits")).queryByRole("status")).toBeNull();
  selectOption(screen.getByLabelText("waypoint limits source"), "custom");
  // Custom opens on the authored limits of the waypoint before, never the speed zone's caps.
  expect(useEditorStore.getState().waypoints[2]).toMatchObject({ inheritLimits: false, maxVel: 2.5, maxAccel: 1, maxCentripetal: 3 });
  expect(within(screen.getByTestId("limit-values")).getByLabelText("max vel")).toHaveValue("2.5");
  expect(screen.getByLabelText("max vel")).toHaveAttribute("placeholder", expect.stringMatching(/^\d+(\.\d+)?$/));
});

test("Default limits follows the path's default limits while Same as Waypoint keeps the values of the waypoint before", () => {
  const store = useEditorStore.getState();
  for (let index = 0; index < 3; index++) store.addWaypoint(index, 0);
  store.updateWaypoint(1, { maxVel: 2, maxAccel: 1, maxCentripetal: 3 });
  render(<WaypointInspector index={2} />);
  const select = screen.getByRole("combobox", { name: "waypoint limits source" });
  expect(select).toHaveValue("previous");
  expectLegLimitsInherited();
  expect(selectedOption(select)).toHaveTextContent("Same as Waypoint 1Velocity2 m/sAcceleration1 m/s²Centripetal3 m/s²");
  selectOption(select, "defaults");
  expectLegLimitsInherited();
  expect(selectedOption(select)).toHaveTextContent("Default limitsVelocity4.5 m/sAcceleration3 m/s²Centripetal8.1 m/s²");
  act(() => useEditorStore.getState().setConstraints({ maxV: 3.25, maxA: 2.25, maxC: 6 }));
  expectLegLimitsInherited();
  expect(selectedOption(select)).toHaveTextContent("Default limitsVelocity3.25 m/sAcceleration2.25 m/s²Centripetal6 m/s²");
  expect(pathLegLimits(useEditorStore.getState())[2]).toMatchObject({ maxV: 3.25, maxA: 2.25, maxC: 6 });
  act(() => useEditorStore.getState().useRobotLimits());
  const defaults = useEditorStore.getState();
  expectLegLimitsInherited();
  const option = selectedOption(select);
  expect(option).toHaveTextContent(`Velocity${Number(defaults.maxV.toFixed(2))} m/s`);
  expect(option).toHaveTextContent(`Acceleration${Number(defaults.maxA.toFixed(2))} m/s²`);
  expect(option).toHaveTextContent(`Centripetal${Number(defaults.maxC.toFixed(2))} m/s²`);
  expect(pathLegLimits(defaults)[2]).toMatchObject({ maxV: defaults.maxV, maxA: defaults.maxA, maxC: defaults.maxC });
  selectOption(select, "previous");
  act(() => useEditorStore.getState().setConstraints({ maxV: 3.5 }));
  expectLegLimitsInherited();
  expect(selectedOption(select)).toHaveTextContent("Same as Waypoint 1Velocity2 m/sAcceleration1 m/s²Centripetal3 m/s²");
  expect(pathLegLimits(useEditorStore.getState())[2]).toMatchObject({ maxV: 2, maxA: 1, maxC: 3 });
});

test("Custom on a leg inheriting Default limits stores nothing, so the leg keeps following", () => {
  const store = useEditorStore.getState();
  for (let index = 0; index < 3; index++) store.addWaypoint(index, 0);
  expect(useEditorStore.getState().waypoints[2].inheritLimits).toBe(true);
  const view = render(<WaypointInspector index={2} />);
  const select = screen.getByLabelText("waypoint limits source");
  expect(select).toHaveValue("defaults");
  const before = useEditorStore.getState().waypoints;
  const history = useEditorStore.getState().past.length;
  selectOption(select, "custom");
  expect(select).toHaveValue("custom");
  expect(within(screen.getByTestId("limit-values")).getByLabelText("max vel")).toHaveValue("");
  expect(screen.getByLabelText("max vel")).toHaveAttribute("placeholder", expect.stringMatching(/^\d+(\.\d+)?$/));
  expect(useEditorStore.getState().waypoints).toBe(before);
  expect(useEditorStore.getState().past).toHaveLength(history);
  // with nothing typed, the leg still follows the one before it.
  view.rerender(<WaypointInspector index={1} />);
  act(() => useEditorStore.getState().updateWaypoint(1, { inheritLimits: false, maxVel: 2 }));
  expect(pathLegLimits(useEditorStore.getState())[2].maxV).toBe(2);
  // with the leg before now different, the leg reads as following it.
  view.rerender(<WaypointInspector index={2} />);
  expect(screen.getByLabelText("waypoint limits source")).toHaveValue("previous");
});

test("invalid limits leave a Custom field as it was", () => {
  const store = useEditorStore.getState();
  for (let index = 0; index < 3; index++) store.addWaypoint(index, 0);
  store.updateWaypoint(1, { maxVel: 2, maxAccel: 1, maxCentripetal: 3 });
  render(<WaypointInspector index={2} />);
  const select = screen.getByLabelText("waypoint limits source");
  expect(select).toHaveValue("previous");
  selectOption(select, "custom");
  commit("max vel", "2");
  commit("max accel", "1");
  commit("max centripetal here", "3");
  const before = useEditorStore.getState().waypoints;
  for (const label of legLimitFields) for (const value of ["0", "-2", "NaN"]) commit(label, value);
  expect(screen.getByLabelText("max vel")).toHaveValue("2");
  expect(screen.getByLabelText("max accel")).toHaveValue("1");
  expect(screen.getByLabelText("max centripetal here")).toHaveValue("3");
  expect(useEditorStore.getState().waypoints).toBe(before);
  expect(select).toHaveValue("custom");
});

test.each(["purePursuit", "regulatedPursuit", "stanley", "adaptive", "decoupled", "governed", "learning", "selfTuning", "advanced"])(
  "a saved %s leg requires explicit conversion without changing its geometry",
  (follow) => {
    seed();
    useEditorStore.getState().updateWaypoint(1, { follow, followArg: 0.8, curve: "straight" });
    render(<WaypointInspector index={1} />);
    expect(screen.getByRole("alert")).toHaveTextContent("is no longer available");
    fireEvent.click(screen.getByRole("button", { name: "Use standard control" }));
    expect(useEditorStore.getState().waypoints[1]).toMatchObject({ x: 1.25, y: 2.5, curve: "straight" });
    expect(useEditorStore.getState().waypoints[1].follow).toBeUndefined();
    expect(useEditorStore.getState().waypoints[1].followArg).toBeUndefined();
    expect(screen.queryByRole("alert")).toBeNull();
    act(() => useEditorStore.getState().undo());
    expect(useEditorStore.getState().waypoints[1]).toMatchObject({ follow, followArg: 0.8, curve: "straight" });
    expect(screen.getByRole("alert")).toHaveTextContent("is no longer available");
  },
);

test("Arrival exposes intermediate transitions and passing speed without a disclosure", () => {
  seed();
  useEditorStore.setState((s) => ({ waypoints: [...s.waypoints, { id: "c", x: 4, y: 5, heading: "any" }] }));
  render(<WaypointInspector index={1} />);
  const motion = within(screen.getByTestId("wp-getting-here"));
  expect(motion.getByLabelText("waypoint transition")).toBeVisible();
  expect(motion.getByLabelText("Through fraction")).toHaveValue("100");
  pick("waypoint transition", "wait");
  expect(useEditorStore.getState().waypoints[1].junction).toEqual({ type: "wait", seconds: 1 });
  commit("wait seconds", "2");
  expect(useEditorStore.getState().waypoints[1].junction).toEqual({ type: "wait", seconds: 2 });
  pick("waypoint transition", "smooth");
  commit("Through fraction", "50");
  expect(useEditorStore.getState().waypoints[1].junction).toEqual({ type: "smooth", fraction: 0.5 });
  // Full-speed THROUGH is the default, so no explicit junction is stored.
  act(() => useEditorStore.getState().beginGesture());
  commit("Through fraction", "100");
  act(() => useEditorStore.getState().endGesture());
  expect(useEditorStore.getState().waypoints[1].junction).toBeNull();
  act(() => useEditorStore.getState().undo());
  expect(motion.getByLabelText("Through fraction")).toHaveValue("50");
});

test("the passing speed never stores a 0% pass-through, which Tempo reads as a stop", () => {
  seed();
  useEditorStore.setState((s) => ({ waypoints: [...s.waypoints, { id: "c", x: 4, y: 5, heading: "any" }] }));
  render(<WaypointInspector index={1} />);
  commit("Through fraction", "0");
  expect(useEditorStore.getState().waypoints[1].junction).toEqual({ type: "smooth", fraction: 0.01 });
});

test("the drive's conditions sit in Conditions, closed until opened; crossing is under Position and extension with the drive", () => {
  seed();
  render(<WaypointInspector index={1} />);
  expect(within(screen.getByTestId("wp-getting-here")).getByRole("radiogroup", { name: "curve" })).toBeVisible();
  const more = within(screen.getByTestId("wp-more"));
  const head = more.getByRole("button", { name: "Conditions" });
  if (head.getAttribute("aria-expanded") === "true") fireEvent.click(head);
  expect(more.queryByLabelText("arrive with command")).toBeNull();
  fireEvent.click(head);
  for (const label of ["arrive with command", "stay within"]) expect(more.getByLabelText(label)).toBeVisible();
  for (const label of ["crossing", "robot extension mode"]) expect(more.queryByLabelText(label)).toBeNull();
  expect(within(screen.getByTestId("wp-position")).getByLabelText("crossing")).toBeVisible();
  expect(within(screen.getByTestId("wp-getting-here")).getByLabelText("robot extension mode")).toBeVisible();
  // the extension's derived size is not shown; picking a mode stores what it always stored.
  expect(screen.queryByTestId("wp-extension-size")).toBeNull();
  expect(screen.queryByTestId("seg-constraints")).toBeNull();
  expect(screen.queryByTestId("seg-extension")).toBeNull();
  expect(screen.queryByTestId("seg-crossings")).toBeNull();
  // a drive with no ending of its own offers no Clear ending.
  expect(more.queryByRole("button", { name: "Clear ending" })).toBeNull();
  expect(screen.queryByLabelText("segment timeout")).toBeNull();
});

test("the way here lists its rotation markers, and picking one selects it for its own panel", () => {
  seed();
  render(<WaypointInspector index={1} />);
  act(() => useEditorStore.getState().addRotTarget(1, 0.5, Math.PI / 4));
  openSection(/^Rotation/);
  const section = within(screen.getByTestId("wp-rotation"));
  const id = useEditorStore.getState().rotTargets[0].id;
  expect(section.getByTestId(`wp-rotation-${id}`)).toHaveTextContent("Target 45°50%");
  fireEvent.click(section.getByTestId(`wp-rotation-${id}`));
  expect(useEditorStore.getState().selectedRot).toBe(id);
  fireEvent.click(section.getByRole("button", { name: "Add rotation target" }));
  expect(useEditorStore.getState().rotTargets.filter((target) => target.segment === 1)).toHaveLength(2);
  expect(within(screen.getByTestId("wp-position")).getByRole("radiogroup", { name: "heading mode" })).toBeVisible();
  fireEvent.click(section.getByRole("button", { name: "Remove Target 45°" }));
  expect(useEditorStore.getState().rotTargets.map((target) => target.id)).not.toContain(id);
});

test("a rotation marker's angle reads in radians to three decimals", () => {
  seed();
  useSettingsStore.setState({ angularUnit: "rad" });
  render(<WaypointInspector index={1} />);
  act(() => useEditorStore.getState().addRotTarget(1, 0.5, Math.PI / 4));
  openSection(/^Rotation/);
  const id = useEditorStore.getState().rotTargets[0].id;
  expect(screen.getByTestId(`wp-rotation-${id}`)).toHaveTextContent("Target 0.785 rad50%");
});

test("the bias is Automatic until set, then edited by direction and reach and removed from its row", () => {
  seed();
  useEditorStore.setState((s) => ({ waypoints: [...s.waypoints, { id: "c", x: 4, y: 2.5, heading: "any" }] }));
  render(<WaypointInspector index={1} />);
  expect(screen.getByTestId("wp-bias")).toHaveTextContent("Automatic");
  fireEvent.click(screen.getByRole("button", { name: "Set bias" }));
  const set = useEditorStore.getState().waypoints[1].bias!;
  expect(set.reachM).toBeGreaterThan(0);
  commit("Bias angle", "90");
  expect(useEditorStore.getState().waypoints[1].bias!.dirRad).toBeCloseTo(Math.PI / 2, 4);
  commit("Bias reach", "1.5");
  expect(useEditorStore.getState().waypoints[1].bias).toMatchObject({ reachM: 1.5 });
  commit("Bias reach", "0");
  expect(useEditorStore.getState().waypoints[1].bias!.reachM).toBe(0.05);
  fireEvent.click(screen.getByRole("button", { name: "Remove bias" }));
  expect(useEditorStore.getState().waypoints[1].bias).toBeUndefined();
  expect(screen.getByTestId("wp-bias")).toHaveTextContent("Automatic");
});

test("selecting a configured waypoint shows its ending in Conditions without carrying another waypoint's crossing editor", () => {
  seed();
  useEditorStore.setState((s) => ({ waypoints: [...s.waypoints, {
    id: "c", x: 3, y: 4, heading: "any", keepIn: { kind: "circle", cx: 2, cy: 2, r: 1 },
    crossings: [{ terrainId: "bump", allowanceM: 0 }], timeout: 5, extensionMode: "none",
  }] }));
  const { rerender } = render(<WaypointInspector index={1} />);
  expect(screen.queryByLabelText("crossing 0 terrain id")).toBeNull();
  rerender(<WaypointInspector index={2} />);
  expect(screen.queryByLabelText("crossing 0 terrain id")).toBeNull();
  expect(screen.getByRole("button", { name: "Conditions · ends early" })).toBeInTheDocument();
  openSection("Conditions · ends early");
  expect(screen.getByLabelText("Give up after")).toHaveValue("5");
  expect(screen.getByLabelText("crossing")).toHaveTextContent("bump");
  expect(screen.getByLabelText("stay within")).toHaveTextContent("Custom area");
  expect(screen.getByLabelText("robot extension mode")).toHaveTextContent("No extension");
  expect(useEditorStore.getState().waypoints[2].crossings).toEqual([{ terrainId: "bump", allowanceM: 0 }]);
  rerender(<WaypointInspector index={1} />);
  expect(screen.queryByLabelText("crossing 0 terrain id")).toBeNull();
  expect(screen.getByRole("button", { name: "Conditions" })).toBeInTheDocument();
});

test("a leg has no odometry control: the pose is set once, at the start", () => {
  seed();
  render(<WaypointInspector index={1} />);
  expect(screen.queryByLabelText("path reset odometry")).toBeNull();
});

test("stored end speed is preserved and only shown when the waypoint becomes final", () => {
  seed();
  useEditorStore.setState((s) => ({ waypoints: [...s.waypoints, { id: "c", x: 4, y: 5, heading: "any" }] }));
  useEditorStore.getState().updateWaypoint(1, { endVel: 0.8 });
  render(<WaypointInspector index={1} />);
  expect(screen.queryByRole("button", { name: /Leg end speed/ })).toBeNull();
  expect(screen.queryByLabelText("end vel")).toBeNull();
  expect(screen.getByLabelText("Through fraction")).toBeVisible();
  commit("Through fraction", "60");
  expect(useEditorStore.getState().waypoints[1]).toMatchObject({ endVel: 0.8, junction: { type: "smooth", fraction: 0.6 } });
  act(() => useEditorStore.getState().deleteWaypoint(2));
  expect(screen.getByLabelText("end vel")).toBeVisible();
  expect(screen.getByLabelText("end vel")).toHaveValue("0.8");
});

test("the panel groups the waypoint itself, then the drive here, then its markers, commands and the rest", () => {
  seed();
  const { container } = render(<WaypointInspector index={1} />);
  expect([...container.querySelectorAll(".waypoint-panel > .right-panel__section .right-panel__section-title")].map((heading) => heading.textContent))
    .toEqual(["Position", "From Start", "Rotation", "Commands", "Conditions"]);
  expect(within(screen.getByTestId("wp-position")).getByRole("radiogroup", { name: "heading mode" })).toBeVisible();
  const driving = within(screen.getByTestId("wp-getting-here"));
  expect(driving.getByLabelText("waypoint limits source")).toBeVisible();
  expectLegLimitsInherited();
  expect(driving.queryByRole("heading", { name: "Terrain crossings" })).toBeNull();
  expect(driving.getByRole("radiogroup", { name: "waypoint transition" })).toBeVisible();
  expect(within(driving.getByRole("radiogroup", { name: "Arrive within" })).getByRole("radio", { name: "Default" })).toHaveAttribute("aria-checked", "true");
  expect(driving.getByTestId("tolerance-default")).toHaveTextContent("0.05 m · 3°");
  expect(driving.getByRole("radiogroup", { name: "curve" })).toBeVisible();
  expect(screen.queryByRole("button", { name: "Ending early" })).toBeNull();
});

test("the panel's rows read in the order a waypoint is edited, X and Y on one line", () => {
  seed();
  render(<WaypointInspector index={1} />);
  const labels = (testid: string) => [...screen.getByTestId(testid).querySelectorAll(".right-panel__section-body > .right-panel__row > .right-panel__label, .right-panel__section-body > div > .right-panel__row > .right-panel__label")]
    .map((label) => label.textContent);
  expect(screen.getByLabelText("waypoint x").closest(".waypoint-panel__pair")).toBe(screen.getByLabelText("waypoint y").closest(".waypoint-panel__pair"));
  expect(labels("wp-position")).toEqual(["Position", "Position source", "Heading", "Bias", "Crossing"]);
  // each box shows its unit, so the row's label carries none.
  const position = screen.getByLabelText("waypoint x").closest<HTMLElement>(".right-panel__row")!;
  expect(within(position).getAllByText("m")).toHaveLength(2);
  // the last waypoint finishes; the curve and its carry mark close the section.
  expect(labels("wp-getting-here")).toEqual(["Speed", "Finish", "Arrive within", "Position · rotation", "Curve", "Extension"]);
  expect(within(screen.getByTestId("wp-getting-here")).getAllByRole("img", { name: "Carries to later legs" })).toHaveLength(3);
  expect(screen.getByTestId("wp-bias")).toHaveTextContent("Automatic");
});

test("Arrive with picks a command and an optional share of the way, blank handing over at the waypoint", () => {
  seed();
  useBindingsStore.setState((state) => ({ bindings: { ...state.bindings, commands: [
    ...state.bindings.commands, { id: "cmd-align", label: "Align", name: "align", effect: { kind: "none" }, driveOwnership: "unknown", codeRefs: { java: "align", python: "align", cpp: "align" } } as typeof state.bindings.commands[number],
  ] } }));
  render(<WaypointInspector index={1} />);
  openSection(/^Conditions/);
  const arrival = within(screen.getByTestId("wp-more"));
  expect(arrival.queryByLabelText("arrive with from")).toBeNull();
  selectOption(arrival.getByLabelText("arrive with command"), "align");
  expect(useEditorStore.getState().waypoints[1].arriveWith).toEqual({ command: "align" });
  commit("arrive with from", "85");
  expect(useEditorStore.getState().waypoints[1].arriveWith).toEqual({ command: "align", fraction: 0.85 });
  commit("arrive with from", "150");
  expect(screen.getByLabelText("arrive with from")).toHaveValue("100");
  expect(useEditorStore.getState().waypoints[1].arriveWith).toEqual({ command: "align", fraction: 1 });
  commit("arrive with from", "");
  expect(useEditorStore.getState().waypoints[1].arriveWith).toEqual({ command: "align" });
  selectOption(arrival.getByLabelText("arrive with command"), "");
  expect(useEditorStore.getState().waypoints[1].arriveWith).toBeNull();
});

test("arrival tolerance stays with the waypoint and undo restores it independently of end conditions", () => {
  seed();
  useEditorStore.getState().updateWaypoint(1, { tolerance: { transM: 0.08, rotRad: 3 * (Math.PI / 180) } });
  render(<WaypointInspector index={1} />);
  const arrival = within(screen.getByTestId("wp-getting-here"));
  expect(arrival.getByLabelText("Arrive within position error")).toBeVisible();
  expect(arrival.getByLabelText("Arrive within rotation error")).toHaveValue("3");
  expect(screen.queryByRole("button", { name: "Ending early" })).toBeNull();
  commit("Arrive within position error", "0.1");
  expect(useEditorStore.getState().waypoints[1].tolerance).toEqual(quantizeDocument({ transM: 0.1, rotRad: 3 * (Math.PI / 180) }));
  fireEvent.click(within(arrival.getByRole("radiogroup", { name: "Arrive within" })).getByRole("radio", { name: "Default" }));
  expect(useEditorStore.getState().waypoints[1].tolerance).toBeNull();
  expect(arrival.queryByLabelText("Arrive within position error")).toBeNull();
  act(() => useEditorStore.getState().undo());
  expect(arrival.getByLabelText("Arrive within position error")).toHaveValue("0.1");
  expect(arrival.getByLabelText("Arrive within rotation error")).toHaveValue("3");
});

test("crossing rotation explains its stop without replacing the authored junction", () => {
  seed();
  useEditorStore.setState((s) => ({ waypoints: [...s.waypoints, { id: "c", x: 4, y: 5, heading: "any" }] }));
  useEditorStore.getState().updateWaypoint(1, { crossings: [{ terrainId: "bump", allowanceM: 0, target: { xM: 1, yM: 2, headingRad: 1 } }] });
  render(<WaypointInspector index={1} />);
  expect(screen.getByRole("status")).toHaveTextContent("Stops at this waypoint for crossing rotation.");
  expect(chosen("waypoint transition")).toBe("smooth");
  act(() => useEditorStore.getState().updateWaypoint(1, { crossings: [{ terrainId: "bump", allowanceM: 0, target: { xM: 1, yM: 2 } }] }));
  expect(screen.queryByRole("status")).toBeNull();
});

test("no user-facing text names the library", () => {
  seed();
  const { container } = render(<WaypointInspector index={1} />);
  expect(container.textContent).not.toMatch(/Composer|Setlist/);
});

test("Custom shows the three limits blank over the values the leg used, and a typed one makes them the leg's own", () => {
  seed();
  render(<WaypointInspector index={1} />);
  expectLegLimitsInherited();
  selectOption(screen.getByLabelText("waypoint limits source"), "custom");
  expect(screen.getByLabelText("max vel")).toHaveAttribute("placeholder", "4.5");
  commit("max accel", "2.2");
  expect(screen.getByLabelText("waypoint limits source")).toHaveValue("custom");
  expect(useEditorStore.getState().waypoints[1]).toMatchObject({ inheritLimits: false, preset: null, maxAccel: 2.2 });
  expect(useEditorStore.getState().waypoints[1].maxVel ?? null).toBeNull();
  expect(screen.getByTestId("limit-values")).toBeVisible();
  expect(screen.getByLabelText("max vel")).toHaveValue("");
  act(() => useEditorStore.getState().undo());
  expect(useEditorStore.getState().waypoints[1].maxAccel ?? null).toBeNull();
});

test("choosing Custom on a leg with no limits of its own stores nothing", () => {
  seed();
  render(<WaypointInspector index={1} />);
  const before = useEditorStore.getState().waypoints;
  selectOption(screen.getByLabelText("waypoint limits source"), "custom");
  expect(useEditorStore.getState().waypoints).toBe(before);
  expect(screen.getByTestId("limit-values")).toBeVisible();
});

test("a facing point's X and Y share one row under the facing point", () => {
  seed();
  useEditorStore.getState().updateWaypoint(1, { heading: { facePoint: { x: 12.345, y: 3 } } });
  render(<WaypointInspector index={1} />);
  const facing = screen.getByRole("group", { name: "Aim target point" });
  expect(facing).toHaveClass("waypoint-panel__pair");
  expect(facing.closest(".right-panel__row")!.querySelector(".right-panel__label")).toHaveTextContent(/^Aim target$/);
  expect(within(facing).getAllByText("m")).toHaveLength(2);
});

test("a leg's custom limits name each limit once, with its unit after the box in a shared slot", () => {
  seed();
  render(<WaypointInspector index={1} />);
  selectOption(screen.getByLabelText("waypoint limits source"), "custom");
  const block = screen.getByTestId("limit-values");
  expect([...block.querySelectorAll(".right-panel__row")].map((row) => row.textContent))
    .toEqual(["Velocitym/s", "Accelerationm/s²", "Centripetalm/s²", "Angular velocity°/s", "Angular acceleration°/s²"]);
  // the angular units are the widest, so a block that holds them takes the wider slot.
  expect(block).toHaveClass("limit-rows", "limit-rows--angular");
  act(() => useRobotStore.getState().setRobot({ drivetrainType: "differential" }));
  expect(screen.getByTestId("limit-values")).toHaveClass("limit-rows");
  expect(screen.getByTestId("limit-values")).not.toHaveClass("limit-rows--angular");
});

test("a leg not on Custom shows no limit fields until Custom is chosen", () => {
  seed();
  render(<WaypointInspector index={1} />);
  for (const label of legLimitFields) expect(screen.queryByLabelText(label)).toBeNull();
  selectOption(screen.getByLabelText("waypoint limits source"), "custom");
  for (const label of legLimitFields) expect(screen.getByLabelText(label)).toBeVisible();
});

test("a waypoint that ends early is edited in Conditions, and Clear ending clears it in one undo step", () => {
  seed();
  useBindingsStore.setState({ bindings: { version: 1, commands: [
    { id: "stow", label: "Stow", name: "stow", effect: { kind: "none" }, driveOwnership: "none", codeRefs: { java: "stow", python: "stow", cpp: "stow" } },
  ] as never, sensors: [{ id: "full", label: "Has piece", codeRefs: { java: "hasPiece", python: "has_piece", cpp: "hasPiece" } }] } });
  useEditorStore.getState().updateWaypoint(1, { untilSensor: "full", timeout: 4, failCase: { timeoutSec: 4, command: "stow" } });
  render(<WaypointInspector index={1} />);
  openSection("Conditions · ends early");
  const more = within(screen.getByTestId("wp-more"));
  expect(more.getByLabelText("End when")).toHaveTextContent("Has piece");
  expect(more.getByLabelText("Give up after")).toHaveValue("4");
  commit("Give up after", "6");
  expect(useEditorStore.getState().waypoints[1]).toMatchObject({ timeout: 6, failCase: { timeoutSec: null, command: "stow" } });
  selectOption(more.getByLabelText("Run on failure"), "");
  expect(useEditorStore.getState().waypoints[1].failCase).toBeNull();
  selectOption(more.getByLabelText("End when"), "");
  expect(useEditorStore.getState().waypoints[1]).toMatchObject({ untilSensor: null });
  selectOption(more.getByLabelText("End when"), "sensor:full");
  fireEvent.click(more.getByRole("button", { name: "Clear ending" }));
  expect(useEditorStore.getState().waypoints[1]).toMatchObject({ untilSensor: null, until: null, timeout: null, failCase: null });
  expect(screen.getByRole("button", { name: "Conditions" })).toBeInTheDocument();
  act(() => useEditorStore.getState().undo());
  expect(useEditorStore.getState().waypoints[1]).toMatchObject({ untilSensor: "full", timeout: 6 });
});

test("the start, a middle and the last waypoint each offer their bias, as the field shows handles on each", () => {
  useEditorStore.setState({ waypoints: [
    { id: "a", x: 0, y: 0, heading: { fixedRad: 0 } },
    { id: "b", x: 2, y: 0, heading: "any", bias: { dirRad: 0.5, reachM: 0.8 } },
    { id: "c", x: 2, y: 2, heading: "any" },
  ] });
  for (const index of [0, 1, 2]) {
    const view = render(<WaypointInspector index={index} />);
    if (index === 1) expect(screen.getByLabelText("Bias reach")).toHaveValue("0.8");
    else expect(screen.getByRole("button", { name: "Set bias" })).toBeVisible();
    view.unmount();
  }
});

test("Position holds the waypoint itself, From the drive to it, and Conditions the rest of that drive", () => {
  seed();
  useEditorStore.setState((s) => ({ waypoints: [...s.waypoints, { id: "c", x: 4, y: 5, heading: "any", timeout: 3, maxVel: 2 }] }));
  render(<WaypointInspector index={2} />);
  const sections = [...document.querySelectorAll(".waypoint-panel > .right-panel__section")].map((section) => section.getAttribute("data-testid"));
  expect(sections).toEqual(["wp-position", "wp-getting-here", "wp-rotation", "wp-commands", "wp-more"]);
  const here = within(screen.getByTestId("wp-position"));
  for (const label of ["waypoint x", "waypoint y", "position source"]) expect(here.getByLabelText(label)).toBeVisible();
  expect(here.getByRole("radiogroup", { name: "heading mode" })).toBeVisible();
  const getting = within(screen.getByTestId("wp-getting-here"));
  expect(getting.getByText("From Waypoint 1")).toBeVisible();
  for (const label of ["waypoint limits source", "max vel", "max accel", "max centripetal here"])
    expect(getting.getByLabelText(label)).toBeVisible();
  expect(getting.getByRole("radiogroup", { name: "waypoint transition" })).toBeVisible();
  expect(getting.getByRole("radiogroup", { name: "Arrive within" })).toBeVisible();
  expect(getting.getByRole("radiogroup", { name: "curve" })).toBeVisible();
  openSection(/^Commands/);
  const commands = within(screen.getByTestId("wp-commands"));
  expect(commands.getByRole("button", { name: "Add command" })).toBeVisible();
  openSection("Conditions · ends early");
  const more = within(screen.getByTestId("wp-more"));
  expect(more.getByLabelText("arrive with command")).toBeVisible();
  expect(more.getByLabelText("Give up after")).toHaveValue("3");
  // each setting lives in one section only.
  expect(getting.queryByLabelText("waypoint x")).toBeNull();
  expect(getting.queryByLabelText("arrive with command")).toBeNull();
  expect(here.queryByLabelText("waypoint limits source")).toBeNull();
  expect(here.queryByRole("radiogroup", { name: "waypoint transition" })).toBeNull();
});

test("the start has nothing leading to it: Position alone holds its position and rotation", () => {
  seed();
  render(<WaypointInspector index={0} />);
  expect(screen.queryByTestId("wp-getting-here")).toBeNull();
  expect(screen.queryByTestId("wp-more")).toBeNull();
  expect(screen.queryByText("The path starts here.")).toBeNull();
  const here = within(screen.getByTestId("wp-position"));
  expect(here.getByLabelText("waypoint x")).toBeVisible();
  expect(here.getByLabelText("heading angle")).toBeVisible();
  for (const label of ["waypoint transition", "Add command", "arrive with command"])
    expect(screen.queryByLabelText(label)).toBeNull();
});

test("commands share one list: one Add, then each row picks its command and timing, each edit one undo step", () => {
  seed();
  useBindingsStore.setState({ bindings: { version: 1, sensors: [], commands: [
    { id: "intake", label: "Intake", name: "intake", effect: { kind: "none" }, driveOwnership: "none", codeRefs: { java: "intake", python: "intake", cpp: "intake" } },
  ] as never } });
  useEditorStore.getState().updateWaypoint(1, { events: [{ id: "during", name: "intake", phase: "during" }] });
  render(<WaypointInspector index={1} />);
  openSection(/^Commands/);
  const area = within(screen.getByTestId("wp-commands"));
  expect(area.queryByText("Before leaving", { selector: ".right-panel__label" })).toBeNull();
  expect(area.getByLabelText("command 1 timing")).toHaveTextContent("While driving");
  fireEvent.click(area.getByRole("button", { name: "Add command" }));
  expect(useEditorStore.getState().waypoints[1].events!.map((event) => event.phase)).toEqual(["during", "after"]);
  selectOption(area.getByLabelText("command 2"), "intake");
  selectOption(area.getByLabelText("command 2 timing"), "before");
  expect(useEditorStore.getState().waypoints[1].events![1]).toMatchObject({ name: "intake", phase: "before" });
  selectOption(area.getByLabelText("command 2 timing"), "at");
  commit("command 2 position", "30");
  expect(useEditorStore.getState().waypoints[1].events![1]).toMatchObject({ phase: "at", fraction: 0.3 });
  fireEvent.click(area.getByRole("button", { name: "Remove command 2" }));
  expect(useEditorStore.getState().waypoints[1].events).toEqual([{ id: "during", name: "intake", phase: "during" }]);
  act(() => useEditorStore.getState().undo());
  expect(useEditorStore.getState().waypoints[1].events!.map((event) => event.phase)).toEqual(["during", "at"]);
});

test("a command's timing changes only its phase, so the path's code is the same as one added under that timing", () => {
  seed();
  useEditorStore.getState().updateWaypoint(1, { events: [{ id: "e", name: "intake", phase: "after" }] });
  render(<WaypointInspector index={1} />);
  openSection(/^Commands/);
  selectOption(screen.getByLabelText("command 1 timing"), "before");
  expect(useEditorStore.getState().waypoints[1].events).toEqual([{ id: "e", name: "intake", phase: "before" }]);
});

test("a core warning that names the drive by number reads as the waypoint it ends at", () => {
  useEditorStore.setState({ waypoints: [
    { id: "a", x: 0, y: 0, heading: { fixedRad: 0 } },
    { id: "b", x: 2, y: 0, heading: "any", bias: { dirRad: 0, reachM: 0.5 } },
  ] });
  useEditorStore.setState({ plan: { samples: new Float64Array(), stride: 5, count: 0, duration: 0,
    warnings: ["Leg 1: the bias at this waypoint would collide, so the path routes around it without the bias."] },
    planStamp: currentEditorPlanStamp() });
  render(<WaypointInspector index={1} />);
  expect(screen.getByTestId("bias-warning")).toHaveTextContent("Waypoint 1: the bias at this waypoint would collide");
  expect(screen.getByTestId("bias-warning")).not.toHaveTextContent(/\bLeg\b/);
});

test("a start bias's warning shows on the start alone, and waypoint 1's on waypoint 1 alone", () => {
  useEditorStore.setState({ waypoints: [
    { id: "a", x: 0, y: 0, heading: { fixedRad: 0 }, bias: { dirRad: 0.5, reachM: 0.5 } },
    { id: "b", x: 2, y: 0, heading: "any", bias: { dirRad: 0, reachM: 0.5 } },
  ] });
  useEditorStore.setState({ plan: { samples: new Float64Array(), stride: 5, count: 0, duration: 0,
    warnings: ["Start: the bias at this waypoint would collide, so the path routes around it without the bias."] },
    planStamp: currentEditorPlanStamp() });
  const start = render(<WaypointInspector index={0} />);
  expect(screen.getByTestId("bias-warning")).toHaveTextContent("Start: the bias at this waypoint would collide, so the path routes around it without the bias.");
  start.unmount();
  const first = render(<WaypointInspector index={1} />);
  expect(screen.queryByTestId("bias-warning")).toBeNull();
  first.unmount();
  useEditorStore.setState((s) => ({ plan: { ...s.plan!,
    warnings: ["Leg 1: the bias at this waypoint would collide, so the path routes around it without the bias."] } }));
  const again = render(<WaypointInspector index={0} />);
  expect(screen.queryByTestId("bias-warning")).toBeNull();
  again.unmount();
  render(<WaypointInspector index={1} />);
  expect(screen.getByTestId("bias-warning")).toHaveTextContent("Waypoint 1: the bias at this waypoint would collide");
});

test("a bias the plan shortened gets a note under Bias, not a warning", () => {
  const waypoints: Waypoint[] = [
    { id: "a", x: 0, y: 0, heading: { fixedRad: 0 }, bias: { dirRad: 0.5, reachM: 0.5 } },
    { id: "b", x: 2, y: 0, heading: "any", bias: { dirRad: 0, reachM: 0.8 } },
    { id: "c", x: 4, y: 0, heading: "any" },
  ];
  useEditorStore.setState({ waypoints });
  useEditorStore.setState({ plan: { samples: new Float64Array(), stride: 5, count: 0, duration: 0,
    warnings: ["Leg 1: the bias at this waypoint was shortened to clear an obstacle."], biasReaches: [0.5, 0.4, NaN],
    biasReasons: ["", "would hit the hub", ""] },
    planStamp: currentEditorPlanStamp() });
  const one = render(<WaypointInspector index={1} />);
  const note = within(screen.getByTestId("wp-position")).getByTestId("bias-shortened");
  expect(note).toHaveTextContent(/^Shortened to clear an obstacle: would hit the hub\.$/);
  expect(note).toHaveClass("right-panel__note");
  expect(screen.queryByTestId("bias-warning")).toBeNull();
  one.unmount();
  // the start kept its whole reach, and the message names waypoint 1
  const start = render(<WaypointInspector index={0} />);
  expect(screen.queryByTestId("bias-shortened")).toBeNull();
  expect(screen.queryByTestId("bias-warning")).toBeNull();
  start.unmount();
  // a plan that reports no reaches falls back on the message, for the waypoint it names
  useEditorStore.setState((s) => ({ plan: { ...s.plan!, biasReaches: undefined, biasReasons: undefined } }));
  const fallback = render(<WaypointInspector index={1} />);
  expect(screen.getByTestId("bias-shortened")).toHaveTextContent(/^Shortened to clear an obstacle\.$/);
  fallback.unmount();
  render(<WaypointInspector index={0} />);
  expect(screen.queryByTestId("bias-shortened")).toBeNull();
});

test("a dropped bias keeps its warning in the inspector, on the waypoint the plan dropped it from", () => {
  const dropped = "Leg 1: the bias at this waypoint would collide, so the path routes around it without the bias.";
  useEditorStore.setState({ waypoints: [
    { id: "a", x: 0, y: 0, heading: { fixedRad: 0 }, bias: { dirRad: 0.5, reachM: 0.5 } },
    { id: "b", x: 2, y: 0, heading: "any", bias: { dirRad: 0, reachM: 0.8 } },
    { id: "c", x: 4, y: 0, heading: "any" },
  ] });
  useEditorStore.setState({ plan: { samples: new Float64Array(), stride: 5, count: 0, duration: 0,
    warnings: [dropped], biasReaches: [0.5, 0, NaN], biasReasons: ["", "would hit the hub", ""] }, planStamp: currentEditorPlanStamp() });
  const one = render(<WaypointInspector index={1} />);
  expect(screen.getByTestId("bias-warning")).toHaveTextContent("Waypoint 1: the bias at this waypoint would collide, so the path routes around it without the bias.");
  expect(screen.queryByTestId("bias-shortened")).toBeNull();
  one.unmount();
  render(<WaypointInspector index={0} />);
  expect(screen.queryByTestId("bias-warning")).toBeNull();
});

test("a differential drive refuses a start bias off its start heading in the inspector", () => {
  useRobotStore.getState().setRobot({ drivetrainType: "differential" });
  const waypoints = (dirRad: number) => [
    { id: "a", x: 0, y: 0, heading: { fixedRad: 0 }, bias: { dirRad, reachM: 0.5 } },
    { id: "b", x: 2, y: 0, heading: "any" as const },
  ];
  useEditorStore.setState({ waypoints: waypoints(0.5) });
  const { rerender } = render(<WaypointInspector index={0} />);
  expect(screen.getByTestId("start-bias-issue")).toHaveTextContent("A differential drivetrain leaves its start along its heading, so a start bias must point along the start heading or straight back from it; turn the bias or remove it");
  act(() => useEditorStore.setState({ waypoints: waypoints(0) }));
  rerender(<WaypointInspector index={0} />);
  expect(screen.queryByTestId("start-bias-issue")).toBeNull();
  // straight back, stored to four decimals, is within the core's tolerance
  act(() => useEditorStore.setState({ waypoints: waypoints(3.1416) }));
  rerender(<WaypointInspector index={0} />);
  expect(screen.queryByTestId("start-bias-issue")).toBeNull();
});

test("no inspector text, label or hint says leg", () => {
  seed();
  useEditorStore.setState((s) => ({ waypoints: [...s.waypoints, { id: "c", x: 4, y: 5, heading: "any", timeout: 3 }] }));
  for (const index of [0, 1, 2]) {
    const { unmount } = render(<WaypointInspector index={index} />);
    // Custom also shows the rotation limits and their hint.
    const source = screen.queryByLabelText("waypoint limits source");
    if (source) selectOption(source, "custom");
    for (const head of screen.queryAllByRole("button", { expanded: false })) fireEvent.click(head);
    // "Carries to later legs" is the carry mark's name, as the design writes it.
    const labels = [...document.querySelectorAll("[aria-label], [title]")]
      .map((element) => `${element.getAttribute("aria-label") ?? ""} ${element.getAttribute("title") ?? ""}`);
    expect(`${document.body.textContent} ${labels.join(" ")}`.replaceAll("Carries to later legs", ""), `waypoint ${index}`).not.toMatch(/\blegs?\b/i);
    unmount();
  }
});

test("inside an auto the path's own Before leaving and After arriving commands are not offered", () => {
  seed();
  useEditorStore.getState().updateWaypoint(1, { events: [
    { id: "before", name: "intake", phase: "before" }, { id: "after", name: "intake", phase: "after" }] });
  render(<AutoWaypointContext.Provider value={{ commandsAt: () => 0 }}><WaypointInspector index={1} /></AutoWaypointContext.Provider>);
  // the step lists its own commands for this auto; the path's run in every auto, so they are edited on the Paths screen.
  expect(screen.getByTestId("wp-getting-here")).toBeVisible();
  expect(screen.getByTestId("wp-position")).toBeVisible();
  expect(screen.queryByTestId("wp-commands")).toBeNull();
  expect(screen.queryByRole("button", { name: "Add command" })).toBeNull();
});

test("a leg the robot's Speed.FULL lowers shows the limits it runs", () => {
  // a 3 m/s default velocity is the robot's Speed.FULL velocity, which robot code lowers every leg to
  useSettingsStore.setState({ maxV: 3, autoPathLimits: { maxV: false, maxA: true, maxC: true }, units: "m" });
  useEditorStore.setState({ maxV: 4.5, maxA: 3, maxC: 8.1, robotLimits: false, waypoints: [
    { id: "a", x: 0, y: 0, heading: { fixedRad: 0 } },
    { id: "b", x: 2, y: 0, heading: "any", maxVel: 4, maxAccel: 2, maxCentripetal: 5 },
    { id: "c", x: 4, y: 0, heading: "any", preset: "FULL" },
  ] });
  const { unmount } = render(<WaypointInspector index={1} />);
  const status = within(screen.getByTestId("waypoint-limits")).getByRole("status");
  expect(status).toHaveTextContent("Robot limits");
  expect(status).toHaveTextContent("Velocity3 m/sAcceleration2 m/s²Centripetal5 m/s²");
  expect(within(screen.getByTestId("limit-values")).getByLabelText("max vel")).toHaveValue("4");
  unmount();
  // a level is already the robot's own numbers
  render(<WaypointInspector index={2} />);
  expect(within(screen.getByTestId("waypoint-limits")).queryByRole("status")).toBeNull();
  expect(pathLegLimits(useEditorStore.getState())[2]).toMatchObject({ maxV: 3, maxA: 8.819, maxC: 8.819, preset: "FULL" });
});
