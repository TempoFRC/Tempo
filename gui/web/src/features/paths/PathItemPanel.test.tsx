import { quantizeDocument } from "../../units/documentPrecision";
import { act, fireEvent, render, screen } from "@testing-library/react";
import { beforeEach, describe, expect, it, test } from "vitest";
import { PathItemPanel, usePathItemHead } from "./PathItemPanel";
import { PanelHead } from "./PathPanel";
import { deletePathItem } from "./pathItems";
import { selectPathItem, useEditorStore, type PathItem, type RotationTargetMarker } from "./pathEditorStore";
import { useProjectStore, type PathProject } from "../../workspace/projectStore";
import { usePackStore } from "../packs/packStore";
import { useRobotStore, DEFAULT_ROBOT } from "../robot/robotStore";
import { useSettingsStore } from "../settings/settingsStore";
import { useBindingsStore } from "../bindings/bindingsStore";
import { usePoseStore } from "../poses/poseStore";
import { selectOption, selectOptions } from "../../test/select";
import { buildRoutedPlanRequest } from "../../planner/buildRoutedPlanRequest";
import { PACK_TOML } from "../../test/itemsPack";

const project: PathProject = { id: "items", name: "Items", createdAt: 0, updatedAt: 0,
  fieldLen: 16, fieldWid: 8, maxV: 3, maxA: 2, maxC: 2,
  waypoints: [{ id: "a", x: 1, y: 2, heading: { fixedRad: 0 } },
    { id: "b", x: 5, y: 2, heading: "any" }, { id: "c", x: 7, y: 3, heading: "any" }] };

beforeEach(() => {
  localStorage.clear();
  usePackStore.setState(usePackStore.getInitialState(), true);
  useEditorStore.setState(useEditorStore.getInitialState(), true);
  useProjectStore.setState({ paths: { items: structuredClone(project) }, autos: {}, hydrated: true });
  useRobotStore.setState({ config: structuredClone(DEFAULT_ROBOT), hydrated: true });
  useSettingsStore.setState({ units: "m", angularUnit: "deg" });
  useBindingsStore.setState({ bindings: { version: 1, sensors: [], commands: [
    { id: "c1", label: "scoreHigh", effect: { kind: "none" }, driveOwnership: "unknown", codeRefs: { java: "", python: "", cpp: "" } },
  ] }, hydrated: true });
  useEditorStore.getState().loadProject(project);
});

/** the panel as PathPanel shows it: the selected item's head, whose trash removes it, and its editor, or nothing. */
function Panel() {
  const item = useEditorStore(selectPathItem);
  const head = usePathItemHead(item);
  return item ? <>{head && <>
    <h2 data-testid="head">{`${head.kind} | ${head.name}`}</h2>
    <PanelHead kind={head.kind} name={head.name} onRemove={() => deletePathItem(item)} />
  </>}<PathItemPanel item={item} /></> : null;
}
const show = (item: PathItem) => {
  act(() => useEditorStore.getState().selectItem(item));
  return render(<Panel />);
};
const head = () => screen.getByTestId("head").textContent;
function commit(label: string, value: string) {
  const input = screen.getByLabelText(label);
  fireEvent.change(input, { target: { value } });
  fireEvent.blur(input);
}
const usePack = () => {
  const doc = usePackStore.getState().addPackToml(PACK_TOML);
  usePackStore.getState().setActivePack(doc.id);
};

describe("game-pack defaults", () => {
  it("turn each pack avoid region on or off for this path", () => {
    usePack();
    show({ kind: "packDefaults" });
    expect(head()).toBe("Game-pack defaults | Items");
    const control = screen.getByLabelText("avoid zone protected");
    selectOption(control, "off");
    expect(useEditorStore.getState()).toMatchObject({ enableZones: [], disableZones: ["protected"] });
    selectOption(control, "on");
    expect(useEditorStore.getState()).toMatchObject({ enableZones: ["protected"], disableZones: [] });
    fireEvent.click(screen.getByRole("button", { name: /^Remove / }));
    expect(useEditorStore.getState()).toMatchObject({ enableZones: [], disableZones: [] });
  });
});

describe("avoid zones", () => {
  it("edit their area in display units, and remove, undo and redo", () => {
    useEditorStore.getState().setAvoidance({ avoidZones: [{ kind: "rect", minX: 7, minY: 3, maxX: 9, maxY: 5 }, { kind: "circle", cx: 8, cy: 4, r: 1 }] });
    show({ kind: "avoid", index: 1 });
    expect(head()).toBe("Avoid zone | Avoid 2 · Circle");
    act(() => useSettingsStore.setState({ units: "in" }));
    commit("avoid 1 r", "10");
    expect(useEditorStore.getState().avoidZones[1]).toEqual({ kind: "circle", cx: 8, cy: 4, r: 0.254 });
    selectOption(screen.getByLabelText("avoid 1 shape"), "square");
    commit("avoid 1 side", "20");
    expect(useEditorStore.getState().avoidZones[1]).toMatchObject({ kind: "square", side: 0.508 });
    expect(head()).toBe("Avoid zone | Avoid 2 · Square");
    const zones = structuredClone(useEditorStore.getState().avoidZones);
    fireEvent.click(screen.getByRole("button", { name: /^Remove / }));
    expect(useEditorStore.getState().avoidZones).toEqual([zones[0]]);
    expect(screen.queryByTestId("head")).toBeNull();
    act(() => useEditorStore.getState().undo());
    expect(useEditorStore.getState().avoidZones).toEqual(zones);
    expect(buildRoutedPlanRequest(useEditorStore.getState()).avoid_regions).toEqual(zones);
  });

  it("can use a pack region, whose shape comes from the pack", () => {
    usePack();
    useEditorStore.getState().setAvoidance({ avoidZones: [{ kind: "rect", minX: 0, minY: 0, maxX: 1, maxY: 1 }] });
    show({ kind: "avoid", index: 0 });
    selectOption(screen.getByLabelText("avoid 0 shape"), "zone:protected");
    expect(useEditorStore.getState().avoidZones).toEqual([{ kind: "zone", id: "protected" }]);
    expect(screen.getByText("From the game pack")).toBeVisible();
    expect(screen.queryByLabelText("avoid 0 minX")).toBeNull();
  });
});

describe("keep-in zones", () => {
  beforeEach(() => useEditorStore.getState().updateWaypoint(1, { keepIn: { kind: "rect", minX: 0, minY: 0, maxX: 16, maxY: 8 } }));

  it("move between legs as one undo step and follow their waypoint", () => {
    show({ kind: "keepIn", waypointId: "b" });
    expect(head()).toBe("Stay within zone | To Waypoint 1");
    selectOption(screen.getByLabelText("stay within 1 waypoint"), "2");
    expect(useEditorStore.getState().waypoints[1].keepIn).toBeNull();
    expect(useEditorStore.getState().waypoints[2].keepIn?.kind).toBe("rect");
    expect(selectPathItem(useEditorStore.getState())).toEqual({ kind: "keepIn", waypointId: "c" });
    expect(head()).toBe("Stay within zone | To Waypoint 2");
    act(() => useEditorStore.getState().undo());
    expect(useEditorStore.getState().waypoints[1].keepIn?.kind).toBe("rect");
    // undo brings the selection back with the edit, so the panel edits the keep-in where it is again.
    expect(selectPathItem(useEditorStore.getState())).toEqual({ kind: "keepIn", waypointId: "b" });
    expect(head()).toBe("Stay within zone | To Waypoint 1");
  });

  it("edit their area, follow a reorder and close when the waypoint goes", () => {
    show({ kind: "keepIn", waypointId: "b" });
    act(() => useEditorStore.getState().reorderWaypoint(1, 1));
    expect(head()).toBe("Stay within zone | To Waypoint 2");
    commit("stay within minX", "0.5");
    expect(useEditorStore.getState().waypoints[2].keepIn).toMatchObject({ minX: 0.5 });
    expect(buildRoutedPlanRequest(useEditorStore.getState()).targets[1].keep_in).toEqual(useEditorStore.getState().waypoints[2].keepIn);
    act(() => useEditorStore.getState().deleteWaypoint(2));
    expect(screen.queryByLabelText("stay within 2 waypoint")).toBeNull();
  });
});

describe("speed zones", () => {
  const zone = (patch = {}) => {
    useEditorStore.setState({ waypoints: [{ id: "a", x: 1, y: 2, heading: { fixedRad: 0 } }, { id: "b", x: 5, y: 2, heading: "any" },
      { id: "c", x: 9, y: 2, heading: "any" }, { id: "d", x: 13, y: 2, heading: "any" }],
      maxV: 4.5, maxA: 3,
      constraintZones: [{ id: "z", name: "Slow", startT: 0.4, endT: 0.6, maxVel: null, maxAccel: null, ...patch }] });
    show({ kind: "zone", id: "z" });
  };

  it("edit name, range and limits, name the waypoints they lower, and never reverse", () => {
    zone();
    expect(head()).toBe("Speed zone | Slow");
    fireEvent.change(screen.getByLabelText("zone name"), { target: { value: "Depot" } });
    expect(head()).toBe("Speed zone | Depot");
    expect(screen.getByText("Applies on the way to Waypoint 2.")).toBeVisible();
    commit("zone end", "70");
    expect(screen.getByText("Applies on the way to Waypoint 2, Waypoint 3.")).toBeVisible();
    commit("zone start", "80");
    expect(useEditorStore.getState().constraintZones[0]).toMatchObject({ startT: 0.7, endT: 0.7 });
    commit("zone end", "10");
    expect(useEditorStore.getState().constraintZones[0].endT).toBe(0.7);
    const velocity = screen.getByLabelText("zone max vel");
    expect(velocity).toHaveAttribute("placeholder", "4.5");
    commit("zone max vel", "1.5");
    commit("zone max accel", "2");
    expect(useEditorStore.getState().constraintZones[0]).toMatchObject({ maxVel: 1.5, maxAccel: 2 });
    commit("zone max vel", "");
    expect(useEditorStore.getState().constraintZones[0].maxVel).toBeNull();
    fireEvent.click(screen.getByRole("button", { name: /^Remove / }));
    expect(useEditorStore.getState()).toMatchObject({ constraintZones: [], selectedZone: null });
  });

  it("drop a value typed for one zone when another zone is selected, rather than give it to that one", () => {
    zone({ maxVel: 2 });
    act(() => useEditorStore.setState({ constraintZones: [...useEditorStore.getState().constraintZones,
      { id: "y", name: "Fast", startT: 0.7, endT: 0.9, maxVel: 3, maxAccel: null }] }));
    const velocity = screen.getByLabelText("zone max vel");
    velocity.focus();
    fireEvent.change(velocity, { target: { value: "0.5" } });
    act(() => useEditorStore.getState().selectItem({ kind: "zone", id: "y" }));
    expect(head()).toBe("Speed zone | Fast");
    fireEvent.blur(screen.getByLabelText("zone max vel"));
    expect(useEditorStore.getState().constraintZones.map((entry) => entry.maxVel)).toEqual([2, 3]);
  });

  it("angular limits store SI values, follow the display unit, and clear or zero", () => {
    zone({ maxAngVel: Math.PI / 2, maxAngAccel: null });
    expect(screen.getByLabelText("zone max angular velocity")).toHaveValue("90");
    const before = useEditorStore.getState();
    act(() => useSettingsStore.setState({ angularUnit: "rad" }));
    expect(screen.getByLabelText("zone max angular velocity")).toHaveValue("1.57");
    expect(useEditorStore.getState()).toBe(before);
    commit("zone max angular velocity", "1.25");
    commit("zone max angular acceleration", "2.5");
    expect(useEditorStore.getState().constraintZones[0]).toMatchObject({ maxAngVel: 1.25, maxAngAccel: 2.5 });
    commit("zone max angular velocity", "0");
    commit("zone max angular acceleration", "");
    expect(useEditorStore.getState().constraintZones[0]).toMatchObject(quantizeDocument({ maxAngVel: 0, maxAngAccel: null }));
  });
});

describe("terrain crossings", () => {
  beforeEach(() => useEditorStore.getState().updateWaypoint(1, { crossings: [
    { terrainId: "first", allowanceM: 0 }, { terrainId: "second", allowanceM: 0.2 }] }));

  it("edit one crossing, reorder it on its leg and move it to another leg as one undo step", () => {
    show({ kind: "crossing", waypointId: "b", index: 1 });
    expect(head()).toBe("Terrain crossing | second");
    expect(screen.getByLabelText("crossing 1 terrain id")).toHaveValue("second");
    expect(screen.queryByLabelText("crossing 0 terrain id")).toBeNull();
    fireEvent.click(screen.getByRole("button", { name: "move crossing 1 up" }));
    expect(selectPathItem(useEditorStore.getState())).toEqual({ kind: "crossing", waypointId: "b", index: 0 });
    expect(screen.getByLabelText("crossing 0 terrain id")).toHaveValue("second");
    selectOption(screen.getByLabelText("terrain crossing waypoint"), "2");
    expect(useEditorStore.getState().waypoints[1].crossings?.map((c) => c.terrainId)).toEqual(["first"]);
    expect(useEditorStore.getState().waypoints[2].crossings?.map((c) => c.terrainId)).toEqual(["second"]);
    expect(selectPathItem(useEditorStore.getState())).toEqual({ kind: "crossing", waypointId: "c", index: 0 });
    act(() => useEditorStore.getState().reorderWaypoint(2, -1));
    expect(screen.getByLabelText("terrain crossing waypoint")).toHaveValue("1");
  });

  it("removing one keeps the others", () => {
    show({ kind: "crossing", waypointId: "b", index: 0 });
    fireEvent.click(screen.getByRole("button", { name: /^Remove / }));
    expect(useEditorStore.getState().waypoints[1].crossings?.map((c) => c.terrainId)).toEqual(["second"]);
    expect(screen.queryByLabelText(/terrain id/)).toBeNull();
  });
});

describe("extensions", () => {
  const extension = { frontM: 0.1, backM: 0, leftM: 0, rightM: 0 };

  it("edit dimensions and move to a free leg as one undo step", () => {
    useEditorStore.getState().updateWaypoint(1, { extensionMode: "custom", extension });
    show({ kind: "extension", waypointId: "b" });
    expect(head()).toBe("Extension | Custom dimensions");
    commit("Front extension", "0.2");
    expect(useEditorStore.getState().waypoints[1].extension).toMatchObject({ frontM: 0.2 });
    selectOption(screen.getByLabelText("extension waypoint"), "2");
    expect(useEditorStore.getState().waypoints[1]).toMatchObject({ extensionMode: undefined, extension: undefined });
    expect(useEditorStore.getState().waypoints[2]).toMatchObject({ extensionMode: "custom", extension: { frontM: 0.2 } });
    expect(selectPathItem(useEditorStore.getState())).toEqual({ kind: "extension", waypointId: "c" });
    act(() => useEditorStore.getState().undo());
    expect(useEditorStore.getState().waypoints[2].extension).toBeUndefined();
  });

  it("cannot move onto a leg that has its own, and names saved and absent extensions", () => {
    useRobotStore.setState({ config: { ...structuredClone(DEFAULT_ROBOT), extensions: [{ id: "intake", name: "Intake deployed", extension }] } });
    useEditorStore.getState().updateWaypoint(1, { extensionMode: "custom", extension });
    useEditorStore.getState().updateWaypoint(2, { extensionMode: "none" });
    show({ kind: "extension", waypointId: "b" });
    expect(head()).toBe("Extension | Intake deployed");
    expect(selectOptions(screen.getByLabelText("extension waypoint")).find((o) => o.getAttribute("data-value") === "2"))
      .toHaveAttribute("aria-disabled", "true");
    act(() => useEditorStore.getState().selectItem({ kind: "extension", waypointId: "c" }));
    expect(head()).toBe("Extension | No extension");
    fireEvent.click(screen.getByRole("button", { name: /^Remove / }));
    expect(useEditorStore.getState().waypoints[2].extensionMode).toBeUndefined();
  });
});

describe("commands", () => {
  beforeEach(() => useEditorStore.getState().updateWaypoint(2, { events: [{ id: "e2", name: "c1", phase: "at", fraction: 0.5 }] }));

  it("pick their command and when it runs, and move to another leg as one undo step", () => {
    show({ kind: "command", index: 2, eventId: "e2" });
    expect(head()).toBe("Command | scoreHigh");
    fireEvent.change(screen.getByLabelText("command position"), { target: { value: "75" } });
    expect(useEditorStore.getState().waypoints[2].events![0]).toMatchObject({ fraction: 0.75 });
    selectOption(screen.getByLabelText("when"), "before");
    expect(useEditorStore.getState().waypoints[2].events![0].phase).toBe("before");
    expect(screen.queryByLabelText("command position")).toBeNull();
    selectOption(screen.getByLabelText("command waypoint"), "1");
    expect(useEditorStore.getState().waypoints[2].events).toEqual([]);
    const [moved] = useEditorStore.getState().waypoints[1].events!;
    expect(moved).toMatchObject({ name: "c1", phase: "before", fraction: 0.75 });
    expect(selectPathItem(useEditorStore.getState())).toEqual({ kind: "command", index: 1, eventId: moved.id });
    act(() => useEditorStore.getState().undo());
    expect(useEditorStore.getState().waypoints[2].events).toHaveLength(1);
  });

  it("name an unassigned command and save the path before Manage commands", () => {
    useEditorStore.getState().updateWaypoint(1, { events: [{ id: "e1", name: "", phase: "after" }] });
    show({ kind: "command", index: 1, eventId: "e1" });
    expect(head()).toBe("Command | Unassigned command");
    selectOption(screen.getByLabelText("command name"), "scoreHigh");
    expect(useEditorStore.getState().waypoints[1].events![0].name).toBe("scoreHigh");
    act(() => useEditorStore.getState().setConstraints({ maxV: 2.5 }));
    fireEvent.click(screen.getByRole("button", { name: "Manage commands" }));
    expect(useProjectStore.getState().paths.items.maxV).toBe(2.5);
    expect(useEditorStore.getState().screen).toEqual({ view: "commands" });
  });
});

describe("rotation markers", () => {
  it("a rotation target edits its heading and place, and moves to another leg", () => {
    useEditorStore.setState({ rotTargets: [{ id: "r", kind: "angle", segment: 1, at: 0.5, rad: Math.PI / 2 }] });
    show({ kind: "rot", id: "r" });
    expect(head()).toBe("Rotation target | Target 90°");
    commit("rotation angle", "120");
    expect((useEditorStore.getState().rotTargets[0] as RotationTargetMarker).rad).toBe(2.0944);
    commit("rotation position", "25");
    expect(useEditorStore.getState().rotTargets[0].at).toBeCloseTo(0.25);
    selectOption(screen.getByLabelText("rotation target waypoint"), "2");
    expect(useEditorStore.getState().rotTargets[0].segment).toBe(2);
    act(() => useEditorStore.getState().undo());
    expect(screen.getByLabelText("rotation target waypoint")).toHaveValue("1");
    fireEvent.click(screen.getByRole("button", { name: /^Remove / }));
    expect(useEditorStore.getState().rotTargets).toEqual([]);
  });

  it("switches to an aim in place, keeping its turn-rate limit, and the aim follows a saved point", () => {
    usePoseStore.setState({ poses: { spk: { id: "spk", name: "Speaker", kind: "landmark", x: 0.5, y: 5.5, createdAt: 0, updatedAt: 0 } } });
    useEditorStore.setState({ rotTargets: [{ id: "r", kind: "angle", segment: 1, at: 0.5, rad: 0, turnRateRadPerSec: 1 }] });
    show({ kind: "rot", id: "r" });
    fireEvent.click(screen.getByRole("radio", { name: "Aim target" }));
    expect(useEditorStore.getState().rotTargets[0]).toEqual({ id: "r", kind: "aim", segment: 1, at: 0.5, until: 1, aimX: 7, aimY: 2, turnRateRadPerSec: 1 });
    expect(head()).toBe("Aim | Aim target · 7 m, 2 m");
    fireEvent.click(screen.getByLabelText("aim point source"));
    fireEvent.click(screen.getByRole("option", { name: "Speaker" }));
    expect(useEditorStore.getState().rotTargets[0]).toMatchObject({ poseId: "spk", aimX: 0.5, aimY: 5.5 });
    fireEvent.change(screen.getByLabelText("aim start"), { target: { value: "40" } });
    expect(useEditorStore.getState().rotTargets[0]).toMatchObject({ at: 0.4, until: 1 });
  });

  it("a Lock switches to a Key, moves and changes place", () => {
    useEditorStore.setState({ rotTargets: [{ id: "m", segment: 1, at: 0.5, kind: "lock" }] });
    show({ kind: "rot", id: "m" });
    expect(head()).toBe("Rotation lock | Lock");
    fireEvent.click(screen.getByRole("radio", { name: "Key" }));
    commit("rotation lock position", "30");
    selectOption(screen.getByLabelText("rotation lock waypoint"), "2");
    expect(useEditorStore.getState().rotTargets[0]).toMatchObject({ kind: "key", at: 0.3, segment: 2 });
    expect(head()).toBe("Rotation key | Key");
    expect(useEditorStore.getState().selectedRot).toBe("m");
  });
});

test("an item that is gone shows nothing", () => {
  show({ kind: "zone", id: "missing" });
  expect(screen.queryByTestId("head")).toBeNull();
  expect(screen.queryByRole("button", { name: /^Remove / })).toBeNull();
});
