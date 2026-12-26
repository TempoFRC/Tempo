import { beforeEach, describe, expect, it } from "vitest";
import { act, fireEvent, render, screen, within } from "@testing-library/react";
import { PosesScreen } from "./PosesScreen";
import { usePoseStore } from "./poseStore";
import { usePoseEditorStore } from "./poseEditorStore";
import { useProjectStore, type PathProject } from "../../workspace/projectStore";
import { useSettingsStore } from "../settings/settingsStore";
import { poseConstants } from "./PoseCodeMode";
import { usePackStore } from "../packs/packStore";
import { useEditorStore } from "../paths/pathEditorStore";
import { useCodeSyncStore } from "../sync/syncStore";
import { applyWorkspace, buildWorkspace } from "../../workspace/workspace";
import { trackPoseHistory, undoPose, redoPose } from "./poseHistory";
import { nameOf } from "../../vocabulary/names";

beforeEach(() => {
  localStorage.clear();
  usePoseStore.setState({ poses: {}, hydrated: true });
  usePoseEditorStore.setState({ selectedId: null, hoverId: null, tool: "select", showUses: true });
  useProjectStore.setState({ paths: {}, autos: {}, hydrated: true });
  useSettingsStore.setState({ units: "m", angularUnit: "deg", defaultLang: "java" });
  usePackStore.setState({ packs: {}, activePackId: null, hydrated: true });
  useCodeSyncStore.setState({ master: true, live: {}, status: {}, pending: {} });
  useEditorStore.setState({ waypoints: [] });
});

const path = (id: string, name: string, waypoints: PathProject["waypoints"], rotTargets?: PathProject["rotTargets"]): PathProject =>
  ({ id, name, createdAt: 0, updatedAt: 0, waypoints, rotTargets, fieldLen: 16, fieldWid: 8, maxV: 4, maxA: 3, maxC: 8 } as PathProject);
const panel = () => screen.getByTestId("pose-panel");
const codeTab = () => fireEvent.click(screen.getByRole("tab", { name: "Code" }));
const propertiesTab = () => fireEvent.click(screen.getByRole("tab", { name: "Properties" }));

describe("the Waypoints screen", () => {
  it("heads the screen with its title and the save state, as the path and auto editors do", () => {
    usePoseStore.getState().newPose("Depot");
    usePoseStore.getState().newLandmark("Hub");
    render(<PosesScreen />);
    const header = screen.getByTestId("editor-header");
    expect(within(header).getByRole("heading", { level: 1, name: "Waypoints" })).toBeInTheDocument();
    expect(header).toHaveTextContent(/^WaypointsAll changes saved$/);
  });

  it("floats its tools at the top of the field: Select, Add waypoint, Add landmark, Show uses, Undo and Redo", () => {
    render(<PosesScreen />);
    const tools = screen.getByRole("toolbar", { name: "Waypoint tools" });
    expect(tools).toHaveClass("field-float", "path-toolbar");
    expect(within(tools).getAllByRole("button").map((button) => button.getAttribute("aria-label")))
      .toEqual(["Select", "Add waypoint", "Add landmark", "Show uses", "undo", "redo"]);
    expect(within(tools).getByRole("button", { name: "Select" })).toHaveAttribute("aria-pressed", "true");
    fireEvent.click(within(tools).getByRole("button", { name: "Add landmark" }));
    expect(usePoseEditorStore.getState().tool).toBe("landmark");
    expect(within(tools).getByRole("button", { name: "Add landmark" })).toHaveAttribute("aria-pressed", "true");
    fireEvent.keyDown(window, { key: "Escape" });
    expect(usePoseEditorStore.getState().tool).toBe("select");
    const uses = within(tools).getByRole("button", { name: "Show uses" });
    expect(uses).toHaveAttribute("aria-pressed", "true");
    // Show uses is a view toggle, not a tool, so pressed it takes the neutral fill and the accent marks the tool alone.
    expect(uses).not.toHaveAttribute("data-tool");
    expect(within(tools).getByRole("button", { name: "Select" })).toHaveAttribute("data-tool", "select");
    fireEvent.click(uses);
    expect(usePoseEditorStore.getState().showUses).toBe(false);
    expect(within(tools).getByRole("button", { name: "undo" })).toBeDisabled();
    act(() => { usePoseStore.getState().newPose("Depot"); });
    expect(within(tools).getByRole("button", { name: "undo" })).toBeEnabled();
    fireEvent.click(within(tools).getByRole("button", { name: "undo" }));
    expect(Object.keys(usePoseStore.getState().poses)).toHaveLength(0);
    expect(within(tools).getByRole("button", { name: "redo" })).toBeEnabled();
  });

  it("puts Focus with the view controls at the field's bottom right and carries no notes over the field", () => {
    render(<PosesScreen />);
    const controls = screen.getByRole("toolbar", { name: "View controls" });
    expect(within(controls).getByRole("group", { name: "Focus" })).toHaveTextContent("Full fieldBlue sideRed side");
    expect(screen.getByTestId("editor-canvas")).not.toHaveTextContent(/Drag to move|position and heading|position only/);
  });

  it("shows the generated code on the panel's Code tab beside the field, the selected entry's line marked", () => {
    const pose = usePoseStore.getState().newPose("Depot run", { x: 1.5, y: 2, headingRad: Math.PI / 2 });
    usePoseEditorStore.setState({ selectedId: pose.id });
    render(<PosesScreen />);
    codeTab();
    expect(screen.getByTestId("poses-canvas")).toBeInTheDocument();
    const code = screen.getByRole("region", { name: "Generated waypoints code" });
    expect(code).toHaveTextContent("public final class FieldPoses {");
    expect(code).not.toHaveTextContent(/FieldPoses\.java|Generated from|Save file/);
    expect(code.querySelector("[data-marked]")).toHaveTextContent("DEPOT_RUN");
    // picking another entry shows it in Properties.
    const other = usePoseStore.getState().newPose("Other");
    act(() => usePoseEditorStore.getState().select(other.id));
    expect(screen.getByRole("tab", { name: "Properties" })).toHaveAttribute("aria-selected", "true");
    expect(panel()).toHaveTextContent("Other");
  });

  it("groups the list into Waypoints and Landmarks, each sorted by name with its count", () => {
    for (const [name, x] of [["Tower", 1], ["depot", 2], ["Shot spot", 3]] as const) usePoseStore.getState().newPose(name, { x, headingRad: Math.PI });
    for (const name of ["Hub", "Fuel center"]) usePoseStore.getState().newLandmark(name, { x: 4, y: 4 });
    render(<PosesScreen />);
    const list = screen.getByRole("listbox", { name: "Saved waypoints" });
    const waypoints = within(list).getByRole("group", { name: "Waypoints" });
    const landmarks = within(list).getByRole("group", { name: "Landmarks" });
    expect(within(waypoints).getAllByRole("option").map((row) => row.getAttribute("aria-label"))).toEqual(["Waypoint depot", "Waypoint Shot spot", "Waypoint Tower"]);
    expect(within(landmarks).getAllByRole("option").map((row) => row.getAttribute("aria-label"))).toEqual(["Landmark Fuel center", "Landmark Hub"]);
    expect(waypoints).toHaveTextContent(/^Waypoints3/);
    expect(landmarks).toHaveTextContent(/^Landmarks2/);
    expect(within(waypoints).getAllByRole("option")[0].querySelector('[data-icon="saved-waypoint"]')).not.toBeNull();
    expect(within(landmarks).getAllByRole("option")[0].querySelector('[data-icon="landmark"]')).not.toBeNull();
    expect(within(landmarks).getAllByRole("option")[1]).toHaveTextContent("4, 4");
  });

  it("filters by name, hides a group with no match, and says when nothing matches", () => {
    const depot = usePoseStore.getState().newPose("Depot", { x: 1, y: 2 });
    const score = usePoseStore.getState().newPose("Score", { x: 3, y: 4 });
    usePoseStore.getState().newLandmark("Hub");
    render(<PosesScreen />);
    fireEvent.click(screen.getByTestId(`pose-${score.id}`));
    const search = screen.getByRole("textbox", { name: "Search waypoints" });
    expect(search).toHaveAttribute("placeholder", "Search waypoints");
    fireEvent.change(search, { target: { value: "  dEpOt  " } });
    expect(screen.getByTestId(`pose-${depot.id}`)).toBeInTheDocument();
    expect(screen.queryByTestId(`pose-${score.id}`)).not.toBeInTheDocument();
    expect(screen.queryByRole("group", { name: "Landmarks" })).toBeNull();
    expect(screen.getByLabelText("waypoint name")).toHaveValue("Score");
    fireEvent.keyDown(search, { key: "ArrowRight" });
    fireEvent.keyDown(search, { key: "Delete" });
    expect(usePoseStore.getState().poses[score.id]).toMatchObject({ x: 3, y: 4 });
    fireEvent.change(search, { target: { value: "unknown" } });
    expect(screen.getByTestId("pose-list")).toHaveTextContent('No matches for "unknown".');
    fireEvent.change(search, { target: { value: "" } });
    expect(screen.getAllByRole("option")).toHaveLength(3);
    expect(usePoseEditorStore.getState().selectedId).toBe(score.id);
  });

  it("says when the library is empty or nothing is selected", () => {
    render(<PosesScreen />);
    expect(screen.getByTestId("pose-list")).toHaveTextContent(/^No saved waypoints yet\?$/);
    expect(screen.getByRole("note", { name: "Use Add waypoint above the field to save a spot paths can reuse." })).toBeInTheDocument();
    expect(screen.getAllByText(/No saved waypoints yet/)).toHaveLength(1);
    act(() => { usePoseStore.getState().newPose("Depot"); });
    expect(panel()).toHaveTextContent("No waypoint selected.");
  });

  it("details a saved waypoint: its kind and name, Duplicate, Name, Code name, Kind, X, Y, Heading, the explanation and Used in", () => {
    const pose = usePoseStore.getState().newPose("Hub shot", { x: 2.9, y: 4.03, headingRad: Math.PI });
    render(<PosesScreen />);
    fireEvent.click(screen.getByTestId(`pose-${pose.id}`));
    expect(panel()).toHaveTextContent("Saved waypoint");
    expect(within(panel()).getByRole("heading", { level: 2, name: "Hub shot" })).toBeInTheDocument();
    expect(within(panel()).getByRole("button", { name: "Duplicate" })).toHaveAttribute("title", "Duplicate");
    const fields = screen.getByTestId("pose-fields");
    expect([...fields.querySelectorAll("[data-row]")].map((row) => row.getAttribute("data-row"))).toEqual(["name", "code-name", "kind", "x", "y", "heading"]);
    expect(fields).toHaveTextContent("X (m)");
    expect(fields).toHaveTextContent("Heading (°)");
    expect(screen.getByLabelText("Code name")).toHaveTextContent("HUB_SHOT");
    expect(within(screen.getByRole("radiogroup", { name: "Kind" })).getByRole("radio", { name: "Waypoint" })).toHaveAttribute("aria-checked", "true");
    expect(fields).not.toHaveTextContent(/Paths can start here/);
    expect(screen.getByTestId("pose-uses")).toHaveTextContent("Used in0Not used by any paths.");
    expect(within(panel()).getByRole("button", { name: "Delete Hub shot" })).toHaveAttribute("title", "Delete. Paths and autos using it keep its coordinates and rotation.");
  });

  it("names the code name by the Code view's language", () => {
    const pose = usePoseStore.getState().newPose("Hub shot");
    usePoseEditorStore.setState({ selectedId: pose.id });
    render(<PosesScreen />);
    codeTab();
    fireEvent.click(within(screen.getByRole("radiogroup", { name: "Language" })).getByRole("radio", { name: "C++" }));
    propertiesTab();
    expect(screen.getByLabelText("Code name")).toHaveTextContent("kHubShot");
  });

  it("edits a waypoint's name, position and heading in the chosen unit", () => {
    const pose = usePoseStore.getState().newPose("Waypoint 1");
    render(<PosesScreen />);
    fireEvent.click(screen.getByTestId(`pose-${pose.id}`));
    fireEvent.change(screen.getByLabelText("waypoint name"), { target: { value: "Depot" } });
    expect(usePoseStore.getState().poses[pose.id].name).toBe("Depot");
    expect(within(panel()).getByRole("heading", { level: 2, name: "Depot" })).toBeInTheDocument();
    const x = screen.getByLabelText("pose x");
    fireEvent.change(x, { target: { value: "2.5" } }); fireEvent.blur(x);
    const heading = screen.getByLabelText("pose heading");
    fireEvent.change(heading, { target: { value: "90" } }); fireEvent.blur(heading);
    expect(usePoseStore.getState().poses[pose.id]).toMatchObject({ x: 2.5, name: "Depot" });
    expect(usePoseStore.getState().poses[pose.id].headingRad).toBeCloseTo(Math.PI / 2);
    fireEvent.keyDown(screen.getByLabelText("waypoint name"), { key: "Delete" });
    expect(usePoseStore.getState().poses[pose.id]).toBeDefined();
    act(() => useSettingsStore.setState({ units: "in" }));
    expect(screen.getByTestId("pose-fields")).toHaveTextContent("X (in)");
    const y = screen.getByLabelText("pose y");
    fireEvent.change(y, { target: { value: "30" } }); fireEvent.blur(y);
    expect(usePoseStore.getState().poses[pose.id].y).toBeCloseTo(0.762);
    expect(screen.getByTestId(`pose-${pose.id}`)).toHaveTextContent("98.4, 30");
  });

  it("warns when another entry has the same name", () => {
    usePoseStore.getState().newPose("Depot");
    const second = usePoseStore.getState().newPose("Score");
    render(<PosesScreen />);
    fireEvent.click(screen.getByTestId(`pose-${second.id}`));
    fireEvent.change(screen.getByLabelText("waypoint name"), { target: { value: "Depot" } });
    expect(screen.getByText("Another waypoint uses this name.")).toHaveAttribute("role", "status");
  });

  it("makes a waypoint a landmark: the heading goes, path links detach, aims stay, and Undo puts both back", () => {
    const pose = usePoseStore.getState().newPose("Hub", { x: 4, y: 4, headingRad: 1 });
    useProjectStore.setState({ paths: { a: path("a", "Left side", [{ x: 4, y: 4, heading: { fixedRad: 1 }, poseId: pose.id }, { x: 8, y: 2, heading: "any" }],
      [{ id: "aim", kind: "aim", segment: 1, at: 0, until: 1, aimX: 4, aimY: 4, poseId: pose.id }]) } });
    const stop = trackPoseHistory();
    render(<PosesScreen />);
    fireEvent.click(screen.getByTestId(`pose-${pose.id}`));
    expect(screen.getByTestId("pose-uses")).toHaveTextContent("Left sideStart");
    expect(screen.getByTestId("pose-uses")).toHaveTextContent(`Left side${nameOf("heading.face")} before Waypoint 1`);
    const landmark = within(screen.getByRole("radiogroup", { name: "Kind" })).getByRole("radio", { name: "Landmark" });
    expect(landmark).toHaveAttribute("title", "Paths and autos using it as a waypoint keep its position and heading and stop following it.");
    fireEvent.click(landmark);
    expect(usePoseStore.getState().poses[pose.id]).toMatchObject({ kind: "landmark", x: 4, y: 4 });
    expect(usePoseStore.getState().poses[pose.id].headingRad).toBeUndefined();
    expect(screen.queryByLabelText("pose heading")).toBeNull();
    expect(panel()).toHaveTextContent("Saved landmark");
    expect(useProjectStore.getState().paths.a.waypoints[0]).toMatchObject({ x: 4, y: 4, heading: { fixedRad: 1 }, poseId: null });
    expect(useProjectStore.getState().paths.a.rotTargets![0]).toMatchObject({ poseId: pose.id });
    expect(screen.getByTestId("pose-uses")).toHaveTextContent("Used in1");
    act(() => undoPose());
    expect(usePoseStore.getState().poses[pose.id]).toMatchObject({ kind: "waypoint", headingRad: 1 });
    expect(useProjectStore.getState().paths.a.waypoints[0].poseId).toBe(pose.id);
    act(() => redoPose());
    expect(usePoseStore.getState().poses[pose.id].kind).toBe("landmark");
    expect(useProjectStore.getState().paths.a.waypoints[0].poseId).toBeNull();
    fireEvent.click(within(screen.getByRole("radiogroup", { name: "Kind" })).getByRole("radio", { name: "Waypoint" }));
    expect(usePoseStore.getState().poses[pose.id]).toMatchObject({ kind: "waypoint", headingRad: 0 });
    stop();
  });

  it("duplicates the selected entry under a copy name and selects the copy", () => {
    const pose = usePoseStore.getState().newLandmark("Hub", { x: 4, y: 3 });
    render(<PosesScreen />);
    fireEvent.click(screen.getByTestId(`pose-${pose.id}`));
    fireEvent.click(within(panel()).getByRole("button", { name: "Duplicate" }));
    const copy = Object.values(usePoseStore.getState().poses).find((entry) => entry.id !== pose.id)!;
    expect(copy).toMatchObject({ name: "Hub copy", kind: "landmark", x: 4, y: 3 });
    expect(usePoseEditorStore.getState().selectedId).toBe(copy.id);
    expect(screen.getByTestId(`pose-${copy.id}`)).toHaveAttribute("aria-selected", "true");
  });

  it("lists every place a path uses the entry, crossing targets named apart, and opens the path", () => {
    const pose = usePoseStore.getState().newPose("Score", { x: 1, y: 1, headingRad: 0 });
    useProjectStore.setState({ paths: {
      a: path("a", "Left side", [{ x: 1, y: 1, heading: "any", poseId: pose.id }, { x: 2, y: 2, heading: "any", poseId: pose.id }]),
      crossing: path("crossing", "Cross bump", [{ x: 1, y: 2, heading: "any" }, { x: 8, y: 2, heading: "any", crossings: [
        { terrainId: "bump", allowanceM: 0, target: { xM: 1, yM: 1, poseId: pose.id } }] }]),
    } });
    render(<PosesScreen />);
    fireEvent.click(screen.getByTestId(`pose-${pose.id}`));
    const uses = screen.getByTestId("pose-uses");
    expect(within(uses).getAllByRole("button").map((row) => row.textContent)).toEqual(
      ["Left sideStart", "Left sideWaypoint 1", "Cross bumpCrossing target before Waypoint 1"]);
    expect(uses).toHaveTextContent(/^Used in3/);
    fireEvent.click(within(uses).getAllByRole("button", { name: "Open path Left side" })[0]);
    expect(useEditorStore.getState().screen).toEqual({ view: "path", id: "a" });
  });

  it("nudges by whole quarter inches with lengths in inches", () => {
    useSettingsStore.setState({ units: "in" });
    const pose = usePoseStore.getState().newPose("Score", { x: 1.016, y: 2, headingRad: 0 });
    render(<PosesScreen />);
    fireEvent.click(screen.getByTestId(`pose-${pose.id}`));
    for (let i = 0; i < 4; i++) fireEvent.keyDown(window, { key: "ArrowRight" });
    expect(usePoseStore.getState().poses[pose.id].x).toBe(1.041);
    for (let i = 0; i < 10; i++) fireEvent.keyDown(window, { key: "ArrowRight", shiftKey: true });
    expect(usePoseStore.getState().poses[pose.id].x).toBe(1.295);
  });

  it("nudges and deletes from the keyboard, and Delete in the panel removes only the selection", () => {
    const pose = usePoseStore.getState().newPose("Score", { x: 1, y: 1, headingRad: 0 });
    const other = usePoseStore.getState().newPose("Other");
    useProjectStore.setState({ paths: { a: path("a", "Left side", [{ x: 1, y: 1, heading: "any", poseId: pose.id }, { x: 2, y: 2, heading: "any" }]) } });
    render(<PosesScreen />);
    fireEvent.click(screen.getByTestId(`pose-${pose.id}`));
    fireEvent.keyDown(window, { key: "ArrowRight", shiftKey: true });
    expect(usePoseStore.getState().poses[pose.id].x).toBeCloseTo(1.25);
    fireEvent.keyDown(window, { key: "Delete" });
    expect(usePoseStore.getState().poses[pose.id]).toBeUndefined();
    expect(useProjectStore.getState().paths.a.waypoints[0]).toMatchObject({ x: 1.25, poseId: null });
    expect(panel()).toHaveTextContent("No waypoint selected.");
    fireEvent.click(screen.getByTestId(`pose-${other.id}`));
    fireEvent.click(within(panel()).getByRole("button", { name: "Delete Other" }));
    expect(usePoseStore.getState().poses).toEqual({});
    expect(usePoseEditorStore.getState().selectedId).toBeNull();
  });

  it("does not carry an uncommitted coordinate edit into another selected pose", () => {
    const first = usePoseStore.getState().newPose("First", { x: 1 });
    const second = usePoseStore.getState().newPose("Second", { x: 5 });
    render(<PosesScreen />);
    fireEvent.click(screen.getByTestId(`pose-${first.id}`));
    fireEvent.change(screen.getByLabelText("pose x"), { target: { value: "99" } });
    act(() => usePoseEditorStore.getState().select(second.id));
    expect(screen.getByLabelText("pose x")).toHaveValue("5");
    fireEvent.blur(screen.getByLabelText("pose x"));
    expect(usePoseStore.getState().poses[second.id].x).toBe(5);
  });

  it("keeps keyboard nudging separate from control navigation and modified shortcuts", () => {
    const pose = usePoseStore.getState().newPose("Depot", { x: 1, y: 2 });
    render(<PosesScreen />);
    const row = screen.getByTestId(`pose-${pose.id}`);
    fireEvent.click(row);
    // arrows on the tool bar and the view controls belong to their buttons, not the pose.
    for (const name of ["Waypoint tools", "View controls"]) {
      for (const button of within(screen.getByRole("toolbar", { name })).getAllByRole("button")) fireEvent.keyDown(button, { key: "ArrowLeft" });
    }
    expect(usePoseStore.getState().poses[pose.id]).toMatchObject({ x: 1, y: 2 });
    fireEvent.keyDown(window, { key: "ArrowRight", ctrlKey: true });
    expect(usePoseStore.getState().poses[pose.id].x).toBe(1);
    fireEvent.keyDown(row, { key: "ArrowRight" });
    expect(usePoseStore.getState().poses[pose.id].x).toBeCloseTo(1.05);
    fireEvent.keyDown(row, { key: "ArrowUp", shiftKey: true });
    expect(usePoseStore.getState().poses[pose.id].y).toBeCloseTo(2.25);
    fireEvent.keyDown(row, { key: "Escape" });
    expect(usePoseEditorStore.getState().selectedId).toBeNull();
  });

  it("does not nudge or delete the selection from the code, where Undo still applies", () => {
    const pose = usePoseStore.getState().newPose("Depot", { x: 1, y: 2 });
    render(<PosesScreen />);
    fireEvent.click(screen.getByTestId(`pose-${pose.id}`));
    act(() => { usePoseStore.getState().duplicatePose(pose.id); });
    codeTab();
    fireEvent.keyDown(screen.getByTestId("pose-code"), { key: "ArrowRight" });
    fireEvent.keyDown(screen.getByTestId("pose-code"), { key: "Delete" });
    expect(usePoseStore.getState().poses[pose.id]).toMatchObject({ x: 1, y: 2 });
    expect(Object.keys(usePoseStore.getState().poses)).toHaveLength(2);
    fireEvent.keyDown(screen.getByTestId("pose-code"), { key: "z", code: "KeyZ", ctrlKey: true });
    expect(Object.keys(usePoseStore.getState().poses)).toHaveLength(1);
    propertiesTab();
    fireEvent.keyDown(screen.getByTestId(`pose-${pose.id}`), { key: "ArrowRight" });
    expect(usePoseStore.getState().poses[pose.id].x).toBeCloseTo(1.05);
  });

  it("walks the list across both groups with the arrow keys, Home and End, selection following focus", () => {
    const ids = ["Alpha", "Bravo"].map((name, i) => usePoseStore.getState().newPose(name, { x: i + 1, y: 1 }).id);
    ids.push(usePoseStore.getState().newLandmark("Aim", { x: 3, y: 1 }).id);
    render(<PosesScreen />);
    const rows = () => within(screen.getByRole("listbox", { name: "Saved waypoints" })).getAllByRole("option");
    expect(rows().map((row) => row.tabIndex)).toEqual([0, -1, -1]);
    fireEvent.click(rows()[0]);
    fireEvent.keyDown(rows()[0], { key: "ArrowDown" });
    expect(usePoseEditorStore.getState().selectedId).toBe(ids[1]);
    expect(document.activeElement).toBe(rows()[1]);
    expect(rows().map((row) => row.tabIndex)).toEqual([-1, 0, -1]);
    fireEvent.keyDown(rows()[1], { key: "ArrowDown" });
    expect(usePoseEditorStore.getState().selectedId).toBe(ids[2]);
    fireEvent.keyDown(rows()[2], { key: "Home" });
    expect(usePoseEditorStore.getState().selectedId).toBe(ids[0]);
    fireEvent.keyDown(rows()[0], { key: "End" });
    expect(usePoseEditorStore.getState().selectedId).toBe(ids[2]);
    expect(ids.map((id) => usePoseStore.getState().poses[id].x)).toEqual([1, 2, 3]);
  });

  it("undoes and redoes library edits from the keyboard, a run of nudges as one step", () => {
    const pose = usePoseStore.getState().newPose("Depot", { x: 1, y: 2 });
    render(<PosesScreen />);
    fireEvent.click(screen.getByTestId(`pose-${pose.id}`));
    fireEvent.keyDown(window, { key: "ArrowRight" });
    fireEvent.keyDown(window, { key: "ArrowRight" });
    expect(usePoseStore.getState().poses[pose.id].x).toBeCloseTo(1.1);
    fireEvent.keyDown(window, { key: "z", code: "KeyZ", ctrlKey: true });
    expect(usePoseStore.getState().poses[pose.id].x).toBe(1);
    fireEvent.keyDown(window, { key: "y", code: "KeyY", ctrlKey: true });
    expect(usePoseStore.getState().poses[pose.id].x).toBeCloseTo(1.1);
    fireEvent.click(within(panel()).getByRole("button", { name: "Delete Depot" }));
    expect(usePoseStore.getState().poses[pose.id]).toBeUndefined();
    fireEvent.keyDown(window, { key: "z", code: "KeyZ", ctrlKey: true });
    expect(usePoseStore.getState().poses[pose.id]).toMatchObject({ name: "Depot" });
    // a text field keeps its own undo.
    fireEvent.click(screen.getByTestId(`pose-${pose.id}`));
    fireEvent.keyDown(screen.getByLabelText("waypoint name"), { key: "z", code: "KeyZ", ctrlKey: true });
    expect(usePoseStore.getState().poses[pose.id]).toBeDefined();
  });

  it("links the path again when a delete is undone, so Used in lists it", () => {
    const pose = usePoseStore.getState().newPose("Score", { x: 1, y: 1 });
    useProjectStore.setState({ paths: { a: path("a", "Left side", [{ x: 1, y: 1, heading: "any", poseId: pose.id }, { x: 4, y: 2, heading: "any" }]) } });
    render(<PosesScreen />);
    fireEvent.click(screen.getByTestId(`pose-${pose.id}`));
    expect(screen.getByTestId("pose-uses")).toHaveTextContent("Left side");
    fireEvent.click(within(panel()).getByRole("button", { name: "Delete Score" }));
    expect(useProjectStore.getState().paths.a.waypoints[0].poseId).toBeNull();
    fireEvent.keyDown(window, { key: "z", code: "KeyZ", ctrlKey: true });
    expect(useProjectStore.getState().paths.a.waypoints[0].poseId).toBe(pose.id);
    fireEvent.click(screen.getByTestId(`pose-${pose.id}`));
    expect(screen.getByTestId("pose-uses")).toHaveTextContent("Left sideStart");
  });

  it("does not undo across a workspace import made while the screen is open", async () => {
    const pose = usePoseStore.getState().newPose("Depot", { x: 1, y: 2 });
    render(<PosesScreen />);
    fireEvent.click(screen.getByTestId(`pose-${pose.id}`));
    fireEvent.keyDown(window, { key: "ArrowRight" });
    const bundle = buildWorkspace(0);
    act(() => { usePoseStore.getState().newPose("Elsewhere", { x: 7, y: 7 }); });
    const imported = { ...bundle, poses: { kept: { ...bundle.poses![pose.id], id: "kept", name: "Imported" } } };
    await act(async () => { await applyWorkspace(imported); });
    const after = usePoseStore.getState().poses;
    fireEvent.keyDown(window, { key: "z", code: "KeyZ", ctrlKey: true });
    fireEvent.keyDown(window, { key: "z", code: "KeyZ", ctrlKey: true });
    expect(usePoseStore.getState().poses).toBe(after);
    expect(Object.values(usePoseStore.getState().poses).map((entry) => entry.name)).toEqual(["Imported"]);
  });

  it("moves focus to the next row after deleting from a row, or the one before from the last", () => {
    const ids = ["Alpha", "Bravo", "Charlie"].map((name) => usePoseStore.getState().newPose(name).id);
    render(<PosesScreen />);
    const row = (id: string) => screen.getByTestId(`pose-${id}`);
    fireEvent.click(row(ids[1])); row(ids[1]).focus();
    fireEvent.keyDown(row(ids[1]), { key: "Delete" });
    expect(usePoseStore.getState().poses[ids[1]]).toBeUndefined();
    expect(document.activeElement).toBe(row(ids[2]));
    fireEvent.click(row(ids[2]));
    fireEvent.keyDown(row(ids[2]), { key: "Delete" });
    expect(document.activeElement).toBe(row(ids[0]));
  });

  it("writes the library as constants in every language", () => {
    act(() => { usePoseStore.getState().newPose("Depot run", { x: 1.5, y: 2, headingRad: Math.PI / 2 }); usePoseStore.getState().newPose("2nd ball", { x: 3, y: 4, headingRad: 0 }); });
    const poses = Object.values(usePoseStore.getState().poses);
    const java = poseConstants(poses, "java", "2026", { className: "FieldPoses" });
    expect(java).toContain("import edu.wpi.first.math.geometry.Pose2d;");
    expect(java).toContain("public static final Pose2d DEPOT_RUN = new Pose2d(1.5, 2, new Rotation2d(1.5708));");
    expect(java).toContain("S_2ND_BALL");
    expect(poseConstants(poses, "java", "2027", { className: "FieldPoses" })).toContain("import org.wpilib.math.geometry.Pose2d;");
    expect(poseConstants(poses, "python", "2026", { className: "FieldPoses" })).toContain("DEPOT_RUN = Pose2d(1.5, 2, Rotation2d(1.5708))");
    expect(poseConstants(poses, "cpp", "2026", { className: "FieldPoses" })).toContain("inline const frc::Pose2d kDepotRun{units::meter_t{1.5}, units::meter_t{2}, units::radian_t{1.5708}};");
    const cpp2027 = poseConstants(poses, "cpp", "2027", { className: "FieldPoses" });
    expect(cpp2027).toContain("#include <wpi/math/geometry/Pose2d.hpp>");
    expect(cpp2027).toContain("inline const wpi::math::Pose2d kDepotRun{wpi::units::meter_t{1.5}, wpi::units::meter_t{2}, wpi::units::radian_t{1.5708}};");
    expect(cpp2027).not.toContain("#include <units/");
  });
});
