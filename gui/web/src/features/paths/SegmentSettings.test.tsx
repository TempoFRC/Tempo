import { selectOption, selectOptions, selectedOption } from "../../test/select";
import { beforeEach } from "vitest";
import { act, render, screen, fireEvent } from "@testing-library/react";
import { WaypointInspector } from "./WaypointInspector";
import { useEditorStore } from "./pathEditorStore";
import { usePackStore } from "../packs/packStore";
import { usePoseStore } from "../poses/poseStore";
import { SegmentCrossingsPane, SegmentKeepInPane } from "./SegmentSettings";

import { useSettingsStore } from "../settings/settingsStore";
import { expectRowRemoveButton } from "../../test/rowRemoveButton";

beforeEach(() => {
  useEditorStore.setState(useEditorStore.getInitialState(), true);
  usePackStore.setState(usePackStore.getInitialState(), true);
  usePoseStore.setState({ poses: {}, hydrated: true });
  useSettingsStore.setState({ units: "m", angularUnit: "deg" });
});

function seed() {
  useEditorStore.setState({ waypoints: [
    { id: "a", x: 0, y: 0, heading: { fixedRad: 0 } },
    { id: "b", x: 1, y: 1, heading: "any" },
  ] });
}

test.each([1, 2])("a target on leg %i preserves access to authored carry and wait settings", (targetLeg) => {
  seed();
  useEditorStore.setState((s) => ({ waypoints: [...s.waypoints, { id: "c", x: 3, y: 1, heading: "any" }] }));
  useEditorStore.getState().updateWaypoint(1, { endVel: 1.5, junction: { type: "smooth", fraction: 0.6 } });
  useEditorStore.getState().updateWaypoint(targetLeg, { crossings: [{ terrainId: "bump", allowanceM: 0, target: { xM: 2, yM: 1 } }] });
  render(<WaypointInspector index={1} />);
  const junction = screen.getByRole("radiogroup", { name: "waypoint transition" });
  const checked = () => junction.querySelector('[aria-checked="true"]')?.getAttribute("data-value");
  expect(checked()).toBe("smooth");
  expect([...junction.querySelectorAll('[role="radio"]')].map((option) => option.textContent)).toEqual(["Through", "Stop", "Pause"]);
  expect(screen.getByLabelText("Through fraction")).toBeVisible();
  expect(screen.queryByLabelText("end vel")).toBeNull();
  expect(screen.queryByText("Stop for terrain target")).toBeNull();
  expect(useEditorStore.getState().waypoints[1]).toMatchObject({ endVel: 1.5, junction: { type: "smooth", fraction: 0.6 } });
  act(() => useEditorStore.getState().updateWaypoint(targetLeg, { crossings: [] }));
  expect(checked()).toBe("smooth");
  expect((screen.getByLabelText("Through fraction") as HTMLInputElement).value).toBe("60");
  expect(useEditorStore.getState().waypoints[1].endVel).toBe(1.5);
  act(() => useEditorStore.getState().updateWaypoint(targetLeg, { crossings: [{ terrainId: "bump", allowanceM: 0, target: { xM: 2, yM: 1 } }] }));
  fireEvent.click(junction.querySelector('[data-value="wait"]')!);
  expect(useEditorStore.getState().waypoints[1].junction).toEqual({ type: "wait", seconds: 1 });
  expect(screen.getByLabelText("wait seconds")).toBeInTheDocument();
});

test("crossing target coordinate edits use the selected length unit and detach while retaining resolved heading", () => {
  seed();
  useSettingsStore.setState({ units: "in" });
  useEditorStore.getState().updateWaypoint(1, { crossings: [{ terrainId: "bump", allowanceM: 0,
    target: { xM: 2.54, yM: 1, poseId: "center", headingRad: 0.7, usePoseHeading: true },
  }] });
  render(<SegmentCrossingsPane index={1} />);
  const input = screen.getByLabelText("crossing 0 target x") as HTMLInputElement;
  expect(Number(input.value)).toBe(100);
  fireEvent.change(input, { target: { value: "200" } });
  fireEvent.blur(input);
  expect(useEditorStore.getState().waypoints[1].crossings?.[0].target).toEqual({ xM: 5.08, yM: 1, headingRad: 0.7 });
});

test("crossing pose selection inherits rotation and supports a zero override, live updates and detachment", () => {
  seed();
  useEditorStore.getState().updateWaypoint(1, { crossings: [{ terrainId: "bump", allowanceM: 0.3 }] });
  usePackStore.setState({ activePackId: "targets", packs: { targets: {
    id: "targets", createdAt: 0, updatedAt: 0,
    toml: '[meta]\nname = "Targets"\nyear = 2026\nversion = 1\n[field]\nlengthM = 16\nwidthM = 8\norigin = "alwaysBlue"\nsymmetry = "none"\n[[terrain]]\nid = "bump"\nshape = "rectangle"\nminM = [3, 1]\nmaxM = [5, 3]\nalliance = "neutral"\n',
  } } });
  const inside = usePoseStore.getState().newPose("On bump", { x: 4, y: 2, headingRad: 1.7 });
  const outside = usePoseStore.getState().newPose("Outside", { x: 7, y: 2, headingRad: 2.2 });
  render(<SegmentCrossingsPane index={1} />);
  const picker = screen.getByLabelText("crossing 0 target") as HTMLButtonElement;
  expect(selectOptions(picker).map((option) => option.getAttribute("data-value"))).toContain(`pose:${inside.id}`);
  expect(selectOptions(picker).map((option) => option.getAttribute("data-value"))).not.toContain(`pose:${outside.id}`);
  selectOption(picker, `pose:${inside.id}`);
  expect(useEditorStore.getState().waypoints[1].crossings?.[0].allowanceM).toBe(0);
  expect(useEditorStore.getState().waypoints[1].crossings?.[0].target).toEqual({ xM: 4, yM: 2, poseId: inside.id, headingRad: 1.7, usePoseHeading: true });
  expect(screen.queryByLabelText("crossing 0 heading angle")).toBeNull();
  expect(screen.getByLabelText("crossing 0 override heading")).not.toBeChecked();
  act(() => usePoseStore.getState().updatePose(inside.id, { x: 4.2, headingRad: 2.1 }));
  expect(useEditorStore.getState().waypoints[1].crossings?.[0].target).toEqual({ xM: 4.2, yM: 2, poseId: inside.id, headingRad: 2.1, usePoseHeading: true });
  fireEvent.click(screen.getByLabelText("crossing 0 override heading"));
  fireEvent.change(screen.getByLabelText("crossing 0 heading angle"), { target: { value: "0" } });
  fireEvent.blur(screen.getByLabelText("crossing 0 heading angle"));
  expect(useEditorStore.getState().waypoints[1].crossings?.[0].target).toMatchObject({ headingRad: 0, usePoseHeading: false });
  act(() => usePoseStore.getState().updatePose(inside.id, { x: 7, headingRad: 2.4 }));
  expect(screen.getByText("Target is outside bump.")).toBeInTheDocument();
  expect(useEditorStore.getState().waypoints[1].crossings?.[0].target).toEqual({ xM: 7, yM: 2, poseId: inside.id, headingRad: 0, usePoseHeading: false });
  fireEvent.click(screen.getByLabelText("crossing 0 override heading"));
  expect(useEditorStore.getState().waypoints[1].crossings?.[0].target).toEqual({ xM: 7, yM: 2, poseId: inside.id, headingRad: 2.4, usePoseHeading: true });
  act(() => usePoseStore.getState().deletePose(inside.id));
  expect(useEditorStore.getState().waypoints[1].crossings?.[0].target).toEqual({ xM: 7, yM: 2, poseId: null, headingRad: 2.4 });
  expect((screen.getByLabelText("crossing 0 target") as HTMLButtonElement).value).toBe("custom");
  expect(screen.getByLabelText("crossing 0 require heading")).toBeChecked();
});

test("a position-only saved pose link keeps entry heading until pose-heading use is selected", () => {
  seed();
  const pose = usePoseStore.getState().newPose("On bump", { x: 4, y: 2, headingRad: 1.7 });
  useEditorStore.getState().updateWaypoint(1, { crossings: [{ terrainId: "bump", allowanceM: 0,
    target: { xM: 4, yM: 2, poseId: pose.id },
  }] });
  render(<SegmentCrossingsPane index={1} />);
  const target = screen.getByLabelText("crossing 0 target") as HTMLButtonElement;
  expect(selectedOption(target).textContent).toBe("On bump (position only)");
  expect(screen.getByLabelText("crossing 0 require heading")).not.toBeChecked();
  expect(screen.queryByLabelText("crossing 0 override heading")).toBeNull();
  expect(useEditorStore.getState().waypoints[1].crossings?.[0].target?.headingRad).toBeUndefined();
});

test("position rotation sets the leg's fixed heading", () => {
  seed();
  render(<WaypointInspector index={1} />);
  fireEvent.click(screen.getByRole("radiogroup", { name: "heading mode" }).querySelector('[data-value="fixed"]')!);
  fireEvent.change(screen.getByLabelText(/heading angle/i), { target: { value: "90" } });
  fireEvent.blur(screen.getByLabelText(/heading angle/i));
  const h = useEditorStore.getState().waypoints[1].heading as { fixedRad: number };
  expect(h.fixedRad).toBeCloseTo(Math.PI / 2, 3);
});

test("curve and max-vel write through", () => {
  seed();
  render(<WaypointInspector index={1} />);
  fireEvent.click(screen.getByText("Straight"));
  expect(useEditorStore.getState().waypoints[1].curve).toBe("straight");
  expect(screen.queryByLabelText("control type")).toBeNull();
  selectOption(screen.getByLabelText("waypoint limits source"), "custom");
  fireEvent.change(screen.getByLabelText(/max vel/i), { target: { value: "2.5" } });
  fireEvent.blur(screen.getByLabelText(/max vel/i));
  expect(useEditorStore.getState().waypoints[1].maxVel).toBeCloseTo(2.5);
});

test("start waypoint shows a fixed heading and no Hold option", () => {
  seed();
  render(<WaypointInspector index={0} />);
  expect(screen.getByText("Rotation (°)")).toBeInTheDocument();
  expect(screen.getByLabelText(/heading angle/i)).toBeInTheDocument();
  expect(screen.queryByRole("radiogroup", { name: "heading mode" })).toBeNull();
  expect(screen.queryByRole("radio", { name: "Hold" })).toBeNull();
});

test("keep-in copy never names the library and says what to choose instead", () => {
  seed();
  useEditorStore.getState().updateWaypoint(1, { keepIn: { kind: "near", id: "hub", distM: 1 } });
  render(<SegmentKeepInPane index={1} />);
  const picker = screen.getByLabelText("stay within 1 area") as HTMLButtonElement;
  expect(screen.getByRole("alert")).toHaveTextContent("Choose a game-pack area, rectangle or circle for the way to this waypoint.");
  selectOption(picker, "rect");
  const state = useEditorStore.getState();
  expect(state.waypoints[1].keepIn).toEqual({ kind: "rect", minX: 0, minY: 0, maxX: state.fieldLen, maxY: state.fieldWid });
});

test("the X removes a leg's keep-in area", () => {
  seed();
  useEditorStore.getState().updateWaypoint(1, { keepIn: { kind: "rect", minX: 0, minY: 0, maxX: 4, maxY: 4 } });
  render(<SegmentKeepInPane index={1} />);
  const remove = screen.getByRole("button", { name: "Remove stay within 1" });
  expectRowRemoveButton(remove);
  fireEvent.click(remove);
  expect(useEditorStore.getState().waypoints[1].keepIn).toBeNull();
  expect(screen.queryByRole("button", { name: "Remove stay within 1" })).toBeNull();
});

test("terrain crossings: add a crossing with a free-text id and edit its depth", () => {
  seed();
  render(<SegmentCrossingsPane index={1} />);
  fireEvent.click(screen.getByRole("button", { name: /add crossing/i }));
  expect(useEditorStore.getState().waypoints[1].crossings).toEqual([{ terrainId: "", allowanceM: 0 }]);
  fireEvent.change(screen.getByLabelText(/crossing 0 terrain id/i), { target: { value: "bump" } });
  fireEvent.blur(screen.getByLabelText(/crossing 0 terrain id/i));
  fireEvent.change(screen.getByLabelText(/crossing 0 depth/i), { target: { value: "0.075" } });
  fireEvent.blur(screen.getByLabelText(/crossing 0 depth/i));
  expect(useEditorStore.getState().waypoints[1].crossings).toEqual([{ terrainId: "bump", allowanceM: 0.15 }]);
});

test("crossing depth displays physical distance in the selected unit without changing stored precision", () => {
  seed();
  useSettingsStore.setState({ units: "in" });
  useEditorStore.getState().updateWaypoint(1, { crossings: [{ terrainId: "bump", allowanceM: 0.0508 }] });
  render(<SegmentCrossingsPane index={1} />);
  const input = screen.getByLabelText("crossing 0 depth") as HTMLInputElement;
  expect(input.value).toBe("0.98");
  fireEvent.focus(input);
  fireEvent.blur(input);
  expect(useEditorStore.getState().waypoints[1].crossings?.[0].allowanceM).toBe(0.05);
  fireEvent.change(input, { target: { value: "2" } });
  fireEvent.blur(input);
  expect(useEditorStore.getState().waypoints[1].crossings?.[0].allowanceM).toBe(0.102);
  fireEvent.change(input, { target: { value: "0.075 m" } });
  fireEvent.blur(input);
  expect(useEditorStore.getState().waypoints[1].crossings?.[0].allowanceM).toBe(0.15);
  fireEvent.change(input, { target: { value: "-1" } });
  fireEvent.blur(input);
  expect(useEditorStore.getState().waypoints[1].crossings?.[0].allowanceM).toBe(0);
  expect(screen.queryByText("Allowance")).toBeNull();
});

test("choosing an exact point clears crossing depth and returning to automatic cannot revive it", () => {
  seed();
  useEditorStore.getState().updateWaypoint(1, { crossings: [{ terrainId: "bump", allowanceM: 0.3 }] });
  render(<SegmentCrossingsPane index={1} />);
  const picker = screen.getByLabelText("crossing 0 target");
  selectOption(picker, "automatic");
  expect(useEditorStore.getState().waypoints[1].crossings?.[0].allowanceM).toBe(0.3);
  selectOption(picker, "custom");
  expect(useEditorStore.getState().waypoints[1].crossings?.[0]).toMatchObject({ allowanceM: 0, target: { xM: 1, yM: 1 } });
  expect(screen.queryByLabelText("crossing 0 depth")).toBeNull();
  selectOption(picker, "automatic");
  expect(useEditorStore.getState().waypoints[1].crossings?.[0]).toEqual({ terrainId: "bump", allowanceM: 0 });
  act(() => useEditorStore.getState().updateWaypoint(1, { crossings: [{ terrainId: "bump", allowanceM: 0.4, target: { xM: 2, yM: 1 } }] }));
  selectOption(picker, "automatic");
  expect(useEditorStore.getState().waypoints[1].crossings?.[0]).toEqual({ terrainId: "bump", allowanceM: 0 });
});

test("terrain crossings: the terrain id picker is populated from the active pack's terrain shapes", () => {
  seed();
  usePackStore.setState({
    activePackId: "p",
    packs: { p: {
      id: "p",
      toml: `[meta]
name = "Pack"
year = 2026
version = 1

[field]
lengthM = 16.541
widthM = 8.069
origin = "alwaysBlue"
symmetry = "rotational"

[[terrain]]
id = "bumpLeft"
shape = "rectangle"
minM = [0.0, 0.0]
maxM = [1.0, 1.0]
alliance = "blue"

[[terrain]]
id = "bumpRight"
shape = "rectangle"
minM = [0.0, 0.0]
maxM = [1.0, 1.0]
alliance = "blue"

[[obstacles]]
id = "wall"
shape = "rectangle"
minM = [0.0, 0.0]
maxM = [1.0, 1.0]
alliance = "blue"
`,
      createdAt: 0, updatedAt: 0,
    } },
  });
  render(<SegmentCrossingsPane index={1} />);
  fireEvent.click(screen.getByRole("button", { name: /add crossing/i }));
  const picker = screen.getByLabelText(/crossing 0 terrain id/i) as HTMLButtonElement;
  const optionValues = selectOptions(picker).map((o) => o.getAttribute("data-value"));
  expect(optionValues).toEqual(["bumpLeft", "bumpRight"]);
  expect(useEditorStore.getState().waypoints[1].crossings?.[0].terrainId).toBe("bumpLeft");
});

test("terrain crossings: an id the active pack does not know falls back to free text", () => {
  useEditorStore.setState({ waypoints: [
    { id: "a", x: 0, y: 0, heading: { fixedRad: 0 } },
    { id: "b", x: 1, y: 1, heading: "any", crossings: [
      { terrainId: "old-bump", allowanceM: 0.1 },  // stale id from a previous pack
      { terrainId: "bumpLeft", allowanceM: 0 },     // known id
    ] },
  ] });
  usePackStore.setState({
    activePackId: "p",
    packs: { p: {
      id: "p",
      toml: `[meta]
name = "Pack"
year = 2026
version = 1

[field]
lengthM = 16.541
widthM = 8.069
origin = "alwaysBlue"
symmetry = "rotational"

[[terrain]]
id = "bumpLeft"
shape = "rectangle"
minM = [0.0, 0.0]
maxM = [1.0, 1.0]
alliance = "blue"

[[terrain]]
id = "bumpRight"
shape = "rectangle"
minM = [0.0, 0.0]
maxM = [1.0, 1.0]
alliance = "blue"

[[obstacles]]
id = "wall"
shape = "rectangle"
minM = [0.0, 0.0]
maxM = [1.0, 1.0]
alliance = "blue"
`,
      createdAt: 0, updatedAt: 0,
    } },
  });
  render(<SegmentCrossingsPane index={1} />);
  // unknown id: free-text input, still editable.
  const unknown = screen.getByLabelText(/crossing 0 terrain id/i);
  expect(unknown.tagName).toBe("INPUT");
  expect((unknown as HTMLInputElement).value).toBe("old-bump");
  fireEvent.change(unknown, { target: { value: "bumpLeft" } });
  fireEvent.blur(unknown);
  expect(useEditorStore.getState().waypoints[1].crossings?.[0].terrainId).toBe("bumpLeft");
  // known id: dropdown.
  expect(screen.getByLabelText(/crossing 1 terrain id/i)).toHaveAttribute("role", "combobox");
});

test("terrain crossings: reorder and remove", () => {
  useEditorStore.setState({ waypoints: [
    { id: "a", x: 0, y: 0, heading: { fixedRad: 0 } },
    { id: "b", x: 1, y: 1, heading: "any", crossings: [
      { terrainId: "bumpLeft", allowanceM: 0 },
      { terrainId: "bumpRight", allowanceM: 0.1 },
    ] },
  ] });
  render(<SegmentCrossingsPane index={1} />);
  fireEvent.click(screen.getByLabelText(/move crossing 1 up/i));
  expect(useEditorStore.getState().waypoints[1].crossings).toEqual([
    { terrainId: "bumpRight", allowanceM: 0.1 },
    { terrainId: "bumpLeft", allowanceM: 0 },
  ]);
  const remove = screen.getByRole("button", { name: "Remove crossing 0" });
  expectRowRemoveButton(remove);
  fireEvent.click(remove);
  expect(useEditorStore.getState().waypoints[1].crossings).toEqual([{ terrainId: "bumpLeft", allowanceM: 0 }]);
});
