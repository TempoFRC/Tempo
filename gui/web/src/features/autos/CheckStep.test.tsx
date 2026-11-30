import { describe, it, expect, beforeEach } from "vitest";
import { render, screen, fireEvent, within, act } from "@testing-library/react";
import { AutoPage } from "../../test/autoPage";
import { useProjectStore, type PathProject } from "../../workspace/projectStore";
import { useAutoEditorStore } from "./autoEditorStore";
import { useRobotStore, DEFAULT_ROBOT } from "../robot/robotStore";
import { useBindingsStore } from "../bindings/bindingsStore";
import { useEditorStore } from "../paths/pathEditorStore";
import { usePackStore } from "../packs/packStore";
import { findNode, sideSteps, type SetlistNode } from "./tree";
import { selectOption, selectOptions } from "../../test/select";
import { expectRowRemoveButton } from "../../test/rowRemoveButton";
import { nameOf } from "../../vocabulary/names";

const path = (id: string, name: string): PathProject => ({
  id, name, createdAt: 0, updatedAt: 0, fieldLen: 16.541, fieldWid: 8.069, maxV: 4, maxA: 3, maxC: 8,
  waypoints: [{ id: `${id}-0`, x: 1, y: 1, heading: { fixedRad: 0 } }, { id: `${id}-1`, x: 3, y: 1, heading: { fixedRad: 0 } }],
});

function seed(children: SetlistNode[]) {
  localStorage.clear();
  useProjectStore.setState({ paths: { pickup: path("pickup", "Pickup"), score: path("score", "Score") }, autos: {}, hydrated: true });
  useRobotStore.setState({ config: structuredClone(DEFAULT_ROBOT), hydrated: true });
  useBindingsStore.setState({ bindings: { version: 1, commands: [],
    sensors: [{ id: "note", label: "Has note", codeRefs: { java: "hasNote", python: "has_note", cpp: "hasNote" } }] }, hydrated: true });
  useEditorStore.setState(useEditorStore.getInitialState(), true);
  usePackStore.setState(usePackStore.getInitialState(), true);
  useAutoEditorStore.setState(useAutoEditorStore.getInitialState(), true);
  const auto = useProjectStore.getState().newAuto("Two Note");
  useProjectStore.getState().updateAuto(auto.id, { root: { kind: "group", id: "root", type: "sequence", children } });
  useAutoEditorStore.getState().loadAuto(auto.id);
}

const root = () => useAutoEditorStore.getState().auto!.root;
const check = (id = "k") => findNode(root() as SetlistNode, id) as Extract<SetlistNode, { kind: "check" }>;
/** opens the add menu and picks an item, named by its label. */
const addStep = (label: string) => {
  fireEvent.click(screen.getByRole("button", { name: "Add step" }));
  fireEvent.click(within(screen.getByRole("menu", { name: "Add a step" })).getByRole("menuitem", { name: new RegExp(`^${label} `) }));
};
const node = (id: string) => screen.getByTestId(`step-${id}`);
const panel = () => within(screen.getByTestId("editor-panel"));

describe("a Check step", () => {
  beforeEach(() => seed([{ kind: "composer", id: "d1", composerId: "pickup" }]));

  it("is added from the add menu with no test and empty sides, and opens on its condition", () => {
    render(<AutoPage />);
    addStep("When");
    const added = root().children[1] as Extract<SetlistNode, { kind: "check" }>;
    expect(added).toMatchObject({ kind: "check", condition: { kind: "sensor", sensorId: "" }, yes: null, no: null });
    expect(useAutoEditorStore.getState().selectedNodeId).toBe(added.id);
    const test = panel().getByRole("combobox", { name: "Condition" });
    expect(test).toHaveFocus();
    expect(selectOptions(test).map((option) => option.textContent)).toEqual(["Pick a sensor", "Has note", "Match time"]);
    selectOption(test, "sensor:note");
    expect(check(added.id).condition).toEqual({ kind: "sensor", sensorId: "note" });
    expect(node(added.id)).toHaveAccessibleName(`Step 2: ${nameOf("check.if")} Has note`);
    // both sides are empty placeholders in the graph.
    expect(screen.getAllByRole("button", { name: "Empty side" })).toHaveLength(2);
    selectOption(screen.getByRole("combobox", { name: "Condition" }), "matchTime");
    expect(check(added.id).condition).toEqual({ kind: "matchTime", seconds: 10 });
    expect(screen.getByText("At least (s)")).toBeInTheDocument();
    fireEvent.change(screen.getByLabelText("match time seconds"), { target: { value: "12" } });
    fireEvent.blur(screen.getByLabelText("match time seconds"));
    expect(check(added.id).condition).toEqual({ kind: "matchTime", seconds: 12 });
    expect(node(added.id)).toHaveAccessibleName(`Step 2: ${nameOf("check.if")} 12 s have passed`);
  });

  it("fills a side from its Sides section, selects the new step, and empties the side when that step is removed", () => {
    seed([{ kind: "check", id: "k", condition: { kind: "sensor", sensorId: "note" }, yes: null, no: null }]);
    render(<AutoPage />);
    fireEvent.click(node("k"));
    fireEvent.click(panel().getByRole("button", { name: "Then: drive a path" }));
    const yes = check().yes!;
    expect(yes).toMatchObject({ kind: "composer", composerId: "" });
    expect(useAutoEditorStore.getState().selectedNodeId).toBe(yes.id);
    expect(panel().getByRole("combobox", { name: "Path" })).toHaveFocus();
    selectOption(screen.getByRole("combobox", { name: "Path" }), "score");
    fireEvent.click(node("k"));
    fireEvent.click(panel().getByRole("button", { name: "Otherwise: run a command" }));
    expect(check().no).toMatchObject({ kind: "command", commandId: "" });
    // a side with steps lists them by name; only an empty side offers kinds.
    fireEvent.click(node("k"));
    expect(panel().getByTestId("side-yes")).toHaveTextContent("Score");
    expect(panel().queryByRole("group", { name: /^Add a step for/ })).toBeNull();
    // the side's step shares the check's following number.
    expect(node(yes.id)).toHaveAccessibleName(/^Step 2: Score/);
    fireEvent.click(node(yes.id));
    fireEvent.click(panel().getByRole("button", { name: "Remove step" }));
    expect(check().yes).toBeNull();
    expect(screen.getByRole("button", { name: "Empty side" })).toBeInTheDocument();
  });

  it("shows a side kept from a newer version, and deletes it", () => {
    seed([{ kind: "check", id: "k", condition: { kind: "sensor", sensorId: "note" },
      yes: { kind: "composer", id: "y", composerId: "pickup" }, no: null, keptSides: { no: { kind: "orbit", id: "n" } } }]);
    render(<AutoPage />);
    // an edit elsewhere in the auto keeps it.
    act(() => { useAutoEditorStore.getState().updateTyped("k", { kind: "check", condition: { kind: "matchTime", seconds: 10 } }); });
    expect(check()).toMatchObject({ condition: { kind: "matchTime", seconds: 10 }, keptSides: { no: { kind: "orbit", id: "n" } } });
    fireEvent.click(node("k"));
    const side = panel().getByTestId("lane-k-no");
    expect(side).toHaveTextContent("A step of a kind this version doesn't know");
    expect(within(side).queryByRole("group", { name: "Add a step for Otherwise" })).toBeNull();
    const remove = within(side).getByRole("button", { name: "Remove the Otherwise side's step" });
    expectRowRemoveButton(remove);
    fireEvent.click(remove);
    expect(check()).not.toHaveProperty("keptSides");
    expect(within(panel().getByTestId("lane-k-no")).getByRole("group", { name: "Add a step for Otherwise" })).toBeInTheDocument();
  });

  it("duplicates a side's step into its side, from the head or from Ctrl+D", () => {
    seed([{ kind: "check", id: "k", condition: { kind: "sensor", sensorId: "note" },
      yes: { kind: "composer", id: "y", composerId: "pickup" }, no: null }]);
    render(<AutoPage />);
    fireEvent.click(node("y"));
    fireEvent.keyDown(node("y"), { key: "d", ctrlKey: true });
    expect(sideSteps(check().yes).map((step) => step.kind)).toEqual(["composer", "composer"]);
    expect(root().children).toHaveLength(1);
    act(() => useAutoEditorStore.getState().selectNode("y"));
    fireEvent.click(panel().getByRole("button", { name: "Duplicate step" }));
    expect(sideSteps(check().yes)).toHaveLength(3);
  });

  it("adds a step after a side's step in that side, and after the Check while it is selected", () => {
    seed([{ kind: "check", id: "k", condition: { kind: "sensor", sensorId: "note" },
      yes: { kind: "composer", id: "y", composerId: "pickup" }, no: null }]);
    render(<AutoPage />);
    act(() => useAutoEditorStore.getState().selectNode("y"));
    fireEvent.click(screen.getByRole("button", { name: "Add step" }));
    expect(screen.getByTestId("add-place")).toHaveTextContent(/^Adds after step 2$/);
    fireEvent.click(within(screen.getByRole("menu", { name: "Add a step" })).getByRole("menuitem", { name: /^Wait / }));
    expect(root().children.map((step) => step.kind)).toEqual(["check"]);
    expect(sideSteps(check().yes).map((step) => step.kind)).toEqual(["composer", "wait"]);
    act(() => useAutoEditorStore.getState().selectNode("k"));
    fireEvent.click(screen.getByRole("button", { name: "Add step" }));
    expect(screen.getByTestId("add-place")).toHaveTextContent("Adds after the selected When step");
    fireEvent.click(within(screen.getByRole("menu", { name: "Add a step" })).getByRole("menuitem", { name: /^Run command / }));
    expect(root().children.map((step) => step.kind)).toEqual(["check", "command"]);
  });

  it("previews one side on the step bar, Yes until another is chosen", () => {
    seed([{ kind: "check", id: "k", condition: { kind: "sensor", sensorId: "note" },
      yes: { kind: "command", id: "y", commandId: "a", estDurationS: 1 }, no: { kind: "command", id: "n", commandId: "b", estDurationS: 2 } }]);
    render(<AutoPage />);
    expect(screen.getByTestId("bar-y")).toBeInTheDocument();
    expect(screen.queryByTestId("bar-n")).toBeNull();
    expect(screen.getByTestId("playback-total")).toHaveTextContent(/^1\.000 s$/);
    // the No side's steps dim in the graph.
    expect(node("n")).toHaveStyle({ opacity: "0.4" });
    fireEvent.change(screen.getByRole("combobox", { name: "Branch to preview" }), { target: { value: "no" } });
    expect(useAutoEditorStore.getState().branchPreview).toEqual({ k: "no" });
    expect(screen.getByTestId("bar-n")).toBeInTheDocument();
    expect(screen.queryByTestId("bar-y")).toBeNull();
    expect(screen.getByTestId("playback-total")).toHaveTextContent(/^2\.000 s$/);
    expect(node("y")).toHaveStyle({ opacity: "0.4" });
    expect(node("n")).toHaveStyle({ opacity: "1" });
  });
});

describe("a Sequence group", () => {
  it("is offered among the group kinds", () => {
    seed([]);
    render(<AutoPage />);
    addStep("Sequence");
    expect(root().children).toMatchObject([{ kind: "group", type: "sequence", children: [] }]);
  });
});
