// a drive-to step linked to a saved waypoint: how the link is stored, how the
// step follows the waypoint through the saved autos and the open one, what
// undo does, and the Target section's Position source.
import { act, fireEvent, render, screen, within } from "@testing-library/react";
import { describe, expect, it } from "vitest";
import { AutoPage } from "../../test/autoPage";
import { selectOption, selectOptions } from "../../test/select";
import { useProjectStore, type PathProject } from "../../workspace/projectStore";
import { useBindingsStore } from "../bindings/bindingsStore";
import { usePackStore } from "../packs/packStore";
import { useEditorStore } from "../paths/pathEditorStore";
import { autoUsesOfPose, usePoseStore } from "../poses/poseStore";
import { DEFAULT_ROBOT, useRobotStore } from "../robot/robotStore";
import { useSettingsStore } from "../settings/settingsStore";
import { useAutoEditorStore } from "./autoEditorStore";
import { planFlip } from "./flip";
import { detachToPose, followToPose, linkedTo, linkedToSteps, toPoseUses, unlinked } from "./toLinks";
import { toTargetName } from "./toStep";
import { findNode, migrateSetlistTree, type GroupNode, type SetlistNode, type ToNode } from "./tree";

const root = (...children: SetlistNode[]): GroupNode => ({ kind: "group", id: "root", type: "sequence", children });
const to = (id: string, x: number, y: number, more: Partial<ToNode> = {}): ToNode => ({ kind: "to", id, x, y, ...more });
const HUB = { id: "hub", x: 4, y: 3, headingRad: 1 };

describe("the link a drive-to step keeps", () => {
  it("takes the waypoint's position and heading, and gives them up as a free position", () => {
    const step = linkedTo(to("t", 1, 1, { bias: { dirRad: 0.2, reachM: 0.5 }, code: { lang: "java", text: "STATION" } }), HUB);
    expect(step).toEqual({ kind: "to", id: "t", x: 4, y: 3, headingRad: 1, poseId: "hub", bias: { dirRad: 0.2, reachM: 0.5 } });
    expect(unlinked(step)).toEqual({ kind: "to", id: "t", x: 4, y: 3, headingRad: 1, bias: { dirRad: 0.2, reachM: 0.5 } });
  });

  it("follows its waypoint wherever the step sits in the tree, and leaves a tree with no such step as it is", () => {
    const linked = to("t", 4, 3, { headingRad: 1, poseId: "hub" });
    const tree = root(to("free", 4, 3, { headingRad: 1 }),
      { kind: "group", id: "g", type: "parallel", children: [linked] },
      { kind: "check", id: "c", condition: { kind: "matchTime", seconds: 5 }, yes: { ...linked, id: "yes" }, no: null });
    const moved = followToPose(tree, { id: "hub", x: 6, y: 2, headingRad: -0.5 });
    expect(findNode(moved as SetlistNode, "t")).toMatchObject({ x: 6, y: 2, headingRad: -0.5, poseId: "hub" });
    expect(findNode(moved as SetlistNode, "yes")).toMatchObject({ x: 6, y: 2, headingRad: -0.5 });
    expect(findNode(moved as SetlistNode, "free")).toEqual(to("free", 4, 3, { headingRad: 1 }));
    expect(followToPose(tree, { id: "other", x: 0, y: 0, headingRad: 0 })).toBe(tree);
    expect(followToPose(moved, { id: "hub", x: 6, y: 2, headingRad: -0.5 })).toBe(moved);
    expect(toPoseUses(tree, "hub")).toBe(2);
    expect(linkedToSteps(tree).map((step) => step.id)).toEqual(["t", "yes"]);
    const detached = detachToPose(moved, "hub");
    expect(toPoseUses(detached, "hub")).toBe(0);
    expect(findNode(detached as SetlistNode, "t")).toEqual(to("t", 6, 2, { headingRad: -0.5 }));
  });

  it("is saved with the step and loads again; a link with no heading or beside code is dropped", () => {
    const loaded = migrateSetlistTree(root(to("t", 4, 3, { headingRad: 1, poseId: "hub" }),
      to("point", 4, 3, { poseId: "hub" }), to("code", 0, 0, { headingRad: 0, poseId: "hub", code: { lang: "java", text: "STATION" } })));
    const [linked, point, code] = (loaded.root as GroupNode).children as ToNode[];
    expect(linked.poseId).toBe("hub");
    expect(point).not.toHaveProperty("poseId");
    expect(code).not.toHaveProperty("poseId");
  });

  it("is left behind by a flip, which mirrors the step away from its waypoint", () => {
    const result = planFlip({ root: root(to("t", 4, 3, { headingRad: 1, poseId: "hub" })), paths: {}, pack: null, now: 0, newId: () => "id" }, null);
    expect(result.flipped).toBe(1);
    expect(result.root.children[0]).not.toHaveProperty("poseId");
  });
});

const path = (id: string, name: string, more: Partial<PathProject["waypoints"][number]> = {}): PathProject => ({
  id, name, createdAt: 0, updatedAt: 0, fieldLen: 16.541, fieldWid: 8.069, maxV: 4, maxA: 3, maxC: 8,
  waypoints: [{ id: `${id}-0`, x: 1.5, y: 6.5, heading: { fixedRad: 0 } }, { id: `${id}-1`, x: 4, y: 3, heading: { fixedRad: 1 }, ...more }],
});

/** a workspace with the saved waypoint Hub shot, a path ending on it, and two autos: the open one and another, each driving to it. */
function seed(children: SetlistNode[] = [to("t", 4, 3, { headingRad: 1, poseId: "hub" }), to("free", 7, 2)]) {
  localStorage.clear();
  usePoseStore.setState({ hydrated: true, poses: {
    hub: { id: "hub", name: "Hub shot", kind: "waypoint", x: 4, y: 3, headingRad: 1, createdAt: 1, updatedAt: 1 },
    depot: { id: "depot", name: "Depot", kind: "waypoint", x: 1, y: 1, headingRad: 0, createdAt: 2, updatedAt: 2 },
    tower: { id: "tower", name: "Tower", kind: "landmark", x: 8, y: 4, createdAt: 3, updatedAt: 3 },
  } });
  useProjectStore.setState({ paths: { score: path("score", "Score", { poseId: "hub" }) }, autos: {}, hydrated: true });
  useRobotStore.setState({ config: structuredClone(DEFAULT_ROBOT), hydrated: true });
  useBindingsStore.setState({ bindings: { version: 1, commands: [], sensors: [] }, hydrated: true });
  useSettingsStore.setState({ units: "m", defaultLang: "java", simpleNames: false });
  useEditorStore.setState(useEditorStore.getInitialState(), true);
  usePackStore.setState(usePackStore.getInitialState(), true);
  useAutoEditorStore.setState(useAutoEditorStore.getInitialState(), true);
  const other = useProjectStore.getState().newAuto("Other");
  useProjectStore.getState().updateAuto(other.id, { root: root(to("o", 4, 3, { headingRad: 1, poseId: "hub" })) });
  const auto = useProjectStore.getState().newAuto("Linked");
  useProjectStore.getState().updateAuto(auto.id, { root: root(...children) });
  useAutoEditorStore.getState().loadAuto(auto.id);
  return { auto, other };
}

const editor = () => useAutoEditorStore.getState();
const step = (id: string) => findNode(editor().auto!.root as SetlistNode, id) as ToNode;
const savedStep = (autoId: string, id: string) => findNode(useProjectStore.getState().autos[autoId].root as SetlistNode, id) as ToNode;

describe("a saved waypoint and the drive-to steps on it", () => {
  it("moves every step on it, in the open auto and the saved ones, with the paths on it", () => {
    const { auto, other } = seed();
    act(() => usePoseStore.getState().updatePose("hub", { x: 5, y: 2.5, headingRad: 0.25 }));
    expect(step("t")).toMatchObject({ x: 5, y: 2.5, headingRad: 0.25, poseId: "hub" });
    expect(step("free")).toMatchObject({ x: 7, y: 2 });
    expect(savedStep(auto.id, "t")).toMatchObject({ x: 5, y: 2.5, headingRad: 0.25 });
    expect(savedStep(other.id, "o")).toMatchObject({ x: 5, y: 2.5, headingRad: 0.25 });
    expect(useProjectStore.getState().paths.score.waypoints[1]).toMatchObject({ x: 5, y: 2.5, heading: { fixedRad: 0.25 } });
    expect(editor().dirty).toBe(true);
  });

  it("names its steps, and a rename renames them", () => {
    seed();
    expect(toTargetName(step("t"))).toBe("Hub shot");
    act(() => usePoseStore.getState().renamePose("hub", "Speaker"));
    expect(toTargetName(step("t"))).toBe("Speaker");
    expect(toTargetName(step("free"))).toBe("(7, 2) m");
  });

  it("leaves its steps where they are when it is deleted or becomes a landmark", () => {
    const { other } = seed();
    act(() => usePoseStore.getState().setPoseKind("hub", "landmark"));
    expect(step("t")).toEqual(to("t", 4, 3, { headingRad: 1 }));
    expect(savedStep(other.id, "o")).toEqual(to("o", 4, 3, { headingRad: 1 }));
    seed();
    act(() => usePoseStore.getState().deletePose("hub"));
    expect(step("t")).toEqual(to("t", 4, 3, { headingRad: 1 }));
    expect(autoUsesOfPose(useProjectStore.getState().autos, "hub")).toEqual([]);
  });

  it("counts the autos that drive to it", () => {
    const { auto, other } = seed();
    expect(autoUsesOfPose(useProjectStore.getState().autos, "hub")).toEqual([
      { id: other.id, name: "Other", count: 1 }, { id: auto.id, name: "Linked", count: 1 }]);
  });

  it("is one undo step in the open auto for a run of moves, and undo puts the waypoint back", () => {
    seed();
    const past = editor().past.length;
    act(() => {
      usePoseStore.getState().updatePose("hub", { x: 5 });
      usePoseStore.getState().updatePose("hub", { x: 6 });
      editor().settleTyping();
    });
    expect(editor().past.length).toBe(past + 1);
    act(() => editor().undo());
    expect(step("t")).toMatchObject({ x: 4, y: 3 });
    expect(usePoseStore.getState().poses.hub).toMatchObject({ x: 4, y: 3, headingRad: 1 });
    expect(useProjectStore.getState().paths.score.waypoints[1]).toMatchObject({ x: 4, y: 3 });
    act(() => editor().redo());
    expect(usePoseStore.getState().poses.hub).toMatchObject({ x: 6 });
    expect(step("t")).toMatchObject({ x: 6 });
  });

  it("takes no undo step in an auto that has no step on it", () => {
    seed([to("free", 7, 2)]);
    const past = editor().past.length;
    act(() => usePoseStore.getState().updatePose("hub", { x: 5 }));
    expect(editor().past.length).toBe(past);
    expect(editor().dirty).toBe(false);
  });
});

describe("the Target section's Position source", () => {
  const panel = () => within(screen.getByTestId("editor-panel"));
  const source = () => panel().getByRole("combobox", { name: "target position source" });
  const open = (id: string) => { render(<AutoPage outline={false} />); act(() => editor().selectNode(id)); };

  it("offers Custom position, each saved waypoint and Save waypoint, with a landmark shown but not selectable", () => {
    seed();
    open("free");
    expect(source()).toHaveTextContent("Custom position");
    expect(selectOptions(source()).map((option) => [option.textContent, option.getAttribute("aria-disabled") === "true"])).toEqual([
      ["Custom position", false], ["Depot", false], ["Hub shot", false],
      ["TowerA landmark has no heading, so a path cannot drive to it.", true], ["Save waypoint…", false]]);
  });

  it("links the step to the picked waypoint: it takes the waypoint's position and heading, and its name in the step list", () => {
    seed();
    open("free");
    selectOption(source(), "depot");
    expect(step("free")).toEqual(to("free", 1, 1, { headingRad: 0, poseId: "depot" }));
    expect(source()).toHaveTextContent("Depot");
    expect(panel().getByRole("textbox", { name: "target waypoint name" })).toHaveValue("Depot");
    // a linked target arrives at its waypoint's heading, so the choice of no heading goes.
    expect(panel().queryByRole("radiogroup", { name: "target heading" })).toBeNull();
    expect(screen.getByTestId("auto-panel-head")).toHaveTextContent("Depot");
  });

  it("unlinks with Custom position, keeping the coordinates and heading", () => {
    seed();
    open("t");
    expect(source()).toHaveTextContent("Hub shot");
    selectOption(source(), "__custom");
    expect(step("t")).toEqual(to("t", 4, 3, { headingRad: 1 }));
    expect(panel().queryByRole("textbox", { name: "target waypoint name" })).toBeNull();
    // the waypoint and the other things on it stay.
    expect(usePoseStore.getState().poses.hub).toMatchObject({ x: 4, y: 3 });
    act(() => usePoseStore.getState().updatePose("hub", { x: 9 }));
    expect(step("t").x).toBe(4);
  });

  it("saves a free target as a new waypoint and links the step to it", () => {
    seed();
    open("free");
    selectOption(source(), "__new");
    const poseId = step("free").poseId!;
    expect(usePoseStore.getState().poses[poseId]).toMatchObject({ name: "Waypoint 1", kind: "waypoint", x: 7, y: 2, headingRad: 0 });
    expect(step("free")).toMatchObject({ x: 7, y: 2, headingRad: 0 });
  });

  it("moves and turns the waypoint itself from a linked target's fields, and renames it", () => {
    const { other } = seed();
    open("t");
    const x = panel().getByRole("textbox", { name: "target x" });
    fireEvent.change(x, { target: { value: "5.5" } });
    fireEvent.blur(x);
    expect(usePoseStore.getState().poses.hub.x).toBe(5.5);
    expect(step("t").x).toBe(5.5);
    expect(savedStep(other.id, "o").x).toBe(5.5);
    expect(useProjectStore.getState().paths.score.waypoints[1].x).toBe(5.5);
    fireEvent.change(panel().getByRole("textbox", { name: "target waypoint name" }), { target: { value: "Speaker" } });
    expect(usePoseStore.getState().poses.hub.name).toBe("Speaker");
    expect(screen.getByTestId("auto-panel-head")).toHaveTextContent("Speaker");
  });

  it("shows a link whose waypoint is gone as missing, and the step keeps its place", () => {
    seed([to("t", 4, 3, { headingRad: 1, poseId: "gone" })]);
    open("t");
    expect(source()).toHaveTextContent("Missing waypoint");
    expect(toTargetName(step("t"))).toBe("(4, 3) m");
  });
});
