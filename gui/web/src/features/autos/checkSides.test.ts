// a Check side of several steps: the tree helpers that read and build one,
// the store edits that add, copy and remove its steps, the per-check branch
// preview, and path editing that only startPathEditing begins.
import { beforeEach, describe, expect, it } from "vitest";
import { useAutoEditorStore } from "./autoEditorStore";
import { useProjectStore } from "../../workspace/projectStore";
import { checkSideOf, findNode, moveNode, nodeId, removeNode, sideOf, sideSteps, type CheckNode, type SetlistNode } from "./tree";

const drive = (id: string, path = "p"): SetlistNode => ({ kind: "composer", id, composerId: path });
const wait = (id: string, seconds = 1): SetlistNode => ({ kind: "wait", id, seconds });
const check = (yes: SetlistNode | null, no: SetlistNode | null = null): SetlistNode =>
  ({ kind: "check", id: "k", condition: { kind: "sensor", sensorId: "s" }, yes: yes as never, no: no as never });
const sequence = (id: string, ...children: SetlistNode[]): SetlistNode => ({ kind: "group", id, type: "sequence", children });

describe("a Check side's steps", () => {
  it("reads a group side's steps, a bare side as one step, and an empty side as none", () => {
    expect(sideSteps(null)).toEqual([]);
    expect(sideSteps(drive("a") as never)).toEqual([drive("a")]);
    expect(sideSteps(sequence("s", drive("a"), wait("w")) as never)).toEqual([drive("a"), wait("w")]);
  });

  it("makes one lane step a bare side, and anything else a sequence group", () => {
    expect(sideOf([])).toBeNull();
    expect(sideOf([drive("a")])).toEqual(drive("a"));
    expect(sideOf([wait("w")], "g")).toEqual(sequence("g", wait("w")));
    expect(sideOf([drive("a"), wait("w")], "g")).toEqual(sequence("g", drive("a"), wait("w")));
  });

  it("finds the Check and side that hold a step, bare or in its group", () => {
    const root = sequence("root", check(sequence("ys", drive("a"), wait("w")), drive("n")));
    expect(checkSideOf(root, "w")).toMatchObject({ check: { id: "k" }, lane: "yes" });
    expect(checkSideOf(root, "n")).toMatchObject({ check: { id: "k" }, lane: "no" });
    expect(checkSideOf(root, "k")).toBeNull();
  });

  it("moves and removes steps inside a side's group", () => {
    const root = sequence("root", check(sequence("ys", drive("a"), wait("w"))));
    const moved = moveNode(root, "w", -1);
    expect(sideSteps((moved as Extract<SetlistNode, { kind: "group" }>).children[0].kind === "check"
      ? ((moved as Extract<SetlistNode, { kind: "group" }>).children[0] as CheckNode).yes : null).map((step) => step.id)).toEqual(["w", "a"]);
    const removed = removeNode(root, "w") as Extract<SetlistNode, { kind: "group" }>;
    expect(sideSteps((removed.children[0] as CheckNode).yes).map((step) => step.id)).toEqual(["a"]);
  });
});

describe("editing a Check side in the store", () => {
  const store = () => useAutoEditorStore.getState();
  const theCheck = () => findNode(store().auto!.root as SetlistNode, "k") as CheckNode;
  const load = (...children: SetlistNode[]) => {
    const auto = useProjectStore.getState().newAuto("Sides");
    useProjectStore.getState().updateAuto(auto.id, { root: sequence("root", ...children) as never });
    store().loadAuto(auto.id);
  };
  beforeEach(() => {
    localStorage.clear();
    useProjectStore.setState(useProjectStore.getInitialState(), true);
    useAutoEditorStore.setState(useAutoEditorStore.getInitialState(), true);
  });

  it("adds a step after a side's step on that side, and after the Check from the Check", () => {
    load(check(drive("y"), drive("n")));
    const shoot = store().insertStep({ kind: "command", id: nodeId(), commandId: "shoot" }, "y")!;
    expect(sideSteps(theCheck().yes).map((step) => step.id)).toEqual(["y", shoot]);
    expect(theCheck().yes?.kind).toBe("group");
    const pause = store().insertStep(wait(nodeId()), "y")!;
    expect(sideSteps(theCheck().yes).map((step) => step.id)).toEqual(["y", pause, shoot]);
    const after = store().insertStep(wait(nodeId()), "k")!;
    expect((store().auto!.root as Extract<SetlistNode, { kind: "group" }>).children.map((step) => step.id)).toEqual(["k", after]);
  });

  it("puts a side back to its one step when the others are removed, and empties it when that goes too", () => {
    load(check(sequence("ys", drive("y"), wait("w"))));
    store().removeNodeAt("w");
    expect(theCheck().yes).toEqual(drive("y"));
    store().removeNodeAt("y");
    expect(theCheck().yes).toBeNull();
    store().undo();
    store().undo();
    expect(sideSteps(theCheck().yes).map((step) => step.id)).toEqual(["y", "w"]);
  });

  it("copies a side's step onto the side, right after it", () => {
    load(check(drive("y")));
    const copy = store().duplicateStep("y")!;
    expect(sideSteps(theCheck().yes).map((step) => step.id)).toEqual(["y", copy]);
    expect(store().selectedNodeId).toBe(copy);
  });

  it("fills an empty side with a group of steps", () => {
    load(check(drive("y")));
    expect(store().setCheckLane("k", "no", sequence("ns", drive("n"), wait("w")) as never)).toBe(true);
    expect(sideSteps(theCheck().no).map((step) => step.id)).toEqual(["n", "w"]);
  });
});

describe("the branch preview and path editing", () => {
  const store = () => useAutoEditorStore.getState();
  beforeEach(() => {
    localStorage.clear();
    useProjectStore.setState(useProjectStore.getInitialState(), true);
    useAutoEditorStore.setState(useAutoEditorStore.getInitialState(), true);
    const auto = useProjectStore.getState().newAuto("Preview");
    useProjectStore.getState().updateAuto(auto.id, { root: sequence("root", drive("d"), check(wait("y", 1), wait("n", 3)) ) as never });
    store().loadAuto(auto.id);
  });

  it("plays the side each Check is set to, Yes by default, and forgets the choice on a fresh load", () => {
    expect(store().branchPreview).toEqual({});
    expect(store().timeline.totalS).toBe(1);
    store().setBranchPreview("k", "no");
    expect(store().branchPreview).toEqual({ k: "no" });
    expect(store().timeline.totalS).toBe(3);
    store().setBranchPreview("missing", "no");
    expect(store().branchPreview).toEqual({ k: "no" });
    store().loadAuto(store().auto!.id);
    expect(store().branchPreview).toEqual({});
    expect(store().timeline.totalS).toBe(1);
  });

  it("drops a Check's choice when the Check is removed", () => {
    store().setBranchPreview("k", "no");
    store().removeNodeAt("k");
    expect(store().branchPreview).toEqual({});
  });

  it("selects a drive without editing its path; startPathEditing edits it, and another step ends it", () => {
    store().selectNode("d");
    expect(store()).toMatchObject({ selectedNodeId: "d", editingStepId: null });
    store().startPathEditing("d");
    expect(store()).toMatchObject({ selectedNodeId: "d", editingStepId: "d" });
    store().selectNode("d");
    expect(store().editingStepId).toBe("d");
    store().selectNode("k");
    expect(store()).toMatchObject({ selectedNodeId: "k", editingStepId: null });
    store().startPathEditing("k");
    expect(store().editingStepId).toBeNull();
  });
});
