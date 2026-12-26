import { beforeEach, describe, expect, it } from "vitest";
import { buildNamedCommandLookup } from "../bindings/commandLookup";
import { validateAuto } from "./validate";
import {
  MAX_SETLIST_STRING_LENGTH,
  MAX_SETLIST_TREE_NODES,
  findNode,
  type SetlistNode,
} from "./tree";
import { DEFAULT_ROBOT } from "../robot/robotStore";
import { plannedPlan, useAutoEditorStore } from "./autoEditorStore";
import { useProjectStore, type PathProject } from "../../workspace/projectStore";

describe("typed autoEditorStore", () => {
  beforeEach(() => {
    localStorage.clear();
    useProjectStore.setState(useProjectStore.getInitialState(), true);
    useAutoEditorStore.setState(useAutoEditorStore.getInitialState(), true);
  });

  it("keeps a parked auto's selection and history on a resumed load, and only then", () => {
    const auto = useProjectStore.getState().newAuto("Parked");
    const store = () => useAutoEditorStore.getState();
    store().loadAuto(auto.id);
    const wait = store().addWait(auto.root.id, 1)!;
    store().selectNode(wait);
    expect(store().park()).toBe(auto.id);
    // parking saves the edit.
    expect(useProjectStore.getState().autos[auto.id].root.children.map((c) => c.id)).toEqual([wait]);
    expect(store().dirty).toBe(false);
    const past = store().past;
    // a resumed load, twice as React's development mount runs it.
    store().loadAuto(auto.id, { resume: true });
    store().loadAuto(auto.id, { resume: true });
    expect(store().selectedNodeId).toBe(wait);
    expect(store().past).toBe(past);
    store().undo();
    expect(store().auto!.root.children).toEqual([]);
    // a load that does not resume starts afresh and forgets the parked auto.
    store().redo();
    store().park();
    store().loadAuto(auto.id);
    expect(store()).toMatchObject({ selectedNodeId: null, past: [], parked: null });
    store().selectNode(wait);
    store().park();
    store().loadAuto(auto.id);
    store().loadAuto(auto.id, { resume: true });
    expect(store().selectedNodeId).toBeNull();
  });

  it("starts a parked auto afresh when the workspace changed it since", () => {
    const auto = useProjectStore.getState().newAuto("Parked");
    const store = () => useAutoEditorStore.getState();
    store().loadAuto(auto.id);
    const wait = store().addWait(auto.root.id, 1)!;
    store().selectNode(wait);
    store().park();
    useProjectStore.getState().updateAuto(auto.id, { name: "Renamed elsewhere" });
    store().loadAuto(auto.id, { resume: true });
    expect(store()).toMatchObject({ selectedNodeId: null, past: [], parked: null });
    expect(store().auto!.name).toBe("Renamed elsewhere");
    // another auto is never resumed in the parked one's place.
    const other = useProjectStore.getState().newAuto("Other");
    store().loadAuto(auto.id);
    store().park();
    store().loadAuto(other.id, { resume: true });
    expect(store().auto!.id).toBe(other.id);
    expect(store().parked).toBeNull();
  });

  it("shows a live plan in place of the planned one, and the latest planned one once it clears", () => {
    const auto = useProjectStore.getState().newAuto("Live");
    const store = () => useAutoEditorStore.getState();
    store().loadAuto(auto.id);
    store().addComposer(auto.root.id, "route");
    const plan = (duration: number) => ({ samples: new Float64Array([0, 1, 1, 0, 0, duration, 2, 1, 0, 0]), stride: 5, count: 2, duration });
    const first = plan(1), live = plan(4), second = plan(2);
    store().setPlan("route", first);
    store().setLivePlan("route", live);
    expect(store().plans.get("route")).toBe(live);
    expect(plannedPlan(store(), "route")).toBe(first);
    expect(store().timeline.totalS).toBe(4);
    // planned under the live plan: shown once the live plan clears.
    store().setPlan("route", second);
    expect(store().plans.get("route")).toBe(live);
    expect(plannedPlan(store(), "route")).toBe(second);
    store().setLivePlan("route", plan(5));
    expect(plannedPlan(store(), "route")).toBe(second);
    store().setLivePlan("route", null);
    expect(store().plans.get("route")).toBe(second);
    expect(store().timeline.totalS).toBe(2);
    expect(store().livePlanned.size).toBe(0);
    // a path the preview had not planned shows nothing once its live plan clears.
    store().setLivePlan("other", live);
    store().setLivePlan("other", null);
    expect(store().plans.has("other")).toBe(false);
    store().setLivePlan("never", null);
    expect(store().livePlanned.size).toBe(0);
    // the path a live plan was made from stays beside it, and goes with it.
    const edited: PathProject = { id: "route", name: "Route", createdAt: 0, updatedAt: 0, fieldLen: 16, fieldWid: 8, maxV: 4, maxA: 3, maxC: 8,
      waypoints: [{ x: 1, y: 1, heading: { fixedRad: 0 } }, { x: 2, y: 1, heading: "any" }] };
    store().setLivePlan("route", live, edited);
    expect(store().livePaths.get("route")).toBe(edited);
    store().setLivePlan("route", live);
    expect(store().livePaths.has("route")).toBe(false);
    store().setLivePlan("route", live, edited);
    store().setLivePlan("route", null);
    expect(store().livePaths.size).toBe(0);
    // loading an auto afresh shows what was planned.
    store().setLivePlan("route", live, edited);
    store().loadAuto(auto.id);
    expect(store().plans.get("route")).toBe(second);
    expect(store().livePlanned.size).toBe(0);
    expect(store().livePaths.size).toBe(0);
  });

  it("applies a pass's results in one store change, as the single setters apply them one by one", () => {
    const auto = useProjectStore.getState().newAuto("Batched");
    const store = () => useAutoEditorStore.getState();
    store().loadAuto(auto.id);
    store().addComposer(auto.root.id, "route");
    store().addComposer(auto.root.id, "other");
    const plan = (duration: number) => ({ samples: new Float64Array([0, 1, 1, 0, 0, duration, 2, 1, 0, 0]), stride: 5, count: 2, duration });
    const live = plan(9), route = plan(1), other = plan(2), stale = plan(3);
    store().setLivePlan("route", live);
    store().setPlan("connect:gone", stale);
    store().setPlaying(true);
    const writes = [
      { kind: "plan", key: "route", plan: route }, { kind: "plan", key: "other", plan: other },
      { kind: "dropPlans", drop: (key: string) => key.startsWith("connect:") },
      { kind: "stop" },
    ] as const;
    let changes = 0;
    const stop = useAutoEditorStore.subscribe(() => { changes++; });
    store().setPlans(writes);
    stop();
    expect(changes).toBe(1);
    // under a live plan a result waits for it to clear, as setPlan has it.
    expect(store().plans.get("route")).toBe(live);
    expect(plannedPlan(store(), "route")).toBe(route);
    expect(store().plans.get("other")).toBe(other);
    expect(store().plans.has("connect:gone")).toBe(false);
    expect(store().playing).toBe(false);
    expect(store().timeline.totalS).toBe(9 + 2);
    // writes that change nothing make no store change.
    const before = store();
    store().setPlans([{ kind: "plan", key: "other", plan: other }, { kind: "dropPlans", drop: () => false }]);
    expect(store()).toBe(before);
  });

  it("creates every typed leaf and group mode with stable IDs", () => {
    const auto = useProjectStore.getState().newAuto("Typed");
    useAutoEditorStore.getState().loadAuto(auto.id);
    const rootId = auto.root.id;
    const ids = [
      useAutoEditorStore.getState().addComposer(rootId, "composer-a"),
      useAutoEditorStore.getState().addSetlist(rootId, "setlist-a"),
      useAutoEditorStore.getState().addCommand(rootId, "command-a"),
      useAutoEditorStore.getState().addWait(rootId, 1.25),
      useAutoEditorStore.getState().addGroup(rootId, "sequence"),
      useAutoEditorStore.getState().addGroup(rootId, "parallel"),
      useAutoEditorStore.getState().addGroup(rootId, "race"),
      useAutoEditorStore.getState().addGroup(rootId, "deadline"),
    ];

    expect(ids.every((id): id is string => typeof id === "string")).toBe(true);
    expect(new Set(ids).size).toBe(ids.length);
    const root = useAutoEditorStore.getState().auto!.root;
    expect(root.children.map((node) => node.kind)).toEqual([
      "composer", "setlist", "command", "wait", "group", "group", "group", "group",
    ]);
    expect(root.children.filter((node) => node.kind === "group").map((node) => node.type)).toEqual([
      "sequence", "parallel", "race", "deadline",
    ]);
    expect(useAutoEditorStore.getState().semanticRevision).toBe(8);
  });

  it("rejects cross-kind patches failure-atomically", () => {
    const auto = useProjectStore.getState().newAuto("Typed");
    useAutoEditorStore.getState().loadAuto(auto.id);
    const id = useAutoEditorStore.getState().addComposer(auto.root.id, "composer-a")!;
    const beforeRoot = structuredClone(useAutoEditorStore.getState().auto!.root);
    const beforeRevision = useAutoEditorStore.getState().semanticRevision;

    useAutoEditorStore.getState().updateTyped(id, {
      kind: "command",
      commandId: "command-a",
    } as never);

    expect(useAutoEditorStore.getState().auto!.root).toEqual(beforeRoot);
    expect(useAutoEditorStore.getState().semanticRevision).toBe(beforeRevision);
    expect(findNode(useAutoEditorStore.getState().auto!.root, id)).toMatchObject({
      kind: "composer",
      composerId: "composer-a",
    });
  });

  it("keeps deadline child 0 as leader through move, wrap, indent, and outdent", () => {
    const auto = useProjectStore.getState().newAuto("Deadline");
    useAutoEditorStore.getState().loadAuto(auto.id);
    const deadlineId = useAutoEditorStore.getState().addGroup(auto.root.id, "deadline")!;
    const leaderId = useAutoEditorStore.getState().addWait(deadlineId, 1)!;
    const companionId = useAutoEditorStore.getState().addWait(deadlineId, 2)!;
    const thirdId = useAutoEditorStore.getState().addWait(deadlineId, 3)!;

    useAutoEditorStore.getState().move(companionId, -1);
    useAutoEditorStore.getState().reorderNear(thirdId, leaderId, "before");
    expect((findNode(useAutoEditorStore.getState().auto!.root, deadlineId) as any).children[0].id).toBe(leaderId);

    useAutoEditorStore.getState().wrap(companionId, "sequence");
    const deadline = findNode(useAutoEditorStore.getState().auto!.root, deadlineId) as Extract<SetlistNode, { kind: "group" }>;
    const wrapper = deadline.children[1] as Extract<SetlistNode, { kind: "group" }>;
    useAutoEditorStore.getState().indent(thirdId);
    expect(findNode(useAutoEditorStore.getState().auto!.root, thirdId)).not.toBeNull();
    useAutoEditorStore.getState().outdent(thirdId);

    const after = findNode(useAutoEditorStore.getState().auto!.root, deadlineId) as Extract<SetlistNode, { kind: "group" }>;
    expect(after.children[0].id).toBe(leaderId);
    expect(findNode(after, leaderId)?.id).toBe(leaderId);
    expect(findNode(after, companionId)?.id).toBe(companionId);
    expect(findNode(after, thirdId)?.id).toBe(thirdId);
    expect(findNode(after, wrapper.id)?.id).toBe(wrapper.id);
  });

  it("changes a deadline group's leader only through setLeader, as one undo step", () => {
    const auto = useProjectStore.getState().newAuto("Leader");
    useAutoEditorStore.getState().loadAuto(auto.id);
    const store = useAutoEditorStore.getState();
    const deadlineId = store.addGroup(auto.root.id, "deadline")!;
    const leaderId = store.addWait(deadlineId, 1)!;
    const otherId = store.addWait(deadlineId, 2)!;
    const parallelId = store.addGroup(auto.root.id, "parallel")!;
    const order = () => (findNode(useAutoEditorStore.getState().auto!.root, deadlineId) as Extract<SetlistNode, { kind: "group" }>)
      .children.map((child) => child.id);

    expect(store.reorderNear(otherId, leaderId, "before")).toBe(false);
    expect(store.setLeader(parallelId, otherId)).toBe(false);
    expect(store.setLeader(deadlineId, parallelId)).toBe(false);
    expect(store.setLeader(deadlineId, leaderId)).toBe(false);
    expect(store.setLeader(deadlineId, otherId)).toBe(true);
    expect(order()).toEqual([otherId, leaderId]);
    useAutoEditorStore.getState().undo();
    expect(order()).toEqual([leaderId, otherId]);
  });

  it("takes no edit while the code is blocked", () => {
    const path = useProjectStore.getState().newPath("Drive");
    // waypoints without ids, which a flip or a leg pick would give ids.
    useProjectStore.getState().updatePath(path.id, { waypoints: [{ x: 1, y: 1, heading: "any" }, { x: 3, y: 2, heading: "any" }] });
    const auto = useProjectStore.getState().newAuto("Held");
    useAutoEditorStore.getState().loadAuto(auto.id);
    const store = () => useAutoEditorStore.getState();
    const driveId = store().addComposer(auto.root.id, path.id)!;
    const held = store().auto, paths = useProjectStore.getState().paths;
    store().setCodeBlocked(true);
    expect(store().addWait(auto.root.id, 1)).toBeNull();
    expect(store().removeNodeAt(driveId)).toBe(false);
    expect(store().duplicateStep(driveId)).toBeNull();
    expect(store().addRunCommand(driveId, { id: "c1", phase: "during", commandId: "" })).toBeNull();
    store().setAutoField({ name: "Renamed" });
    expect(store().flip(null)).toEqual({ flipped: 0 });
    store().ensureWaypointIds(path.id);
    expect(store().auto).toBe(held);
    expect(store().past).toHaveLength(1);
    expect(useProjectStore.getState().paths).toBe(paths);
    store().setCodeBlocked(false);
    expect(store().addWait(auto.root.id, 1)).not.toBeNull();
    expect(store().auto!.root.children).toHaveLength(2);
  });

  it("does not undo or redo while the code is blocked", () => {
    const auto = useProjectStore.getState().newAuto("Held");
    useAutoEditorStore.getState().loadAuto(auto.id);
    const store = () => useAutoEditorStore.getState();
    store().addWait(auto.root.id, 1);
    store().addWait(auto.root.id, 2);
    store().undo();
    const held = store().auto;
    store().setCodeBlocked(true);
    store().undo();
    store().redo();
    expect(store().auto).toBe(held);
    expect([store().past.length, store().future.length]).toEqual([1, 1]);
    store().setCodeBlocked(false);
    store().redo();
    expect(store().auto!.root.children).toHaveLength(2);
    store().undo();
    store().undo();
    expect(store().auto!.root.children).toHaveLength(0);
  });

  it("enforces string, node-count, and depth bounds without publishing partial edits", () => {
    const auto = useProjectStore.getState().newAuto("Bounded");
    useAutoEditorStore.getState().loadAuto(auto.id);
    const beforeRevision = useAutoEditorStore.getState().semanticRevision;
    expect(useAutoEditorStore.getState().addComposer(
      auto.root.id,
      "x".repeat(MAX_SETLIST_STRING_LENGTH + 1),
    )).toBeNull();
    expect(useAutoEditorStore.getState().semanticRevision).toBe(beforeRevision);

    const fullRoot: Extract<SetlistNode, { kind: "group" }> = {
      kind: "group",
      id: "full-root",
      type: "sequence",
      children: Array.from({ length: MAX_SETLIST_TREE_NODES - 1 }, (_, index) => ({
        kind: "wait" as const,
        id: `wait-${index}`,
        seconds: 0,
      })),
    };
    useProjectStore.getState().updateAuto(auto.id, { root: fullRoot });
    useAutoEditorStore.getState().loadAuto(auto.id);
    expect(useAutoEditorStore.getState().addWait(fullRoot.id, 1)).toBeNull();
    expect(useAutoEditorStore.getState().auto!.root.children).toHaveLength(MAX_SETLIST_TREE_NODES - 1);

    let deep: SetlistNode = { kind: "wait", id: "deep-leaf", seconds: 0 };
    for (let depth = 31; depth >= 0; depth -= 1) {
      deep = { kind: "group", id: `depth-${depth}`, type: "sequence", children: [deep] };
    }
    useProjectStore.getState().updateAuto(auto.id, { root: deep as Extract<SetlistNode, { kind: "group" }> });
    useAutoEditorStore.getState().loadAuto(auto.id);
    expect(useAutoEditorStore.getState().wrap("deep-leaf", "sequence")).toBe(false);
    expect(findNode(useAutoEditorStore.getState().auto!.root, "deep-leaf")).not.toBeNull();
  });

  it("retains dangling references as validation issues and persists semantic revision", () => {
    const auto = useProjectStore.getState().newAuto("Dangling");
    useAutoEditorStore.getState().loadAuto(auto.id);
    const nodeId = useAutoEditorStore.getState().addComposer(auto.root.id, "deleted-composer")!;
    const root = useAutoEditorStore.getState().auto!.root;
    const issues = validateAuto(root, {
      hostSetlistId: auto.id,
      composerRoute: () => undefined,
      setlistRoot: () => undefined,
      namedCommands: buildNamedCommandLookup(DEFAULT_ROBOT),
      language: "java",
    });
    expect(issues).toContainEqual(expect.objectContaining({ nodeId, code: "missing_composer" }));
    expect(findNode(root, nodeId)).toMatchObject({ composerId: "deleted-composer" });

    const revision = useAutoEditorStore.getState().semanticRevision;
    useAutoEditorStore.getState().save();
    expect(useProjectStore.getState().autos[auto.id].semanticRevision).toBe(revision);
    expect(useAutoEditorStore.getState().dirty).toBe(false);
  });

  it("flips a drive step to a mirrored copy in one undoable edit", () => {
    const projects = useProjectStore.getState();
    const original = projects.newPath("Collect");
    projects.updatePath(original.id, { waypoints: [{ x: 1, y: 1, heading: { fixedRad: 0 } }, { x: 3, y: 1, heading: { fixedRad: 0 } }] });
    const auto = projects.newAuto("Flip");
    useAutoEditorStore.getState().loadAuto(auto.id);
    const step = useAutoEditorStore.getState().addComposer(auto.root.id, original.id)!;
    expect(useAutoEditorStore.getState().flip(step)).toEqual({ flipped: 1 });
    const flippedTo = (findNode(useAutoEditorStore.getState().auto!.root as SetlistNode, step) as Extract<SetlistNode, { kind: "composer" }>).composerId;
    const copy = useProjectStore.getState().paths[flippedTo];
    expect(copy).toMatchObject({ name: "Collect (mirrored)", mirrorOf: original.id });
    useAutoEditorStore.getState().undo();
    expect(findNode(useAutoEditorStore.getState().auto!.root, step)).toMatchObject({ composerId: original.id });
    expect(useProjectStore.getState().paths[flippedTo]).toBeUndefined();
    useAutoEditorStore.getState().redo();
    expect(useProjectStore.getState().paths[flippedTo]).toMatchObject({ mirrorOf: original.id });
    useAutoEditorStore.getState().undo();
    expect(useAutoEditorStore.getState().flip(step)).toEqual({ flipped: 1 });
    expect(Object.values(useProjectStore.getState().paths).filter((path) => path.mirrorOf === original.id)).toHaveLength(1);
  });

  it("keeps a flipped copy through undo once it is edited", () => {
    const projects = useProjectStore.getState();
    const original = projects.newPath("Collect");
    projects.updatePath(original.id, { waypoints: [{ x: 1, y: 1, heading: { fixedRad: 0 } }, { x: 3, y: 1, heading: { fixedRad: 0 } }] });
    const auto = projects.newAuto("Flip");
    useAutoEditorStore.getState().loadAuto(auto.id);
    const step = useAutoEditorStore.getState().addComposer(auto.root.id, original.id)!;
    useAutoEditorStore.getState().flip(step);
    const copyId = (findNode(useAutoEditorStore.getState().auto!.root as SetlistNode, step) as Extract<SetlistNode, { kind: "composer" }>).composerId;
    useProjectStore.getState().updatePath(copyId, { name: "Collect right" });
    useAutoEditorStore.getState().undo();
    expect(useProjectStore.getState().paths[copyId]).toMatchObject({ name: "Collect right" });
  });

  it.each(["deleted on Home", "left in place"] as const)("an undo in another auto leaves a mirrored copy %s as it is", (home) => {
    const projects = useProjectStore.getState();
    const original = projects.newPath("Left run");
    projects.updatePath(original.id, { waypoints: [{ x: 1, y: 1, heading: { fixedRad: 0 } }, { x: 3, y: 1, heading: { fixedRad: 0 } }] });
    const auto = projects.newAuto("Right side");
    useAutoEditorStore.getState().loadAuto(auto.id);
    const step = useAutoEditorStore.getState().addComposer(auto.root.id, original.id)!;
    useAutoEditorStore.getState().flip(null);
    useAutoEditorStore.getState().save();
    const copyId = (findNode(useAutoEditorStore.getState().auto!.root as SetlistNode, step) as Extract<SetlistNode, { kind: "composer" }>).composerId;
    if (home === "deleted on Home") useProjectStore.getState().deletePath(copyId);
    else useProjectStore.getState().deleteAuto(auto.id);
    const other = useProjectStore.getState().newAuto("Other");
    useAutoEditorStore.getState().loadAuto(other.id);
    useAutoEditorStore.getState().addWait(other.root.id, 1);
    useAutoEditorStore.getState().undo();
    expect(useProjectStore.getState().paths[copyId] === undefined).toBe(home === "deleted on Home");
  });
});

describe("the selected step and its open drive command", () => {
  const store = () => useAutoEditorStore.getState();
  const selection = () => ({ step: store().selectedNodeId, command: store().selectedRunCommandId });
  beforeEach(() => {
    localStorage.clear();
    useProjectStore.setState(useProjectStore.getInitialState(), true);
    useAutoEditorStore.setState(useAutoEditorStore.getInitialState(), true);
    const auto = useProjectStore.getState().newAuto("Selection");
    useProjectStore.getState().updateAuto(auto.id, { root: { kind: "group", id: "root", type: "sequence", children: [
      { kind: "composer", id: "d1", composerId: "a", commands: [{ id: "c1", phase: "during", commandId: "x" }] },
      { kind: "composer", id: "d2", composerId: "b" },
    ] } });
    store().loadAuto(auto.id);
  });

  it("selects the step of the command it opens, and closes a command when another step is selected", () => {
    store().selectRunCommand("c1");
    expect(selection()).toEqual({ step: "d1", command: "c1" });
    store().selectNode("d1");
    expect(selection()).toEqual({ step: "d1", command: "c1" });
    store().selectNode("d2");
    expect(selection()).toEqual({ step: "d2", command: null });
    store().selectRunCommand("c1");
    store().selectNode(null);
    expect(selection()).toEqual({ step: null, command: null });
  });

  it("keeps the selection with the open command through a move, its undo and its redo", () => {
    store().selectRunCommand("c1");
    const moved = findNode(store().auto!.root as SetlistNode, "d1") as Extract<SetlistNode, { kind: "composer" }>;
    store().putRunCommand("d2", moved.commands![0]);
    expect(selection()).toEqual({ step: "d2", command: "c1" });
    store().undo();
    expect((findNode(store().auto!.root as SetlistNode, "d1") as Extract<SetlistNode, { kind: "composer" }>).commands).toHaveLength(1);
    expect(selection()).toEqual({ step: "d1", command: "c1" });
    store().redo();
    expect(selection()).toEqual({ step: "d2", command: "c1" });
  });

  it("clears the selection when an undo removes the selected step", () => {
    const added = store().addWait("root", 1)!;
    store().selectNode(added);
    store().undo();
    expect(findNode(store().auto!.root as SetlistNode, added)).toBeNull();
    expect(selection()).toEqual({ step: null, command: null });
    store().redo();
    expect(selection().step).toBeNull();
  });

  it("selects a duplicate, and undo of it selects nothing", () => {
    const copy = store().duplicateStep("d2")!;
    expect(selection().step).toBe(copy);
    store().undo();
    expect(selection().step).toBeNull();
  });
});
