import { describe, expect, it } from "vitest";
import {
  MAX_SETLIST_TREE_DEPTH,
  MAX_SETLIST_TREE_NODES,
  addChild,
  countNodes,
  emptySetlistGroup,
  findNode,
  findParent,
  indentNode,
  isDriveLeaf,
  migrateSetlistTree,
  moveNode,
  moveNodeAfter,
  moveNodeBefore,
  nodeId,
  outdentNode,
  removeNode,
  updateNode,
  wrapInGroup,
  type SetlistNode,
} from "./tree";

const composer = (composerId: string, id = nodeId()): SetlistNode =>
  ({ kind: "composer", id, composerId });

describe("typed Setlist tree", () => {
  it("contains exactly the four deterministic leaf kinds plus group", () => {
    const nodes: SetlistNode[] = [
      composer("route"),
      { kind: "setlist", id: "n-setlist", setlistId: "nested" },
      { kind: "command", id: "n-command", commandId: "score" },
      { kind: "wait", id: "n-wait", seconds: 0.25 },
      { kind: "group", id: "n-group", type: "sequence", children: [] },
    ];
    expect(nodes.map((node) => node.kind)).toEqual([
      "composer", "setlist", "command", "wait", "group",
    ]);
    expect(JSON.stringify(nodes)).not.toMatch(/"kind":"(?:if|while|conditional|loop)"/);
  });

  it("preserves immutable add/remove/update/reorder/wrap/indent/outdent mechanics", () => {
    let root = emptySetlistGroup();
    const a = composer("a"), b = composer("b"), c = composer("c");
    root = addChild(root, root.id, a);
    root = addChild(root, root.id, b);
    root = addChild(root, root.id, c);
    expect(countNodes(root)).toBe(4);

    root = moveNode(root, b.id, -1);
    root = moveNodeBefore(root, c.id, b.id);
    root = moveNodeAfter(root, a.id, b.id);
    expect((root as Extract<SetlistNode, { kind: "group" }>).children.map((n) => n.id))
      .toEqual([c.id, b.id, a.id]);

    root = wrapInGroup(root, b.id, "parallel");
    const parent = findParent(root, b.id);
    expect(parent).toMatchObject({ kind: "group", type: "parallel" });
    root = outdentNode(root, b.id);
    root = indentNode(root, b.id);
    expect(findParent(root, b.id)?.kind).toBe("group");

    root = updateNode(root, a.id, { composerId: "updated" });
    expect(findNode(root, a.id)).toMatchObject({ kind: "composer", composerId: "updated" });
    root = updateNode(root, a.id, { kind: "wait", seconds: 2 } as Partial<SetlistNode>);
    expect(findNode(root, a.id)?.kind).toBe("composer");
    root = removeNode(root, a.id);
    expect(findNode(root, a.id)).toBeNull();
  });

  it("treats Composer and nested Setlist references as drive-bearing", () => {
    expect(isDriveLeaf(composer("route"))).toBe(true);
    expect(isDriveLeaf({ kind: "setlist", id: "s", setlistId: "nested" })).toBe(true);
    expect(isDriveLeaf({ kind: "command", id: "cmd", commandId: "score" })).toBe(false);
  });
});

describe("migrateSetlistTree", () => {
  it("maps legacy path/auto leaves losslessly and preserves IDs, order, nesting, and dangling refs", () => {
    const legacy = {
      kind: "group", id: "root", type: "sequential", children: [
        { kind: "path", id: "p1", pathId: "missing-path" },
        { kind: "group", id: "nested", type: "deadline", children: [
          { kind: "auto", id: "a1", autoId: "missing-auto" },
          { kind: "wait", id: "w1", seconds: 0.5 },
        ] },
      ],
    };
    const migrated = migrateSetlistTree(legacy);
    expect(migrated.issues).toEqual([]);
    expect(migrated.root).toEqual({
      kind: "group", id: "root", type: "sequence", children: [
        { kind: "composer", id: "p1", composerId: "missing-path" },
        { kind: "group", id: "nested", type: "deadline", children: [
          { kind: "setlist", id: "a1", setlistId: "missing-auto" },
          { kind: "wait", id: "w1", seconds: 0.5 },
        ] },
      ],
    });
  });

  it("loads a stored conductor step as a command step with the same ID, position, and reference", () => {
    const stored = {
      kind: "group", id: "root", type: "sequence", children: [
        { kind: "composer", id: "p1", composerId: "route" },
        { kind: "conductor", id: "c1", conductorId: "fsm-top" },
        { kind: "group", id: "together", type: "parallel", children: [
          { kind: "wait", id: "w1", seconds: 1 },
          { kind: "conductor", id: "c2", conductorId: "fsm-nested" },
        ] },
        { kind: "command", id: "k1", commandId: "score" },
      ],
    };
    const migrated = migrateSetlistTree(stored);
    expect(migrated.issues).toEqual([]);
    expect(migrated.root).toEqual({
      kind: "group", id: "root", type: "sequence", children: [
        { kind: "composer", id: "p1", composerId: "route" },
        { kind: "command", id: "c1", commandId: "fsm-top" },
        { kind: "group", id: "together", type: "parallel", children: [
          { kind: "wait", id: "w1", seconds: 1 },
          { kind: "command", id: "c2", commandId: "fsm-nested" },
        ] },
        { kind: "command", id: "k1", commandId: "score" },
      ],
    });
    expect(migrateSetlistTree(migrated.root)).toEqual(migrated);
  });

  it("rejects a stored conductor step without a string reference", () => {
    const result = migrateSetlistTree({ kind: "group", id: "root", type: "sequence", children: [
      { kind: "conductor", id: "c1" },
    ] });
    expect(result.root).toBeNull();
    expect(result.issues[0]).toMatchObject({ code: "invalid_node", path: "$.children[0]" });
  });

  it("is idempotent for current trees and never reads inherited properties", () => {
    const current: SetlistNode = {
      kind: "group", id: "root", type: "sequence", children: [composer("route", "leaf")],
    };
    const once = migrateSetlistTree(current);
    const twice = migrateSetlistTree(once.root);
    expect(twice).toEqual(once);

    const inherited = Object.create({ kind: "wait", id: "prototype-id", seconds: 1 });
    const rejected = migrateSetlistTree(inherited);
    expect(rejected.root).toBeNull();
    expect(rejected.issues[0]?.code).toBe("invalid_node");
  });

  it("fails with bounded diagnostics at the depth and node limits without recursive overflow", () => {
    let deep: unknown = { kind: "wait", id: "leaf", seconds: 0 };
    for (let i = 0; i <= MAX_SETLIST_TREE_DEPTH; i++) {
      deep = { kind: "group", id: `g-${i}`, type: "sequence", children: [deep] };
    }
    const depthResult = migrateSetlistTree(deep);
    expect(depthResult.root).toBeNull();
    expect(depthResult.issues).toHaveLength(1);
    expect(depthResult.issues[0]?.code).toBe("depth_limit");

    const wide = {
      kind: "group", id: "wide", type: "sequence",
      children: Array.from({ length: MAX_SETLIST_TREE_NODES }, (_, i) =>
        ({ kind: "wait", id: `w-${i}`, seconds: 0 })),
    };
    const nodeResult = migrateSetlistTree(wide);
    expect(nodeResult.root).toBeNull();
    expect(nodeResult.issues).toHaveLength(1);
    expect(nodeResult.issues[0]?.code).toBe("node_limit");
  });
});
