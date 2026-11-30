// places a step can go in an auto's tree: a position in a group's children,
// or a position among the steps of a Check's side. The step canvas offers one
// on every connector and on every group box, and both adding a step and
// moving one go through them, so the tree stays the only order there is.
import {
  findNode, findParent, isGroup, removeNode, setLane, sideOf, sideSteps,
  type CheckLane, type CheckNode, type SetlistNode,
} from "./tree";

export type StepSlot =
  | { kind: "group"; groupId: string; index: number }
  | { kind: "lane"; checkId: string; lane: CheckLane; index: number };

function mapGroupChildren(root: SetlistNode, groupId: string, change: (children: SetlistNode[]) => SetlistNode[]): SetlistNode {
  if (root.kind === "group") {
    if (root.id === groupId) return { ...root, children: change(root.children) };
    return { ...root, children: root.children.map((child) => mapGroupChildren(child, groupId, change)) };
  }
  if (root.kind === "check") {
    const side = (value: CheckNode["yes"]) => value == null ? null : mapGroupChildren(value, groupId, change) as CheckNode["yes"];
    return { ...root, yes: side(root.yes), no: side(root.no) };
  }
  return root;
}

/** `root` with `node` at `slot`; `root` itself when the slot's group or Check is not in it. */
export function insertAtSlot(root: SetlistNode, node: SetlistNode, slot: StepSlot): SetlistNode {
  if (slot.kind === "group") {
    const group = findNode(root, slot.groupId);
    if (!group || !isGroup(group)) return root;
    return mapGroupChildren(root, slot.groupId, (children) => {
      const next = children.slice();
      next.splice(Math.max(0, Math.min(slot.index, next.length)), 0, node);
      return next;
    });
  }
  const check = findNode(root, slot.checkId);
  if (check?.kind !== "check") return root;
  const side = check[slot.lane];
  const steps = sideSteps(side);
  steps.splice(Math.max(0, Math.min(slot.index, steps.length)), 0, node);
  // a side that is already a group keeps its id, so its own place on the canvas stays.
  return setLane(root, check.id, slot.lane, sideOf(steps, side?.kind === "group" ? side.id : undefined));
}

/** where step `id` sits now, as a slot; null for the root or a step not in `root`. */
export function slotOf(root: SetlistNode, id: string): StepSlot | null {
  const parent = findParent(root, id);
  if (!parent) return null;
  if (parent.kind === "check") return { kind: "lane", checkId: parent.id, lane: parent.yes?.id === id ? "yes" : "no", index: 0 };
  if (!isGroup(parent)) return null;
  const holder = findParent(root, parent.id);
  const index = parent.children.findIndex((child) => child.id === id);
  // a step in a Check side's group sits on that side.
  if (holder?.kind === "check") {
    return { kind: "lane", checkId: holder.id, lane: holder.yes?.id === parent.id ? "yes" : "no", index };
  }
  return { kind: "group", groupId: parent.id, index };
}

function sameSlot(a: StepSlot, b: StepSlot): boolean {
  return a.kind === "group" && b.kind === "group" ? a.groupId === b.groupId && a.index === b.index
    : a.kind === "lane" && b.kind === "lane" ? a.checkId === b.checkId && a.lane === b.lane && a.index === b.index : false;
}

/**
 * `root` with step `id` taken from where it is and put at `slot`, the slot
 * read in `root` as it is before the move. A move into the step itself, or
 * into a step inside it, leaves `root` as it is.
 */
export function moveToSlot(root: SetlistNode, id: string, slot: StepSlot): SetlistNode {
  const node = findNode(root, id);
  const from = slotOf(root, id);
  if (!node || !from) return root;
  const target = slot.kind === "group" ? slot.groupId : slot.checkId;
  if (findNode(node, target)) return root;
  // a slot after the step in its own list counts one place less once the step is out of it.
  const sameList = from.kind === slot.kind && (from.kind === "group"
    ? slot.kind === "group" && from.groupId === slot.groupId
    : slot.kind === "lane" && from.checkId === slot.checkId && from.lane === slot.lane);
  const index = sameList && slot.index > from.index ? slot.index - 1 : slot.index;
  const placed = { ...slot, index };
  if (sameList && sameSlot(from, placed)) return root;
  const without = removeFrom(root, id, from);
  return insertAtSlot(without, node, placed);
}

/** `root` without step `id`; a Check side left with one step that runs alone becomes that step. */
function removeFrom(root: SetlistNode, id: string, from: StepSlot): SetlistNode {
  if (from.kind === "group") return removeNode(root, id);
  const check = findNode(root, from.checkId) as CheckNode;
  const side = check[from.lane];
  const steps = sideSteps(side).filter((step) => step.id !== id);
  return setLane(root, check.id, from.lane, sideOf(steps, side?.kind === "group" ? side.id : undefined));
}
