// a drive-to step linked to a saved waypoint: the step keeps the waypoint's
// position and heading as its own, and follows the waypoint when it moves.
// These read and rewrite the links of a whole Setlist tree.
import type { CheckSide, SetlistNode, ToNode } from "./tree";

/** a saved waypoint's place, which a linked step takes whole. */
export interface LinkedPose { id: string; x: number; y: number; headingRad: number }

/** `step` on the saved waypoint `pose`: its position and its heading. */
export function linkedTo(step: ToNode, pose: LinkedPose): ToNode {
  const { code: _code, ...rest } = step;
  return { ...rest, x: pose.x, y: pose.y, headingRad: pose.headingRad, poseId: pose.id };
}

/** `step` with no saved waypoint: a free position where it last was. */
export function unlinked(step: ToNode): ToNode {
  const { poseId: _poseId, ...rest } = step;
  return rest;
}

/** `root` with `change` applied to every drive-to step; a tree it changes nothing in comes back as the same object. */
function mapToSteps<T extends SetlistNode>(root: T, change: (step: ToNode) => ToNode): T {
  if (root.kind === "to") return change(root) as T;
  if (root.kind === "group") {
    const children = root.children.map((child) => mapToSteps(child, change));
    return children.every((child, index) => child === root.children[index]) ? root : { ...root, children };
  }
  if (root.kind === "check") {
    const side = (step: CheckSide | null) => step && mapToSteps(step, change);
    const yes = side(root.yes), no = side(root.no);
    return yes === root.yes && no === root.no ? root : { ...root, yes, no };
  }
  return root;
}

/** `root` with every step linked to `pose` moved onto it. */
export function followToPose<T extends SetlistNode>(root: T, pose: LinkedPose): T {
  return mapToSteps(root, (step) => step.poseId !== pose.id
    || (step.x === pose.x && step.y === pose.y && step.headingRad === pose.headingRad) ? step : linkedTo(step, pose));
}

/** `root` with every link to `poseId` cleared: those steps keep their position and heading. */
export function detachToPose<T extends SetlistNode>(root: T, poseId: string): T {
  return mapToSteps(root, (step) => step.poseId === poseId ? unlinked(step) : step);
}

/** `root` with the steps `stepIds` that have no saved waypoint linked to `pose` again. */
export function relinkToPose<T extends SetlistNode>(root: T, stepIds: readonly string[], pose: LinkedPose): T {
  return mapToSteps(root, (step) => stepIds.includes(step.id) && !step.poseId ? linkedTo(step, pose) : step);
}

/** the drive-to steps of `root` that are linked to a saved waypoint, in step order. */
export function linkedToSteps(root: SetlistNode): ToNode[] {
  if (root.kind === "to") return root.poseId ? [root] : [];
  if (root.kind === "group") return root.children.flatMap(linkedToSteps);
  if (root.kind === "check") return [root.yes, root.no].flatMap((side) => side ? linkedToSteps(side) : []);
  return [];
}

/** how many drive-to steps of `root` are linked to `poseId`. */
export function toPoseUses(root: SetlistNode, poseId: string): number {
  return linkedToSteps(root).filter((step) => step.poseId === poseId).length;
}
