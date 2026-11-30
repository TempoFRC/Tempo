// the step graph's layout: where each step, group box, edge and label of an
// auto sits in the Steps section. A sequence runs left to right on one center
// line, joined by straight edges. A parallel, race or deadline group is a
// dashed box with its members stacked inside; a sequence group nested in one
// is a dashed box with its members in a row. A Check forks: curved edges rise
// to its Yes side and fall to its No side, each a row of its own, and meet
// again after the longer one when a step follows. The auto starts at a Start
// node, and a dashed add button follows its last step.
import { sideSteps, type CheckLane, type CheckNode, type GroupNode, type SetlistNode } from "./tree";

export const NODE_W = 156;
export const NODE_H = 40;
export const START_W = 64;
export const GAP_X = 24;
/** the space between members stacked in a group box. */
export const GAP_Y = 20;
const BOX_PAD_X = 16, BOX_PAD_TOP = 28, BOX_PAD_BOTTOM = 20;
/** how far the Yes row's bottom and the No row's top sit from a Check's center line. */
const FORK_REACH = 19;
const ADD_SIZE = 24;
/** the room a side's Yes or No label takes over or under its row. */
const LABEL_ROOM = 14;
/** the graph's margin inside its surface. */
export const GRAPH_PAD_X = 16, GRAPH_PAD_Y = 12;
/** an empty Check side's placeholder. */
const EMPTY_W = 64;

export interface GraphNode {
  /** the step's id, "start" for the Start node, or `<check id>:<lane>` for an empty side. */
  id: string;
  kind: "start" | "step" | "check" | "empty";
  node?: SetlistNode;
  /** the Check side this node is on, innermost; off the previewed side it dims. */
  dimmed: boolean;
  x: number; y: number; w: number; h: number;
}

export interface GraphBox { id: string; node: GroupNode; label: string; dimmed: boolean; x: number; y: number; w: number; h: number }
export interface GraphEdge { d: string; dimmed: boolean }
export interface GraphLabel { text: "yes" | "no"; x: number; y: number; dimmed: boolean }

export interface StepGraphLayout {
  width: number;
  height: number;
  nodes: GraphNode[];
  boxes: GraphBox[];
  edges: GraphEdge[];
  labels: GraphLabel[];
  /** the add button after the last step, and the step it follows (null for an empty auto). */
  add: { x: number; y: number; size: number; after: SetlistNode | null };
}

export interface LayoutOptions {
  /** the side each Check previews; "yes" where absent. */
  branch: (checkId: string) => CheckLane;
  /** a group box's label, its type's name. */
  groupLabel: (node: GroupNode) => string;
}

interface Out { nodes: GraphNode[]; boxes: GraphBox[]; edges: GraphEdge[]; labels: GraphLabel[] }

/** a measured block: its width, its extent above and below its center line, and how to place it. */
interface Block {
  w: number;
  above: number;
  below: number;
  place: (x: number, cy: number, dimmed: boolean, out: Out) => void;
  /** a Check's two sides: how far each row's center line sits from the block's, and which side previews. */
  fork?: { yesOffset: number; noOffset: number; preview: CheckLane };
}

const line = (x1: number, y1: number, x2: number, y2: number) => `M${x1} ${y1} H${x2}${y2 !== y1 ? ` V${y2}` : ""}`;
/** an S curve from (x1, y1) to (x2, y2), level at both ends. */
const curve = (x1: number, y1: number, x2: number, y2: number) => {
  const mid = (x1 + x2) / 2;
  return `M${x1} ${y1} C ${mid} ${y1}, ${mid} ${y2}, ${x2} ${y2}`;
};

function leaf(id: string, kind: GraphNode["kind"], w: number, node?: SetlistNode): Block {
  return {
    w, above: NODE_H / 2, below: NODE_H / 2,
    place: (x, cy, dimmed, out) => out.nodes.push({ id, kind, node, dimmed, x, y: cy - NODE_H / 2, w, h: NODE_H }),
  };
}

/**
 * blocks in a row on one center line, joined by edges. A Check that a step
 * follows takes a gap more, where its sides curve back to the center line.
 */
function row(blocks: Block[]): Block {
  if (blocks.length === 0) return { w: 0, above: 0, below: 0, place: () => undefined };
  const merges = (index: number) => blocks[index].fork != null && index < blocks.length - 1;
  const w = blocks.reduce((sum, block, index) => sum + block.w + (merges(index) ? GAP_X : 0), 0) + GAP_X * (blocks.length - 1);
  return {
    w,
    above: Math.max(...blocks.map((block) => block.above)),
    below: Math.max(...blocks.map((block) => block.below)),
    // a row that ends on a Check ends forked, so a row around it can merge it.
    fork: blocks.at(-1)!.fork,
    place: (x, cy, dimmed, out) => {
      let at = x;
      blocks.forEach((block, index) => {
        if (index > 0) out.edges.push({ d: line(at - GAP_X, cy, at, cy), dimmed });
        block.place(at, cy, dimmed, out);
        at += block.w;
        const fork = block.fork;
        if (fork && merges(index)) {
          out.edges.push({ d: curve(at, cy - fork.yesOffset, at + GAP_X, cy), dimmed: dimmed || fork.preview !== "yes" });
          out.edges.push({ d: curve(at, cy + fork.noOffset, at + GAP_X, cy), dimmed: dimmed || fork.preview !== "no" });
          at += GAP_X;
        }
        at += GAP_X;
      });
    },
  };
}

/** a block that ends on a Check, with its sides brought back to its center line a gap after it. */
function closed(block: Block): Block {
  const fork = block.fork;
  if (!fork) return block;
  return {
    ...block,
    w: block.w + GAP_X,
    fork: undefined,
    place: (x, cy, dimmed, out) => {
      block.place(x, cy, dimmed, out);
      const end = x + block.w;
      out.edges.push({ d: curve(end, cy - fork.yesOffset, end + GAP_X, cy), dimmed: dimmed || fork.preview !== "yes" });
      out.edges.push({ d: curve(end, cy + fork.noOffset, end + GAP_X, cy), dimmed: dimmed || fork.preview !== "no" });
    },
  };
}

export function layoutStepGraph(root: SetlistNode, options: LayoutOptions): StepGraphLayout {
  const measure = (node: SetlistNode): Block => {
    if (node.kind === "group") return groupBlock(node);
    if (node.kind === "check") return checkBlock(node);
    return leaf(node.id, "step", NODE_W, node);
  };

  const groupBlock = (node: GroupNode): Block => {
    const label = options.groupLabel(node);
    const members = node.children.map(measure);
    if (node.type === "sequence") {
      const inner = closed(row(members.length > 0 ? members : [leaf(`${node.id}:empty`, "empty", EMPTY_W)]));
      const w = inner.w + BOX_PAD_X * 2, h = BOX_PAD_TOP + inner.above + inner.below + BOX_PAD_BOTTOM;
      return {
        w, above: h / 2, below: h / 2,
        place: (x, cy, dimmed, out) => {
          const top = cy - h / 2;
          out.boxes.push({ id: node.id, node, label, dimmed, x, y: top, w, h });
          const innerCy = top + BOX_PAD_TOP + inner.above;
          inner.place(x + BOX_PAD_X, innerCy, dimmed, out);
        },
      };
    }
    const stacked = members.length > 0 ? members.map(closed) : [leaf(`${node.id}:empty`, "empty", EMPTY_W)];
    const innerW = Math.max(...stacked.map((member) => member.w));
    const innerH = stacked.reduce((sum, member) => sum + member.above + member.below, 0) + GAP_Y * (stacked.length - 1);
    const w = innerW + BOX_PAD_X * 2, h = BOX_PAD_TOP + innerH + BOX_PAD_BOTTOM;
    return {
      w, above: h / 2, below: h / 2,
      place: (x, cy, dimmed, out) => {
        const top = cy - h / 2;
        out.boxes.push({ id: node.id, node, label, dimmed, x, y: top, w, h });
        let y = top + BOX_PAD_TOP;
        for (const member of stacked) {
          member.place(x + BOX_PAD_X, y + member.above, dimmed, out);
          y += member.above + member.below + GAP_Y;
        }
      },
    };
  };

  const sideBlock = (check: CheckNode, lane: CheckLane): Block => {
    const steps = sideSteps(check[lane]);
    // a side that ends on a Check of its own closes it before the outer sides meet.
    return steps.length > 0 ? closed(row(steps.map(measure))) : leaf(`${check.id}:${lane}`, "empty", EMPTY_W);
  };

  const checkBlock = (node: CheckNode): Block => {
    const head = leaf(node.id, "check", NODE_W, node);
    const yes = sideBlock(node, "yes"), no = sideBlock(node, "no");
    const sideW = Math.max(yes.w, no.w);
    // the sides' center lines, away from the check's own.
    const yesOffset = FORK_REACH + yes.below, noOffset = FORK_REACH + no.above;
    const w = NODE_W + GAP_X + sideW;
    return {
      w,
      above: Math.max(NODE_H / 2, yesOffset + yes.above + LABEL_ROOM),
      below: Math.max(NODE_H / 2, noOffset + no.below + LABEL_ROOM),
      fork: { yesOffset, noOffset, preview: options.branch(node.id) },
      place: (x, cy, dimmed, out) => {
        head.place(x, cy, dimmed, out);
        const forkX = x + NODE_W, sideX = forkX + GAP_X;
        const preview = options.branch(node.id);
        const yesDim = dimmed || preview !== "yes", noDim = dimmed || preview !== "no";
        out.edges.push({ d: curve(forkX, cy, sideX, cy - yesOffset), dimmed: yesDim });
        out.edges.push({ d: curve(forkX, cy, sideX, cy + noOffset), dimmed: noDim });
        // each side names itself over its row, or under it for No, clear of the curve.
        out.labels.push({ text: "yes", x: forkX + 2, y: cy - yesOffset - yes.above - 4, dimmed: yesDim });
        out.labels.push({ text: "no", x: forkX + 2, y: cy + noOffset + no.below + 12, dimmed: noDim });
        yes.place(sideX, cy - yesOffset, yesDim, out);
        no.place(sideX, cy + noOffset, noDim, out);
        // a side shorter than the other runs on to the check's end.
        if (yes.w < sideW) out.edges.push({ d: line(sideX + yes.w, cy - yesOffset, sideX + sideW, cy - yesOffset), dimmed: yesDim });
        if (no.w < sideW) out.edges.push({ d: line(sideX + no.w, cy + noOffset, sideX + sideW, cy + noOffset), dimmed: noDim });
      },
    };
  };

  const steps = root.kind === "group" && root.type === "sequence" ? root.children : [root];
  // the add button closes the row, so a Check that ends the auto merges into it.
  let addX = 0, addCy = 0;
  const addBlock: Block = { w: ADD_SIZE, above: ADD_SIZE / 2, below: ADD_SIZE / 2, place: (x, cy) => { addX = x; addCy = cy; } };
  const graph = row([leaf("start", "start", START_W), ...steps.map(measure), addBlock]);
  const out: Out = { nodes: [], boxes: [], edges: [], labels: [] };
  graph.place(GRAPH_PAD_X, GRAPH_PAD_Y + graph.above, false, out);
  return {
    width: GRAPH_PAD_X * 2 + graph.w,
    height: GRAPH_PAD_Y * 2 + graph.above + graph.below,
    ...out,
    add: { x: addX, y: addCy - ADD_SIZE / 2, size: ADD_SIZE, after: steps.at(-1) ?? null },
  };
}
