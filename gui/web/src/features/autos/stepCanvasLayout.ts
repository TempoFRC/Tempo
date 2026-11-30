// the step canvas's layout: where every step, group box and connector of an
// auto sits. Steps are nodes on a free canvas and curved connectors join them
// in the order the auto runs them; only the connectors say what runs next,
// whatever the nodes' positions. Each node starts where the step graph puts it
// (stepGraph.ts) and stands off that place by the offset stored under its key
// (AutoProject.stepLayout), editor data that never reaches generated code. A
// step added, removed or moved to another place in the order reflows the
// steps around it, and every offset goes with its node.
//
// Each connector carries the slot a step dropped or added on it takes
// (stepSlots.ts). A group's box wraps its members wherever they stand.
import { layoutStepGraph, GAP_X, type GraphNode, type LayoutOptions } from "./stepGraph";
import { sideSteps, type CheckLane, type CheckNode, type GroupNode, type SetlistNode } from "./tree";
import type { StepSlot } from "./stepSlots";

/** how far a node stands from the step graph's place for it, CSS px, by node key. */
export type StepLayout = Readonly<Record<string, { readonly x: number; readonly y: number }>>;

export interface Point { x: number; y: number }
export interface Rect { x: number; y: number; w: number; h: number }

export interface CanvasBox extends Rect { id: string; node: GroupNode; label: string; dimmed: boolean }
export interface CanvasEdge {
  key: string;
  d: string;
  dimmed: boolean;
  /** where a step added or dropped on this connector goes; null where none can. */
  slot: StepSlot | null;
  /** the point halfway along it, where its add button sits. */
  mid: Point;
  /** points along it, for finding the connector under a pointer. */
  samples: Point[];
}
export interface CanvasLabel { text: "yes" | "no"; x: number; y: number; dimmed: boolean }

export interface StepCanvasLayout {
  nodes: GraphNode[];
  boxes: CanvasBox[];
  edges: CanvasEdge[];
  labels: CanvasLabel[];
  /** the add button after the last step: its place, and where it adds. */
  end: Rect & { slot: StepSlot };
  /** what everything covers, label room included. */
  bounds: Rect;
  /** whether any node stands off the step graph's place for it. */
  pinned: boolean;
}

const BOX_PAD_X = 16, BOX_PAD_TOP = 28, BOX_PAD_BOTTOM = 20;
const END_SIZE = 24;

/** an S curve from `a` to `b`, level at both ends, bowing out further the further back it runs. */
export function connector(a: Point, b: Point): { d: string; mid: Point; samples: Point[] } {
  const reach = Math.max(GAP_X, Math.abs(b.x - a.x) / 2, b.x < a.x ? 60 : 0);
  const c1 = { x: a.x + reach, y: a.y }, c2 = { x: b.x - reach, y: b.y };
  const at = (t: number): Point => {
    const u = 1 - t;
    return {
      x: u * u * u * a.x + 3 * u * u * t * c1.x + 3 * u * t * t * c2.x + t * t * t * b.x,
      y: u * u * u * a.y + 3 * u * u * t * c1.y + 3 * u * t * t * c2.y + t * t * t * b.y,
    };
  };
  const samples = Array.from({ length: 17 }, (_, i) => at(i / 16));
  return { d: `M${a.x} ${a.y} C ${c1.x} ${c1.y}, ${c2.x} ${c2.y}, ${b.x} ${b.y}`, mid: at(0.5), samples };
}

/** the keys the canvas stores offsets under: steps, empty group and side places, and Start. */
export function layoutKeys(root: SetlistNode): Set<string> {
  const keys = new Set<string>(["start"]);
  const visit = (node: SetlistNode) => {
    keys.add(node.id);
    if (node.kind === "group") {
      keys.add(`${node.id}:empty`);
      node.children.forEach(visit);
    }
    if (node.kind === "check") {
      keys.add(`${node.id}:yes`); keys.add(`${node.id}:no`);
      [...sideSteps(node.yes), ...sideSteps(node.no)].forEach(visit);
    }
  };
  visit(root);
  return keys;
}

/** `layout` without the offsets of steps `root` no longer has, or of none; undefined when none is left. */
export function prunedLayout(layout: StepLayout | undefined, root: SetlistNode): StepLayout | undefined {
  if (!layout) return undefined;
  const keys = layoutKeys(root);
  const kept = Object.entries(layout).filter(([key, at]) => keys.has(key) && Number.isFinite(at?.x) && Number.isFinite(at?.y)
    && (at.x !== 0 || at.y !== 0));
  return kept.length > 0 ? Object.fromEntries(kept) : undefined;
}

/** a stored layout read back: finite offsets under bounded keys, or undefined. */
export function readStepLayout(raw: unknown): StepLayout | undefined {
  if (raw == null || typeof raw !== "object" || Array.isArray(raw)) return undefined;
  const entries = Object.entries(raw as Record<string, unknown>).slice(0, 4096).flatMap(([key, value]) => {
    if (key.length > 300 || value == null || typeof value !== "object") return [];
    const { x, y } = value as { x?: unknown; y?: unknown };
    return typeof x === "number" && typeof y === "number" && Number.isFinite(x) && Number.isFinite(y) ? [[key, { x, y }] as const] : [];
  });
  return entries.length > 0 ? Object.fromEntries(entries) : undefined;
}

/**
 * the layout of `root` with the offsets `stored`. A box leaves out the
 * members whose keys are in `loose`, a step being dragged, unless it holds
 * nothing else, so the box stays put while one of its steps is dragged off.
 */
export function layoutStepCanvas(root: SetlistNode, options: LayoutOptions, stored?: StepLayout,
  loose: ReadonlySet<string> = new Set()): StepCanvasLayout {
  const graph = layoutStepGraph(root, options);
  const offset = (key: string) => {
    const own = stored?.[key];
    return own && (own.x !== 0 || own.y !== 0) ? own : null;
  };
  const pinned = graph.nodes.some((node) => offset(node.id) != null);
  const nodes: GraphNode[] = graph.nodes.map((node) => {
    const by = offset(node.id);
    return by ? { ...node, x: node.x + by.x, y: node.y + by.y } : node;
  });
  const byId = new Map(nodes.map((node) => [node.id, node]));

  const boxes: CanvasBox[] = [];
  const boxById = new Map<string, CanvasBox>();
  const labelOf = new Map(graph.boxes.map((box) => [box.id, box.label]));
  const dimOf = new Map(graph.boxes.map((box) => [box.id, box.dimmed]));
  // the rect a step takes: its box for a group, else its node.
  const rectOf = (node: SetlistNode): Rect | null => {
    if (node.kind === "group") return boxOf(node);
    return byId.get(node.id) ?? null;
  };
  const union = (rects: Rect[]): Rect => {
    const x = Math.min(...rects.map((r) => r.x)), y = Math.min(...rects.map((r) => r.y));
    const right = Math.max(...rects.map((r) => r.x + r.w)), bottom = Math.max(...rects.map((r) => r.y + r.h));
    return { x, y, w: right - x, h: bottom - y };
  };
  const checkRect = (node: CheckNode): Rect => union([byId.get(node.id)!, ...(["yes", "no"] as const).flatMap((lane) => {
    const steps = sideSteps(node[lane]);
    return steps.length > 0 ? steps.map(rectOf).filter((r): r is Rect => r != null) : [byId.get(`${node.id}:${lane}`)!].filter(Boolean);
  })]);
  const boxOf = (node: GroupNode): CanvasBox => {
    const known = boxById.get(node.id);
    if (known) return known;
    const held = node.children.filter((child) => !loose.has(child.id));
    const members = held.length > 0 ? held : node.children;
    const inner = members.length > 0
      ? members.map((child) => child.kind === "check" ? checkRect(child) : rectOf(child)).filter((r): r is Rect => r != null)
      : [byId.get(`${node.id}:empty`)].filter((r): r is GraphNode => r != null);
    const content = inner.length > 0 ? union(inner) : { x: 0, y: 0, w: 0, h: 0 };
    const box: CanvasBox = {
      id: node.id, node, label: labelOf.get(node.id) ?? options.groupLabel(node), dimmed: dimOf.get(node.id) ?? false,
      x: content.x - BOX_PAD_X, y: content.y - BOX_PAD_TOP, w: content.w + BOX_PAD_X * 2, h: content.h + BOX_PAD_TOP + BOX_PAD_BOTTOM,
    };
    boxById.set(node.id, box);
    boxes.push(box);
    return box;
  };

  const edges: CanvasEdge[] = [];
  const labels: CanvasLabel[] = [];
  const left = (r: Rect): Point => ({ x: r.x, y: r.y + r.h / 2 });
  const right = (r: Rect): Point => ({ x: r.x + r.w, y: r.y + r.h / 2 });
  const link = (key: string, from: Point, to: Point, slot: StepSlot | null, dimmed: boolean) => {
    const curve = connector(from, to);
    edges.push({ key, d: curve.d, mid: curve.mid, samples: curve.samples, slot, dimmed });
  };
  /** the points a step's run leaves from: its right edge, or the end of each of a Check's sides. */
  const exits = (node: SetlistNode, dimmed: boolean): { at: Point; dimmed: boolean }[] => {
    if (node.kind !== "check") {
      const rect = rectOf(node);
      return rect ? [{ at: right(rect), dimmed }] : [];
    }
    const preview = options.branch(node.id);
    return (["yes", "no"] as const).flatMap((lane) => {
      const steps = sideSteps(node[lane]);
      const off = dimmed || preview !== lane;
      const last = steps.at(-1);
      if (last) return exits(last, off);
      const empty = byId.get(`${node.id}:${lane}`);
      return empty ? [{ at: right(empty), dimmed: off }] : [];
    });
  };
  /** joins steps that run one after another, and the steps inside each. */
  const chain = (steps: readonly SetlistNode[], slot: (index: number) => StepSlot, dimmed: boolean,
    entry: { at: Point; key: string } | null, exit: { at: Point; key: string } | null) => {
    steps.forEach((step, index) => {
      const into = rectOf(step);
      if (!into) return;
      if (index === 0 && entry) link(`${entry.key}>${step.id}`, entry.at, left(into), slot(0), dimmed);
      if (index > 0) {
        for (const [n, from] of exits(steps[index - 1], dimmed).entries()) {
          link(`${steps[index - 1].id}>${step.id}:${n}`, from.at, left(into), slot(index), from.dimmed);
        }
      }
      inside(step, dimmed);
    });
    const last = steps.at(-1);
    if (exit) {
      if (last) for (const [n, from] of exits(last, dimmed).entries()) link(`${last.id}>${exit.key}:${n}`, from.at, exit.at, slot(steps.length), from.dimmed);
      else if (entry) link(`${entry.key}>${exit.key}`, entry.at, exit.at, slot(0), dimmed);
    }
  };
  const inside = (node: SetlistNode, dimmed: boolean) => {
    if (node.kind === "group") {
      const box = boxOf(node);
      if (node.type === "sequence") chain(node.children, (index) => ({ kind: "group", groupId: node.id, index }), box.dimmed, null, null);
      else node.children.forEach((child) => inside(child, box.dimmed));
      return;
    }
    if (node.kind !== "check") return;
    const head = byId.get(node.id);
    if (!head) return;
    const preview = options.branch(node.id);
    for (const lane of ["yes", "no"] as CheckLane[]) {
      const off = dimmed || preview !== lane;
      const steps = sideSteps(node[lane]);
      const first = steps[0] ? rectOf(steps[0]) : byId.get(`${node.id}:${lane}`);
      if (!first) continue;
      const from = right(head), to = left(first);
      // each side names itself over its first step, or under it for No, clear of the curve.
      labels.push({ text: lane, x: from.x + 2, y: lane === "yes" ? first.y - 4 : first.y + first.h + 12, dimmed: off });
      if (steps.length === 0) {
        link(`${node.id}>${lane}`, from, to, { kind: "lane", checkId: node.id, lane, index: 0 }, off);
        continue;
      }
      chain(steps, (index) => ({ kind: "lane", checkId: node.id, lane, index }), off, { at: from, key: `${node.id}:${lane}` }, null);
    }
  };

  const top = root.kind === "group" && root.type === "sequence" ? root.children : [root];
  const start = byId.get("start")!;
  // the add button follows the auto's last step, level with where its run ends.
  const ends = top.length > 0 ? exits(top.at(-1)!, false) : [{ at: right(start), dimmed: false }];
  const endAt: Point = { x: Math.max(...ends.map((e) => e.at.x)) + GAP_X, y: ends.reduce((sum, e) => sum + e.at.y, 0) / ends.length - END_SIZE / 2 };
  const end = { x: endAt.x, y: endAt.y, w: END_SIZE, h: END_SIZE, slot: { kind: "group", groupId: root.id, index: top.length } as StepSlot };
  const rootSlot = (index: number): StepSlot => ({ kind: "group", groupId: root.id, index });
  chain(top, rootSlot, false, { at: right(start), key: "start" }, { at: left(end), key: "end" });

  const all: Rect[] = [...nodes, ...boxes, end, ...labels.map((label) => ({ x: label.x, y: label.y - 12, w: 24, h: 14 }))];
  return { nodes, boxes: boxes.sort((a, b) => b.w * b.h - a.w * a.h), edges, labels, end, bounds: union(all), pinned };
}

/** the node keys a drag of step `id` carries: the step's node, or every node inside a group. */
export function draggedKeys(root: SetlistNode, id: string): string[] {
  const keys: string[] = [];
  const visit = (node: SetlistNode) => {
    keys.push(node.id);
    if (node.kind === "group") { if (node.children.length === 0) keys.push(`${node.id}:empty`); node.children.forEach(visit); }
    if (node.kind === "check") {
      for (const lane of ["yes", "no"] as const) {
        const steps = sideSteps(node[lane]);
        if (steps.length === 0) keys.push(`${node.id}:${lane}`);
        steps.forEach(visit);
      }
    }
  };
  const find = (node: SetlistNode): boolean => {
    if (node.id === id) { visit(node); return true; }
    if (node.kind === "group") return node.children.some(find);
    if (node.kind === "check") return [...sideSteps(node.yes), ...sideSteps(node.no)].some(find);
    return false;
  };
  if (id === "start") return ["start"];
  find(root);
  return keys;
}

/** the distance from `point` to the nearest sample of `edge`. */
export function distanceTo(edge: CanvasEdge, point: Point): number {
  let best = Infinity;
  for (let i = 1; i < edge.samples.length; i++) {
    const a = edge.samples[i - 1], b = edge.samples[i];
    const dx = b.x - a.x, dy = b.y - a.y;
    const length = dx * dx + dy * dy;
    const t = length > 0 ? Math.max(0, Math.min(1, ((point.x - a.x) * dx + (point.y - a.y) * dy) / length)) : 0;
    best = Math.min(best, Math.hypot(point.x - (a.x + t * dx), point.y - (a.y + t * dy)));
  }
  return best;
}
