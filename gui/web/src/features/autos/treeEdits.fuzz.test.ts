// Random sequences of the auto editor's tree edits, as the outline, the step
// canvas and the keyboard make them, with undo and redo between. Checks that
// no edit loses a step, makes two steps with one id, or leaves a Check side
// that is not a step or a sequence group.
import { beforeEach, expect, it } from "vitest";
import { useAutoEditorStore } from "./autoEditorStore";
import { useProjectStore } from "../../workspace/projectStore";
import { innerNodes, type SetlistNode } from "./tree";
import type { StepSlot } from "./stepSlots";

let seed = 1;
const rand = () => { seed = (seed * 1103515245 + 12345) & 0x7fffffff; return seed / 0x7fffffff; };
const pick = <T,>(items: readonly T[]): T => items[Math.floor(rand() * items.length)];

function all(node: SetlistNode): SetlistNode[] { return [node, ...innerNodes(node).flatMap(all)]; }
function leaves(node: SetlistNode): string[] { return all(node).filter((n) => n.kind !== "group" && n.kind !== "check").map((n) => n.id); }

function problems(root: SetlistNode): string[] {
  const out: string[] = [];
  const ids = all(root).map((n) => n.id);
  const dup = ids.filter((id, i) => ids.indexOf(id) !== i);
  if (dup.length) out.push(`duplicate ids ${dup}`);
  for (const node of all(root)) {
    if (node.kind !== "check") continue;
    for (const side of [node.yes, node.no]) {
      if (side == null) continue;
      if (side.kind === "group" && side.type !== "sequence") out.push(`check ${node.id} side is a ${side.type} group`);
      // a side's type rules these out; the edits are checked against what they store.
      const kind: string = side.kind;
      if (kind === "check" || kind === "wait") out.push(`check ${node.id} side is a bare ${kind}`);
    }
  }
  return out;
}

function sideGroups(root: SetlistNode): Set<string> {
  const out = new Set<string>();
  for (const node of all(root)) if (node.kind === "check") for (const side of [node.yes, node.no]) if (side?.kind === "group") out.add(side.id);
  return out;
}

function slots(root: SetlistNode): StepSlot[] {
  const out: StepSlot[] = [];
  const sides = sideGroups(root);
  for (const node of all(root)) {
    if (node.kind === "group" && !sides.has(node.id)) for (let i = 0; i <= node.children.length; i++) out.push({ kind: "group", groupId: node.id, index: i });
    if (node.kind === "check") for (const lane of ["yes", "no"] as const) {
      const side = node[lane];
      const n = side == null ? 0 : side.kind === "group" ? side.children.length : 1;
      for (let i = 0; i <= n; i++) out.push({ kind: "lane", checkId: node.id, lane, index: i });
    }
  }
  return out;
}

let n = 0;
const fresh = (): SetlistNode => {
  const id = `n${n++}`;
  const kind = pick(["command", "wait", "group-seq", "group-par", "group-dl", "check", "composer"]);
  if (kind === "command") return { kind: "command", id, commandId: "cmd" };
  if (kind === "composer") return { kind: "composer", id, composerId: "p" };
  if (kind === "wait") return { kind: "wait", id, seconds: 1 };
  if (kind === "check") return { kind: "check", id, condition: { kind: "matchTime", seconds: 3 }, yes: null, no: null };
  return { kind: "group", id, type: kind === "group-seq" ? "sequence" : kind === "group-par" ? "parallel" : "deadline", children: [] };
};

beforeEach(() => {
  localStorage.clear();
  useProjectStore.setState(useProjectStore.getInitialState(), true);
  useAutoEditorStore.setState(useAutoEditorStore.getInitialState(), true);
});

it("the outline, step canvas and keyboard edits keep every step, unique ids and sequence Check sides", () => {
  const failures: string[] = [];
  for (let run = 0; run < 300; run++) {
    seed = run + 1;
    useAutoEditorStore.setState(useAutoEditorStore.getInitialState(), true);
    const auto = useProjectStore.getState().newAuto(`A${run}`);
    const store = () => useAutoEditorStore.getState();
    store().loadAuto(auto.id);
    const log: string[] = [];
    for (let step = 0; step < 40; step++) {
      const root = store().auto!.root;
      const sides = sideGroups(root);
      const nodes = all(root).filter((node) => node.id !== root.id && !sides.has(node.id));
      const before = leaves(root).sort().join(",");
      const op = pick(["place", "place", "insert", "move", "move", "alt", "dup", "del", "undo", "redo"]);
      let moving = false;
      if (op === "place") { const s = pick(slots(root)); const node = fresh(); store().placeStep(node, s); log.push(`place ${JSON.stringify(node)} ${JSON.stringify(s)}`); }
      else if (op === "insert") { const anchor = nodes.length ? pick(nodes).id : null; const node = fresh(); store().insertStep(node, anchor); log.push(`insert ${JSON.stringify(node)} after ${anchor}`); }
      else if (!nodes.length) continue;
      else if (op === "move") { const id = pick(nodes).id; const s = pick(slots(root)); store().moveStep(id, s); moving = true; log.push(`move ${id} ${JSON.stringify(s)}`); }
      else if (op === "alt") { const id = pick(nodes).id; const d = pick([-1, 1] as const); store().move(id, d); moving = true; log.push(`alt ${id} ${d}`); }
      else if (op === "dup") { const id = pick(nodes).id; store().duplicateStep(id); log.push(`dup ${id}`); }
      else if (op === "del") { const id = pick(nodes).id; store().removeNodeAt(id); log.push(`del ${id}`); }
      else if (op === "undo") { store().undo(); log.push("undo"); }
      else if (op === "redo") { store().redo(); log.push("redo"); }
      const after = store().auto!.root;
      const issues = problems(after);
      if (moving && leaves(after).sort().join(",") !== before) issues.push(`leaves changed: ${before} -> ${leaves(after).sort().join(",")}`);
      if (issues.length) { failures.push(`run ${run}: ${issues.join("; ")}\n  ${log.slice(-6).join("\n  ")}\n  tree ${JSON.stringify(after)}`); break; }
    }
  }
  expect(failures.slice(0, 5)).toEqual([]);
});
