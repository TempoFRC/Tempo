import { innerNodes, isGroup, type AutoNode } from "./tree";

export interface AutoLookup { autoRoot(autoId: string): AutoNode | undefined; }
export type LinearStep = { kind: "path"; pathId: string } | { kind: "wait"; seconds: number };

export function isLinearAuto(root: AutoNode, look: AutoLookup, seen: Set<string> = new Set()): boolean {
  if (!isGroup(root) || root.type !== "sequential") return false;
  return root.children.every((c) => linearOk(c, look, seen));
}
function linearOk(n: AutoNode, look: AutoLookup, seen: Set<string>): boolean {
  if (n.kind === "path" || n.kind === "wait") return true;
  if (n.kind === "command" && !n.name.trim()) return true;
  if (n.kind === "auto") {
    if (seen.has(n.autoId)) return false;               // cycle = not linear
    const r = look.autoRoot(n.autoId);
    return !!r && isLinearAuto(r, look, new Set(seen).add(n.autoId));
  }
  if (n.kind === "group" && n.type === "sequential") return n.children.every((c) => linearOk(c, look, seen));
  return false;                                         // command / concurrent group
}

export function flattenLinear(root: AutoNode, look: AutoLookup, seen: Set<string> = new Set()): LinearStep[] {
  const out: LinearStep[] = [];
  if (!isGroup(root) || root.type !== "sequential") return out;
  for (const c of root.children) {
    if (c.kind === "path") out.push({ kind: "path", pathId: c.pathId });
    else if (c.kind === "wait") out.push({ kind: "wait", seconds: c.seconds });
    else if (c.kind === "command" && !c.name.trim()) continue;
    else if (c.kind === "auto" && !seen.has(c.autoId)) {
      const r = look.autoRoot(c.autoId);
      if (r) out.push(...flattenLinear(r, look, new Set(seen).add(c.autoId)));
    } else if (c.kind === "group" && c.type === "sequential") {
      out.push(...flattenLinear(c, look, seen));
    }
  }
  return out;
}

/** would selecting `candidate` as an auto-leaf inside `host` create a reference cycle? */
export function referenceCycle(hostAutoId: string, candidateAutoId: string, look: AutoLookup): boolean {
  if (candidateAutoId === hostAutoId) return true;
  // does `candidate` already (transitively) reference `host`?
  const stack = [candidateAutoId];
  const visited = new Set<string>();
  while (stack.length) {
    const cur = stack.pop()!;
    if (cur === hostAutoId) return true;
    if (visited.has(cur)) continue;
    visited.add(cur);
    const r = look.autoRoot(cur);
    if (r) collectAutoRefs(r, stack);
  }
  return false;
}
function collectAutoRefs(n: AutoNode, into: string[]): void {
  if (n.kind === "auto") into.push(n.autoId);
  else for (const c of innerNodes(n)) collectAutoRefs(c, into);
}
