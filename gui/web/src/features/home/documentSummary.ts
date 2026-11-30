import { durationOf } from "../autos/timelineLanes";
import { innerNodes, type SetlistNode } from "../autos/tree";
import type { AutoProject } from "../../workspace/projectStore";
import type { FieldThumbRoute } from "./FieldThumb";

/** a duration as cards and the quick switch show it: "5.8 s". */
export const formatDuration = (seconds: number): string => `${seconds.toFixed(1)} s`;

export const countOf = (n: number, noun: string) => `${n} ${noun}${n === 1 ? "" : "s"}`;

/** a path's planned length, once its plan is in. */
export function pathDuration(routes: readonly FieldThumbRoute[] | undefined): number | undefined {
  const duration = routes?.[0]?.duration;
  return typeof duration === "number" ? duration : undefined;
}

/**
 * an auto's length from its steps, as the auto timeline adds them up, once
 * every path it drives has a plan. Connecting drives between paths are not
 * planned outside the auto editor and add nothing; a command without an
 * estimate adds nothing, as on the timeline.
 */
export function autoDuration(auto: AutoProject, routes: readonly FieldThumbRoute[] | undefined,
  autos: Readonly<Record<string, AutoProject>>): number | undefined {
  const byPath = new Map<string, number>();
  for (const route of routes ?? []) {
    if (typeof route.duration !== "number") return undefined;
    if (route.pathId && !byPath.has(route.pathId)) byPath.set(route.pathId, route.duration);
  }
  const total = durationOf(auto.root, { pathDuration: (id) => byPath.get(id), autoRoot: (id) => autos[id]?.root });
  return total > 0 ? total : undefined;
}

/** the steps an auto shows at its top level. */
export const topSteps = (auto: AutoProject): number => auto.root.kind === "group" ? auto.root.children.length : 0;

/** every Check in an auto, at any depth. */
export function checkCount(node: SetlistNode): number {
  const inner = node.kind === "group" || node.kind === "check" ? innerNodes(node) : [];
  return (node.kind === "check" ? 1 : 0) + inner.reduce((n, child) => n + checkCount(child), 0);
}

/** "6 steps · 1 check", or "5 steps" with no checks. */
export function autoMeta(auto: AutoProject): string {
  const checks = checkCount(auto.root);
  return checks > 0 ? `${countOf(topSteps(auto), "step")} · ${countOf(checks, "check")}` : countOf(topSteps(auto), "step");
}
