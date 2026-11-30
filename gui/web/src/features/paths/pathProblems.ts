// what the Code tab lists as problems and counts on its tab: the path's issues
// (blocking ones as errors, advice as warnings), the emitter's refusals for
// the export language, the plan's warnings, and a code draft that does not
// parse. Each is listed once, errors first.
import { useMemo } from "react";
import { useMeasurements } from "../../units/useMeasurements";
import type { QuantityText } from "../../units/measurements";
import type { PlanResult } from "../../planner/types";
import type { PathIssue } from "./pathIssues";
import { currentEditorPlanStamp, useEditorStore, type Waypoint } from "./pathEditorStore";
import { biasUse, biasWarningWaypoint, isBiasWarning, validBias } from "./bias";
import { waypointWarning } from "./planWarnings";
import { waypointLabel } from "./pathFormat";

/** what a problem's button does: open the binding or setting at fault, or select the waypoint it is about. */
export type ProblemAction = { kind: "fix"; path: string } | { kind: "show"; waypoint: number };

export interface PathProblem {
  id: string;
  kind: "error" | "warning";
  text: string;
  /** the waypoint the problem is about. */
  waypoint?: number;
  action?: ProblemAction;
}

/** an issue as the problems list reads it: a path issue or one of the emitter's. */
export interface ProblemSource { id: string; message: QuantityText; waypoint?: number; path?: string; soft?: boolean }

/** the waypoint a field path such as "waypoints.2.events.0.name" sits on. */
const pathWaypoint = (path: string | undefined) => {
  const match = /^waypoints\.(\d+)/.exec(path ?? "");
  return match ? Number(match[1]) : undefined;
};

/** a field that names a command or sensor, whose fix is in its binding. */
const BINDING_FIELD = /^(?:commands|sensors)\.|\.(?:events\.\d+\.name|failCase\.command|arriveWith\.command|untilSensor)$/;

function actionFor(source: ProblemSource, waypoint: number | undefined): ProblemAction | undefined {
  if (source.path && BINDING_FIELD.test(source.path)) return { kind: "fix", path: source.path };
  return waypoint != null ? { kind: "show", waypoint } : undefined;
}

/**
 * the plan's warnings as problems. A bias the plan shortened or dropped names
 * its waypoint and the core's reason; any other warning reads in waypoint words.
 */
export function planProblems(plan: Pick<PlanResult, "warnings" | "biasReaches" | "biasReasons"> | null, waypoints: readonly Waypoint[]): PathProblem[] {
  if (!plan) return [];
  const out: PathProblem[] = [];
  const reported = new Set<number>();
  if (plan.biasReaches) {
    waypoints.forEach((w, index) => {
      const bias = validBias(w.bias);
      const use = bias ? biasUse(plan as PlanResult, index, bias.reachM) : null;
      if (!use) return;
      reported.add(index);
      const label = waypointLabel(index);
      const text = use.usedM > 0
        ? `Bias at ${label} shortened${use.reason ? ` to clear ${use.reason.replace(/^would hit /, "")}` : " to clear an obstacle"}`
        : `Bias at ${label} not used${use.reason ? `: ${use.reason}` : ""}`;
      out.push({ id: `plan-bias:${index}`, kind: "warning", text, waypoint: index, action: { kind: "show", waypoint: index } });
    });
  }
  for (const message of plan.warnings ?? []) {
    const bias = isBiasWarning(message) ? biasWarningWaypoint(message.replace(/^.*?: (?=(Leg \d+|Start): )/, "")) : null;
    if (bias != null && reported.has(bias)) continue;
    const text = waypointWarning(message);
    const waypoint = bias ?? (/^Waypoint (\d+):/.exec(text) ? Number(/^Waypoint (\d+):/.exec(text)![1]) : undefined);
    out.push({ id: `plan:${message}`, kind: "warning", text, waypoint,
      ...(waypoint != null ? { action: { kind: "show" as const, waypoint } } : {}) });
  }
  return out;
}

/**
 * one problem per distinct message, errors first: `issues` and `emitter`
 * (blocking unless soft), then `extra`, such as plan warnings and a parse error.
 */
export function pathProblems(issues: readonly ProblemSource[], text: (message: QuantityText) => string,
  extra: readonly PathProblem[] = [], emitter: readonly ProblemSource[] = []): PathProblem[] {
  const seen = new Set<string>();
  const problems: PathProblem[] = [];
  const add = (problem: PathProblem) => {
    if (seen.has(problem.text)) return;
    seen.add(problem.text);
    problems.push(problem);
  };
  for (const source of [...issues, ...emitter]) {
    const waypoint = source.waypoint ?? pathWaypoint(source.path);
    add({ id: source.id, kind: source.soft ? "warning" : "error", text: text(source.message), waypoint, action: actionFor(source, waypoint) });
  }
  extra.forEach(add);
  return problems.sort((a, b) => Number(a.kind === "warning") - Number(b.kind === "warning"));
}

/** a draft that does not parse, named by its line where the parser gave one. */
export function parseProblem(error: { line: number; message: QuantityText } | null | undefined, text: (message: QuantityText) => string,
  invalid: boolean): PathProblem | null {
  if (error) return { id: "parse", kind: "error", text: `Line ${error.line + 1}: ${text(error.message)}` };
  return invalid ? { id: "parse", kind: "error", text: "The code does not parse." } : null;
}

/**
 * the path's problems for the Code tab and its count. Without `parseError` a
 * draft that does not parse still counts once, as the store marks it.
 */
export function usePathProblems(issues: readonly PathIssue[], more: {
  parseError?: { line: number; message: QuantityText } | null; emitter?: readonly ProblemSource[];
} = {}): PathProblem[] {
  const measure = useMeasurements();
  const plan = useEditorStore((s) => s.plan);
  const current = useEditorStore((s) => s.plan != null && s.planStamp === currentEditorPlanStamp());
  const waypoints = useEditorStore((s) => s.waypoints);
  const invalid = useEditorStore((s) => s.codeInvalid);
  const { parseError, emitter } = more;
  return useMemo(() => {
    const text = (message: QuantityText) => measure.text(message);
    const parse = parseProblem(parseError, text, invalid);
    return pathProblems(issues, text, [...(parse ? [parse] : []), ...planProblems(current ? plan : null, waypoints)], emitter);
  }, [issues, measure, plan, current, waypoints, invalid, parseError, emitter]);
}
