import type { PlanResult } from "../../planner/types";
import { waypointDeparturesFor, waypointTimesFor } from "../../planner/waypointTiming";
import { progressTime } from "../../planner/commandTiming";
import type { Waypoint } from "../paths/pathEditorStore";
import type { RunCommand } from "./tree";

export interface CommandInterval {
  id: string;
  nodeId: string;
  command: { id: string } | { name: string };
  startS: number;
  endS: number;
}

/** Absolute command intervals for one scheduled run, including its connector and junction holds. */
export function schedulePathCommands(plan: PlanResult | undefined, waypoints: readonly Waypoint[], runs: readonly RunCommand[],
  nodeId: string, runStartS: number, routeStartS: number, cap: number): CommandInterval[] {
  const out: CommandInterval[] = [];
  const runEndS = routeStartS + (plan?.duration ?? 0);
  const endS = Math.min(cap, runEndS);
  // Nested duration sums can round a shared endpoint differently.
  const tolerance = 1e-9 * Math.max(1, endS);
  const arrivals = plan ? waypointTimesFor(plan, waypoints) : [];
  const departures = plan ? waypointDeparturesFor(plan, arrivals) : [];
  const add = (id: string, command: CommandInterval["command"], startS: number, naturalEndS = startS) => {
    if (Number.isFinite(startS) && startS >= runStartS && startS <= endS + tolerance)
      out.push({ id, nodeId, command, startS: Math.min(startS, endS), endS: Math.min(naturalEndS, endS) });
  };
  const legBounds = (leg: number) => [routeStartS + departures[leg - 1], routeStartS + arrivals[leg]] as const;
  for (const run of runs) {
    if (!run.commandId) continue;
    const leg = run.leg == null ? null : waypoints.findIndex((waypoint) => waypoint.id === run.leg);
    if (leg != null && (leg < 1 || arrivals[leg] == null)) continue;
    const [start, end] = leg == null ? [runStartS, runEndS] : legBounds(leg);
    const command = { id: run.commandId };
    if (run.phase === "before") add(run.id, command, start);
    else if (run.phase === "during") add(run.id, command, start, end);
    else if (run.phase === "after") add(run.id, command, end);
    else if (run.phase === "at") {
      if (run.at?.kind === "matchTime") {
        // Leg match-time triggers are armed for the route, including junction waits.
        // Whole-run triggers also cover the connecting drive.
        add(run.id, command, Math.max(leg == null ? runStartS : routeStartS, run.at.seconds));
      } else if (run.at?.kind === "progress" && leg != null && plan) {
        add(run.id, command, routeStartS + progressTime(plan, departures[leg - 1], arrivals[leg], run.at.fraction));
      }
      // Sensor values and failure outcomes have no timestamp in a planned preview.
    }
  }
  if (plan) for (let leg = 1; leg < waypoints.length; leg++) {
    const [start, end] = legBounds(leg);
    for (const event of waypoints[leg].events ?? []) {
      if (!event.name.trim()) continue;
      const at = event.phase === "after" ? end : event.phase === "at"
        ? routeStartS + progressTime(plan, departures[leg - 1], arrivals[leg], event.fraction ?? 0.5) : start;
      add(event.id, { name: event.name }, at, event.phase === "during" ? end : at);
    }
  }
  return out;
}
