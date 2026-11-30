// the words the step graph, the step bar and the panel head use for a step:
// its name, the kind word over it, and its number and time span.
import { useMemo } from "react";
import { formatNumber } from "../../units/measurements";
import { nameOf } from "../../vocabulary/names";
import { useBindingsStore } from "../bindings/bindingsStore";
import { buildNamedCommandLookup } from "../bindings/commandLookup";
import { useProjectStore } from "../../workspace/projectStore";
import { useGroupLabel, fmtSeconds, secondsReadout } from "./labels";
import type { LaneSchedule } from "./timelineLanes";
import { stepCommandId, type CheckNode, type SetlistNode } from "./tree";
import { toTargetName } from "./toStep";
import { usePoseStore } from "../poses/poseStore";
import { useSettingsStore } from "../settings/settingsStore";

/** a Check's question: the sensor it reads, or the match time it waits for, ending in "?". */
export function checkQuestion(node: CheckNode, sensorLabel: (id: string) => string | undefined): string {
  const condition = node.condition;
  if (condition.kind === "matchTime") return `Match time ≥ ${formatNumber(condition.seconds, 1)} s?`;
  if (condition.kind !== "sensor") return "Unknown condition?";
  if (!condition.sensorId) return "Pick a sensor";
  return `${sensorLabel(condition.sensorId) ?? "Missing sensor"}?`;
}

/** each step kind's word in the panel head. */
export function kindWord(node: SetlistNode): string {
  switch (node.kind) {
    case "composer": return "Drive";
    case "to": return "Drive to";
    case "command": return "Command";
    case "wait": return "Wait";
    case "setlist": return "Run auto";
    case "check": return nameOf("check.step");
    case "group": return "Group";
  }
}

/** a reader of each step's name: a drive's path, a command, "Wait 1.0 s", an auto, a Check's question, a group's type. */
export function useStepName(): (node: SetlistNode) => string {
  const paths = useProjectStore((s) => s.paths);
  const autos = useProjectStore((s) => s.autos);
  const bindings = useBindingsStore((s) => s.bindings);
  const groupLabel = useGroupLabel();
  // a target is named by the saved waypoint it follows, else by its position in the display units.
  const units = useSettingsStore((s) => s.units);
  const poses = usePoseStore((s) => s.poses);
  const commands = useMemo(() => buildNamedCommandLookup(bindings.commands).byId, [bindings.commands]);
  return useMemo(() => {
    const sensorLabel = (id: string) => {
      const sensor = bindings.sensors.find((candidate) => candidate.id === id);
      return sensor ? sensor.label.trim() || "Unnamed sensor" : undefined;
    };
    return (node: SetlistNode) => {
      switch (node.kind) {
        case "composer": return paths[node.composerId]?.name ?? (node.composerId ? "Missing path" : "Pick a path");
        case "to": return `To ${toTargetName(node)}`;
        case "command": return commands[stepCommandId(node, Object.values(commands))]?.label ?? node.code?.text ?? (node.commandId ? "Missing command" : "Pick a command");
        case "wait": return `Wait ${fmtSeconds(node.seconds)}`;
        case "setlist": return autos[node.setlistId]?.name ?? (node.setlistId ? "Missing auto" : "Pick an auto");
        case "check": return checkQuestion(node, sensorLabel);
        case "group": return groupLabel(node.type);
      }
    };
  }, [paths, autos, bindings.sensors, commands, groupLabel, units, poses]);
}

/** a step's own time in the preview, "2.4 s", or null when the preview gives it none. */
export function stepSeconds(node: SetlistNode, schedule: LaneSchedule | null | undefined): number | null {
  if (!schedule) return null;
  const bar = schedule.bars.find((candidate) => candidate.nodeId === node.id && !candidate.alternative);
  if (bar) return bar.estimated ? null : bar.endS - bar.startS;
  const group = schedule.groups.find((candidate) => candidate.nodeId === node.id);
  return group ? group.endS - group.startS : null;
}

/**
 * when a step runs in the preview, as the panel head writes it: "3.9–6.0 s",
 * "at 6.0 s" for an instant, or "from 3.9 s" for a step with no estimate.
 */
export function stepSpanText(node: SetlistNode, schedule: LaneSchedule | null | undefined): string | null {
  if (!schedule) return null;
  const n = (s: number) => formatNumber(s, 1);
  const bar = schedule.bars.find((candidate) => candidate.nodeId === node.id);
  if (bar) {
    if (bar.estimated) return `from ${secondsReadout(bar.startS)}`;
    if (bar.endS - bar.startS < 0.05) return `at ${secondsReadout(bar.startS)}`;
    return `${n(bar.startS)}–${n(bar.endS)} s`;
  }
  const group = schedule.groups.find((candidate) => candidate.nodeId === node.id);
  if (!group) return null;
  if (node.kind === "check" || group.endS - group.startS < 0.05) return `at ${secondsReadout(group.startS)}`;
  return `${n(group.startS)}–${n(group.endS)} s`;
}

/** the first numbered step in a group, whose number names the group. */
export function firstNumbered(node: SetlistNode, numberOf: (id: string) => number | undefined): number | undefined {
  const own = numberOf(node.id);
  if (own != null) return own;
  const inner = node.kind === "group" ? node.children : [];
  for (const child of inner) {
    const found = firstNumbered(child, numberOf);
    if (found != null) return found;
  }
  return undefined;
}
