import { formatNumber } from "../../units/measurements";
// what a step's header says: its kind, its name, the lowercase label that
// names it in button names ("Delete Pickup"), the summary its row's name reads
// after the step number, whether its target is missing, and its duration. The
// step list's rows and the step shown beside Code mode read the same words.
import { nameOf, useNames } from "../../vocabulary/names";
import { useMemo } from "react";
import { useBindingsStore } from "../bindings/bindingsStore";
import { useAutoEditorStore } from "./autoEditorStore";
import { useProjectStore } from "../../workspace/projectStore";
import { buildNamedCommandLookup } from "../bindings/commandLookup";
import { runPlanKey, stepCommandId, toPathId, type CheckNode, type GroupNode, type SetlistNode } from "./tree";
import { toTargetName } from "./toStep";
import { usePoseStore } from "../poses/poseStore";
import { useSettingsStore } from "../settings/settingsStore";
import { fmtSeconds } from "./labels";
import { durationOf } from "./timelineLanes";
import { laneLook } from "./connectors";
import { commandEstimates, stepEstimate } from "./stepEstimate";
import { autoStepStyles, type StepStyles } from "./stepStyle";
import { useTheme } from "../colors/colorStore";
import { autoPreviewAlliance, type AuthoringAlliance } from "../../planner/allianceFrame";

export type LeafNode = Exclude<SetlistNode, GroupNode | CheckNode>;

/** each leaf kind's word, as the code names it: a command and another auto both run as Then. */
export const KIND_LABEL = { composer: "Drive", to: "Drive to", command: "Then", wait: "Wait", setlist: "Then" } as const;

export interface StepDescription {
  name: string;
  label: string;
  /** the step's kind and what it drives or runs: "Drive Pickup". */
  summary: string;
  missing: boolean;
  duration: string | null;
  /** the duration is the step's own estimate, not a planned route or a set time. */
  estimate?: boolean;
}

export function useStepDescriber(): (node: LeafNode) => StepDescription {
  const plans = useAutoEditorStore((s) => s.plans);
  const connections = useAutoEditorStore((s) => s.connections);
  const paths = useProjectStore((s) => s.paths);
  const autos = useProjectStore((s) => s.autos);
  const bindingCommands = useBindingsStore((s) => s.bindings.commands);
  const units = useSettingsStore((s) => s.units);
  // a linked target is named by its saved waypoint.
  const poses = usePoseStore((s) => s.poses);
  const commands = useMemo(() => buildNamedCommandLookup(bindingCommands).byId, [bindingCommands]);
  return useMemo(() => {
    const estimates = commandEstimates(bindingCommands);
    const look = laneLook(plans, connections, (id) => autos[id]?.root, {}, estimates);
    const described = (node: LeafNode, words: Omit<StepDescription, "summary">): StepDescription =>
      ({ ...words, summary: `${KIND_LABEL[node.kind]} ${words.label}` });
    return (node: LeafNode): StepDescription => {
      switch (node.kind) {
        case "composer": {
          const path = paths[node.composerId];
          const d = plans.has(runPlanKey(node.id)) || plans.has(node.composerId) ? durationOf(node, look) : undefined;
          const name = path?.name ?? (node.composerId ? "Missing path" : "Pick a path");
          return described(node, { name, label: path?.name ?? (node.composerId ? "missing path" : "no path"), missing: !path, duration: d != null ? fmtSeconds(d) : null });
        }
        case "to": {
          const d = plans.has(runPlanKey(node.id)) || plans.has(toPathId(node.id)) ? durationOf(node, look) : undefined;
          const label = toTargetName(node);
          return described(node, { name: `To ${label}`, label, missing: false, duration: d != null ? fmtSeconds(d) : null });
        }
        case "command": {
          const commandId = stepCommandId(node, Object.values(commands));
          const c = commands[commandId];
          const name = c?.label ?? node.code?.text ?? (node.commandId ? "Missing command" : "Pick a command");
          const seconds = stepEstimate(node.estDurationS, commandId, estimates);
          return described(node, { name, label: c?.label ?? node.code?.text ?? "command", missing: !c && !node.code,
            duration: seconds != null ? `~${fmtSeconds(seconds)}` : null, estimate: seconds != null });
        }
        case "wait":
          return described(node, { name: "", label: fmtSeconds(node.seconds), missing: false, duration: fmtSeconds(node.seconds) });
        case "setlist": {
          const a = autos[node.setlistId];
          const d = a ? durationOf(node, look) : 0;
          const name = a?.name ?? (node.setlistId ? "Missing auto" : "Pick an auto");
          return described(node, { name, label: a?.name ?? (node.setlistId ? "missing auto" : "no auto"), missing: !a, duration: d > 0 ? fmtSeconds(d) : null });
        }
      }
    };
  }, [plans, connections, paths, autos, commands, bindingCommands, units, poses]);
}

/** what a Check tests, as its header and the timeline name it: "If Has note", "If 12 s have
 *  passed", with `ifWord` the editor's word for the check (If, or When with Simple names off). */
export function checkLabel(condition: CheckNode["condition"], sensorLabel: (id: string) => string | undefined, ifWord = nameOf("check.if")): string {
  if (condition.kind === "matchTime") return `${ifWord} ${formatNumber(condition.seconds, 1)} s have passed`;
  if (condition.kind !== "sensor") return `${ifWord}: unknown condition`;
  if (!condition.sensorId) return `${ifWord}: pick a sensor`;
  return `${ifWord} ${sensorLabel(condition.sensorId) ?? "Missing sensor"}`;
}

export function useCheckLabel(): (node: CheckNode) => string {
  const sensors = useBindingsStore((s) => s.bindings.sensors);
  const ifWord = useNames()("check.if");
  return useMemo(() => (node: CheckNode) => checkLabel(node.condition, (id) => {
    const sensor = sensors.find((candidate) => candidate.id === id);
    return sensor ? sensor.label.trim() || "Unnamed sensor" : undefined;
  }, ifWord), [sensors, ifWord]);
}

/** step numbers and colors, the ones the field and the timeline show. */
export function useStepStyles(): StepStyles | null {
  const root = useAutoEditorStore((s) => s.auto?.root);
  const paths = useProjectStore((s) => s.paths);
  const autos = useProjectStore((s) => s.autos);
  const theme = useTheme();
  return useMemo(() => root
    ? autoStepStyles(root, { pathById: (id) => paths[id], setlistRoot: (id) => autos[id]?.root }, theme)
    : null, [root, paths, autos, theme]);
}

/** the alliance the open auto's paths are drawn and planned for: the starting path's. */
export function useAutoAlliance(): AuthoringAlliance {
  const root = useAutoEditorStore((s) => s.auto?.root);
  const paths = useProjectStore((s) => s.paths);
  const autos = useProjectStore((s) => s.autos);
  return useMemo(() => root
    ? autoPreviewAlliance(root, { pathById: (id) => paths[id], setlistRoot: (id) => autos[id]?.root })
    : "blue", [root, paths, autos]);
}
