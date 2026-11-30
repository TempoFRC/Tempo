// the open auto's lane schedule (timelineLanes.ts) and its length, read by the
// timeline, the auto summary, the step list's title and a step's timing. The
// length is the longer of the schedule and the playback timeline, as the
// timeline draws it.
import { useMemo } from "react";
import { useAutoEditorStore } from "./autoEditorStore";
import { useProjectStore } from "../../workspace/projectStore";
import { laneLook } from "./connectors";
import { useBindingsStore } from "../bindings/bindingsStore";
import { commandEstimates } from "./stepEstimate";
import { scheduleLanes, type LaneSchedule } from "./timelineLanes";

export interface AutoSchedule {
  readonly schedule: LaneSchedule;
  readonly totalS: number;
  /** the steps that run with no duration estimate, so the auto can take longer than totalS. */
  readonly unknown: readonly string[];
}

export function useAutoSchedule(): AutoSchedule | null {
  const root = useAutoEditorStore((s) => s.auto?.root);
  const plans = useAutoEditorStore((s) => s.plans);
  const connections = useAutoEditorStore((s) => s.connections);
  const timelineS = useAutoEditorStore((s) => s.timeline.totalS);
  const autos = useProjectStore((s) => s.autos);
  const branches = useAutoEditorStore((s) => s.branchPreview);
  const commands = useBindingsStore((s) => s.bindings.commands);
  return useMemo(() => {
    if (!root) return null;
    const schedule = scheduleLanes(root, laneLook(plans, connections, (id) => autos[id]?.root, branches, commandEstimates(commands)));
    const unknown = schedule.bars.filter((bar) => bar.estimated && !bar.alternative).map((bar) => bar.nodeId);
    return { schedule, totalS: Math.max(schedule.totalS, timelineS), unknown };
  }, [root, plans, connections, autos, timelineS, branches, commands]);
}
