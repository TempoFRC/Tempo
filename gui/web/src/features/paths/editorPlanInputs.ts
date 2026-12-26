// the routed preview's inputs for the path open in the editor.
import type { RoutedPlanInputs } from "../../planner/buildRoutedPlanRequest";
import { useProjectStore } from "../../workspace/projectStore";
import { useRobotStore } from "../robot/robotStore";
import { drivetrainPlanInputs } from "../robot/mecanum";
import type { useEditorStore } from "./pathEditorStore";

type EditorSlice = Pick<ReturnType<typeof useEditorStore.getState>,
  "pathId" | "waypoints" | "maxV" | "maxA" | "maxC" | "maxOmega" | "maxAlpha" | "robotLimits" | "endVel"
  | "avoidZones" | "disableZones" | "enableZones" | "rotTargets" | "constraintZones">;

/** what PathScreen plans the open path from: the editor's path, the robot's drivetrain and the path's alliance. */
export function editorRoutedInputs(st: EditorSlice): RoutedPlanInputs {
  const rc = useRobotStore.getState().config;
  const origin = st.pathId ? useProjectStore.getState().paths[st.pathId]?.origin : undefined;
  return {
    waypoints: st.waypoints, maxV: st.maxV, maxA: st.maxA, maxC: st.maxC,
    maxOmega: st.maxOmega, maxAlpha: st.maxAlpha, robotLimits: st.robotLimits,
    endVel: st.endVel, avoidZones: st.avoidZones, disableZones: st.disableZones, enableZones: st.enableZones,
    rotTargets: st.rotTargets, constraintZones: st.constraintZones,
    ...drivetrainPlanInputs(rc),
    origin,
  };
}
