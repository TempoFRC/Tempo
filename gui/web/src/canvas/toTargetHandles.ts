// the handles of a selected drive-to step's target on the auto's field: the
// rotation arc and the bias handle a path waypoint shows, drawn and hit by
// the path editor's own handle code (rotationHandle.ts, biasHandle.ts). The
// target is the last waypoint of the step's one leg, so its bias shows the
// arriving end alone. Everything here is in the preview's alliance frame; the
// step stores its target for the blue alliance.
import type { useAutoEditorStore } from "../features/autos/autoEditorStore";
import { findNode, toPathId, type SetlistNode, type ToNode } from "../features/autos/tree";
import { biasSideUse, handleBias, validBias, type BiasSides } from "../features/paths/bias";
import type { Bias } from "../features/paths/pathEditorStore";
import { headingInAlliance, type AllianceGeometry, type AuthoringAlliance } from "../planner/allianceFrame";
import type { PlanResult } from "../planner/types";
import type { PathProject } from "../workspace/projectStore";
import { biasHandleAt, biasHandleWins, drawBiasHandles, type BiasHandleEnd } from "./input/biasHandle";
import { hitRadiusPx } from "./input/canvasMetrics";
import { drawRotationHandle, rotationHandle, rotationHandleDistance, type RotationPose } from "./input/rotationHandle";
import { sampleAt } from "./path/trajectory";
import type { RobotSnap } from "./robot/robotArt";
import type { FieldTransform } from "./view/transform";

/** the end of a bias a target shows: the leg arrives there and none leaves. */
export const TARGET_BIAS_END: BiasHandleEnd = "behind";

/** a drive-to target the field can turn and shape. */
export interface HandleTarget { nodeId: string; x: number; y: number; headingRad: number | null; own: boolean }

/** the handles of the selected drive-to step's target. */
export interface TargetHandles {
  nodeId: string;
  /** the saved waypoint the target follows, which its position and heading handles move. */
  poseId: string | null;
  /** where the arc is drawn: the target, facing the heading it arrives at, or the one the preview arrives with where it asks for none. */
  pose: RotationPose;
  /** the heading is the step's own, not one the preview picked. */
  fixed: boolean;
  /** the bias its handle shows: the step's own, or faint where a drag would start one. Null with no leg to shape and no bias set. */
  bias: { bias: Bias; ghost: boolean; use: BiasSides | null } | null;
}

/** which handle a pointer is on. */
export type TargetHandleHit = { kind: "bias"; ghost: boolean } | { kind: "rotation" };

type AutoState = ReturnType<typeof useAutoEditorStore.getState>;

/**
 * the handles the field shows: those of the selected step when it is a
 * drive-to step of the open auto with a target on the field. None while the
 * code holds edits or playback runs. `paths` holds each step's leg in the
 * preview's frame; `settled` is false while a handle is held, when the plan
 * drawn is a pointer move behind and marks nothing.
 */
export function targetHandles(st: AutoState, targets: readonly HandleTarget[], paths: Readonly<Record<string, PathProject>>,
  alliance: AuthoringAlliance, geometry: AllianceGeometry, settled = true): TargetHandles | null {
  const root = st.auto?.root;
  if (!root || st.selectedNodeId == null || st.codeBlocked || st.playing) return null;
  const target = targets.find((candidate) => candidate.own && candidate.nodeId === st.selectedNodeId);
  const node = target ? findNode(root as SetlistNode, target.nodeId) : null;
  if (!target || node?.kind !== "to" || node.code) return null;
  const leg = paths[toPathId(node.id)];
  const plan = st.plans.get(toPathId(node.id)) ?? null;
  const arrives = plan && plan.count > 0 ? sampleAt(plan, plan.count - 1).heading : 0;
  return {
    nodeId: node.id, poseId: node.poseId ?? null,
    pose: { x: target.x, y: target.y, headingRad: target.headingRad ?? arrives },
    fixed: target.headingRad != null,
    bias: shownBias(node, leg, settled ? plan : null, alliance, geometry),
  };
}

function shownBias(node: ToNode, leg: PathProject | undefined, plan: PlanResult | null,
  alliance: AuthoringAlliance, geometry: AllianceGeometry): TargetHandles["bias"] {
  const own = validBias(node.bias);
  if (leg?.waypoints.length === 2) {
    // the leg's target carries the step's bias, turned into the preview's frame with the leg.
    const shown = handleBias(leg.waypoints, 1, { plan });
    if (!shown) return null;
    const sides = shown.ghost || !plan ? null : biasSideUse(plan, 1, shown.bias.reachM);
    return { ...shown, use: sides && (sides.ahead || sides.behind) ? sides : null };
  }
  // a step whose start is unknown has no leg to read a direction from: it shows the bias it has.
  return own ? { bias: { ...own, dirRad: headingInAlliance(own.dirRad, "blue", alliance, geometry) }, ghost: false, use: null } : null;
}

/** draw the handles: the bias first, then the arc over it, labelled while `hot` or held. */
export function drawTargetHandles(ctx: CanvasRenderingContext2D, handles: TargetHandles, t: FieldTransform, dpr: number, robot: RobotSnap,
  accent: string, hot: TargetHandleHit["kind"] | null, held: TargetHandleHit["kind"] | null, headingLabelRad?: number): void {
  if (handles.bias) {
    drawBiasHandles(ctx, handles.pose, handles.bias.bias, t, dpr, accent, "#161616", hot === "bias" || held === "bias", handles.bias.ghost,
      TARGET_BIAS_END, handles.bias.use);
  }
  drawRotationHandle(ctx, rotationHandle(handles.pose, robot, t, dpr), dpr, accent, hot === "rotation" || held === "rotation",
    held === "rotation" ? headingLabelRad : undefined);
}

/**
 * the handle under pixel (px, py). The bias handle, the arc and the target's
 * own dot compete by distance, as a waypoint's do: the bias handle takes the
 * press only where it is the nearest of the three.
 */
export function targetHandleAt(handles: TargetHandles, t: FieldTransform, px: number, py: number, dpr: number, robot: RobotSnap): TargetHandleHit | null {
  const arc = rotationHandleDistance(rotationHandle(handles.pose, robot, t, dpr), px, py, dpr);
  const [x, y] = t.fieldToPx(handles.pose.x, handles.pose.y);
  const center = Math.hypot(px - x, py - y);
  const dot = center <= hitRadiusPx("waypoint", t, dpr) ? center : null;
  const bias = handles.bias
    ? biasHandleAt(handles.pose, handles.bias.bias, t, px, py, hitRadiusPx("biasHandle", t, dpr), TARGET_BIAS_END) : null;
  if (bias && biasHandleWins(bias.distancePx, [arc, dot])) return { kind: "bias", ghost: handles.bias!.ghost };
  return arc != null && dot == null ? { kind: "rotation" } : null;
}
