// a drive-to step, the Setlist's `to(target)`: one leg from wherever the robot
// is to a target, which the robot plans as the step starts. The preview
// drives it from where the step before leaves the robot, along a path of two
// waypoints made here, so the planner, the field and the timeline read it as
// they read any path. Where the step before leaves the robot at an unknown
// pose the step has no such path, and the field shows its target alone.
import type { UnitPreferences } from "../../units/measurements";
import { fmtXY } from "../paths/pathFormat";
import { headingInAlliance, oppositeAlliance, pathInAlliance, pointInAlliance, type AllianceGeometry, type AuthoringAlliance } from "../../planner/allianceFrame";
import type { PathProject } from "../../workspace/projectStore";
import { useSettingsStore } from "../settings/settingsStore";
import { usePoseStore, type NamedPose } from "../poses/poseStore";
import { resolvedPathLimits } from "../paths/pathLimits";
import type { Waypoint } from "../paths/pathEditorStore";
import { activePackOrigin } from "../packs/packStore";
import { EDITOR_FRAME_IDENTITY, pathRoute } from "./pathRoute";
import type { ComposerRouteDefinition, RouteExit, ToLeg } from "./routeSummary";
import type { RunPath } from "./runCommands";
import { innerNodes, toPathId, TO_LEG_ID, type SetlistNode, type ToNode } from "./tree";

/** the id of the start waypoint of a drive-to step's path, which no run command names. */
export const TO_START_ID = "start";

/** a drive-to step's target as a waypoint, in the blue alliance's frame. */
function targetWaypoint(step: ToNode): Waypoint {
  return {
    id: TO_LEG_ID, x: step.x, y: step.y,
    heading: step.headingRad == null ? "any" : { fixedRad: step.headingRad },
    ...(step.bias ? { bias: step.bias } : {}),
  };
}

/** the legs a drive-to step's commands name: the one drive to its target, which `.at(1)` scopes. */
export function toRunPath(step: ToNode): RunPath {
  return { name: "the drive to its target", waypoints: [{ id: TO_START_ID, x: step.x, y: step.y, heading: "any" }, targetWaypoint(step)] };
}

/** a drive-to step's target as the step list names it: its code, the saved waypoint it follows, or its position in the display units. */
export function toTargetName(step: ToNode, preferences: UnitPreferences = useSettingsStore.getState(),
  poses: Readonly<Record<string, NamedPose>> = usePoseStore.getState().poses): string {
  if (step.code) return step.code.text;
  const pose = step.poseId ? poses[step.poseId] : undefined;
  return pose?.kind === "waypoint" ? pose.name : fmtXY(step.x, step.y, preferences.units);
}

/** the field a drive-to step's path is planned on, and the frame its start is in. */
export interface ToPathFrame {
  /** the alliance frame `from` is in, the one the auto's routes are compared in. */
  frame: AuthoringAlliance;
  /** absent, the path carries its own field as its geometry. */
  geometry?: AllianceGeometry;
  fieldLen: number;
  fieldWid: number;
}

/**
 * the path the preview drives a drive-to step along, from `from`, where the
 * step before leaves the robot, to the step's target: two waypoints under the
 * default path limits, as the robot runs the leg under its config's. The
 * target is authored blue and `from` is in `frame`, so the path comes back in
 * `frame`. Undefined for a target only robot code has.
 */
export function toStepPath(step: ToNode, from: RouteExit, at: ToPathFrame, id = toPathId(step.id)): PathProject | undefined {
  if (step.code || !Number.isFinite(step.x) || !Number.isFinite(step.y)) return undefined;
  const geometry = at.geometry ?? { fieldLen: at.fieldLen, fieldWid: at.fieldWid, origin: activePackOrigin() };
  const flips = oppositeAlliance("blue", at.frame);
  const start = flips ? pointInAlliance({ x: from.xM, y: from.yM }, at.frame, "blue", geometry) : { x: from.xM, y: from.yM };
  const startHeading = from.headingRad == null ? null : flips ? headingInAlliance(from.headingRad, at.frame, "blue", geometry) : from.headingRad;
  const robotLimits = true;
  const blue: PathProject = {
    id, name: `Drive to ${toTargetName(step)}`, createdAt: 0, updatedAt: 0,
    waypoints: [
      // a start whose heading is not fixed faces the heading the target asks for, as a connecting drive's does.
      { id: TO_START_ID, x: start.x, y: start.y, heading: { fixedRad: startHeading ?? step.headingRad ?? 0 } },
      targetWaypoint(step),
    ],
    fieldLen: at.fieldLen, fieldWid: at.fieldWid,
    ...resolvedPathLimits({ ...useSettingsStore.getState(), robotLimits }), robotLimits,
    origin: "blue", resetOdometry: false,
  };
  return flips ? pathInAlliance(blue, at.frame, geometry) : blue;
}

/**
 * a drive-to step as the route check reads it, in `frame`: where it leaves the
 * robot, and what the join after it reads of its end where its start is known.
 * It starts wherever the robot is, so its entry is never read.
 */
export function toStepRoute(step: ToNode, from: RouteExit | null, at: ToPathFrame): ComposerRouteDefinition | undefined {
  if (step.code || !Number.isFinite(step.x) || !Number.isFinite(step.y)) return undefined;
  const geometry = at.geometry ?? { fieldLen: at.fieldLen, fieldWid: at.fieldWid, origin: activePackOrigin() };
  const path = from ? toStepPath(step, from, at) : undefined;
  const route = path ? pathRoute(path) : undefined;
  // a target mirrors for red as a blue path's waypoints do, so the step shares a frame with either alliance's paths.
  const originAlliance = at.frame === "neutral" ? "blue" : at.frame;
  if (route) return { ...route, originAlliance };
  const target = pointInAlliance({ x: step.x, y: step.y }, "blue", at.frame, geometry);
  const exit = {
    xM: target.x, yM: target.y,
    headingRad: step.headingRad == null ? null : headingInAlliance(step.headingRad, "blue", at.frame, geometry),
  };
  return {
    id: toPathId(step.id), name: `the drive to ${toTargetName(step)}`,
    entry: { xM: exit.xM, yM: exit.yM, headingRad: exit.headingRad ?? 0 }, exit,
    originAlliance, frameIdentity: EDITOR_FRAME_IDENTITY, allianceGeometry: geometry,
  };
}

/** every drive-to step the auto runs, nested autos included, by node id. An auto that runs itself is not entered again. */
export function toSteps(root: SetlistNode, setlistRoot: (id: string) => SetlistNode | undefined): Map<string, ToNode> {
  const out = new Map<string, ToNode>();
  // a tree read from a damaged file can hold a group inside itself.
  const seen = new Set<SetlistNode>();
  const visit = (node: SetlistNode, open: ReadonlySet<string>) => {
    if (seen.has(node)) return;
    seen.add(node);
    if (node.kind === "to") out.set(node.id, node);
    else if (node.kind === "group" || node.kind === "check") innerNodes(node).forEach((child) => visit(child, open));
    else if (node.kind === "setlist" && !open.has(node.setlistId)) {
      const nested = setlistRoot(node.setlistId);
      if (nested) visit(nested, new Set(open).add(node.setlistId));
    }
  };
  visit(root, new Set());
  return out;
}

/**
 * the paths the preview drives the auto's drive-to steps along, by
 * toLegPathId: one for each leg of `legs` whose start is known.
 */
export function toStepPaths(legs: readonly ToLeg[], steps: ReadonlyMap<string, ToNode>, at: Omit<ToPathFrame, "frame">): Map<string, PathProject> {
  const out = new Map<string, PathProject>();
  for (const leg of legs) {
    const step = steps.get(leg.nodeId);
    const path = step && leg.from ? toStepPath(step, leg.from, { ...at, frame: leg.frame }, toLegPathId(leg)) : undefined;
    if (path) out.set(path.id, path);
  }
  return out;
}

/** the id of a leg's path: the step's own, or the one for the place a nested auto runs the step at (placedToPathIds). */
export function toLegPathId(leg: Pick<ToLeg, "nodeId" | "place">): string {
  return toPathId(leg.place == null ? leg.nodeId : `${leg.place}/${leg.nodeId}`);
}

/**
 * a drive-to step's target alone, as a path of one waypoint in the frame of
 * `leg`: what a preview shows of a leg whose start is unknown. Undefined for a
 * target only robot code has.
 */
export function toTargetPath(step: ToNode, leg: ToLeg, at: Omit<ToPathFrame, "frame">): PathProject | undefined {
  const frame = { ...at, frame: leg.frame };
  const target = toStepRoute(step, null, frame)?.exit;
  const path = target && toStepPath(step, target, frame, toLegPathId(leg));
  return path && { ...path, waypoints: [path.waypoints[1]] };
}
