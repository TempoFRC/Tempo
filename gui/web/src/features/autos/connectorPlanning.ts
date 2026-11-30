// the preview of one connecting drive (routeSummary.ts, RouteConnection). A
// drive that has somewhere to go is planned like a two-waypoint path at the
// robot's default velocity, acceleration and centripetal limits, from the
// previous route's end pose to the next path's start pose, avoiding what the
// next path avoids, as the robot libraries build it. When the previous route's end heading is not static,
// the drive starts facing the next path's start heading, as the libraries'
// connector does. One that only turns is a turn in place under the robot's
// angular limits, a mecanum drive's also under max velocity / k and max
// acceleration / k as the core caps them; a differential drive has none
// (routeSummary.ts). A run whose
// own commands extend the robot plans the drive with that footprint, as the
// libraries plan it (runFootprint.ts).
import type { PlanExit, PlannerService, RoutedPlanRequest } from "../../planner/types";
import type { RoutedPlanInputs } from "../../planner/buildRoutedPlanRequest";
import { planPreviewRouted, previewFootprint, type RoutedPreviewResult } from "../../planner/routedPreviewCache";
import type { RobotExtensionSpec, Waypoint } from "../paths/pathEditorStore";
import type { AuthoringAlliance } from "../../planner/allianceFrame";
import type { PathAvoidance } from "../../workspace/projectStore";
import { useRobotStore, type RobotConfig } from "../robot/robotStore";
import { drivetrainPlanInputs, mecanumAngularAccelerationCapRadS2, mecanumAngularVelocityCapRadS } from "../robot/mecanum";
import { useSettingsStore } from "../settings/settingsStore";
import { plannedPathLimits } from "../robot/defaultLimits";
import type { MotionLimits } from "../paths/pathLimits";
import { plannedAngularLimits } from "../robot/angularLimits";
import { turnInPlacePlan, turnsInPlace } from "./connectors";
import type { RouteConnection } from "./routeSummary";

export interface ConnectorPlanContext {
  /** the alliance the next path is planned for. */
  origin: AuthoringAlliance;
  /** the next path's zone settings, in the preview frame. */
  avoidance?: PathAvoidance;
  /** the footprint the run's own commands give the drive, when they extend the robot. */
  extension?: RobotExtensionSpec | null;
  /** the limits the drive plans at; the robot's defaults when absent. */
  limits?: Pick<MotionLimits, "maxV" | "maxA" | "maxC">;
  /** where the route before hands the robot over still moving (flowJoins.ts). */
  entry?: PlanExit;
  /** the route the drive ends moving into, and the join's turn cap. */
  flowOut?: { capMps: number; next: RoutedPlanRequest; withEntry?: boolean };
}

/**
 * the turning rate of a turn in place: the configured angular velocity, under the
 * core's mecanum cap of max velocity / k. Zero leaves the configured rate unlimited.
 */
export function turnInPlaceVelocityRadS(config: RobotConfig, angularVelocityRadS: number, maxVelocityMps: number): number {
  const cap = mecanumAngularVelocityCapRadS(config, maxVelocityMps);
  if (!Number.isFinite(cap)) return angularVelocityRadS;
  return Number.isFinite(angularVelocityRadS) && angularVelocityRadS > 0 ? Math.min(angularVelocityRadS, cap) : cap;
}

/**
 * the angular acceleration of a turn in place: the configured limit, under the core's
 * mecanum cap of max acceleration / k. Zero leaves the configured limit unlimited.
 */
export function turnInPlaceAccelerationRadS2(config: RobotConfig, angularAccelerationRadS2: number, maxAccelerationMps2: number): number {
  const cap = mecanumAngularAccelerationCapRadS2(config, maxAccelerationMps2);
  if (!Number.isFinite(cap)) return angularAccelerationRadS2;
  return Number.isFinite(angularAccelerationRadS2) && angularAccelerationRadS2 > 0 ? Math.min(angularAccelerationRadS2, cap) : cap;
}

/**
 * the routed inputs of a connection that drives somewhere, two waypoints from
 * the previous route's end pose to the next path's start pose.
 */
export function connectorInputs(connection: RouteConnection & { from: NonNullable<RouteConnection["from"]> },
  context: ConnectorPlanContext): RoutedPlanInputs {
  const config = useRobotStore.getState().config;
  const limits = context.limits ?? plannedPathLimits(useSettingsStore.getState(), config);
  const { from, to } = connection;
  const waypoints: Waypoint[] = [
    { x: from.xM, y: from.yM, heading: { fixedRad: from.headingRad ?? to.headingRad } },
    { x: to.xM, y: to.yM, heading: { fixedRad: to.headingRad } },
  ];
  return {
    waypoints,
    ...(context.extension ? { footprint: previewFootprint(waypoints, undefined, [null, context.extension]) } : {}),
    maxV: limits.maxV, maxA: limits.maxA, maxC: limits.maxC, robotLimits: true,
    ...drivetrainPlanInputs(config), origin: context.origin,
    avoidZones: context.avoidance?.avoidZones, disableZones: context.avoidance?.disableZones,
    enableZones: context.avoidance?.enableZones,
    ...(context.entry ? { entry: context.entry } : {}),
    // a connecting drive is built as the robot reaches it and flows in before
    // it negotiates its own exit
    ...(context.flowOut ? { flowOut: { ...context.flowOut, withEntry: true } } : {}),
  };
}

/** plan a connection whose start is known; throws what the planner throws. */
export async function planConnector(planner: PlannerService, connection: RouteConnection & { from: NonNullable<RouteConnection["from"]> },
  context: ConnectorPlanContext): Promise<RoutedPreviewResult> {
  const config = useRobotStore.getState().config;
  const limits = context.limits ?? plannedPathLimits(useSettingsStore.getState(), config);
  const { from, to } = connection;
  const fromHeading = from.headingRad ?? to.headingRad;
  if (turnsInPlace(connection)) {
    const angular = plannedAngularLimits(config);
    return { plan: turnInPlacePlan(to.xM, to.yM, fromHeading, to.headingRad,
      turnInPlaceVelocityRadS(config, angular.maxAngularVelocityRadS, limits.maxV),
      turnInPlaceAccelerationRadS2(config, angular.maxAngularAccelerationRadS2, limits.maxA)), routed: true };
  }
  return planPreviewRouted(planner, connectorInputs(connection, context));
}
