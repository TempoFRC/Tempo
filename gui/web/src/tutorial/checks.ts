import { measurement, quantityText, type QuantityText } from "../units/measurements";
import type { PathProject } from "../workspace/projectStore";
import type { PlanResult } from "../planner/types";
import { sampleAt, interpAtTime } from "../canvas/path/trajectory";
import { pathLegLimits } from "../features/paths/pathLimits";
import { biasUse, validBias } from "../features/paths/bias";
import { DESTINATION, type Check } from "./lessons";
import { useSettingsStore } from "../features/settings/settingsStore";
import { matchesPracticeQuantity, practiceQuantity } from "./quantities";
import type { QuantityEvidence } from "./quantityEvidence";

const near = (a: number, b: number, tolerance = 0.02) => Math.abs(a - b) <= tolerance;
export const needsReplay = (check: Check) => check === "play" || check.endsWith("-played");

/** Checks read authored intent and the accepted plan, never generated source spelling. */
export function checkIssue(path: PathProject, check: Check, plan: PlanResult | null, quantities: QuantityEvidence = {}): QuantityText | null {
  const target = (id: string, value: number, unit: string) => quantities[id] ?? practiceQuantity(value, unit, useSettingsStore.getState());
  const matches = (actual: number, id: string, value: number, unit: string) => matchesPracticeQuantity({ value: actual, unit }, target(id, value, unit));
  const middle = path.waypoints[1], end = path.waypoints.at(-1);
  if (!middle || !end) return "Restore at least a start and a destination. Undo or Reset lesson can help.";
  if (check === "add-point") return path.waypoints.length === 3 ? null : "Add one waypoint for three points in total.";
  if (check === "destination" || check === "destination-played") {
    if (path.waypoints.length !== 3) return "This route needs three points. Add waypoint or Undo restores the count.";
    if (check === "destination" ? !matches(end.x, "place-x", 9.5, "m") || !matches(end.y, "place-y", 6, "m")
      : end.x < DESTINATION.minX || end.x > DESTINATION.maxX || end.y < DESTINATION.minY || end.y > DESTINATION.maxY)
      return quantityText`Set Waypoint 2 to X ${target("place-x", 9.5, "m")}, Y ${target("place-y", 6, "m")}.`;
  }
  if (check === "heading" || check === "heading-played") {
    if (typeof middle.heading !== "object" || !("fixedRad" in middle.heading) || !matchesPracticeQuantity({ value: middle.heading.fixedRad, unit: "rad" }, target("arrival-angle", 90, "deg")))
      return quantityText`Set Waypoint 1 Heading to Angle, Rotation ${target("arrival-angle", 90, "deg")}.`;
    if (plan && check === "heading-played" && !near(sampleAt(plan, plan.count - 1).heading, middle.heading.fixedRad, 0.05))
      return quantityText`The current plan has not reached the ${target("arrival-angle", 90, "deg")} heading.`;
  }
  if (check === "aim-played") {
    if (typeof middle.heading !== "object" || !("facePoint" in middle.heading)
      || !matches(middle.heading.facePoint.x, "aim-x", 8, "m") || !matches(middle.heading.facePoint.y, "aim-y", 7, "m"))
      return quantityText`Set Heading to Point, with {heading.face} X ${target("aim-x", 8, "m")}, Y ${target("aim-y", 7, "m")}.`;
    if (plan) {
      const last = sampleAt(plan, plan.count - 1);
      const expected = Math.atan2(middle.heading.facePoint.y - last.y, middle.heading.facePoint.x - last.x);
      if (Math.abs(Math.atan2(Math.sin(last.heading - expected), Math.cos(last.heading - expected))) > 0.05)
        return "Wait for a plan that faces the selected field point at arrival.";
    }
  }
  if (check === "bias" || check === "bias-played") {
    const bias = validBias(middle.bias);
    if (!bias) return "Drag a handle on Waypoint 1 to set a {shape.bias:lower}.";
    if (plan && check === "bias-played" && biasUse(plan, 1, bias.reachM)?.usedM === 0)
      return "The plan left this {shape.bias:lower} out to clear an obstacle. Drag the handle somewhere clear.";
  }
  if (check === "bias-cleared" && middle.bias) return "Double-click a handle on Waypoint 1 to clear its {shape.bias:lower}.";
  if (["speed", "inherit", "speed-played"].includes(check)) {
    if (!matches(middle.maxVel ?? 0, "set-speed", 3, "m/s") || middle.inheritLimits || middle.preset)
      return quantityText`Set Waypoint 1 Speed to Custom, Velocity ${target("set-speed", 3, "m/s")}.`;
    if (check !== "speed" && (path.waypoints.length !== 3 || !end.inheritLimits
      || !matches(pathLegLimits(path)[2].maxV, "set-speed", 3, "m/s"))) return "Select Waypoint 2 and choose Same as Waypoint 1.";
    if (plan && check === "speed-played") {
      for (let i = 0; i < plan.count; i++) if (sampleAt(plan, i).speed > middle.maxVel! + 0.02) return quantityText`The current plan still exceeds ${measurement(middle.maxVel!, "m/s")}. Wait for replanning.`;
    }
  }
  if (["through-played", "through-slow-played", "through-fast-played", "stop-played", "wait-played"].includes(check)) {
    if (path.waypoints.length !== 3) return "Keep three waypoints to compare the middle arrival.";
    const kind = middle.junction?.type ?? "smooth";
    const required = check.startsWith("through-") ? "smooth" : check === "stop-played" ? "stop" : "wait";
    if (kind !== required) return `Set Waypoint 1 Arrival to ${required === "smooth" ? "{arrival.through}" : required === "stop" ? "Stop" : "{arrival.pause}"}.`;
    if (required === "wait" && (middle.junction?.type !== "wait" || !near(middle.junction.seconds, 1))) return "Set the wait to 1 second.";
    if (check === "through-slow-played" && (middle.junction?.type !== "smooth" || !near(middle.junction.fraction ?? 1, 0.5))) return "Set {arrival.passing} to 50%.";
    if (check === "through-fast-played" && (middle.junction != null && (middle.junction.type !== "smooth" || !near(middle.junction.fraction ?? 1, 1)))) return "Set {arrival.passing} to 100%.";
    const t = plan?.waypointTimes?.[1];
    if (plan && t == null) return "Wait for a plan with waypoint arrival timing.";
    if (plan && t != null) {
      const speed = interpAtTime(plan, t).speed;
      if (required === "smooth" && speed < 0.1) return "This plan stops at the middle. Restore the lesson route to compare THROUGH.";
      if (required !== "smooth" && speed > 0.1) return "Wait for a plan that stops at Waypoint 1.";
      if (required === "wait" && (plan.waypointDepartures?.[1] ?? t) - t < 0.98) return "The current plan has not included the one-second hold yet.";
    }
  }
  if (["event", "event-played", "after-played"].includes(check)) {
    if (!middle.events?.some((event) => event.name === "Collect" && event.phase === "at" && near(event.fraction ?? 0, 0.5, 0.005)))
      return "Keep Collect on the way to Waypoint 1 with When At and position 50%.";
    if (check === "after-played" && !middle.events.some((event) => event.name === "Stow" && event.phase === "after"))
      return "Add Stow to Waypoint 1's Commands and keep its timing After arriving. Keep Collect at 50%.";
  }
  if (needsReplay(check) && plan) {
    const final = sampleAt(plan, plan.count - 1);
    if (Math.hypot(final.x - end.x, final.y - end.y) > 0.03) return "The accepted plan does not reach the current destination.";
  }
  return null;
}
