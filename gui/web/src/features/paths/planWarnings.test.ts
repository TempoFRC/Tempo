import { expect, test } from "vitest";
import { BIAS_WARNING } from "./bias";
import { LOCK_WARNINGS } from "./rotationLocks";
import { connectorWarning, waypointWarning, waypointWarningText, withoutNoRouteLabel } from "./planWarnings";

test("the core's Leg N prefix reads as the waypoint the drive ends at, alone or after a drive's label", () => {
  expect(waypointWarning(BIAS_WARNING.replace("{leg}", "3")))
    .toBe("Waypoint 3: the bias at this waypoint would collide, so the path routes around it without the bias.");
  expect(waypointWarning(`Pickup: ${LOCK_WARNINGS.aimInLock.replace("{leg}", "2")}`))
    .toBe("Pickup: Waypoint 2: an aim is inside a Rotation Lock; the Lock wins and the aim does not turn the robot until a Rotation Key.");
});

test("every core warning the editor knows reads without the word leg", () => {
  for (const warning of [BIAS_WARNING, ...Object.values(LOCK_WARNINGS)])
    expect(waypointWarning(warning.replace("{leg}", "1"))).not.toMatch(/\blegs?\b/i);
  expect(waypointWarning(LOCK_WARNINGS.lockSlowed.replace("{leg}", "1")))
    .toBe("Waypoint 1: the turn after a Rotation Key could not fit at the speed the robot carries on; the robot slows to a stop there.");
});

test("other messages and the quantities inside a warning stay as they are", () => {
  expect(waypointWarning("The preview ignores obstacles.")).toBe("The preview ignores obstacles.");
  const quantity = { value: 0.5, unit: "m", precision: 2 };
  expect(waypointWarningText(["Leg 4: comes ", quantity, " from the wall."])).toEqual(["Waypoint 4: comes ", quantity, " from the wall."]);
});

test("a run of drives reads as its waypoints", () => {
  expect(waypointWarning("no route: legs 1-2 cannot be connected with this robot footprint"))
    .toBe("no route: Waypoints 1-2 cannot be connected with this robot footprint");
});

test("a reason drops the core's no-route label, alone or after a drive's label, and starts its clause with a capital", () => {
  expect(withoutNoRouteLabel("no route: Waypoints 1-2 cannot be connected with this robot footprint"))
    .toBe("Waypoints 1-2 cannot be connected with this robot footprint");
  expect(withoutNoRouteLabel("Score: no route: point-facing junction clearance did not settle"))
    .toBe("Score: Point-facing junction clearance did not settle");
  expect(withoutNoRouteLabel("Required terrain target is blocked")).toBe("Required terrain target is blocked");
  const quantity = { value: 0.5, unit: "m", precision: 2 };
  expect(withoutNoRouteLabel(["no route: comes ", quantity, " short"])).toEqual(["Comes ", quantity, " short"]);
});

test("a connecting drive names no waypoint of its own", () => {
  expect(connectorWarning(LOCK_WARNINGS.headingInLock.replace("{leg}", "1")))
    .toBe("a rotation target or waypoint heading is inside a Rotation Lock; the Lock wins and the heading is ignored.");
  expect(connectorWarning("no route: legs 1-1 cannot be connected with this robot footprint"))
    .toBe("no route: the drive cannot be connected with this robot footprint");
  // labelled, it then passes through the waypoint mapping unchanged.
  const labelled = `Drive to Score's start: ${connectorWarning(BIAS_WARNING.replace("{leg}", "1"))}`;
  expect(waypointWarning(labelled)).toBe(labelled);
});

test("a drive whose headings have no plan reads as its waypoint", () => {
  const reason = "no route: leg 2 has a clear path but not with its rotation target and Rotation Lock. Move or remove one of them.";
  expect(waypointWarning(reason))
    .toBe("no route: Waypoint 2 has a clear path but not with its rotation target and Rotation Lock. Move or remove one of them.");
  expect(connectorWarning(reason.replace("leg 2", "leg 1")))
    .toBe("no route: the drive has a clear path but not with its rotation target and Rotation Lock. Move or remove one of them.");
});
