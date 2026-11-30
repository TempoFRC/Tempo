import { useSettingsStore } from "../settings/settingsStore";
import { describe, expect, it } from "vitest";
import { connectionFinder, connectionNote, connectorTitle, turnInPlacePlan, turnsInPlace } from "./connectors";
import type { RouteConnection } from "./routeSummary";
import { interpAtTime } from "../../canvas/path/trajectory";

const connection = (over: Partial<RouteConnection> = {}): RouteConnection => ({
  nodeId: "depot", routeNodeId: "depot", composerId: "depot-run", toName: "Depot Run",
  to: { xM: 1.55, yM: 6.7, headingRad: 0 },
  from: { xM: 8, yM: 2.9, headingRad: null }, fromName: "Back Out",
  distanceM: Math.hypot(8 - 1.55, 6.7 - 2.9), headingRad: 0,
  ...over,
});

describe("connection notes", () => {
  it("says how far the robot drives and from where", () => {
    expect(connectionNote(connection())).toBe("Drives 7.49 m from Back Out's end to this path's start first.");
    expect(connectorTitle(connection(), true)).toBe("Drives to Depot Run's start");
    expect(connectorTitle(connection(), false)).toBe("Drives to Depot Run's start (not planned)");
  });

  it("says a turn in place when only the heading differs", () => {
    const turn = connection({ from: { xM: 1.55, yM: 6.7, headingRad: Math.PI / 2 }, distanceM: 0, headingRad: Math.PI / 2 });
    expect(turnsInPlace(turn)).toBe(true);
    expect(connectionNote(turn)).toBe("Turns 90° to this path's start heading first.");
    expect(connectorTitle(turn, true)).toBe("Turns to Depot Run's start heading");
  });

  it("says the start is unknown after a step that leaves the robot somewhere unknown", () => {
    const unknown = connection({ from: null, fromName: null, distanceM: null, headingRad: null });
    expect(turnsInPlace(unknown)).toBe(false);
    expect(connectionNote(unknown)).toBe("Drives from wherever the previous step leaves the robot to this path's start first.");
  });

  it("names the path a nested-auto step leads into", () => {
    expect(connectionNote(connection({ nodeId: "nested-step", routeNodeId: "inner" })))
      .toBe("Drives 7.49 m from Back Out's end to Depot Run's start first.");
  });
});

describe("connectionFinder", () => {
  it("finds a path step's own connection anywhere, and a nested-auto step's only inside that step", () => {
    const own = connection({ nodeId: "x", routeNodeId: "x" });
    const first = connection({ nodeId: "n1", routeNodeId: "inner" });
    const second = connection({ nodeId: "n2", routeNodeId: "inner" });
    const at = connectionFinder([own, first, second]);
    expect(at("x", [])).toBe(own);
    expect(at("x", ["n1"])).toBe(own);
    expect(at("inner", ["n1"])).toBe(first);
    expect(at("inner", ["outer", "n2"])).toBe(second);
    expect(at("inner", [])).toBeUndefined();
  });
});

describe("turnInPlacePlan", () => {
  it("accelerates and brakes at the angular limits along the shortest arc", () => {
    // 90 deg at 2 rad/s and 4 rad/s^2: 0.5 s ramps and a cruise, pi/4 + 0.5 s in all.
    const plan = turnInPlacePlan(3, 4, 0, Math.PI / 2, 2, 4);
    expect(plan.duration).toBeCloseTo(Math.PI / 4 + 0.5, 9);
    const end = interpAtTime(plan, plan.duration);
    expect([end.x, end.y]).toEqual([3, 4]);
    expect(end.heading).toBeCloseTo(Math.PI / 2, 9);
    expect(interpAtTime(plan, plan.duration / 2).heading).toBeCloseTo(Math.PI / 4, 2);
    // the short way from 170 deg to -170 deg is 20 deg, counterclockwise.
    const wrap = turnInPlacePlan(0, 0, 170 * Math.PI / 180, -170 * Math.PI / 180, 0, 4);
    expect(wrap.duration).toBeCloseTo(2 * Math.sqrt((20 * Math.PI / 180) / 4), 9);
    expect(interpAtTime(wrap, wrap.duration).heading).toBeCloseTo(190 * Math.PI / 180, 9);
  });

  it("takes no time without limits", () => {
    const plan = turnInPlacePlan(1, 1, 0, 1, 0, 0);
    expect(plan).toMatchObject({ count: 1, duration: 0 });
    expect(interpAtTime(plan, 0).heading).toBe(1);
  });
});

beforeEach(() => useSettingsStore.setState({ units: "m", angularUnit: "deg", massUnit: "kg" }));
