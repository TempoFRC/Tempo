import { describe, expect, it } from "vitest";
import { parseProblem, pathProblems, planProblems } from "./pathProblems";
import type { Waypoint } from "./pathEditorStore";

const text = (message: unknown) => String(message);

describe("pathProblems", () => {
  it("lists each message once, errors before warnings", () => {
    const problems = pathProblems([
      { id: "a", message: "Set a fixed start heading", waypoint: 0, soft: true },
      { id: "b", message: "Waypoint 2 is off the field", waypoint: 2 },
      { id: "c", message: "Waypoint 2 is off the field", waypoint: 2 },
    ], text);
    expect(problems.map((p) => [p.kind, p.text])).toEqual([["error", "Waypoint 2 is off the field"], ["warning", "Set a fixed start heading"]]);
  });

  it("offers Show for a waypoint's problem and Fix for a command or sensor name", () => {
    const [show, fixEvent, fixSensor] = pathProblems([
      { id: "show", message: "off the field", path: "waypoints.1" },
      { id: "event", message: "Intake has no C++ code name", path: "waypoints.2.events.0.name", waypoint: 2 },
      { id: "sensor", message: "Has piece has no code name", path: "sensors.piece.codeRefs.java" },
    ], text);
    expect(show.action).toEqual({ kind: "show", waypoint: 1 });
    expect(fixEvent.action).toEqual({ kind: "fix", path: "waypoints.2.events.0.name" });
    expect(fixSensor.action).toEqual({ kind: "fix", path: "sensors.piece.codeRefs.java" });
  });

  it("adds the emitter's refusals the path's issues do not already list", () => {
    const problems = pathProblems([{ id: "a", message: "same" }], text, [],
      [{ id: "e1", message: "same" }, { id: "e2", message: "advice", soft: true }]);
    expect(problems.map((p) => p.text)).toEqual(["same", "advice"]);
  });

  it("names a parse error by its line, and a draft the store marks invalid without one", () => {
    expect(parseProblem({ line: 4, message: "Expected )" }, text, true)?.text).toBe("Line 5: Expected )");
    expect(parseProblem(null, text, true)?.text).toBe("The code does not parse.");
    expect(parseProblem(null, text, false)).toBeNull();
  });
});

describe("planProblems", () => {
  const waypoints: Waypoint[] = [
    { x: 0, y: 0, heading: { fixedRad: 0 } },
    { x: 2, y: 0, heading: "any", bias: { dirRad: 0, reachM: 1 } },
    { x: 4, y: 0, heading: "any" },
  ];

  it("names a shortened bias and its reason, with Show on its waypoint", () => {
    const [problem] = planProblems({ biasReaches: [Number.NaN, 0.4, Number.NaN], biasReasons: ["", "would hit the hub", ""] }, waypoints);
    expect(problem).toMatchObject({ kind: "warning", text: "Bias at Waypoint 1 shortened to clear the hub", action: { kind: "show", waypoint: 1 } });
  });

  it("reads the plan's other warnings in waypoint words", () => {
    const [problem] = planProblems({ warnings: ["Leg 2: the route clips the depot."] }, waypoints);
    expect(problem).toMatchObject({ text: "Waypoint 2: the route clips the depot.", waypoint: 2 });
  });

  it("lists nothing without a current plan", () => {
    expect(planProblems(null, waypoints)).toEqual([]);
  });
});
