// A planner limit of zero or below is not a slow plan, it is no plan: the core
// answered maxV = 0 and maxV = -5 with a 1650 s trajectory and the editor
// showed it without complaint. The bindings refuse such a value, so the field
// snaps back to the number it had rather than the store learning nonsense.
// (The path's own limits are plain controls; see PathProperties.test.)
import { describe, it, expect, vi } from "vitest";
import { DRIVETRAIN_BINDINGS, type RobotFormCtx } from "./drivetrain";
import { DEFAULT_ROBOT } from "../robotStore";

const REFUSED = ["0", "-5", "-0.01", "abc", "", "NaN", "Infinity"];

describe("planner limit bindings", () => {
  it("refuse the robot's default constraints the same way", () => {
    const defaults = DRIVETRAIN_BINDINGS.filter((b) => b.key.startsWith("constraints."));
    expect(defaults).toHaveLength(3);
    for (const binding of defaults) {
      const updateConstraints = vi.fn();
      const ctx = {
        cfg: structuredClone(DEFAULT_ROBOT), set: () => {}, setDt: () => {},
        constraints: { maxV: 4.5, maxA: 3, maxC: 8.1 }, updateConstraints,
      } as unknown as RobotFormCtx;
      for (const value of REFUSED) binding.write(ctx, value);
      expect(updateConstraints, `${binding.key} accepted a non-positive limit`).not.toHaveBeenCalled();
      binding.write(ctx, "3.25");
      expect(updateConstraints).toHaveBeenCalledWith({ [binding.key.replace("constraints.", "")]: 3.25 });
    }
  });
});
