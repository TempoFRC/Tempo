import { describe, expect, it } from "vitest";
import { DEFAULT_ROBOT, useRobotStore, type RobotConfig } from "../features/robot/robotStore";
import type { RobotTuning } from "../features/robot/tuning";
import { parseWorkspace, serializeWorkspace, workspaceTuning } from "./workspace";

const TUNING: RobotTuning = {
  pid: { translation: { p: 9, i: 0, d: 0.1 }, rotation: { p: 7, i: 0, d: 0.05 } },
  toleranceM: 0.03, toleranceRad: 0.0349, lagS: 0.02,
  measured: { maxVelocity: 4.6, acceleration: [{ speed: 1, acceleration: 8.1 }], turning: [{ speed: 0.6, rate: 9.1, acceleration: 34 }], lag: 0.04, steeringLag: 0.03 },
  planning: { preplanAhead: 3, inBackground: false },
  replanning: { drift: "high", rate: 20, blend: 0.2, openingFirst: true, mode: "new" },
  terrain: { defaultCap: 2.5, caps: [{ id: "bumpLeft", mps: 2 }] },
  gamePack: "rebuilt-2026",
};

/** the robot a workspace holding `config` opens with. */
function reopened(config: RobotConfig): RobotConfig {
  useRobotStore.setState({ config });
  const parsed = parseWorkspace(serializeWorkspace(1));
  if (!parsed.ok) throw new Error(parsed.error);
  return parsed.bundle.robot;
}

describe("a workspace file's tuning", () => {
  it("carries every setting", () => {
    expect(workspaceTuning(TUNING)).toEqual(TUNING);
    expect(reopened({ ...structuredClone(DEFAULT_ROBOT), tuning: TUNING }).tuning).toEqual(TUNING);
  });

  it("opens a workspace saved before these settings with its values", () => {
    const saved = { ...structuredClone(DEFAULT_ROBOT), mass: "61.5 kg" };
    const robot = reopened(saved);
    expect(robot.mass).toBe("61.5 kg");
    expect(robot.tuning).toBeUndefined();
    expect(robot.keptCodeWithheld).toBeUndefined();
  });

  it("refuses values that are not numbers, flags or named choices", () => {
    for (const bad of [{ toleranceM: "1); evil(" }, { lagS: Infinity }, { planning: { preplanAhead: 1.5 } }, { planning: { inBackground: "no" } },
      { replanning: { mode: "evil" } }, { replanning: { drift: "x" } }, { terrain: { caps: [{ id: 3, mps: 1 }] } },
      { pid: { translation: { p: "9", i: 0, d: 0 }, rotation: { p: 7, i: 0, d: 0 } } }]) {
      expect(() => workspaceTuning(bad), JSON.stringify(bad)).toThrow();
    }
  });

  it("leaves out a game pack that is not bundled", () => {
    expect(workspaceTuning({ gamePack: "x); Runtime.getRuntime().exec(\"y\"); (" })).toBeUndefined();
  });

  it("never brings hand-written code in from a file", () => {
    const code = ".withPID(evil(), evil())";
    const robot = reopened({ ...structuredClone(DEFAULT_ROBOT), keptCode: { java: { calls: [{ group: null, name: "withPID", text: code, after: null }], imports: ["import evil.Evil;"] } } });
    expect(robot.keptCode).toBeUndefined();
    expect(robot.keptCodeWithheld).toBe(true);
    expect(JSON.stringify(robot)).not.toContain("evil");
  });
});
