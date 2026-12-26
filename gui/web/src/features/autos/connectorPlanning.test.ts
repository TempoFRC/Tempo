import { afterEach, describe, expect, it } from "vitest";
import { planConnector } from "./connectorPlanning";
import type { RouteConnection } from "./routeSummary";
import type { PlannerService } from "../../planner/types";
import { DEFAULT_ROBOT, useRobotStore, type RobotConfig } from "../robot/robotStore";
import { useSettingsStore } from "../settings/settingsStore";
import { quantize } from "../../units/precision";

const robot = useRobotStore.getState().config;
const settings = useSettingsStore.getState();

afterEach(() => {
  useRobotStore.setState({ config: robot });
  useSettingsStore.setState({ maxV: settings.maxV, maxA: settings.maxA, maxC: settings.maxC, autoPathLimits: settings.autoPathLimits });
});

// a turn in place never reaches the planner.
const planner = {} as PlannerService;

const quarterTurn = {
  nodeId: "next", routeNodeId: "next", composerId: "next", toName: "Next",
  to: { xM: 2, yM: 3, headingRad: Math.PI / 2 },
  from: { xM: 2, yM: 3, headingRad: 0 }, fromName: "Previous",
  distanceM: 0, headingRad: Math.PI / 2,
} satisfies RouteConnection;

// a 0.7 m x 0.5 m frame in 0.1 m front and back and 0.05 m side bumpers: a 0.9 m x 0.6 m
// footprint with square corners, whose half length plus half width gives k = 0.75 m
// without wheel offsets.
function configure(patch: Partial<RobotConfig>, maxV: number): void {
  useRobotStore.setState({ config: { ...structuredClone(DEFAULT_ROBOT), drivetrain: { length: "0.7 m", width: "0.5 m" },
    bumper: { ...structuredClone(DEFAULT_ROBOT.bumper), front: "0.1 m", back: "0.1 m", left: "0.05 m", right: "0.05 m" },
    maxAngularVelocityRadS: 10, maxAngularAccelerationRadS2: 0, autoAngularLimits: { velocity: false, acceleration: false }, ...patch } });
  useSettingsStore.setState({ maxV, maxA: 3, maxC: 5, autoPathLimits: { maxV: false, maxA: false, maxC: false } });
}

/** a quarter turn's time at rate `omega` under angular acceleration `alpha` (0 for none). */
function quarterTurnS(omega: number, alpha = 0): number {
  const angle = Math.PI / 2;
  if (!(alpha > 0)) return angle / omega;
  return angle < omega * omega / alpha ? 2 * Math.sqrt(angle / alpha) : angle / omega + omega / alpha;
}

async function turnDuration(): Promise<number> {
  return (await planConnector(planner, quarterTurn, { origin: "blue" })).plan.duration;
}

describe("turn-in-place connector", () => {
  it("caps a mecanum turn at max velocity / k, k from the bumper footprint without wheel offsets", async () => {
    // 1.5 m/s / 0.75 m caps the turn at 2 rad/s, under the 10 rad/s limit.
    configure({ drivetrainType: "mecanum" }, 1.5);
    expect(await turnDuration()).toBeCloseTo(quarterTurnS(2, 3 / 0.75), 9);
  });

  it("takes k from stated wheel offsets", async () => {
    // largest |x| + |y| = 0.3 + 0.2 = 0.5 m: 2 m/s caps the turn at 4 rad/s.
    configure({ drivetrainType: "mecanum", mecanumWheelOffsets: true,
      modules: DEFAULT_ROBOT.modules.map((wheel, index) => ({ ...wheel, x: index < 2 ? "0.3 m" : "-0.25 m", y: index % 2 ? "-0.2 m" : "0.2 m" })) }, 2);
    expect(await turnDuration()).toBeCloseTo(quarterTurnS(4, 3 / 0.5), 9);
  });

  it("keeps the configured rate when it is under the cap", async () => {
    // 15 m/s / 0.75 m = 20 rad/s, above the 10 rad/s limit.
    configure({ drivetrainType: "mecanum" }, 15);
    expect(await turnDuration()).toBeCloseTo(quarterTurnS(10, 3 / 0.75), 9);
  });

  it("caps an unlimited mecanum angular velocity", async () => {
    configure({ drivetrainType: "mecanum", maxAngularVelocityRadS: 0 }, 1.5);
    expect(await turnDuration()).toBeCloseTo(quarterTurnS(2, 3 / 0.75), 9);
  });

  it("takes k from a rounded bumper outline", async () => {
    // 0.1 m corner radius: k = 0.55 + 0.1 sqrt(2) m, so 1.5 m/s caps the turn at 1.5 / k.
    configure({ drivetrainType: "mecanum" }, 1.5);
    const config = useRobotStore.getState().config;
    useRobotStore.setState({ config: { ...config, bumper: { ...config.bumper, style: "round", radius: "0.1 m" } } });
    const k = 0.55 + 0.1 * Math.SQRT2;
    // the robot-wide limits the turn plans under are held to 1e-4
    expect(await turnDuration()).toBeCloseTo(quarterTurnS(Math.min(1.5 / k, quantize(1.5 / k, 4)), Math.min(3 / k, quantize(3 / k, 4))), 9);
  });

  it("caps an unlimited mecanum angular acceleration at max acceleration / k", async () => {
    // 3 m/s^2 / 0.75 m = 4 rad/s^2 with the configured limit unset (0).
    configure({ drivetrainType: "mecanum" }, 1.5);
    expect(await turnDuration()).toBeCloseTo(quarterTurnS(2, 4), 9);
    expect(await turnDuration()).toBeGreaterThan(quarterTurnS(2));
  });

  it("keeps a configured angular acceleration under the cap", async () => {
    configure({ drivetrainType: "mecanum", maxAngularAccelerationRadS2: 2 }, 1.5);
    expect(await turnDuration()).toBeCloseTo(quarterTurnS(2, 2), 9);
  });

  it("caps a configured angular acceleration above max acceleration / k", async () => {
    configure({ drivetrainType: "mecanum", maxAngularAccelerationRadS2: 50 }, 1.5);
    expect(await turnDuration()).toBeCloseTo(quarterTurnS(2, 4), 9);
  });

  it("leaves a swerve turn at the configured rate, under the angular acceleration the robot derives", async () => {
    // no angular acceleration is stated, so robot code takes the one 3 m/s^2 gives: through the
    // mean module offset against the 0.9 m x 0.6 m bumper outline's plate, a r / k^2
    configure({ drivetrainType: "swerve" }, 2);
    const alpha = quantize(3 * Math.hypot(0.279, 0.279) / ((0.9 ** 2 + 0.6 ** 2) / 12), 4);
    expect(await turnDuration()).toBeCloseTo(quarterTurnS(10, alpha), 9);
  });
});

describe("connecting-drive limits", () => {
  it("drives a mecanum turn in place under the velocity it is given", async () => {
    // 0.75 m/s / 0.75 m caps the turn at 1 rad/s where the robot's 1.5 m/s would give 2.
    configure({ drivetrainType: "mecanum" }, 1.5);
    const limited = await planConnector(planner, quarterTurn,
      { origin: "blue", limits: { maxV: 0.75, maxA: 3, maxC: 5 } });
    expect(limited.plan.duration).toBeCloseTo(quarterTurnS(1, 3 / 0.75), 9);
  });
});
