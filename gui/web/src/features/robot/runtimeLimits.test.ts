// The expected numbers are what robotpy-tempo 0.9.0 resolves from the config the editor
// generates for each robot (config_handle(...).speed(level) and .angular()), on RobotPy
// 2026.2.2 unless a test names another release.
import { afterEach, describe, expect, it } from "vitest";
import { robotConfigCode } from "./code/robotCodegen";
import { pathLimitsForCode, type DefaultPathLimits } from "./defaultLimits";
import { setProjectWpilib } from "./deriveConstraints";
import { DEFAULT_ROBOT, type RobotConfig } from "./robotStore";
import { plannedAngularLimits, plannedPathLimits, runtimeLimits } from "./runtimeLimits";

const CALCULATED: DefaultPathLimits = { maxV: 4.5, maxA: 3, maxC: 8.1, autoPathLimits: true };
const custom = (limits: Partial<Record<"maxV" | "maxA" | "maxC", number>>): DefaultPathLimits => ({ ...CALCULATED, ...limits,
  autoPathLimits: { maxV: limits.maxV === undefined, maxA: limits.maxA === undefined, maxC: limits.maxC === undefined } });
const robot = (patch: Partial<RobotConfig> = {}): RobotConfig => ({ ...structuredClone(DEFAULT_ROBOT), ...patch });

function expectLevel(actual: { maxV: number; maxA: number; maxC: number; maxOmega?: number; maxAlpha?: number }, expected: number[]) {
  const [maxV, maxA, maxC, maxOmega = 0, maxAlpha = 0] = expected;
  expect(actual.maxV).toBeCloseTo(maxV, 3);
  expect(actual.maxA).toBeCloseTo(maxA, 3);
  expect(actual.maxC).toBeCloseTo(maxC, 3);
  expect(actual.maxOmega ?? 0).toBeCloseTo(maxOmega, 3);
  expect(actual.maxAlpha ?? 0).toBeCloseTo(maxAlpha, 3);
}

afterEach(() => setProjectWpilib(null));

describe("the limits robot code resolves from the generated config", () => {
  it("gives the hardware's levels and angular caps where nothing is stated", () => {
    const limits = runtimeLimits(robot(), CALCULATED);
    expectLevel(limits.levels.FULL, [5.0416, 8.8192, 8.8192]);
    expectLevel(limits.levels.CAREFUL, [4.7895, 7.9373, 7.9373]);
    // HALF and CRAWL share the turn limits too; the library's leave the derived ones whole
    expectLevel(limits.levels.HALF, [2.5208, 4.4096, 4.4096, 6.3888, 15.3006]);
    expectLevel(limits.levels.CRAWL, [1.2604, 2.2048, 2.2048, 3.1944, 7.6503]);
    expect(limits.sharesTurnLimits).toBe(false);
    expect(plannedAngularLimits(robot(), CALCULATED)).toEqual({ maxAngularVelocityRadS: 12.7776, maxAngularAccelerationRadS2: 30.6012 });
    expect(limits.lowered).toEqual({});
  });

  it("builds every level from the team's default limits", () => {
    const limits = runtimeLimits(robot(), custom({ maxV: 3 }));
    expectLevel(limits.levels.FULL, [3, 8.8192, 8.8192]);
    expectLevel(limits.levels.CAREFUL, [3, 7.9373, 7.9373]);
    expectLevel(limits.levels.HALF, [1.5, 4.4096, 4.4096, 3.8017, 15.3006]);
    expectLevel(limits.levels.CRAWL, [0.75, 2.2048, 2.2048, 1.9008, 7.6503]);
    const all = runtimeLimits(robot(), custom({ maxV: 3.5, maxA: 2.5, maxC: 6 }));
    expectLevel(all.levels.FULL, [3.5, 2.5, 6]);
    expectLevel(all.levels.CAREFUL, [3.5, 2.5, 6]);
    expectLevel(all.levels.HALF, [1.75, 1.25, 3, 4.4353, 4.3373]);
  });

  it("holds a default limit above the hardware at the drivetrain's ceiling", () => {
    const settings = custom({ maxV: 8, maxA: 20 });
    expect(plannedPathLimits(settings, robot())).toEqual({ maxV: 5.042, maxA: 8.819, maxC: 8.819 });
    expect(runtimeLimits(robot(), settings).lowered).toEqual({ maxV: "ceiling", maxA: "ceiling" });
  });

  it("takes a stated acceleration as the centripetal limit where none is stated", () => {
    const settings = custom({ maxA: 2.5 });
    expect(plannedPathLimits(settings, robot())).toEqual({ maxV: 5.042, maxA: 2.5, maxC: 2.5 });
    expect(runtimeLimits(robot(), settings).lowered).toEqual({ maxC: "acceleration" });
    expect(plannedPathLimits(custom({ maxA: 2.5, maxC: 4 }), robot()).maxC).toBe(4);
    // an acceleration above grip leaves the centripetal limit at grip
    expect(plannedPathLimits(custom({ maxA: 20 }), robot()).maxC).toBe(8.819);
  });

  it("derives the calculated angular limits from Speed.FULL", () => {
    // 3 m/s over the 0.3946 m module radius, and the angular acceleration 2.5 m/s^2 gives
    expect(plannedAngularLimits(robot(), custom({ maxV: 3, maxA: 2.5, maxC: 4 }))).toEqual({ maxAngularVelocityRadS: 7.6033, maxAngularAccelerationRadS2: 8.6746 });
    expect(plannedAngularLimits(robot(), custom({ maxV: 3 }))).toEqual({ maxAngularVelocityRadS: 7.6033, maxAngularAccelerationRadS2: 30.6012 });
    expect(plannedAngularLimits(robot(), custom({ maxV: 3.5, maxA: 2.5, maxC: 6 }))).toEqual({ maxAngularVelocityRadS: 8.8705, maxAngularAccelerationRadS2: 8.6746 });
  });

  it("keeps a custom angular limit, lowers one above the ceiling, and takes the derived one for a blank", () => {
    const stated = (maxAngularVelocityRadS: number, maxAngularAccelerationRadS2: number) =>
      robot({ maxAngularVelocityRadS, maxAngularAccelerationRadS2, autoAngularLimits: { velocity: false, acceleration: false } });
    expect(plannedAngularLimits(stated(6, 10), CALCULATED)).toEqual({ maxAngularVelocityRadS: 6, maxAngularAccelerationRadS2: 10 });
    expectLevel(runtimeLimits(stated(6, 10), CALCULATED).levels.HALF, [2.5208, 4.4096, 4.4096, 3, 5]);
    expect(runtimeLimits(stated(6, 10), CALCULATED).sharesTurnLimits).toBe(true);
    expect(plannedAngularLimits(stated(40, 100), CALCULATED)).toEqual({ maxAngularVelocityRadS: 12.7776, maxAngularAccelerationRadS2: 30.6012 });
    expectLevel(runtimeLimits(stated(40, 100), CALCULATED).levels.HALF, [2.5208, 4.4096, 4.4096, 6.3888, 15.3006]);
    expect(robotConfigCode(stated(0, 0), "python", pathLimitsForCode(CALCULATED, stated(0, 0)))).not.toContain("max_angular");
    expect(plannedAngularLimits(stated(0, 0), CALCULATED)).toEqual({ maxAngularVelocityRadS: 12.7776, maxAngularAccelerationRadS2: 30.6012 });
  });

  it("holds the angular acceleration a set inertia gives at the bumper plate's ceiling", () => {
    const config = robot({ momentOfInertiaKgM2: 3 });
    expect(robotConfigCode(config, "python", pathLimitsForCode(CALCULATED, config))).toContain(".max_angular_acceleration(62.6355)");
    expect(plannedAngularLimits(config, CALCULATED)).toEqual({ maxAngularVelocityRadS: 12.7776, maxAngularAccelerationRadS2: 30.6012 });
    // an inertia above the plate's gives less than the ceiling and stands
    expect(plannedAngularLimits(robot({ momentOfInertiaKgM2: 9 }), CALCULATED).maxAngularAccelerationRadS2).toBeCloseTo(20.8785, 3);
  });

  it("plans to a measured 12 V speed above the motor model's free speed", () => {
    const config = robot({ driveSpeedAt12V: "5.3 m/s" });
    expect(plannedPathLimits(CALCULATED, config).maxV).toBe(5.3);
    expect(plannedAngularLimits(config, CALCULATED).maxAngularVelocityRadS).toBeCloseTo(13.4325, 3);
  });

  it("takes measured limits in place of the drive model's, under the stated ones", () => {
    const measured = robot({ tuning: { measured: { maxVelocity: 1.5, maxAcceleration: 1 } } });
    const limits = runtimeLimits(measured, CALCULATED);
    expectLevel(limits.levels.FULL, [1.5, 1, 8.8192]);
    expectLevel(limits.levels.CAREFUL, [1.425, 0.85, 7.9373]);
    expectLevel(limits.levels.HALF, [0.75, 0.5, 4.4096, 1.9008, 1.7349]);
    expect(limits.lowered).toEqual({ maxV: "measured", maxA: "measured" });
    expect(plannedAngularLimits(measured, CALCULATED).maxAngularVelocityRadS).toBeCloseTo(1.5 / Math.hypot(0.279, 0.279), 3);
    // a stated limit under the measurement stands
    expect(plannedPathLimits(custom({ maxV: 1.2 }), measured).maxV).toBe(1.2);
    // the smaller of the launch acceleration (the curve's slowest point) and the deceleration
    const curve = robot({ tuning: { measured: { maxDeceleration: 3, acceleration: [{ speed: 2, acceleration: 2 }, { speed: 0.5, acceleration: 3.5 }] } } });
    expect(plannedPathLimits(CALCULATED, curve).maxA).toBe(3);
    // measured turn limits are the robot-wide caps, which HALF shares
    const turn = robot({ tuning: { measured: { maxAngularVelocity: 5, maxAngularAcceleration: 9 } } });
    expect(plannedAngularLimits(turn, CALCULATED)).toEqual({ maxAngularVelocityRadS: 5, maxAngularAccelerationRadS2: 9 });
    expectLevel(runtimeLimits(turn, CALCULATED).levels.HALF, [2.5208, 4.4096, 4.4096, 2.5, 4.5]);
    expect(runtimeLimits(turn, CALCULATED).sharesTurnLimits).toBe(true);
  });

  it("uses the Kraken X60 models of a connected WPILib 2027 alpha-8 project", () => {
    // RobotPy 2027.0.0a8: the MK4i L3 Kraken X60 robot runs 5.272 m/s and 13.361 rad/s
    setProjectWpilib("2027.0.0a8");
    const kraken = robot({ modules: DEFAULT_ROBOT.modules.map((module) => ({ ...module, motor: "Kraken X60" })) });
    expect(plannedPathLimits(CALCULATED, kraken).maxV).toBeCloseTo(5.272, 3);
    expect(plannedAngularLimits(kraken, CALCULATED).maxAngularVelocityRadS).toBeCloseTo(13.3614, 3);
    // a custom 6.75:1 Kraken X60 (FOC) module on a 90 kg robot at 40 A: 4.559 m/s and 4.610 m/s^2
    const heavy = robot({ swervePreset: null, mass: "90 kg", slip: "40",
      modules: DEFAULT_ROBOT.modules.map((module) => ({ ...module, motor: "Kraken X60 (FOC)", gearing: "6.75" })) });
    expect(plannedPathLimits(CALCULATED, heavy)).toMatchObject({ maxV: 4.559, maxA: 4.61 });
    setProjectWpilib(null);
    expect(plannedPathLimits(CALCULATED, kraken).maxV).toBeCloseTo(5.215, 3);
  });

  it("gives a tank the speed its config states and no angular limits", () => {
    const tank = robot({ drivetrainType: "differential" });
    // a motor-limited tank's acceleration follows the 12 V speed its config states, 5.462 m/s
    // with no connected project against the page's 5.477 m/s estimate. That is no lowered limit.
    const light = robot({ drivetrainType: "differential", slip: "40", mass: "60 kg" });
    expect(plannedPathLimits(CALCULATED, light).maxA).toBeCloseTo(5.665, 3);
    expect(runtimeLimits(light, CALCULATED).lowered).toEqual({});
    const speed = Number(/\.top_speed\(([\d.]+)\)/.exec(robotConfigCode(tank, "python", pathLimitsForCode(CALCULATED, tank)))![1]);
    expect(plannedPathLimits(CALCULATED, tank).maxV).toBe(speed);
    expect(plannedAngularLimits(tank, CALCULATED)).toEqual({ maxAngularVelocityRadS: 0, maxAngularAccelerationRadS2: 0 });
    expectLevel(runtimeLimits(tank, custom({ maxV: 3 })).levels.CAREFUL, [3, 7.9373, 7.9373]);
  });

  it("takes a mecanum config's limits as stated and turns no faster than they allow", () => {
    const mecanum = robot({ drivetrainType: "mecanum", swervePreset: null,
      modules: DEFAULT_ROBOT.modules.map((module) => ({ ...module, motor: "NEO", gearing: "10.71", wheel: "3 in" })) });
    // a mecanum config carries no motor model: 8 m/s stands, and CAREFUL scales it
    const fast = runtimeLimits(mecanum, custom({ maxV: 8 }));
    expectLevel(fast.levels.FULL, [8, 8.819, 8.819]);
    expectLevel(fast.levels.CAREFUL, [6.4, 4.4095, 6.2615]);
    // 2 m/s over the 0.826 m turn radius, under the 5.1198 rad/s the config states
    expect(plannedAngularLimits(mecanum, custom({ maxV: 2 })).maxAngularVelocityRadS).toBeCloseTo(2.4213, 3);
    expect(plannedAngularLimits(mecanum, CALCULATED).maxAngularVelocityRadS).toBeCloseTo(5.1198, 3);
  });
});
