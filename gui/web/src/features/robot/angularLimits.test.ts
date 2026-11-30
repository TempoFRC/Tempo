import { quantize } from "../../units/precision";
import { beforeEach, describe, expect, it } from "vitest";
import { angularLimitSources, angularLimitsIssue, configuredAngularLimits } from "./angularLimits";
import { deriveConstraintDetails, deriveConstraints } from "./deriveConstraints";
import { DEFAULT_ROBOT, migrateRobot, useRobotStore } from "./robotStore";
import { calculatedWheelCof, configuredWheelCof, wheelTreadPatch } from "./wheelTreads";

beforeEach(() => { localStorage.clear(); useRobotStore.setState({ config: structuredClone(DEFAULT_ROBOT), hydrated: true }); });

// Net wheel force from rest of one Kraken X60 module: the loss current the motor draws at
// the 12 V speed, clamped to the current, of which a launch from rest pays 15%. A loss that
// takes the whole current leaves no force.
function krakenNetForce(current: number, gearing: number, wheel: number, speedAt12V: number) {
  const freeSpeed = 6000 * Math.PI / 30 / gearing * wheel;
  const loss = Math.max(0, Math.min(current, 366 - (366 - 2) * speedAt12V / freeSpeed));
  return loss < current ? (current - 0.15 * loss) * 7.09 / 366 * gearing / wheel : 0;
}

describe("calculated angular limits", () => {
  it("uses wheel speed over module radius and tangential torque over estimated yaw inertia", () => {
    const cfg = structuredClone(DEFAULT_ROBOT);
    const d = deriveConstraintDetails(cfg);
    const radius = Math.hypot(0.279, 0.279);
    const outline = 0.66 + 2 * 0.083;
    const inertia = 54 * (outline ** 2 + outline ** 2) / 12;
    expect(d.momentOfInertiaKgM2).toBeCloseTo(inertia, 12);
    expect(d.estimatedInertia).toBe(true);
    expect(d.constraints.maxAngularVelocityRadS).toBeCloseTo(d.constraints.velocityLimitMps / radius, 12);
    expect(d.constraints.maxAngularAccelerationRadS2).toBeCloseTo(radius * 54 * 0.899 * 9.81 / inertia, 12);
    expect(configuredAngularLimits(cfg)).toEqual({ maxAngularVelocityRadS: quantize(d.constraints.maxAngularVelocityRadS, 4),
      maxAngularAccelerationRadS2: quantize(d.constraints.maxAngularAccelerationRadS2, 4) });
  });

  it("uses all module radii independently and honors configured inertia", () => {
    const cfg = { ...structuredClone(DEFAULT_ROBOT), momentOfInertiaKgM2: 6 };
    cfg.modules[0] = { ...cfg.modules[0], x: "0.5 m", y: "0 m" };
    const d = deriveConstraintDetails(cfg);
    expect(d.estimatedInertia).toBe(false);
    expect(d.constraints.maxAngularVelocityRadS).toBeCloseTo(d.constraints.velocityLimitMps / 0.5, 12);
    const radii = 0.5 + 3 * Math.hypot(0.279, 0.279);
    expect(d.constraints.maxAngularAccelerationRadS2).toBeCloseTo(radii * 54 * 0.899 * 9.81 / 4 / 6, 12);
    expect(deriveConstraints({ ...cfg, momentOfInertiaKgM2: 12 }).maxAngularAccelerationRadS2)
      .toBeCloseTo(d.constraints.maxAngularAccelerationRadS2 / 2, 12);
  });

  it("uses calibrated net motor force rather than unbounded stall torque", () => {
    const cfg = { ...structuredClone(DEFAULT_ROBOT), momentOfInertiaKgM2: 6.883,
      mass: "74.088 kg", slip: "60", cof: "1.2", driveSpeedAt12V: "5.45",
      modules: DEFAULT_ROBOT.modules.map((m) => ({ ...m, x: "0.273 m", y: "0.273 m", motor: "Kraken X60", gearing: "5.143", wheel: "0.048 m" })) };
    const freeSpeed = 6000 * Math.PI / 30 / 5.143 * 0.048;
    const lossCurrent = Math.max(0, Math.min(60, 366 - (366 - 2) * 5.45 / freeSpeed));
    const force = Math.min((60 - 0.15 * lossCurrent) * 7.09 / 366 * 5.143 / 0.048, 1.2 * 74.088 * 9.81 / 4);
    const d = deriveConstraintDetails(cfg);
    expect(d.constraints.maxAngularAccelerationRadS2).toBeCloseTo(4 * Math.hypot(0.273, 0.273) * force / 6.883, 12);
    expect(deriveConstraints({ ...cfg, slip: "50" }).maxAngularAccelerationRadS2).toBeLessThan(d.constraints.maxAngularAccelerationRadS2);
    expect(deriveConstraints({ ...cfg, maxV: "1" })).toEqual(d.constraints);
  });

  it.each([
    { name: "grip-limited", mass: 54, cof: "1.2", current: 120, gearing: 5.27, wheel: 0.0508, moi: 6.883, gripLimited: true },
    { name: "motor-limited", mass: 54, cof: "2.0", current: 120, gearing: 5.27, wheel: 0.0508, moi: 6.883, gripLimited: false },
    { name: "low-current", mass: 54, cof: "1.2", current: 40, gearing: 5.27, wheel: 0.0508, moi: 6.883, gripLimited: false },
    { name: "larger-inertia", mass: 54, cof: "1.2", current: 120, gearing: 5.27, wheel: 0.0508, moi: 13.766, gripLimited: true },
    { name: "smaller-wheels", mass: 74.088, cof: "1.2", current: 120, gearing: 5.143, wheel: 0.048, moi: 6.883, gripLimited: true },
  ])("derives the $name Kraken X60 configuration from its net force from rest", (sample) => {
    const cfg = { ...structuredClone(DEFAULT_ROBOT), mass: `${sample.mass} kg`, cof: sample.cof,
      slip: String(sample.current), driveSpeedAt12V: "5.45", momentOfInertiaKgM2: sample.moi,
      modules: DEFAULT_ROBOT.modules.map((module) => ({ ...module,
        x: module.id.startsWith("F") ? "0.273 m" : "-0.273 m",
        y: module.id.endsWith("L") ? "0.273 m" : "-0.273 m",
        motor: "Kraken X60", gearing: String(sample.gearing), wheel: `${sample.wheel} m` })) };
    const d = deriveConstraintDetails(cfg);
    const motor = 4 * krakenNetForce(sample.current, sample.gearing, sample.wheel, 5.45) / sample.mass;
    const grip = Number(sample.cof) * d.gravityMps2;
    expect(motor < grip).toBe(!sample.gripLimited);
    const acceleration = Math.min(motor, grip);
    expect(d.constraints.maxAccelerationMps2).toBeCloseTo(acceleration, 10);
    expect(d.constraints.maxAngularAccelerationRadS2)
      .toBeCloseTo(acceleration * Math.hypot(0.273, 0.273) * sample.mass / sample.moi, 10);
    expect(d.constraints.velocityLimitMps).toBe(5.45);
    expect(d.constraints.maxAngularVelocityRadS).toBeCloseTo(5.45 / Math.hypot(0.273, 0.273), 12);
  });

  it("separates the effects of estimated MOI and unmeasured drive speed on calculated acceleration", () => {
    const cfg = { ...structuredClone(DEFAULT_ROBOT), ...wheelTreadPatch(null), cof: "2.0", slip: "120",
      drivetrain: { length: "26 in", width: "26 in" },
      modules: DEFAULT_ROBOT.modules.map((module) => ({ ...module, motor: "Kraken X60", gearing: "5.27", wheel: "2 in",
        x: module.id.startsWith("F") ? "11 in" : "-11 in", y: module.id.endsWith("L") ? "11 in" : "-11 in" })) };
    const estimated = deriveConstraintDetails(cfg);
    expect(estimated.momentOfInertiaKgM2).toBeCloseTo(6.14643264, 10);
    const radius = Math.hypot(11 * 0.0254, 11 * 0.0254);
    const freeSpeed = 6000 * Math.PI / 30 / 5.27 * 0.0508;
    const estimatedAcceleration = 4 * krakenNetForce(120, 5.27, 0.0508, freeSpeed) / 54;
    expect(estimated.constraints.maxAccelerationMps2).toBeCloseTo(estimatedAcceleration, 9);
    expect(estimated.constraints.maxAngularAccelerationRadS2)
      .toBeCloseTo(estimatedAcceleration * radius * 54 / estimated.momentOfInertiaKgM2, 8);
    const measuredMoi = deriveConstraintDetails({ ...cfg, momentOfInertiaKgM2: 6.883 });
    expect(measuredMoi.constraints.maxAngularAccelerationRadS2 / estimated.constraints.maxAngularAccelerationRadS2)
      .toBeCloseTo(estimated.momentOfInertiaKgM2 / 6.883, 12);
    expect(measuredMoi.constraints.maxAccelerationMps2).toBe(estimated.constraints.maxAccelerationMps2);
    const calibrated = deriveConstraintDetails({ ...cfg, momentOfInertiaKgM2: 6.883, driveSpeedAt12V: "5.45" });
    const calibratedAcceleration = 4 * krakenNetForce(120, 5.27, 0.0508, 5.45) / 54;
    expect(calibrated.constraints.maxAccelerationMps2).toBeCloseTo(calibratedAcceleration, 10);
    expect(calibrated.constraints.maxAngularAccelerationRadS2)
      .toBeCloseTo(calibratedAcceleration * radius * 54 / 6.883, 10);
  });

  it("infers calculated legacy zeros, preserves custom positives, and permits explicit unlimited", () => {
    const cfg = { ...structuredClone(DEFAULT_ROBOT), maxAngularVelocityRadS: 3 };
    expect(angularLimitSources(cfg)).toEqual({ velocity: false, acceleration: true });
    const migrated = migrateRobot(cfg as unknown as Record<string, unknown>);
    expect(migrated.autoAngularLimits).toEqual({ velocity: false, acceleration: true });
    expect(configuredAngularLimits(migrated).maxAngularVelocityRadS).toBe(3);
    const unlimited = { ...cfg, maxAngularVelocityRadS: 0, autoAngularLimits: { velocity: false, acceleration: false } };
    expect(configuredAngularLimits(unlimited)).toEqual({ maxAngularVelocityRadS: 0, maxAngularAccelerationRadS2: 0 });
    expect(migrateRobot(unlimited as unknown as Record<string, unknown>).autoAngularLimits).toEqual(unlimited.autoAngularLimits);
  });

  it("persists source choices, inertia and direct override updates", async () => {
    useRobotStore.getState().setRobot({ momentOfInertiaKgM2: 5.5, maxAngularAccelerationRadS2: 4 });
    expect(useRobotStore.getState().config.autoAngularLimits).toEqual({ velocity: true, acceleration: false });
    useRobotStore.getState().setRobot({ maxAngularVelocityRadS: 0 });
    const configured = structuredClone(useRobotStore.getState().config);
    await useRobotStore.getState().hydrate();
    expect(useRobotStore.getState().config).toMatchObject(configured);
    expect(configuredAngularLimits(useRobotStore.getState().config)).toEqual({ maxAngularVelocityRadS: 0, maxAngularAccelerationRadS2: 4 });
  });

  it.each([{ mass: "invalid" }, { cof: "0" }, { slip: "0" }, { momentOfInertiaKgM2: Infinity }, { driveSpeedAt12V: "0.1" }])("does not turn invalid calculated capability into unlimited: %s", (patch) => {
    const cfg = { ...structuredClone(DEFAULT_ROBOT), ...patch };
    expect(angularLimitsIssue(configuredAngularLimits(cfg))).not.toBeNull();
  });

  it("preserves invalid custom values for validation even with calculated sources", () => {
    const cfg = { ...structuredClone(DEFAULT_ROBOT), maxAngularVelocityRadS: NaN, autoAngularLimits: { velocity: true, acceleration: true } };
    expect(configuredAngularLimits(cfg).maxAngularVelocityRadS).toBeNaN();
    expect(configuredAngularLimits({ ...cfg, drivetrainType: "differential" })).toEqual({ maxAngularVelocityRadS: 0, maxAngularAccelerationRadS2: 0 });
  });
});

describe("wheel grip sources", () => {
  it("tracks preset grip and restores it without changing tread identity", () => {
    const cfg = { ...structuredClone(DEFAULT_ROBOT), ...wheelTreadPatch("spikeGrip") };
    expect(calculatedWheelCof(cfg)).toBe(true);
    expect(configuredWheelCof({ ...cfg, cof: "1.7" })).toBe(1.6);
    useRobotStore.setState({ config: cfg });
    useRobotStore.getState().setRobot({ cof: "1.7" });
    expect(useRobotStore.getState().config).toMatchObject({ wheelTread: "spikeGrip", autoCof: false });
    expect(configuredWheelCof(useRobotStore.getState().config)).toBe(1.7);
    useRobotStore.getState().setRobot({ autoCof: true });
    expect(configuredWheelCof(useRobotStore.getState().config)).toBe(1.6);
    useRobotStore.getState().setRobot((config) => ({ ...config, ...wheelTreadPatch("vexGripV2") }));
    expect(useRobotStore.getState().config.autoCof).toBe(true);
    expect(configuredWheelCof(useRobotStore.getState().config)).toBe(1.916);
  });
});
