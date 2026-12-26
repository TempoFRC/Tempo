import { readFileSync } from "node:fs";
import { join } from "node:path";
import { repoRoot } from "../../test/paths";
import { coreAuthoring } from "../../planner/coreAuthoring";
import { describe, it, expect } from "vitest";
import { deriveConstraintDetails, deriveConstraints, driveCalibrationWarnings, footprintDims, MOTORS, setProjectWpilib, type RobotConfig } from "./deriveConstraints";
import { correctlyRoundedHypot } from "./correctlyRoundedHypot";
import { planningFootprint } from "./planningFootprint";

// default-shaped fixture: 26"×26" frame, 4 Kraken X60 (FOC) modules at 6.12, 2" wheel
// 3.25" bumpers on all sides, 54 kg, cof 1.1, slip (current limit) 80 A.
const base: RobotConfig = {
  drivetrainType: "swerve", trackWidth: "24 in",
  differential: { left: { motor: "Kraken X60 (FOC)", count: 2, gearing: "8.45", wheel: "3 in" }, right: { motor: "Kraken X60 (FOC)", count: 2, gearing: "8.45", wheel: "3 in" } },
  drivetrain: { length: "26 in", width: "26 in" },
  modules: [
    { id: "FL", x: "11 in",  y: "11 in",  motor: "Kraken X60 (FOC)", gearing: "6.12", wheel: "2 in" },
    { id: "FR", x: "11 in",  y: "-11 in", motor: "Kraken X60 (FOC)", gearing: "6.12", wheel: "2 in" },
    { id: "BL", x: "-11 in", y: "11 in",  motor: "Kraken X60 (FOC)", gearing: "6.12", wheel: "2 in" },
    { id: "BR", x: "-11 in", y: "-11 in", motor: "Kraken X60 (FOC)", gearing: "6.12", wheel: "2 in" },
  ],
  bumper: {
    front: "3.25 in", back: "3.25 in", left: "3.25 in", right: "3.25 in",
    style: "square", radius: "1 in", chamfer: "1 in", perCorner: false,
    corners: { fl: "square", fr: "square", bl: "square", br: "square" },
  },
  mass: "54 kg",
  maxV: "4.5 m/s",
  cof:  "1.1",
  slip: "80",
};

describe("deriveConstraints", () => {
  it("preserves the exact default linear constraints", () => {
    expect(deriveConstraints(base)).toMatchObject({
      maxVelocityMps: 5.041605988309895,
      driveSpeedAt12VMps: 5.041605988309895,
      velocityLimitMps: 5.041605988309895,
      measuredDriveSpeed: false,
      maxAccelerationMps2: 10.791000000000002,
      maxCentripetalMps2: 10.791000000000002,
      motorAccelerationMps2: 13.79763725186526,
      lossAccelerationMps2: 0.34623932877953506,
      accelerationLimiter: "grip",
    });
  });

  it("exposes independent asymmetric gearbox counts, gearing, stall caps and losses", () => {
    const cfg: RobotConfig = { ...base, drivetrainType: "differential", mass: "135 lb", slip: "200", cof: "2",
      maxV: "8", driveSpeedAt12V: "4.8", differential: {
        left: { motor: "NEO", count: 1, gearing: "6", wheel: "0.05 m" },
        right: { motor: "CIM", count: 2, gearing: "8", wheel: "0.0762 m" },
      } };
    const details = deriveConstraintDetails(cfg);
    expect(details.massKg).toBe(61.23496995);
    expect(details.gearboxes).toMatchObject([
      { count: 1, gearing: 6, wheelRadiusM: 0.05, vFree: 4.953244417159908,
        forcePerAmp: 2.9714285714285715, grossCurrent: 105, lossCurrent: 4.992821213529055,
        net: 309.7746282591128, loss: 14.835811605914905 },
      { count: 2, gearing: 8, wheelRadiusM: 0.0762, vFree: 5.296489594503373,
        forcePerAmp: 3.820575059696485, grossCurrent: 133, lossCurrent: 14.9142398298916,
        net: 499.58933703037013, loss: 56.98097272841579 },
    ]);
    expect(details.constraints).toEqual({
      maxVelocityMps: 4.953244417159908,
      driveSpeedAt12VMps: 4.8,
      velocityLimitMps: 4.8,
      measuredDriveSpeed: true,
      maxAccelerationMps2: 13.217348942121639,
      maxCentripetalMps2: 19.62,
      motorAccelerationMps2: 13.217348942121639,
      lossAccelerationMps2: 1.1728067212733349,
      accelerationLimiter: "motor",
      maxAngularVelocityRadS: 0,
      maxAngularAccelerationRadS2: 0,
      ceilings: {
        velocityMps: 4.953244417159908,
        accelerationMps2: 13.39326995031264,
        centripetalMps2: 19.62,
        angularVelocityRadS: Infinity,
        angularAccelerationRadS2: Infinity,
      },
    });
    const budgeted = deriveConstraintDetails(cfg, { current: 0.5, grip: 0.8 });
    expect(budgeted.gearboxes.map((side) => side.grossCurrent)).toEqual([100, 100]);
    expect(budgeted.gearboxes.map((side) => side.lossCurrent))
      .toEqual(details.gearboxes.map((side) => side.lossCurrent));
    expect(budgeted.constraints).toEqual(deriveConstraints(cfg, { current: 0.5, grip: 0.8 }));
    expect(budgeted.constraints.maxCentripetalMps2).toBe(15.696000000000002);
  });

  it("launches from rest paying the static share of the measured-speed loss", () => {
    const cfg = { ...base, mass: "100 kg", slip: "120", cof: "1.2", driveSpeedAt12V: "5.45 m/s",
      modules: base.modules.map((m) => ({ ...m, motor: "Kraken X60", gearing: "5.143", wheel: "0.048 m" })) };
    expect(deriveConstraints(cfg).maxAccelerationMps2)
      .toBeCloseTo((11.955367213114753 - 0.15 * 2.760371914875326) * 4 / 0.048 / 100, 10);
    expect(deriveConstraints(cfg).maxCentripetalMps2).toBeCloseTo(11.772, 10);
    expect(deriveConstraints({ ...cfg, maxV: "3 m/s" }).maxAccelerationMps2)
      .toBe(deriveConstraints(cfg).maxAccelerationMps2);
  });

  it.each(["swerve", "differential"] as const)("%s retains measured loss while budgeting current", (drivetrainType) => {
    const side = { motor: "Kraken X60", gearing: "5.143", wheel: "0.048 m", count: 2 };
    const cfg = { ...base, drivetrainType, mass: "75 kg", slip: "120", cof: "1.2", driveSpeedAt12V: "5.45",
      modules: base.modules.map((m) => ({ ...m, ...side })), differential: { left: side, right: side } };
    const expectedLoss = 4 * 2.760371914875326 / 0.048 / 75;
    for (const current of [1, 0.85, 0.7, 0.5]) {
      const d = deriveConstraints(cfg, { current, grip: 1 });
      expect(d.lossAccelerationMps2).toBeCloseTo(expectedLoss, 9);
      const gross = 4 * (7.09 / 366) * (120 * current) * 5.143 / 0.048 / 75;
      expect(d.maxAccelerationMps2).toBeCloseTo(Math.min(gross - 0.15 * expectedLoss, 11.772), 9);
    }
    const stopped = deriveConstraints({ ...cfg, driveSpeedAt12V: "3" }, { current: 0.5, grip: 1 });
    expect(stopped.maxAccelerationMps2).toBe(0);
  });

  it("ignores legacy speed caps in calculated constraints", () => {
    const a = deriveConstraints(base);
    expect(a.measuredDriveSpeed).toBe(false);
    expect(a.driveSpeedAt12VMps).toBe(a.maxVelocityMps);
    expect(a.velocityLimitMps).toBe(a.maxVelocityMps);
    for (const maxV of ["2", "9", "", "invalid"]) {
      expect(deriveConstraints({ ...base, maxV })).toEqual(a);
    }
  });

  it("takes the measured 12 V speed as the calculated velocity, above the motor model's free speed too", () => {
    const measured = deriveConstraints({ ...base, maxV: "2", driveSpeedAt12V: "4.8" });
    expect(measured.measuredDriveSpeed).toBe(true);
    expect(measured.velocityLimitMps).toBe(4.8);
    // robot code plans to the 12 V speed its config states, whatever the motor model's free speed
    const overFree = deriveConstraints({ ...base, driveSpeedAt12V: "5.3" });
    expect(overFree.maxVelocityMps).toBeLessThan(5.3);
    expect(overFree.velocityLimitMps).toBe(5.3);
    expect(overFree.maxAngularVelocityRadS).toBeCloseTo(5.3 / Math.hypot(11 * 0.0254, 11 * 0.0254), 9);
    expect(overFree.ceilings.velocityMps).toBe(5.3);
  });

  it("holds the angular acceleration ceiling over the bumper outline's plate whatever inertia is entered", () => {
    // robot code has no inertia setting: its ceiling is the plate's (robotpy-tempo 0.9.0 lowers
    // the angular acceleration a 3 kg m^2 inertia gives the default robot to 30.601 rad/s^2)
    const estimated = deriveConstraints(base);
    for (const momentOfInertiaKgM2 of [2, 3, 9]) {
      const entered = deriveConstraints({ ...base, momentOfInertiaKgM2 });
      expect(entered.ceilings.angularAccelerationRadS2).toBe(estimated.ceilings.angularAccelerationRadS2);
    }
    expect(deriveConstraints({ ...base, momentOfInertiaKgM2: 3 }).maxAngularAccelerationRadS2)
      .toBeGreaterThan(estimated.ceilings.angularAccelerationRadS2);
  });

  it("derives the hardware limits from the motor models of the connected project's WPILib", () => {
    const kraken: RobotConfig = { ...base, modules: base.modules.map((module) => ({ ...module, motor: "Kraken X60" })) };
    const before = deriveConstraints(kraken);
    setProjectWpilib("2027.0.0a8");
    try {
      // WPILib 2027.0.0-alpha-8 has the Kraken X60 at 6065 rpm, 7.157 N m and 374.4 A
      const alpha8 = deriveConstraintDetails(kraken);
      expect(alpha8.gearboxes[0].motor.stallCurrentA).toBe(374.4);
      expect(alpha8.constraints.maxVelocityMps).toBeCloseTo(6065 * Math.PI / 30 / 6.12 * 0.0508, 12);
      expect(alpha8.constraints.velocityLimitMps).toBeCloseTo(before.velocityLimitMps * 6065 / 6000, 12);
      expect(alpha8.constraints.maxAngularVelocityRadS).toBeCloseTo(before.maxAngularVelocityRadS * 6065 / 6000, 12);
      // a motor the release left alone derives the same
      expect(deriveConstraints({ ...base, modules: base.modules.map((module) => ({ ...module, motor: "NEO" })) }).maxVelocityMps)
        .toBeCloseTo(5676 * Math.PI / 30 / 6.12 * 0.0508, 12);
    } finally {
      setProjectWpilib(null);
    }
    expect(deriveConstraints(kraken)).toEqual(before);
  });

  it("uses theoretical speed when the measured-speed draft is invalid", () => {
    const a = deriveConstraints(base);
    for (const invalid of ["", "invalid", "NaN", "Infinity", "0", "-3", "5 mph", "5 trailing", "5.5.5", "1e309"]) {
      const d = deriveConstraints({ ...base, driveSpeedAt12V: invalid });
      expect(d.measuredDriveSpeed).toBe(false);
      expect(d).toEqual(invalid === "" ? a : { ...a, maxAngularVelocityRadS: NaN, maxAngularAccelerationRadS2: NaN });
    }
  });

  it("reports which of motor force and tire grip limits acceleration", () => {
    const full = deriveConstraints(base);
    expect(full.accelerationLimiter).toBe("grip");
    expect(full.motorAccelerationMps2).toBeGreaterThan(full.maxCentripetalMps2);
    const low = deriveConstraints({ ...base, slip: "20" });
    expect(low.accelerationLimiter).toBe("motor");
    expect(low.maxAccelerationMps2).toBe(low.motorAccelerationMps2);
    expect(low.maxCentripetalMps2).toBe(full.maxCentripetalMps2);
  });

  it.each(["swerve", "differential"] as const)("%s budgets current before the stall cap", (drivetrainType) => {
    const cfg: RobotConfig = { ...base, drivetrainType, mass: "200 kg", cof: "1.2",
      modules: base.modules.map((m) => ({ ...m, motor: "NEO", gearing: "6", wheel: "0.05 m" })),
      differential: { left: { motor: "NEO", count: 2, gearing: "6", wheel: "0.05 m" },
        right: { motor: "NEO", count: 2, gearing: "6", wheel: "0.05 m" } } };
    for (const current of [10, 80, 105, 120, 200, 400]) {
      for (const [motorBudget, gripBudget] of [[1, 1], [0.85, 0.90], [0.70, 0.80], [0.50, 0.65]]) {
        const limits = deriveConstraints({ ...cfg, slip: String(current) }, { current: motorBudget, grip: gripBudget });
        const motorAcceleration = 4 * (2.6 / 105) * (Math.min(current * motorBudget, 105) - 0.15 * 1.8) * 6 / 0.05 / 200;
        expect(limits.maxAccelerationMps2).toBeCloseTo(Math.min(motorAcceleration, 1.2 * 9.81 * gripBudget), 10);
        expect(limits.maxCentripetalMps2).toBeCloseTo(1.2 * 9.81 * gripBudget, 10);
      }
    }
  });
  it.each(["swerve", "differential"] as const)("%s limits agree for equivalent pound and kilogram masses", (drivetrainType) => {
    const cfg: RobotConfig = { ...base, drivetrainType, mass: "135 lbs", cof: "1.2", slip: "120",
      modules: base.modules.map((module) => ({ ...module, gearing: "5.27" })) };
    const expected = deriveConstraints({ ...cfg, mass: "61.23496995 kg" });
    const actual = deriveConstraints(cfg);
    expect(actual.maxVelocityMps).toBeCloseTo(expected.maxVelocityMps, 10);
    expect(actual.maxAccelerationMps2).toBeCloseTo(11.772, 10);
    expect(actual.maxAccelerationMps2).toBeCloseTo(expected.maxAccelerationMps2, 10);
    expect(actual.maxCentripetalMps2).toBeCloseTo(expected.maxCentripetalMps2, 10);
    const torqueLimited = { ...cfg, slip: "20" };
    expect(deriveConstraints(torqueLimited).maxAccelerationMps2)
      .toBeCloseTo(deriveConstraints({ ...torqueLimited, mass: "61.23496995 kg" }).maxAccelerationMps2, 10);
    expect(cfg.mass).toBe("135 lbs");
  });
  it("MK5i R2 with Kraken X60 uses current-limited motor force and the configured grip", () => {
    const mk5: RobotConfig = { ...base, mass: "55 kg", modules: base.modules.map(m => ({ ...m, motor: "Kraken X60", gearing: "6.03" })) };
    const full = deriveConstraints(mk5);
    expect(full.maxAccelerationMps2).toBeCloseTo(10.791, 6);
    const currentLimited = deriveConstraints({ ...mk5, slip: "40" });
    const forcePerAmp = 4 * (7.09 / 366) * 6.03 / 0.0508;
    expect(currentLimited.maxAccelerationMps2).toBeCloseTo((40 - 0.15 * 2) * forcePerAmp / 55, 6);
    expect(deriveConstraints({ ...mk5, cof: "1.2" }).maxAccelerationMps2).toBeCloseTo(11.772, 6);
    expect(deriveConstraints({ ...mk5, mass: "110 kg" }).maxAccelerationMps2).toBeCloseTo((80 - 0.15 * 2) * forcePerAmp / 110, 6);
  });
  it("centripetal is the configured friction limit", () => {
    expect(deriveConstraints(base).maxCentripetalMps2).toBeCloseTo(10.791, 6);
  });

  it("velocity = free wheel speed / gear × radius", () => {
    // 608.0 / 6.12 * (2 * 0.0254) = 608.0 / 6.12 * 0.0508 ≈ 5.044
    expect(deriveConstraints(base).maxVelocityMps).toBeCloseTo(5.04, 1);
  });

  it("acceleration is friction-limited for the default 54 kg robot at 80 A slip", () => {
    // kt = 9.37/483 ≈ 0.019399; torque per motor = 0.019399*80 ≈ 1.552 Nm
    // wheelTorque = 1.552*6.12 ≈ 9.498; accelFromTorque = (9.498/0.0508)*4/54 ≈ 13.87 -> not limiting
    // accelFromFriction = 1.1*9.81 = 10.791.
    const a = deriveConstraints(base).maxAccelerationMps2;
    expect(a).toBeCloseTo(10.791, 6);
  });

  it("acceleration is torque-limited for a very heavy robot (200 kg)", () => {
    // the unmeasured free-speed estimate infers the motor's 2 A no-load current as the loss,
    // of which a launch from rest pays 15%.
    const heavy: RobotConfig = { ...base, mass: "200 kg" };
    const a = deriveConstraints(heavy).maxAccelerationMps2;
    expect(a).toBeLessThan(deriveConstraints(base).maxAccelerationMps2);
    expect(a).toBeCloseTo(4 * (9.37 / 483) * (80 - 0.15 * 2) * 6.12 / 0.0508 / 200, 8);
  });

  it("footprintDims adds bumpers to the frame", () => {
    // 26 in = 0.6604 m; 3.25 in = 0.08255 m; total = 0.6604 + 0.08255*2 = 0.8255 m per axis
    const fp = footprintDims(base);
    expect(fp.lenM).toBeCloseTo(0.8255, 3);
    expect(fp.widM).toBeCloseTo(0.8255, 3);
  });

  it("footprintDims reads metric unit strings", () => {
    const cfg: RobotConfig = {
      ...base,
      drivetrain: { length: "0.6 m", width: "0.6 m" },
      bumper: { ...base.bumper, front: "0.08 m", back: "0.08 m", left: "0.08 m", right: "0.08 m" },
    };
    const fp = footprintDims(cfg);
    expect(fp.lenM).toBeCloseTo(0.76, 4);
    expect(fp.widM).toBeCloseTo(0.76, 4);
  });

  it("planning bounds include all four bumpers without moving the drivetrain origin", () => {
    const footprint = planningFootprint({ ...base,
      drivetrain: { length: "0.7 m", width: "0.6 m" },
      bumper: { ...base.bumper, front: "0.2 m", back: "0.05 m", left: "0.07 m", right: "0.09 m" },
    })!;
    const expected = [[0.55, 0.37], [-0.4, 0.37], [-0.4, -0.39], [0.55, -0.39]];
    footprint.vertices.forEach((vertex, i) => {
      expect(vertex.x_m).toBeCloseTo(expected[i][0], 12);
      expect(vertex.y_m).toBeCloseTo(expected[i][1], 12);
    });
    expect(footprint.radiusM).toBeCloseTo(Math.hypot(0.55, 0.39), 12);
    expect(planningFootprint(base)!.radiusM).toBeCloseTo(Math.hypot(0.41275, 0.41275), 12);
  });

  it("takes a module's radius from the correctly rounded hypot, the bits the robot library derives", () => {
    // Math.hypot(0.3, 0.301) is the double above the correctly rounded value
    expect(Math.hypot(0.3, 0.301)).not.toBe(correctlyRoundedHypot(0.3, 0.301));
    const config: RobotConfig = { ...base, modules: base.modules.map((m) => ({
      ...m, x: `${m.x.startsWith("-") ? "-" : ""}0.3 m`, y: `${m.y.startsWith("-") ? "-" : ""}0.301 m` })) };
    const derived = deriveConstraints(config);
    expect(derived.maxAngularVelocityRadS).toBe(derived.driveSpeedAt12VMps / correctlyRoundedHypot(0.3, 0.301));
  });

  it.each(["round", "chamfer"] as const)("planning bounds conservatively contain %s bumper corners", (style) => {
    expect(planningFootprint({ ...base, bumper: { ...base.bumper, style } })).toEqual(planningFootprint(base));
  });

  it.each(["front", "back", "left", "right"] as const)("rejects invalid %s bumper lengths", (side) => {
    for (const value of ["-0.1 m", "bad", "Infinity m", "1 m extra", "", "1e309 m"]) {
      expect(planningFootprint({ ...base, bumper: { ...base.bumper, [side]: value } })).toBeNull();
    }
    expect(planningFootprint({ ...base, bumper: { ...base.bumper, [side]: "0 m" } })).not.toBeNull();
  });

  it.each(["length", "width"] as const)("rejects invalid frame %s", (axis) => {
    for (const value of ["0 m", "-0.1 m", "bad", "Infinity m", "1 m extra"]) {
      expect(planningFootprint({ ...base, drivetrain: { ...base.drivetrain, [axis]: value } })).toBeNull();
    }
  });

  it("uses the motor display name from modules[0]", () => {
    const neoConfig: RobotConfig = {
      ...base,
      modules: base.modules.map((m) => ({ ...m, motor: "NEO", gearing: "8.14", wheel: "2 in" })),
    };
    const v = deriveConstraints(neoConfig).maxVelocityMps;
    // NEO: 594 / 8.14 * 0.0508 ≈ 3.708
    expect(v).toBeCloseTo(3.71, 1);
  });

  it("MOTORS table has the common drive motors by display name (incl. CIM family)", () => {
    expect(Object.keys(MOTORS)).toEqual(expect.arrayContaining([
      "Kraken X60 (FOC)", "Kraken X60", "Falcon 500 (FOC)", "Falcon 500", "NEO", "NEO Vortex",
      "CIM", "MiniCIM",
    ]));
  });

  it("derives a slower free speed for a CIM tank than a Kraken (lower free speed)", () => {
    const cim: RobotConfig = {
      ...base,
      modules: base.modules.map((m) => ({ ...m, motor: "CIM", gearing: "8.45", wheel: "3 in" })),
    };
    // CIM: 556.1 / 8.45 * 0.0762 ≈ 5.01
    expect(deriveConstraints(cim).maxVelocityMps).toBeCloseTo(5.01, 1);
  });

  it("differential: top speed is the slower side; accel sums both sides", () => {
    const tank: RobotConfig = { ...base, drivetrainType: "differential",
      differential: {
        left:  { motor: "Kraken X60 (FOC)", count: 2, gearing: "8",  wheel: "3 in" },
        right: { motor: "Kraken X60 (FOC)", count: 2, gearing: "12", wheel: "3 in" },
      } };
    const d = deriveConstraints(tank);
    const wheelR = 3 * 0.0254;
    // the slow side (12:1) caps velocity below the fast side (8:1).
    expect(d.maxVelocityMps).toBeCloseTo((608.0 / 12) * wheelR, 2);
    expect(d.maxVelocityMps).toBeLessThan((608.0 / 8) * wheelR);
    expect(d.maxAccelerationMps2).toBeGreaterThan(0);
  });

  it("returns finite constraints even when inputs are empty/cleared", () => {
    const bad: any = { drivetrain: { length: "", width: "" }, modules: [{ id: "FL", x: "", y: "", motor: "Kraken X60 (FOC)", gearing: "", wheel: "" }], bumper: { front: "", back: "", left: "", right: "", style: "square", radius: "", chamfer: "", perCorner: false, corners: { fl: "square", fr: "square", bl: "square", br: "square" } }, mass: "", maxV: "", cof: "", slip: "" };
    const d = deriveConstraints(bad);
    expect(Number.isFinite(d.maxVelocityMps)).toBe(true);
    expect(Number.isFinite(d.maxAccelerationMps2)).toBe(true);
    expect(Number.isFinite(d.maxCentripetalMps2)).toBe(true);
    expect(d.maxAccelerationMps2).toBeGreaterThan(0);
  });
});

// Kraken X60 behind the SDS MK4i L2 reduction on a 2.25-inch wheel: a 5.31976 m/s model
// free speed, so 4.5 m/s is a 15.4% deficit that no gearbox efficiency explains. The
// expected sentences are the ones Java, C++ and Python produce for the same hardware.
const CEILING_WARNING = "Drive module: the supplied 12 V drive speed 4.5 m/s infers 58.09 A of"
  + " drivetrain loss from the 80 A drive current budget, 72.6% of it, and leaves 21.91 A to"
  + " accelerate with near that speed. A measured 12 V speed leaves the loss below 70% of the"
  + " budget; a larger"
  + " share is an operating speed cap supplied where a measurement belongs. Measure the wheel"
  + " surface speed at 12 V, and cap path speed with the trajectory velocity limit instead.";

const FREE_SPEED_WARNING = "Drive module: the supplied 12 V drive speed 5.5 m/s is at or above"
  + " the motor model's free speed 5.32 m/s, so the calibrated drivetrain loss falls to 0 A"
  + " and the derived acceleration is optimistic. Check the motor type, gearing and wheel radius.";

const mk4i = (driveSpeedAt12V: string, slip = "80"): RobotConfig => ({
  ...base, slip, driveSpeedAt12V,
  modules: base.modules.map((module) => ({ ...module, motor: "Kraken X60", gearing: "6.75", wheel: "2.25 in" })),
});

describe("driveCalibrationWarnings", () => {
  it("names the speed, the budget and the inferred loss for an operating ceiling", () => {
    expect(driveCalibrationWarnings(mk4i("4.5"))).toEqual([CEILING_WARNING]);
    // warning only: the derived limits keep their arithmetic.
    expect(deriveConstraints(mk4i("4.5")).maxAccelerationMps2).toBeGreaterThan(0);
  });

  it("stays quiet for a plausible measurement and for an estimated speed", () => {
    // 5.1 m/s is 4.1% under free speed: 17.04 A of loss, 21.3% of the 80 A budget.
    expect(driveCalibrationWarnings(mk4i("5.1"))).toEqual([]);
    expect(driveCalibrationWarnings(mk4i(""))).toEqual([]);
  });

  it("warns above the motor model free speed without changing the limits", () => {
    expect(driveCalibrationWarnings(mk4i("5.5"))).toEqual([FREE_SPEED_WARNING]);
    // the free speed is this model's own estimate, and generated source carries it
    // rounded, so it is not a claim about a drivetrain. A speed above it is.
    const vFree = deriveConstraintDetails(mk4i("5.5")).gearboxes[0].vFree;
    expect(driveCalibrationWarnings(mk4i(String(vFree)))).toEqual([]);
    expect(driveCalibrationWarnings(mk4i(String(vFree * 1.001)))).toHaveLength(1);
    expect(deriveConstraints(mk4i("5.5")).driveSpeedAt12VMps).toBe(5.5);
  });

  it("reports each differential gearbox under its own name", () => {
    const side = { motor: "Kraken X60", count: 1, gearing: "6.75", wheel: "2.25 in" };
    expect(driveCalibrationWarnings({
      ...mk4i("4.5"), drivetrainType: "differential", differential: { left: side, right: side },
    })).toEqual([
      CEILING_WARNING.replace("Drive module", "Left gearbox"),
      CEILING_WARNING.replace("Drive module", "Right gearbox"),
    ]);
  });
});

describe("mecanum derivation", () => {
  const mecanum: RobotConfig = { ...base, drivetrainType: "mecanum" };

  it("shares the module drive physics for linear limits", () => {
    const swerve = deriveConstraints(base), wheels = deriveConstraints(mecanum);
    expect(wheels.maxVelocityMps).toBe(swerve.maxVelocityMps);
    expect(wheels.maxAccelerationMps2).toBe(swerve.maxAccelerationMps2);
  });

  it("turns each wheel through |x| + |y| rather than its distance from the origin", () => {
    const swerve = deriveConstraintDetails(base), wheels = deriveConstraintDetails({ ...mecanum, mecanumWheelOffsets: true });
    const corner = 11 * 0.0254;
    for (const wheel of wheels.angularModules) expect(wheel.radiusM).toBeCloseTo(2 * corner, 12);
    expect(wheels.constraints.maxAngularVelocityRadS * Math.SQRT2).toBeCloseTo(swerve.constraints.maxAngularVelocityRadS, 9);
    for (const [index, wheel] of wheels.angularModules.entries()) {
      expect(wheel.gripForceN).toBeCloseTo(swerve.angularModules[index].gripForceN, 9);
      expect(wheel.forceN).toBe(Math.min(wheel.motorForceN, wheel.gripForceN));
    }
    expect(wheels.angularTorqueNm).toBeCloseTo(wheels.angularModules.reduce((sum, wheel) => sum + 2 * corner * wheel.forceN, 0), 9);
  });

  it("turns every wheel through the bumper footprint lever arm without wheel offsets", () => {
    // the 26 in frame and 3.25 in bumpers export as 0.66 m and 0.083 m: square corners at
    // (+/-0.413, +/-0.413) m give k = 0.826 m.
    const arm = 0.826;
    const wheels = deriveConstraintDetails(mecanum);
    for (const wheel of wheels.angularModules) expect(wheel.radiusM).toBeCloseTo(arm, 12);
    expect(wheels.constraints.maxAngularVelocityRadS).toBeCloseTo(wheels.angularModules[0].speedMps / arm, 9);
    expect(wheels.angularTorqueNm).toBeCloseTo(wheels.angularModules.reduce((sum, wheel) => sum + arm * wheel.forceN, 0), 9);
  });
});


it("reads the shared default angular acceleration cases through wasm", () => {
  const fixture = JSON.parse(readFileSync(join(repoRoot, "tests/fixtures/api/defaultAngularLimits.json"), "utf8"));
  for (const item of fixture.acceleration) {
    const result = coreAuthoring<number>({ ...item, op: "angularAcceleration" });
    expect(result, item.name).toBeCloseTo(item.expected, 9);
  }
});

it("derives the guides' robot's angular acceleration the bindings derive", () => {
  const fixture = JSON.parse(readFileSync(join(repoRoot, "tests/fixtures/api/defaultAngularLimits.json"), "utf8"));
  const guides = fixture.acceleration.find((item: { name: string }) => item.name === "guidesSwerve");
  const result = coreAuthoring<number>({ ...guides, op: "angularAcceleration", vertices: [], robotRadius: 0 });
  expect(result).toBeCloseTo(guides.expected, 12);
});

it("reads the shared drive-model threshold cases through wasm", () => {
  const fixture = JSON.parse(readFileSync(join(repoRoot, "tests/fixtures/api/driveModel.json"), "utf8"));
  for (const item of fixture.cases) {
    const result = coreAuthoring<{ netTorque: number; lossCurrent: number; warningCode: number }>({
      ...item, op: "drive", motor: fixture.motor,
    });
    expect(result.netTorque).toBeCloseTo(item.netTorque, 12);
    expect(result.lossCurrent).toBeCloseTo(item.lossCurrent, 12);
    expect(result.warningCode).toBe(item.warningCode);
  }
});
