import { formatQuantityText, SI_UNITS } from "../../units/measurements";
import { describe, expect, it } from "vitest";
import { call, difference, fraction, number, parentheses, product, quantity, sum, symbol } from "../../components/math/expression";
import { deriveConstraintDetails, deriveConstraints } from "./deriveConstraints";
import { robotCalculations, type Calculation } from "./robotCalculations";
import { DEFAULT_ROBOT, type RobotConfig } from "./robotStore";

const robot = (): RobotConfig => ({ ...structuredClone(DEFAULT_ROBOT), slip: "80",
  modules: DEFAULT_ROBOT.modules.map((module) => ({ ...module, wheel: "2 in" })),
});
const step = (calculation: Calculation, label: string) => {
  const result = calculation.steps?.find((entry) => entry.label === label);
  expect(result, label).toBeDefined();
  return result!;
};

describe("robotCalculations", () => {
  it("explains swerve speed, current, force, mass and grip with their actual operands", () => {
    const cfg = robot();
    const before = structuredClone(cfg);
    const c = robotCalculations(cfg)!;
    expect(c.freeSpeed.lines.map((line) => formatQuantityText(line, SI_UNITS))).toContain("Modules (4 × Kraken X60 (FOC)): 607.375 rad/s / 6.12 × 0.051 m = 5.04 m/s.");
    expect(c.driveSpeed.lines.map((line) => formatQuantityText(line, SI_UNITS))).toEqual(["Estimated drive speed at 12 V = robot free speed = 5.04 m/s."]);
    expect(c.acceleration.lines.map((line) => formatQuantityText(line, SI_UNITS))).toEqual(expect.arrayContaining([
      "Modules (4 × Kraken X60 (FOC)): (9.37 N·m / 483 A) × 6.12 / 0.051 m × 4 = 9.348 N/A.",
      "Modules peak current = min(configured 80 A, stall 483 A) = 80 A per motor.",
      "Modules loss current = clamp(483 A - (483 A - 2 A) × 5.04 m/s / 5.04 m/s, 0 A, min(80 A, 483 A)) = 2 A per motor.",
      "Modules net force from rest = max(0 A, 80 A - 0.15 × 2 A) × 9.348 N/A = 745.072 N.",
      "Modules loss force at the 12 V speed = 2 A × 9.348 N/A = 18.697 N.",
      "Motor acceleration = (745.072 N) / 54 kg = 13.8 m/s².",
      "Loss acceleration at the 12 V speed = (18.697 N) / 54 kg = 0.35 m/s².",
      "Max acceleration = min(motor 13.8 m/s², grip 8.82 m/s²) = 8.82 m/s².",
    ]));
    expect(formatQuantityText(c.acceleration.note ?? "", SI_UNITS)).toContain("Limited by tire grip.");
    expect(c.centripetal.lines.map((line) => formatQuantityText(line, SI_UNITS))).toContain("0.899 × 9.81 m/s² = 8.82 m/s².");
    expect(c.velocityLimit.lines.map((line) => formatQuantityText(line, SI_UNITS))).toContain("min(5.04 m/s, 5.04 m/s) = 5.04 m/s.");
    expect(cfg).toEqual(before);
  });

  it("uses the measured 12 V speed for loss inference and ignores legacy velocity caps", () => {
    const cfg: RobotConfig = { ...robot(), mass: "100 kg", slip: "120", cof: "1.2", driveSpeedAt12V: "5.45 m/s",
      modules: DEFAULT_ROBOT.modules.map((m) => ({ ...m, motor: "Kraken X60", gearing: "5.143", wheel: "0.048 m" })) };
    const c = robotCalculations(cfg)!;
    expect(c.driveSpeed.lines.map((line) => formatQuantityText(line, SI_UNITS))).toEqual(["Measured steady-state speed at 12 V = 5.45 m/s."]);
    expect(c.acceleration.lines.map((line) => formatQuantityText(line, SI_UNITS))).toContain("Modules loss current = clamp(366 A - (366 A - 2 A) × 5.45 m/s / 5.86 m/s, 0 A, min(120 A, 366 A)) = 27.707 A per motor.");
    expect(c.acceleration.lines.map((line) => formatQuantityText(line, SI_UNITS))).toContain("Max acceleration = min(motor 9.62 m/s², grip 11.77 m/s²) = 9.62 m/s².");
    expect(formatQuantityText(c.acceleration.note ?? "", SI_UNITS)).toContain("Limited by motor force.");
    for (const maxV of ["3", "8", "", "invalid"]) {
      expect(robotCalculations({ ...cfg, maxV })).toEqual(c);
    }
    expect(c.velocityLimit.lines.map((line) => formatQuantityText(line, SI_UNITS))).toContain("min(5.45 m/s, 5.86 m/s) = 5.45 m/s.");
  });

  it("sums separately counted asymmetric tank motors and applies each stall-current cap", () => {
    const cfg: RobotConfig = { ...robot(), drivetrainType: "differential", mass: "135 lb", slip: "200", cof: "2",
      maxV: "8", driveSpeedAt12V: "4.8", differential: {
        left: { motor: "NEO", count: 1, gearing: "6", wheel: "0.05 m" },
        right: { motor: "CIM", count: 2, gearing: "8", wheel: "0.0762 m" },
      } };
    const c = robotCalculations(cfg)!;
    expect(c.freeSpeed.lines.map((line) => formatQuantityText(line, SI_UNITS))).toEqual(expect.arrayContaining([
      "Left (1 × NEO): 594.389 rad/s / 6 × 0.05 m = 4.95 m/s.",
      "Right (2 × CIM): 556.062 rad/s / 8 × 0.076 m = 5.3 m/s.",
      "Robot free speed = min(4.95 m/s, 5.3 m/s) = 4.95 m/s.",
    ]));
    expect(c.acceleration.lines.map((line) => formatQuantityText(line, SI_UNITS))).toEqual(expect.arrayContaining([
      "Left (1 × NEO): (2.6 N·m / 105 A) × 6 / 0.05 m × 1 = 2.971 N/A.",
      "Right (2 × CIM): (2.42 N·m / 133 A) × 8 / 0.076 m × 2 = 3.821 N/A.",
      "Left peak current = min(configured 200 A, stall 105 A) = 105 A per motor.",
      "Right peak current = min(configured 200 A, stall 133 A) = 133 A per motor.",
      "Left net force from rest = max(0 A, 105 A - 0.15 × 4.993 A) × 2.971 N/A = 309.775 N.",
      "Right net force from rest = max(0 A, 133 A - 0.15 × 14.914 A) × 3.821 N/A = 499.589 N.",
      "Motor acceleration = (309.775 N + 499.589 N) / 61.23 kg = 13.22 m/s².",
      "Loss acceleration at the 12 V speed = (14.836 N + 56.981 N) / 61.23 kg = 1.17 m/s².",
      "Max acceleration = min(motor 13.22 m/s², grip 19.62 m/s²) = 13.22 m/s².",
    ]));
    expect(c.velocityLimit.lines.map((line) => formatQuantityText(line, SI_UNITS))).toContain("min(4.8 m/s, 4.95 m/s) = 4.8 m/s.");
  });

  it("clamps inferred loss to zero for measured speeds above motor free speed", () => {
    const cfg = { ...robot(), driveSpeedAt12V: "8", maxV: "9" };
    const c = robotCalculations(cfg)!;
    expect(c.acceleration.lines.map((line) => formatQuantityText(line, SI_UNITS))).toContain("Modules loss current = clamp(483 A - (483 A - 2 A) × 8 m/s / 5.04 m/s, 0 A, min(80 A, 483 A)) = 0 A per motor.");
    expect(c.acceleration.lines.map((line) => formatQuantityText(line, SI_UNITS))).toContain("Loss acceleration at the 12 V speed = (0 N) / 54 kg = 0 m/s².");
    expect(c.velocityLimit.lines.map((line) => formatQuantityText(line, SI_UNITS))).toContain("min(8 m/s, 5.04 m/s) = 5.04 m/s.");
  });

  it("updates the motor and grip explanations as configuration values change", () => {
    const cfg = robot();
    expect(robotCalculations(cfg)!.acceleration.note).toContain("Limited by tire grip.");
    cfg.slip = "20";
    cfg.cof = "1.2";
    cfg.mass = "100 kg";
    const c = robotCalculations(cfg)!;
    expect(formatQuantityText(c.acceleration.note ?? "", SI_UNITS)).toContain("Limited by motor force.");
    expect(c.acceleration.lines.map((line) => formatQuantityText(line, SI_UNITS))).toContain("Modules peak current = min(configured 20 A, stall 483 A) = 20 A per motor.");
    expect(c.acceleration.lines.map((line) => formatQuantityText(line, SI_UNITS))).toContain("Motor acceleration = (184.165 N) / 100 kg = 1.84 m/s².");
    expect(c.centripetal.lines.map((line) => formatQuantityText(line, SI_UNITS))).toContain("1.2 × 9.81 m/s² = 11.77 m/s².");
    cfg.modules = cfg.modules.map((module) => ({ ...module, gearing: "8", wheel: "0.06 m" }));
    expect(robotCalculations(cfg)!.freeSpeed.lines.map((line) => formatQuantityText(line, SI_UNITS)))
      .toContain("Modules (4 × Kraken X60 (FOC)): 607.375 rad/s / 8 × 0.06 m = 4.56 m/s.");
  });

  it.each([
    ["mass", ""], ["mass", "Infinity kg"], ["cof", "0"], ["slip", "bad"],
    ["driveSpeedAt12V", "4 mph"], ["driveSpeedAt12V", "0.001"],
  ] as const)("withholds fallback-derived results for invalid %s = %s", (key, value) => {
    const cfg = { ...robot(), [key]: value };
    expect(Number.isFinite(deriveConstraints(cfg).maxVelocityMps)).toBe(true);
    expect(robotCalculations(cfg)).toBeNull();
  });

  it("withholds results for invalid geometry, unknown motors and inconsistent module hardware", () => {
    const cfg = robot();
    expect(robotCalculations({ ...cfg, drivetrain: { ...cfg.drivetrain, width: "" } })).toBeNull();
    expect(robotCalculations({ ...cfg, bumper: { ...cfg.bumper, front: "-1 in" } })).toBeNull();
    expect(robotCalculations({ ...cfg, modules: [] })).toBeNull();
    expect(robotCalculations({ ...cfg, modules: cfg.modules.map((module) => ({ ...module, motor: "unknown" })) })).toBeNull();
    cfg.modules[0].gearing = "7";
    expect(robotCalculations(cfg)).toBeNull();
    const tank = { ...robot(), drivetrainType: "differential" as const };
    tank.differential.left.count = 3;
    expect(robotCalculations(tank)).toBeNull();
  });

  it("expresses swerve speed, torque, current and acceleration with structured formulas and actual substitutions", () => {
    const cfg = robot();
    const c = robotCalculations(cfg)!;
    const details = deriveConstraintDetails(cfg);
    const side = details.gearboxes[0];
    const d = details.constraints;
    const s = (base: string, index?: string) => symbol(base, index ? `${index}, M` : "M");

    expect(step(c.freeSpeed, "Modules wheel free speed (4 × Kraken X60 (FOC))")).toMatchObject({
      left: s("v", "free"),
      right: [
        product(fraction(s("ω", "free"), s("G")), s("r")),
        product(fraction(quantity(side.motor.freeSpeedRadPerSec, "rad/s"), number(6.12)), quantity(0.0508, "m")),
        quantity(side.vFree, "m/s"),
      ],
    });
    expect(step(c.freeSpeed, "Robot free speed").right).toEqual([s("v", "free"), quantity(d.maxVelocityMps, "m/s")]);
    expect(step(c.acceleration, "Modules wheel force per amp (4 × Kraken X60 (FOC))")).toMatchObject({
      left: s("k", "F"),
      right: [
        product(fraction(s("τ", "stall"), s("I", "stall")), fraction(s("G"), s("r")), s("N")),
        product(fraction(quantity(9.37, "N·m"), quantity(483, "A")), fraction(number(6.12), quantity(0.0508, "m")), number(4)),
        quantity(side.forcePerAmp, "N/A"),
      ],
    });
    expect(step(c.acceleration, "Modules peak current per motor").right).toEqual([
      call("min", symbol("I", "limit"), s("I", "stall")),
      call("min", quantity(80, "A"), quantity(483, "A")),
      quantity(side.grossCurrent, "A"),
    ]);
    expect(step(c.acceleration, "Modules inferred loss current before clamping").right).toEqual([
      difference(s("I", "stall"), product(parentheses(difference(s("I", "stall"), s("I", "free"))), fraction(symbol("v", "12 V"), s("v", "free")))),
      difference(quantity(483, "A"), product(parentheses(difference(quantity(483, "A"), quantity(2, "A"))), fraction(quantity(d.driveSpeedAt12VMps, "m/s"), quantity(side.vFree, "m/s")))),
      quantity(2, "A"),
    ]);
    expect(step(c.acceleration, "Modules clamped loss current per motor").right).toEqual([
      call("max", number(0), call("min", s("I", "raw"), s("I", "peak"))),
      call("max", quantity(0, "A"), call("min", quantity(2, "A"), quantity(80, "A"))),
      quantity(side.lossCurrent, "A"),
    ]);
    expect(step(c.acceleration, "Modules net wheel force").right).toEqual([
      product(call("max", number(0), difference(s("I", "peak"), product(number(0.15), s("I", "loss")))), s("k", "F")),
      product(call("max", quantity(0, "A"), difference(quantity(80, "A"), product(number(0.15), quantity(side.lossCurrent, "A")))), quantity(side.forcePerAmp, "N/A")),
      quantity(side.net, "N"),
    ]);
    expect(step(c.acceleration, "Modules drivetrain loss force at the 12 V speed").right).toEqual([
      product(s("I", "loss"), s("k", "F")),
      product(quantity(side.lossCurrent, "A"), quantity(side.forcePerAmp, "N/A")),
      quantity(side.loss, "N"),
    ]);
    expect(step(c.acceleration, "Motor acceleration from total net force").right).toEqual([
      fraction(sum(s("F", "net")), symbol("m")),
      fraction(sum(quantity(side.net, "N")), quantity(54, "kg")),
      quantity(d.motorAccelerationMps2, "m/s²"),
    ]);
    expect(step(c.acceleration, "Drivetrain loss acceleration at the 12 V speed").right).toEqual([
      fraction(sum(s("F", "loss")), symbol("m")),
      fraction(sum(quantity(side.loss, "N")), quantity(54, "kg")),
      quantity(d.lossAccelerationMps2, "m/s²"),
    ]);
    expect(step(c.acceleration, "Tire-grip acceleration").right).toEqual([
      product(symbol("μ"), symbol("g")),
      product(number(0.899), quantity(9.81, "m/s²")),
      quantity(d.maxCentripetalMps2, "m/s²"),
    ]);
    expect(c.centripetal.steps).toEqual([{
      ...step(c.acceleration, "Tire-grip acceleration"),
      label: "Maximum centripetal acceleration",
      left: symbol("a", "centripetal"),
    }]);
    expect(step(c.acceleration, "Maximum acceleration").right).toEqual([
      call("min", symbol("a", "motor"), symbol("a", "grip")),
      call("min", quantity(d.motorAccelerationMps2, "m/s²"), quantity(d.maxCentripetalMps2, "m/s²")),
      quantity(d.maxAccelerationMps2, "m/s²"),
    ]);
    expect(c.driveSpeed.steps).toEqual([{
      label: "Estimated speed at 12 V", left: symbol("v", "12 V"),
      right: [symbol("v", "free"), quantity(d.driveSpeedAt12VMps, "m/s")],
    }]);
    for (const calculation of Object.values(c)) expect(calculation.steps?.length).toBeGreaterThan(0);
  });

  it("keeps both tank gearboxes and their stall caps in the structured force sum", () => {
    const cfg: RobotConfig = { ...robot(), drivetrainType: "differential", mass: "135 lb", slip: "200", cof: "2",
      maxV: "8", driveSpeedAt12V: "4.8", differential: {
        left: { motor: "NEO", count: 1, gearing: "6", wheel: "0.05 m" },
        right: { motor: "CIM", count: 2, gearing: "8", wheel: "0.0762 m" },
      } };
    const c = robotCalculations(cfg)!;
    const details = deriveConstraintDetails(cfg);
    for (const [index, side] of details.gearboxes.entries()) {
      const label = index === 0 ? "Left" : "Right";
      const suffix = index === 0 ? "L" : "R";
      const s = (base: string, index?: string) => symbol(base, index ? `${index}, ${suffix}` : suffix);
      expect(step(c.freeSpeed, `${label} wheel free speed (${side.count} × ${side.motor.name})`).right).toEqual([
        product(fraction(s("ω", "free"), s("G")), s("r")),
        product(fraction(quantity(side.motor.freeSpeedRadPerSec, "rad/s"), number(side.gearing)), quantity(side.wheelRadiusM, "m")),
        quantity(side.vFree, "m/s"),
      ]);
      expect(step(c.acceleration, `${label} wheel force per amp (${side.count} × ${side.motor.name})`).right).toEqual([
        product(fraction(s("τ", "stall"), s("I", "stall")), fraction(s("G"), s("r")), s("N")),
        product(fraction(quantity(side.motor.stallTorqueNm, "N·m"), quantity(side.motor.stallCurrentA, "A")), fraction(number(side.gearing), quantity(side.wheelRadiusM, "m")), number(side.count)),
        quantity(side.forcePerAmp, "N/A"),
      ]);
      expect(step(c.acceleration, `${label} peak current per motor`).right).toEqual([
        call("min", symbol("I", "limit"), s("I", "stall")),
        call("min", quantity(200, "A"), quantity(side.motor.stallCurrentA, "A")),
        quantity(side.motor.stallCurrentA, "A"),
      ]);
    }
    expect(step(c.freeSpeed, "Robot free speed").right).toEqual([
      call("min", symbol("v", "free, L"), symbol("v", "free, R")),
      call("min", ...details.gearboxes.map((side) => quantity(side.vFree, "m/s"))),
      quantity(details.constraints.maxVelocityMps, "m/s"),
    ]);
    for (const [label, suffix, value] of [
      ["Motor acceleration from total net force", "net", details.constraints.motorAccelerationMps2],
      ["Drivetrain loss acceleration at the 12 V speed", "loss", details.constraints.lossAccelerationMps2],
    ] as const) {
      expect(step(c.acceleration, label).right).toEqual([
        fraction(sum(symbol("F", `${suffix}, L`), symbol("F", `${suffix}, R`)), symbol("m")),
        fraction(sum(...details.gearboxes.map((side) => quantity(side[suffix], "N"))), quantity(details.massKg, "kg")),
        quantity(value, "m/s²"),
      ]);
    }
  });

  it.each([
    ["3", "4.8", "measured"],
    ["8", "4.8", "measured"],
    ["9", "8", "motor"],
  ] as const)("ignores legacy cap %s and uses measurement %s to show %s-limited velocity", (maxV, driveSpeedAt12V, cap) => {
    const cfg = { ...robot(), maxV, driveSpeedAt12V };
    const c = robotCalculations(cfg)!;
    const details = deriveConstraintDetails(cfg);
    const d = details.constraints;
    expect(c.driveSpeed.steps).toEqual([{
      label: "Measured speed at 12 V (entered value)", left: symbol("v", "12 V"),
      right: [quantity(Number(driveSpeedAt12V), "m/s")],
    }]);
    expect(step(c.velocityLimit, "Calculated velocity").right).toEqual([
      call("min", symbol("v", "12 V"), symbol("v", "free")),
      call("min", quantity(Number(driveSpeedAt12V), "m/s"), quantity(d.maxVelocityMps, "m/s")),
      quantity(cap === "measured" ? Number(driveSpeedAt12V) : d.maxVelocityMps, "m/s"),
    ]);
    const side = details.gearboxes[0];
    const rawCurrent = side.motor.stallCurrentA - (side.motor.stallCurrentA - side.motor.freeCurrentA) * d.driveSpeedAt12VMps / side.vFree;
    expect(step(c.acceleration, "Modules inferred loss current before clamping").right.at(-1)).toEqual(quantity(rawCurrent, "A"));
    expect(step(c.acceleration, "Modules clamped loss current per motor").right).toEqual([
      call("max", number(0), call("min", symbol("I", "raw, M"), symbol("I", "peak, M"))),
      call("max", quantity(0, "A"), call("min", quantity(rawCurrent, "A"), quantity(side.grossCurrent, "A"))),
      quantity(side.lossCurrent, "A"),
    ]);
    if (cap === "motor") {
      expect(rawCurrent).toBeLessThan(0);
      expect(side.lossCurrent).toBe(0);
    }
  });
});
