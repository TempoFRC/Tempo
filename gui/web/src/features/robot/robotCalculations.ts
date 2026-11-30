import { formatNumber } from "../../units/measurements";
import { quantityText, type QuantityText, type TextQuantity } from "../../units/measurements";
import { call, difference, fraction, number, parentheses, power, product, quantity, sum as add, symbol } from "../../components/math/expression";
import type { EquationStep } from "../../components/math/expression";
import { configurationIssue } from "./configurationValidation";
import { deriveConstraintDetails } from "./deriveConstraints";
import type { RobotConfig } from "./robotStore";
import { mecanumWheelOffsetsSet } from "./mecanum";

export type Calculation = { title: string; lines: QuantityText[]; steps?: EquationStep[]; note?: QuantityText };

export type RobotCalculations = Record<"freeSpeed" | "driveSpeed" | "acceleration" | "centripetal" | "velocityLimit" | "angularVelocity" | "angularAcceleration" | "inertia", Calculation>;

const q = (value: number, unit: string): TextQuantity => ({ value, unit, significant: 7 });
const n = (value: number): string => formatNumber(value);

export function robotCalculations(cfg: RobotConfig): RobotCalculations | null {
  const details = deriveConstraintDetails(cfg);
  const d = details.constraints;
  if (configurationIssue(cfg, d)) return null;

  const groups = details.gearboxes.map((side, index) => ({
    ...side,
    label: cfg.drivetrainType === "differential" ? (index === 0 ? "Left" : "Right") : cfg.drivetrainType === "mecanum" ? "Wheels" : "Modules",
    index: cfg.drivetrainType === "differential" ? (index === 0 ? "L" : "R") : "M",
  }));
  const groupSymbol = (side: typeof groups[number], base: string, index?: string) =>
    symbol(base, index ? `${index}, ${side.index}` : side.index);
  const sum = (values: number[], unit: string): QuantityText => values.flatMap((value, index) => index ? [" + ", q(value, unit)] : [q(value, unit)]);
  const grip = quantityText`${n(details.cof)} × ${q(details.gravityMps2, "m/s²")} = ${q(d.maxCentripetalMps2, "m/s²")}`;
  const gripStep: EquationStep = {
    label: "Tire-grip acceleration",
    left: symbol("a", "grip"),
    right: [product(symbol("μ"), symbol("g")), product(number(details.cof), quantity(details.gravityMps2, "m/s²")), quantity(d.maxCentripetalMps2, "m/s²")],
    description: "μ is the wheel coefficient of friction and g is gravitational acceleration.",
  };
  const forceSteps: EquationStep[] = groups.flatMap((side) => {
    const s = (base: string, index?: string) => groupSymbol(side, base, index);
    const rawCurrent = side.motor.stallCurrentA
      - (side.motor.stallCurrentA - side.motor.freeCurrentA) * d.driveSpeedAt12VMps / side.vFree;
    return [
      {
        label: `${side.label} wheel force per amp (${side.count} × ${side.motor.name})`,
        left: s("k", "F"),
        right: [
          product(fraction(s("τ", "stall"), s("I", "stall")), fraction(s("G"), s("r")), s("N")),
          product(fraction(quantity(side.motor.stallTorqueNm, "N·m"), quantity(side.motor.stallCurrentA, "A")), fraction(number(side.gearing), quantity(side.wheelRadiusM, "m")), number(side.count)),
          quantity(side.forcePerAmp, "N/A"),
        ],
        description: "τ is stall torque, I is stall current, G is gearing, r is wheel radius, and N is motor count. The subscript identifies the motor group.",
      },
      {
        label: `${side.label} peak current per motor`,
        left: s("I", "peak"),
        right: [
          call("min", symbol("I", "limit"), s("I", "stall")),
          call("min", quantity(details.currentLimitA, "A"), quantity(side.motor.stallCurrentA, "A")),
          quantity(side.grossCurrent, "A"),
        ],
        description: "The smaller configured current limit or motor stall current sets peak current.",
      },
      {
        label: `${side.label} inferred loss current before clamping`,
        left: s("I", "raw"),
        right: [
          difference(s("I", "stall"), product(parentheses(difference(s("I", "stall"), s("I", "free"))), fraction(symbol("v", "12 V"), s("v", "free")))),
          difference(quantity(side.motor.stallCurrentA, "A"), product(parentheses(difference(quantity(side.motor.stallCurrentA, "A"), quantity(side.motor.freeCurrentA, "A"))), fraction(quantity(d.driveSpeedAt12VMps, "m/s"), quantity(side.vFree, "m/s")))),
          quantity(rawCurrent, "A"),
        ],
        description: "Stall and free currents describe one motor. The speed at 12 V and this group's wheel free speed determine the inferred loss current.",
      },
      {
        label: `${side.label} clamped loss current per motor`,
        left: s("I", "loss"),
        right: [
          call("max", number(0), call("min", s("I", "raw"), s("I", "peak"))),
          call("max", quantity(0, "A"), call("min", quantity(rawCurrent, "A"), quantity(side.grossCurrent, "A"))),
          quantity(side.lossCurrent, "A"),
        ],
        description: "Loss current lies between zero and peak current. Peak current is the smaller configured current limit or stall current.",
      },
      {
        label: `${side.label} net wheel force`,
        left: s("F", "net"),
        right: [
          product(call("max", number(0), difference(s("I", "peak"), product(number(0.15), s("I", "loss")))), s("k", "F")),
          product(call("max", quantity(0, "A"), difference(quantity(side.grossCurrent, "A"), product(number(0.15), quantity(side.lossCurrent, "A")))), quantity(side.forcePerAmp, "N/A")),
          quantity(side.net, "N"),
        ],
        description: "From rest the drive pays 15% of the loss it shows at the 12 V speed, about what its static friction takes; the rest grows with speed. The current left produces net wheel force through the group's force per amp.",
      },
      {
        label: `${side.label} drivetrain loss force at the 12 V speed`,
        left: s("F", "loss"),
        right: [
          product(s("I", "loss"), s("k", "F")),
          product(quantity(side.lossCurrent, "A"), quantity(side.forcePerAmp, "N/A")),
          quantity(side.loss, "N"),
        ],
        description: "Loss current multiplied by the group's force per amp gives the drivetrain loss force at the 12 V speed.",
      },
    ];
  });

  const inertia: Calculation = {
    title: "Robot MOI",
    steps: [{ label: details.estimatedInertia ? "Uniform bumper outline estimate" : "Configured robot MOI", left: symbol("J"),
      right: details.estimatedInertia ? [
        product(symbol("m"), power(symbol("k"), number(2))),
        product(quantity(details.massKg, "kg"), quantity(details.gyrationSqM2, "m²")),
        quantity(details.momentOfInertiaKgM2, "kg·m²"),
      ] : [quantity(details.momentOfInertiaKgM2, "kg·m²")],
      description: details.estimatedInertia
        ? "k² is the squared radius of gyration about the robot origin of a uniform plate over the bumper outline, the frame grown by its bumpers."
        : undefined,
    }],
    lines: [details.estimatedInertia
      ? quantityText`Estimated robot MOI = mass × k² of a uniform plate over the bumper outline about the robot origin = ${q(details.momentOfInertiaKgM2, "kg·m²")}.`
      : quantityText`Configured robot MOI = ${q(details.momentOfInertiaKgM2, "kg·m²")}.`],
    note: details.estimatedInertia
      ? "The estimate distributes total robot mass uniformly over the bumper outline, the frame grown by its bumpers, about the robot origin. Actual mass distribution and mechanisms change inertia. CAD or a measured yaw inertia can replace this estimate."
      : "Yaw inertia is about the vertical axis through the robot origin. Module offsets and the center of mass must use that same origin.",
  };
  const rotatingModules = details.angularModules.filter((module) => module.radiusM > 0);

  return {
    inertia,
    angularVelocity: {
      title: "Calculated angular velocity",
      steps: [{ label: "Pure-rotation wheel-speed limit", left: symbol("ω", "max"), right: [
        call("min", fraction(symbol("v", "i"), symbol("R", "i"))),
        call("min", ...rotatingModules.map((module) => fraction(quantity(module.speedMps, "m/s"), quantity(module.radiusM, "m")))),
        quantity(d.maxAngularVelocityRadS, "rad/s"),
      ], description: cfg.drivetrainType === "mecanum" && !mecanumWheelOffsetsSet(cfg)
        ? "R is the largest |x| + |y| over the bumper outline's corners, the lever arm the robot code derives without wheel offsets. Wheel speed is capped by the smaller calibrated 12 V speed or wheel free speed."
        : cfg.drivetrainType === "mecanum"
        ? "R is each wheel's |x| + |y| from the robot origin, the lever arm of a 45° roller. Wheel speed is capped by the smaller calibrated 12 V speed or wheel free speed."
        : "R is each module's distance from the robot origin. Wheel speed is capped by the smaller calibrated 12 V speed or module free speed." }],
      lines: [quantityText`Pure-rotation angular velocity = min(module wheel speed / module radius) = ${q(d.maxAngularVelocityRadS, "rad/s")}.`],
      note: "This scalar cap describes pure rotation. Simultaneous translation and rotation share the available wheel speed.",
    },
    angularAcceleration: !details.wheelPositions ? {
      title: "Calculated angular acceleration",
      steps: [{ label: "Turn change at the footprint lever arm", left: symbol("α", "max"), right: [
        fraction(symbol("a"), symbol("R")),
        fraction(quantity(d.maxAccelerationMps2, "m/s²"), quantity(rotatingModules[0]?.radiusM ?? NaN, "m")),
        quantity(d.maxAngularAccelerationRadS2, "rad/s²"),
      ], description: "R is the largest |x| + |y| over the bumper outline's corners. Without wheel offsets it can overstate the wheels' lever arm, so the cap takes the linear acceleration at that radius." }],
      lines: [quantityText`Starting angular acceleration = max acceleration / R = ${q(d.maxAngularAccelerationRadS2, "rad/s²")}.`],
      note: "Stating the wheel offsets gives the torque over inertia estimate.",
    } : {
      title: "Calculated angular acceleration",
      steps: [
        ...forceSteps,
        ...details.angularModules.map((module, index): EquationStep => ({
          label: `${cfg.drivetrainType === "mecanum" ? "Wheel" : "Module"} ${index + 1} tangential force`, left: symbol("F", String(index + 1)),
          right: [call("min", symbol("F", "motor"), fraction(product(symbol("μ"), symbol("m"), symbol("g")), symbol("N"))),
            call("min", quantity(module.motorForceN, "N"), quantity(module.gripForceN, "N")), quantity(module.forceN, "N")],
          description: cfg.drivetrainType === "mecanum"
            ? "Equal normal load across wheels caps each tractive force by its share of tire grip."
            : "Equal normal load across modules caps each tangential force by its share of tire grip.",
        })),
        { label: "Available yaw torque", left: symbol("τ"), right: [
          add(...details.angularModules.map((module) => product(quantity(module.radiusM, "m"), quantity(module.forceN, "N")))),
          quantity(details.angularTorqueNm, "N·m"),
        ] },
        ...inertia.steps!,
        { label: "Starting angular acceleration", left: symbol("α", "max"), right: [fraction(symbol("τ"), symbol("J")),
          fraction(quantity(details.angularTorqueNm, "N·m"), quantity(details.momentOfInertiaKgM2, "kg·m²")), quantity(d.maxAngularAccelerationRadS2, "rad/s²")] },
      ],
      lines: ["Each module force is the smaller net motor force or its equal share of tire grip.",
        quantityText`Yaw torque = sum(module radius × tangential force) = ${q(details.angularTorqueNm, "N·m")}.`,
        ...inertia.lines,
        quantityText`Starting angular acceleration = yaw torque / yaw inertia = ${q(d.maxAngularAccelerationRadS2, "rad/s²")}.`],
      note: quantityText`Pure rotation from rest assumes tangential wheel forces and a centered mass distribution. Current limits and calibrated drivetrain losses reduce motor force. Translation and rotation share traction. ${inertia.note ?? ""}`,
    },
    freeSpeed: {
      title: "Motor free speed",
      steps: [
        ...groups.map((side): EquationStep => ({
          label: `${side.label} wheel free speed (${side.count} × ${side.motor.name})`,
          left: groupSymbol(side, "v", "free"),
          right: [
            product(fraction(groupSymbol(side, "ω", "free"), groupSymbol(side, "G")), groupSymbol(side, "r")),
            product(fraction(quantity(side.motor.freeSpeedRadPerSec, "rad/s"), number(side.gearing)), quantity(side.wheelRadiusM, "m")),
            quantity(side.vFree, "m/s"),
          ],
          description: "ω is motor free angular speed, G is the drive ratio, and r is wheel radius. M identifies the modules; L and R identify the left and right gearboxes.",
        })),
        {
          label: "Robot free speed",
          left: symbol("v", "free"),
          right: groups.length > 1 ? [
            call("min", ...groups.map((side) => groupSymbol(side, "v", "free"))),
            call("min", ...groups.map((side) => quantity(side.vFree, "m/s"))),
            quantity(d.maxVelocityMps, "m/s"),
          ] : [groupSymbol(groups[0], "v", "free"), quantity(d.maxVelocityMps, "m/s")],
        },
      ],
      lines: [
        "Wheel free speed = motor free angular speed / drive ratio × wheel radius.",
        ...groups.map((side) => quantityText`${side.label} (${side.count} × ${side.motor.name}): ${q(side.motor.freeSpeedRadPerSec, "rad/s")} / ${n(side.gearing)} × ${q(side.wheelRadiusM, "m")} = ${q(side.vFree, "m/s")}.`),
        groups.length > 1
          ? quantityText`Robot free speed = min(${groups.flatMap((side, index) => index ? [", ", q(side.vFree, "m/s")] : [q(side.vFree, "m/s")])}) = ${q(d.maxVelocityMps, "m/s")}.`
          : quantityText`Robot free speed = ${q(d.maxVelocityMps, "m/s")}.`,
      ],
      note: cfg.drivetrainType === "differential"
        ? "Motor count scales wheel force. The slower gearbox sets differential free speed."
        : cfg.drivetrainType === "mecanum"
          ? "Motor count scales wheel force; all four wheels share the same free speed. Strafing reaches the strafe efficiency share of it."
          : "Motor count scales wheel force; all four modules share the same free speed.",
    },
    driveSpeed: {
      title: "Drive speed at 12 V",
      steps: [{
        label: d.measuredDriveSpeed ? "Measured speed at 12 V (entered value)" : "Estimated speed at 12 V",
        left: symbol("v", "12 V"),
        right: d.measuredDriveSpeed ? [quantity(d.driveSpeedAt12VMps, "m/s")]
          : [symbol("v", "free"), quantity(d.driveSpeedAt12VMps, "m/s")],
      }],
      lines: [d.measuredDriveSpeed
        ? quantityText`Measured steady-state speed at 12 V = ${q(d.driveSpeedAt12VMps, "m/s")}.`
        : quantityText`Estimated drive speed at 12 V = robot free speed = ${q(d.driveSpeedAt12VMps, "m/s")}.`],
      note: `${d.measuredDriveSpeed ? "The measured speed" : "No measured speed is configured. The motor estimate"} supplies the drivetrain loss calculation. Path limit overrides do not change this speed.`,
    },
    acceleration: {
      title: "Max acceleration",
      steps: [
        ...forceSteps,
        {
          label: "Motor acceleration from total net force",
          left: symbol("a", "motor"),
          right: [
            fraction(add(...groups.map((side) => groupSymbol(side, "F", "net"))), symbol("m")),
            fraction(add(...groups.map((side) => quantity(side.net, "N"))), quantity(details.massKg, "kg")),
            quantity(d.motorAccelerationMps2, "m/s²"),
          ],
          description: "m is robot mass. Net wheel forces from all motor groups are summed before dividing by mass.",
        },
        {
          label: "Drivetrain loss acceleration at the 12 V speed",
          left: symbol("a", "loss"),
          right: [
            fraction(add(...groups.map((side) => groupSymbol(side, "F", "loss"))), symbol("m")),
            fraction(add(...groups.map((side) => quantity(side.loss, "N"))), quantity(details.massKg, "kg")),
            quantity(d.lossAccelerationMps2, "m/s²"),
          ],
          description: "Total drivetrain loss force at the 12 V speed divided by robot mass gives loss acceleration there.",
        },
        gripStep,
        {
          label: "Maximum acceleration",
          left: symbol("a", "max"),
          right: [
            call("min", symbol("a", "motor"), symbol("a", "grip")),
            call("min", quantity(d.motorAccelerationMps2, "m/s²"), quantity(d.maxCentripetalMps2, "m/s²")),
            quantity(d.maxAccelerationMps2, "m/s²"),
          ],
        },
      ],
      lines: [
        "Wheel force per amp = (stall torque / stall current) × gearing / wheel radius × motor count.",
        ...groups.flatMap((side) => [
          quantityText`${side.label} (${side.count} × ${side.motor.name}): (${q(side.motor.stallTorqueNm, "N·m")} / ${n(side.motor.stallCurrentA)} A) × ${n(side.gearing)} / ${q(side.wheelRadiusM, "m")} × ${side.count} = ${n(side.forcePerAmp)} N/A.`,
          `${side.label} peak current = min(configured ${n(details.currentLimitA)} A, stall ${n(side.motor.stallCurrentA)} A) = ${n(side.grossCurrent)} A per motor.`,
          quantityText`${side.label} loss current = clamp(${n(side.motor.stallCurrentA)} A - (${n(side.motor.stallCurrentA)} A - ${n(side.motor.freeCurrentA)} A) × ${q(d.driveSpeedAt12VMps, "m/s")} / ${q(side.vFree, "m/s")}, 0 A, min(${n(details.currentLimitA)} A, ${n(side.motor.stallCurrentA)} A)) = ${n(side.lossCurrent)} A per motor.`,
          `${side.label} net force from rest = max(0 A, ${n(side.grossCurrent)} A - 0.15 × ${n(side.lossCurrent)} A) × ${n(side.forcePerAmp)} N/A = ${n(side.net)} N.`,
          `${side.label} loss force at the 12 V speed = ${n(side.lossCurrent)} A × ${n(side.forcePerAmp)} N/A = ${n(side.loss)} N.`,
        ]),
        quantityText`Motor acceleration = (${sum(groups.map((side) => side.net), "N")}) / ${q(details.massKg, "kg")} = ${q(d.motorAccelerationMps2, "m/s²")}.`,
        quantityText`Loss acceleration at the 12 V speed = (${sum(groups.map((side) => side.loss), "N")}) / ${q(details.massKg, "kg")} = ${q(d.lossAccelerationMps2, "m/s²")}.`,
        quantityText`Grip acceleration = COF × gravity = ${grip}.`,
        quantityText`Max acceleration = min(motor ${q(d.motorAccelerationMps2, "m/s²")}, grip ${q(d.maxCentripetalMps2, "m/s²")}) = ${q(d.maxAccelerationMps2, "m/s²")}.`,
      ],
      note: `Limited by ${d.accelerationLimiter === "grip" ? "tire grip" : "motor force"}. Loss current is inferred from the 12 V speed and clamped between zero and the smaller configured or stall current. From rest the drive pays 15% of it; paths ask for less acceleration as they near the 12 V speed.`,
    },
    centripetal: {
      title: "Max centripetal acceleration",
      steps: [{ ...gripStep, label: "Maximum centripetal acceleration", left: symbol("a", "centripetal") }],
      lines: ["Centripetal acceleration limit = wheel COF × gravity.", quantityText`${grip}.`],
      note: "This tire-grip cap also limits longitudinal acceleration.",
    },
    velocityLimit: {
      title: "Calculated velocity",
      steps: [{
        label: "Calculated velocity",
        left: symbol("v", "limit"),
        right: [
          call("min", symbol("v", "12 V"), symbol("v", "free")),
          call("min", quantity(d.driveSpeedAt12VMps, "m/s"), quantity(d.maxVelocityMps, "m/s")),
          quantity(d.velocityLimitMps, "m/s"),
        ],
        description: "Calculated velocity is the smaller speed at 12 V or theoretical robot free speed.",
      }],
      lines: [
        "Calculated velocity = min(drive speed at 12 V, motor free speed).",
        quantityText`min(${q(d.driveSpeedAt12VMps, "m/s")}, ${q(d.maxVelocityMps, "m/s")}) = ${q(d.velocityLimitMps, "m/s")}.`,
      ],
      note: "A custom default velocity replaces this result without changing drivetrain loss or calculated acceleration.",
    },
  };
}
