import { measurement, quantityText } from "../../../units/measurements";
// Swerve hardware is shared across modules; positions belong to each module.
// Mecanum shares one motor, reduction and wheel radius across its four wheels.
// Differential drivetrains keep the track width beside independent left and right
// gearbox fields.

import type { RobotConfig as RobotCfg } from "../robotStore";
import { parseLen } from "../../../units/measurements";
import { MOTORS as MOTOR_SPECS, modulesHaveDifferentHardware } from "../deriveConstraints";
import { buildRegistry, type Binding } from "../../../components/form/registry";
import { registerDefaultSchema } from "../../../components/form/layoutStore";
import type { PageSchema } from "../../../components/form/Schema";

export const SWERVE_PAGE = "robot.powertrain.swerve";
export const TANK_PAGE = "robot.powertrain.tank";
export const MECANUM_PAGE = "robot.powertrain.mecanum";

const MOTOR_OPTIONS = Object.keys(MOTOR_SPECS).map((name) => ({ value: name, label: name }));
/** a wheel radius to the tenth of a millimeter it is stored to. */
const wheelMeters = (v: string) => quantityText`= ${{ ...measurement(parseLen(v), "m"), places: 4 }}`;

// swerve

type Module = RobotCfg["modules"][number];

export interface SwerveFormCtx {
  cfg: RobotCfg;
  setHardware: (patch: Partial<Pick<Module, "motor" | "gearing" | "wheel">>) => void;
  /** the settings the team's code owns. */
  held?: ReadonlySet<string>;
}

export const SWERVE_BINDINGS: Binding<SwerveFormCtx>[] = [
  ...(["motor", "gearing", "wheel"] as const).map((field): Binding<SwerveFormCtx> => ({
    key: `module.${field}`, label: field === "motor" ? "Drive motor" : field === "gearing" ? "Drive reduction" : "Wheel radius",
    type: field === "motor" ? "enum" : field === "wheel" ? "length" : "text",
    read: (c) => c.cfg.modules[0]?.[field] ?? "",
    write: (c, value) => c.setHardware({ [field]: value }),
    held: (c) => !!c.held?.has(field === "wheel" ? "wheelRadius" : field),
    when: (c) => !modulesHaveDifferentHardware(c.cfg),
    ...(field === "motor" ? { options: () => MOTOR_OPTIONS } : field === "gearing" ? {
      unit: "",
      hint: "Motor rotations per wheel rotation. A value of 6.12 means a 6.12:1 reduction. Selecting a gear preset fills this value; editing it overrides the preset reduction.",
      si: () => ": 1 reduction",
    } : { places: 4, si: (c: SwerveFormCtx) => wheelMeters(c.cfg.modules[0]?.wheel ?? "") }),
  })),
];

export const swerveRegistry = buildRegistry(SWERVE_BINDINGS);

// mecanum

const MECANUM_HINTS: Record<string, string> = {
  "module.gearing": "Motor rotations per wheel rotation. A value of 12.75 means a 12.75:1 reduction.",
  "module.wheel": "Radius of the four mecanum wheels. With the drive motor and reduction it sets the drivetrain's free speed.",
};

export const MECANUM_BINDINGS: Binding<SwerveFormCtx>[] = SWERVE_BINDINGS
  .map((binding) => MECANUM_HINTS[binding.key] ? { ...binding, hint: MECANUM_HINTS[binding.key] } : binding);

export const mecanumRegistry = buildRegistry(MECANUM_BINDINGS);

export const SWERVE_DEFAULT: PageSchema = {
  version: 1,
  page: SWERVE_PAGE,
  columns: 12,
  sections: [
    {
      id: "power", title: "Drive hardware", collapsed: false,
      items: [
        { kind: "custom", id: "p-status", key: "hardwareStatus", span: 12, visible: true },
        { kind: "custom", id: "p-cots", key: "cotsPreset", span: 12, visible: true },
        { kind: "field", id: "p-motor", key: "module.motor", span: 12, visible: true },
        { kind: "field", id: "p-gear", key: "module.gearing", span: 6, visible: true },
        { kind: "field", id: "p-wheel", key: "module.wheel", span: 6, visible: true },
      ],
    },
    {
      id: "offset", title: "Module positions", collapsed: false,
      items: [
        { kind: "custom", id: "p-positions", key: "modulePositions", span: 12, visible: true },
      ],
    },
  ],
};

// the section ids match the swerve page, so picking a wheel on the diagram focuses its position row.
export const MECANUM_DEFAULT: PageSchema = {
  version: 1,
  page: MECANUM_PAGE,
  columns: 12,
  sections: [
    {
      id: "power", title: "Wheel gearboxes", collapsed: false,
      items: [
        { kind: "custom", id: "m-status", key: "hardwareStatus", span: 12, visible: true },
        { kind: "field", id: "m-motor", key: "module.motor", span: 12, visible: true },
        { kind: "field", id: "m-gear", key: "module.gearing", span: 6, visible: true },
        { kind: "field", id: "m-wheel", key: "module.wheel", span: 6, visible: true },
      ],
    },
    {
      id: "offset", title: "Wheel positions", collapsed: false,
      items: [
        { kind: "custom", id: "m-positions", key: "modulePositions", span: 12, visible: true },
      ],
    },
  ],
};

// tank

type Side = RobotCfg["differential"]["left"];

export interface TankFormCtx {
  cfg: RobotCfg;
  setSide: (side: "left" | "right", patch: Partial<Side>) => void;
  setTrackWidth: (value: string) => void;
  /** the settings the team's code owns. */
  held?: ReadonlySet<string>;
}

const sideBinding = (
  side: "left" | "right",
  field: "motor" | "gearing" | "wheel" | "count",
  label: string,
  extra: Partial<Binding<TankFormCtx>> = {},
): Binding<TankFormCtx> => ({
  key: `differential.${side}.${field}`, label, type: "text",
  aria: `${side} ${label.toLowerCase()}`,
  read: (c) => String(c.cfg.differential[side][field]),
  write: (c, v) => c.setSide(side, { [field]: field === "count" ? Number(v) : v } as unknown as Partial<Side>),
  held: (c) => !!c.held?.has(`tank.${side}`),
  ...extra,
});

const TRACK_WIDTH: Binding<TankFormCtx> = {
  key: "trackWidth", label: "Track width", type: "length",
  hint: "Distance between the left and right wheels, used to plan paths that the differential drivetrain can follow.",
  read: (c) => c.cfg.trackWidth,
  write: (c, v) => c.setTrackWidth(v),
  held: (c) => !!c.held?.has("trackWidth"),
  si: (c) => quantityText`= ${measurement(parseLen(c.cfg.trackWidth), "m")}`,
};

export const TANK_BINDINGS: Binding<TankFormCtx>[] = [TRACK_WIDTH, ...(["left", "right"] as const).flatMap((side) => [
  sideBinding(side, "motor", "Drive motor", { type: "enum", options: () => MOTOR_OPTIONS }),
  sideBinding(side, "count", "Motors", {
    type: "enum",
    hint: "How many motors drive this side. R502 caps the robot at four.",
    options: () => [{ value: "1", label: "1" }, { value: "2", label: "2" }],
  }),
  sideBinding(side, "gearing", "Drive reduction", {
    unit: "",
    hint: "Total reduction from motor to wheel (e.g. 8.45).",
    si: () => ": 1 reduction",
  }),
  sideBinding(side, "wheel", "Wheel radius", {
    type: "length", places: 4, si: (c) => wheelMeters(c.cfg.differential[side].wheel),
  }),
])];

export const tankRegistry = buildRegistry(TANK_BINDINGS);

export const TANK_DEFAULT: PageSchema = {
  version: 1,
  page: TANK_PAGE,
  columns: 12,
  sections: [
    {
      id: "track", title: "Wheel track", collapsed: false,
      items: [{ kind: "field" as const, id: "t-track", key: "trackWidth", span: 6, visible: true }],
    },
    {
      id: "budget", title: "Tank gearboxes", collapsed: false,
      items: [{ kind: "custom" as const, id: "t-budget", key: "motorBudget", span: 12, visible: true }],
    },
    ...(["left", "right"] as const).map((side) => ({
    id: `${side}-gearbox`,
    title: `${side === "left" ? "Left" : "Right"} gearbox`,
    collapsed: false,
    items: [
      { kind: "field" as const, id: `t-${side}-motor`, key: `differential.${side}.motor`, span: 12, visible: true },
      { kind: "field" as const, id: `t-${side}-count`, key: `differential.${side}.count`, control: "segmented" as const, span: 12, visible: true },
      { kind: "field" as const, id: `t-${side}-gear`, key: `differential.${side}.gearing`, span: 12, visible: true },
      { kind: "field" as const, id: `t-${side}-wheel`, key: `differential.${side}.wheel`, span: 12, visible: true },
    ],
  })),
  ],
};

registerDefaultSchema(SWERVE_DEFAULT);
registerDefaultSchema(MECANUM_DEFAULT);
registerDefaultSchema(TANK_DEFAULT);
