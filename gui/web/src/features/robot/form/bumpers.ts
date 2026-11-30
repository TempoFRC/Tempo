import { measurement, quantityText } from "../../../units/measurements";
// bumper bindings share the robot form context with the diagram's corner editor.

import type { RobotConfig as RobotCfg } from "../robotStore";
import { parseLen } from "../../../units/measurements";
import { buildRegistry, type Binding } from "../../../components/form/registry";
import { registerDefaultSchema } from "../../../components/form/layoutStore";
import type { PageSchema } from "../../../components/form/Schema";

export const BUMPER_PAGE = "robot.bumpers";

export interface BumperFormCtx {
  cfg: RobotCfg;
  setBump: (patch: Partial<RobotCfg["bumper"]>) => void;
  /** the settings the team's code owns. */
  held?: ReadonlySet<string>;
}

const meters = (v: string) => quantityText`= ${measurement(parseLen(v), "m")}`;
const CORNER_OPTIONS = [
  { value: "square", label: "Square" },
  { value: "round", label: "Round" },
  { value: "chamfer", label: "Chamfer" },
];

const heldShape = (c: BumperFormCtx) => !!c.held?.has("bumper.shape");

/** the four thicknesses, which differ only in which key they touch. */
const side = (key: "front" | "back" | "left" | "right", label: string): Binding<BumperFormCtx> => ({
  key: `bumper.${key}`, label, type: "length",
  read: (c) => c.cfg.bumper[key],
  write: (c, v) => c.setBump({ [key]: v } as Partial<RobotCfg["bumper"]>),
  held: (c) => !!c.held?.has(`bumper${key[0].toUpperCase()}${key.slice(1)}`),
  si: (c) => meters(c.cfg.bumper[key]),
});

export const BUMPER_BINDINGS: Binding<BumperFormCtx>[] = [
  side("front", "Front"),
  side("back", "Back"),
  side("left", "Left"),
  side("right", "Right"),
  {
    key: "bumper.perCorner", label: "Corner shape", type: "bool",
    held: heldShape,
    hint: "One shape for all four corners, or a shape per corner.",
    read: (c) => String(c.cfg.bumper.perCorner),
    write: (c, v) => c.setBump({ perCorner: v === "true",
      ...(v === "true" && !c.cfg.bumper.perCorner ? { corners: {
        fl: c.cfg.bumper.style, fr: c.cfg.bumper.style, bl: c.cfg.bumper.style, br: c.cfg.bumper.style,
      } } : {}),
    }),
    options: () => [{ value: "false", label: "Same on all 4" }, { value: "true", label: "Per corner" }],
  },
  {
    key: "bumper.style", label: "Shape", type: "enum",
    held: heldShape,
    // meaningless while each corner carries its own shape.
    when: (c) => !c.cfg.bumper.perCorner,
    read: (c) => c.cfg.bumper.style,
    write: (c, v) => c.setBump({ style: v as RobotCfg["bumper"]["style"] }),
    options: () => CORNER_OPTIONS,
  },
  {
    key: "bumper.radius", label: "Corner radius", type: "length",
    held: heldShape,
    hint: "Used by every corner set to Round.",
    when: (c) => usesShape(c.cfg, "round"),
    read: (c) => c.cfg.bumper.radius,
    write: (c, v) => c.setBump({ radius: v }),
    si: (c) => meters(c.cfg.bumper.radius),
  },
  {
    key: "bumper.chamfer", label: "Chamfer", type: "length",
    held: heldShape,
    hint: "Used by every corner set to Chamfer.",
    when: (c) => usesShape(c.cfg, "chamfer"),
    read: (c) => c.cfg.bumper.chamfer,
    write: (c, v) => c.setBump({ chamfer: v }),
    si: (c) => meters(c.cfg.bumper.chamfer),
  },
];

/** whether any corner in play uses this shape, per-corner or not. */
function usesShape(cfg: RobotCfg, shape: string): boolean {
  const inUse = cfg.bumper.perCorner ? Object.values(cfg.bumper.corners) : [cfg.bumper.style];
  return inUse.includes(shape as RobotCfg["bumper"]["style"]);
}

export const bumperRegistry = buildRegistry(BUMPER_BINDINGS);

export const BUMPER_DEFAULT: PageSchema = {
  version: 1,
  page: BUMPER_PAGE,
  columns: 12,
  sections: [
    {
      id: "thickness", title: "Bumper thickness", collapsed: false,
      items: [
        { kind: "field", id: "b-front", key: "bumper.front", span: 6, visible: true },
        { kind: "field", id: "b-back", key: "bumper.back", span: 6, visible: true },
        { kind: "field", id: "b-left", key: "bumper.left", span: 6, visible: true },
        { kind: "field", id: "b-right", key: "bumper.right", span: 6, visible: true },
      ],
    },
    {
      id: "corners", title: "Corner shape", collapsed: false,
      items: [
        { kind: "field", id: "b-percorner", key: "bumper.perCorner", label: "", control: "segmented", span: 12, visible: true },
        { kind: "field", id: "b-style", key: "bumper.style", label: "", control: "segmented", span: 12, visible: true },
        { kind: "custom", id: "b-grid", key: "cornerGrid", span: 12, visible: true },
        { kind: "field", id: "b-radius", key: "bumper.radius", span: 6, visible: true },
        { kind: "field", id: "b-chamfer", key: "bumper.chamfer", span: 6, visible: true },
      ],
    },
  ],
};

registerDefaultSchema(BUMPER_DEFAULT);
