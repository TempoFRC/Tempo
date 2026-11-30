// a theme resolved for drawing: its named colours and the ones derived from
// them. A derived colour whose source still has its default value keeps the
// editor's own shade, so the default theme resolves to exactly the literals
// tokens.css and the drawing code declare.
import { DEFAULT_COLORS, STEP_NAMES, type ColorName, type ThemeColors } from "./palette";
import { hexOf, luminance, rgbOf } from "./vision";

export interface Theme {
  readonly colors: ThemeColors;
  /** every named colour is the default's. */
  readonly isDefault: boolean;
  /** the colours of the steps that drive, the starting route first. */
  readonly steps: readonly string[];
  readonly stepNeutral: string;
  /** the accent's hover, its dim backing and the ink on it. */
  readonly accentHi: string;
  readonly accentDim: string;
  readonly onAccent: string;
  /** a command's marker along a route, lighter than the command colour so it reads on a route. */
  readonly commandMark: string;
  /** an avoid zone's outline and wash. */
  readonly avoid: string;
  /** error text on the Robot Configuration code panel. */
  readonly errorText: string;
  /** a saved waypoint's outline on the Waypoints field. */
  readonly poseOutline: string;
  /** the Blue and Red alliance toggles' pressed fills. */
  readonly allianceBlueOn: string;
  readonly allianceRedOn: string;
  /** an AprilTag's mark over a game pack's field image. */
  readonly tagMark: string;
  /** a border on hover. */
  readonly lineHi: string;
  /** the bumpers of the robot drawn whole: the Robot Configuration diagram. */
  readonly bumper: string;
  /** the plain route the Key's command samples sit on. */
  readonly keyRoute: string;
  /** a scrollbar's thumb. */
  readonly scrollThumb: string;
  /** the speed scale from stopped to full speed: obstacle, robot, selection, success. */
  readonly speedStops: readonly (readonly [number, readonly [number, number, number]])[];
}

/** `name`'s derived shade: the editor's own while `name` keeps its default, else `derive` of the new colour. */
function anchored(colors: ThemeColors, name: ColorName, own: string, derive: (color: string) => string): string {
  return colors[name] === DEFAULT_COLORS[name] ? own : derive(colors[name]);
}

/** `color` moved `t` of the way to `toward`. */
export function mix(color: string, toward: string, t: number): string {
  const a = rgbOf(color), b = rgbOf(toward);
  return hexOf(a.map((v, i) => v + (b[i] - v) * t));
}

/** a #rrggbb colour at `alpha`, as canvas and CSS take it. */
export function rgba(color: string, alpha: number): string {
  const [r, g, b] = rgbOf(color);
  return `rgba(${r},${g},${b},${alpha})`;
}

/** a #rrggbb colour with a two-digit hex alpha, as #rrggbbaa. */
export function withAlpha(color: string, alpha: string): string {
  return `${color.slice(0, 7)}${alpha}`;
}

export function resolveTheme(colors: ThemeColors): Theme {
  const isDefault = (Object.keys(DEFAULT_COLORS) as ColorName[]).every((name) => colors[name] === DEFAULT_COLORS[name]);
  const stop = (u: number, name: ColorName) => [u, rgbOf(colors[name])] as const;
  return {
    colors, isDefault,
    steps: STEP_NAMES.map((name) => colors[name]),
    stepNeutral: colors.stepNeutral,
    accentHi: anchored(colors, "selection", "#ffd97a", (c) => mix(c, "#ffffff", 0.35)),
    accentDim: anchored(colors, "selection", "#3d2e00", (c) => mix(c, "#000000", 0.76)),
    onAccent: anchored(colors, "selection", "#1a1205", (c) => luminance(c) > 0.3 ? mix(c, "#000000", 0.9) : "#ffffff"),
    commandMark: anchored(colors, "command", "#b794e6", (c) => mix(c, "#ffffff", 0.3)),
    avoid: anchored(colors, "obstacle", "#d27378", (c) => c),
    errorText: anchored(colors, "obstacle", "#e26b78", (c) => mix(c, "#ffffff", 0.1)),
    poseOutline: anchored(colors, "trajectory", "#5aa9ff", (c) => mix(c, "#ffffff", 0.15)),
    allianceBlueOn: anchored(colors, "allianceBlue", "#1f2168", (c) => mix(c, "#000000", 0.6)),
    allianceRedOn: anchored(colors, "allianceRed", "#692325", (c) => mix(c, "#000000", 0.6)),
    tagMark: anchored(colors, "success", "#22d36a", (c) => c),
    lineHi: anchored(colors, "line", "#3a3a3a", (c) => mix(c, "#ffffff", 0.07)),
    bumper: anchored(colors, "allianceRed", "#c8202e", (c) => c),
    keyRoute: anchored(colors, "trajectory", "#8fa3b8", (c) => mix(c, "#d4d4d4", 0.45)),
    scrollThumb: anchored(colors, "mutedText", "#737373", (c) => mix(c, "#000000", 0.2)),
    speedStops: [stop(0, "obstacle"), stop(0.4, "robot"), stop(0.7, "selection"), stop(1, "success")],
  };
}

export const DEFAULT_THEME: Theme = resolveTheme(DEFAULT_COLORS);

/** a label's ink on a canvas or a Key sample: `own` while the theme keeps the default text colour, else its text colour. */
export function labelInk(theme: Theme, own: string): string {
  return theme.colors.text === DEFAULT_COLORS.text ? own : theme.colors.text;
}

/** a secondary label's ink: `own` while the theme keeps the default secondary text, else its secondary text. */
export function quietInk(theme: Theme, own: string): string {
  return theme.colors.mutedText === DEFAULT_COLORS.mutedText ? own : theme.colors.mutedText;
}
