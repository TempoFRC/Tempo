// canvas palette helpers. Canvas 2D cannot read CSS custom properties, so the
// field draws with the active colour theme's values (features/colors) and
// the chrome reads the same theme through tokens.css.
import { activeTheme } from "../features/colors/colorStore";
import { DEFAULT_THEME, type Theme } from "../features/colors/theme";

/** the default theme's ink for text drawn on a saturated fill. */
export const INK_ON_FILL = DEFAULT_THEME.onAccent;

/** ink for text drawn on a saturated fill. Mirrors --ink-on-fill. */
export function inkOnFill(theme: Theme = activeTheme()): string {
  return theme.onAccent;
}

/** colour for a normalised 0..1 speed: the theme's obstacle, robot, selection and success colours from stopped to full speed. */
export function speedColorNorm(u: number, theme: Theme = activeTheme()): string {
  const stops = theme.speedStops;
  const f = Math.min(1, Math.max(0, Number.isFinite(u) ? u : 0));
  let a = stops[0], b = stops[stops.length - 1];
  for (let i = 0; i < stops.length - 1; i++) {
    if (f >= stops[i][0] && f <= stops[i + 1][0]) { a = stops[i]; b = stops[i + 1]; break; }
  }
  const span = b[0] - a[0] || 1;
  const t = (f - a[0]) / span;
  const ch = (i: number) => Math.round(a[1][i] + (b[1][i] - a[1][i]) * t);
  const hex = (n: number) => n.toString(16).padStart(2, "0");
  return `#${hex(ch(0))}${hex(ch(1))}${hex(ch(2))}`;
}

/** colour for a speed against a maximum. */
export function speedColor(speed: number, maxSpeed: number, theme: Theme = activeTheme()): string {
  return speedColorNorm(maxSpeed <= 0 ? 0 : speed / maxSpeed, theme);
}

/** a Rotation Lock draws in the theme's obstacle red and a Rotation Key in its
 *  success green, matching --rotation-lock and --rotation-key. */
export function lockMarkerColor(kind: "lock" | "key", theme: Theme = activeTheme()): string {
  return kind === "lock" ? theme.colors.obstacle : theme.colors.success;
}
