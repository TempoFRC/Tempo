import { activeTheme } from "../features/colors/colorStore";
import { applyThemeCss } from "../features/colors/css";

export const APP_THEME_ID = "10219" as const;

/** writes the active colour theme's CSS tokens: the 10219 accent and, for a theme other than the default, its colours. */
export function applyTheme(): void {
  applyThemeCss(activeTheme());
}
