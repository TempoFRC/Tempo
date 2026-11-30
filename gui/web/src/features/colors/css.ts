// the active theme's colours as the CSS custom properties tokens.css
// declares. The default theme writes only the accent and leaves every other
// token to tokens.css and scrollbars.css.
import { mix, withAlpha, type Theme } from "./theme";

/** the tokens a theme other than the default writes, and where each comes from. */
function themeTokens(theme: Theme): Record<string, string> {
  const c = theme.colors;
  return {
    "--tempo-blue": c.trajectory,
    "--tempo-orange": c.robot,
    "--tempo-green": c.success,
    "--tempo-red": c.obstacle,
    "--tempo-purple": c.command,
    "--tempo-teal": c.rotation,
    "--tempo-alliance-blue": c.allianceBlue,
    "--tempo-alliance-red": c.allianceRed,
    "--tempo-ink": c.text,
    "--tempo-white": mix(c.text, "#ffffff", 0.3),
    "--tempo-muted": c.mutedText,
    "--tempo-faint": mix(c.mutedText, "#000000", 0.35),
    "--tempo-line": c.line,
    "--tempo-line-hi": theme.lineHi,
    "--tint-selection": withAlpha(c.selection, "0f"),
    "--tint-accent-08": withAlpha(c.selection, "14"),
    "--tempo-danger": theme.errorText,
    "--scrollbar-thumb": theme.scrollThumb,
  };
}

const THEMED = ["--tempo-blue", "--tempo-orange", "--tempo-green", "--tempo-red", "--tempo-purple", "--tempo-teal",
  "--tempo-alliance-blue", "--tempo-alliance-red", "--tempo-ink", "--tempo-white", "--tempo-muted", "--tempo-faint",
  "--tempo-line", "--tempo-line-hi", "--tint-selection", "--tint-accent-08", "--tempo-danger", "--scrollbar-thumb"];

export function applyThemeCss(theme: Theme, root: CSSStyleDeclaration = document.documentElement.style): void {
  root.setProperty("--tempo-accent", theme.colors.selection);
  root.setProperty("--tempo-accent-hi", theme.accentHi);
  root.setProperty("--tempo-accent-dim", theme.accentDim);
  root.setProperty("--tempo-on-accent", theme.onAccent);
  if (theme.isDefault) { for (const token of THEMED) root.removeProperty(token); return; }
  for (const [token, value] of Object.entries(themeTokens(theme))) root.setProperty(token, value);
}
