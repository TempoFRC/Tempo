export const APP_UI_FONT = "inter" as const;
export const UI_FONT_FAMILY = '"Tempo Inter", Inter, system-ui, sans-serif';
/** the --font-mono stack from styles/tokens.css. Canvas text cannot read a
 *  custom property, so the stack is repeated here. */
export const MONO_FONT_FAMILY = "ui-monospace, Consolas, Menlo, monospace";

export function applyUiFont(): void {
  document.documentElement.style.setProperty("--font-ui", UI_FONT_FAMILY);
}
