/** input types that take no typed text: undo, Escape and Delete still reach the page from them. */
const UNTYPED_INPUTS = new Set(["button", "checkbox", "color", "file", "image", "radio", "range", "reset", "submit"]);

/**
 * whether a key goes to what the user is typing: a text field or editor, or a
 * menu open under its combobox. A closed Select is a button, and undo works
 * from it as from any button.
 */
export function isTyping(el: HTMLElement | null): boolean {
  if (!el || typeof el.closest !== "function") return false;
  if (el.tagName === "INPUT") return !UNTYPED_INPUTS.has((el as HTMLInputElement).type);
  if (el.tagName === "TEXTAREA" || el.tagName === "SELECT" || el.isContentEditable || el.closest('[contenteditable="true"]') != null) return true;
  return el.closest('[role="combobox"][aria-expanded="true"]') != null;
}
