// the app surface turns text selection off; code, in every view that shows
// it, opts back in so part of it can be dragged over and copied.
import { expect, it } from "vitest";
import { readFileSync } from "node:fs";
import { resolve } from "node:path";

const tokens = readFileSync(resolve(__dirname, "./tokens.css"), "utf8");

it("opts inputs, code blocks and the source editor's lines back into text selection", () => {
  const rule = /:where\(([^)]*)\)\s*\{[^}]*user-select:\s*text/.exec(tokens);
  expect(rule).not.toBeNull();
  const selectors = rule![1].split(",").map((selector) => selector.trim());
  // textarea: the editable Field TOML; pre and code: read-only blocks; .cm-content: the Code screen's and the side panel's source.
  for (const selector of ["input", "textarea", "pre", "code", ".cm-content"]) expect(selectors).toContain(selector);
});
