// core input uses standard TOML comments, metre keys, and no editor-only metadata.
// unchanged values and line positions retain their authored text.

import { EDITOR_META_KEYS } from "./parseToml";
import { IN_TO_M, M_KEY_FOR } from "./units";
import { normalizeTomlComments, stripTomlComments, tomlKeyLines } from "./tomlSyntax";

/** scale every number in a TOML value's text, keeping its shape and spacing. */
function scaleNumbers(text: string, k: number): string {
  return text.replace(/-?\d+(?:\.\d+)?(?:[eE][-+]?\d+)?/g, (n) => {
    const v = Number(n) * k;
    return String(v);
  });
}

/**
 * convert editor-only syntax without re-emitting the document or moving its lines.
 * Keys are read as TOML reads them, so a quoted inch key converts and a quoted
 * `[meta]` link is left out like a bare one.
 */
export function packTomlForCore(toml: string): string {
  toml = normalizeTomlComments(toml);
  const converted = tomlKeyLines(toml).flatMap((entry) => {
    const metreKey = Object.hasOwn(M_KEY_FOR, entry.key) ? M_KEY_FOR[entry.key] : undefined;
    // metadata lines stay, commented out, which keeps core errors aligned with the editor.
    const editorOnly = entry.table === "meta" && EDITOR_META_KEYS.includes(entry.key);
    return metreKey || editorOnly ? [{ entry, metreKey, editorOnly }] : [];
  });
  if (!converted.length) return toml;

  const lines = toml.split("\n");
  const codeLines = stripTomlComments(toml).split("\n");
  for (const { entry, metreKey, editorOnly } of converted) {
    // an array value may continue over the following lines; those lines belong to the key that opened it.
    for (let n = entry.line; n <= entry.endLine; n++) {
      const code = codeLines[n].trimEnd();
      const suffix = lines[n].slice(code.length);
      if (editorOnly) {
        if (code.trim()) lines[n] = `${/^\s*/.exec(code)![0]}# ${code.trimStart()}${suffix}`;
      } else {
        lines[n] = n === entry.line ? `${entry.indent}${metreKey}${entry.equals}${scaleNumbers(entry.value, IN_TO_M)}${suffix}`
          : `${scaleNumbers(code, IN_TO_M)}${suffix}`;
      }
    }
  }
  return lines.join("\n");
}
