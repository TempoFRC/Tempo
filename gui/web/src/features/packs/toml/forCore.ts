// core input uses standard TOML comments, metre keys, and no editor-only metadata.
// unchanged values and line positions retain their authored text.

import { EDITOR_META_KEYS, bracketDebt } from "./parseToml";
import { IN_TO_M, M_KEY_FOR } from "./units";
import { normalizeTomlComments, stripTomlComments } from "./tomlSyntax";

const KEY_LINE = /^(\s*)([A-Za-z_][A-Za-z0-9_]*)(\s*=\s*)(.*)$/;

/** scale every number in a TOML value's text, keeping its shape and spacing. */
function scaleNumbers(text: string, k: number): string {
  return text.replace(/-?\d+(?:\.\d+)?(?:[eE][-+]?\d+)?/g, (n) => {
    const v = Number(n) * k;
    return String(v);
  });
}

/**
 * convert editor-only syntax without re-emitting the document or moving its lines.
 */
export function packTomlForCore(toml: string): string {
  toml = normalizeTomlComments(toml);
  const inchKeys = Object.keys(M_KEY_FOR);
  if (!inchKeys.some((k) => toml.includes(k)) && !EDITOR_META_KEYS.some((k) => toml.includes(k))) return toml;

  const lines = toml.split("\n");
  const codeLines = stripTomlComments(toml).split("\n");
  let table = "";
  // an array value may continue over the following lines until its brackets
  // balance; those lines belong to the key that opened it.
  let openBrackets = 0;
  let scalingOpenValue = false;
  const out: string[] = lines.map((line, index) => {
    const code = codeLines[index].trimEnd();
    const suffix = line.slice(code.length);
    if (openBrackets > 0) {
      openBrackets += bracketDebt(code);
      return scalingOpenValue ? `${scaleNumbers(code, IN_TO_M)}${suffix}` : line;
    }
    const header = /^\s*\[+\s*([^\]]+?)\s*\]+\s*$/.exec(code);
    if (header) { table = header[1]; return line; }
    const m = KEY_LINE.exec(code);
    if (!m) return line;
    const [, indent, key, eq, value] = m;
    const metreKey = M_KEY_FOR[key];
    openBrackets = Math.max(0, bracketDebt(value));
    scalingOpenValue = metreKey !== undefined;
    // retaining metadata lines keeps core errors aligned with the editor.
    if (table === "meta" && EDITOR_META_KEYS.includes(key)) return `${indent}# ${key}${eq}${value}${suffix}`;
    if (metreKey) return `${indent}${metreKey}${eq}${scaleNumbers(value, IN_TO_M)}${suffix}`;
    return line;
  });
  return out.join("\n");
}
