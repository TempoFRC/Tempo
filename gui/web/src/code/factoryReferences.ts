import { sourceMask } from "./existing";
import type { CodeLang } from "./types";

/** Constructor-injected Java factories retain the registered zero-argument code name. */
export function normalizeFactoryReferences(source: string, lang: CodeLang, commands: readonly string[], sensors: readonly string[]): string {
  if (lang !== "java") return source;
  const code = sourceMask(source, lang).code;
  const replacements: { start: number; end: number; text: string }[] = [];
  for (const [refs, method] of [[commands, "get"], [sensors, "getAsBoolean"]] as const) {
    for (const ref of refs) {
      if (!/^[A-Za-z_]\w*\(\)$/.test(ref)) continue;
      const name = ref.slice(0, -2);
      for (const match of code.matchAll(new RegExp(`\\b${name}\\s*\\.\\s*${method}\\s*\\(\\s*\\)`, "g"))) {
        replacements.push({ start: match.index, end: match.index + match[0].length, text: ref });
      }
    }
  }
  for (const replacement of replacements.sort((a, b) => b.start - a.start)) {
    source = source.slice(0, replacement.start) + replacement.text + source.slice(replacement.end);
  }
  return source;
}
