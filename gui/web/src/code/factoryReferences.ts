import { sourceMask } from "./existing";
import type { CodeLang } from "./types";

/**
 * the parameter a Java autos class takes the method command or sensor `name()`
 * by where the field `name` is in its body too (autosClass): `nameSupplier`,
 * numbered from 2 while `taken` says that names something else. Read-back
 * takes a call of any of them back as `name()`.
 */
export function supplierParameter(name: string, taken: (candidate: string) => boolean): string {
  let candidate = `${name}Supplier`;
  for (let n = 2; taken(candidate); n++) candidate = `${name}Supplier${n}`;
  return candidate;
}

/**
 * Constructor-injected Java factories retain the registered zero-argument code name:
 * `name.get()` or `nameSupplier.get()` reads as `name()`, and a sensor's `getAsBoolean()`
 * the same way. A registered name of its own wins over another name's supplier.
 */
export function normalizeFactoryReferences(source: string, lang: CodeLang, commands: readonly string[], sensors: readonly string[]): string {
  if (lang !== "java") return source;
  const code = sourceMask(source, lang).code;
  const replacements: { start: number; end: number; text: string }[] = [];
  for (const supplied of [false, true]) {
    for (const [refs, method] of [[commands, "get"], [sensors, "getAsBoolean"]] as const) {
      for (const ref of refs) {
        if (!/^[A-Za-z_]\w*\(\)$/.test(ref)) continue;
        const name = ref.slice(0, -2);
        for (const match of code.matchAll(new RegExp(`\\b${name}${supplied ? "Supplier\\d*" : ""}\\s*\\.\\s*${method}\\s*\\(\\s*\\)`, "g"))) {
          if (replacements.some((taken) => taken.start === match.index)) continue;
          replacements.push({ start: match.index, end: match.index + match[0].length, text: ref });
        }
      }
    }
  }
  for (const replacement of replacements.sort((a, b) => b.start - a.start)) {
    source = source.slice(0, replacement.start) + replacement.text + source.slice(replacement.end);
  }
  return source;
}
