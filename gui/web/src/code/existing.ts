// definitions the team's autos file already has. A Setlist file repeats every
// path it references as its own `// Composer: "Name"` block; when those already
// live in the file the code is headed for, generating them again would only
// produce duplicates to delete.
import type { CodeLang, CodeRegion } from "./types";

export interface DefinedSymbols {
  readonly composers: ReadonlySet<string>;
}

const COMPOSER_PATTERNS: Record<CodeLang, RegExp> = {
  java: /\bComposer\s+([A-Za-z_]\w*)\s*=/g,
  python: /^\s*([A-Za-z_]\w*)\s*=\s*\(?\s*Composer\s*\./gm,
  cpp: /\bauto\s+([A-Za-z_]\w*)\s*=\s*tempo::Composer\s*::/g,
};

/**
 * keep offsets and newlines while excluding declarations inside literals and comments.
 * `literals` are the ranges of the string and character literals blanked.
 */
export function sourceMask(source: string, lang: CodeLang): { code: string; lineComments: Set<number>; literals: [start: number, end: number][] } {
  const code = source.split("");
  const lineComments = new Set<number>();
  const literals: [number, number][] = [];
  const blank = (start: number, end: number) => {
    for (let i = start; i < end; i++) if (code[i] !== "\n") code[i] = " ";
  };
  for (let i = 0; i < source.length;) {
    const start = i;
    if ((lang === "python" && source[i] === "#") || (lang !== "python" && source.startsWith("//", i))) {
      lineComments.add(i);
      i = source.indexOf("\n", i);
      while (lang === "cpp" && i >= 0 && source[i - (source[i - 1] === "\r" ? 2 : 1)] === "\\") {
        i = source.indexOf("\n", i + 1);
      }
      if (i < 0) i = source.length;
    } else if (lang !== "python" && source.startsWith("/*", i)) {
      const end = source.indexOf("*/", i + 2);
      i = end < 0 ? source.length : end + 2;
    } else if (lang === "cpp" && source.startsWith('R"', i)) {
      const raw = /^R"([^\s()\\]{0,16})\(/.exec(source.slice(i));
      if (!raw) { i++; continue; }
      const close = `)${raw[1]}"`;
      const end = source.indexOf(close, i + raw[0].length);
      i = end < 0 ? source.length : end + close.length;
      literals.push([start, i]);
    } else if (source[i] === '"' || source[i] === "'") {
      const quote = source[i];
      if (lang === "cpp" && quote === "'" && /[0-9a-fA-F]/.test(source[i - 1] ?? "")
        && /[0-9a-fA-F]/.test(source[i + 1] ?? "")) {
        let tokenStart = i;
        while (tokenStart > 0 && /[A-Za-z0-9_'.]/.test(source[tokenStart - 1])) tokenStart--;
        if (/^(?:[0-9]|\.[0-9])/.test(source.slice(tokenStart, i))) { i++; continue; }
      }
      const delimiter = lang !== "cpp" && (quote === '"' || lang === "python") && source.startsWith(quote.repeat(3), i)
        ? quote.repeat(3) : quote;
      i += delimiter.length;
      while (i < source.length) {
        if (source[i] === "\\") { i = Math.min(source.length, i + 2); continue; }
        if (source.startsWith(delimiter, i)) { i += delimiter.length; break; }
        i++;
      }
      literals.push([start, Math.min(i, source.length)]);
    } else { i++; continue; }
    blank(start, i);
  }
  return { code: code.join(""), lineComments, literals };
}

/** symbols a source file already declares, per kind. */
export function definedSymbols(source: string, lang: CodeLang): DefinedSymbols {
  const { code } = sourceMask(source, lang);
  return { composers: new Set(Array.from(code.matchAll(COMPOSER_PATTERNS[lang]), (m) => m[1])) };
}

const BLOCK_HEADER = /^(?:\/\/|#) (Composer|Setlist): "(.*)"\s*$/;

function declaredComposer(line: string, lang: CodeLang): string | null {
  const matches = Array.from(line.matchAll(COMPOSER_PATTERNS[lang]));
  return matches.find((match) => line.slice(0, match.index).trim() === "")?.[1] ?? null;
}

/** A generated statement ends with balanced delimiters and, outside Python, a semicolon. */
function statementEnd(lines: readonly string[], start: number, limit: number, lang: CodeLang): number | null {
  let depth = 0;
  for (let i = start; i < limit; i++) {
    for (const ch of lines[i]) {
      if ("({[".includes(ch)) depth++;
      else if (")}]".includes(ch)) depth--;
    }
    if (depth === 0 && (lang === "python" || /;\s*$/.test(lines[i]))) return i;
    if (depth < 0) return null;
  }
  return null;
}

export interface StripResult { regions: CodeRegion[]; full: string; skipped: string[] }

/**
 * remove, from the scaffold regions, every definition block whose symbol the
 * file already declares (or every block, when `all` is set). Authored regions
 * are never touched, so line maps stay valid.
 */
export function stripDefined(regions: readonly CodeRegion[], lang: CodeLang, defined: DefinedSymbols, all = false): StripResult {
  const skipped: string[] = [];
  const out = regions.map((region) => {
    if (region.kind !== "scaffold") return region;
    const lines = region.text.split("\n");
    const masked = sourceMask(region.text, lang);
    const codeLines = masked.code.split("\n");
    const headers = new Map<number, RegExpExecArray>();
    let offset = 0;
    lines.forEach((line, index) => {
      const header = masked.lineComments.has(offset) ? BLOCK_HEADER.exec(line) : null;
      if (header) headers.set(index, header);
      offset += line.length + 1;
    });
    const positions = [...headers.keys()];
    const limits = new Map(positions.map((position, index) => [position, positions[index + 1] ?? lines.length]));
    const keep: string[] = [];
    let changed = false;
    for (let i = 0; i < lines.length; i++) {
      const header = headers.get(i);
      if (!header || header[1] !== "Composer") { keep.push(lines[i]); continue; }
      const limit = limits.get(i) as number;
      let j = i + 1;
      while (j < limit && codeLines[j].trim() === "") j++;
      const symbol = j < limit ? declaredComposer(codeLines.slice(j, limit).join("\n"), lang) : null;
      const end = symbol ? statementEnd(codeLines, j, limit, lang) : null;
      if (symbol && end != null && (all || defined.composers.has(symbol))) {
        skipped.push(header[2]);
        changed = true;
        i = end;
        // swallow one trailing blank line so blocks do not leave double gaps
        if (i + 1 < lines.length && lines[i + 1].trim() === "") i++;
        continue;
      }
      keep.push(lines[i]);
    }
    return changed ? { ...region, text: keep.join("\n") } : region;
  });
  return { regions: out, full: out.map((r) => r.text).join(""), skipped };
}

const DEFINITION_PATTERNS: Record<CodeLang, RegExp> = {
  java: /\b(Composer|Setlist)\s+([A-Za-z_]\w*)\s*=/g,
  python: /^[\t ]*([A-Za-z_]\w*)\s*=\s*\(?\s*(?:tempo(?:\.wpi)?\.)?(Composer\s*\.|Setlist\s*(?:\(|\.\s*named\s*\())/gm,
  cpp: /\bauto\s+([A-Za-z_]\w*)\s*=\s*tempo::(?:wpi::)?(Composer\s*::|Setlist\s*(?:[({]|::\s*named\s*\())/g,
};

/** Each Composer and Setlist definition in a source file, keyed by symbol: the statement's source range and text. */
export function definitionSources(source: string, lang: CodeLang): Map<string, { start: number; end: number; text: string }> {
  const { code } = sourceMask(source, lang);
  const found = new Map<string, { start: number; end: number; text: string }>();
  for (const match of code.matchAll(DEFINITION_PATTERNS[lang])) {
    const symbol = lang === "java" ? match[2] : match[1];
    const start = lang === "java" ? match.index : match.index + match[0].search(/\S/);
    let depth = 0, end = code.length;
    // the pattern reads past `=` into the expression; its brackets count from there.
    for (let i = match.index + match[0].indexOf("=") + 1; i < code.length; i++) {
      const ch = code[i];
      if ("({[".includes(ch)) depth++;
      else if (")}]".includes(ch)) depth--;
      if (depth < 0) { end = i; break; }
      if (depth === 0 && (lang === "python" ? ch === "\n" : ch === ";")) { end = lang === "python" ? i : i + 1; break; }
    }
    if (lang === "cpp" && /^Setlist/.test(match[2])) end = cppSetlistEnd(code, symbol, end);
    if (!found.has(symbol)) found.set(symbol, { start, end, text: source.slice(start, end).trimEnd() });
  }
  return found;
}

/** the end of the statement starting at `start` in masked C++ code: its `;` outside brackets, or -1. */
function cppStatementEnd(code: string, start: number): number {
  let depth = 0;
  for (let i = start; i < code.length; i++) {
    const ch = code[i];
    if ("({[".includes(ch)) depth++;
    else if (")}]".includes(ch)) { if (--depth < 0) return -1; }
    else if (ch === ";" && depth === 0) return i + 1;
  }
  return -1;
}

/**
 * A C++ Setlist is declared once and given its steps by the statements after
 * it (`auto sweep = tempo::Setlist::named("Sweep"); sweep.drive(path);`), with the
 * command instances those steps move declared among them. Its definition runs
 * through the last of those statements.
 */
function cppSetlistEnd(code: string, symbol: string, declarationEnd: number): number {
  const step = new RegExp(`^\\s*${symbol}\\s*\\.`);
  const binding = /^\s*auto\s+[A-Za-z_]\w*\s*=\s*(?!tempo::(?:Composer|Setlist)\b)/;
  let end = declarationEnd, cursor = declarationEnd;
  for (;;) {
    const rest = code.slice(cursor);
    const isStep = step.test(rest);
    if (!isStep && !binding.test(rest)) return end;
    const next = cppStatementEnd(code, cursor);
    if (next < 0) return end;
    cursor = next;
    if (isStep) end = next;
  }
}

/**
 * A Python statement's pieces as a formatter may respell them: without the
 * parentheses that only wrap the assigned expression, and without a comma
 * before a closing bracket. A comma that closes a parenthesized group stays,
 * since it makes the group a tuple.
 */
function pythonSpelling(pieces: string[]): string[] {
  const out: string[] = [];
  /** per open bracket, whether a comma before its closer changes nothing: a call's or a subscript's, a list's or a dict's. */
  const open: boolean[] = [];
  for (const piece of pieces) {
    if (piece === "(") open.push(/^[\w)\]]$/.test(out.at(-1) ?? ""));
    else if (piece === "[" || piece === "{") open.push(true);
    else if (")]}".includes(piece) && piece.length === 1) {
      if (open.pop() && out.at(-1) === ",") out.pop();
    }
    out.push(piece);
  }
  for (;;) {
    const assign = out.indexOf("=");
    if (assign < 0 || out[assign + 1] !== "(" || out.at(-1) !== ")") return out;
    let depth = 0, close = -1;
    for (let i = assign + 1; i < out.length && close < 0; i++) {
      if (out[i].length !== 1) continue;
      if ("([{".includes(out[i])) depth++;
      else if (")]}".includes(out[i]) && --depth === 0) close = i;
    }
    if (close !== out.length - 1) return out;
    out.splice(close, 1);
    out.splice(assign + 1, 1);
  }
}

/**
 * A statement as two versions of it are compared: comments and whitespace
 * removed and string literals as written, since they name autos, zones and
 * terrain. In Python, wrapping parentheses and trailing commas are no
 * difference, so a file run through black or ruff format compares equal to
 * the one written. `code` rewrites each run of code between literals first,
 * with its whitespace still in place, which masks or renames a symbol without
 * touching a literal that spells it.
 */
export function statementSpelling(text: string, lang: CodeLang, code: (run: string) => string = (run) => run): string {
  const masked = sourceMask(text, lang);
  const pieces: string[] = [];
  const push = (run: string) => { for (const ch of code(run)) if (/\S/.test(ch)) pieces.push(ch); };
  let at = 0;
  for (const [start, end] of masked.literals) {
    push(masked.code.slice(at, start));
    pieces.push(text.slice(start, end));
    at = end;
  }
  push(masked.code.slice(at));
  return (lang === "python" ? pythonSpelling(pieces) : pieces).join("");
}

/**
 * `text` without its whitespace, except inside string literals, which stay as
 * written. Comments stay too. `code` rewrites each run between literals once
 * its whitespace is gone.
 */
export function withoutWhitespace(text: string, lang: CodeLang, code: (run: string) => string = (run) => run): string {
  let out = "", at = 0;
  for (const [start, end] of sourceMask(text, lang).literals) {
    out += code(text.slice(at, start).replace(/\s+/g, "")) + text.slice(start, end);
    at = end;
  }
  return out + code(text.slice(at).replace(/\s+/g, ""));
}

/**
 * Each definition's statement as `statementSpelling` compares it, keyed by
 * symbol. Two definitions with equal entries generate the same route.
 */
export function definitionStatements(source: string, lang: CodeLang): Map<string, string> {
  return new Map([...definitionSources(source, lang)].map(([symbol, { text }]) => [symbol, statementSpelling(text, lang)]));
}

export type DefinitionState = "new" | "changed" | "same";

/** Whether the definitions in `generated` are missing from, differ from, or match the file's. */
export function definitionState(file: ReadonlyMap<string, string>, generated: string, lang: CodeLang): DefinitionState {
  const own = [...definitionStatements(generated, lang)];
  if (!own.length || own.every(([symbol]) => !file.has(symbol))) return "new";
  return own.every(([symbol, text]) => file.get(symbol) === text) ? "same" : "changed";
}
