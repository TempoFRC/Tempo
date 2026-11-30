// lexer for the authored region of a generated Java / Python / C++ file: the
// fluent chains the emitters write, plus whatever a person types into them.
// every token carries its 0-based line and column so a later error can point
// at the exact place.

export type TokenKind = "ident" | "number" | "string" | "punct" | "keyword" | "eof";

export interface Token {
  readonly kind: TokenKind;
  /** the source text of the token. */
  readonly text: string;
  /** decoded value for numbers, strings and boolean keywords. */
  readonly value?: number | string | boolean;
  /** a C++ units literal's suffix: `30_deg`, `0.5236_rad`, `0.8_m`. */
  readonly unit?: UnitSuffix;
  readonly line: number;
  readonly col: number;
}

/** the units literal suffixes the C++ emitter writes. */
export type UnitSuffix = "deg" | "rad" | "m";
const UNIT_SUFFIX = /^_(deg|rad|m)(?![A-Za-z0-9_])/;

export interface TokenizeError {
  readonly ok: false;
  readonly line: number;
  readonly message: string;
}

export type TokenizeResult = { readonly ok: true; readonly tokens: Token[] } | TokenizeError;

/** words the parser treats specially; everything else that looks like a word is an identifier. */
export const KEYWORDS: ReadonlySet<string> = new Set([
  "new", "lambda", "auto", "def", "true", "false", "True", "False",
]);

const PUNCT_TWO = new Set(["->", "::"]);
const PUNCT_ONE = new Set("(){}[],;:=&<>*+.");

function isIdentStart(c: string): boolean {
  return /[A-Za-z_]/.test(c);
}

function isIdentPart(c: string): boolean {
  return /[A-Za-z0-9_]/.test(c);
}

function isDigit(c: string): boolean {
  return /[0-9]/.test(c);
}

/** decodes a double-quoted literal with JSON escapes, or a single-quoted one with the common escapes. */
function decodeString(raw: string): string {
  if (raw[0] === '"') {
    try {
      return JSON.parse(raw) as string;
    } catch {
      // fall through to the lenient decoder for escapes JSON does not know.
    }
  }
  const body = raw.slice(1, -1);
  return body.replace(/\\(u[0-9A-Fa-f]{4}|.)/g, (_match, escape: string) => {
    if (escape[0] === "u") return String.fromCharCode(parseInt(escape.slice(1), 16));
    switch (escape) {
      case "n": return "\n";
      case "t": return "\t";
      case "r": return "\r";
      case "0": return "\0";
      default: return escape;
    }
  });
}

/**
 * tokenizes source text. Comments (`//`, `#`) run to the end of their line and
 * are dropped. Identifiers absorb dotted and `::`-scoped access when there is
 * no whitespace in between (`Alliance.BLUE`, `tempo::Alliance::Blue`), so a
 * chained `.method(` on a continuation line stays a separate `.` and name.
 */
export function tokenize(text: string): TokenizeResult {
  const tokens: Token[] = [];
  let line = 0;
  let lineStart = 0;
  let i = 0;
  const col = (at: number) => at - lineStart;

  while (i < text.length) {
    const c = text[i];
    if (c === "\n") { line++; i++; lineStart = i; continue; }
    if (c === " " || c === "\t" || c === "\r") { i++; continue; }

    // comments run to the end of the line in all three languages.
    if ((c === "/" && text[i + 1] === "/") || c === "#") {
      while (i < text.length && text[i] !== "\n") i++;
      continue;
    }

    if (c === '"' || c === "'") {
      const start = i;
      let j = i + 1;
      while (j < text.length && text[j] !== c && text[j] !== "\n") {
        if (text[j] === "\\") j++;
        j++;
      }
      if (j >= text.length || text[j] !== c) {
        return { ok: false, line, message: `This string never closes: add a ${c} after ${text.slice(start, Math.min(j, start + 20))}.` };
      }
      const raw = text.slice(start, j + 1);
      tokens.push({ kind: "string", text: raw, value: decodeString(raw), line, col: col(start) });
      i = j + 1;
      continue;
    }

    // numbers, with an optional leading sign. The emitters never write a binary
    // minus, so `-` followed by a digit is always a negative literal here.
    if (isDigit(c) || ((c === "-" || c === "+") && isDigit(text[i + 1] ?? ""))
      || (c === "." && isDigit(text[i + 1] ?? "") && !(tokens.at(-1)?.kind === "punct" && tokens.at(-1)?.text === ")"))) {
      const start = i;
      let j = i;
      if (text[j] === "-" || text[j] === "+") j++;
      while (j < text.length && isDigit(text[j])) j++;
      if (text[j] === "." && isDigit(text[j + 1] ?? "")) { j++; while (j < text.length && isDigit(text[j])) j++; }
      if ((text[j] === "e" || text[j] === "E") && /[-+0-9]/.test(text[j + 1] ?? "")) {
        j++;
        if (text[j] === "-" || text[j] === "+") j++;
        while (j < text.length && isDigit(text[j])) j++;
      }
      // the C++ emitter writes units literals (`30_deg`, `0.8_m`); other suffixes like `2.5f` it never writes.
      const suffix = UNIT_SUFFIX.exec(text.slice(j, j + 5));
      if (suffix) {
        const end = j + suffix[0].length;
        tokens.push({ kind: "number", text: text.slice(start, end), value: Number(text.slice(start, j)), unit: suffix[1] as UnitSuffix, line, col: col(start) });
        i = end;
        continue;
      }
      if (isIdentStart(text[j] ?? "")) {
        return { ok: false, line, message: `Write plain numbers here, like 2.5, not ${text.slice(start, j + 1)}.` };
      }
      const raw = text.slice(start, j);
      tokens.push({ kind: "number", text: raw, value: Number(raw), line, col: col(start) });
      i = j;
      continue;
    }

    if (isIdentStart(c)) {
      const start = i;
      let j = i;
      while (j < text.length && isIdentPart(text[j])) j++;
      // dotted / scoped access with no whitespace: one name.
      for (;;) {
        if (text[j] === "." && isIdentStart(text[j + 1] ?? "")) {
          j++;
          while (j < text.length && isIdentPart(text[j])) j++;
        } else if (text[j] === ":" && text[j + 1] === ":" && isIdentStart(text[j + 2] ?? "")) {
          j += 2;
          while (j < text.length && isIdentPart(text[j])) j++;
        } else {
          break;
        }
      }
      const word = text.slice(start, j);
      if (KEYWORDS.has(word)) {
        const value = word === "true" || word === "True" ? true : word === "false" || word === "False" ? false : undefined;
        tokens.push(value === undefined
          ? { kind: "keyword", text: word, line, col: col(start) }
          : { kind: "keyword", text: word, value, line, col: col(start) });
      } else {
        tokens.push({ kind: "ident", text: word, line, col: col(start) });
      }
      i = j;
      continue;
    }

    const two = text.slice(i, i + 2);
    if (PUNCT_TWO.has(two)) {
      tokens.push({ kind: "punct", text: two, line, col: col(i) });
      i += 2;
      continue;
    }
    if (PUNCT_ONE.has(c)) {
      tokens.push({ kind: "punct", text: c, line, col: col(i) });
      i++;
      continue;
    }
    return { ok: false, line, message: `Unexpected character ${JSON.stringify(c)}.` };
  }
  tokens.push({ kind: "eof", text: "", line, col: col(i) });
  return { ok: true, tokens };
}
