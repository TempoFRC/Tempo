import { sourceMask } from "../../code/existing";
import type { SourceLanguage } from "./managedSource";

function normalizedSource(source: string): string {
  return source.replace(/\r\n?|\n/g, "\n");
}

function lineAfter(source: string, offset: number): number {
  const preceding = source.slice(0, offset);
  return (preceding.match(/\n/g)?.length ?? 0) + (offset > 0 && !preceding.endsWith("\n") ? 1 : 0);
}

function literalEnd(source: string, start: number): number {
  const quote = source[start];
  const delimiter = source.startsWith(quote.repeat(3), start) ? quote.repeat(3) : quote;
  let offset = start + delimiter.length;
  while (offset < source.length) {
    if (source[offset] === "\\") offset += 2;
    else if (source.startsWith(delimiter, offset)) return offset + delimiter.length;
    else if (delimiter.length === 1 && source[offset] === "\n") break;
    else offset++;
  }
  throw new Error("Complete the Python header string before placing imports.");
}

function pythonStatementEnd(
  source: string,
  start: number,
  masked: ReturnType<typeof sourceMask>,
): number {
  let depth = 0;
  for (let offset = start; offset < source.length; offset++) {
    if (masked.lineComments.has(offset)) {
      const newline = source.indexOf("\n", offset);
      offset = newline < 0 ? source.length : newline;
      if (depth === 0) return Math.min(offset + 1, source.length);
    }
    const char = source[offset];
    if ((char === "'" || char === '"') && masked.code[offset] === " ") {
      offset = literalEnd(source, offset) - 1;
      continue;
    }
    const code = masked.code[offset];
    if (code && "([{".includes(code)) depth++;
    else if (code && ")]}".includes(code)) depth--;
    if (depth < 0) throw new Error("Complete the Python header before placing imports.");
    if (code === "\n" && depth === 0 && masked.code[offset - 1] !== "\\") return offset + 1;
  }
  if (depth !== 0 || masked.code.trimEnd().endsWith("\\")) {
    throw new Error("Complete the Python header before placing imports.");
  }
  return source.length;
}

function pythonHeaderLine(source: string): number {
  const masked = sourceMask(source, "python");
  const lines = source.split("\n");
  let minimum = lines[0].replace(/^\uFEFF/, "").startsWith("#!") ? 1 : 0;
  for (let index = 0; index < Math.min(lines.length, 2); index++) {
    if (/^[\t \f]*#.*?coding[:=][\t ]*[-\w.]+/.test(lines[index].replace(/^\uFEFF/, ""))) {
      minimum = index + 1;
    }
  }
  const skipSpaceAndComments = (start: number) => {
    let offset = start;
    while (offset < source.length) {
      if (/\s|\uFEFF/.test(source[offset])) offset++;
      else if (masked.lineComments.has(offset)) {
        const newline = source.indexOf("\n", offset);
        offset = newline < 0 ? source.length : newline + 1;
      } else break;
    }
    return offset;
  };
  const statement = skipSpaceAndComments(0);
  let token = statement;
  while (source[token] === "(") token = skipSpaceAndComments(token + 1);
  if (/^[rRuU]?(?:"|')/.test(source.slice(token))) {
    minimum = Math.max(minimum, lineAfter(source, pythonStatementEnd(source, statement, masked)));
  }
  const future = /^[\t ]*from(?:[\t ]|\\\n)+__future__(?:[\t ]|\\\n)+import\b/gm;
  for (const match of masked.code.matchAll(future)) {
    minimum = Math.max(minimum, lineAfter(source, pythonStatementEnd(source, match.index, masked)));
  }
  return minimum;
}

export function defaultImportLine(source: string, language: SourceLanguage): number {
  const normalized = normalizedSource(source);
  if (language === "python") return pythonHeaderLine(normalized);
  if (language === "cpp") return 0;
  const { code } = sourceMask(normalized, "java");
  let minimum = 0;
  for (const declaration of code.matchAll(/\bpackage\s+/g)) {
    const end = code.indexOf(";", declaration.index + declaration[0].length);
    if (end < 0) throw new Error("Complete the Java package declaration before placing imports.");
    minimum = Math.max(minimum, lineAfter(normalized, end + 1));
  }
  return minimum;
}

export function validateImportPlacement(source: string, language: SourceLanguage, line: number): void {
  const normalized = normalizedSource(source);
  if (!Number.isInteger(line) || line < 0 || line > lineAfter(normalized, normalized.length)) {
    throw new Error("Select a valid line for the generated imports.");
  }
  const minimum = defaultImportLine(source, language);
  if (line < minimum) {
    throw new Error(language === "python"
      ? "Place imports after the Python header, module docstring and __future__ imports."
      : "Place imports after the Java package declaration.");
  }
}
