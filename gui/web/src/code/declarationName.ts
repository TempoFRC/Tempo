import { codeNameIssue } from "./codeName";
import { CodeError } from "./errors";
import { tokenize } from "./tokenize";
import type { CodeRegion, LineRange } from "./types";

/** an unchanged declaration retains the distinction between a default name and an override. */
export function declarationCodeName(value: string | undefined, current: string | undefined, emitted: string, fallback: string | (() => string), line: number): string | undefined {
  if (value === undefined || value === emitted) return current;
  if (value === (typeof fallback === "function" ? fallback() : fallback)) return undefined;
  const issue = codeNameIssue(value);
  if (issue) throw new CodeError(line, issue);
  return value;
}

/** rebind generated identifiers while retaining comments, whitespace and numeric spellings. */
export function refreshNamedSource(text: string, lines: Record<string, LineRange>, region: CodeRegion): { authored?: string; lines: Record<string, LineRange> } {
  const before = tokenize(text);
  const after = tokenize(region.text);
  if (!before.ok || !after.ok || before.tokens.length !== after.tokens.length
    || before.tokens.some((token, index) => {
      const other = after.tokens[index];
      return token.kind !== other.kind || (token.kind !== "ident" && (token.value ?? token.text) !== (other.value ?? other.text));
    })) return { authored: region.text, lines: region.lines ?? {} };
  const source = text.split("\n");
  let changed = false;
  for (let index = before.tokens.length - 1; index >= 0; index--) {
    const token = before.tokens[index];
    const next = after.tokens[index];
    if (token.kind !== "ident" || token.text === next.text) continue;
    source[token.line] = source[token.line].slice(0, token.col) + next.text + source[token.line].slice(token.col + token.text.length);
    changed = true;
  }
  return { lines, ...(changed ? { authored: source.join("\n") } : {}) };
}
