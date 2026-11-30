import { useMemo, type ComponentPropsWithoutRef, type ReactNode } from "react";
import { tokenizeCode } from "../../code/codeSyntax";
import { tokenizeToml, type Token, type TokenKind } from "../../features/packs/toml/tomlSyntax";
import "./syntaxCode.css";

export type SyntaxLanguage = "java" | "python" | "cpp" | "toml";

export const TOKEN_COLOR: Record<TokenKind, string> = {
  comment: "var(--text-muted)",
  table: "var(--tempo-accent)",
  key: "var(--tempo-blue)",
  string: "var(--tempo-green)",
  number: "var(--tempo-orange)",
  bool: "var(--tempo-purple)",
  identifier: "var(--tempo-teal)",
  punct: "var(--text-muted)",
  text: "var(--text-body)",
};

export function syntaxTokens(source: string, language: SyntaxLanguage): readonly Token[] {
  return language === "toml" ? tokenizeToml(source) : tokenizeCode(source, language);
}

/** highlighting changes presentation only; every source character remains text. */
export function renderTokens(source: string, tokens: readonly Token[]): ReactNode {
  if (!tokens.length) return source;
  const output: ReactNode[] = [];
  let offset = 0;
  for (const token of tokens) {
    const from = Math.max(offset, token.from), to = Math.min(source.length, token.to);
    if (to <= from) continue;
    if (from > offset) output.push(source.slice(offset, from));
    output.push(<span key={from} data-token-kind={token.kind} style={{ color: TOKEN_COLOR[token.kind] }}>{source.slice(from, to)}</span>);
    offset = to;
  }
  if (offset < source.length) output.push(source.slice(offset));
  return output;
}

/** line-local spans retain the lexical context of comments and strings above them. */
export function syntaxLines(source: string, language: SyntaxLanguage): { text: string; tokens: readonly Token[] }[] {
  const tokens = syntaxTokens(source, language);
  let offset = 0, cursor = 0;
  return source.split("\n").map((text) => {
    const end = offset + text.length;
    while (cursor < tokens.length && tokens[cursor].to <= offset) cursor++;
    const local: Token[] = [];
    for (let i = cursor; i < tokens.length && tokens[i].from < end; i++) {
      const from = Math.max(0, tokens[i].from - offset), to = Math.min(text.length, tokens[i].to - offset);
      if (to > from) local.push({ kind: tokens[i].kind, from, to });
    }
    offset = end + 1;
    return { text, tokens: local };
  });
}

interface SyntaxCodeProps extends Omit<ComponentPropsWithoutRef<"code">, "children" | "dangerouslySetInnerHTML"> {
  code: string;
  language: SyntaxLanguage;
}

/** inline source renderer; a surrounding pre supplies block layout and scrolling. */
export function SyntaxCode({ code, language, className = "", ...props }: SyntaxCodeProps) {
  const tokens = useMemo(() => syntaxTokens(code, language), [code, language]);
  return <code {...props} className={`syntax-code ${className}`.trim()} data-language={language}>{renderTokens(code, tokens)}</code>;
}
