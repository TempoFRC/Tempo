import type { Token, TokenKind } from "../features/packs/toml/tomlSyntax";

export type { Token, TokenKind };
export type CodeLanguage = "java" | "python" | "cpp";

/** `text` with every regular-expression metacharacter escaped, to match it literally. */
export const escapeRegExp = (text: string) => text.replace(/[.*+?^${}()|[\]\\]/g, "\\$&");

const words = (source: string) => new Set(source.split(" "));
const KEYWORDS: Record<CodeLanguage, ReadonlySet<string>> = {
  java: words("abstract assert boolean break byte case catch char class const continue default do double else enum exports extends final finally float for if implements import instanceof int interface long module native new open opens package permits private protected provides public record requires return sealed short static strictfp super switch synchronized this throw throws to transient transitive try uses var void volatile when while with yield"),
  python: words("and as assert async await break case class continue def del elif else except finally for from global if import in is lambda match nonlocal not or pass raise return try while with yield"),
  cpp: words("alignas alignof and and_eq asm auto bitand bitor bool break case catch char char8_t char16_t char32_t class co_await co_return co_yield compl concept const consteval constexpr constinit const_cast continue decltype default delete do double dynamic_cast else enum explicit export extern float for friend goto if inline int long mutable namespace new noexcept not not_eq operator or or_eq private protected public register reinterpret_cast requires return short signed sizeof static static_assert static_cast struct switch template this thread_local throw try typedef typeid typename union unsigned using virtual void volatile wchar_t while xor xor_eq include define undef ifdef ifndef elif endif error pragma line"),
};
const LITERALS: Record<CodeLanguage, ReadonlySet<string>> = {
  java: words("true false null"), python: words("True False None"), cpp: words("true false nullptr"),
};

function quotedEnd(source: string, start: number, quote: string, triple: boolean): number {
  const delimiter = triple ? quote.repeat(3) : quote;
  let at = start + delimiter.length;
  while (at < source.length) {
    if (source[at] === "\\") {
      at = Math.min(source.length, at + (source[at + 1] === "\r" && source[at + 2] === "\n" ? 3 : 2));
      continue;
    }
    if (source.startsWith(delimiter, at)) return at + delimiter.length;
    if (!triple && (source[at] === "\n" || source[at] === "\r")) return at;
    at++;
  }
  return at;
}

/** visual spans only; lexical errors remain editable text without parser recovery or rewriting. */
export function tokenizeCode(source: string, language: CodeLanguage): Token[] {
  const out: Token[] = [];
  const push = (kind: TokenKind, from: number, to: number) => { if (to > from) out.push({ kind, from, to }); };
  const digit = language === "cpp" ? "[0-9']" : "[0-9_]";
  const hexDigit = language === "cpp" ? "[0-9a-fA-F']" : "[0-9a-fA-F_]";
  const binaryDigit = language === "cpp" ? "[01']" : "[01_]";
  const suffix = language === "python" ? "[jJ]?" : language === "cpp" ? "(?:[uUlLfF]+|_[A-Za-z_]\\w*)?" : "[lLfFdD]?";
  const number = new RegExp("(?:0[xX]" + hexDigit + "+(?:\\." + hexDigit + "*)?(?:[pP][+-]?" + digit + "+)?|0[bB]" + binaryDigit + "+|0[oO][0-7_]+|(?:[0-9]" + digit + "*(?:\\." + digit + "*)?|\\.[0-9]" + digit + "*)(?:[eE][+-]?" + digit + "+)?)" + suffix, "y");
  const identifier = /[\p{ID_Start}_$][\p{ID_Continue}$]*/uy;
  const pythonPrefix = /(?:[rRuUbBfF]|[rR][fFbB]|[fFbB][rR])(?=["'])/y;
  const cppPrefix = /(?:u8|u|U|L)?R"|(?:u8|u|U|L)(?=["'])/y;
  let i = 0;
  while (i < source.length) {
    const c = source[i];
    if (/\s/.test(c)) { i++; continue; }
    if ((language === "python" && c === "#") || (language !== "python" && source.startsWith("//", i))) {
      const end = source.indexOf("\n", i);
      push("comment", i, end < 0 ? source.length : end); i = end < 0 ? source.length : end; continue;
    }
    if (language !== "python" && source.startsWith("/*", i)) {
      const end = source.indexOf("*/", i + 2);
      const to = end < 0 ? source.length : end + 2;
      push("comment", i, to); i = to; continue;
    }

    let quoteAt = i;
    if (language === "python") {
      pythonPrefix.lastIndex = i;
      const prefix = pythonPrefix.exec(source);
      if (prefix) quoteAt += prefix[0].length;
    } else if (language === "cpp") {
      cppPrefix.lastIndex = i;
      const prefix = cppPrefix.exec(source);
      if (prefix?.[0].endsWith('R"')) {
        const delimiterAt = i + prefix[0].length;
        const relativeOpen = source.slice(delimiterAt, delimiterAt + 17).indexOf("(");
        const open = relativeOpen < 0 ? -1 : delimiterAt + relativeOpen;
        if (open >= delimiterAt && open - delimiterAt <= 16 && !/[ ()\\\t\r\n]/.test(source.slice(delimiterAt, open))) {
          const delimiter = ")" + source.slice(delimiterAt, open) + '"';
          const end = source.indexOf(delimiter, open + 1);
          const to = end < 0 ? source.length : end + delimiter.length;
          push("string", i, to); i = to; continue;
        }
      } else if (prefix) quoteAt += prefix[0].length;
    }
    if (source[quoteAt] === '"' || source[quoteAt] === "'") {
      const quote = source[quoteAt];
      const triple = language !== "cpp" && source.startsWith(quote.repeat(3), quoteAt);
      const end = quotedEnd(source, quoteAt, quote, triple);
      push("string", i, end); i = end; continue;
    }
    number.lastIndex = i;
    const numeric = number.exec(source);
    if (numeric) { push("number", i, number.lastIndex); i = number.lastIndex; continue; }
    identifier.lastIndex = i;
    const name = identifier.exec(source);
    if (name) {
      const word = name[0];
      let next = identifier.lastIndex;
      while (next < source.length && /\s/.test(source[next])) next++;
      const kind: TokenKind = LITERALS[language].has(word) || KEYWORDS[language].has(word) ? "bool"
        : /^\p{Lu}/u.test(word) ? "table" : source[next] === "(" ? "key" : "identifier";
      push(kind, i, identifier.lastIndex); i = identifier.lastIndex; continue;
    }
    push("punct", i, i + 1); i++;
  }
  return out;
}

/** line-relative compatibility entry point; full-source rendering retains multiline lexical state. */
export function tokenizeCodeLine(line: string, language: CodeLanguage = "java"): Token[] {
  return tokenizeCode(line, language);
}
