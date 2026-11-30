// Arithmetic in a number field, without handing the user's text to the
// JavaScript engine. A width field accepts `26/2`. The grammar is numbers,
// + - * /, parentheses and unary sign, parsed by hand, so no input box
// reaches an evaluator.

type Tok = { k: "num"; v: number } | { k: "op"; v: string };

function tokenize(src: string): Tok[] | null {
  const out: Tok[] = [];
  let i = 0;
  while (i < src.length) {
    const c = src[i];
    if (c === " " || c === "\t") { i++; continue; }
    if ("+-*/()".includes(c)) { out.push({ k: "op", v: c }); i++; continue; }
    const m = /^(?:\d+\.?\d*|\.\d+)(?:[eE][+-]?\d+)?/.exec(src.slice(i));
    if (!m) return null; // anything outside the grammar kills the whole parse
    out.push({ k: "num", v: Number(m[0]) });
    i += m[0].length;
  }
  return out;
}

/**
 * evaluate `src` as arithmetic. Returns null when it is not a finite number,
 * which callers treat as "revert", never as zero.
 */
export function evalNumeric(src: string): number | null {
  const text = src.trim();
  if (text === "") return null;
  const toks = tokenize(text);
  if (!toks || toks.length === 0) return null;

  let pos = 0;
  const peek = () => toks[pos];
  const eat = (v: string) => {
    const t = peek();
    if (t && t.k === "op" && t.v === v) { pos++; return true; }
    return false;
  };

  // expr := term (('+'|'-') term)*
  const expr = (): number | null => {
    let left = term();
    if (left === null) return null;
    for (;;) {
      if (eat("+")) { const r = term(); if (r === null) return null; left += r; }
      else if (eat("-")) { const r = term(); if (r === null) return null; left -= r; }
      else return left;
    }
  };
  // term := unary (('*'|'/') unary)*
  const term = (): number | null => {
    let left = unary();
    if (left === null) return null;
    for (;;) {
      if (eat("*")) { const r = unary(); if (r === null) return null; left *= r; }
      else if (eat("/")) { const r = unary(); if (r === null || r === 0) return null; left /= r; }
      else return left;
    }
  };
  // unary := '-'? primary
  const unary = (): number | null => {
    if (eat("-")) { const v = unary(); return v === null ? null : -v; }
    if (eat("+")) return unary();
    return primary();
  };
  // primary := number | '(' expr ')'
  const primary = (): number | null => {
    const t = peek();
    if (!t) return null;
    if (t.k === "num") { pos++; return t.v; }
    if (t.k === "op" && t.v === "(") {
      pos++;
      const v = expr();
      if (v === null || !eat(")")) return null;
      return v;
    }
    return null;
  };

  const value = expr();
  if (value === null || pos !== toks.length) return null; // trailing junk
  return Number.isFinite(value) ? value : null;
}
