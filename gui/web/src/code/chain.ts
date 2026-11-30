import type { QuantityText } from "../units/measurements";
// recursive-descent parser for the fluent call chains the emitters write:
//
//   Receiver.method(args).method(args)...        one expression, any language
//   type name = <chain>;  /  name = (<chain>)     a declaration
//   static auto name = <chain>;                   a C++ declaration that outlives its function
//   x.drive(a);                                   C++ Setlist statement form
//   recv.call(x, step -> step.a().b())            Java lambda argument
//   recv.call("x", lambda step: step.a())         Python lambda argument
//   recv.call("x", [](auto& step) { step.a(); })  C++ lambda argument
//
// no emitter writes a lambda; parsing one lets a lowering error name it instead
// of failing on syntax. Every call carries its line span so a lowering error can
// point at it and so the lowerers can report which lines express which document node.
import { CodeError, lineLabel } from "./errors";
import { tokenize, type Token, type UnitSuffix } from "./tokenize";
import type { CodeLang } from "./types";

export interface Span {
  readonly line: number;
  readonly col: number;
  readonly endLine: number;
}

export interface Call extends Span {
  readonly name: string;
  readonly args: Expr[];
}

export type Expr =
  | ({ readonly kind: "number"; readonly value: number } & Span)
  /** a C++ units literal: `30_deg`, `0.5236_rad`, `0.8_m`. */
  | ({ readonly kind: "quantity"; readonly value: number; readonly unit: UnitSuffix } & Span)
  | ({ readonly kind: "string"; readonly value: string } & Span)
  | ({ readonly kind: "bool"; readonly value: boolean } & Span)
  /** A Python keyword argument inside a call. */
  | ({ readonly kind: "keywordArg"; readonly name: string; readonly value: Expr } & Span)
  /** A bare or dotted name: `x`, `Alliance.BLUE`, `tempo::Alliance::Blue`. */
  | ({ readonly kind: "name"; readonly name: string } & Span)
  /** `new Type(args)` (Java) or `Type{args}` (C++ brace init). */
  | ({ readonly kind: "construct"; readonly type: string; readonly args: Expr[]; readonly form: "new" | "brace" } & Span)
  /** `{a, b}` (C++) or `[a, b]` (Python). */
  | ({ readonly kind: "list"; readonly items: Expr[] } & Span)
  /** `Receiver.m(a).n(b)`; `receiver` is null for a plain `f(a)` call. */
  | ({ readonly kind: "chain"; readonly receiver: string | null; readonly head?: Expr; readonly calls: Call[] } & Span)
  | ({ readonly kind: "lambda"; readonly param: string; readonly body: Expr | Statement[] } & Span);

export type Statement =
  | ({
      readonly kind: "declaration"; readonly type: string | null; readonly name: string; readonly value: Expr;
      /** a C++ `static` local. */
      readonly isStatic?: true;
    } & Span)
  | ({ readonly kind: "expression"; readonly expr: Expr } & Span);

export interface ChainAst {
  readonly statements: Statement[];
}

export type ChainParseResult =
  | { readonly ok: true; readonly ast: ChainAst; readonly tokens: readonly Token[] }
  | { readonly ok: false; readonly line: number; readonly message: QuantityText; readonly unsupported?: boolean };

function describe(token: Token): string {
  if (token.kind === "eof") return "the end of the code";
  if (token.kind === "string") return `the string ${token.text}`;
  return `\`${token.text}\``;
}

/** splits `Composer.startAt` / `tempo::Composer::start_at` into receiver and method. */
export function splitDotted(name: string): { receiver: string | null; method: string } {
  const dot = Math.max(name.lastIndexOf("."), name.lastIndexOf("::"));
  if (dot < 0) return { receiver: null, method: name };
  const separator = name.slice(dot, dot + 2) === "::" ? 2 : 1;
  return { receiver: name.slice(0, dot), method: name.slice(dot + separator) };
}

class Parser {
  private index = 0;

  constructor(private readonly tokens: Token[], private readonly lang: CodeLang) {}

  private peek(offset = 0): Token {
    return this.tokens[Math.min(this.index + offset, this.tokens.length - 1)];
  }

  private next(): Token {
    const token = this.peek();
    if (token.kind !== "eof") this.index++;
    return token;
  }

  private last(): Token {
    return this.tokens[Math.max(0, this.index - 1)];
  }

  private isPunct(text: string, offset = 0): boolean {
    const token = this.peek(offset);
    return token.kind === "punct" && token.text === text;
  }

  private isKeyword(text: string, offset = 0): boolean {
    const token = this.peek(offset);
    return token.kind === "keyword" && token.text === text;
  }

  private expectPunct(text: string, what: string): Token {
    if (!this.isPunct(text)) {
      throw new CodeError(this.peek().line, `Expected \`${text}\` ${what}, but found ${describe(this.peek())}.`);
    }
    return this.next();
  }

  private expectIdent(what: string): Token {
    const token = this.peek();
    if (token.kind !== "ident") throw new CodeError(token.line, `Expected ${what}, but found ${describe(token)}.`);
    return this.next();
  }

  /** `Expected \`)\` to close \`.parallel(\` on line 4`, pointing at the opener's line. */
  private expectCloser(text: string, opener: string, openLine: number): Token {
    if (!this.isPunct(text)) {
      throw new CodeError(openLine, `Expected \`${text}\` to close \`${opener}\` on ${lineLabel(openLine)}, but found ${describe(this.peek())}.`);
    }
    return this.next();
  }

  parseProgram(): Statement[] {
    const statements: Statement[] = [];
    while (this.peek().kind !== "eof") statements.push(this.parseStatement());
    return statements;
  }

  parseStatement(): Statement {
    const start = this.peek();
    if (this.isKeyword("def")) {
      throw new CodeError(start.line, "The editor doesn't understand helper functions (`def`) here. Composites and regions are edited in the visual editor.", true);
    }
    let statement: Statement;
    if (this.lang === "cpp" && start.kind === "ident" && start.text === "static" && this.isKeyword("auto", 1)) {
      this.next();
      const declared = this.parseStatement();
      if (declared.kind !== "declaration") throw new CodeError(start.line, "Expected a declaration like `static auto name = ...;` after `static`.");
      return { ...declared, isStatic: true, line: start.line, col: start.col };
    }
    const typed = (start.kind === "ident" || this.isKeyword("auto")) && this.peek(1).kind === "ident" && this.isPunct("=", 2);
    const untyped = start.kind === "ident" && this.isPunct("=", 1);
    if (typed || untyped) {
      const type = typed ? this.next().text : null;
      const name = this.next().text;
      this.next(); // =
      const value = this.parseExpr();
      statement = { kind: "declaration", type, name, value, line: start.line, col: start.col, endLine: this.last().line };
    } else {
      const expr = this.parseExpr();
      statement = { kind: "expression", expr, line: start.line, col: start.col, endLine: this.last().line };
    }
    this.endStatement();
    return { ...statement, endLine: this.last().line };
  }

  private endStatement(): void {
    if (this.isPunct(";")) { this.next(); return; }
    const after = this.peek();
    if (this.lang === "python") {
      if (after.kind === "eof" || after.line > this.last().line) return;
      throw new CodeError(after.line, `Expected the statement to end here, but found ${describe(after)}.`);
    }
    throw new CodeError(this.last().line, `Expected \`;\` to end the statement on ${lineLabel(this.last().line)}, but found ${describe(after)}.`);
  }

  parseExpr(): Expr {
    let expr = this.parsePrimary();
    for (;;) {
      if ((this.isPunct(".") || (this.lang === "cpp" && this.isPunct("::") && expr.kind === "name")) && this.peek(1).kind === "ident") {
        const dot = this.next();
        const name = this.next();
        if (this.isPunct("(")) {
          const args = this.parseArgs(`${dot.text}${name.text}(`, name.line);
          const call: Call = { name: name.text, args, line: dot.line, col: dot.col, endLine: this.last().line };
          expr = this.appendCall(expr, call);
        } else if (expr.kind === "name") {
          expr = { ...expr, name: `${expr.name}${dot.text}${name.text}`, endLine: name.line };
        } else {
          throw new CodeError(name.line, `Expected \`(\` after \`.${name.text}\`, but found ${describe(this.peek())}.`);
        }
        continue;
      }
      return expr;
    }
  }

  private appendCall(expr: Expr, call: Call): Expr {
    if (expr.kind === "chain") return { ...expr, calls: [...expr.calls, call], endLine: call.endLine };
    if (expr.kind === "name") {
      return { kind: "chain", receiver: expr.name, calls: [call], line: expr.line, col: expr.col, endLine: call.endLine };
    }
    return { kind: "chain", receiver: null, head: expr, calls: [call], line: expr.line, col: expr.col, endLine: call.endLine };
  }

  private parsePrimary(): Expr {
    const token = this.peek();
    const span = (endLine = this.last().line): Span => ({ line: token.line, col: token.col, endLine });
    switch (token.kind) {
      case "number": this.next(); return token.unit
        ? { kind: "quantity", value: token.value as number, unit: token.unit, ...span(token.line) }
        : { kind: "number", value: token.value as number, ...span(token.line) };
      case "string": this.next(); return { kind: "string", value: token.value as string, ...span(token.line) };
      case "keyword": {
        if (token.value !== undefined) { this.next(); return { kind: "bool", value: token.value as boolean, ...span(token.line) }; }
        if (token.text === "new") {
          this.next();
          const type = this.expectIdent("a type name after `new`");
          const args = this.parseArgs(`new ${type.text}(`, type.line);
          return { kind: "construct", type: type.text, args, form: "new", ...span() };
        }
        if (token.text === "lambda") {
          this.next();
          // Python's zero-parameter lambda, `lambda: expr`.
          if (this.isPunct(":")) {
            this.next();
            return { kind: "lambda", param: "", body: this.parseExpr(), ...span() };
          }
          const param = this.expectIdent("the lambda's parameter name");
          this.expectPunct(":", `after \`lambda ${param.text}\``);
          const body = this.parseExpr();
          return { kind: "lambda", param: param.text, body, ...span() };
        }
        throw new CodeError(token.line, `Unexpected \`${token.text}\` here.`);
      }
      case "punct": {
        if (token.text === "(") {
          // Java's zero-parameter lambda, `() -> expr`.
          if (this.lang === "java" && this.isPunct(")", 1) && this.isPunct("->", 2)) {
            this.next(); this.next(); this.next();
            const body = this.isPunct("{") ? this.parseBlock() : this.parseExpr();
            return { kind: "lambda", param: "", body, ...span() };
          }
          this.next();
          const inner = this.parseExpr();
          this.expectCloser(")", "(", token.line);
          return inner;
        }
        if (token.text === "[") return this.lang === "cpp" ? this.parseCppLambda() : this.parseList("[", "]");
        if (token.text === "{") return this.parseList("{", "}");
        throw new CodeError(token.line, `Unexpected \`${token.text}\` here.`);
      }
      case "ident": {
        if (this.isPunct("->", 1)) {
          this.next(); this.next();
          const body = this.isPunct("{") ? this.parseBlock() : this.parseExpr();
          return { kind: "lambda", param: token.text, body, ...span() };
        }
        if (this.isPunct("(", 1)) {
          this.next();
          const { receiver, method } = splitDotted(token.text);
          const args = this.parseArgs(`${token.text}(`, token.line);
          const call: Call = { name: method, args, line: token.line, col: token.col, endLine: this.last().line };
          return { kind: "chain", receiver, calls: [call], ...span() };
        }
        // Brace constructors permit whitespace and line breaks before the initializer.
        const brace = this.peek(1);
        if (brace.kind === "punct" && brace.text === "{") {
          this.next();
          const list = this.parseList("{", "}");
          return { kind: "construct", type: token.text, args: (list as Extract<Expr, { kind: "list" }>).items, form: "brace", ...span() };
        }
        this.next();
        return { kind: "name", name: token.text, ...span(token.line) };
      }
      case "eof":
        throw new CodeError(token.line, "Expected more code here, but reached the end.");
    }
  }

  private parseArgs(opener: string, openLine: number): Expr[] {
    this.expectPunct("(", `to open \`${opener}\``);
    const args: Expr[] = [];
    const keywords = new Set<string>();
    if (this.isPunct(")")) { this.next(); return args; }
    for (;;) {
      if (this.lang === "python" && this.peek().kind === "ident" && this.isPunct("=", 1)) {
        const name = this.next();
        this.next();
        if (!/^[A-Za-z_][A-Za-z0-9_]*$/.test(name.text) || keywords.has(name.text)) {
          throw new CodeError(name.line, `Invalid or duplicate keyword argument '${name.text}'.`);
        }
        keywords.add(name.text);
        const value = this.parseExpr();
        args.push({ kind: "keywordArg", name: name.text, value, line: name.line, col: name.col, endLine: value.endLine });
      } else {
        if (keywords.size > 0) throw new CodeError(this.peek().line, "Positional arguments must precede keyword arguments.");
        args.push(this.parseExpr());
      }
      if (this.isPunct(",")) { this.next(); continue; }
      this.expectCloser(")", opener, openLine);
      return args;
    }
  }

  private parseList(open: string, close: string): Expr {
    const start = this.next();
    const items: Expr[] = [];
    if (!this.isPunct(close)) {
      for (;;) {
        items.push(this.parseExpr());
        if (this.isPunct(",")) { this.next(); continue; }
        break;
      }
    }
    this.expectCloser(close, open, start.line);
    return { kind: "list", items, line: start.line, col: start.col, endLine: this.last().line };
  }

  /** `[](auto& step) { ... }` and its capture variants. */
  private parseCppLambda(): Expr {
    const start = this.next(); // [
    while (!this.isPunct("]")) {
      if (this.peek().kind === "eof") throw new CodeError(start.line, `Expected \`]\` to close the lambda capture on ${lineLabel(start.line)}.`);
      this.next();
    }
    this.next(); // ]
    const open = this.expectPunct("(", "to open the lambda's parameters");
    let param: string | null = null;
    while (!this.isPunct(")")) {
      const token = this.next();
      if (token.kind === "eof") throw new CodeError(open.line, `Expected \`)\` to close the lambda's parameters on ${lineLabel(open.line)}.`);
      if (token.kind === "ident") param = token.text;
    }
    this.next(); // )
    if (param == null) throw new CodeError(open.line, "The lambda needs one parameter, like `[](auto& step)`.");
    const body = this.parseBlock();
    return { kind: "lambda", param, body, line: start.line, col: start.col, endLine: this.last().line };
  }

  private parseBlock(): Statement[] {
    const open = this.expectPunct("{", "to open the block");
    const statements: Statement[] = [];
    while (!this.isPunct("}")) {
      if (this.peek().kind === "eof") throw new CodeError(open.line, `Expected \`}\` to close the block opened on ${lineLabel(open.line)}.`);
      statements.push(this.parseStatement());
    }
    this.next();
    return statements;
  }
}

/** parses a whole authored region into statements. Never throws. */
export function parseChain(text: string, lang: CodeLang): ChainParseResult {
  const lexed = tokenize(text);
  if (!lexed.ok) return lexed;
  try {
    return { ok: true, ast: { statements: new Parser(lexed.tokens, lang).parseProgram() }, tokens: lexed.tokens };
  } catch (error) {
    if (error instanceof CodeError) return { ok: false, line: error.line, message: error.detail, unsupported: error.unsupported || undefined };
    throw error;
  }
}
