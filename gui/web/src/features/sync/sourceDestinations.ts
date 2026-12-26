import { sourceMask } from "../../code/existing";
import type { BlockAnchor } from "./plainSource";
import { defaultImportLine, validateImportPlacement } from "./importPlacement";
import { initializeManagedSource, sourceBoundaryCheck, type ManagedSection, type ManagedSourceResult, type SourceLanguage } from "./managedSource";
import { javaAutoMembers } from "./javaAutoMembers";

type SyncKind = "autos" | "config";

export interface SourceDestination {
  id: string;
  label: string;
  kind: "constructor" | "method" | "class";
  language: SourceLanguage;
  syncKind: SyncKind;
  offset: number;
  indent: string;
  followingIndent: string;
  className: string;
  declarationScope: "class" | "namespace";
  declarationOffset: number;
  declarationIndent: string;
  bodyStart: number;
  bodyEnd: number;
  classBodyStart: number;
  classBodyEnd: number;
}

interface Document {
  source: string;
  code: string;
  offsets: number[];
}
interface Scope {
  name: string;
  indent: string;
  type: "class" | "namespace";
  declarationOffset: number;
  declarationIndent: string;
  bodyStart: number;
  bodyEnd: number;
}
interface Signature { label: string; constructor: boolean; instance: boolean; className: string }

function document(source: string, language: SourceLanguage): Document {
  let normalized = "";
  const offsets: number[] = [];
  for (let index = 0; index < source.length; index++) {
    offsets.push(index);
    if (source[index] === "\r") {
      normalized += "\n";
      if (source[index + 1] === "\n") index++;
    } else normalized += source[index];
  }
  offsets.push(source.length);
  const masked = sourceMask(normalized, language).code;
  return { source: normalized, code: language === "cpp" ? withoutDirectives(masked) : masked, offsets };
}

/** Masked C++ code with each preprocessor directive and the lines it continues onto blanked: code a macro holds declares nothing. */
export function withoutDirectives(code: string): string {
  let continued = false;
  return code.split("\n").map((line) => {
    if (!continued && !/^[\t ]*#/.test(line)) return line;
    continued = line.trimEnd().endsWith("\\");
    return " ".repeat(line.length);
  }).join("\n");
}

function lineStart(source: string, offset: number): number { return source.lastIndexOf("\n", offset - 1) + 1; }
function lineIndent(source: string, offset: number): string { return /^[\t ]*/.exec(source.slice(lineStart(source, offset)))![0]; }
function lineNumber(source: string, offset: number): number { return (source.slice(0, offset).match(/\n/g)?.length ?? 0) + 1; }

export function indentationUnit(source: string, language: SourceLanguage): string {
  // a line that starts inside a comment or a string, as a Javadoc's ` * ` lines do, counts only in a file with no indented code.
  const code = sourceMask(source, language).code;
  const lines = [...source.matchAll(/^(\t+| +)\S/gm)];
  const ofCode = lines.filter((match) => code[match.index + match[0].length - 1] !== " ");
  const indents = (ofCode.length ? ofCode : lines).map((match) => match[1]);
  if (indents.some((indent) => indent.startsWith("\t"))) return "\t";
  const widths = indents.map((indent) => indent.length).filter((width) => width > 0);
  return " ".repeat(widths.length ? widths.reduce((smallest, width) => Math.min(smallest, width)) : language === "cpp" ? 2 : 4);
}

function delimiters(code: string): Map<number, number> | null {
  const pairs = new Map<number, number>();
  const stack: Array<{ char: string; offset: number }> = [];
  const opening = "([{", closing = ")]}";
  for (let offset = 0; offset < code.length; offset++) {
    const char = code[offset];
    if (opening.includes(char)) stack.push({ char, offset });
    else if (closing.includes(char)) {
      const open = stack.pop();
      if (!open || opening.indexOf(open.char) !== closing.indexOf(char)) return null;
      pairs.set(open.offset, offset);
      pairs.set(offset, open.offset);
    }
  }
  return stack.length ? null : pairs;
}

function withoutAnnotations(header: string): string {
  return header.replace(/@[\w$.]+(?:\s*\([^()]*\))?\s*/g, " ").trim();
}

function signature(header: string, owner: Scope | undefined, language: SourceLanguage): Signature | null {
  const cleaned = language === "java" ? withoutAnnotations(header) : header.trim();
  if (!cleaned || /(?:=|->\s*\{|\b(?:new|return|if|for|while|switch|catch|synchronized|namespace|class|struct|enum|record)\b)/.test(cleaned)) return null;
  const pairs = delimiters(cleaned);
  if (!pairs) return null;
  const match = /([A-Za-z_$][\w$]*(?:::[A-Za-z_$][\w$]*)*)\s*\(/.exec(cleaned);
  if (!match) return null;
  const name = match[1];
  const parameterStart = match.index + match[0].lastIndexOf("(");
  const parameterEnd = pairs.get(parameterStart);
  if (parameterEnd === undefined) return null;
  const before = cleaned.slice(0, match.index).trim();
  const after = cleaned.slice(parameterEnd + 1).trim();
  const parts = name.split("::");
  const shortName = parts[parts.length - 1];
  const memberOwner = parts.length > 1 ? parts[parts.length - 2] : owner?.type === "class" ? owner.name : undefined;
  const constructor = shortName === memberOwner;
  if (!before && !constructor) return null;
  if (language === "java") {
    if (owner?.type !== "class" || parts.length > 1 || /[^\w$\s.<>,?\[\]]/.test(before)
      || after && !/^throws\s+[\w$.,\s]+$/.test(after)) return null;
    if (constructor && before.replace(/\b(?:public|protected|private)\b/g, "").trim()) return null;
  } else {
    if (/[;{}#]|\b(?:typedef|using|friend)\b/.test(before)) return null;
    if (after && !/^(?:(?:const|volatile|override|final|noexcept(?:\([^{}]*\))?|&{1,2})\s*)*(?:(?:->\s*[\w:\s<>,*&]+)|(?::\s*[\w:\s,()<>]*))?$/.test(after)) return null;
    if (after.startsWith(":")) {
      if (!constructor || !after.endsWith(")")) return null;
    } else if (after.includes(":") && !after.startsWith("->")) return null;
  }
  const parameters = cleaned.slice(parameterStart + 1, parameterEnd).replace(/\s+/g, " ").trim();
  const qualified = parts.length > 1 ? name : owner?.type === "class" && !constructor ? `${owner.name}.${name}` : name;
  // Out-of-class C++ definitions do not expose whether the declaration is static.
  const instance = !/\bstatic\b/.test(before) && (constructor || owner?.type === "class" && parts.length === 1);
  return { label: `${qualified}(${parameters})`, constructor, instance, className: memberOwner ?? "" };
}

function braceBlockCompletes(code: string, start: number, end: number, pairs: Map<number, number>): boolean {
  interface Statement { end: number; completes: boolean }
  const space = (offset: number) => { while (offset < end && /\s/.test(code[offset])) offset++; return offset; };
  const sequence = (begin: number, finish: number): boolean => {
    let cursor = space(begin);
    while (cursor < finish) {
      const statement = read(cursor, finish);
      if (!statement || !statement.completes || statement.end <= cursor) return false;
      cursor = space(statement.end);
    }
    return true;
  };
  const read = (begin: number, finish: number): Statement | null => {
    let cursor = space(begin);
    if (code[cursor] === "{") {
      const close = pairs.get(cursor);
      if (close === undefined || close >= finish) return null;
      return { end: close + 1, completes: sequence(cursor + 1, close) };
    }
    const keyword = /^[A-Za-z_]\w*/.exec(code.slice(cursor, finish))?.[0];
    if (keyword === "if" || keyword === "while" || keyword === "for" || keyword === "switch" || keyword === "synchronized") {
      const opening = space(cursor + keyword.length);
      const closing = pairs.get(opening);
      if (code[opening] !== "(" || closing === undefined) return null;
      const child = read(closing + 1, finish);
      if (!child) return null;
      if (keyword === "if") {
        const next = space(child.end);
        const alternative = /^else\b/.test(code.slice(next, finish)) ? read(next + 4, finish) : null;
        if (/^else\b/.test(code.slice(next, finish)) && !alternative) return null;
        const condition = code.slice(opening + 1, closing).trim();
        return { end: alternative?.end ?? child.end, completes: condition === "true" || condition === "1" ? child.completes
          : condition === "false" || condition === "0" ? alternative?.completes ?? true
          : child.completes || (alternative?.completes ?? true) };
      }
      if (keyword === "switch" && /\bthrow\b/.test(code.slice(closing + 1, child.end))) return null;
      const condition = code.slice(opening + 1, closing).replace(/[()\s]/g, "");
      if (keyword === "while" && /^(?:true|1|!false|!0)$/.test(condition)) return null;
      if (keyword === "for" && /^(?:true|1|!false|!0)?$/.test(condition.split(";")[1] ?? "unknown")) return null;
      return { end: child.end, completes: keyword === "synchronized" ? child.completes : true };
    }
    if (keyword === "try") {
      cursor = space(cursor + 3);
      if (code[cursor] === "(") cursor = (pairs.get(cursor) ?? finish) + 1;
      const body = read(cursor, finish);
      if (!body) return null;
      let result = body;
      cursor = space(body.end);
      while (/^catch\b/.test(code.slice(cursor, finish))) {
        const opening = space(cursor + 5);
        const closing = pairs.get(opening);
        if (code[opening] !== "(" || closing === undefined) return null;
        const handler = read(closing + 1, finish);
        if (!handler) return null;
        result = { end: handler.end, completes: result.completes || handler.completes };
        cursor = space(handler.end);
      }
      if (/^finally\b/.test(code.slice(cursor, finish))) {
        const finalizer = read(cursor + 7, finish);
        if (!finalizer) return null;
        result = { end: finalizer.end, completes: result.completes && finalizer.completes };
      }
      return result;
    }
    if (keyword === "do") {
      const body = read(cursor + 2, finish);
      if (!body) return null;
      cursor = space(body.end);
      if (!/^while\b/.test(code.slice(cursor, finish))) return null;
      const opening = space(cursor + 5);
      const closing = pairs.get(opening);
      if (code[opening] !== "(" || closing === undefined) return null;
      if (/^(?:true|1|!false|!0)$/.test(code.slice(opening + 1, closing).replace(/[()\s]/g, ""))) return null;
      const semicolon = space(closing + 1);
      return code[semicolon] === ";" ? { end: semicolon + 1, completes: body.completes } : null;
    }
    for (; cursor < finish; cursor++) {
      if ("([{".includes(code[cursor])) {
        const closing = pairs.get(cursor);
        if (closing === undefined) return null;
        cursor = closing;
      } else if (code[cursor] === ";") {
        return { end: cursor + 1, completes: keyword !== "throw" && keyword !== "return" };
      }
    }
    return null;
  };
  return sequence(start, end);
}

/** Callback returns and throws do not affect constructor completion. */
function withoutNestedFunctions(code: string): string {
  const pairs = delimiters(code);
  if (!pairs) return code;
  const masked = code.split("");
  for (let cursor = 0; cursor < code.length; cursor++) {
    if (code[cursor] !== "{") continue;
    const header = code.slice(0, cursor);
    const lambda = /->\s*$/.test(header)
      || /\[[^\[\]{}]*\]\s*(?:\([^{}]*\)\s*)?(?:mutable\s*)?(?:noexcept(?:\([^{}]*\))?\s*)?(?:->[\w:\s<>,*&]+)?$/.test(header);
    const nestedClass = /\bnew\s+[\w.$<>?,\s]+\([^{}]*\)\s*$/.test(header) || /\bclass\s+\w+[^{};]*$/.test(header);
    if (!lambda && !nestedClass) continue;
    const close = pairs.get(cursor)!;
    for (let offset = cursor + 1; offset < close; offset++) if (masked[offset] !== "\n") masked[offset] = " ";
    cursor = close;
  }
  return masked.join("");
}

function configEnd(code: string, begin: number, end: number): number | null {
  const body = withoutNestedFunctions(code.slice(begin, end));
  if (/\b(?:co_return|co_yield|yield)\b/.test(body)) return null;
  if (/\bwhile\s*\(\s*(?:true|1)\s*\)|\bfor\s*\(\s*;\s*(?:true|1)?\s*;/.test(body)) return null;
  const returns = [...body.matchAll(/\breturn\b/g)];
  const pairs = delimiters(body);
  if (!pairs) return null;
  if (!returns.length) return braceBlockCompletes(body, 0, body.length, pairs) ? end : null;
  if (returns.length !== 1) return null;
  const offset = begin + returns[0].index;
  let statement = begin;
  for (let cursor = begin; cursor < offset; cursor++) {
    if ("([{".includes(code[cursor]) && pairs.has(cursor - begin) && (pairs.get(cursor - begin)! + begin) >= offset) return null;
    if (code[cursor] === ";" || code[cursor] === "}") statement = cursor + 1;
  }
  if (code.slice(statement, offset).trim()) return null;
  const terminal = code.slice(offset, end).trim();
  if (!/^return\b[^;]*;\s*$/.test(terminal)) return null;
  return braceBlockCompletes(body, 0, offset - begin, pairs) ? offset : null;
}

function destination(doc: Document, language: SourceLanguage, syncKind: SyncKind, label: string,
  constructor: boolean, declaration: number, offset: number, indent: string, followingIndent: string,
  className: string, owner: Scope | undefined, bodyStart: number, bodyEnd: number): SourceDestination {
  const classScope = owner?.type === "class";
  return { id: `${syncKind}:${language}:${declaration}:${label}`, label: `${label} · line ${lineNumber(doc.source, declaration)}`,
    kind: constructor ? "constructor" : "method", language, syncKind, offset: doc.offsets[offset], indent, followingIndent,
    className, declarationScope: classScope ? "class" : "namespace",
    declarationOffset: doc.offsets[classScope ? owner.declarationOffset : declaration],
    declarationIndent: classScope ? owner.declarationIndent : lineIndent(doc.source, declaration),
    bodyStart: doc.offsets[bodyStart], bodyEnd: doc.offsets[bodyEnd],
    classBodyStart: doc.offsets[owner?.bodyStart ?? 0], classBodyEnd: doc.offsets[owner?.bodyEnd ?? doc.source.length] };
}

function afterOpeningLine(code: string, offset: number, end: number): number {
  const newline = code.indexOf("\n", offset);
  return newline >= 0 && newline < end && !code.slice(offset, newline).trim() ? newline + 1 : offset;
}

function braceDestinations(doc: Document, language: "java" | "cpp", kind: SyncKind): SourceDestination[] {
  const { source, code } = doc;
  const pairs = delimiters(code);
  if (!pairs) return [];
  const unit = indentationUnit(source, language);
  const found: SourceDestination[] = [];
  const conditionalRanges: Array<[number, number]> = [];
  if (language === "cpp") {
    const stack: number[] = [];
    for (const match of sourceMask(source, "cpp").code.matchAll(/^[\t ]*#\s*(if|ifdef|ifndef|endif)\b[^\n]*/gm)) {
      if (match[1] !== "endif") stack.push(match.index);
      else {
        const start = stack.pop();
        if (start === undefined) return [];
        conditionalRanges.push([start, match.index + match[0].length]);
      }
    }
    if (stack.length) return [];
  }
  const visit = (start: number, end: number, owner?: Scope) => {
    let boundary = start;
    for (let cursor = start; cursor < end; cursor++) {
      if (code[cursor] === ";") { boundary = cursor + 1; continue; }
      if (code[cursor] === "(" || code[cursor] === "[") { cursor = pairs.get(cursor)!; continue; }
      if (code[cursor] !== "{") continue;
      const close = pairs.get(cursor)!;
      const header = code.slice(boundary, cursor);
      const typeHeader = language === "java" ? withoutAnnotations(header) : header;
      const declaration = boundary + (header.match(/\S/)?.index ?? 0);
      const declaredType = /(?:^|\s)(class|struct|interface|enum|record)\s+(?:[A-Z_][A-Z0-9_]*\s+)*(?!(?:final|extends|implements|permits)\b)([A-Za-z_$][\w$]*)\b/.exec(typeHeader);
      const declaredNamespace = language === "cpp" && /^\s*namespace(?:\s+([\w:]+))?\s*$/.exec(header);
      if (declaredType && !/[=;]|\bnew\b/.test(typeHeader)) {
        const indent = lineIndent(source, declaration);
        const scope: Scope = { name: declaredType[2], indent, type: "class",
          declarationOffset: afterOpeningLine(code, cursor + 1, close), declarationIndent: indent + unit,
          bodyStart: cursor + 1, bodyEnd: close };
        visit(cursor + 1, close, scope);
        // a top-level class, with any type parameters and supertypes; its header may span lines.
        const plainClass = /^(?:(?:public|final|strictfp)\s+)*class\s+[A-Za-z_$][\w$]*(?:\s*<[^{};=()]*>)?(?:\s+(?:extends|implements|permits)\s+[^{};=()]+)*\s*$/.test(typeHeader);
        if (language === "java" && kind === "autos" && !owner && plainClass) {
          found.push({ ...destination(doc, language, kind, `${scope.name} fields`, false, declaration, close,
            scope.declarationIndent, indent, scope.name, scope, cursor + 1, close), kind: "class" });
        }
      } else if (declaredNamespace) {
        const indent = lineIndent(source, declaration);
        visit(cursor + 1, close, { name: declaredNamespace[1] ?? "", indent, type: "namespace",
          declarationOffset: cursor + 1, declarationIndent: indent, bodyStart: cursor + 1, bodyEnd: close });
      } else {
        const parsed = signature(header, owner, language);
        if (parsed && !(kind === "config" && (!parsed.instance || !parsed.constructor))
          && !conditionalRanges.some(([begin, finish]) => declaration >= begin && declaration < finish)) {
          let methodIndent = lineIndent(source, declaration);
          if (source.slice(lineStart(source, declaration), declaration).trim()) methodIndent = owner?.type === "class" ? owner.indent + unit : methodIndent;
          let indent = methodIndent + unit;
          const body = code.slice(cursor + 1, close);
          const indented = /^[\t ]*\n([\t ]+)\S/m.exec(body);
          if (indented && indented[1].startsWith(methodIndent) && indented[1].length > methodIndent.length) indent = indented[1];
          let offset: number | null = kind === "config" ? configEnd(code, cursor + 1, close) : cursor + 1;
          if (kind === "autos" && language === "java" && parsed.constructor) {
            const invocation = /^\s*(?:<[^<>]+>\s*)?(?:(?:[\w$]+\s*\.\s*)?super|this)\s*\(/.exec(body);
            if (invocation) {
              const opening = cursor + 1 + invocation[0].lastIndexOf("(");
              const ending = pairs.get(opening)!;
              const semicolon = /^\s*;/.exec(code.slice(ending + 1, close));
              offset = semicolon ? ending + 1 + semicolon[0].length : null;
            }
          }
          if (offset !== null) {
            if (kind === "autos") offset = afterOpeningLine(code, offset, close);
            found.push(destination(doc, language, kind, parsed.label, parsed.constructor, declaration, offset, indent,
              offset === close ? methodIndent : indent, parsed.className, owner, cursor + 1, close));
          }
        }
      }
      cursor = close;
      boundary = close + 1;
    }
  };
  visit(0, code.length);
  return found;
}

function indentWidth(indent: string): number {
  let width = 0;
  for (const char of indent) width = char === "\t" ? width + 8 - width % 8 : width + 1;
  return width;
}

interface PythonStatement { start: number; end: number; indent: string; code: string }
interface PythonLiteral { start: number; end: number }

function pythonLiterals(source: string): PythonLiteral[] | null {
  const literals: PythonLiteral[] = [];
  for (let cursor = 0; cursor < source.length; cursor++) {
    if (source[cursor] === "#") {
      const newline = source.indexOf("\n", cursor);
      cursor = newline < 0 ? source.length : newline;
    } else if (source[cursor] === "'" || source[cursor] === '"') {
      const start = cursor;
      const quote = source[cursor];
      const delimiter = source.startsWith(quote.repeat(3), cursor) ? quote.repeat(3) : quote;
      cursor += delimiter.length;
      let closed = false;
      while (cursor < source.length) {
        if (source[cursor] === "\\") cursor += 2;
        else if (source.startsWith(delimiter, cursor)) { cursor += delimiter.length; closed = true; break; }
        else if (delimiter.length === 1 && source[cursor] === "\n") return null;
        else cursor++;
      }
      if (!closed) return null;
      literals.push({ start, end: cursor });
      cursor--;
    }
  }
  return literals;
}

function pythonStatements(code: string, literals: PythonLiteral[]): PythonStatement[] {
  const lines = code.split("\n");
  const statements: PythonStatement[] = [];
  let offset = 0, begin = -1, depth = 0, indent = "", literalIndex = 0;
  for (const line of lines) {
    if (begin < 0 && line.trim()) { begin = offset; indent = /^[\t ]*/.exec(line)![0]; }
    for (const char of line) {
      if ("([{".includes(char)) depth++;
      else if (")]}".includes(char)) depth--;
    }
    if (depth < 0) return [];
    const end = offset + line.length + (offset + line.length < code.length ? 1 : 0);
    while (literalIndex < literals.length && literals[literalIndex].end <= end) literalIndex++;
    const insideLiteral = literalIndex < literals.length && literals[literalIndex].start < end;
    if (begin >= 0 && depth === 0 && !insideLiteral && !line.trimEnd().endsWith("\\")) {
      statements.push({ start: begin, end, indent, code: code.slice(begin, end).trim() });
      begin = -1;
    }
    offset = end;
  }
  return depth || begin >= 0 ? [] : statements;
}

function pythonDocstringEnd(source: string, start: number, end: number, literals: PythonLiteral[]): number | null {
  let cursor = start;
  let parentheses = 0;
  let sawLiteral = false;
  while (cursor < end) {
    if (source[cursor] === "\n") {
      if (sawLiteral && !parentheses) return cursor + 1;
      cursor++;
    } else if (/[\t \f]/.test(source[cursor])) cursor++;
    else if (source[cursor] === "#") {
      const newline = source.indexOf("\n", cursor);
      cursor = newline < 0 ? end : newline;
    } else if (source[cursor] === "(") { parentheses++; cursor++; }
    else if (source[cursor] === ")") {
      if (!parentheses) return null;
      parentheses--; cursor++;
    } else {
      const prefix = /^[rRuU]?(?=["'])/.exec(source.slice(cursor, end));
      const literal = prefix && literals.find((entry) => entry.start === cursor + prefix[0].length);
      if (!literal) return sawLiteral ? null : start;
      sawLiteral = true;
      cursor = literal.end;
    }
  }
  return parentheses ? null : sawLiteral ? end : start;
}

function pythonBlockCompletes(statements: PythonStatement[], width: number): boolean {
  const blockEnd = (start: number) => {
    let end = start + 1;
    while (end < statements.length && indentWidth(statements[end].indent) > width) end++;
    return end;
  };
  const branch = (start: number): { end: number; completes: boolean; condition: string } | null => {
    const header = /^(?:(?:if|elif)\s+([\s\S]+)|else)\s*:\s*(.*)$/.exec(statements[start].code);
    if (!header) return null;
    const end = blockEnd(start);
    const children = statements.slice(start + 1, end);
    const completes = header[2] ? !/\b(?:raise|return|yield)\b/.test(header[2])
      : children.length > 0 && pythonBlockCompletes(children, indentWidth(children[0].indent));
    return { end, completes, condition: header[1]?.trim() ?? "True" };
  };
  for (let index = 0; index < statements.length;) {
    const statement = statements[index];
    if (indentWidth(statement.indent) !== width) return false;
    const end = blockEnd(index);
    if (/^if\b/.test(statement.code)) {
      let current = branch(index);
      if (!current) return false;
      let completes = false;
      let unmatched = true;
      while (current) {
        if (unmatched && current.condition !== "False" && current.condition !== "0") {
          completes ||= current.completes;
          if (current.condition === "True" || current.condition === "1") unmatched = false;
        }
        index = current.end;
        current = index < statements.length && /^(?:elif|else)\b/.test(statements[index].code) ? branch(index) : null;
      }
      if (!completes && !unmatched) return false;
      continue;
    }
    if (/^(?:def|class|async\s+def)\b/.test(statement.code)) { index = end; continue; }
    if (/^while\b/.test(statement.code) && /^while(?:True|1|notFalse|not0):/.test(statement.code.replace(/[()\s]/g, ""))) return false;
    if (/^(?:for|while)\b/.test(statement.code)) { index = end; continue; }
    if (/^(?:elif|else)\b/.test(statement.code)) return false;
    if (/^(?:try|except|finally|with)\b/.test(statement.code)) {
      if (statements.slice(index, end).some((entry) => /\b(?:raise|return|yield)\b/.test(entry.code))) return false;
    } else if (/\b(?:raise|return|yield)\b/.test(statement.code)) return false;
    index = end;
  }
  return true;
}

function pythonDestinations(doc: Document, kind: SyncKind): SourceDestination[] {
  const { source, code } = doc;
  if (!delimiters(code)) return [];
  const literals = pythonLiterals(source);
  if (!literals) return [];
  const statements = pythonStatements(code, literals);
  const found: SourceDestination[] = [];
  const scopes: Array<{ name: string; width: number; type: "class" | "method"; placement?: Scope }> = [];
  for (let index = 0; index < statements.length; index++) {
    const statement = statements[index];
    const width = indentWidth(statement.indent);
    while (scopes.length && scopes[scopes.length - 1].width >= width) scopes.pop();
    const className = /^class\s+([A-Za-z_]\w*)\b[^\n]*:\s*$/.exec(statement.code);
    if (className) {
      let next = index + 1;
      while (next < statements.length && indentWidth(statements[next].indent) > width) next++;
      const end = next < statements.length ? statements[next].start : source.length;
      const declarationOffset = pythonDocstringEnd(source, statement.end, end, literals);
      const declarationIndent = statements[index + 1]?.indent ?? statement.indent + "    ";
      scopes.push({ name: className[1], width, type: "class", placement: declarationOffset === null ? undefined : {
        name: className[1], indent: statement.indent, type: "class", declarationOffset, declarationIndent,
        bodyStart: statement.end, bodyEnd: end,
      } });
      continue;
    }
    const match = /^(async\s+)?def\s+([A-Za-z_]\w*)\s*\(([\s\S]*)\)\s*(?:->\s*[^:]+)?\s*:\s*$/.exec(statement.code);
    if (!match) continue;
    const owner = scopes[scopes.length - 1];
    const nested = scopes.some((scope) => scope.type === "method");
    scopes.push({ name: match[2], width, type: "method" });
    if (nested) continue;
    const parameters = match[3].replace(/\s+/g, " ").trim();
    let decorator = index - 1;
    let staticMethod = false, overload = false;
    while (decorator >= 0 && statements[decorator].indent === statement.indent && statements[decorator].code.startsWith("@")) {
      staticMethod ||= /^@(?:[\w]+\.)*(?:staticmethod|classmethod)\b/.test(statements[decorator].code);
      overload ||= /^@(?:typing\.)?overload\b/.test(statements[decorator].code);
      decorator--;
    }
    // an @overload signature is replaced by the definition after it, and its body never runs.
    if (overload) continue;
    const instance = owner?.type === "class" && /^self(?:\s*[:,]|\s*$)/.test(parameters) && !staticMethod && !match[1];
    if (kind === "config" && (!instance || match[2] !== "__init__" || !owner.placement)) continue;
    let next = index + 1;
    while (next < statements.length && indentWidth(statements[next].indent) > width) next++;
    const end = next < statements.length ? statements[next].start : source.length;
    const bodyStart = statement.end;
    const firstBody = statements[index + 1];
    const rawIndent = /^([\t ]+)\S/m.exec(source.slice(bodyStart, end))?.[1];
    const indent = firstBody && firstBody.start < end ? firstBody.indent : rawIndent;
    if (!indent || indentWidth(indent) <= width) continue;
    let offset: number | null = pythonDocstringEnd(source, bodyStart, end, literals);
    if (offset === null) continue;
    if (kind === "config") {
      const bodyStatements = statements.slice(index + 1, next);
      if (bodyStatements.some((entry) => /\bwhile\s+(?:True|1)\s*:/.test(entry.code))) continue;
      const returns = bodyStatements.filter((entry) => /\b(?:return|yield)\b/.test(entry.code));
      if (returns.length) {
        const terminal = returns[0];
        if (returns.length !== 1 || terminal !== bodyStatements[bodyStatements.length - 1]
          || terminal.indent !== indent || !/^return(?:\s|$)/.test(terminal.code) || terminal.code.includes(";")) continue;
        if (!pythonBlockCompletes(bodyStatements.slice(0, -1), indentWidth(indent))) continue;
        offset = terminal.start;
      } else {
        if (!pythonBlockCompletes(bodyStatements, indentWidth(indent))) continue;
        offset = bodyStatements.length ? bodyStatements[bodyStatements.length - 1].end : offset;
      }
    }
    const label = `${owner?.type === "class" ? owner.name + "." : ""}${match[2]}(${parameters})`;
    found.push(destination(doc, "python", kind, label, match[2] === "__init__" && owner?.type === "class",
      statement.start + statement.indent.length, offset, indent, indent, owner?.type === "class" ? owner.name : "",
      owner?.placement, bodyStart, end));
  }
  return found;
}

/** Robot setup uses constructors; autos also support methods and top-level Java fields. */
export function findSourceDestinations(source: string, language: SourceLanguage, kind: SyncKind): SourceDestination[] {
  const doc = document(source, language);
  return language === "python" ? pythonDestinations(doc, kind) : braceDestinations(doc, language, kind);
}

function normalizedOffset(offsets: number[], original: number): number | null {
  let low = 0, high = offsets.length - 1;
  while (low <= high) {
    const middle = Math.floor((low + high) / 2);
    if (offsets[middle] === original) return middle;
    if (offsets[middle] < original) low = middle + 1;
    else high = middle - 1;
  }
  return null;
}

/** Configuration declarations remain direct members of their owning scope. */
export function isConfigDeclarationAtScope(source: string, language: SourceLanguage, target: SourceDestination,
  start: number, end: number): boolean {
  if (target.language !== language || !Number.isInteger(start) || !Number.isInteger(end)
    || start < target.classBodyStart || end > target.classBodyEnd || end <= start) return false;
  const doc = document(source, language);
  const begin = normalizedOffset(doc.offsets, start);
  const finish = normalizedOffset(doc.offsets, end);
  const scope = normalizedOffset(doc.offsets, target.classBodyStart);
  if (begin === null || finish === null || scope === null || !doc.code.slice(begin, finish).trim()) return false;
  if (language === "python") {
    const literals = pythonLiterals(doc.source);
    if (!literals) return false;
    const statements = pythonStatements(doc.code, literals).filter((entry) => entry.start < finish && entry.end > begin);
    if (!statements.length || statements.some((entry) => indentWidth(entry.indent) !== indentWidth(target.declarationIndent))) return false;
    return !doc.code.slice(statements[0].start, begin).trim()
      && !doc.code.slice(finish, statements[statements.length - 1].end).trim();
  }
  const prefix = doc.code.slice(scope, begin);
  const before = prefix.trimEnd();
  if (before && !/[;}]/.test(before[before.length - 1])
    && !(language === "cpp" && /\b(?:public|protected|private)\s*:$/.test(before))) return false;
  return delimiters(prefix) !== null && delimiters(doc.code.slice(begin, finish)) !== null;
}

/** Autos fields occupy direct members of their selected top-level Java class. */
export function isAutosMemberRegion(source: string, language: SourceLanguage, target: SourceDestination,
  start: number, end: number): boolean {
  if (language !== "java" || target.kind !== "class" || target.syncKind !== "autos") return false;
  const safe = sourceBoundaryCheck(source, language);
  if (!safe(start) || !safe(end)) return false;
  if (start !== end) return isConfigDeclarationAtScope(source, language, target, start, end);
  if (target.language !== language || start < target.classBodyStart || start > target.classBodyEnd) return false;
  const doc = document(source, language);
  const begin = normalizedOffset(doc.offsets, start), scope = normalizedOffset(doc.offsets, target.classBodyStart);
  if (begin === null || scope === null) return false;
  const prefix = doc.code.slice(scope, begin);
  return (!prefix.trimEnd() || /[;}]$/.test(prefix.trimEnd())) && delimiters(prefix) !== null;
}

function javaFieldNames(code: string): Set<string> {
  const pairs = delimiters(code);
  if (!pairs) throw new Error("Java class fields contain unbalanced delimiters.");
  const names = new Set<string>();
  const fieldsInStatement = (statement: string) => {
    const annotations = statement.split("");
    const groups = delimiters(statement)!;
    for (const match of statement.matchAll(/@[\w$.]+/g)) {
      let end = match.index + match[0].length;
      while (/\s/.test(statement[end] ?? "!") && end < statement.length) end++;
      if (statement[end] === "(") end = groups.get(end)! + 1;
      for (let index = match.index; index < end; index++) annotations[index] = " ";
    }
    const text = annotations.join("");
    let angle = 0, first = -1;
    for (let index = 0; index < text.length; index++) {
      const char = text[index];
      if (char === "<") angle++;
      else if (char === ">") angle--;
      else if (char === "[" || char === "(") {
        if (char === "(" && angle === 0) return;
        index = groups.get(index)!;
      } else if (angle === 0 && (char === "=" || char === ",")) { first = index; break; }
    }
    const head = text.slice(0, first < 0 ? text.length : first);
    const name = /([A-Za-z_$][\w$]*)\s*(?:\[\s*\]\s*)*$/.exec(head);
    if (!name || !head.slice(0, name.index).trim()) return;
    names.add(name[1]);
    if (first < 0) return;
    for (let index = first; index < text.length; index++) {
      const char = text[index];
      if ("([{".includes(char)) { index = groups.get(index)!; continue; }
      if (char === "<") {
        let end = index + 1, depth = 1;
        for (; end < text.length && depth; end++) {
          if (text[end] === "<") depth++;
          else if (text[end] === ">") depth--;
          else if (!/[\w$.,?&\s\[\]]/.test(text[end])) break;
        }
        const suffix = text.slice(end).trimStart();
        if (depth === 0 && /^(?:\(|\.|::|\[|[A-Za-z_$][\w$]*\s*\()/.test(suffix)) index = end - 1;
      } else if (char === ",") {
        const next = /^\s*([A-Za-z_$][\w$]*)\s*(?:\[\s*\]\s*)*(?==|,|$)/.exec(text.slice(index + 1));
        if (next) names.add(next[1]);
      }
    }
  };
  let start = 0, initialized = false;
  for (let index = 0; index < code.length; index++) {
    const char = code[index];
    if (char === "=" && code[index + 1] !== "=") initialized = true;
    else if (char === "(" || char === "[") index = pairs.get(index)!;
    else if (char === "{") {
      index = pairs.get(index)!;
      // Field initializers can contain nested types, lambda bodies, and array literals.
      if (!initialized) start = index + 1;
    } else if (char === ";") {
      fieldsInStatement(code.slice(start, index));
      start = index + 1;
      initialized = false;
    }
  }
  return names;
}

/** The shaped body's public and private fields share the selected class's handwritten member namespace. */
export function validateAutosMemberNames(source: string, target: SourceDestination, body: string): void {
  if (target.language !== "java" || target.kind !== "class" || target.syncKind !== "autos") {
    throw new Error("Auto fields require a Java class destination.");
  }
  const doc = document(source, "java");
  const start = normalizedOffset(doc.offsets, target.classBodyStart), end = normalizedOffset(doc.offsets, target.classBodyEnd);
  if (start === null || end === null) throw new Error("The selected class changed. Choose its destination again.");
  const existing = javaFieldNames(doc.code.slice(start, end));
  const generated = javaFieldNames(sourceMask(body.replace(/\r\n|\r/g, "\n"), "java").code);
  const duplicates = [...generated].filter((name) => existing.has(name));
  if (duplicates.length) throw new Error(`Auto fields already exist in the selected class: ${duplicates.join(", ")}. Rename the fields before syncing.`);
}

export function initializeAtDestination(source: string, language: SourceLanguage, sections: ManagedSection[],
  selected: SourceDestination): ManagedSourceResult {
  if (sections.some((section) => section.id !== selected.syncKind && section.id !== `${selected.syncKind}-imports`
    && !(selected.syncKind === "config" && section.id === "config-declaration"))) {
    throw new Error("Generated sections do not match the selected destination.");
  }
  const current = findSourceDestinations(source, language, selected.syncKind).find((entry) => entry.id === selected.id);
  if (!current || current.offset !== selected.offset || current.indent !== selected.indent) {
    throw new Error("The selected method changed. Choose its destination again.");
  }
  const newline = source.match(/\r\n|\n|\r/)?.[0] ?? "\n";
  const generated = current.kind === "class" ? sections.map((section) => section.id === "autos"
    ? { ...section, text: javaAutoMembers(section.text) } : section) : sections;
  if (current.kind === "class") {
    validateAutosMemberNames(source, current, generated.find((section) => section.id === "autos")?.text ?? "");
  }
  let prepared = source;
  const placements: Array<{ id: string; offset: number; indent: string; followingIndent: string }> = [
    { id: current.syncKind, offset: current.offset, indent: current.indent, followingIndent: current.followingIndent },
  ];
  if (sections.some((section) => section.id === "config-declaration")) {
    placements.push({ id: "config-declaration", offset: current.declarationOffset,
      indent: current.declarationIndent, followingIndent: current.declarationIndent });
  }
  placements.sort((a, b) => b.offset - a.offset);
  const positioned: typeof placements = [];
  for (const placement of placements) {
    const prefix = prepared.slice(0, placement.offset);
    const start = Math.max(prefix.lastIndexOf("\n"), prefix.lastIndexOf("\r")) + 1;
    if (/^[\t ]*$/.test(prepared.slice(start, placement.offset))) placement.offset = start;
    else {
      const suffixIndent = /^[\t ]*/.exec(prepared.slice(placement.offset))![0];
      const padding = placement.followingIndent.startsWith(suffixIndent)
        ? placement.followingIndent.slice(suffixIndent.length) : placement.followingIndent;
      prepared = prepared.slice(0, placement.offset) + newline + padding + prepared.slice(placement.offset);
      for (const later of positioned) later.offset += newline.length + padding.length;
      placement.offset += newline.length;
    }
    positioned.push(placement);
  }
  const importLine = defaultImportLine(prepared, language);
  validateImportPlacement(prepared, language, importLine);
  const normalized = document(prepared, language);
  if (language === "java") {
    for (const match of normalized.code.matchAll(/\bpackage\s+[^;]+;/g)) {
      const tail = normalized.code.slice(match.index + match[0].length).split("\n")[0];
      if (tail.trim()) throw new Error("Put the Java package declaration on its own line before connecting.");
    }
  }
  return initializeManagedSource(prepared, language, generated.map((section) => {
    if (section.id.endsWith("-imports")) return { ...section, line: importLine, indent: "" };
    const placement = placements.find((entry) => entry.id === section.id)!;
    const line = prepared.slice(0, placement.offset).match(/\r\n|\n|\r/g)?.length ?? 0;
    if (importLine > line || importLine === line && section.id !== "config-declaration") {
      throw new Error("Put the file header and constructor declaration on separate lines before connecting.");
    }
    return { ...section, line, indent: placement.indent };
  }));
}

/** A spot in a destination file where a block of Tempo's can go. */
export interface BlockSlot {
  anchor: BlockAnchor;
  /** the spot named by the code around it, as Place lists it. */
  label: string;
  /** where the block is inserted, and the indentation its lines take. */
  offset: number;
  indent: string;
  /** the stretch between the code on each side of the spot; a block lying within it sits in this slot. */
  gap: { start: number; end: number };
  /** a method of its own: where the one call to it goes in the constructor. */
  call?: { offset: number; indent: string };
  /** why the block can't go here, when it can't. */
  invalid?: string;
}

export interface SlotOptions {
  /** the class whose constructor (and, with `members`, whose body) holds the block. */
  className?: string;
  /** the identifiers the block reads; a spot before the code that sets one of them can't hold it. */
  uses?: readonly string[];
  /** why no spot but the class body can hold the block, when its locals would not outlive the constructor. */
  membersOnly?: string;
  /** methods the block calls through any object, followed into a method of that name in the file. */
  calls?: readonly string[];
  /** Java autos: the top and the end of the class body, as fields. */
  members?: boolean;
  /** Java autos: a method of this name, called at the end of the constructor. */
  method?: string;
  /**
   * What configures Tempo in constructor code (`creates`): no spot before
   * code that does, followed into the methods of the file it calls, can hold
   * the block, for the reason given.
   */
  configured?: { creates: RegExp; reason: string };
}

interface Statement { start: number; end: number }
interface SlotRegion {
  /** body bounds, in the normalized document. */
  start: number;
  end: number;
  indent: string;
  statements: Statement[];
  /** statements a block can't go before: a super call or a docstring. */
  lead: number;
}

/** Top-level statements of a brace body: each ends at its `;`, or at the `}` closing a block, method or type. */
function braceStatements(code: string, pairs: Map<number, number>, begin: number, end: number): Statement[] {
  const found: Statement[] = [];
  const space = (from: number) => { while (from < end && /\s/.test(code[from])) from++; return from; };
  for (let cursor = space(begin); cursor < end; cursor = space(cursor)) {
    const start = cursor;
    const head = code.slice(start, start + 16);
    const block = /^(?:if|else|for|while|do|try|switch|synchronized|catch|finally|static)\b|^\{/.test(head);
    const doLoop = /^do\b/.test(head);
    while (cursor < end) {
      const char = code[cursor];
      if (char === "(" || char === "[") { cursor = (pairs.get(cursor) ?? end - 1) + 1; continue; }
      if (char === "{") {
        const before = code.slice(start, cursor).trim();
        cursor = (pairs.get(cursor) ?? end - 1) + 1;
        const declaration = /\)\s*(?:(?:const|noexcept|override|final|throws\s+[\w$.,\s]+)\s*)*$|\b(?:class|interface|enum|record|struct|namespace)\b[^=]*$/.test(before)
          && !/=|\bnew\b|\breturn\b|->\s*$/.test(before);
        if (block || declaration || !before) {
          const next = code.slice(space(cursor), space(cursor) + 8);
          if (!/^(?:else|catch|finally)\b/.test(next) && !(doLoop && /^while\b/.test(next))) break;
        }
        continue;
      }
      cursor++;
      if (char === ";") break;
    }
    if (code.slice(start, cursor).trim() !== ";") found.push({ start, end: Math.min(cursor, end) });
  }
  return found;
}

/**
 * Top-level statements of a Python body: a compound statement holds its
 * deeper lines and the branches after it, and a decorator the definition it
 * decorates.
 */
function pythonBodyStatements(doc: Document, begin: number, end: number): Statement[] {
  const literals = pythonLiterals(doc.source);
  if (!literals) return [];
  const inside = pythonStatements(doc.code, literals).filter((entry) => entry.start >= begin && entry.end <= end);
  if (!inside.length) return [];
  const width = indentWidth(inside[0].indent);
  const found: Statement[] = [];
  let decorated = false;
  for (const entry of inside) {
    const deeper = indentWidth(entry.indent) > width || /^(?:elif|else|except|finally)\b/.test(entry.code);
    if ((deeper || decorated) && found.length) found[found.length - 1].end = entry.end;
    else found.push({ start: entry.start + entry.indent.length, end: entry.end });
    if (!deeper) decorated = entry.code.startsWith("@");
  }
  return found;
}

/** the constructor of `className` (or the first, without one) with its statements, in the normalized document. */
function constructorRegion(doc: Document, source: string, language: SourceLanguage, className?: string): (SlotRegion & { destination: SourceDestination }) | null {
  const destination = findSourceDestinations(source, language, "autos").find((entry) => entry.kind === "constructor"
    && (!className || entry.className === className));
  if (!destination) return null;
  const start = normalizedOffset(doc.offsets, destination.bodyStart), end = normalizedOffset(doc.offsets, destination.bodyEnd);
  if (start === null || end === null) return null;
  const pairs = language === "python" ? null : delimiters(doc.code);
  const statements = language === "python" ? pythonBodyStatements(doc, start, end) : pairs ? braceStatements(doc.code, pairs, start, end) : [];
  let lead = 0;
  const text = (index: number) => doc.code.slice(statements[index].start, statements[index].end).trim();
  if (language === "python" && statements.length && /^[rRuUbBfF]*["']/.test(doc.source.slice(statements[0].start, statements[0].end).trim())) lead = 1;
  if (statements.length > lead && (language === "python"
    ? /^(?:super\s*\([^)]*\)|[\w.]+)\s*\.\s*__init__\s*\(/.test(text(lead))
    : language === "java" && /^(?:<[^<>]*>\s*)?(?:(?:[\w$]+\s*\.\s*)?super|this)\s*\(/.test(text(lead)))) lead++;
  return { start, end, indent: destination.indent, statements, lead, destination };
}

/** the members of a class body, in the normalized document. */
function classMembers(doc: Document, start: number, end: number): Statement[] {
  const pairs = delimiters(doc.code);
  return pairs ? braceStatements(doc.code, pairs, start, end) : [];
}

/** the offset right after the line a statement ends on, or the statement's end when code follows it there. */
function afterLine(doc: Document, offset: number): number {
  // a Python statement ends after its line break already.
  if (offset > 0 && doc.source[offset - 1] === "\n") return offset;
  const newline = doc.source.indexOf("\n", offset);
  if (newline < 0) return doc.source.length;
  return doc.source.slice(offset, newline).trim() ? offset : newline + 1;
}

/** a statement's first line, trimmed, as a label names it. */
export function codeSummary(code: string): string {
  const line = code.split("\n").map((entry) => entry.trim()).find(Boolean) ?? "";
  const short = line.replace(/\s*[;{]\s*$/, "").replace(/\s+/g, " ").replace(/:$/, "");
  return short.length > 40 ? `${short.slice(0, 39).trimEnd()}…` : short;
}

const squeeze = (code: string) => code.replace(/\s+/g, "").slice(0, 240);

const KEYWORDS = new Set(["return", "new", "this", "self", "super", "true", "false", "null", "None", "True", "False", "nullptr", "if", "else",
  "for", "while", "do", "try", "catch", "finally", "throw", "throws", "class", "struct", "public", "private", "protected", "static", "final",
  "const", "void", "int", "double", "float", "bool", "boolean", "auto", "def", "lambda", "and", "or", "not", "in", "is", "pass", "import",
  "from", "as", "with", "yield", "await", "async", "var", "let", "case", "switch", "break", "continue", "default", "delete", "using",
  "namespace", "template", "typename", "inline", "constexpr", "mutable", "override", "virtual", "volatile", "transient", "instanceof"]);

/** identifiers code reads: names not reached through another object, with `this` and `self` members included. */
export function referencedNames(code: string, owner?: string): Set<string> {
  const names = new Set<string>();
  // a member reached through the class's own name, as a static call is, counts as the class's.
  const own = owner ? new RegExp(`\\b(?:this|self|${owner})\\s*(?:\\.|->|::)\\s*$`) : /\b(?:this|self)\s*(?:\.|->|::)\s*$/;
  for (const match of code.matchAll(/[A-Za-z_$][\w$]*/g)) {
    const before = code.slice(Math.max(0, match.index - 40), match.index);
    if (/(?:\.|->|::)\s*$/.test(before) && !own.test(before)) continue;
    if (/\d/.test(code[match.index - 1] ?? "")) continue;
    if (!KEYWORDS.has(match[0])) names.add(match[0]);
  }
  return names;
}

/** identifiers a statement declares or assigns. */
/** methods code calls through any object, which a method of the same name in the file may answer. */
export function calledNames(code: string): string[] {
  return [...code.matchAll(/(?:\.|->|::)\s*([A-Za-z_$][\w$]*)\s*\(/g)].map((match) => match[1]);
}

export function assignedNames(code: string, owner?: string): Set<string> {
  const names = new Set<string>();
  for (const match of code.matchAll(/(?:\+\+|--)\s*(?:(?:this|self)\s*(?:\.|->)\s*)?([A-Za-z_$][\w$]*)|([A-Za-z_$][\w$]*)\s*(?:\+\+|--)/g)) names.add(match[1] ?? match[2]);
  // a member set through `this`, `self` or the class's own name, as a static one is, counts as the class's.
  const through = owner ? `(?:this|self|${owner})` : "(?:this|self)";
  const assignment = new RegExp(String.raw`(?:^|[^\w$.>:])(?:${through}\s*(?:\.|->|::)\s*)?([A-Za-z_$][\w$]*)\s*(?:\[[^\]]*\]\s*)?(?::[^=;\n]*)?(?:<<|>>>?|\*\*|\/\/|[-+*/%&|^])?=(?!=)`, "g");
  for (const match of code.matchAll(assignment)) names.add(match[1]);
  // several targets at once: `self.drive, self.intake = Drive(), Intake()`.
  const targets = /^\s*\(?((?:(?:this|self)\s*\.\s*)?[A-Za-z_$][\w$]*(?:\s*,\s*(?:(?:this|self)\s*\.\s*)?[A-Za-z_$][\w$]*)+)\)?\s*=(?!=)/.exec(code);
  for (const target of targets?.[1].split(",") ?? []) names.add(target.trim().replace(/^(?:this|self)\s*\.\s*/, ""));
  const declared = /^\s*(?:(?:public|private|protected|static|final|const|mutable|inline|constexpr|volatile|transient)\s+)*(?!(?:return|throw|new|delete|else|case|yield)\b)[\w$:<>,.?[\]&*]+(?:\s*<[^;=]*>)?\s+[*&]*([A-Za-z_$][\w$]*)\s*(?:;|\{|\(|$)/.exec(code);
  if (declared) names.add(declared[1]);
  return names;
}

/** the methods a file defines, with their bodies, by short name. */
function methodBodies(source: string, language: SourceLanguage): Map<string, string> {
  const bodies = new Map<string, string>();
  for (const entry of findSourceDestinations(source, language, "autos")) {
    if (entry.kind !== "method") continue;
    const name = /([A-Za-z_$][\w$]*)\s*\(/.exec(entry.label)?.[1];
    // overloads share a name; a call may reach any of them.
    if (name) bodies.set(name, `${bodies.get(name) ?? ""}\n${sourceMask(source.slice(entry.bodyStart, entry.bodyEnd), language).code}`);
  }
  return bodies;
}

/**
 * The spots a block can go in its destination: between the constructor's
 * statements (after a leading super call or docstring, and before a trailing
 * `return`), and for Java autos the top and the end of the class body and a
 * method of its own. A spot is valid when it comes, in the order the code
 * runs, after every statement that declares or assigns a name the block
 * reads, or a name read by a method of the file the block calls. `source`
 * is the file with the block itself blanked out.
 */
export function blockSlots(source: string, language: SourceLanguage, options: SlotOptions = {}): BlockSlot[] {
  const doc = document(source, language);
  const ctor = constructorRegion(doc, source, language, options.className);
  if (!ctor) return [];
  const className = ctor.destination.className || options.className || "";
  const where = language === "python" ? "__init__" : "the constructor";
  const summary = (statement: Statement) => codeSummary(doc.source.slice(statement.start, statement.end));
  const text = (statement?: Statement) => statement ? squeeze(doc.code.slice(statement.start, statement.end)) : "";
  const original = (offset: number) => doc.offsets[offset];
  const last = ctor.statements.at(-1);
  const trailing = ctor.statements.length > ctor.lead && last && /^return\b/.test(doc.code.slice(last.start, last.end).trim()) ? last : undefined;
  const usable = ctor.statements.slice(0, ctor.statements.length - (trailing ? 1 : 0));
  const members = language === "java" && ctor.destination.declarationScope === "class"
    ? classMembers(doc, normalizedOffset(doc.offsets, ctor.destination.classBodyStart)!, normalizedOffset(doc.offsets, ctor.destination.classBodyEnd)!) : [];
  // instance fields are set in order before the constructor body runs; static members before any instance.
  const fields = members.filter((member) => {
    const code = doc.code.slice(member.start, member.end).trim();
    return code.endsWith(";") && !/\bstatic\b/.test(code.split("=")[0]) && !/^(?:class|interface|enum|record)\b/.test(code);
  });
  const ctorStart = ctor.lead ? afterLine(doc, ctor.statements[ctor.lead - 1].end)
    : language === "python" ? ctor.start : afterOpeningLine(doc.code, ctor.start, ctor.end);
  const lastEnd = usable.length > ctor.lead ? afterLine(doc, usable.at(-1)!.end) : ctorStart;
  // before a trailing return: its line when it stands alone there, else right before it.
  const returnLine = trailing ? doc.source.lastIndexOf("\n", trailing.start - 1) + 1 : 0;
  const endOffset = !trailing ? lastEnd : doc.source.slice(returnLine, trailing.start).trim() ? trailing.start : returnLine;
  // a Java constructor that starts with this(...) runs the constructor it names, after the fields and before its own statements.
  const leadCode = ctor.lead ? doc.code.slice(ctor.statements[ctor.lead - 1].start, ctor.statements[ctor.lead - 1].end).trim() : "";
  const delegated = language === "java" && /^(?:<[^<>]*>\s*)?this\s*\(/.test(leadCode)
    ? findSourceDestinations(source, language, "autos").filter((entry) => entry.kind === "constructor" && entry.className === ctor.destination.className
      && entry.bodyStart !== ctor.destination.bodyStart).map((entry) => sourceMask(source.slice(entry.bodyStart, entry.bodyEnd), language).code).join("\n") : "";
  const shift = delegated ? 1 : 0;
  const slots: Array<BlockSlot & { position: number }> = [];
  for (let index = ctor.lead; index <= usable.length; index++) {
    const previous = index > ctor.lead ? usable[index - 1] : undefined;
    const next = usable[index] ?? trailing;
    const end = index === usable.length;
    const label = end ? `End of ${where}${previous ? `, after ${summary(previous)}` : ""}`
      : !previous ? `Start of ${where}, before ${summary(next!)}` : `In ${where}, after ${summary(previous)}`;
    slots.push({ anchor: { region: "constructor", className, after: text(previous), before: end ? "" : text(next) }, label,
      offset: original(end ? endOffset : previous ? afterLine(doc, previous.end) : ctorStart), indent: ctor.indent,
      position: fields.length + shift + index - ctor.lead,
      gap: { start: original(previous?.end ?? (ctor.lead ? ctor.statements[ctor.lead - 1].end : ctor.start)),
        end: original(end ? trailing?.start ?? ctor.end : next!.start) } });
  }
  if (options.members && language === "java" && ctor.destination.declarationScope === "class") {
    const classStart = normalizedOffset(doc.offsets, ctor.destination.classBodyStart)!, classEnd = normalizedOffset(doc.offsets, ctor.destination.classBodyEnd)!;
    const indent = ctor.destination.declarationIndent;
    const closing = doc.source.lastIndexOf("\n", classEnd - 1) + 1;
    const endAt = doc.source.slice(closing, classEnd).trim() ? classEnd : closing;
    // fields go only where a later write finds them again: directly in a top-level class (`braceDestinations`).
    if (findSourceDestinations(source, language, "autos").some((entry) => entry.kind === "class" && entry.className === ctor.destination.className)) {
      slots.unshift({ anchor: { region: "class", className, after: "", before: text(members[0]) }, label: "As fields at the top of the class",
        offset: original(afterOpeningLine(doc.code, classStart, classEnd)), indent, position: 0,
        gap: { start: original(classStart), end: original(members[0]?.start ?? classEnd) } });
      slots.push({ anchor: { region: "class", className, after: text(members.at(-1)), before: "" }, label: "As fields at the end of the class",
        offset: original(endAt), indent, position: fields.length, gap: { start: original(members.at(-1)?.end ?? classStart), end: original(classEnd) } });
    }
    if (options.method) {
      slots.push({ anchor: { region: "method", className, method: options.method },
        label: `A new method, ${options.method}(), called at the end of ${where}`, offset: original(endAt), indent,
        call: { offset: original(endOffset), indent: ctor.indent }, position: fields.length + shift + usable.length - ctor.lead,
        gap: { start: original(classEnd), end: original(classEnd) } });
    }
  }
  const statementCode = (statement: Statement) => doc.code.slice(statement.start, statement.end).trim();
  const order = [...fields.map(statementCode), ...delegated ? [delegated] : [], ...usable.slice(ctor.lead).map(statementCode)];
  const bodies = methodBodies(source, language);
  const split = (code: string) => code.split(language === "python" ? /\n/ : /;/);
  // a statement sets what it assigns, and what the methods of the file it calls assign, followed through every call.
  const sets = (code: string, seen = new Set<string>()): Set<string> => {
    const names = new Set<string>();
    for (const part of split(code)) for (const name of assignedNames(part, className || undefined)) names.add(name);
    for (const name of referencedNames(code, className || undefined)) {
      const body = bodies.get(name);
      if (body === undefined || seen.has(name)) continue;
      seen.add(name);
      for (const set of sets(body, seen)) names.add(set);
    }
    return names;
  };
  const setAt = new Map<string, number>();
  order.forEach((code, index) => {
    for (const name of sets(code)) setAt.set(name, index);
  });
  const configures = (code: string, seen = new Set<string>()): boolean => {
    if (options.configured!.creates.test(code)) return true;
    for (const name of referencedNames(code, className || undefined)) {
      const body = bodies.get(name);
      if (body === undefined || seen.has(name)) continue;
      seen.add(name);
      if (configures(body, seen)) return true;
    }
    return false;
  };
  const configuredAt = options.configured ? order.reduce((at, code, index) => configures(code) ? index : at, -1) : -1;
  // locals the constructor declares, which a field or a method of its own can't see.
  const fieldNames = new Set(fields.flatMap((field) => [...assignedNames(doc.code.slice(field.start, field.end).trim())]));
  const locals = new Set(usable.slice(ctor.lead).flatMap((statement) => {
    const code = doc.code.slice(statement.start, statement.end).trim();
    const local = language === "python" ? /^([A-Za-z_]\w*)\s*(?::[^=\n]+)?=(?!=)/.exec(code)
      : /^(?:(?:final|const|auto)\s+)*(?!(?:return|throw|new|delete|else|case|yield|this|super)\b)[\w$:<>,.?[\]&*]+\s+[*&]*([A-Za-z_$][\w$]*)\s*(?:=(?!=)|;|\{)/.exec(code);
    return local && !fieldNames.has(local[1]) ? [local[1]] : [];
  }));
  const reads = new Map<string, string | undefined>();
  // a method reached through another object is followed into its body only; its name is no read of the class's.
  const followed = new Set<string>();
  const follow = (name: string, via: string | undefined) => {
    const body = bodies.get(name);
    if (body === undefined || followed.has(name)) return;
    followed.add(name);
    visit(referencedNames(body, className || undefined), via ?? name);
    for (const call of calledNames(body)) follow(call, via ?? name);
  };
  const visit = (names: Iterable<string>, via: string | undefined) => {
    for (const name of names) {
      if (reads.has(name)) continue;
      reads.set(name, via);
      follow(name, via);
    }
  };
  visit(options.uses ?? [], undefined);
  for (const call of options.calls ?? []) follow(call, undefined);
  return slots.map(({ position, ...slot }) => {
    if (options.membersOnly && slot.anchor.region !== "class") return { ...slot, invalid: options.membersOnly };
    const hidden = slot.anchor.region !== "constructor" && (options.uses ?? []).find((name) => locals.has(name));
    if (hidden) return { ...slot, invalid: `Can't go here: Tempo uses ${hidden}, which only the constructor can see` };
    if (position <= configuredAt) return { ...slot, invalid: options.configured!.reason };
    const late = [...reads].find(([name]) => (setAt.get(name) ?? -1) >= position);
    if (!late) return slot;
    const [name, via] = late;
    return { ...slot, invalid: via ? `Can't go here: Tempo reads ${via}(), and ${name} isn't created yet`
      : `Can't go here: Tempo uses ${name}, and it isn't created yet` };
  });
}

/** The slot an anchor names among `slots`: the same region, then the code on both sides, else on either side. */
export function slotOf(slots: readonly BlockSlot[], anchor: BlockAnchor): BlockSlot | null {
  const same = slots.filter((slot) => slot.anchor.region === anchor.region && (slot.anchor.className ?? "") === (anchor.className ?? "")
    && (slot.anchor.method ?? "") === (anchor.method ?? ""));
  if (anchor.region === "method") return same[0] ?? null;
  return same.find((slot) => slot.anchor.after === anchor.after && slot.anchor.before === anchor.before)
    ?? same.find((slot) => anchor.after !== undefined && slot.anchor.after === anchor.after)
    ?? same.find((slot) => anchor.before !== undefined && slot.anchor.before === anchor.before) ?? null;
}

/** Whether two anchors name the same spot. */
export function sameSpot(a: BlockAnchor | undefined, b: BlockAnchor | undefined): boolean {
  if (!a || !b) return !a && !b;
  if (a.region !== b.region || (a.className ?? "") !== (b.className ?? "") || (a.method ?? "") !== (b.method ?? "")) return false;
  return a.region === "method" || a.region === "imports" || a.region === "file" || a.after === b.after && a.before === b.before;
}

/**
 * Where a block at `start`..`end` of a file sits: between the code on each
 * side of it in the constructor or the class body, in a method, or elsewhere
 * in the file. `blanked` is the file with the block blanked out.
 */
export function anchorAt(blanked: string, language: SourceLanguage, start: number, end: number, options: SlotOptions = {}): BlockAnchor {
  const slots = blockSlots(blanked, language, { className: options.className, members: language === "java" });
  const inside = slots.find((slot) => slot.anchor.region !== "method" && slot.gap.start <= start && end <= slot.gap.end);
  if (inside) return inside.anchor;
  const method = findSourceDestinations(blanked, language, "autos").find((entry) => entry.kind === "method"
    && entry.bodyStart <= start && end <= entry.bodyEnd);
  const name = method && /([A-Za-z_$][\w$]*)\s*\(/.exec(method.label)?.[1];
  if (method && name) return { region: "method", className: method.className || options.className, method: name };
  const doc = document(blanked, language);
  const destination = constructorRegion(doc, blanked, language, options.className)?.destination;
  if (destination && destination.declarationScope === "class" && destination.classBodyStart <= start && end <= destination.classBodyEnd) {
    const members = classMembers(doc, normalizedOffset(doc.offsets, destination.classBodyStart)!, normalizedOffset(doc.offsets, destination.classBodyEnd)!);
    const at = normalizedOffset(doc.offsets, start) ?? 0;
    const previous = members.filter((member) => member.end <= at).at(-1);
    const next = members.find((member) => member.start >= at);
    return { region: "class", className: destination.className, after: previous ? squeeze(doc.code.slice(previous.start, previous.end)) : "",
      before: next ? squeeze(doc.code.slice(next.start, next.end)) : "" };
  }
  return { region: "file" };
}

/**
 * Inserts `text` at `offset`, each line taking `indent`. A spot in the middle
 * of a line gets lines of its own, and the code after it moves to the next
 * line. Returns the new source and the inserted range.
 */
export function insertAtSlot(source: string, language: SourceLanguage, offset: number, indent: string, text: string): { contents: string; start: number; end: number } {
  if (!sourceBoundaryCheck(source, language)(offset)) throw new Error("That spot is inside a string or comment. Choose another spot.");
  const newline = source.match(/\r\n|\n|\r/)?.[0] ?? "\n";
  const lines = text.split(/\r\n|\n|\r/);
  if (lines.at(-1) === "") lines.pop();
  const body = lines.map((line) => (line ? indent + line : "") + newline).join("");
  const begin = Math.max(source.lastIndexOf("\n", offset - 1), source.lastIndexOf("\r", offset - 1)) + 1;
  if (/^[\t ]*$/.test(source.slice(begin, offset))) {
    const lead = begin === source.length && begin > 0 && !/[\r\n]$/.test(source) ? newline : "";
    return { contents: source.slice(0, begin) + lead + body + source.slice(begin), start: begin + lead.length, end: begin + lead.length + body.length };
  }
  const rest = source.slice(offset);
  const restIndent = /^[\t ]*/.exec(rest)![0];
  const following = /^\s*[}\]]/.test(rest) ? lineIndent(source, offset) : indent;
  const tail = /^[\t ]*(?:\r\n|\n|\r|$)/.test(rest) ? "" : following;
  // the line left before the spot keeps no trailing whitespace.
  const head = source.slice(0, offset).replace(/[\t ]+$/, "");
  const contents = head + newline + body + tail + rest.slice(tail ? restIndent.length : 0);
  return { contents, start: head.length + newline.length, end: head.length + newline.length + body.length };
}
