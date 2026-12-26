// A write into a setup file that already holds the config: the config
// statement is replaced with its edited text, and the imports it newly needs
// are added. Every other byte of the file stays as the team has it.
import type { Lang } from "../../planner/types";
import type { WpilibYear } from "../../code/wpilibNames";
import { sourceMask } from "../../code/existing";
import { configStatement, withStatement } from "../robot/code/chainSyntax";
import { respellForYear } from "../robot/code/yearSpelling";
import { defaultImportLine } from "../sync/importPlacement";
import { identifiers } from "../sync/sourceImports";

const IMPORT_LINE: Record<Lang, RegExp> = {
  java: /^[\t ]*import\s+(?:static\s+)?[\w.$*]+\s*;[\t ]*$/gm,
  python: /^(?:from[\t ]+[\w.]+[\t ]+import[\t ]+(?:\([^)]*\)|[^\r\n]+)|import[\t ]+[^\r\n]+)/gm,
  cpp: /^[\t ]*#[\t ]*include[\t ]*[<"][^>"\r\n]+[>"][^\r\n]*$/gm,
};

/** the import statements of `text`, by offsets, outside comments and strings. */
export function importStatements(text: string, lang: Lang): { start: number; end: number; text: string }[] {
  const masked = sourceMask(text, lang).code;
  const scanned = lang === "cpp" ? text : masked;
  return [...scanned.matchAll(IMPORT_LINE[lang])].filter((match) => lang !== "cpp" || masked[match.index + match[0].indexOf("#")] === "#")
    .map((match) => ({ start: match.index, end: match.index + match[0].length, text: text.slice(match.index, match.index + match[0].length) }));
}

const pythonNames = (statement: string) => statement.replace(/^from[\t ]+[\w.]+[\t ]+import[\t ]+/, "").replace(/[()]/g, "").split(",")
  .map((name) => name.trim()).filter(Boolean);

/** The names an import statement brings in: a Java class or member, Python's bound names, or the words of a C++ include's path. */
export function importedNames(statement: string, lang: Lang): string[] {
  if (lang === "java") return [/([\w$*]+)\s*;/.exec(statement)?.[1] ?? ""];
  if (lang === "python") return /^from\b/.test(statement) ? pythonNames(statement).map((name) => name.split(/\s+as\s+/).at(-1)!) : statement.replace(/^import[\t ]+/, "").split(",").map((name) => name.trim().split(/\s+as\s+/).at(-1)!.split(".")[0]);
  return (/[<"]([^>"]+)[>"]/.exec(statement)?.[1] ?? "").split("/").map((part) => part.replace(/\.[^.]*$/, ""));
}

/** Whether code the save adds names something this import brings in. */
export function usedBy(statement: string, inserted: string, lang: Lang): boolean {
  const names = new Set(identifiers(inserted, lang).map((identifier) => lang === "cpp" ? identifier.name.toLowerCase() : identifier.name));
  if (lang === "cpp") for (const match of sourceMask(inserted, "cpp").code.matchAll(/[A-Za-z_]\w*/g)) names.add(match[0].toLowerCase());
  return importedNames(statement, lang).some((name) => names.has(lang === "cpp" ? name.toLowerCase() : name));
}

/** The lines of generated `imports` that `source` does not already bring in. */
export function missingImports(source: string, lang: Lang, imports: string): string[] {
  const have = importStatements(source, lang);
  const wanted = importStatements(imports, lang);
  if (lang === "java") {
    const parts = (line: string) => /import\s+(static\s+)?([\w.$*]+)/.exec(line)!;
    const held = have.map((entry) => parts(entry.text));
    return wanted.filter((entry) => {
      const [, isStatic, path] = parts(entry.text);
      const owner = `${path.slice(0, path.lastIndexOf("."))}.*`;
      return !held.some(([, otherStatic, other]) => !!otherStatic === !!isStatic && (other === path || other === owner));
    }).map((entry) => entry.text.trim());
  }
  if (lang === "cpp") {
    const held = new Set(have.map((entry) => entry.text.replace(/\s+/g, "")));
    return wanted.filter((entry) => !held.has(entry.text.replace(/\s+/g, ""))).map((entry) => entry.text.trim());
  }
  return wanted.flatMap((entry) => {
    const from = /^from[\t ]+([\w.]+)/.exec(entry.text)?.[1];
    if (!from) return have.some((other) => other.text.trim() === entry.text.trim()) ? [] : [entry.text.trim()];
    const bound = new Set(have.filter((other) => other.text.startsWith(`from ${from} `)).flatMap((other) => pythonNames(other.text)));
    if (bound.has("*")) return [];
    const names = pythonNames(entry.text), missing = names.filter((name) => !bound.has(name));
    if (!missing.length) return [];
    if (missing.length === names.length) return [entry.text.trim()];
    return [entry.text.includes("(") ? `from ${from} import (\n    ${missing.join(",\n    ")})` : `from ${from} import ${missing.join(", ")}`];
  });
}

/**
 * The C++ preprocessor conditionals of a file as offset ranges, without an
 * include guard around the whole file, which every include sits inside.
 */
function conditionals(source: string): { start: number; end: number }[] {
  const code = sourceMask(source, "cpp").code;
  const directives = [...code.matchAll(/^[\t ]*#[\t ]*(ifndef|ifdef|if|endif|define)\b[\t ]*(\w*)/gm)];
  const ranges: { start: number; end: number }[] = [], open: number[] = [];
  for (const match of directives) {
    if (match[1] === "endif") { const start = open.pop(); if (start !== undefined) ranges.push({ start, end: match.index }); }
    else if (match[1] !== "define") open.push(match.index);
  }
  for (const start of open) ranges.push({ start, end: source.length });
  const first = directives[0], second = directives[1], last = directives.at(-1);
  const guarded = first?.[1] === "ifndef" && second?.[1] === "define" && second[2] === first[2] && last?.[1] === "endif" && !code.slice(0, first.index).trim();
  return guarded ? ranges.filter((range) => range.start !== first.index) : ranges;
}

/** Whether `offset` of a C++ file is inside a preprocessor conditional. */
export function inConditional(source: string, offset: number): boolean {
  return conditionals(source).some((range) => offset > range.start && offset <= range.end);
}

/**
 * `source` with `lines` added where they apply to the config: after the last
 * import above it that no conditional or indented block holds, or where a
 * first import goes.
 */
function withImports(source: string, lang: Lang, lines: readonly string[]): string {
  if (!lines.length) return source;
  const newline = source.match(/\r\n|\n|\r/)?.[0] ?? "\n";
  const limit = configStatement(source, lang)?.start ?? source.length;
  const held = lang === "cpp" ? conditionals(source) : [];
  const open = (offset: number) => held.some((range) => offset > range.start && offset <= range.end);
  const last = importStatements(source, lang).filter((entry) => entry.start < limit && !open(entry.start) && !(lang === "python" && /^[\t ]/.test(entry.text))).at(-1);
  if (last) return `${source.slice(0, last.end)}${newline}${lines.join(newline)}${source.slice(last.end)}`;
  const at = defaultImportLine(source, lang);
  const breaks = [...source.matchAll(/\r\n|\n|\r/g)].map((match) => match.index + match[0].length);
  let offset = at === 0 ? 0 : breaks[at - 1] ?? source.length;
  const around = held.filter((range) => offset > range.start && offset <= range.end).sort((a, b) => a.start - b.start)[0];
  if (around) offset = around.start;
  return `${source.slice(0, offset)}${lines.join(newline)}${newline}${source.slice(offset)}`;
}

/** `source` with the lines of generated `imports` it lacks, only those that `inserted`, the code a save adds, needs; null `inserted` is generated whole. */
export function withMissingImports(source: string, lang: Lang, imports: string, inserted: string | null): string {
  const missing = missingImports(source, lang, imports);
  return withImports(source, lang, inserted === null ? missing : missing.filter((line) => usedBy(line, inserted, lang)));
}

/** The import statements of `held` to keep once Tempo's block goes: the team's, and Tempo's that the code left in `rest` names. */
export function importsStillNeeded(held: string, last: string, rest: string, lang: Lang): string[] {
  const compact = (text: string) => text.replace(/\s+/g, "");
  const tempos = new Set(importStatements(last, lang).map((entry) => compact(entry.text)));
  return importStatements(held, lang).filter((entry) => !tempos.has(compact(entry.text)) || usedBy(entry.text, rest, lang)).map((entry) => entry.text.trim());
}

/**
 * A team's file through a recorded change of year, with the imports its config
 * block relies on in the new spelling, wherever they sit. Imports only the
 * team's other code uses stay as they are.
 */
export function respellConfigImports(source: string, lang: Lang, year: WpilibYear, statement: string): string {
  const literals = lang === "cpp" && /\d_[A-Za-z]/.test(sourceMask(statement, "cpp").code);
  return importStatements(source, lang).reverse().reduce((out, entry) => {
    const named = lang === "python" ? sourceMask(entry.text, "python").code : entry.text;
    if (!usedBy(named, statement, lang) && !(literals && /<units\//.test(entry.text))) return out;
    return out.slice(0, entry.start) + respellForYear(entry.text, lang, year, new Set(), source) + out.slice(entry.end);
  }, source);
}

/** The import lines the team wrote into a block of Tempo's: what `held` brings in beyond `last`, what Tempo put there. */
export function teamBlockImports(held: string, last: string, lang: Lang): string[] {
  return missingImports(last, lang, held);
}

/**
 * The setup file with `statement` in the place of the config it holds. Its
 * imports take this year's spelling only for `respell`, a recorded change of
 * year. When `written`, the imports Tempo last
 * put there, still stand together they are replaced by `imports`; otherwise the
 * team has edited them, so each keeps its line and only what `inserted`, the
 * code this save adds, needs is added. Null `inserted` is a statement Tempo
 * generated whole. Null when the file holds no single config to edit.
 */
export function editedSetupFile(source: string, lang: Lang, year: WpilibYear, statement: string, imports: string, written: string | undefined, inserted: string | null, respell = false): string | null {
  const edited = withStatement(source, lang, statement);
  if (edited === null) return null;
  const newline = source.match(/\r\n|\n|\r/)?.[0] ?? "\n";
  const inYear = (text: string) => !respell ? text : importStatements(text, lang).reverse().reduce((out, entry) =>
    out.slice(0, entry.start) + respellForYear(entry.text, lang, year, new Set(), source) + out.slice(entry.end), text);
  if (written) {
    const block = written.replace(/\n/g, newline);
    const at = edited.indexOf(block);
    if (at >= 0 && edited.indexOf(block, at + 1) < 0) {
      // what the team imports itself elsewhere in the file stays there and isn't written twice.
      const before = inYear(edited.slice(0, at)), after = inYear(edited.slice(at + block.length));
      const needed = missingImports(before + after, lang, imports).join("\n");
      return before + needed.replace(/\n/g, newline) + after;
    }
  }
  const respelled = inYear(edited);
  // a Java import Tempo last wrote gives way to a new one of the config's that brings the same name from elsewhere,
  // as a gear's member does when the module changes, so the name has one meaning.
  const compact = (text: string) => text.replace(/\s+/g, "");
  const last = new Set(importStatements(inYear(written ?? ""), lang).map((entry) => compact(entry.text)));
  const wanted = importStatements(imports, lang);
  const replaces = (entry: { text: string }, other: { text: string }) => compact(entry.text) !== compact(other.text)
    && importedNames(entry.text, lang).some((name) => name !== "*" && importedNames(other.text, lang).includes(name));
  const stale = lang !== "java" ? [] : importStatements(respelled, lang).filter((entry) => last.has(compact(entry.text))
    && !wanted.some((other) => compact(other.text) === compact(entry.text)) && wanted.some((other) => replaces(other, entry)));
  const kept = stale.reverse().reduce((out, entry) => {
    const end = /^[\t ]*(?:\r\n|\r|\n)?/.exec(out.slice(entry.end))![0].length;
    return out.slice(0, entry.start) + out.slice(entry.end + end);
  }, respelled);
  const missing = missingImports(kept, lang, imports);
  const lines = inserted === null ? missing : missing.filter((line) => usedBy(line, inserted, lang) || stale.some((entry) => replaces({ text: line }, entry)));
  return withImports(kept, lang, lines);
}
