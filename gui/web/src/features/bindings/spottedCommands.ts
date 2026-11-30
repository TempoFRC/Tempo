// Commands spotted in Tempo's own code: members of the autos class that are
// commands (a Java `Command` field or no-argument method, a C++ `CommandPtr`
// factory, a Python module-level command function or variable) and that
// Tempo's autos block uses. Each says whether its declaration carries
// `@TempoCommand`, and Java ones can be marked: the only edit Tempo makes
// outside its own blocks.
import { sourceMask } from "../../code/existing";
import type { Lang } from "../../planner/types";
import { adoptPlainSourceEdit, inspectPlainSource, type PlainSlice } from "../sync/plainSource";
import type { DiscoveredBinding } from "./codeDiscovery";

export interface CommandMember {
  name: string;
  /** a method: generated code calls `name()` (Java, Python); a C++ factory is named without parentheses. */
  call: boolean;
  /** the declaration's 1-based line. */
  line: number;
  /** the declaration's first character, after any leading whitespace: where a mark goes. */
  offset: number;
  marked: boolean;
}

export interface SpottedCommand extends CommandMember {
  /** the 1-based line in the file of the first use inside Tempo's block. */
  usedLine: number;
}

const JAVA_MEMBER = /\b(?:[A-Za-z_$][\w$]*\.)*Command[ \t]+([A-Za-z_$][\w$]*)\s*(=|;|\(\s*\))/g;
const CPP_MEMBER = /\b(?:frc2::)?CommandPtr[ \t]+(?:[A-Za-z_]\w*::)?([A-Za-z_]\w*)\s*\(\s*\)/g;
const PY_FUNCTION = /^def[ \t]+([A-Za-z_]\w*)[ \t]*\([ \t]*\)[ \t]*->[ \t]*[\w.]*Command[ \t]*:/gm;
const PY_VARIABLE = /^([A-Za-z_]\w*)[ \t]*:[ \t]*[\w.]*Command\b[^=\n]*=/gm;

const lineAt = (text: string, offset: number) => text.slice(0, offset).split("\n").length;

/**
 * where the statement holding `offset` starts: after the previous `;`, `{`
 * or `}` outside parentheses (an annotation's `({"a"})` stays in), past
 * whitespace.
 */
function statementStart(code: string, offset: number): number {
  let at = offset, depth = 0;
  for (; at > 0; at--) {
    const c = code[at - 1];
    if (c === ")" || c === "]") depth++;
    else if (c === "(" || c === "[") depth--;
    else if (depth <= 0 && ";{}".includes(c)) break;
  }
  while (at < offset && /\s/.test(code[at])) at++;
  return at;
}

/** brace depth at `offset` in masked code. */
const depthAt = (code: string, offset: number) => {
  let depth = 0;
  for (let i = 0; i < offset; i++) { if (code[i] === "{") depth++; else if (code[i] === "}") depth--; }
  return depth;
};

/** The command members a source file declares, with offsets into `source` as given. */
export function commandMembers(source: string, lang: Lang): CommandMember[] {
  const code = sourceMask(source, lang).code;
  const found: CommandMember[] = [];
  if (lang === "java") {
    for (const match of code.matchAll(JAVA_MEMBER)) {
      // a member of the file's top-level class sits at brace depth 1; deeper ones are locals.
      if (depthAt(code, match.index) !== 1) continue;
      const start = statementStart(code, match.index);
      const head = code.slice(start, match.index);
      // only annotations and modifiers come before the type; anything else makes this part of an expression.
      if (/[=(]/.test(head.replace(/@[\w$.]+(?:\s*\((?:[^()]|\([^()]*\))*\))?/g, ""))) continue;
      found.push({ name: match[1], call: match[2] !== "=" && match[2] !== ";", line: lineAt(code, start), offset: start,
        marked: /@(?:com\.tempo\.)?TempoCommand\b/.test(head) });
    }
  } else if (lang === "cpp") {
    for (const match of code.matchAll(CPP_MEMBER)) {
      const start = statementStart(code, match.index);
      found.push({ name: match[1], call: false, line: lineAt(code, start), offset: start, marked: /\bTEMPO_COMMAND\b/.test(code.slice(start, match.index)) });
    }
  } else {
    for (const pattern of [PY_FUNCTION, PY_VARIABLE]) {
      for (const match of code.matchAll(pattern)) {
        found.push({ name: match[1], call: pattern === PY_FUNCTION, line: lineAt(code, match.index), offset: match.index, marked: false });
      }
    }
  }
  const unique = new Map<string, CommandMember>();
  for (const member of found) if (!unique.has(member.name)) unique.set(member.name, member);
  return [...unique.values()];
}

/** `[start, end)` offsets of Tempo's autos block in `source`, or null when it can't be found. */
export function autosBlock(source: string, lang: Lang, slices: readonly PlainSlice[]): { start: number; end: number } | null {
  const find = (tracked: readonly PlainSlice[]) => inspectPlainSource(source, lang, tracked).find((region) => region.id === "autos");
  try {
    const block = find(slices);
    return block ? { start: block.start, end: block.end } : null;
  } catch { /* an edited block is found between its unchanged neighbors. */ }
  try {
    const edit = adoptPlainSourceEdit(source, lang, slices, "autos");
    const block = edit ? find(edit.slices) : undefined;
    return block ? { start: block.start, end: block.end } : null;
  } catch { return null; }
}

/** The command members of `source` declared outside Tempo's block and used inside it. */
export function spotCommands(source: string, lang: Lang, block: { start: number; end: number }): SpottedCommand[] {
  // the block's offsets are into the file as read, line ends and all.
  const code = sourceMask(source, lang).code;
  const body = code.slice(block.start, block.end);
  return commandMembers(source, lang).flatMap((member) => {
    if (member.offset >= block.start && member.offset < block.end) return [];
    const name = member.name.replace(/[$]/g, "\\$");
    const use = member.call || lang === "cpp" ? new RegExp(`(?<![\\w$.])${name}\\s*\\(\\s*\\)`) : new RegExp(`(?<![\\w$.])${name}(?![\\w$]|\\s*\\()`);
    const at = use.exec(body);
    return at ? [{ ...member, usedLine: lineAt(code, block.start + at.index) }] : [];
  });
}

/** the reference generated code uses for a spotted command, as Library stores code names. */
export const spottedReference = (entry: Pick<CommandMember, "name" | "call">) => entry.call ? `${entry.name}()` : entry.name;

export interface ProjectFinds {
  found: readonly DiscoveredBinding[];
  spotted: readonly SpottedCommand[];
  spottedFile: string;
}

/** The commands Tempo's autos use that no marked entry names, as found entries (`spotted: true`). */
export function spottedBindings(finds: ProjectFinds): DiscoveredBinding[] {
  const listed = new Set(finds.found.filter((entry) => entry.kind === "command").map((entry) => entry.call ? `${entry.name}()` : entry.name));
  return finds.spotted.filter((entry) => !listed.has(spottedReference(entry))).map((entry) => ({ kind: "command", name: entry.name,
    ...(entry.call ? { call: true } : {}), where: finds.spottedFile, file: finds.spottedFile, line: entry.line, spotted: true }));
}

/**
 * Java source with `@TempoCommand` put before a command member's declaration,
 * and `import com.tempo.TempoCommand;` added before the file's first import
 * outside `tempoImports` (Tempo's own import block, which a later write may
 * replace) when the file does not import it by name. A file that imports
 * another TempoCommand gets the qualified `@com.tempo.TempoCommand`, since
 * Java refuses two imports of one simple name. Throws when the member is
 * gone or already marked.
 */
export function markJavaCommand(source: string, name: string, tempoImports?: { start: number; end: number }): string {
  const newline = source.includes("\r\n") ? "\r\n" : "\n";
  const text = source.replace(/\r\n?/g, "\n");
  const member = commandMembers(text, "java").find((entry) => entry.name === name);
  if (!member) throw new Error(`${name} is no longer a command in this file.`);
  if (member.marked) throw new Error(`${name} is already marked @TempoCommand.`);
  const other = /^[ \t]*import[ \t]+(?!com\.tempo\.TempoCommand\b)[\w$.]+\.TempoCommand[ \t]*;/m.test(sourceMask(text, "java").code);
  let next = `${text.slice(0, member.offset)}${other ? "@com.tempo.TempoCommand" : "@TempoCommand"} ${text.slice(member.offset)}`;
  const code = sourceMask(next, "java").code;
  if (!other && !/^[ \t]*import[ \t]+com\.tempo\.TempoCommand[ \t]*;/m.test(code)) {
    // the mark sits after Tempo's imports, so offsets before it are unchanged.
    const inside = (offset: number) => !!tempoImports && offset >= tempoImports.start && offset < tempoImports.end;
    const imports = [...code.matchAll(/^[ \t]*import[ \t]/gm)];
    const firstImport = imports.find((match) => !inside(match.index)) ?? imports.at(-1);
    const afterTempo = !!firstImport && inside(firstImport.index);
    const packageLine = /^[ \t]*package[ \t][^;]*;[ \t]*\n/m.exec(code);
    const at = afterTempo ? tempoImports!.end : firstImport ? firstImport.index : packageLine ? packageLine.index + packageLine[0].length : 0;
    const line = "import com.tempo.TempoCommand;\n";
    next = `${next.slice(0, at)}${firstImport ? line : `\n${line}`}${next.slice(at)}`;
  }
  return newline === "\n" ? next : next.replace(/\n/g, newline);
}
