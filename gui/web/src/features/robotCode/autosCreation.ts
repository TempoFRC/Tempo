// The line robot code adds to create the autos Tempo writes as a whole file.
// Each Setlist and named Composer registers in the auto chooser when it is
// made, and in that file they are made in the class's constructor (C++: its
// `create`), which only robot code calls. Autos added as a block to a team
// class are made where that class is, and need no such line.
import type { Lang } from "../../planner/types";
import { sourceMask } from "../../code/existing";
import { useBindingsStore } from "../bindings/bindingsStore";
import type { RobotCodeFile } from "./projectFiles";
import { INCLUDE_NOTE } from "./configureCall";
import { includePath } from "./where";

export interface AutosCreation {
  /** the class the autos file declares, as robot code outside the file names it. */
  className: string;
  /** what its constructor (C++: `create`) takes, in order. */
  parameters: string[];
  /** the lines robot code adds: the import or include, then the line that creates the class. */
  text: string;
}

/** Where robot code creates the autos class: its file, the 1-based line, and how many arguments it passes. */
export interface FoundCreation {
  path: string;
  file: string;
  line: number;
  arguments: number;
}

/** The text between the bracket at `open` of masked `code` and the one that closes it, split at its top-level commas. */
function argumentsAt(code: string, open: number): string[] | null {
  let depth = 0;
  const parts: string[] = [];
  let start = open + 1;
  for (let offset = open; offset < code.length; offset++) {
    const char = code[offset];
    if ("([{<".includes(char)) depth++;
    else if (")]}>".includes(char) && !(char === ">" && code[offset - 1] === "-")) {
      if (--depth === 0) {
        parts.push(code.slice(start, offset));
        return parts.length === 1 && !parts[0].trim() ? [] : parts.map((part) => part.trim());
      }
    } else if (char === "," && depth === 1) {
      parts.push(code.slice(start, offset));
      start = offset + 1;
    }
  }
  return null;
}

const escaped = (name: string) => name.replace(/[$]/g, "\\$&");

/** The parameters of the autos class's constructor (C++: `create`) in the generated file `text`. */
function parameters(text: string, lang: Lang, className: string): string[] | null {
  const code = sourceMask(text, lang).code;
  const head = { java: new RegExp(`\\bpublic\\s+${escaped(className)}\\s*\\(`), python: /\bdef\s+__init__\s*\(/, cpp: /\bstatic\s+auto\s+create\s*\(/ }[lang].exec(code);
  if (!head) return null;
  const found = argumentsAt(code, head.index + head[0].length - 1);
  return found && (lang === "python" ? found.slice(1) : found);
}

/** What robot code passes for a parameter: a Java method of the team's that a supplier stands for is passed as a method reference. */
function argument(parameter: string, lang: Lang): string {
  const name = /([A-Za-z_$][\w$]*)\s*$/.exec(parameter)?.[1] ?? parameter;
  if (lang !== "java" || !/^java\.util\.function\.(?:Supplier<|BooleanSupplier\b)/.test(parameter)) return name;
  const { commands, sensors } = useBindingsStore.getState().bindings;
  const bindings = [...commands, ...sensors];
  // a field of that name is passed as it is; a parameter renamed past such a field ends in Supplier and a number.
  if (bindings.some((binding) => binding.codeRefs.java === name)) return name;
  const method = [name, name.replace(/Supplier\d*$/, "")].find((candidate) => bindings.some((binding) => binding.codeRefs.java === `${candidate}()`));
  return method ? `this::${method}` : name;
}

/**
 * The line that creates the autos class of the whole file `file` generates,
 * with the import or include it needs, or null when the autos are not a whole
 * file. The arguments are the commands and sensors the constructor takes,
 * named as Library names them. Java creates it in a constructor after
 * Tempo.configure(...) runs; C++ keeps it in a member, since a Setlist leaves
 * the chooser when it is destroyed.
 */
export function autosCreation(file: RobotCodeFile | undefined, lang: Lang): AutosCreation | null {
  if (!file?.ready || file.id !== "autos" || !file.wholeFile || !file.destination.className) return null;
  const { className, packageName, path } = file.destination;
  const taken = parameters(file.text, lang, className);
  if (!taken) return null;
  const values = taken.map((parameter) => argument(parameter, lang));
  const args = values.join(", ");
  if (lang === "java") {
    const imports = packageName ? `import ${packageName}.${className};\n\n` : "";
    let local = "paths";
    for (let n = 2; values.includes(local); n++) local = `paths${n}`;
    return { className, parameters: taken, text: `${imports}${className} ${local} = new ${className}(${args});\n` };
  }
  if (lang === "python") {
    const module = path.replace(/\.py$/, "").split("/").join(".");
    return { className, parameters: taken, text: `from ${module} import ${className}\n\nself.paths = ${className}(${args})\n` };
  }
  const qualified = [...(packageName ?? "").split(".").filter(Boolean), className].join("::");
  const create = `${qualified}::create(${args})`;
  const note = file.destination.beside ? `// ${INCLUDE_NOTE}\n` : "";
  return { className, parameters: taken, text: `${note}#include "${includePath(file.destination)}"\n\ndecltype(${create}) m_autos = ${create};\n` };
}

/** Each place `source` creates the autos class `className`, with its 1-based line and how many arguments it passes. */
export function creationsIn(source: string, lang: Lang, className: string): { line: number; arguments: number }[] {
  const text = source.replace(/\r\n?/g, "\n");
  const code = sourceMask(text, lang).code;
  const name = escaped(className);
  const pattern = {
    java: new RegExp(`\\bnew\\s+(?:[\\w$]+\\s*\\.\\s*)*${name}\\s*\\(`, "g"),
    python: new RegExp(`(?<![\\w.]|\\bclass\\s+|\\bdef\\s+)(?:[A-Za-z_]\\w*\\s*\\.\\s*)*${name}\\s*\\(`, "g"),
    cpp: new RegExp(`(?<![\\w:])(?:[A-Za-z_]\\w*\\s*::\\s*)*${name}\\s*::\\s*create\\s*\\(`, "g"),
  }[lang];
  const found: { line: number; arguments: number }[] = [];
  for (const match of code.matchAll(pattern)) {
    // C++ names the type of the member through decltype(...) before the call that sets it.
    if (lang === "cpp" && /\bdecltype\s*\(\s*$/.test(code.slice(0, match.index))) continue;
    const args = argumentsAt(code, match.index + match[0].length - 1);
    if (args) found.push({ line: text.slice(0, match.index).split("\n").length, arguments: args.length });
  }
  return found;
}
