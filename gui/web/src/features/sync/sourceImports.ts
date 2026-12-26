import { sourceMask } from "../../code/existing";
import { inspectManagedSource, type ManagedSection, type SourceLanguage } from "./managedSource";
import { SOURCE_NAMES } from "../../code/codeName";

const TEMPO_TYPES: Readonly<Record<string, readonly string[]>> = {
  "com.tempo": [
    "Alliance", "Angles", "Arrival", "AvoidZone", "Bias", "CommandEffect", "CommandRegistry", "Composer", "Condition",
    "Control", "ControlContext", "CurveStyle", "Distances", "ExtensionRegistry", "Field",
    "FollowerGains", "GamePack", "GamePacks", "HeadingSupplier", "Junction", "KeepIn", "PathFollower", "PIDConstants", "PoseSupplier",
    "Rates", "Replanner", "ReplanSettings", "RobotExtension", "RouteHandle", "Speed", "Tempo", "TempoAuto",
    "TempoException", "Terrain", "TimedTrigger", "TrajectoryConstraints", "Zone",
  ],
  "com.tempo.config": [
    "BumperConfigs", "Corner", "LimitsConfigs", "MeasuredConfigs", "MecanumConfigs", "ModuleConfigs", "PlanningConfigs",
    "ReplanningConfigs", "RobotFootprint", "Sensitivity", "SwerveModules", "TankConfigs", "TankSideConfigs", "TempoConfig",
    "TerrainConfigs", "WheelTread",
  ],
};

const UNIT_MEMBERS = ["Amps", "Degrees", "DegreesPerSecond", "Kilograms", "Meters", "MetersPerSecond", "MetersPerSecondPerSecond", "Radians", "Seconds"];
type JavaImport = { name: string; path: string; isStatic: boolean; start: number; end: number };

function javaImports(source: string): JavaImport[] {
  const code = sourceMask(source, "java").code;
  return [...code.matchAll(/\bimport\s+(static\s+)?([\w$]+(?:\s*\.\s*(?:[\w$]+|\*))+)[\t ]*;/g)].map((match) => {
    const path = match[2].replace(/\s+/g, "");
    return { name: path.slice(path.lastIndexOf(".") + 1), path, isStatic: !!match[1], start: match.index, end: match.index + match[0].length };
  });
}

function generatedNames(imports: JavaImport[]): Map<string, string> {
  const names = new Map<string, string>();
  for (const declaration of imports) {
    if (declaration.name !== "*") continue;
    const owner = declaration.path.slice(0, -2);
    const members = declaration.isStatic && owner.endsWith(".units.Units") ? UNIT_MEMBERS : TEMPO_TYPES[owner] ?? [];
    for (const name of members) names.set(name, `${owner}.${name}`);
  }
  for (const declaration of imports) {
    if (declaration.name !== "*") names.set(declaration.name, declaration.path);
  }
  return names;
}

export function identifiers(source: string, language: SourceLanguage = "java"): Array<{ name: string; start: number; end: number }> {
  const code = sourceMask(source, language).code;
  return [...code.matchAll(/[A-Za-z_$][\w$]*/g)].flatMap((match) => {
    let previous = match.index - 1;
    while (previous >= 0 && /\s/.test(code[previous])) previous--;
    return code[previous] === "." || code[previous] === ":" && code[previous - 1] === ":" ? []
      : [{ name: match[0], start: match.index, end: match.index + match[0].length }];
  });
}

function qualify(source: string, collisions: Map<string, string>, language: SourceLanguage = "java"): string {
  let result = source;
  for (const identifier of identifiers(source, language).reverse()) {
    const replacement = collisions.get(identifier.name);
    if (replacement) result = result.slice(0, identifier.start) + replacement + result.slice(identifier.end);
  }
  return result;
}

/**
 * Existing explicit imports retain their meaning for handwritten source. A
 * Java import the file already makes is left out of the generated imports, as
 * is a single-type import of a name neither the blocks nor the file's own
 * code uses, which a formatter would remove.
 */
export function adaptSyncImports(source: string, language: SourceLanguage, sections: ManagedSection[]): ManagedSection[] {
  if (language === "python") return withPythonModuleNames(source, sections);
  if (language !== "java") return sections;
  const owned = inspectManagedSource(source, language).filter((region) => sections.some((section) => section.id === region.id));
  const outside = source.split(/\r\n|\n|\r/).map((line, index) =>
    owned.some((region) => index >= region.startLine && index <= region.endLine) ? "" : line).join("\n");
  const generatedImports = sections.filter((section) => section.id.endsWith("-imports")).flatMap((section) => javaImports(section.text));
  const names = generatedNames(generatedImports);
  const bodies = sections.filter((section) => !section.id.endsWith("-imports")).map((section) => section.text).join("\n");
  const usedNames = new Set(identifiers(bodies).map((identifier) => identifier.name));
  const collisions = new Map<string, string>();
  const existingImports = javaImports(outside);
  for (const declaration of existingImports) {
    if (declaration.name === "*") continue;
    const expected = names.get(declaration.name);
    if (expected && declaration.path !== expected) collisions.set(declaration.name, expected);
    else if (!expected && usedNames.has(declaration.name) && /^[A-Z]/.test(declaration.name)) {
      const code = sourceMask(bodies, "java").code;
      const escaped = declaration.name.replace(/\$/g, "\\$");
      if (new RegExp(`\\bnew\\s+${escaped}\\b|\\b${escaped}\\s*\\.`).test(code)) {
        throw new Error(`Import "${declaration.path}" conflicts with generated name "${declaration.name}". Rename or qualify that import before syncing.`);
      }
    }
  }
  // a type the file declares itself, nested or beside its class, hides an imported type of the same name.
  for (const name of declaredTypes(sourceMask(outside, "java").code)) {
    const expected = names.get(name);
    if (expected && usedNames.has(name)) collisions.set(name, expected);
  }
  const used = new Set([...usedNames, ...identifiers(outside).map((identifier) => identifier.name)]);
  const unused = (declaration: JavaImport) => declaration.name !== "*" && !used.has(declaration.name);
  if (!collisions.size && !generatedImports.some((declaration) => unused(declaration) || existingImports.some((existing) =>
    existing.path === declaration.path && existing.isStatic === declaration.isStatic))) return sections;
  return withQualifiedNames(sections, collisions, existingImports, unused);
}

/** the types a Java file declares itself, top-level and nested. */
function declaredTypes(code: string): string[] {
  return [...code.matchAll(/\b(?:class|interface|enum|record)\s+([A-Za-z_$][\w$]*)/g)].map((match) => match[1]);
}

/** words that stand before an expression in Java, never before a declared name. */
const JAVA_BEFORE_EXPRESSION = new Set(["return", "new", "throw", "throws", "case", "else", "instanceof", "assert", "yield", "extends", "implements",
  "permits", "import", "package", "goto", "break", "continue", "do"]);

/** how often masked Java code declares `name`: as a type, or as a field, a local or a parameter after its type. */
function javaDeclarations(code: string, name: string): number {
  const escaped = name.replace(/\$/g, "\\$");
  const declaration = new RegExp(String.raw`(?<![\w$.])([A-Za-z_$][\w$]*|[>\]])(?:\s*\[\s*\])*\s+${escaped}\s*(?:=(?!=)|;|,|\)|:(?!:)|\[)`, "g");
  return declaredTypes(code).filter((type) => type === name).length
    + [...code.matchAll(declaration)].filter((match) => !JAVA_BEFORE_EXPRESSION.has(match[1])).length;
}

/** the parameter names of each `def` and `lambda` in masked Python code; a default value or an annotation names none. */
function pythonParameters(code: string): string[] {
  const names: string[] = [];
  /** the top-level pieces of `code` from `from` to the first `stop` outside brackets. */
  const pieces = (from: number, stop: string) => {
    const found: string[] = [];
    let depth = 0, start = from;
    for (let offset = from; offset < code.length; offset++) {
      const char = code[offset];
      if ("([{".includes(char)) depth++;
      else if (depth > 0 && ")]}".includes(char)) depth--;
      else if (depth === 0 && (char === "," || stop.includes(char))) {
        found.push(code.slice(start, offset));
        if (char !== ",") break;
        start = offset + 1;
      }
    }
    return found;
  };
  const named = (piece: string) => /^\s*\*{0,2}\s*([A-Za-z_]\w*)/.exec(piece)?.[1];
  for (const match of code.matchAll(/\bdef[\t ]+\w+[\t ]*\(/g)) names.push(...pieces(match.index + match[0].length, ")").flatMap((piece) => named(piece) ?? []));
  for (const match of code.matchAll(/\blambda\b/g)) names.push(...pieces(match.index + match[0].length, ":").flatMap((piece) => named(piece) ?? []));
  return names;
}

/**
 * How often masked Python code binds `name` itself: assigns it, defines a
 * function or class of that name, takes it as a parameter or a loop, `with`
 * or `except` target, binds it with `:=` or declares it `global`.
 */
function pythonBindings(code: string, name: string): number {
  const target = String.raw`(?:[A-Za-z_][\w.]*[\t ]*,[\t ]*)*${name}[\t ]*(?:,[^=\n]*)?`;
  const binding = new RegExp([
    String.raw`^[\t ]*(?:async[\t ]+)?def[\t ]+${name}\b`, String.raw`^[\t ]*class[\t ]+${name}\b`,
    String.raw`^[\t ]*\(?${target}(?::[^=\n]*)?=(?!=)`, String.raw`^[\t ]*(?:async[\t ]+)?for[\t ]+\(?${target}[\t ]+in\b`,
    String.raw`\bas[\t ]+${name}\b`, String.raw`\b${name}[\t ]*:=`, String.raw`\b(?:global|nonlocal)\b[^\n]*\b${name}\b`,
  ].join("|"), "gm");
  return [...code.matchAll(binding)].length + pythonParameters(code).filter((parameter) => parameter === name).length;
}

/** how often a file's own code, `outside`, declares or binds `name` itself. */
function declarations(code: string, language: SourceLanguage, name: string): number {
  return language === "java" ? javaDeclarations(code, name) : language === "python" ? pythonBindings(code, name) : 0;
}

/**
 * Whether a file's own code, `outside`, declares or binds `name` itself, so
 * that a generated reference to it inside that code could mean the file's.
 */
export function declaresName(outside: string, language: SourceLanguage, name: string): boolean {
  return declarations(sourceMask(outside, language).code, language, name) > 0;
}

/**
 * Whether a file's own code, `outside`, uses `name` other than where it
 * declares or binds it: a type, a call, a default value or an annotation,
 * which an import of the name serves.
 */
export function usesName(outside: string, language: SourceLanguage, name: string): boolean {
  const code = sourceMask(outside, language).code;
  return identifiers(outside, language).filter((identifier) => identifier.name === name).length > declarations(code, language, name);
}

/**
 * Java imports and body with each name in `collisions` written in full in the
 * body and its generated import left out, as are imports the file already
 * makes and those `unused` names.
 */
function withQualifiedNames(sections: ManagedSection[], collisions: Map<string, string>, existingImports: JavaImport[],
  unused: (declaration: JavaImport) => boolean = () => false): ManagedSection[] {
  return sections.map((section) => {
    if (!section.id.endsWith("-imports")) return { ...section, text: qualify(section.text, collisions) };
    let text = section.text;
    for (const declaration of javaImports(text).reverse()) {
      if (collisions.has(declaration.name) || unused(declaration)
        || existingImports.some((existing) => existing.path === declaration.path && existing.isStatic === declaration.isStatic)) {
        text = text.slice(0, declaration.start) + text.slice(declaration.end);
      }
    }
    return { ...section, text: text.split(/\r\n|\n|\r/).filter((line) => line.trim()).join("\n") };
  });
}

/** the alias a generated Python name is imported under where the module binds the name itself. */
const PYTHON_ALIAS = "_tempo_";

interface PythonImport { module: string; names: { name: string; alias?: string }[]; start: number; end: number; wrapped: boolean }

/** the `from module import names` statements of Python source. */
function pythonImports(source: string): PythonImport[] {
  const code = sourceMask(source, "python").code;
  return [...code.matchAll(/^[ \t]*from[ \t]+([\w.]+)[ \t]+import[ \t]+(?:\(([^)]*)\)|([^\n]+))/gm)].map((match) => ({
    module: match[1], start: match.index, end: match.index + match[0].length, wrapped: match[2] !== undefined,
    names: (match[2] ?? match[3]).split(",").map((entry) => entry.trim()).filter(Boolean).map((entry) => {
      const [name, alias] = entry.split(/\s+as\s+/);
      return alias ? { name, alias } : { name };
    }),
  }));
}

/**
 * Python sections whose body uses a name Tempo's imports give it, from
 * `tempo` or one of its modules, while the file's own code binds that name
 * itself, as `Alliance = DriverStation.Alliance` does. The body runs after
 * the module has loaded and reads the module's binding, so it names the name
 * through its module (`tempo.Alliance`), which an import of the module the
 * imports gain brings in. Read-back takes `tempo.` and `tempo.wpi.` before a
 * Tempo name as the short name.
 */
function withPythonModuleNames(source: string, sections: ManagedSection[]): ManagedSection[] {
  const owned = inspectManagedSource(source, "python").filter((region) => sections.some((section) => section.id === region.id));
  const outside = source.split(/\r\n|\n|\r/).map((line, index) =>
    owned.some((region) => index >= region.startLine && index <= region.endLine) ? "" : line).join("\n");
  const isImports = (section: ManagedSection) => section.id.endsWith("-imports");
  const generated = sections.filter(isImports).flatMap((section) => pythonImports(section.text));
  /** each name the generated imports bring in from Tempo, by its module; `from tempo import *` brings in the names generated code takes. */
  const tempos = new Map<string, string>();
  const elsewhere = new Set(generated.filter((statement) => !/^tempo(?:\.|$)/.test(statement.module)).flatMap((statement) => statement.names.map((entry) => entry.alias ?? entry.name)));
  if (generated.some((statement) => statement.module === "tempo" && statement.names.some((entry) => entry.name === "*"))) {
    for (const name of SOURCE_NAMES.python) if (/^[A-Z]/.test(name) && !elsewhere.has(name)) tempos.set(name, "tempo");
  }
  for (const statement of generated) {
    if (!/^tempo(?:\.|$)/.test(statement.module)) continue;
    for (const entry of statement.names) if (entry.name !== "*" && !entry.alias) tempos.set(entry.name, statement.module);
  }
  const code = sourceMask(outside, "python").code;
  const own = pythonImports(outside);
  /** whether the file's own code binds `name` other than as the same import from `module`. */
  const binds = (name: string, module: string) => new RegExp(`^(?:${name}[\\t ]*(?::[^=\\n]*)?=(?!=)|(?:async[\\t ]+)?def[\\t ]+${name}\\b|class[\\t ]+${name}\\b|import[\\t ]+(?:[\\w.]+[\\t ]+as[\\t ]+)?${name}\\b(?![\\t ]*\\.))`, "m").test(code)
    || own.some((statement) => statement.names.some((entry) => (entry.alias ?? entry.name) === name && !(statement.module === module && entry.name === name)));
  const bodies = sections.filter((section) => !isImports(section)).map((section) => section.text).join("\n");
  const used = new Set(identifiers(bodies, "python").map((identifier) => identifier.name));
  const qualified = new Map([...tempos].filter(([name, module]) => used.has(name) && binds(name, module)).map(([name, module]) => [name, `${module}.${name}`]));
  if (!qualified.size) return sections;
  const modules = [...new Set([...qualified.values()].map((name) => name.slice(0, name.lastIndexOf("."))))].sort().map((module) => `import ${module}`);
  return sections.map((section) => isImports(section) ? { ...section, text: [section.text, ...modules.filter((line) => !section.text.split("\n").includes(line))].filter(Boolean).join("\n") }
    : { ...section, text: qualify(section.text, qualified, "python") });
}

/** whether C++ source declares a `tempo` of its own, which hides the library's namespace from code beside it. */
function declaresOwnTempo(code: string): boolean {
  return /(?<!\busing\s+)\bnamespace\s+tempo\b(?!\s*::)|\b(?:class|struct|union|enum(?:\s+(?:class|struct))?)\s+tempo\b|\busing\s+tempo\s*=|(?<!\bnamespace)(?<=[\w>\]*&])\s+tempo\s*[;={(,)[]/.test(code);
}

/**
 * The sections of a block written into a file of the team's, where the
 * file's own code may give a generated name another meaning. `outside` is
 * the file without Tempo's blocks, and `held` the imports Tempo's blocks in
 * the file make now. The block names what it means:
 *
 * - Java: a generated type or unit the file's own code uses without making
 *   the same import (a team import or wildcard, a nested class, a class of
 *   its package, a field) is written in full in the body and not imported,
 *   so neither side changes what the other's name stands for.
 * - Python: a generated name the module binds or uses itself is imported
 *   under an alias, `_tempo_Name`, which the body uses.
 * - C++: the body is already qualified with `tempo::`; where the file
 *   declares a `tempo` of its own the body says `::tempo::`.
 *
 * A name one of Tempo's imports in `held` already gives the generated
 * meaning, which the file's own code then means too, keeps its short name
 * and its import, unless that code imports or declares the name itself in
 * any form: a Java type or variable, or a Python import or binding.
 * `plainBlockNames` reads these forms back as the short names.
 */
export function adaptBlockSections(outside: string, language: SourceLanguage, sections: ManagedSection[], held = ""): ManagedSection[] {
  const isImports = (section: ManagedSection) => section.id.endsWith("-imports");
  const code = sourceMask(outside, language).code;
  if (language === "java") {
    const generated = sections.filter(isImports).flatMap((section) => javaImports(section.text));
    const existing = javaImports(outside);
    const tempos = javaImports(held);
    const declared = new Set(declaredTypes(code));
    const used = new Set(identifiers(outside).map((identifier) => identifier.name));
    const collisions = new Map<string, string>();
    for (const [name, path] of generatedNames(generated)) {
      const isStatic = generated.some((declaration) => declaration.isStatic
        && (declaration.path === path || declaration.name === "*" && path.startsWith(declaration.path.slice(0, -1))));
      const same = (declaration: JavaImport) => declaration.path === path && declaration.isStatic === isStatic;
      if (existing.some(same)) continue;
      const own = existing.some((declaration) => declaration.name === name) || declared.has(name) || javaDeclarations(code, name) > 0;
      if (!own && tempos.some(same)) continue;
      if (used.has(name) || own) collisions.set(name, path);
    }
    return withQualifiedNames(sections, collisions, existing);
  }
  if (language === "python") {
    const own = pythonImports(outside);
    const tempos = pythonImports(held);
    const used = new Set(identifiers(outside, "python").map((identifier) => identifier.name));
    const imported = (statements: PythonImport[], module: string, name: string) =>
      statements.some((other) => other.module === module && other.names.some((entry) => entry.name === name && !entry.alias));
    const bound = (name: string) => own.some((other) => other.names.some((entry) => (entry.alias ?? entry.name) === name)) || pythonBindings(code, name) > 0;
    const aliases = new Map<string, string>();
    const adapted = sections.map((section) => {
      if (!isImports(section)) return section;
      let text = section.text;
      const added: string[] = [];
      for (const statement of pythonImports(text).reverse()) {
        const taken = statement.names.filter((entry) => !entry.alias && used.has(entry.name) && !imported(own, statement.module, entry.name)
          && !(imported(tempos, statement.module, entry.name) && !bound(entry.name)));
        if (!taken.length) continue;
        for (const entry of taken) {
          aliases.set(entry.name, PYTHON_ALIAS + entry.name);
          added.unshift(`from ${statement.module} import ${entry.name} as ${PYTHON_ALIAS}${entry.name}`);
        }
        const kept = statement.names.filter((entry) => !taken.includes(entry)).map((entry) => entry.alias ? `${entry.name} as ${entry.alias}` : entry.name);
        const rest = !kept.length ? "" : statement.wrapped ? `from ${statement.module} import (\n    ${kept.join(",\n    ")})` : `from ${statement.module} import ${kept.join(", ")}`;
        text = text.slice(0, statement.start) + rest + text.slice(statement.end);
      }
      return { ...section, text: [...text.split("\n").filter((line) => line.trim()), ...added].join("\n") };
    });
    return aliases.size ? adapted.map((section) => isImports(section) ? section : { ...section, text: qualify(section.text, aliases, "python") }) : sections;
  }
  if (!declaresOwnTempo(code)) return sections;
  return sections.map((section) => {
    if (isImports(section)) return section;
    const body = sourceMask(section.text, "cpp").code;
    const starts = [...body.matchAll(/(?<![\w:])tempo\s*::/g)].map((match) => match.index).reverse();
    return { ...section, text: starts.reduce((text, start) => `${text.slice(0, start)}::${text.slice(start)}`, section.text) };
  });
}

/**
 * A block's text with the names `adaptBlockSections` writes in full, under
 * an alias or from the global namespace spelled as the generator spells
 * them, which is the form the config is read back in.
 */
export function plainBlockNames(text: string, language: SourceLanguage): string {
  const code = sourceMask(text, language).code;
  const pattern = language === "java"
    // a unit is a static member of Units, and any other type follows its package.
    ? /(?<![\w$.])(?:(?:edu\.wpi\.first|org\.wpilib)\.units\.Units\.|com\.tempo\.config\.Bumpers\.(?=Corner)|(?:com\.tempo|edu\.wpi\.first|org\.wpilib)\.(?:[a-z_]\w*\.)*)(?=[A-Z])/g
    : language === "python" ? new RegExp(`(?<![\\w.])${PYTHON_ALIAS}(?=[A-Za-z])`, "g") : /(?<![\w:])::(?=tempo\s*::)/g;
  return [...code.matchAll(pattern)].reverse().reduce((plain, match) => plain.slice(0, match.index) + plain.slice(match.index + match[0].length), text);
}

/**
 * The import lines of `source` that bring in a name `code` uses. A name after
 * a qualifier is resolved by the qualifier, and a wildcard from outside Tempo
 * may hold any of them; `tempoWildcards` counts Tempo's own too. A C++ include
 * counts when a part of its path is a name the code uses. Tempo's own Python
 * modules and C++ headers are left to the generated imports; `tempoImports`
 * counts the Python modules too.
 */
export function importsFor(code: string, source: string, lang: SourceLanguage, tempoWildcards = false, tempoImports = false): string[] {
  const names = new Set(identifiers(code, lang).map((identifier) => identifier.name));
  const masked = sourceMask(source, lang).code;
  const found: string[] = [];
  if (lang === "java") {
    for (const match of masked.matchAll(/^[\t ]*import\s+(?:static\s+)?([\w.$]+(?:\.\*)?)\s*;/gm)) {
      const last = match[1].split(".").at(-1)!;
      if (last === "*" ? tempoWildcards || !match[1].startsWith("com.tempo.") : names.has(last)) found.push(match[0].trim());
    }
  } else if (lang === "python") {
    for (const match of masked.matchAll(/^from[\t ]+([\w.]+)[\t ]+import[\t ]+(\([^)]*\)|[^\r\n]+)|^import[\t ]+([^\r\n]+)/gm)) {
      if (match[1]?.split(".")[0] === "tempo" && !tempoImports) continue;
      const bound = (match[2] ?? match[3]).replace(/[()]/g, "").split(",").map((item) => {
        const parts = item.trim().split(/\s+as\s+/);
        return (parts[1] ?? parts[0]).split(".")[0];
      });
      if (bound.some((name) => name === "*" || names.has(name))) found.push(source.slice(match.index, match.index + match[0].length).trim());
    }
  } else {
    const lower = new Set([...names].map((name) => name.toLowerCase()));
    for (const match of source.matchAll(/^[\t ]*#[\t ]*include[\t ]*[<"]([^>"\r\n]+)[>"]/gm)) {
      if (masked[match.index + match[0].indexOf("#")] !== "#" || match[1].startsWith("tempo/")) continue;
      if (match[1].split("/").some((part) => lower.has(part.replace(/\.[^.]*$/, "").toLowerCase()))) found.push(match[0].trim());
    }
  }
  return [...new Set(found)];
}
