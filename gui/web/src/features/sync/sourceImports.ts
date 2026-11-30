import { sourceMask } from "../../code/existing";
import { inspectManagedSource, type ManagedSection, type SourceLanguage } from "./managedSource";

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

/** Existing explicit imports retain their meaning for handwritten source. */
export function adaptSyncImports(source: string, language: SourceLanguage, sections: ManagedSection[]): ManagedSection[] {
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
  if (!collisions.size && !generatedImports.some((declaration) => existingImports.some((existing) =>
    existing.path === declaration.path && existing.isStatic === declaration.isStatic))) return sections;
  return withQualifiedNames(sections, collisions, existingImports);
}

/** the types a Java file declares itself, top-level and nested. */
function declaredTypes(code: string): string[] {
  return [...code.matchAll(/\b(?:class|interface|enum|record)\s+([A-Za-z_$][\w$]*)/g)].map((match) => match[1]);
}

/** Java imports and body with each name in `collisions` written in full in the body and its generated import left out, as are imports the file already makes. */
function withQualifiedNames(sections: ManagedSection[], collisions: Map<string, string>, existingImports: JavaImport[]): ManagedSection[] {
  return sections.map((section) => {
    if (!section.id.endsWith("-imports")) return { ...section, text: qualify(section.text, collisions) };
    let text = section.text;
    for (const declaration of javaImports(text).reverse()) {
      if (collisions.has(declaration.name) || existingImports.some((existing) => existing.path === declaration.path && existing.isStatic === declaration.isStatic)) {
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

/** whether C++ source declares a `tempo` of its own, which hides the library's namespace from code beside it. */
function declaresOwnTempo(code: string): boolean {
  return /(?<!\busing\s+)\bnamespace\s+tempo\b(?!\s*::)|\b(?:class|struct|union|enum(?:\s+(?:class|struct))?)\s+tempo\b|\busing\s+tempo\s*=|(?<!\bnamespace)(?<=[\w>\]*&])\s+tempo\s*[;={(,)[]/.test(code);
}

/**
 * The sections of a block written into a file of the team's, where the
 * file's own code may give a generated name another meaning. `outside` is
 * the file without Tempo's blocks. The block names what it means:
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
 * `plainBlockNames` reads these forms back as the short names.
 */
export function adaptBlockSections(outside: string, language: SourceLanguage, sections: ManagedSection[]): ManagedSection[] {
  const isImports = (section: ManagedSection) => section.id.endsWith("-imports");
  const code = sourceMask(outside, language).code;
  if (language === "java") {
    const generated = sections.filter(isImports).flatMap((section) => javaImports(section.text));
    const existing = javaImports(outside);
    const used = new Set(identifiers(outside).map((identifier) => identifier.name));
    const collisions = new Map<string, string>();
    for (const [name, path] of generatedNames(generated)) {
      const isStatic = generated.some((declaration) => declaration.isStatic
        && (declaration.path === path || declaration.name === "*" && path.startsWith(declaration.path.slice(0, -1))));
      if (existing.some((declaration) => declaration.path === path && declaration.isStatic === isStatic)) continue;
      if (used.has(name) || existing.some((declaration) => declaration.name === name)) collisions.set(name, path);
    }
    return withQualifiedNames(sections, collisions, existing);
  }
  if (language === "python") {
    const own = pythonImports(outside);
    const used = new Set(identifiers(outside, "python").map((identifier) => identifier.name));
    const aliases = new Map<string, string>();
    const adapted = sections.map((section) => {
      if (!isImports(section)) return section;
      let text = section.text;
      const added: string[] = [];
      for (const statement of pythonImports(text).reverse()) {
        const taken = statement.names.filter((entry) => !entry.alias && used.has(entry.name)
          && !own.some((other) => other.module === statement.module && other.names.some((name) => name.name === entry.name && !name.alias)));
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
 * counts when a part of its path is a name the code uses.
 */
export function importsFor(code: string, source: string, lang: SourceLanguage, tempoWildcards = false): string[] {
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
      if (match[1]?.split(".")[0] === "tempo") continue;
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
