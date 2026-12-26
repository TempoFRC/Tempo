// A team's text moved to another WPILib year: the known spellings of units,
// geometry and imports are translated, and any WPILib name there is no
// translation for is reported, since the team's code won't compile with it.
import { sourceMask } from "../../../code/existing";
import { JAVA_MEMBERS, JAVA_NAMES, javaMember, javaUnitConverters, PYTHON_MEMBERS, pythonMember, pythonUnitConverter, type JavaWpilibMember, type PythonWpilibMember, type WpilibYear } from "../../../code/wpilibNames";
import { importYears, isCpp2027MathName } from "../../../code/wpilibYearNames";
import type { Lang } from "../../../planner/types";

const JAVA_2027: Readonly<Record<string, string>> = JAVA_NAMES;
/** each spelling of a renamed Java member, by the 2026 name. */
const JAVA_MOTORS = new Map((Object.entries(JAVA_MEMBERS) as [JavaWpilibMember, string][]).flatMap(([name, spelled]) => [[name, name], [spelled, name]] as [string, JavaWpilibMember][]));
const JAVA_2026 = Object.fromEntries(Object.entries(JAVA_2027).map(([from, to]) => [to, from]));

/** The converters of Java's `math.util.Units` and Python's `wpimath.units`, in their 2026 spelling. */
const CONVERTERS = ["degreesToRadians", "degreesToRotations", "feetToMeters", "inchesToMeters", "kilogramsToLbs", "lbsToKilograms", "metersToFeet",
  "metersToInches", "millisecondsToSeconds", "radiansPerSecondToRotationsPerMinute", "radiansToDegrees", "radiansToRotations",
  "rotationsPerMinuteToRadiansPerSecond", "rotationsToDegrees", "rotationsToRadians", "secondsToMilliseconds"];
const snake = (name: string) => name.replace(/[A-Z]/g, (letter) => `_${letter.toLowerCase()}`);
/** The class in `Units.inchesToMeters(...)`, by either name. */
const JAVA_CONVERTER_CLASS = new RegExp(String.raw`(?<![\w$.])(?:Units|UnitConversions)(?=\s*\.\s*(?:${[...CONVERTERS, "milesPerHourToMetersPerSecond", "metersPerSecondToMilesPerHour"].join("|")})\b)`, "g");
/** The wpimath module each class lives in on RobotPy 2026; 2027 exports them all from `wpimath`. */
const PYTHON_MODULES: Readonly<Record<string, string>> = {
  Translation2d: "wpimath.geometry", Rotation2d: "wpimath.geometry", Pose2d: "wpimath.geometry",
  DCMotor: "wpimath.system.plant",
};

const CPP_TYPES = ["Translation2d", "Rotation2d", "Pose2d"];

/** `text` with each match in code, outside comments and strings, replaced. */
function inCode(text: string, language: Lang, pattern: RegExp, replace: (...match: string[]) => string): string {
  const code = sourceMask(text, language).code;
  let result = "", last = 0;
  for (const match of code.matchAll(pattern)) {
    result += text.slice(last, match.index) + replace(...match);
    last = match.index + match[0].length;
  }
  return result + text.slice(last);
}

function respellJava(text: string, year: WpilibYear, unknown: Set<string>): string {
  const table = year === "2027" ? JAVA_2027 : JAVA_2026;
  const foreign = year === "2027" ? "edu\\.wpi\\.first" : "org\\.wpilib";
  const motors = inCode(text, "java", /(?<![\w$])DCMotor\s*\.\s*(\w+)(?=\s*\()/g, (found, name) => {
    const member = JAVA_MOTORS.get(name);
    return member ? found.slice(0, -name.length) + javaMember(member, year) : found;
  });
  // `units.Units` has no converter, so the method says which `Units` a call means.
  const units = `${year === "2027" ? "org.wpilib" : "edu.wpi.first"}.math.util.${javaUnitConverters(year)}`;
  const converters = inCode(inCode(motors, "java", /(?<![\w$.])(?:edu\s*\.\s*wpi\s*\.\s*first|org\s*\.\s*wpilib)\s*\.\s*math\s*\.\s*util\s*\.\s*(?:Units|UnitConversions)(?![\w$])/g, () => units),
    "java", JAVA_CONVERTER_CLASS, () => javaUnitConverters(year));
  return inCode(converters, "java", new RegExp(`(?<![\\w$.])${foreign}(?:\\s*\\.\\s*[\\w$]+)+`, "g"), (found) => {
    const name = found.replace(/\s/g, "");
    const parts = name.split(".");
    for (let length = parts.length; length > 1; length--) {
      const to = table[parts.slice(0, length).join(".")];
      if (!to) continue;
      // a table entry whose class that year doesn't have is no translation.
      if (importYears(`import ${to};`, "java").includes(year)) return [to, ...parts.slice(length)].join(".");
      break;
    }
    if (importYears(`import ${name};`, "java").length) unknown.add(name);
    return found;
  });
}

/** A converter's 2026 name from either spelling. */
const converter = (name: string) => CONVERTERS.find((entry) => entry === name || snake(entry) === name);

const bindingName = (entry: string) => entry.split(/\s+as\s+/).at(-1)!.trim();
const importedName = (entry: string) => entry.split(/\s+as\s+/)[0].trim();
const importList = (list: string) => list.replace(/[()]/g, "").split(",").map((name) => name.trim()).filter(Boolean);
/** Whether a name of `wpimath.units` has the shape of a converter in the year other than `year`. */
const otherYearConverter = (name: string, year: WpilibYear) => year === "2027" ? /[a-z]To[A-Z]/.test(name) : /_to_/.test(name);

/** What a Python file's imports bind to WPILib: the names of `wpimath.units`, its converters imported by name, and whether `DCMotor` is another module's. */
function pythonBindings(text: string): { roots: Set<string>; names: Set<string>; teamMotor: boolean } {
  const code = sourceMask(text, "python").code;
  const roots = new Set<string>(), names = new Set<string>();
  let teamMotor = false;
  for (const [, module, list] of code.matchAll(/^[\t ]*from[\t ]+([\w.]+)[\t ]+import[\t ]+(\([^)]*\)|[^\r\n]+)/gm)) {
    for (const entry of importList(list)) {
      if (module === "wpimath" && importedName(entry) === "units") roots.add(bindingName(entry));
      else if (module === "wpimath.units" && entry === "*") for (const name of CONVERTERS) { names.add(name); names.add(snake(name)); }
      else if (module === "wpimath.units" && converter(importedName(entry)) && !/\sas\s/.test(entry)) names.add(entry);
      else if (importedName(entry) === "DCMotor" && !/^wpimath(?:\.|$)/.test(module)) teamMotor = true;
    }
  }
  for (const [, list] of code.matchAll(/^[\t ]*import[\t ]+([^\r\n]+)/gm)) {
    for (const entry of importList(list)) {
      if (importedName(entry) === "wpimath.units") roots.add(/\sas\s/.test(entry) ? bindingName(entry) : "wpimath.units");
      else if (entry === "wpimath") roots.add("wpimath.units");
    }
  }
  return { roots, names, teamMotor };
}

/** The names a Python file spells like a `wpimath.units` converter, or `units` itself, and defines or imports from somewhere else. */
export function pythonTeamUnitNames(text: string): string[] {
  const code = sourceMask(text, "python").code;
  const looksLike = (name: string) => name === "units" || !!converter(name);
  const found = new Set<string>();
  for (const [, name] of code.matchAll(/^[\t ]*(?:def|class)[\t ]+([A-Za-z_]\w*)/gm)) if (looksLike(name)) found.add(name);
  for (const [, name] of code.matchAll(/^([A-Za-z_]\w*)[\t ]*(?::[^=\r\n]+)?=(?!=)/gm)) if (looksLike(name)) found.add(name);
  for (const [, module, list] of code.matchAll(/^[\t ]*from[\t ]+([\w.]+)[\t ]+import[\t ]+(\([^)]*\)|[^\r\n]+)/gm)) {
    if (module === "wpimath" || module === "wpimath.units") continue;
    for (const entry of importList(list)) if (looksLike(bindingName(entry))) found.add(bindingName(entry));
  }
  for (const [, list] of code.matchAll(/^[\t ]*import[\t ]+([^\r\n]+)/gm)) {
    for (const entry of importList(list)) if (/\sas\s/.test(entry) && !/^wpimath\.units\b/.test(entry) && looksLike(bindingName(entry))) found.add(bindingName(entry));
  }
  return [...found];
}

/** Whether a dotted Python name resolves to WPILib under the imports of `scope`. */
export function pythonWpilibName(scope: string): (name: string) => boolean {
  const { roots, names, teamMotor } = pythonBindings(scope);
  return (name) => {
    const at = name.lastIndexOf(".");
    if (at < 0) return names.has(name);
    const owner = name.slice(0, at);
    return roots.has(owner) || owner === "DCMotor" && !teamMotor;
  };
}

/** The import statements in `text` that bind a name of `wpimath.units`, which say what its calls mean once they are read apart from the file. */
export function wpimathUnitImports(text: string, language: Lang): string[] {
  if (language !== "python") return [];
  const code = sourceMask(text, "python").code;
  return [...code.matchAll(/^[\t ]*(?:from[\t ]+wpimath(?:\.units)?[\t ]+import[\t ]+(?:\([^)]*\)|[^\r\n]+)|import[\t ]+[^\r\n]*\bwpimath\b[^\r\n]*)/gm)]
    .filter((match) => { const { roots, names } = pythonBindings(match[0]); return roots.size > 0 || names.size > 0; })
    .map((match) => match[0].trim());
}

/** A `from wpimath... import` statement of names in this year's modules, or null when one of its names has no known home. */
function respellPythonImport(module: string, names: readonly string[], year: WpilibYear): { module: string } | { split: string[] } | null {
  const classes = names.map(importedName);
  if (year === "2027") return module === "wpimath" || classes.every((name) => PYTHON_MODULES[name] === module) ? { module: "wpimath" } : null;
  if (module !== "wpimath") return { module };
  if (classes.some((name) => !PYTHON_MODULES[name])) return null;
  const homes = [...new Set(classes.map((name) => PYTHON_MODULES[name]))];
  if (homes.length === 1) return { module: homes[0] };
  return { split: homes.map((home) => `from ${home} import ${names.filter((_name, index) => PYTHON_MODULES[classes[index]] === home).join(", ")}`) };
}

function respellPython(text: string, year: WpilibYear, unknown: Set<string>, scope: string): string {
  const { roots, names: bound, teamMotor } = pythonBindings(scope);
  let result = text;
  // a converter only through a name the imports bind to `wpimath.units`: a team's own `units` module or helper of the same name keeps its spelling.
  if (roots.size) {
    const owners = [...roots].map((root) => root.split(".").map((part) => part.replace(/[$]/g, "\\$&")).join(String.raw`\s*\.\s*`)).join("|");
    result = inCode(result, "python", new RegExp(String.raw`(?<![\w.])((?:${owners})\s*\.\s*)([A-Za-z_]\w*)(?=\s*\()`, "g"), (found, owner, name) => {
      const known = converter(name);
      if (!known && otherYearConverter(name, year)) unknown.add(`${owner.replace(/\s/g, "")}${name}`);
      return known ? `${owner}${pythonUnitConverter(known, year)}` : found;
    });
  }
  if (bound.size) {
    result = inCode(result, "python", new RegExp(String.raw`(?<![\w.])(${[...bound].join("|")})\b`, "g"), (_found, name) => pythonUnitConverter(converter(name)!, year));
  }
  if (!teamMotor) {
    const members = Object.entries(PYTHON_MEMBERS).flatMap(([name, spelled]) => [[name, name], [spelled, name]]) as [string, PythonWpilibMember][];
    const known = new Map(members);
    result = inCode(result, "python", /(?<![\w.])DCMotor\s*\.\s*(\w+)(?=\s*\()/g, (found, name) => {
      const member = known.get(name);
      return member ? `DCMotor.${pythonMember(member, year)}` : found;
    });
  }
  // imports, on one line or wrapped in parentheses; only the module's name changes where the names stay together.
  const code = sourceMask(result, "python").code;
  let out = "", last = 0;
  for (const match of code.matchAll(/^([\t ]*from[\t ]+)(wpimath(?:\.[\w.]+)?)([\t ]+import[\t ]+)(\([^)]*\)|[^\r\n(]+)/gm)) {
    const [, lead, module, join, list] = match;
    const names = importList(list);
    const statement = result.slice(match.index, match.index + match[0].length);
    const oldYear = importYears(statement, "python").some((entry) => entry !== year);
    if (module === "wpimath" && names.some((name) => importedName(name) === "units")) {
      if (oldYear) unknown.add(`from ${module} import ${names.join(", ")}`);
      continue;
    }
    if (module === "wpimath.units") {
      const head = lead.length + module.length + join.length;
      // the imported name takes the year's spelling; the team's alias after `as` stays.
      out += result.slice(last, match.index + head) + inCode(statement.slice(head), "python", /(?<![\w.])([A-Za-z_]\w*)(?:(\s+as\s+)([A-Za-z_]\w*))?/g, (_found, name, join, alias) => {
        const known = converter(name);
        if (!known && otherYearConverter(name, year)) unknown.add(`from wpimath.units import ${name}`);
        return `${known ? pythonUnitConverter(known, year) : name}${alias ? `${join}${alias}` : ""}`;
      });
      last = match.index + match[0].length;
      continue;
    }
    const moved = respellPythonImport(module, names, year);
    if (!moved) {
      if (oldYear) unknown.add(`from ${module} import ${names.join(", ")}`);
      continue;
    }
    if ("split" in moved) {
      // a comment on a one-line import stays at the end of it; one among wrapped names has no line to stay on.
      const tail = statement.slice(match[0].trimEnd().length);
      if (statement.slice(0, match[0].trimEnd().length) !== match[0].trimEnd()) { unknown.add(`from ${module} import ${names.join(", ")}`); continue; }
      out += result.slice(last, match.index) + moved.split.map((line) => `${lead.replace(/from[\t ]+$/, "")}${line}`).join("\n") + tail;
    } else {
      const next = `${lead}${moved.module}${join}${statement.slice(lead.length + module.length + join.length)}`;
      // the module is this year's, and a name in it can still be the other year's alone.
      if (importYears(next, "python").some((entry) => entry !== year)) unknown.add(`from ${module} import ${names.join(", ")}`);
      out += `${result.slice(last, match.index)}${next}`;
    }
    last = match.index + match[0].length;
  }
  return out + result.slice(last);
}

/** An include moved to `path`, when that year's libraries have it. */
const header = (lead: string, path: string, year: WpilibYear, found: string) => importYears(`#include <${path}>`, "cpp").includes(year) ? `${lead}<${path}>` : found;

function respellCpp(text: string, year: WpilibYear, unknown: Set<string>): string {
  const types = CPP_TYPES.join("|");
  let result = text;
  if (year === "2027") {
    result = result.replace(/^([\t ]*#[\t ]*include[\t ]*)<units\/(\w+)\.h>/gm, (found, lead, name) => header(lead, `wpi/units/${name}.hpp`, "2027", found))
      .replace(new RegExp(`^([\\t ]*#[\\t ]*include[\\t ]*)<frc/geometry/(${types})\\.h>`, "gm"), (found, lead, name) => header(lead, `wpi/math/geometry/${name}.hpp`, "2027", found));
    result = inCode(result, "cpp", new RegExp(`(?<![\\w:])frc::(${types})\\b`, "g"), (_found, name) => `wpi::math::${name}`);
    result = inCode(result, "cpp", /(?<![\w:])units::/g, () => "wpi::units::");
    for (const match of sourceMask(result, "cpp").code.matchAll(/(?<![\w:])frc2?::\w+/g)) unknown.add(match[0]);
    for (const match of result.matchAll(/^[\t ]*#[\t ]*include[\t ]*<([^>]+)>/gm)) if (importYears(match[0], "cpp").includes("2026")) unknown.add(match[1]);
  } else {
    result = result.replace(/^([\t ]*#[\t ]*include[\t ]*)<wpi\/units\/(\w+)\.hpp>/gm, (found, lead, name) => header(lead, `units/${name}.h`, "2026", found))
      .replace(new RegExp(`^([\\t ]*#[\\t ]*include[\\t ]*)<wpi/math/geometry/(${types})\\.hpp>`, "gm"), (found, lead, name) => header(lead, `frc/geometry/${name}.h`, "2026", found));
    result = inCode(result, "cpp", new RegExp(`(?<![\\w:])wpi::math::(${types})\\b`, "g"), (_found, name) => `frc::${name}`);
    result = inCode(result, "cpp", /(?<![\w:])wpi::units::/g, () => "units::");
    for (const match of sourceMask(result, "cpp").code.matchAll(/(?<![\w:])wpi::(math|cmd)::(\w+)/g)) if (match[1] === "cmd" || isCpp2027MathName(match[2])) unknown.add(match[0]);
    for (const match of result.matchAll(/^[\t ]*#[\t ]*include[\t ]*<([^>]+)>/gm)) if (importYears(match[0], "cpp").includes("2027")) unknown.add(match[1]);
  }
  return result;
}

/**
 * `text` in the spellings of `year`. Text already written for the year comes
 * back unchanged. `unknown` collects each WPILib name of the other year that
 * has no translation. `scope` holds the imports that say what a Python name
 * means, when `text` is a part of a file.
 */
export function respellForYear(text: string, language: Lang, year: WpilibYear, unknown: Set<string> = new Set(), scope: string = text): string {
  return language === "java" ? respellJava(text, year, unknown) : language === "python" ? respellPython(text, year, unknown, scope) : respellCpp(text, year, unknown);
}

/**
 * The WPILib years a file's names are spelled for: none when it names nothing
 * that differs between years, both when it mixes them. New code follows this
 * spelling; it never decides that a file should change.
 */
export function fileYears(text: string, language: Lang): WpilibYear[] {
  const code = sourceMask(text, language).code;
  const years = (older: boolean, newer: boolean): WpilibYear[] => [...(older ? ["2026" as const] : []), ...(newer ? ["2027" as const] : [])];
  if (language === "java") return years(/(?<![\w$.])edu\s*\.\s*wpi\s*\.\s*first\b/.test(code), /(?<![\w$.])org\s*\.\s*wpilib\b/.test(code));
  if (language === "cpp") {
    // a file that aliases `units` to the 2027 namespace writes `units::` on 2027.
    const aliased = /\bnamespace\s+units\s*=/.test(code);
    const included = [...text.matchAll(/^[\t ]*#[\t ]*include[\t ]*[<"][^>"\r\n]+[>"]/gm)].filter((match) => code[match.index + match[0].indexOf("#")] === "#").flatMap((match) => importYears(match[0], "cpp"));
    return years(included.includes("2026") || new RegExp(String.raw`(?<![\w:])${aliased ? "frc2?" : "(?:frc2?|units)"}::`).test(code),
      included.includes("2027") || /(?<![\w:])wpi::(?:units|cmd)::/.test(code) || [...code.matchAll(/(?<![\w:])wpi::math::(\w+)/g)].some((match) => isCpp2027MathName(match[1])));
  }
  const { roots, names, teamMotor } = pythonBindings(text);
  const used = [...names].filter((name) => new RegExp(String.raw`(?<![\w.])${name}\b`).test(code));
  // a converter imported under an alias is spelled in its import.
  for (const [, list] of code.matchAll(/^[\t ]*from[\t ]+wpimath\.units[\t ]+import[\t ]+(\([^)]*\)|[^\r\n]+)/gm)) {
    for (const entry of importList(list)) if (/\sas\s/.test(entry) && converter(importedName(entry))) used.push(importedName(entry));
  }
  if (roots.size) {
    const owners = [...roots].map((root) => root.split(".").join(String.raw`\s*\.\s*`)).join("|");
    for (const match of code.matchAll(new RegExp(String.raw`(?<![\w.])(?:${owners})\s*\.\s*(\w+)(?=\s*\()`, "g"))) if (converter(match[1])) used.push(match[1]);
  }
  let older = used.some((name) => snake(name) !== name), newer = used.some((name) => snake(name) === name && converter(name) !== name);
  if (!teamMotor) {
    for (const match of code.matchAll(/(?<![\w.])DCMotor\s*\.\s*(\w+)(?=\s*\()/g)) {
      const spelled = PYTHON_MEMBERS[match[1] as PythonWpilibMember];
      if (spelled && spelled !== match[1]) older = true;
      else if (Object.entries(PYTHON_MEMBERS).some(([name, entry]) => entry === match[1] && name !== entry)) newer = true;
    }
  }
  for (const match of code.matchAll(/^[\t ]*(?:from[\t ]+[\w.]+[\t ]+import[\t ]+(?:\([^)]*\)|[^\r\n]+)|import[\t ]+[^\r\n]+)/gm)) {
    const of = importYears(match[0], "python");
    older ||= of.includes("2026");
    newer ||= of.includes("2027");
  }
  return years(older, newer);
}
