// Which WPILib year an import belongs to, from the names that exist in only
// one of the two years (scripts/wpilib-year-names.py reads them from the Maven
// artifacts and the RobotPy modules). A name in both years, or one the
// libraries don't have, belongs to neither.
import type { Lang } from "../planner/types";
import { sourceMask } from "./existing";
import type { WpilibYear } from "./wpilibNames";
import { WPILIB_YEAR_NAMES } from "./wpilibYearNames.generated";

const YEARS: readonly WpilibYear[] = ["2026", "2027"];
/** a group's names; null for a Python module that exists in that year alone. */
type Groups = ReadonlyMap<string, ReadonlySet<string> | null>;

const indexes = new Map<string, Groups>();
function groups(lang: Lang, year: WpilibYear): Groups {
  const key = `${lang}${year}`;
  let index = indexes.get(key);
  if (!index) {
    index = new Map(Object.entries(WPILIB_YEAR_NAMES[lang][year] as Record<string, string>).map(([group, names]) => [group, names === "*" ? null : new Set(names.split(" "))]));
    indexes.set(key, index);
  }
  return index;
}

function javaIn(path: string, year: WpilibYear): boolean {
  const index = groups("java", year);
  if (path.endsWith(".*")) {
    const owner = path.slice(0, -2), at = owner.lastIndexOf(".");
    return index.has(owner) || !!index.get(owner.slice(0, at))?.has(owner.slice(at + 1));
  }
  const parts = path.split(".");
  // a static import or nested class names a member after its class.
  for (let length = parts.length; length > 1; length--) {
    if (index.get(parts.slice(0, length - 1).join("."))?.has(parts[length - 1])) return true;
  }
  return false;
}

function cppIn(path: string, year: WpilibYear): boolean {
  const at = path.lastIndexOf("/");
  return !!groups("cpp", year).get(at < 0 ? "" : path.slice(0, at))?.has(path.slice(at + 1));
}

function pythonIn(code: string, year: WpilibYear): boolean {
  const index = groups("python", year);
  const entries = (list: string) => list.replace(/[()]/g, "").split(",").map((entry) => entry.trim().split(/\s+as\s+/)[0]).filter(Boolean);
  const from = /^from\s+([\w.]+)\s+import\s+([\s\S]*)$/.exec(code);
  if (!from) return entries(code.replace(/^import\s+/, "")).some((module) => index.get(module) === null);
  const held = index.get(from[1]);
  return held === null || !!held && entries(from[2]).some((name) => held.has(name));
}

/**
 * The WPILib years an import statement names something of alone: none for an
 * import that works in both or isn't WPILib's, and both when one statement
 * mixes names of each.
 */
export function importYears(statement: string, lang: Lang): WpilibYear[] {
  if (lang === "java") {
    const path = /^\s*import\s+(?:static\s+)?([\w$]+(?:\.[\w$]+)*(?:\.\*)?)\s*;?/.exec(statement)?.[1];
    return path ? YEARS.filter((year) => javaIn(path, year)) : [];
  }
  if (lang === "cpp") {
    const path = /^\s*#\s*include\s*[<"]([^>"]+)[>"]/.exec(statement)?.[1];
    return path ? YEARS.filter((year) => cppIn(path, year)) : [];
  }
  const code = sourceMask(statement, "python").code.trim();
  return YEARS.filter((year) => pythonIn(code, year));
}

let mathNames: ReadonlySet<string> | undefined;

/** Whether `wpi::math::name` is a 2027 type: 2026 has a smaller `wpi::math` namespace of its own. */
export function isCpp2027MathName(name: string): boolean {
  mathNames ??= new Set([...groups("cpp", "2027")].flatMap(([group, names]) => group === "wpi/math" || group.startsWith("wpi/math/")
    ? [...names ?? []].map((file) => file.replace(/\.[^.]*$/, "")) : []));
  return mathNames.has(name);
}
