// Constants files in Python and C++ robot projects: the numeric constants a
// RobotPy module or a C++ header declares, resolved to SI values the same way
// constantCatalog.ts reads a Java class. Source is never executed; only
// literals, arithmetic, unit conversions and other constants of the file are
// evaluated.
import { sourceMask } from "../../code/existing";
import type { Lang } from "../../planner/types";
import { evaluateConfigNumber } from "../sync/configSource";
import type { RobotConstant, RobotConstantCatalog } from "./constantCatalog";

/** the language a constants file is read as, by its extension. */
export function constantsLanguage(path: string): Lang | null {
  if (/\.java$/i.test(path)) return "java";
  if (/\.py$/i.test(path)) return "python";
  if (/\.(?:h|hh|hpp|hxx|cpp|cc|cxx)$/i.test(path)) return "cpp";
  return null;
}

/** a unit a constant's value is stored in once converted, and the factor from the source unit. */
interface UnitScale { unit: string; factor: number }

const INCH = 0.0254, FOOT = 0.3048, POUND = 0.45359237, DEGREE = Math.PI / 180, TURN = 2 * Math.PI;

/** C++ units library types, without `units::` and the `_t` suffix. */
const CPP_TYPES: Record<string, UnitScale> = {
  meter: { unit: "m", factor: 1 }, inch: { unit: "m", factor: INCH }, foot: { unit: "m", factor: FOOT },
  centimeter: { unit: "m", factor: 0.01 }, millimeter: { unit: "m", factor: 0.001 },
  kilogram: { unit: "kg", factor: 1 }, pound: { unit: "kg", factor: POUND }, gram: { unit: "kg", factor: 0.001 },
  meters_per_second: { unit: "m/s", factor: 1 }, feet_per_second: { unit: "m/s", factor: FOOT },
  meters_per_second_squared: { unit: "m/s^2", factor: 1 }, feet_per_second_squared: { unit: "m/s^2", factor: FOOT },
  radians_per_second: { unit: "rad/s", factor: 1 }, degrees_per_second: { unit: "rad/s", factor: DEGREE },
  turns_per_second: { unit: "rad/s", factor: TURN }, revolutions_per_minute: { unit: "rad/s", factor: Math.PI / 30 },
  radians_per_second_squared: { unit: "rad/s^2", factor: 1 }, degrees_per_second_squared: { unit: "rad/s^2", factor: DEGREE },
  turns_per_second_squared: { unit: "rad/s^2", factor: TURN },
  ampere: { unit: "A", factor: 1 }, volt: { unit: "V", factor: 1 }, second: { unit: "s", factor: 1 }, millisecond: { unit: "s", factor: 0.001 },
  radian: { unit: "rad", factor: 1 }, degree: { unit: "rad", factor: DEGREE }, turn: { unit: "rad", factor: TURN },
  kilogram_square_meter: { unit: "kg*m^2", factor: 1 },
};

/** C++ unit literal suffixes (`2_in`, `4.73_mps`). */
const CPP_LITERALS: Record<string, UnitScale> = {
  m: CPP_TYPES.meter, in: CPP_TYPES.inch, ft: CPP_TYPES.foot, cm: CPP_TYPES.centimeter, mm: CPP_TYPES.millimeter,
  kg: CPP_TYPES.kilogram, lb: CPP_TYPES.pound, g: CPP_TYPES.gram,
  mps: CPP_TYPES.meters_per_second, fps: CPP_TYPES.feet_per_second, mps_sq: CPP_TYPES.meters_per_second_squared,
  rad_per_s: CPP_TYPES.radians_per_second, deg_per_s: CPP_TYPES.degrees_per_second, tps: CPP_TYPES.turns_per_second,
  tr_per_s: CPP_TYPES.turns_per_second, rpm: CPP_TYPES.revolutions_per_minute,
  rad_per_s_sq: CPP_TYPES.radians_per_second_squared, deg_per_s_sq: CPP_TYPES.degrees_per_second_squared,
  A: CPP_TYPES.ampere, V: CPP_TYPES.volt, s: CPP_TYPES.second, ms: CPP_TYPES.millisecond,
  rad: CPP_TYPES.radian, deg: CPP_TYPES.degree, tr: CPP_TYPES.turn, kg_sq_m: CPP_TYPES.kilogram_square_meter,
};

/** wpimath.units type hints on RobotPy constants (`speed: units.meters_per_second = 4.7`). */
const PYTHON_HINTS: Record<string, UnitScale> = {
  meter: CPP_TYPES.meter, meters: CPP_TYPES.meter, inch: CPP_TYPES.inch, inches: CPP_TYPES.inch, foot: CPP_TYPES.foot, feet: CPP_TYPES.foot,
  centimeters: CPP_TYPES.centimeter, millimeters: CPP_TYPES.millimeter,
  kilogram: CPP_TYPES.kilogram, kilograms: CPP_TYPES.kilogram, pound: CPP_TYPES.pound, pounds: CPP_TYPES.pound,
  meters_per_second: CPP_TYPES.meters_per_second, feet_per_second: CPP_TYPES.feet_per_second,
  meters_per_second_squared: CPP_TYPES.meters_per_second_squared,
  radians_per_second: CPP_TYPES.radians_per_second, degrees_per_second: CPP_TYPES.degrees_per_second,
  radians_per_second_squared: CPP_TYPES.radians_per_second_squared,
  ampere: CPP_TYPES.ampere, amperes: CPP_TYPES.ampere, volt: CPP_TYPES.volt, volts: CPP_TYPES.volt,
  second: CPP_TYPES.second, seconds: CPP_TYPES.second, radian: CPP_TYPES.radian, radians: CPP_TYPES.radian,
  degree: CPP_TYPES.degree, degrees: CPP_TYPES.degree,
  kilogram_square_meter: CPP_TYPES.kilogram_square_meter, kilogram_square_meters: CPP_TYPES.kilogram_square_meter,
};

const CPP_NUMERIC = /^(?:(?:unsigned|signed|long|short)\s+)*(?:double|float|int|long|short|char|unsigned|signed|size_t|u?int(?:8|16|32|64)_t)$/;
const PYTHON_NUMERIC = new Set(["float", "int"]);
const MAX_SOURCE = 1_000_000, MAX_FIELDS = 512;

interface Field {
  /** the path inside the file: namespaces and classes, then the name. */
  path: string[];
  initializer: string;
  public: boolean;
  /** set when the declared type gives a unit: the SI unit, and the factor from the stated unit. */
  scale?: UnitScale;
  /** a declared numeric type: a value that cannot be resolved is listed with its problem. */
  numeric: boolean;
  /** a C++ integer type: its value truncates, and division by it is integer division. */
  integral?: boolean;
  /** declared under a preprocessor condition, so which declaration compiles is unknown. */
  conditional?: boolean;
}

/**
 * Resolves fields in passes, so a constant may use one declared after it. A
 * field sees every other field by its full path and by the path relative to
 * each scope it sits in, the nearest scope last.
 */
function resolve(fields: readonly Field[], separator: string,
  evaluate: (field: Field, aliases: Record<string, number>, integers: Record<string, boolean>) => number):
  { values: Map<Field, number>; problems: Map<Field, string> } {
  const values = new Map<Field, number>(), problems = new Map<Field, string>();
  for (let pass = 0; pass <= fields.length; pass++) {
    let progress = false;
    for (const field of fields) {
      if (values.has(field)) continue;
      const aliases: Record<string, number> = Object.create(null);
      const integers: Record<string, boolean> = Object.create(null);
      for (let depth = 0; depth < field.path.length; depth++) {
        const prefix = field.path.slice(0, depth);
        for (const [other, value] of values) {
          if (!prefix.every((part, index) => other.path[index] === part)) continue;
          const name = other.path.slice(depth).join(separator);
          aliases[name] = value;
          integers[name] = !!other.integral;
        }
      }
      try {
        if (field.conditional) throw new Error("The constant is declared under a preprocessor condition.");
        const value = evaluate(field, aliases, integers);
        if (!Number.isFinite(value)) throw new Error("The constant must have a finite value.");
        values.set(field, value);
        problems.delete(field);
        progress = true;
      } catch (error) {
        problems.set(field, error instanceof Error ? error.message.replace(/^Existing Tempo configuration cannot be imported: /, "") : "The constant cannot be resolved.");
      }
    }
    if (!progress) break;
  }
  return { values, problems };
}

/**
 * The catalog of resolved fields; `owner` names the file in a constant's
 * expression. `stated`: the fields whose unit only annotates the number code
 * holds, by the factor from that number to the SI value.
 */
function catalogOf(fields: readonly Field[], values: Map<Field, number>, problems: Map<Field, string>, owner: string,
  className: string, stated = false): RobotConstantCatalog {
  // a reference needs a qualified name: a C++ constant outside any namespace or class takes a reserved prefix no C++ name can use.
  const expression = (field: Field) => [...(owner ? [owner] : field.path.length === 1 ? ["__global__"] : []), ...field.path].join(".");
  const listed = fields.filter((field) => values.has(field) || field.numeric);
  const constants = listed.filter((field) => field.public).map((field): RobotConstant => ({
    name: field.path.join("."), type: field.scale ? field.scale.unit : "number", initializer: field.initializer, expression: expression(field),
    ...(field.scale ? { unit: field.scale.unit } : {}),
    ...(values.has(field) ? { value: values.get(field)! } : { problem: problems.get(field) ?? "The constant cannot be resolved." }),
    ...(stated && field.scale && field.scale.factor !== 1 ? { statedFactor: field.scale.factor } : {}),
  }));
  const privateConstants = listed.filter((field) => !field.public && values.has(field)).map((field) => ({
    name: field.path.join("."), type: field.scale ? field.scale.unit : "number", value: values.get(field)!,
    ...(field.scale ? { unit: field.scale.unit } : {}),
  }));
  return { className, packageName: owner, constants, ...(privateConstants.length ? { privateConstants } : {}) };
}

/** the module a RobotPy file is imported as, from its path in the project: `generated/tuner_constants.py` -> `generated.tuner_constants`. */
export function pythonModule(path: string): string {
  return path.replace(/\\/g, "/").replace(/\.py$/i, "").split("/").filter(Boolean).join(".");
}

const PYTHON_CONVERSIONS = ["inchesToMeters", "feetToMeters", "lbsToKilograms", "degreesToRadians", "rotationsToRadians", "rotationsPerMinuteToRadiansPerSecond"];

/** `units.inchesToMeters(x)` and the other wpimath conversions, spelled as the evaluator reads them. */
function pythonInitializer(text: string): string {
  return text.replace(new RegExp(`\\b(?:(?:wpimath\\.)?units\\.)?(${PYTHON_CONVERSIONS.join("|")})\\s*\\(`, "g"), "Units.$1(");
}

/**
 * Numeric assignments at module level and directly in class bodies of a
 * RobotPy module. Names starting with `_` are private, as are the members of
 * a class whose name does.
 */
export function catalogPythonConstants(source: string, path: string): RobotConstantCatalog {
  if (source.length > MAX_SOURCE) throw new Error("Constants files must be smaller than 1 MB.");
  // comments and string contents are blanked; a numeric initializer has neither.
  const lines = sourceMask(source.replace(/\r\n?/g, "\n"), "python").code.split("\n");
  const fields: Field[] = [];
  /** open class bodies: the class name and its header's indent, then its body's once a body line is seen. */
  const classes: { name: string; indent: number; body: number | null }[] = [];
  let skipping: number | null = null;
  for (let index = 0; index < lines.length; index++) {
    const line = lines[index];
    if (!line.trim()) continue;
    const indent = line.length - line.trimStart().length;
    if (skipping !== null) {
      if (indent > skipping) continue;
      skipping = null;
    }
    while (classes.length) {
      const last = classes.at(-1)!;
      if (last.body === null ? indent > last.indent : indent >= last.body) break;
      classes.pop();
    }
    const open = classes.at(-1);
    if (open && open.body === null) open.body = indent;
    if (indent !== (open ? open.body : 0)) continue;
    const declared = /^\s*class\s+([A-Za-z_]\w*)\b[^:]*:\s*$/.exec(line);
    if (declared) { classes.push({ name: declared[1], indent, body: null }); continue; }
    if (/^\s*(?:async\s+)?def\b|^\s*@/.test(line)) { skipping = indent; continue; }
    const assignment = /^\s*([A-Za-z_]\w*)\s*(?::\s*([\w.]+(?:\[[^\]=]*\])?))?\s*=(?!=)\s*/.exec(line);
    if (!assignment) continue;
    // a value in brackets may continue on the next lines.
    let end = index, depth = 0;
    const balance = (part: string) => { for (const ch of part) depth += "([{".includes(ch) ? 1 : ")]}".includes(ch) ? -1 : 0; };
    balance(line.slice(assignment[0].length));
    while (depth > 0 && end + 1 < lines.length) balance(lines[++end]);
    const initializer = [line.slice(assignment[0].length), ...lines.slice(index + 1, end + 1)].map((part) => part.trim()).join(" ").trim();
    index = end;
    const hint = assignment[2]?.split(".").at(-1) ?? "";
    const scale = PYTHON_HINTS[hint];
    const path = [...classes.map((entry) => entry.name), assignment[1]];
    // a name assigned again holds its last value.
    const earlier = fields.findIndex((field) => field.path.join(".") === path.join("."));
    if (earlier >= 0) fields.splice(earlier, 1);
    fields.push({ path, initializer, scale, numeric: !!scale || PYTHON_NUMERIC.has(hint), public: !path.some((part) => part.startsWith("_")) });
    if (fields.length > MAX_FIELDS) throw new Error("Constants files support at most 512 numeric declarations.");
  }
  // a unit hint in Python only annotates a float, so another constant reads the number as written; the
  // hint's conversion to SI applies once, to the constant's own value.
  const { values: written, problems } = resolve(fields, ".", (field, aliases) => {
    // the evaluator reads `//` as a comment, so floor division would lose its divisor.
    if (field.initializer.includes("//")) throw new Error("Floor division is not supported in constants.");
    return evaluateConfigNumber(pythonInitializer(field.initializer), aliases, {}, new Set(), "python");
  });
  const values = new Map([...written].map(([field, value]) => [field, field.scale ? value * field.scale.factor : value]));
  const module = pythonModule(path);
  return catalogOf(fields, values, problems, module, module.split(".").at(-1) ?? module, true);
}

/** a factor spelled as a floating-point literal, so `3_m / 2` divides as the units library does, not as integers. */
const real = (factor: number) => Number.isInteger(factor) ? factor.toFixed(1) : String(factor);

/** `2_in`, `units::inch_t{2}` and `units::meter_t(1.5)` as plain SI arithmetic. */
function cppInitializer(text: string): { text: string; scale?: UnitScale } {
  let scale: UnitScale | undefined;
  let result = text.replace(/((?:\d+\.?\d*|\.\d+)(?:[eE][+-]?\d+)?)_([A-Za-z_]+)\b/g, (match, number: string, suffix: string) => {
    const unit = CPP_LITERALS[suffix];
    if (!unit) return match;
    scale ??= unit;
    return `(${number} * ${real(unit.factor)})`;
  });
  for (;;) {
    const call = /\b(?:units::)?(?:[a-z_]+::)?([a-z_]+)_t\s*[{(]/.exec(result);
    const unit = call && CPP_TYPES[call[1]];
    if (!call || !unit) break;
    const open = call.index + call[0].length - 1, close = result[open] === "{" ? "}" : ")";
    let depth = 0, end = open;
    for (; end < result.length; end++) {
      if (result[end] === result[open]) depth++;
      else if (result[end] === close && --depth === 0) break;
    }
    if (end >= result.length) break;
    scale ??= unit;
    result = `${result.slice(0, call.index)}((${result.slice(open + 1, end)}) * ${real(unit.factor)})${result.slice(end + 1)}`;
  }
  return { text: result, scale };
}

/**
 * Lines inside a preprocessor condition, other than an include guard
 * (`#ifndef NAME` followed by `#define NAME`, with no `#else`).
 */
function conditionalLinesOf(code: string): Set<number> {
  const lines = code.split("\n"), marked = new Set<number>();
  const stack: { guard: boolean }[] = [];
  lines.forEach((line, index) => {
    const directive = /^\s*#\s*(\w+)\s*(\w*)/.exec(line);
    if (directive?.[1].startsWith("if")) {
      const next = lines.slice(index + 1).find((entry) => entry.trim());
      stack.push({ guard: directive[1] === "ifndef" && !!next && new RegExp(`^\\s*#\\s*define\\s+${directive[2]}\\b`).test(next) });
    } else if (directive && (directive[1] === "else" || directive[1] === "elif") && stack.length) stack[stack.length - 1].guard = false;
    else if (directive?.[1] === "endif") stack.pop();
    else if (stack.some((entry) => !entry.guard)) marked.add(index);
  });
  return marked;
}

const CPP_QUALIFIERS = /^\s*(?:(?:static|inline|constexpr|const|constinit)\s+)+/;

/**
 * Numeric constants a C++ header declares in namespaces, classes and structs:
 * `constexpr`, `const` and `static constexpr` members of a numeric or units
 * library type. Members a class keeps private or protected are private.
 */
export function catalogCppConstants(source: string, path: string): RobotConstantCatalog {
  if (source.length > MAX_SOURCE) throw new Error("Constants files must be smaller than 1 MB.");
  // comments, strings and preprocessor lines are blanked; lines inside a condition other than an include guard are marked.
  const masked = sourceMask(source.replace(/\r\n?/g, "\n"), "cpp").code;
  const conditionalLines = conditionalLinesOf(masked);
  const code = masked.replace(/^[ \t]*#.*$/gm, (line) => " ".repeat(line.length));
  const lineAt = (offset: number) => code.slice(0, offset).split("\n").length - 1;
  interface Scope { names: string[]; kind: "namespace" | "class" | "block"; public: boolean }
  const stack: Scope[] = [], fields: Field[] = [];
  let start = 0;
  for (let offset = 0; offset < code.length; offset++) {
    const ch = code[offset];
    if (ch === "{") {
      const header = code.slice(start, offset);
      const container = stack.at(-1)?.kind !== "block";
      const namespace = /\bnamespace\s*([A-Za-z_]\w*(?:\s*::\s*[A-Za-z_]\w*)*)?\s*$/.exec(header);
      const type = /\b(class|struct)\s+([A-Za-z_]\w*)\b[^;{}()]*$/.exec(header);
      if (container && !namespace && !type && CPP_QUALIFIERS.test(header) && !/\)[\s\w]*$/.test(header)) {
        // a brace initializer belongs to the declaration it is in.
        let depth = 0, end = offset;
        for (; end < code.length; end++) {
          if (code[end] === "{") depth++;
          else if (code[end] === "}" && --depth === 0) break;
        }
        offset = end;
        continue;
      }
      if (container && namespace) stack.push({ names: (namespace[1] ?? "").split("::").map((part) => part.trim()).filter(Boolean), kind: "namespace", public: true });
      else if (container && type) stack.push({ names: [type[2]], kind: "class", public: type[1] === "struct" });
      else stack.push({ names: [], kind: "block", public: false });
      start = offset + 1;
    } else if (ch === "}") {
      if (!stack.pop()) throw new Error("The constants file has unmatched braces.");
      if (code[offset + 1] === ";") offset++;
      start = offset + 1;
    } else if (ch === ":" && code[offset + 1] !== ":" && code[offset - 1] !== ":") {
      const access = /^\s*(public|private|protected)\s*$/.exec(code.slice(start, offset));
      const scope = stack.at(-1);
      if (access && scope?.kind === "class") { scope.public = access[1] === "public"; start = offset + 1; }
    } else if (ch === ";") {
      const statement = code.slice(start, offset);
      const statementLine = lineAt(start + statement.length - statement.trimStart().length);
      start = offset + 1;
      if (stack.at(-1)?.kind === "block") continue;
      const declaration = /^\s*((?:(?:static|inline|constexpr|const|constinit)\s+)+)((?:[A-Za-z_]\w*\s*::\s*)*[A-Za-z_]\w*(?:\s+[A-Za-z_]\w*)*?)\s+([A-Za-z_]\w*)\s*(=|\{)/.exec(statement);
      if (!declaration || !/\b(?:constexpr|const)\b/.test(declaration[1])) continue;
      const type = declaration[2].replace(/\s+/g, " ").trim();
      const unitType = /^(?:units::)?(?:[a-z_]+::)?([a-z_]+)_t$/.exec(type);
      const scale = unitType ? CPP_TYPES[unitType[1]] : undefined;
      if (!scale && !CPP_NUMERIC.test(type)) continue;
      let initializer = statement.slice(declaration[0].length).trim();
      if (declaration[4] === "{") initializer = initializer.replace(/\}\s*$/, "");
      fields.push({ path: [...stack.flatMap((entry) => entry.names), declaration[3]], initializer: initializer.trim(), scale, numeric: true,
        public: stack.every((entry) => entry.public), integral: !scale && !/\b(?:double|float)\b/.test(type),
        conditional: conditionalLines.has(statementLine) });
      if (fields.length > MAX_FIELDS) throw new Error("Constants files support at most 512 numeric declarations.");
    }
  }
  if (stack.length) throw new Error("The constants file has unmatched braces.");
  const { values, problems } = resolve(fields, "::", (field, aliases, integers) => {
    const converted = cppInitializer(field.initializer);
    // other unit constants hold SI values, and a units-library conversion between them cannot be followed here.
    if (field.scale && /(?<![\w.])[A-Za-z_]\w*/.test(converted.text)) throw new Error("A unit constant that uses other constants is not supported.");
    const value = evaluateConfigNumber(converted.text, aliases, integers, new Set(), "cpp");
    // a unit literal already converted the value; a bare number is in the declared type's unit.
    if (field.scale) return converted.scale ? value : value * field.scale.factor;
    return field.integral ? Math.trunc(value) : value;
  });
  return catalogOf(fields, values, problems, "", path.split(/[\\/]/).at(-1)!.replace(/\.\w+$/, ""));
}
