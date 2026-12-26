import { sourceMask } from "../../code/existing";
import { evaluateConfigNumber } from "../sync/configSource";

export interface RobotConstant {
  name: string;
  expression: string;
  initializer: string;
  /** the value in SI, which a binding made on the Robot screen takes. */
  value?: number;
  type: string;
  unit?: string;
  problem?: string;
  /**
   * The factor from the number the constant holds in code to `value`, where
   * its unit is only stated beside it: a Python unit hint annotates a plain
   * float, so code that names the constant gets `value / statedFactor`.
   */
  statedFactor?: number;
}

export interface RobotConstantCatalog {
  className: string;
  packageName: string;
  constants: RobotConstant[];
  /** resolved constants generated code cannot reference, because they are private. */
  privateConstants?: Pick<RobotConstant, "name" | "type" | "value" | "unit">[];
}

interface MeasureType { unit: string; canonical: string; scales: Readonly<Record<string, number>> }
const MEASURES: Record<string, MeasureType> = {
  Distance: { unit: "m", canonical: "Meters", scales: { Meters: 1, Inches: 0.0254, Feet: 0.3048, Centimeters: 0.01, Millimeters: 0.001 } },
  Mass: { unit: "kg", canonical: "Kilograms", scales: { Kilograms: 1, Pounds: 0.45359237, Grams: 0.001 } },
  LinearVelocity: { unit: "m/s", canonical: "MetersPerSecond", scales: { MetersPerSecond: 1, FeetPerSecond: 0.3048, InchesPerSecond: 0.0254 } },
  LinearAcceleration: { unit: "m/s^2", canonical: "MetersPerSecondPerSecond", scales: { MetersPerSecondPerSecond: 1, FeetPerSecondPerSecond: 0.3048 } },
  AngularVelocity: { unit: "rad/s", canonical: "RadiansPerSecond", scales: { RadiansPerSecond: 1, DegreesPerSecond: Math.PI / 180, RotationsPerSecond: 2 * Math.PI, RPM: Math.PI / 30 } },
  AngularAcceleration: { unit: "rad/s^2", canonical: "RadiansPerSecondPerSecond", scales: { RadiansPerSecondPerSecond: 1, DegreesPerSecondPerSecond: Math.PI / 180, RotationsPerSecondPerSecond: 2 * Math.PI } },
  Current: { unit: "A", canonical: "Amps", scales: { Amps: 1, Milliamps: 0.001 } },
  Angle: { unit: "rad", canonical: "Radians", scales: { Radians: 1, Degrees: Math.PI / 180, Rotations: 2 * Math.PI } },
  Time: { unit: "s", canonical: "Seconds", scales: { Seconds: 1, Milliseconds: 0.001, Minutes: 60 } },
  Voltage: { unit: "V", canonical: "Volts", scales: { Volts: 1, Millivolts: 0.001 } },
  MomentOfInertia: { unit: "kg*m^2", canonical: "KilogramSquareMeters", scales: { KilogramSquareMeters: 1 } },
};
const NUMERIC_TYPES = new Set(["double", "float", "int", "long", "short", "byte"]);

interface ClassScope { path: string[]; public: boolean; kind: string; parent?: ClassScope; topLevel: boolean }
interface Block { scope?: ClassScope }
interface ConstantField { name: string; type: string; initializer: string; scope: ClassScope; public: boolean; measure?: MeasureType }

function conflictingNames(source: string): Set<string> {
  const code = sourceMask(source, "java").code, conflicts = new Set<string>();
  const owners = new Map<string, string[]>([["Math", ["java.lang.Math"]],
    ["Units", ["edu.wpi.first.math.util.Units", "org.wpilib.math.util.Units", "edu.wpi.first.units.Units", "org.wpilib.units.Units"]],
    ["UnitConversions", ["org.wpilib.math.util.UnitConversions"]]]);
  for (const [type, measure] of Object.entries(MEASURES)) {
    owners.set(type, [`edu.wpi.first.units.measure.${type}`, `org.wpilib.units.measure.${type}`]);
    for (const unit of Object.keys(measure.scales)) owners.set(unit, [`edu.wpi.first.units.Units.${unit}`, `org.wpilib.units.Units.${unit}`]);
  }
  for (const match of code.matchAll(/\bimport\s+(?:static\s+)?([\w.$]+)\s*;/g)) {
    const name = match[1].split(".").at(-1)!;
    if (owners.has(name) && !owners.get(name)!.includes(match[1])) conflicts.add(name);
  }
  for (const name of owners.keys()) {
    if (new RegExp(`\\b(?:class|interface|enum|record)\\s+${name}\\b`).test(code)) conflicts.add(name);
  }
  return conflicts;
}

function qualified(packageName: string, path: readonly string[]): string {
  return [...(packageName ? [packageName] : []), ...path].join(".");
}

function fieldsIn(source: string): { classes: ClassScope[]; fields: ConstantField[]; packageName: string; unitsNamespace: string } {
  if (source.length > 1_000_000) throw new Error("Constants files must be smaller than 1 MB.");
  const code = sourceMask(source, "java").code;
  if (/\\u+[\da-fA-F]{4}/.test(code)) throw new Error("Java Unicode escapes outside literals must be expanded before reading constants.");
  const packageName = /\bpackage\s+([A-Za-z_$][\w$]*(?:\.[A-Za-z_$][\w$]*)*)\s*;/.exec(code)?.[1] ?? "";
  const unitsNamespace = /\bimport\s+(?:static\s+)?org\.wpilib\.units\./.test(code) ? "org.wpilib.units.Units" : "edu.wpi.first.units.Units";
  const classes: ClassScope[] = [], fields: ConstantField[] = [], stack: Block[] = [];
  let statementStart = 0;
  for (let offset = 0; offset < code.length; offset++) {
    const ch = code[offset];
    if (ch === "{") {
      const header = code.slice(statementStart, offset);
      const declaration = /\b(class|interface|enum|record)\s+([A-Za-z_$][\w$]*)\b[^;{}]*$/.exec(header);
      const parent = stack.at(-1)?.scope;
      let scope: ClassScope | undefined;
      if (declaration && (!stack.length || parent)) {
        scope = { path: [...(parent?.path ?? []), declaration[2]], parent, kind: declaration[1], topLevel: !stack.length,
          public: (!parent || parent.public) && (/\bpublic\b/.test(header.slice(0, declaration.index)) || parent?.kind === "interface") };
        classes.push(scope);
      }
      stack.push({ scope });
      statementStart = offset + 1;
    } else if (ch === "}") {
      if (!stack.length) throw new Error("The constants file has unmatched braces.");
      stack.pop();
      statementStart = offset + 1;
    } else if (ch === ";") {
      const scope = stack.at(-1)?.scope;
      if (scope) {
        const statement = code.slice(statementStart, offset);
        const declaration = /^\s*((?:(?:public|protected|private|static|final|transient|volatile)\s+)*)((?:[A-Za-z_$][\w$]*\.)*[A-Za-z_$][\w$]*(?:\s*<[^;=]+>)?)\s+([A-Za-z_$][\w$]*)\s*=\s*/.exec(statement);
        if (declaration && (scope.kind === "interface" || /\bstatic\b/.test(declaration[1]) && /\bfinal\b/.test(declaration[1]))) {
          const type = declaration[2].replace(/\s/g, ""), simpleType = type.split(".").at(-1)!;
          const measure = MEASURES[simpleType];
          if (measure || NUMERIC_TYPES.has(simpleType)) {
            const initializer = source.slice(statementStart + declaration[0].length, offset).trim();
            fields.push({ name: declaration[3], type, initializer, scope, measure,
              public: scope.public && (scope.kind === "interface" || /\bpublic\b/.test(declaration[1])) });
            if (fields.length > 512) throw new Error("Constants files support at most 512 numeric declarations.");
          }
        }
      }
      statementStart = offset + 1;
    }
  }
  if (stack.length) throw new Error("The constants file has unmatched braces.");
  return { classes, fields, packageName, unitsNamespace };
}

function aliasesFor(field: ConstantField, fields: ConstantField[], values: ReadonlyMap<ConstantField, number>, packageName: string,
  unitsNamespace: string): { values: Record<string, number>; integers: Record<string, boolean>; floats: Set<string> } {
  const aliases: Record<string, number> = Object.create(null);
  const integers: Record<string, boolean> = Object.create(null);
  const floats = new Set<string>();
  const assign = (name: string, candidate: ConstantField) => {
    const value = values.get(candidate);
    const expressions = [name];
    if (candidate.measure) {
      for (const unit of Object.keys(candidate.measure.scales)) {
        expressions.push(`${name}.in(${unit})`, `${name}.in(${unitsNamespace}.${unit})`);
      }
    }
    for (const expression of expressions) {
      if (value === undefined) { delete aliases[expression]; delete integers[expression]; floats.delete(expression); continue; }
      const unit = /\.in\((?:[\w.]+\.)?([\w]+)\)$/.exec(expression)?.[1];
      aliases[expression] = unit ? value / candidate.measure!.scales[unit] : value;
      integers[expression] = !candidate.measure && ["int", "long", "short", "byte"].includes(candidate.type);
      if (candidate.type === "float") floats.add(expression); else floats.delete(expression);
    }
  };
  for (const candidate of fields) {
    assign(qualified(packageName, [...candidate.scope.path, candidate.name]), candidate);
    assign([...candidate.scope.path, candidate.name].join("."), candidate);
  }
  for (let depth = 1; depth <= field.scope.path.length; depth++) {
    const prefix = field.scope.path.slice(0, depth).join(".") + ".";
    for (const candidate of fields) {
      const path = [...candidate.scope.path, candidate.name].join(".");
      if (path.startsWith(prefix)) assign(path.slice(prefix.length), candidate);
    }
  }
  return { values: aliases, integers, floats };
}

function evaluateField(field: ConstantField, aliases: Readonly<Record<string, number>>, integers: Readonly<Record<string, boolean>>,
  floats: ReadonlySet<string>): number {
  const initializer = sourceMask(field.initializer, "java").code.trim();
  if (!field.measure) {
    const result = evaluateConfigNumber(field.initializer, aliases, integers, floats);
    const bounds: Record<string, [number, number]> = { byte: [-128, 127], short: [-32768, 32767], int: [-2147483648, 2147483647], long: [Number.MIN_SAFE_INTEGER, Number.MAX_SAFE_INTEGER] };
    if (bounds[field.type] && (!Number.isInteger(result) || result < bounds[field.type][0] || result > bounds[field.type][1])) {
      throw new Error("The integer initializer is outside its supported exact range.");
    }
    return field.type === "float" ? Math.fround(result) : result;
  }
  if (Object.hasOwn(aliases, initializer.replace(/\s/g, ""))) return aliases[initializer.replace(/\s/g, "")];
  const factory = /^(?:(?:edu\.wpi\.first|org\.wpilib)\.units\.Units\.)?([A-Za-z_]\w*)\s*\.\s*of\s*\(([\s\S]*)\)$/.exec(initializer);
  if (!factory || !Object.hasOwn(field.measure.scales, factory[1])) {
    throw new Error("The measure needs a supported unit factory or a resolved measure constant.");
  }
  return evaluateConfigNumber(factory[2], aliases, integers, floats) * field.measure.scales[factory[1]];
}

/** Public scalar constants retain Java references; private numeric dependencies are read only. */
export function catalogRobotConstants(source: string): RobotConstantCatalog {
  const { classes, fields, packageName, unitsNamespace } = fieldsIn(source);
  const conflicts = conflictingNames(source);
  const roots = classes.filter((scope) => scope.topLevel && scope.public);
  if (roots.length !== 1) throw new Error("The constants file must declare one public top-level class or interface.");
  const root = roots[0];
  const names = new Set<string>();
  const duplicated = new Set<ConstantField>();
  for (const field of fields) {
    const name = [...field.scope.path, field.name].join(".");
    if (names.has(name)) fields.filter((candidate) => [...candidate.scope.path, candidate.name].join(".") === name).forEach((entry) => duplicated.add(entry));
    names.add(name);
  }
  const values = new Map<ConstantField, number>(), problems = new Map<ConstantField, string>();
  for (let pass = 0; pass <= fields.length; pass++) {
    let progress = false;
    for (const field of fields) {
      if (duplicated.has(field)) { problems.set(field, "The constant name is duplicated in this class."); continue; }
      if (values.has(field)) continue;
      try {
        const conflicting = [...conflicts].find((name) => new RegExp(`\\b${name}\\b`).test(`${field.type} ${field.initializer}`));
        if (conflicting) throw new Error(`${conflicting} is bound to an unsupported imported or local type.`);
        const aliases = aliasesFor(field, fields, values, packageName, unitsNamespace);
        const value = evaluateField(field, aliases.values, aliases.integers, aliases.floats);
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
  const constants = fields.filter((field) => field.public && field.scope.path[0] === root.path[0]).map((field): RobotConstant => {
    const reference = qualified(packageName, [...field.scope.path, field.name]);
    return { name: [...field.scope.path.slice(1), field.name].join("."), type: field.type, initializer: field.initializer,
      expression: field.measure ? `${reference}.in(${unitsNamespace}.${field.measure.canonical})` : reference,
      ...(field.measure ? { unit: field.measure.unit } : {}), ...(values.has(field) ? { value: values.get(field)! } : { problem: problems.get(field) ?? "The constant cannot be resolved." }) };
  });
  const privateConstants = fields.filter((field) => !field.public && field.scope.path[0] === root.path[0] && values.has(field))
    .map((field) => ({ name: [...field.scope.path.slice(1), field.name].join("."), type: field.type, value: values.get(field)!,
      ...(field.measure ? { unit: field.measure.unit } : {}) }));
  return { className: root.path[0], packageName, constants, ...(privateConstants.length ? { privateConstants } : {}) };
}
