// stand-in libraries for the robot-project build test. The test checks where
// generated code goes, not the library's API (the Setlist and API parity
// tests do that), so each stand-in accepts any call the generated code makes
// and declares exactly the names that code uses. What still fails is what a
// robot build would reject for placement: a statement at class scope, a
// member the constructor cannot see, a name robot code never declared, a
// missing import or include, or a header defined twice in one translation
// unit. The Python stand-in for WPILib 2027 is the exception: it has only the
// modules, wpimath names and class members RobotPy 2027 has
// (robotpy2027Names.json), so a 2026 spelling fails there as it does on a robot.
import { readFileSync } from "node:fs";
import { join } from "node:path";
import type { WpilibYear } from "../code/wpilibNames";
import robotpy2027 from "./robotpy2027Names.json";

const unique = <T,>(items: Iterable<T>) => [...new Set(items)];
const withoutStrings = (source: string) => source.replace(/"(?:\\.|[^"\\])*"/g, '""').replace(/\/\/[^\n]*|\/\*[\s\S]*?\*\//g, "");

/** C++: one permissive type, `Any`, stands for every Tempo, WPILib and units name. */
export function cppStandins(sources: readonly string[]): Record<string, string> {
  const code = withoutStrings(sources.join("\n"));
  // what follows a qualified name says what it is: a call, a scope, a declared type, or a value.
  const qualified = [...code.matchAll(/::\s*([A-Za-z_]\w*)(?=\s*(\(|::|[&*{]|[A-Za-z_])|)/g)];
  const statics = unique(qualified.filter((match) => match[2] === "(" && match[1] !== "CommandPtr").map((match) => match[1]));
  const nested = unique(qualified.filter((match) => match[1] === "CommandPtr" || match[2] !== undefined && match[2] !== "(").map((match) => match[1]))
    .filter((name) => !statics.includes(name));
  const constants = unique(qualified.filter((match) => !match[2]).map((match) => match[1]))
    .filter((name) => !statics.includes(name) && !nested.includes(name));
  const members = unique([...code.matchAll(/(?:\.|->)\s*([A-Za-z_]\w*)\s*\(/g)].map((match) => match[1])).filter((name) => !statics.includes(name));
  const method = (name: string, kind: "static Any" | "Any&") => `  template <class... A> ${kind} ${name}(A&&...)${kind === "Any&" ? " { return *this; }" : " { return {}; }"}
  template <class... A> ${kind} ${name}(std::initializer_list<Any>, A&&...)${kind === "Any&" ? " { return *this; }" : " { return {}; }"}`;
  const tempoNames = unique([...code.matchAll(/\btempo::([A-Za-z_]\w*)/g)].map((match) => match[1]));
  const frcNames = unique([...code.matchAll(/\bfrc2?::([A-Za-z_]\w*)/g)].map((match) => match[1]));
  const wpiMathNames = unique([...code.matchAll(/\bwpi::math::([A-Za-z_]\w*)/g)].map((match) => match[1]));
  const standin = `#pragma once
#include <functional>
#include <initializer_list>
namespace standin {
struct Any {
  // a user-provided destructor, as the real types have, so an unused definition is not a warning.
  Any() {}
  Any(const Any&) {}
  Any& operator=(const Any&) { return *this; }
  ~Any() {}
  template <class... A> Any(A&&...) {}
  template <class... A> Any operator()(A&&...) const { return {}; }
  Any get() const { return {}; }
${nested.map((name) => `  using ${name} = Any;`).join("\n")}
${constants.map((name) => `  static constexpr int ${name} = 0;`).join("\n")}
${statics.map((name) => method(name, "static Any")).join("\n")}
${statics.includes("configure") ? "  // the setup call ends with its braced requirements.\n  template <class A, class B, class C, class D> static Any configure(A&&, B&&, C&&, D&&, const Any&, std::initializer_list<Any>) { return {}; }" : ""}
${members.filter((name) => name !== "get").map((name) => method(name, "Any&")).join("\n")}
};
}
namespace tempo { ${tempoNames.map((name) => `using ${name} = ::standin::Any;`).join(" ")} }
namespace frc { ${frcNames.map((name) => `using ${name} = ::standin::Any;`).join(" ")} }
namespace units {
using meter_t = double;
using second_t = double;
struct degree_t { double number; degree_t(double value) : number(value) {} operator double() const { return number; } };
struct radian_t { double number; radian_t(double value) : number(value) {} radian_t(degree_t value) : number(value.number * 0.017453292519943295) {} double value() const { return number; } operator double() const { return number; } };
}
// 2027 spells the same names under \`wpi::\`.
namespace wpi { namespace math { ${wpiMathNames.map((name) => `using ${name} = ::standin::Any;`).join(" ")} } namespace units = ::units; }
constexpr double operator""_m(long double value) { return static_cast<double>(value); }
constexpr double operator""_deg(long double value) { return static_cast<double>(value); }
constexpr double operator""_rad(long double value) { return static_cast<double>(value); }
#define TEMPO_COMMAND ::tempo::wpilib::commands::CommandPtr
#define TEMPO_SENSOR ::std::function<bool()>
`;
  const headers = unique([...code.matchAll(/#include\s*<((?:tempo|frc2?|units|wpi)\/[^>]+)>/g)].map((match) => match[1]));
  return { "standin/standin.h": standin, ...Object.fromEntries(headers.map((header) => [`standin/${header}`, "#pragma once\n#include \"standin.h\"\n"])) };
}

/** Java: each name a file imports, or reaches through a wildcard import, becomes a stand-in
 *  in that file's package for it. Types a declaration names are interfaces that one class,
 *  `standin.All`, implements, so every chain result can be assigned to them; constructed
 *  types are classes. */
interface JavaType { kind: "interface" | "class" | "annotation"; statics: Set<string>; fields: Set<string>; nested: Map<string, JavaType> }

const javaType = (): JavaType => ({ kind: "interface", statics: new Set(), fields: new Set(), nested: new Map() });

function javaFileTypes(code: string, into: Map<string, JavaType>, instance: Set<string>, projectTypes: ReadonlySet<string>): void {
  const bare = withoutStrings(code.replace(/^\s*(?:package|import)\b[^\n]*$/gm, ""));
  const explicit = new Map<string, string>(), javaImported = new Set<string>(), staticFields = new Map<string, Set<string>>();
  let wildcard: string | null = null, wildcardStatic: string | null = null;
  for (const [, isStatic, path] of code.matchAll(/^\s*import\s+(static\s+)?([\w.]+(?:\.\*)?);/gm)) {
    const parts = path.split(".");
    if (path.startsWith("java.")) { javaImported.add(parts.at(-1)!); continue; }
    if (isStatic) {
      const owner = parts.slice(0, -1).join(".");
      if (parts.at(-1) === "*") wildcardStatic = owner;
      else staticFields.set(owner, (staticFields.get(owner) ?? new Set()).add(parts.at(-1)!));
    } else if (parts.at(-1) === "*") wildcard = parts.slice(0, -1).join(".");
    else explicit.set(parts.at(-1)!, path);
  }
  const skip = new Set(["String", "Object", "Override", "Math", "RobotContainer", "Drivetrain", "FieldPoses", ...javaImported, ...projectTypes]);
  const staticNames = new Set([...staticFields.values()].flatMap((fields) => [...fields]));
  const qualify = (name: string) => explicit.get(name) ?? `${wildcard ?? "standin"}.${name}`;
  const typeAt = (qualified: string) => into.get(qualified) ?? into.set(qualified, javaType()).get(qualified)!;
  for (const [owner, fields] of staticFields) fields.forEach((field) => typeAt(owner).fields.add(field));
  for (const path of explicit.values()) if (!projectTypes.has(path.split(".").at(-1)!)) typeAt(path);
  for (const [, name] of bare.matchAll(/@([A-Z]\w*)/g)) typeAt(qualify(name)).kind = "annotation";
  for (const [, name] of bare.matchAll(/\bnew\s+([A-Z]\w*)/g)) typeAt(qualify(name)).kind = "class";
  for (const [, name] of bare.matchAll(/\.\s*([a-z]\w*)\s*\(/g)) instance.add(name);
  for (const match of bare.matchAll(/(?<![\w.@])([A-Z]\w*)((?:\s*\.\s*[A-Za-z_]\w*)*)(\s*\()?/g)) {
    const head = match[1];
    if (skip.has(head) || staticNames.has(head)) continue;
    if (wildcardStatic && !explicit.has(head) && !match[3] && match[2] && !wildcard) { typeAt(wildcardStatic).fields.add(head); continue; }
    let owner = typeAt(qualify(head));
    const segments = match[2].split(".").map((part) => part.trim()).filter(Boolean);
    for (const [index, segment] of segments.entries()) {
      const last = index === segments.length - 1;
      if (last && match[3]) owner.statics.add(segment);
      else if (!last && /^[A-Z]/.test(segment)) owner = owner.nested.get(segment) ?? owner.nested.set(segment, javaType()).get(segment)!;
      else { owner.fields.add(segment); break; }
    }
  }
  if (wildcardStatic) typeAt(wildcardStatic);
}

export function javaStandins(sources: readonly string[]): Record<string, string> {
  const types = new Map<string, JavaType>(), instance = new Set<string>();
  const projectTypes = new Set(sources.flatMap((source) => [...source.matchAll(/\bclass\s+(\w+)/g)].map((match) => match[1])));
  for (const source of sources) javaFileTypes(source, types, instance, projectTypes);
  const members = (type: JavaType, indent: string): string => [
    ...[...type.statics].map((name) => `${indent}${type.kind === "class" ? "public " : ""}static standin.All ${name}(Object... a) { return null; }`),
    ...[...type.fields].map((name) => `${indent}${type.kind === "class" ? "public static " : ""}standin.All ${name} = null;`),
    ...[...type.nested].map(([name, inner]) => `${indent}${type.kind === "class" ? "public " : ""}interface ${name} {\n${members(inner, `${indent}  `)}\n${indent}}`),
  ].join("\n");
  // a condition may be a lambda, which needs a functional parameter.
  const chainOf = (statics: ReadonlySet<string> = new Set()) => [...instance].filter((name) => !statics.has(name))
    .map((name) => `  public standin.All ${name}(Object... a) { return null; }
  public standin.All ${name}(java.util.function.BooleanSupplier condition, Object... a) { return null; }`).join("\n");
  const chain = chainOf();
  // a config builder's calls return the builder, so a chain of them keeps its declared type.
  const ownChain = (name: string, statics: ReadonlySet<string>) => [...instance].filter((method) => !statics.has(method))
    .map((method) => `  public ${name} ${method}(Object... a) { return this; }
  public ${name} ${method}(java.util.function.BooleanSupplier condition, Object... a) { return this; }`).join("\n");
  const files: Record<string, string> = {};
  const interfaces: string[] = [];
  let base: string | null = null;
  for (const [qualified, type] of types) {
    const parts = qualified.split("."), name = parts.at(-1)!, pkg = parts.slice(0, -1).join(".");
    const path = `${parts.join("/")}.java`;
    if (type.kind === "annotation") files[path] = `package ${pkg};\npublic @interface ${name} {}\n`;
    else if (name === "Tempo") files[path] = `package ${pkg};\npublic interface Tempo {\n  static void configure(java.util.function.Supplier<?> pose, java.util.function.Consumer<?> reset, java.util.function.Supplier<?> speeds, java.util.function.Consumer<?> drive, Object config, Object subsystem) {}\n}\n`;
    else if (type.kind === "class") {
      // the Setlist a chain step returns is the one class every result extends; a name it
      // also calls statically, `Setlist.named(...)`, stays static only.
      if (name === "Setlist") base = qualified;
      files[path] = `package ${pkg};\npublic class ${name} {\n  public ${name}(Object... a) {}\n${name === "Setlist" ? chainOf(type.statics) : ownChain(name, type.statics)}\n${members(type, "  ")}\n}\n`;
    } else { files[path] = `package ${pkg};\npublic interface ${name} {\n${members(type, "  ")}\n}\n`; interfaces.push(qualified); }
  }
  files["standin/All.java"] = `package standin;\npublic class All ${base ? `extends ${base} ` : ""}${interfaces.length ? `implements ${interfaces.join(", ")} ` : ""}{\n${base ? chainOf(types.get(base)!.statics) : chain}\n}\n`;
  return files;
}

/** the RobotPy 2027 release the stand-in follows: the one generated code is written for when a project names none. */
const ROBOTPY_2027 = "2027.0.0a8" satisfies keyof typeof robotpy2027.releases;

/** Python: `tempo` and `tempo.wpi` export the names their real `__all__` lists. For 2026 the
 *  WPILib and commands2 modules answer any attribute, and every exported name is a permissive
 *  object. For 2027, `wpimath` is one module with the recorded names, and each recorded class
 *  answers only its recorded members. */
export function pythonStandin(repo: string, year: WpilibYear = "2026"): string {
  const recorded = robotpy2027.releases[ROBOTPY_2027];
  const wpilib = year === "2027" ? `for name in ("commands2", "wpilib"):
    module(name)
class Recorded(type):
    def __getattr__(cls, name):
        if name not in cls.members:
            raise AttributeError(f"RobotPy ${ROBOTPY_2027} has no {cls.__name__}.{name}")
        return lambda *args, **kwargs: cls()
def recorded(name, members):
    def missing(self, attribute):
        if attribute not in members:
            raise AttributeError(f"RobotPy ${ROBOTPY_2027} has no {name}.{attribute}")
        return lambda *args, **kwargs: type(self)()
    return Recorded(name, (), {"members": members, "__init__": lambda self, *args, **kwargs: None, "__getattr__": missing})
members = ${JSON.stringify(recorded.members)}
wpimath = types.ModuleType("wpimath")
for item in ${JSON.stringify(recorded.wpimath)}:
    setattr(wpimath, item, recorded(item, members[item]) if item in members else Any())
sys.modules["wpimath"] = wpimath
` : `for name in ("commands2", "wpimath", "wpimath.geometry", "wpimath.system", "wpimath.system.plant", "wpilib"):
    module(name)
`;
  const exports = (file: string) => JSON.stringify([...readFileSync(join(repo, file), "utf8")
    .match(/__all__\s*=\s*\[([\s\S]*?)\]/)![1].matchAll(/"(\w+)"/g)].map((match) => match[1]));
  return `import sys, types
class Any:
    def __init__(self, *args, **kwargs): pass
    def __call__(self, *args, **kwargs): return Any()
    def __getattr__(self, name): return Any()
def module(name, names=None):
    value = types.ModuleType(name)
    if names is None:
        value.__getattr__ = lambda attribute: Any()
    else:
        value.__all__ = names
        for item in names:
            setattr(value, item, (lambda supplied: supplied) if item in ("tempo_command", "tempo_sensor") else Any())
    sys.modules[name] = value
    return value
module("tempo", ${exports("python/tempo/__init__.py")})
module("tempo.wpi", ${exports("python/tempo/wpi/__init__.py")})
${wpilib}`;
}
