// Which declaration of the connected constants files a name in a robot
// source means, found the way the source's own language finds it: Java by
// its package, imports and static imports; Python by the module's own
// imports; C++ by the headers it includes and unqualified lookup from where
// the config sits, enclosing scopes before using-directives. A name the
// source could mean more than one declaration by, or declares itself, means
// none: read-back shows no value for it rather than a wrong one.
import { sourceMask } from "../../code/existing";
import type { Lang } from "../../planner/types";
import { CONSTRUCTOR } from "./code/chainSyntax";
import { declaresName } from "../sync/sourceImports";
import type { RobotConstant, RobotConstantCatalog } from "./constantCatalog";

/** One connected file as resolution reads it: its path from the constants base, language and catalog. */
export interface ScopeFile { path: string; lang: Lang; catalog: RobotConstantCatalog }

/**
 * The constants a robot source can name, keyed as the source spells them:
 * `values`, what the source's language computes for each, and `references`,
 * the expression of the one declaration each names in the catalog's terms,
 * which a binding stores. `catalog` holds the value of each catalog
 * expression a reference names, as a refresh of the files evaluates them.
 */
export interface SourceConstants { values: Record<string, number>; references: Record<string, string>; catalog: Record<string, number> }

interface Declaration { constant: RobotConstant; value: number; reference: string }

/** spellings with the declarations they may mean; two different ones leave the spelling unresolved. */
class Spellings {
  private readonly found = new Map<string, Declaration | null>();
  add(spelling: string, declaration: Declaration | null): void {
    const prior = this.found.get(spelling);
    if (prior === undefined) this.found.set(spelling, declaration);
    else if (prior !== null && (declaration === null || prior.reference !== declaration.reference)) this.found.set(spelling, null);
  }
  into(result: SourceConstants): void {
    for (const [spelling, declaration] of this.found) {
      if (!declaration) continue;
      result.values[spelling] = declaration.value;
      result.references[spelling] = declaration.reference;
      result.catalog[declaration.constant.expression] = declaration.constant.value!;
    }
  }
}

/** a resolved constant as Java and C++ code gets it: its catalog value under its catalog expression. */
const plain = (constant: RobotConstant): Declaration => ({ constant, value: constant.value!, reference: constant.expression });

/** a resolved Python constant: the number the module holds, which a unit hint only annotates. */
function stated(constant: RobotConstant): Declaration {
  const factor = constant.statedFactor;
  return factor === undefined ? plain(constant)
    : { constant, value: constant.value! / factor, reference: `(${constant.expression} / ${factor})` };
}

const resolved = (catalog: RobotConstantCatalog) => catalog.constants.filter((entry) => entry.value !== undefined);

/**
 * Java: a constant by its full name; `Class.member` where the class is
 * imported by name (first), in the source's package, or imported by
 * wildcard (last); a member imported statically by name, then by wildcard.
 * A class or variable the source declares hides those names.
 */
function javaScope(source: string, files: readonly ScopeFile[], spellings: Spellings): void {
  const code = sourceMask(source, "java").code;
  const packageName = /\bpackage\s+([\w.]+)\s*;/.exec(code)?.[1] ?? "";
  const imports = [...code.matchAll(/\bimport\s+([\w.]+(?:\.\*)?)\s*;/g)].map((match) => match[1]);
  const statics = [...code.matchAll(/\bimport\s+static\s+([\w.]+(?:\.\*)?)\s*;/g)].map((match) => match[1]);
  const declared = new Map<string, boolean>();
  const declares = (name: string) => declared.get(name) ?? declared.set(name, declaresName(source, "java", name)).get(name)!;
  const ranked = new Map<string, { rank: number; declarations: Declaration[] }>();
  const offer = (spelling: string, rank: number, declaration: Declaration) => {
    const entry = ranked.get(spelling);
    if (!entry || rank > entry.rank) ranked.set(spelling, { rank, declarations: [declaration] });
    else if (rank === entry.rank) entry.declarations.push(declaration);
  };
  for (const { catalog } of files) {
    const owner = [catalog.packageName, catalog.className].filter(Boolean).join(".");
    const classRank = imports.includes(owner) ? 3 : packageName === catalog.packageName ? 2 : imports.includes(`${catalog.packageName}.*`) ? 1 : 0;
    for (const constant of resolved(catalog)) {
      const declaration = plain(constant);
      spellings.add(constant.expression, declaration);
      const suffix = constant.expression.slice(owner.length + 1);
      if (classRank && !declares(catalog.className)) offer(`${catalog.className}.${suffix}`, classRank, declaration);
      const member = suffix.split(".")[0];
      const staticRank = statics.includes(`${owner}.${member}`) ? 2 : statics.includes(`${owner}.*`) ? 1 : 0;
      if (staticRank && !declares(member)) offer(suffix, staticRank, declaration);
    }
  }
  for (const [spelling, { declarations }] of ranked) {
    for (const declaration of declarations) spellings.add(spelling, declaration);
  }
}

/** a Python import's module among the connected modules: the one of that exact name, else the one it names by its trailing names. */
function pythonModule(name: string, files: readonly ScopeFile[]): ScopeFile | null | undefined {
  const bare = name.replace(/^\.+/, "");
  if (!bare) return undefined;
  const exact = files.filter((file) => file.catalog.packageName === bare);
  if (exact.length && !name.startsWith(".")) return exact.length === 1 ? exact[0] : null;
  const trailing = files.filter((file) => file.catalog.packageName === bare || file.catalog.packageName.endsWith(`.${bare}`));
  return trailing.length === 1 ? trailing[0] : trailing.length ? null : undefined;
}

/**
 * Python: the module-level imports of the source bind each name: a module
 * imported whole, under an alias, or from its package, and a name imported
 * from a module, under an alias or by `*`. A name the module binds twice, or
 * also assigns, defines or binds in any other form, means none of them.
 */
function pythonScope(source: string, files: readonly ScopeFile[], spellings: Spellings): void {
  const code = sourceMask(source.replace(/\r\n?/g, "\n"), "python").code;
  /** how each name is bound at module level, by plain `import a.b` or otherwise. */
  const bound = new Map<string, { plain: number; other: number }>();
  const bind = (name: string, plainImport: boolean) => {
    const entry = bound.get(name) ?? { plain: 0, other: 0 };
    if (plainImport) entry.plain++; else entry.other++;
    bound.set(name, entry);
  };
  const offers: { name: string; spelling: string; declaration: Declaration | null }[] = [];
  const module = (prefix: string, name: string, file: ScopeFile | null) => {
    if (!file) { offers.push({ name, spelling: prefix, declaration: null }); return; }
    for (const constant of resolved(file.catalog)) offers.push({ name, spelling: `${prefix}.${constant.name}`, declaration: stated(constant) });
  };
  for (const match of code.matchAll(/^import[ \t]+([^\n]+)/gm)) {
    for (const part of match[1].split(",")) {
      const named = /^\s*([\w.]+)(?:\s+as\s+(\w+))?\s*$/.exec(part);
      if (!named) continue;
      const file = pythonModule(named[1], files);
      bind(named[2] ?? named[1].split(".")[0], !named[2]);
      if (file !== undefined) module(named[2] ?? named[1], named[2] ?? named[1].split(".")[0], file);
    }
  }
  for (const match of code.matchAll(/^from[ \t]+(\.*[\w.]*)[ \t]+import[ \t]+(\(([^)]*)\)|[^\n]+)/gm)) {
    for (const part of (match[3] ?? match[2]).split(",")) {
      const named = /^\s*(\*|\w+)(?:\s+as\s+(\w+))?\s*$/.exec(part);
      if (!named) continue;
      const from = pythonModule(match[1], files);
      if (named[1] === "*") {
        if (!from) continue;
        const names = new Set<string>();
        for (const constant of resolved(from.catalog)) {
          if (constant.name.startsWith("_")) continue;
          names.add(constant.name.split(".")[0]);
          offers.push({ name: constant.name.split(".")[0], spelling: constant.name, declaration: stated(constant) });
        }
        for (const name of names) bind(name, false);
        continue;
      }
      const as = named[2] ?? named[1];
      bind(as, false);
      const submodule = pythonModule(`${match[1]}${match[1].endsWith(".") ? "" : "."}${named[1]}`, files);
      if (submodule) { module(as, as, submodule); continue; }
      if (from === undefined) continue;
      if (!from) { offers.push({ name: as, spelling: as, declaration: null }); continue; }
      for (const constant of resolved(from.catalog)) {
        if (constant.name === named[1]) offers.push({ name: as, spelling: as, declaration: stated(constant) });
        else if (constant.name.startsWith(`${named[1]}.`)) offers.push({ name: as, spelling: `${as}${constant.name.slice(named[1].length)}`, declaration: stated(constant) });
      }
    }
  }
  // a module-level assignment, function or class binds its name too.
  for (const match of code.matchAll(/^(?:(\w+)[ \t]*(?::[^=\n]*)?=(?!=)|(?:async[ \t]+)?def[ \t]+(\w+)|class[ \t]+(\w+))/gm)) bind(match[1] ?? match[2] ?? match[3], false);
  for (const { name, spelling, declaration } of offers) {
    const binding = bound.get(name);
    const once = !!binding && (binding.other === 0 || binding.other === 1 && binding.plain === 0);
    spellings.add(spelling, once ? declaration : null);
  }
}

/** a C++ scope open at the config: its names (none for an anonymous namespace or a block) and what it brings in. */
interface CppScope { names: string[]; directives: string[][]; usings: Map<string, string[]>; aliases: Map<string, string[]> }

/** the scopes open at offset `at` of masked C++ code, outermost first, with the using-directives and aliases each holds before `at`. */
function cppScopes(code: string, at: number): CppScope[] {
  const scopes: CppScope[] = [{ names: [], directives: [], usings: new Map(), aliases: new Map() }];
  const open = (names: string[]) => scopes.push({ names, directives: [], usings: new Map(), aliases: new Map() });
  const pattern = /\bnamespace\s+(\w+)\s*=\s*((?:::)?[\w:]+)\s*;|\bnamespace\s*((?:\w+\s*::\s*)*\w+)?\s*\{|\b(?:class|struct|union)\s+(\w+)[^;{}()]*\{|\busing\s+namespace\s+((?:::)?[\w:]+)\s*;|\busing\s+((?:::)?[\w:]+::)(\w+)\s*;|[{}]/g;
  for (const match of code.slice(0, at).matchAll(pattern)) {
    const scope = scopes.at(-1)!;
    const parts = (text: string) => text.replace(/\s/g, "").replace(/^::/, "").split("::").filter(Boolean);
    if (match[1]) scope.aliases.set(match[1], parts(match[2]));
    else if (match[0].startsWith("namespace")) open(match[3] ? parts(match[3]) : []);
    else if (match[4]) open([match[4]]);
    else if (match[5]) scope.directives.push(parts(match[5]));
    else if (match[7]) scope.usings.set(match[7], [...parts(match[6]), match[7]]);
    else if (match[0] === "{") open([]);
    else if (match[0] === "}" && scopes.length > 1) scopes.pop();
  }
  return scopes;
}

/**
 * C++: the constants of the connected headers the source includes, as
 * unqualified lookup from the config's scope finds them: each enclosing
 * class and namespace from the innermost out, a using-declaration in the
 * scope that holds it, and a using-directive's namespace as if declared in
 * the nearest namespace that encloses both the directive and it. A
 * qualified name starts from its first part found that way, through a
 * namespace alias where it is one. Two declarations at one level, or a name
 * the source declares itself, mean none.
 */
function cppScope(source: string, files: readonly ScopeFile[], spellings: Spellings): void {
  const code = sourceMask(source, "cpp").code;
  const includes = [...source.matchAll(/^[\t ]*#[\t ]*include[\t ]*[<"]([^>"\r\n]+)[>"]/gm)]
    .filter((match) => code[match.index + match[0].indexOf("#")] === "#").map((match) => match[1].replace(/\\/g, "/"));
  const visible = files.filter((file) => includes.some((include) => file.path === include || file.path.endsWith(`/${include}`)));
  const declarations = visible.flatMap((file) => resolved(file.catalog).map((constant) => ({
    path: constant.expression.split(".").filter((part, index) => index > 0 || part !== "__global__"), declaration: plain(constant) })));
  const config = [...code.matchAll(CONSTRUCTOR.cpp)][0]?.index ?? code.length;
  const scopes = cppScopes(code, config);
  const paths = scopes.map((_, index) => scopes.slice(1, index + 1).flatMap((scope) => scope.names));
  const same = (a: readonly string[], b: readonly string[]) => a.length === b.length && a.every((part, index) => part === b[index]);
  const startsWith = (path: readonly string[], prefix: readonly string[]) => prefix.every((part, index) => path[index] === part);
  const at = (path: readonly string[]) => declarations.filter((entry) => same(entry.path, path)).map((entry) => entry.declaration);
  const namespaceExists = (path: readonly string[]) => declarations.some((entry) => entry.path.length > path.length && startsWith(entry.path, path));
  /** where a namespace a directive or alias in scope `index` names is: the first enclosing scope that has it. */
  const nominated = (index: number, parts: readonly string[]) => {
    for (let level = index; level >= 0; level--) if (namespaceExists([...paths[level], ...parts])) return [...paths[level], ...parts];
    return [...parts];
  };
  const alias = (name: string) => {
    for (let index = scopes.length - 1; index >= 0; index--) {
      const target = scopes[index].aliases.get(name);
      if (target) return nominated(index, target);
    }
    return null;
  };
  const lookup = (spelling: string): Declaration | null | undefined => {
    let parts = spelling.replace(/^::/, "").split("::");
    if (spelling.startsWith("::")) {
      const found = at(parts);
      return found.length === 1 ? found[0] : found.length ? null : undefined;
    }
    const target = alias(parts[0]);
    if (target) parts = [...target, ...parts.slice(1)];
    // a name the source declares itself hides every constant it could mean.
    if (parts.length === 1 && declaresCpp(code, parts[0])) return null;
    for (let level = scopes.length - 1; level >= 0; level--) {
      const found = [...(target ? at(parts) : at([...paths[level], ...parts]))];
      if (parts.length === 1) {
        const using = scopes[level].usings.get(parts[0]);
        if (using) found.push(...at(nominated(level, using.slice(0, -1)).concat(using.at(-1)!)));
      }
      scopes.forEach((scope, index) => {
        for (const directive of scope.directives) {
          const namespace = nominated(index, directive);
          let common = 0;
          while (common < paths[index].length && common < namespace.length && paths[index][common] === namespace[common]) common++;
          if (common === paths[level].length && same(paths[level], namespace.slice(0, common))) found.push(...at([...namespace, ...parts]));
        }
      });
      const distinct = [...new Map(found.map((entry) => [entry.reference, entry])).values()];
      if (distinct.length === 1) return distinct[0];
      if (distinct.length > 1) return null;
      if (target) return undefined;
      // a qualified name whose first part names a namespace here is looked up in that namespace only.
      if (parts.length > 1 && namespaceExists([...paths[level], parts[0]])) return null;
    }
    return undefined;
  };
  const names = new Set([...code.matchAll(/(?:::\s*)?[A-Za-z_]\w*(?:\s*::\s*[A-Za-z_]\w*)*/g)].map((match) => match[0].replace(/\s/g, "")));
  for (const spelling of names) {
    const found = lookup(spelling);
    if (found !== undefined) spellings.add(spelling, found);
  }
}

/** whether masked C++ code declares a variable, constant or function named `name`, after its type. */
function declaresCpp(code: string, name: string): boolean {
  const declaration = new RegExp(String.raw`(?<![\w:.])([A-Za-z_][\w:]*|[>*&])(?:\s*<[^;{}()]*>)?[\s*&]+${name}\s*(?:=(?!=)|\{|;|\[|\()`, "g");
  return [...code.matchAll(declaration)].some((match) => !/^(?:return|case|else|new|delete|throw|goto|co_return|co_yield|sizeof|typename|using)$/.test(match[1]));
}

/**
 * The constants `source`, written in `lang`, can name from where its config
 * sits, from the connected `files` of that language.
 */
export function sourceConstants(source: string, files: readonly ScopeFile[], lang: Lang): SourceConstants {
  const result: SourceConstants = { values: {}, references: {}, catalog: {} };
  const own = files.filter((file) => file.lang === lang);
  const spellings = new Spellings();
  if (lang === "java") javaScope(source, own, spellings);
  else if (lang === "python") pythonScope(source, own, spellings);
  else cppScope(source, own, spellings);
  spellings.into(result);
  return result;
}
