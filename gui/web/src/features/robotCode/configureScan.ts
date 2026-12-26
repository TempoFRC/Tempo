// Where robot code configures Tempo: every configure call in the project's
// source, with its file and line and what it passes as the config. The setup
// guide's drivetrain step and the Checks tab read this; nothing here writes.
import type { Lang } from "../../planner/types";
import { sourceMask } from "../../code/existing";
import { desktopCodeReader, type CodeReader } from "../bindings/codeImport";
import type { RobotConfig } from "../robot/robotStore";
import { configureCalls, importsFor, noteConfigHolder, setupReference, type AllianceSlot, type ConfigArgument } from "./configureCall";
import type { ConfigHolder } from "./setupBlock";
import type { CodeDestinations } from "./destinations";
import { hasMarkedSetup } from "./oldSetup";
import { fileLocation, placement } from "./where";
import { findSourceDestinations, type SourceDestination } from "../sync/sourceDestinations";
import { creationsIn, type FoundCreation } from "./autosCreation";

export interface FoundCall {
  /** the file, relative to the folder scanned. */
  path: string;
  /** the file's name. */
  file: string;
  /** 1-based line of the call. */
  line: number;
  config: ConfigArgument;
  /** what the call holds where the alliance check goes. */
  alliance: AllianceSlot;
  /** the import lines of its file that the check's names need. */
  imports?: string[];
  /** the class whose constructor holds the call: creating one configures Tempo. */
  holder?: string;
}

export interface ConfigureFacts {
  /** the folder the paths are relative to: the code folder, or for C++ the folder holding cpp/ and include/. */
  root: string;
  calls: FoundCall[];
  /** files that mark an old setup block with tempo:begin and tempo:end comments. */
  marked: string[];
  /** the file that holds the config, relative to `root`, when it is a class of the team's. */
  own?: string;
  /** where robot code creates the autos class, when Tempo writes the autos as a whole file. */
  creations?: FoundCreation[];
  /** functions that return a new instance of a class whose constructor makes a configure call (`FoundCall.holder`), as CTRE's `createDrivetrain` does. */
  factories?: { path: string; name: string; creates: string }[];
}

const EXTENSIONS: Record<Lang, string[]> = { java: ["java"], python: ["py"], cpp: ["h", "hpp", "hh", "cpp", "cc", "cxx"] };
const MAX_FILES = 400;

/** C++ sources and headers sit side by side under src/main; other languages keep to the code folder. */
export function scanRoot(codebaseDir: string, lang: Lang): string {
  return lang === "cpp" ? codebaseDir.replace(/([\\/]src[\\/]main)[\\/]cpp[\\/]*$/, "$1") : codebaseDir;
}

/**
 * Reads the project's source for configure calls. `only` limits the read to
 * files a scan already found calls in, which is what a repeated check needs.
 * A whole file Tempo writes the config to is skipped: it holds the config, not the call.
 */
export async function scanConfigure(codebaseDir: string, lang: Lang, destinations: CodeDestinations,
  reader: CodeReader = desktopCodeReader, only?: readonly string[]): Promise<ConfigureFacts> {
  const root = scanRoot(codebaseDir, lang);
  const home = placement("setup", lang, destinations);
  const connected = !!home?.connected;
  const setup = home && fileLocation(codebaseDir, lang, home);
  const relative = (location: { root: string; path: string }) =>
    [location.root === root ? "" : location.root.slice(root.length).replace(/^[\\/]+/, "").replace(/\\/g, "/"), location.path].filter(Boolean).join("/");
  const own = setup ? relative(setup) : null;
  // a whole autos file declares a class robot code creates; the file itself is Tempo's.
  const autos = placement("autos", lang, destinations);
  const autosClass = autos?.spot === "file" ? autos.className : undefined;
  const autosFile = autos ? relative(fileLocation(codebaseDir, lang, autos)) : null;
  // a class of the team's is read first: the call names the config by the class its file declares.
  let holder: ConfigHolder | null | undefined;
  if (home && setup && connected) {
    try { holder = noteConfigHolder(codebaseDir, lang, home, await reader.read(setup.root, setup.path)); }
    catch { holder = undefined; }
  }
  const reference = setupReference(lang, destinations, holder);
  const paths = only ?? (await reader.list(root, EXTENSIONS[lang])).slice(0, MAX_FILES);
  const facts: ConfigureFacts = { root, calls: [], marked: [], ...(connected && own ? { own } : {}), ...(autosClass ? { creations: [] } : {}) };
  const factories: NonNullable<ConfigureFacts["factories"]> = [];
  for (const path of paths) {
    // the generated setup file holds the config, not the call; a class of the team's that holds the config may hold the call too.
    if (path === own && !connected) continue;
    let source: string;
    try { source = await reader.read(root, path); } catch { continue; }
    const file = path.split("/").at(-1)!;
    if (autosClass && path !== autosFile && source.includes(autosClass)) {
      for (const found of creationsIn(source, lang, autosClass)) facts.creations!.push({ path, file, ...found });
    }
    if (lang !== "cpp") factories.push(...factoriesIn(source, lang).map((found) => ({ path, ...found })));
    if (!/configure/.test(source)) continue;
    const text = source.replace(/\r\n?/g, "\n");
    const destinations = findSourceDestinations(text, lang, "autos");
    for (const call of configureCalls(source, lang, reference)) {
      const imports = call.alliance.kind === "check" ? importsFor(call.alliance.code, text, lang) : [];
      const holder = constructorHolding(text, destinations, call.start);
      facts.calls.push({ path, file, line: call.line, config: call.config, alliance: call.alliance, ...(imports.length ? { imports } : {}), ...(holder ? { holder } : {}) });
    }
    if (hasMarkedSetup(source, lang)) facts.marked.push(path);
  }
  const holders = new Set(facts.calls.flatMap((call) => call.holder ? [call.holder] : []));
  const made = factories.filter((found) => holders.has(found.creates));
  if (made.length) facts.factories = made;
  return facts;
}

/**
 * The functions of Java or Python `source` that return a new instance of a
 * class, named by the class: `return new Drive(...)`, `return Drive(...)`,
 * each under the nearest function header before it.
 */
function factoriesIn(source: string, lang: Lang): { name: string; creates: string }[] {
  const code = sourceMask(source.replace(/\r\n?/g, "\n"), lang).code;
  const header = lang === "python" ? /\bdef\s+([A-Za-z_]\w*)\s*\(/g : /\b([A-Za-z_$][\w$]*)\s*\([^()]*\)\s*(?:throws\s+[\w$.,\s]+)?\{/g;
  const heads = [...code.matchAll(header)].map((match) => ({ at: match.index, name: match[1] }));
  const returned = lang === "python" ? /\breturn\s+(?:[A-Za-z_]\w*\s*\.\s*)*([A-Z]\w*)\s*\(/g : /\breturn\s+new\s+(?:[\w$]+\s*\.\s*)*([A-Z][\w$]*)\s*[(<]/g;
  return [...code.matchAll(returned)].flatMap((match) => {
    const head = heads.filter((entry) => entry.at < match.index).at(-1);
    return head && head.name !== match[1] && !/^(?:if|for|while|switch|catch|synchronized|return)$/.test(head.name) ? [{ name: head.name, creates: match[1] }] : [];
  });
}

/**
 * The class whose constructor runs the code at `offset` of `text`: the
 * constructor holds it, or a method of the class that a constructor of the
 * class calls by name does.
 */
function constructorHolding(text: string, destinations: readonly SourceDestination[], offset: number): string | undefined {
  const inside = destinations.find((entry) => entry.kind !== "class" && entry.bodyStart <= offset && offset < entry.bodyEnd);
  if (!inside?.className) return undefined;
  if (inside.kind === "constructor") return inside.className;
  const name = /([A-Za-z_$][\w$]*)\s*\(/.exec(inside.label)?.[1];
  const called = name && new RegExp(`\\b${name.replace(/[$]/g, "\\$&")}\\s*\\(`);
  return called && destinations.some((entry) => entry.kind === "constructor" && entry.className === inside.className
    && called.test(text.slice(entry.bodyStart, entry.bodyEnd))) ? inside.className : undefined;
}

/** a class's own config constant, which a call in that class may name with no class before it. */
export const OWN_CONFIG = /^(?:CONFIG|kConfig)$/;

/** Whether a call passes Tempo's config: by the name the config's home gives it, or as its own class names it. */
export const passesTempoConfig = (call: FoundCall, facts: ConfigureFacts) => call.config.kind === "gui"
  || call.path === facts.own && call.config.kind === "other" && OWN_CONFIG.test(call.config.written.replace(/\s/g, ""));

/** The project's one call that passes Tempo's config; null with none or several, which can't say whose check is meant. */
export function projectCall(facts: ConfigureFacts): FoundCall | null {
  const calls = facts.calls.filter((call) => passesTempoConfig(call, facts));
  return calls.length === 1 ? calls[0] : null;
}

const sameCode = (a?: string, b?: string) => (a ?? "").replace(/\s+/g, "") === (b ?? "").replace(/\s+/g, "");

type AllianceFields = Pick<RobotConfig, "isRedAlliance" | "isRedAllianceImports" | "isRedAllianceWithheld" | "isRedAllianceRead">;

/**
 * What the alliance field takes from the call, or null for nothing. The field
 * follows the call only when the call's argument moves from the last one read,
 * so an edit in the field stays until the call changes. A first read fills an
 * empty field and leaves a typed one. A withheld field takes the call's. An
 * argument that can't be told from a subsystem is not read.
 */
export function checkFromCall(cfg: AllianceFields, call: FoundCall): Partial<AllianceFields> | null {
  if (call.alliance.kind === "unclear") return null;
  const code = call.alliance.kind === "check" ? call.alliance.code : undefined;
  const read = code ?? "";
  const take = { isRedAlliance: code, isRedAllianceImports: call.imports, isRedAllianceWithheld: undefined, isRedAllianceRead: read };
  if (cfg.isRedAllianceWithheld) return take;
  if (cfg.isRedAllianceRead === undefined) return cfg.isRedAlliance?.trim() && !sameCode(cfg.isRedAlliance, code) ? { isRedAllianceRead: read } : take;
  if (!sameCode(cfg.isRedAllianceRead, read)) return take;
  const importsMoved = JSON.stringify(cfg.isRedAllianceImports ?? []) !== JSON.stringify(call.imports ?? []);
  return sameCode(cfg.isRedAlliance, code) && importsMoved ? { isRedAllianceImports: call.imports } : null;
}

/** Whether the call passes something other than the field. An unclear argument differs only from a check the field states. */
export function callDiffers(cfg: AllianceFields, call: FoundCall): boolean {
  if (cfg.isRedAllianceWithheld) return false;
  if (call.alliance.kind === "unclear") return !!cfg.isRedAlliance?.trim() && !sameCode(cfg.isRedAlliance, call.alliance.written);
  return !sameCode(cfg.isRedAlliance, call.alliance.kind === "check" ? call.alliance.code : undefined);
}

/** The files a scan found something in, for the next scan to read alone. */
export const scannedFiles = (facts: ConfigureFacts): string[] => [...new Set([...facts.calls.map((call) => call.path), ...facts.marked,
  ...(facts.creations ?? []).map((found) => found.path), ...(facts.factories ?? []).map((found) => found.path)])];

export type ConnectionState =
  | { state: "connected"; call: FoundCall }
  | { state: "other"; call: FoundCall; passes: string }
  | { state: "missing" };

/** What a call passes instead of the generated config, in a few words. */
function passes(config: ConfigArgument): string {
  if (config.kind === "inline") return "a TempoConfig built in the call";
  const written = config.kind === "other" ? config.written : "";
  return written.length > 40 ? `${written.slice(0, 37)}...` : written;
}

/** Whether the project connects Tempo to its drivetrain with the generated config: a call that passes it wins over one that does not. */
export function connection(facts: ConfigureFacts | null): ConnectionState {
  const connected = facts?.calls.find((call) => passesTempoConfig(call, facts));
  if (connected) return { state: "connected", call: connected };
  const other = facts?.calls[0];
  return other ? { state: "other", call: other, passes: passes(other.config) } : { state: "missing" };
}
