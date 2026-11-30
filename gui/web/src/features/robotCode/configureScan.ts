// Where robot code configures Tempo: every configure call in the project's
// source, with its file and line and what it passes as the config. The setup
// guide's drivetrain step and the Checks tab read this; nothing here writes.
import type { Lang } from "../../planner/types";
import { desktopCodeReader, type CodeReader } from "../bindings/codeImport";
import type { RobotConfig } from "../robot/robotStore";
import { configureCalls, importsFor, noteConfigHolder, setupReference, type AllianceSlot, type ConfigArgument } from "./configureCall";
import type { ConfigHolder } from "./setupBlock";
import type { CodeDestinations } from "./destinations";
import { hasMarkedSetup } from "./oldSetup";
import { fileLocation, placement } from "./where";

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
}

export interface ConfigureFacts {
  /** the folder the paths are relative to: the code folder, or for C++ the folder holding cpp/ and include/. */
  root: string;
  calls: FoundCall[];
  /** files that mark an old setup block with tempo:begin and tempo:end comments. */
  marked: string[];
  /** the file that holds the config, relative to `root`, when it is a class of the team's. */
  own?: string;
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
  const prefix = !setup || setup.root === root ? "" : setup.root.slice(root.length).replace(/^[\\/]+/, "").replace(/\\/g, "/");
  const own = setup ? [prefix, setup.path].filter(Boolean).join("/") : null;
  // a class of the team's is read first: the call names the config by the class its file declares.
  let holder: ConfigHolder | null | undefined;
  if (home && setup && connected) {
    try { holder = noteConfigHolder(codebaseDir, lang, home, await reader.read(setup.root, setup.path)); }
    catch { holder = undefined; }
  }
  const reference = setupReference(lang, destinations, holder);
  const paths = only ?? (await reader.list(root, EXTENSIONS[lang])).slice(0, MAX_FILES);
  const facts: ConfigureFacts = { root, calls: [], marked: [], ...(connected && own ? { own } : {}) };
  for (const path of paths) {
    // the generated setup file holds the config, not the call; a class of the team's that holds the config may hold the call too.
    if (path === own && !connected) continue;
    let source: string;
    try { source = await reader.read(root, path); } catch { continue; }
    if (!/configure/.test(source)) continue;
    const file = path.split("/").at(-1)!;
    for (const call of configureCalls(source, lang, reference)) {
      const imports = call.alliance.kind === "check" ? importsFor(call.alliance.code, source.replace(/\r\n?/g, "\n"), lang) : [];
      facts.calls.push({ path, file, line: call.line, config: call.config, alliance: call.alliance, ...(imports.length ? { imports } : {}) });
    }
    if (hasMarkedSetup(source, lang)) facts.marked.push(path);
  }
  return facts;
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
export const scannedFiles = (facts: ConfigureFacts): string[] => [...new Set([...facts.calls.map((call) => call.path), ...facts.marked])];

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
