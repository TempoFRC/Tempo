import { readPreference, writePreference, removePreference } from "../../workspace/preferences";
import { useEffect } from "react";
import { create } from "zustand";
import type { Lang } from "../../planner/types";
import { invoke, isTauri } from "../../platform/tauriBridge";
import { readCodeFile } from "../sync/sourceFiles";
import { useSettingsStore } from "../settings/settingsStore";
import { evaluateConfigNumber } from "../sync/configSource";
import { catalogRobotConstants, type RobotConstant, type RobotConstantCatalog } from "./constantCatalog";
import { catalogCppConstants, catalogPythonConstants, constantsLanguage } from "./constantSources";
import { bindRobotConstant } from "./constantBindings";
import { useRobotStore } from "./robotStore";
import { sourceMask } from "../../code/existing";
import { draftHeld, onDraftReleased } from "../sync/draftHold";
import { useWorkspaceActivity, workspaceCurrent, workspaceGeneration } from "../../workspace/activity";

/** the connection as one file, kept by builds that read a single constants file. */
const LEGACY_KEY = "tempo.constants.v1";
const KEY = "tempo.constants.v2";
/** robot projects whose constants were disconnected; auto-find leaves them alone. */
const DECLINED_KEY = "tempo.constants.declined.v1";

/**
 * The constants files Tempo reads in a robot project. `root` is the code
 * folder (settings' codebaseDir) the connection belongs to; `paths` are
 * relative to constantsBase(root). `auto` means Tempo found the files and
 * finds them again when the project opens.
 */
export interface ConstantsConnection { root: string; paths: string[]; auto: boolean }

/** one connected file's catalog. */
export interface ConstantsFileCatalog { path: string; lang: Lang; catalog: RobotConstantCatalog }

/**
 * Every connected file's constants together. A constant's `name` is its
 * short name with the file's class or module (`TunerConstants.kSlipCurrent`);
 * its expression is unique across files.
 */
export interface RobotConstantsCatalog {
  files: ConstantsFileCatalog[];
  constants: RobotConstant[];
  privateConstants: NonNullable<RobotConstantCatalog["privateConstants"]>;
}

/** the folder constants paths are relative to: a C++ project's src/main, so headers in src/main/include are inside it. */
export function constantsBase(root: string): string {
  return root.replace(/([\\/]src[\\/]main)[\\/]cpp[\\/]*$/, "$1");
}

const fileName = (path: string) => path.split(/[\\/]/).at(-1) ?? path;

function validPath(path: unknown): path is string {
  return typeof path === "string" && !!path && !path.startsWith("/") && !/^[A-Za-z]:/.test(path)
    && !path.split(/[\\/]/).includes("..") && constantsLanguage(path) !== null;
}

/**
 * The saved connection. A single-file connection saved by an older build
 * (`{ root, path }`) reads as a connection to that one file, chosen by hand.
 */
export function loadConnection(): ConstantsConnection | null {
  try {
    const value: unknown = JSON.parse(readPreference(KEY) ?? "null");
    if (value && typeof value === "object") {
      const connection = value as Partial<ConstantsConnection>;
      if (typeof connection.root === "string" && Array.isArray(connection.paths) && connection.paths.length
        && connection.paths.every(validPath)) {
        return { root: connection.root, paths: [...new Set(connection.paths)], auto: connection.auto === true };
      }
      return null;
    }
    const legacy: unknown = JSON.parse(readPreference(LEGACY_KEY) ?? "null");
    if (!legacy || typeof legacy !== "object") return null;
    const single = legacy as { root?: unknown; path?: unknown };
    return typeof single.root === "string" && typeof single.path === "string" && /\.java$/i.test(single.path) && validPath(single.path)
      ? { root: single.root, paths: [single.path], auto: false } : null;
  } catch { return null; }
}

function saveConnection(connection: ConstantsConnection): void {
  writePreference(KEY, JSON.stringify(connection));
  removePreference(LEGACY_KEY);
}

function declinedRoots(): string[] {
  try {
    const value: unknown = JSON.parse(readPreference(DECLINED_KEY) ?? "[]");
    return Array.isArray(value) ? value.filter((entry): entry is string => typeof entry === "string") : [];
  } catch { return []; }
}

function setDeclined(root: string, declined: boolean): void {
  const roots = declinedRoots().filter((entry) => entry !== root);
  try { writePreference(DECLINED_KEY, JSON.stringify(declined ? [...roots, root] : roots)); } catch { /* auto-find may connect it again. */ }
}

interface ConstantState {
  connection: ConstantsConnection | null;
  catalog: RobotConstantsCatalog | null;
  error: string | null;
  loading: boolean;
}

export const useConstantStore = create<ConstantState>(() => ({ connection: loadConnection(), catalog: null, error: null, loading: false }));
/** the last text read of each file, with its catalog, so an unchanged file is not read again. */
let lastSources = new Map<string, { source: string; catalog: RobotConstantCatalog }>();
let readRevision = 0;
let connectionRevision = 0;

/** one file's catalog, read as the language its extension names. */
export function catalogConstantsFile(path: string, source: string): ConstantsFileCatalog {
  const lang = constantsLanguage(path);
  if (!lang) throw new Error(`${fileName(path)} is not a Java, Python or C++ file.`);
  const catalog = lang === "java" ? catalogRobotConstants(source) : lang === "python" ? catalogPythonConstants(source, path) : catalogCppConstants(source, path);
  return { path, lang, catalog };
}

/** the short name of a file's constant: Java and C++ by class, Python by class or else by module. */
function shortName(file: ConstantsFileCatalog, name: string): string {
  if (file.lang === "java") return `${file.catalog.className}.${name}`;
  if (file.lang === "cpp") return name.split(".").join("::");
  return name.includes(".") ? name : `${file.catalog.className}.${name}`;
}

/** the files' catalogs as one; a constant two files both declare keeps the first file's. */
export function mergeCatalogs(files: readonly ConstantsFileCatalog[]): RobotConstantsCatalog {
  const seen = new Set<string>();
  const constants: RobotConstant[] = [];
  const privateConstants: RobotConstantsCatalog["privateConstants"] = [];
  for (const file of files) {
    for (const entry of file.catalog.constants) {
      if (seen.has(entry.expression)) continue;
      seen.add(entry.expression);
      constants.push({ ...entry, name: shortName(file, entry.name) });
    }
    for (const entry of file.catalog.privateConstants ?? []) privateConstants.push({ ...entry, name: shortName(file, entry.name) });
  }
  return { files: [...files], constants, privateConstants };
}

export function constantValues(catalog: Pick<RobotConstantsCatalog, "constants">): Record<string, number> {
  return Object.fromEntries(catalog.constants.filter((entry) => entry.value !== undefined && Number.isFinite(entry.value))
    .map((entry) => [entry.expression, entry.value!]));
}

/** names a Java source can use for a Java file's constants, by its package and imports. */
function javaNames(code: string, catalog: RobotConstantCatalog, result: Record<string, number>): void {
  const packageName = /\bpackage\s+([\w.]+)\s*;/.exec(code)?.[1] ?? "";
  const imported = new Set([...code.matchAll(/\bimport\s+([\w.*]+)\s*;/g)].map((match) => match[1]));
  const staticImports = new Set([...code.matchAll(/\bimport\s+static\s+([\w.*]+)\s*;/g)].map((match) => match[1]));
  const owner = [catalog.packageName, catalog.className].filter(Boolean).join(".");
  for (const entry of catalog.constants) {
    if (entry.value === undefined) continue;
    const suffix = entry.expression.slice(owner.length + 1);
    if (packageName === catalog.packageName || imported.has(owner) || imported.has(`${catalog.packageName}.*`)) {
      result[`${catalog.className}.${suffix}`] = entry.value;
    }
    if (staticImports.has(`${owner}.${entry.name}`) || staticImports.has(`${owner}.*`)) result[suffix] = entry.value;
  }
}

/**
 * Whether a Python import of `imported` names the module `module`. A
 * relative import, or an absolute one that names no connected module
 * exactly (the project's code may sit under a folder such as `src/`), matches
 * by its trailing names.
 */
const sameModule = (imported: string, module: string, modules: ReadonlySet<string>) => {
  const name = imported.replace(/^\.+/, "");
  if (!name) return false;
  if (name === module) return true;
  return (imported.startsWith(".") || !modules.has(name)) && module.endsWith(`.${name}`);
};

/** names a Python source can use for a module's constants, by its imports. */
function pythonNames(code: string, catalog: RobotConstantCatalog, result: Record<string, number>, modules: ReadonlySet<string>): void {
  const module = catalog.packageName;
  const prefixes: { prefix: string; as: string }[] = [];
  for (const match of code.matchAll(/^[ \t]*import[ \t]+([^\n]+)/gm)) {
    for (const part of match[1].split(",")) {
      const named = /^\s*([\w.]+)(?:\s+as\s+(\w+))?\s*$/.exec(part);
      if (named && sameModule(named[1], module, modules)) prefixes.push({ prefix: "", as: named[2] ?? named[1] });
    }
  }
  for (const match of code.matchAll(/^[ \t]*from[ \t]+([\w.]+)[ \t]+import[ \t]+\(?([^\n)]+)\)?/gm)) {
    if (!sameModule(match[1], module, modules)) continue;
    for (const part of match[2].split(",")) {
      const named = /^\s*(\*|\w+)(?:\s+as\s+(\w+))?\s*$/.exec(part);
      if (named) prefixes.push({ prefix: named[1] === "*" ? "*" : named[1], as: named[2] ?? named[1] });
    }
  }
  for (const entry of catalog.constants) {
    if (entry.value === undefined) continue;
    for (const { prefix, as } of prefixes) {
      if (prefix === "") result[`${as}.${entry.name}`] = entry.value;
      else if (prefix === "*") result[entry.name] = entry.value;
      else if (entry.name === prefix) result[as] = entry.value;
      else if (entry.name.startsWith(`${prefix}.`)) result[`${as}${entry.name.slice(prefix.length)}`] = entry.value;
    }
  }
}

/** names a C++ source can use for a header's constants: the qualified name, less any namespace it uses. */
function cppNames(code: string, catalog: RobotConstantCatalog, result: Record<string, number>): void {
  const used = [...code.matchAll(/\busing\s+namespace\s+([\w:]+)\s*;/g)].map((match) => match[1].replace(/\s/g, ""));
  for (const entry of catalog.constants) {
    if (entry.value === undefined) continue;
    const qualified = entry.name.split(".").join("::");
    result[qualified] = entry.value;
    for (const namespace of used) {
      if (qualified.startsWith(`${namespace}::`)) result[qualified.slice(namespace.length + 2)] = entry.value;
    }
  }
}

/**
 * The constants a robot source can name, keyed as the source spells them:
 * each file's constants by their expression, and by the names the source's
 * package, imports or `using namespace` make visible.
 */
export function sourceConstantValues(source: string, catalog: RobotConstantsCatalog): Record<string, number> {
  const result = constantValues(catalog);
  const modules = new Set(catalog.files.filter((file) => file.lang === "python").map((file) => file.catalog.packageName));
  for (const file of catalog.files) {
    const code = sourceMask(source, file.lang).code;
    if (file.lang === "java") javaNames(code, file.catalog, result);
    else if (file.lang === "python") pythonNames(code, file.catalog, result, modules);
    else cppNames(code, file.catalog, result);
  }
  return result;
}

/** reads every file of a connection; a file that can't be read or understood fails the read, named. */
async function readFiles(connection: ConstantsConnection): Promise<ConstantsFileCatalog[]> {
  const base = constantsBase(connection.root);
  const files: ConstantsFileCatalog[] = [];
  for (const path of connection.paths) {
    try {
      const source = await readCodeFile(base, path);
      const cached = lastSources.get(path);
      const catalog = cached?.source === source ? cached.catalog : catalogConstantsFile(path, source).catalog;
      lastSources.set(path, { source, catalog });
      files.push({ path, lang: constantsLanguage(path)!, catalog });
    } catch (error) {
      const message = error instanceof Error ? error.message : String(error);
      throw new Error(connection.paths.length > 1 ? `${fileName(path)}: ${message}` : message);
    }
  }
  return files;
}

export async function readConnectedConstants(root: string): Promise<RobotConstantsCatalog | null> {
  const connection = useConstantStore.getState().connection;
  if (!connection || connection.root !== root) return null;
  const files = await readFiles(connection);
  if (useConstantStore.getState().connection !== connection) throw new Error("The constants connection changed while reading the file.");
  return mergeCatalogs(files);
}

export async function refreshRobotConstants(): Promise<void> {
  const generation = workspaceGeneration();
  if (!workspaceCurrent(generation)) return;
  const connection = useConstantStore.getState().connection;
  if (!connection || !isTauri() || useSettingsStore.getState().codebaseDir !== connection.root) return;
  const revision = ++readRevision;
  const current = () => workspaceCurrent(generation) && readRevision === revision && useConstantStore.getState().connection === connection
    && useSettingsStore.getState().codebaseDir === connection.root;
  try {
    const files = await readFiles(connection);
    if (!current()) return;
    const previous = useConstantStore.getState().catalog;
    const unchanged = previous && previous.files.length === files.length && previous.files.every((file, index) => file.catalog === files[index].catalog);
    const catalog = unchanged ? previous : mergeCatalogs(files);
    const values = constantValues(catalog);
    const config = useRobotStore.getState().config;
    let updated = config;
    const unresolved: string[] = [];
    for (const [key, binding] of Object.entries(config.constantBindings ?? {})) {
      try {
        const value = evaluateConfigNumber(binding.expression, values);
        if (value !== binding.value) updated = bindRobotConstant(updated, key, { ...binding, value });
      } catch { unresolved.push(key); }
    }
    const error = unresolved.length ? `Constants unavailable for: ${unresolved.join(", ")}. The last valid values are retained.` : null;
    if (current()) {
      useConstantStore.setState({ catalog, loading: false, error });
      // a new value would emit the open Code view again over its draft; it waits for the draft's release.
      if (!error && updated !== config && !draftHeld()) useRobotStore.getState().setRobot(updated);
    }
  } catch (error) {
    if (current()) useConstantStore.setState({ loading: false, error: error instanceof Error ? error.message : String(error) });
  }
}

/**
 * Connects the files of `connection`, read first so a file Tempo can't read
 * is refused before anything is saved. A single path given as `path` is
 * taken as one file chosen by hand.
 */
export async function connectRobotConstants(input: ConstantsConnection | { root: string; path: string }): Promise<void> {
  const connection: ConstantsConnection = "path" in input ? { root: input.root, paths: [input.path], auto: false }
    : { root: input.root, paths: [...new Set(input.paths)], auto: input.auto };
  const revision = ++connectionRevision;
  if (!connection.paths.length) throw new Error("Choose at least one constants file.");
  const unsupported = connection.paths.find((path) => !validPath(path));
  if (unsupported) throw new Error(`Choose a Java, Python or C++ constants file inside the robot project. ${fileName(unsupported)} is not one.`);
  const files = await readFiles(connection);
  if (revision !== connectionRevision || useSettingsStore.getState().codebaseDir !== connection.root) throw new Error("The robot project or constants connection changed. Choose the constants file again.");
  saveConnection(connection);
  setDeclined(connection.root, false);
  readRevision++;
  useConstantStore.setState({ connection, catalog: mergeCatalogs(files), error: null, loading: false });
  await refreshRobotConstants();
}

export function disconnectRobotConstants(): void {
  const root = useConstantStore.getState().connection?.root;
  removePreference(KEY);
  removePreference(LEGACY_KEY);
  if (root) setDeclined(root, true);
  readRevision++;
  connectionRevision++;
  lastSources = new Map();
  useConstantStore.setState({ connection: null, catalog: null, error: null, loading: false });
  useRobotStore.getState().setRobot({ constantBindings: undefined });
}

export function constantsBlocker(): string | null {
  if (!Object.keys(useRobotStore.getState().config.constantBindings ?? {}).length) return null;
  const state = useConstantStore.getState();
  if (!state.connection || state.connection.root !== useSettingsStore.getState().codebaseDir) return "Reconnect the robot constants file before syncing bound configuration.";
  return state.error ?? (!state.catalog ? "Reading robot constants." : null);
}

/** the file listing auto-find reads; the desktop shell in the app, a fake in tests. */
export interface ConstantsLister { list(root: string, extensions: string[]): Promise<string[]> }
export const desktopConstantsLister: ConstantsLister = {
  list: (root, extensions) => invoke<string[]>("list_code_files", { root, extensions }),
};

const EXTENSIONS: Record<Lang, string[]> = { java: ["java"], python: ["py"], cpp: ["h", "hh", "hpp", "hxx"] };
/** a constants file is named for it: Constants.java, TunerConstants.java, constants.py, tuner_constants.py, Constants.h. */
const CONSTANTS_NAME = /constants?(?:\.\w+)$/i;
/** files read while finding; a project rarely has more constants files than this. */
const MAX_CANDIDATES = 24;
/** files kept; the rest are left for Change files. */
const MAX_FOUND = 6;
/** resolved constants, public or private, a file needs to count. */
const MIN_CONSTANTS = 2;

/** a file auto-find considered: its path, how many constants resolved, and how many generated code can reference. */
export interface FoundConstantsFile { path: string; resolved: number; public: number }

/**
 * The constants files of a robot project: files named for constants
 * (`*Constants.java`, `*constants.py`, `*Constants.h`), outside tests and
 * builds, that declare at least two numeric constants Tempo resolves. They
 * are ranked a plain `Constants` first, then by how many constants resolve.
 */
export async function findConstantsFiles(root: string, lang: Lang, lister: ConstantsLister = desktopConstantsLister,
  read: (base: string, path: string) => Promise<string> = readCodeFile): Promise<FoundConstantsFile[]> {
  const base = constantsBase(root);
  const listed = await lister.list(base, EXTENSIONS[lang]);
  const candidates = listed.map((path) => path.replace(/\\/g, "/"))
    .filter((path) => CONSTANTS_NAME.test(fileName(path)) && !/(?:^|\/)(?:test|tests|build|bin|\.gradle|__pycache__|venv|\.venv)\//i.test(path))
    .sort((a, b) => a.split("/").length - b.split("/").length || a.localeCompare(b)).slice(0, MAX_CANDIDATES);
  const found: FoundConstantsFile[] = [];
  for (const path of candidates) {
    try {
      const { catalog } = catalogConstantsFile(path, await read(base, path));
      const resolvedPublic = catalog.constants.filter((entry) => entry.value !== undefined).length;
      const resolved = resolvedPublic + (catalog.privateConstants?.length ?? 0);
      if (resolved >= MIN_CONSTANTS) found.push({ path, resolved, public: resolvedPublic });
    } catch { /* a file Tempo can't read is not offered. */ }
  }
  const plain = (path: string) => /^constants\.\w+$/i.test(fileName(path)) ? 0 : 1;
  return found.sort((a, b) => plain(a.path) - plain(b.path) || b.resolved - a.resolved || a.path.localeCompare(b.path)).slice(0, MAX_FOUND);
}

let findRevision = 0;

/**
 * Finds and connects the constants files of the open robot project, unless
 * its constants were connected by hand or disconnected. A connection Tempo
 * found itself is brought up to date with what is found now.
 */
export async function autoConnectConstants(lister: ConstantsLister = desktopConstantsLister): Promise<void> {
  const generation = workspaceGeneration();
  const { codebaseDir: root, defaultLang: lang } = useSettingsStore.getState();
  const connection = useConstantStore.getState().connection;
  // a folder not yet chosen (the default `~/FRC/…` placeholder) is not a robot project to search.
  if (!/^(?:\/|[A-Za-z]:[\\/]|\\\\)/.test(root) || !isTauri() || declinedRoots().includes(root)) return;
  if (connection?.root === root && !connection.auto) return;
  const revision = ++findRevision;
  // a connection made by hand while the search runs wins over what the search finds.
  const connecting = connectionRevision;
  let found: FoundConstantsFile[];
  try { found = await findConstantsFiles(root, lang, lister); } catch { return; }
  const now = useConstantStore.getState().connection;
  if (revision !== findRevision || !workspaceCurrent(generation) || useSettingsStore.getState().codebaseDir !== root
    || now !== connection || connectionRevision !== connecting || declinedRoots().includes(root)) return;
  const paths = found.map((entry) => entry.path);
  if (!paths.length || (connection?.root === root && connection.paths.join("\n") === paths.join("\n"))) return;
  await connectRobotConstants({ root, paths, auto: true }).catch(() => undefined);
}

export function useRobotConstants(): void {
  const activity = useWorkspaceActivity();
  useEffect(() => {
    if (!isTauri() || activity !== "workspace") return;
    void refreshRobotConstants();
    void autoConnectConstants();
    const timer = setInterval(() => void refreshRobotConstants(), 1000);
    const unsubscribe = useConstantStore.subscribe((state, previous) => {
      if (state.connection !== previous.connection) void refreshRobotConstants();
    });
    const project = useSettingsStore.subscribe((state, previous) => {
      if (state.codebaseDir !== previous.codebaseDir || state.defaultLang !== previous.defaultLang) void autoConnectConstants();
    });
    const released = onDraftReleased(() => void refreshRobotConstants());
    return () => { clearInterval(timer); unsubscribe(); project(); released(); };
  }, [activity]);
}
