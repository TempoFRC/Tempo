import { sourceMask } from "../../code/existing";
import { escapeRegExp } from "../../code/codeSyntax";
import type { Lang } from "../../planner/types";
import { isCodeIdentifier, type NormalizedNamedCommand } from "../robot/robotStore";
import type { SensorBinding, WorkspaceBindings } from "./bindingsModel";

/** where robot code marks what the editor offers, per language:
 *  Java `@TempoCommand` / `@TempoSensor` fields and methods (read from the processor's
 *  list), Python `tempo_command(...)` / `tempo_sensor`, C++ `TEMPO_COMMAND` /
 *  `TEMPO_SENSOR`. */
export type BindingKind = "command" | "sensor";

/** a kind as the import's report names it. */
export const KIND_NOUN: Readonly<Record<BindingKind, string>> = { command: "command", sensor: "sensor" };

export interface DiscoveredBinding {
  kind: BindingKind;
  name: string;
  /** a method generated code calls: its code name is `name()`. */
  call?: boolean;
  /** a source file (Python, C++) or the owning class (Java). */
  where: string;
  file?: string;
  line?: number;
  /** why generated code in the autos file cannot use this name; such an entry is not imported. */
  unusable?: string;
  /** found by its use in Tempo's autos block rather than by a marker. */
  spotted?: boolean;
}

/** the processor's output, relative to the robot project root. */
export const JAVA_MANIFEST_PATH = "build/classes/java/main/META-INF/tempo/bindings.json";
const MANIFEST_SCHEMA = "tempo.bindings/v1";

export function parseJavaManifest(text: string): DiscoveredBinding[] {
  let raw: unknown;
  try {
    raw = JSON.parse(text);
  } catch {
    throw new Error(`${JAVA_MANIFEST_PATH} is not valid JSON; rebuild the robot project.`);
  }
  const manifest = raw as { schema?: unknown; language?: unknown; commands?: unknown; sensors?: unknown };
  if (!manifest || typeof manifest !== "object" || manifest.schema !== MANIFEST_SCHEMA || manifest.language !== "java") {
    throw new Error(`${JAVA_MANIFEST_PATH} is not a ${MANIFEST_SCHEMA} Java list; update Tempo in the robot project and rebuild.`);
  }
  // each kind's list, as the annotation processor names it in the file.
  const key: Readonly<Record<BindingKind, string>> = { command: "commands", sensor: "sensors" };
  const entries = (list: unknown, kind: BindingKind): DiscoveredBinding[] => {
    if (!Array.isArray(list)) throw new Error(`${JAVA_MANIFEST_PATH} has no "${key[kind]}" list.`);
    return list.map((entry: { name?: unknown; owner?: unknown; call?: unknown }) => {
      if (typeof entry?.name !== "string" || !isCodeIdentifier(entry.name) || typeof entry.owner !== "string"
        || (entry.call !== undefined && typeof entry.call !== "boolean")) {
        throw new Error(`${JAVA_MANIFEST_PATH} has a malformed ${KIND_NOUN[kind]} entry.`);
      }
      return { kind, name: entry.name, where: entry.owner, ...(entry.call ? { call: true } : {}) };
    });
  };
  return [...entries(manifest.commands, "command"), ...entries(manifest.sensors, "sensor")];
}


/** the spellings a module uses for the Python markers: the plain names, `from tempo import
 *  tempo_command as tc` aliases, and `tempo.` / `import tempo as t` module prefixes. */
function pythonMarkerSpellings(code: string): { command: string[]; sensor: string[]; prefixes: string[] } {
  const names = { command: ["tempo_command"], sensor: ["tempo_sensor"] };
  const prefixes = ["tempo.", "tempo.bindings."];
  for (const statement of code.matchAll(/^[ \t]*from[ \t]+tempo(?:\.bindings)?[ \t]+import[ \t]*(?:\(([^)]*)\)|([^\n(]*)$)/gm)) {
    for (const alias of (statement[1] ?? statement[2]).matchAll(/\btempo_(command|sensor)[ \t]+as[ \t]+([A-Za-z_]\w*)/g)) {
      names[alias[1] as BindingKind].push(alias[2]);
    }
  }
  for (const statement of code.matchAll(/^[ \t]*import[ \t]+(tempo(?:\.bindings)?)[ \t]+as[ \t]+([A-Za-z_]\w*)/gm)) {
    prefixes.push(`${statement[2]}.`);
  }
  return { ...names, prefixes };
}

/** a line inside a `class` or `def` body cannot be named from the autos module; one under
 *  a top-level `if`, `try`, `with` or loop is still module level. */
function atModuleLevel(lines: readonly string[], index: number): boolean {
  let indent = /^[ \t]*/.exec(lines[index])![0].length;
  for (let i = index - 1; i >= 0 && indent > 0; i--) {
    if (!lines[i].trim()) continue;
    const own = /^[ \t]*/.exec(lines[i])![0].length;
    if (own >= indent) continue;
    if (/^[ \t]*(?:async[ \t]+)?(?:def|class)\b/.test(lines[i])) return false;
    indent = own;
  }
  return true;
}

/** module-level `name = tempo_command(...)`, `name = tempo_sensor(...)` and the
 *  decorated `@tempo_sensor def name()` forms, under any import alias. One inside a class or function is reported: the generated autos
 *  cannot see it by name. */
export function scanPythonSource(source: string, file: string): DiscoveredBinding[] {
  const code = sourceMask(source.replace(/\r\n?/g, "\n"), "python").code;
  const lines = code.split("\n");
  const lineOf = (offset: number) => code.slice(0, offset).split("\n").length - 1;
  const spell = pythonMarkerSpellings(code);
  const prefix = `(?:${spell.prefixes.map(escapeRegExp).join("|")})?`;
  const alternatives = (kind: BindingKind) => spell[kind].map(escapeRegExp).join("|");
  const found: [number, DiscoveredBinding][] = [];
  const add = (offset: number, name: string, kind: BindingKind, call = false, asynchronous = false) => found.push([offset, {
    kind, name, where: file, line: lineOf(offset) + 1, ...(call ? { call: true } : {}),
    ...(!atModuleLevel(lines, lineOf(offset)) ? { unusable: "it is inside a class or function, so the generated autos cannot name it" }
      : asynchronous ? { unusable: "it is an async def, which returns a coroutine the autos cannot run" } : {}),
  }]);
  for (const kind of ["command", "sensor"] as const) {
    const assigned = new RegExp(`^[ \\t]*(?:self\\.)?([A-Za-z_]\\w*)[ \\t]*(?::[^=\\n]*)?=\\s*(?:\\(\\s*)?${prefix}(?:${alternatives(kind)})[ \\t]*\\(`, "gm");
    for (const match of code.matchAll(assigned)) {
      const selfAttribute = /^[ \t]*self\./.test(match[0]);
      if (selfAttribute) found.push([match.index, { kind, name: match[1], where: file, line: lineOf(match.index) + 1, unusable: "it is an attribute of self, so the generated autos cannot name it" }]);
      else add(match.index, match[1], kind);
    }
  }
  // a decorated command function is a factory generated code calls; a decorated sensor
  // function is itself the supplier generated code passes on.
  for (const kind of ["command", "sensor"] as const) {
    const decorated = new RegExp(`^([ \\t]*)@[ \\t]*${prefix}(?:${alternatives(kind)})[ \\t]*$(?:\\n[ \\t]*(?:@[^\\n]*)?)*\\n\\1(async[ \\t]+)?def[ \\t]+([A-Za-z_]\\w*)`, "gm");
    for (const match of code.matchAll(decorated)) add(match.index, match[3], kind, kind === "command", match[2] !== undefined);
  }
  return found.sort(([a], [b]) => a - b).map(([, entry]) => entry);
}

/** the name a `TEMPO_COMMAND` / `TEMPO_SENSOR` marker precedes. Each marker is the
 *  declaration's type (`CommandPtr`, `std::function<bool()>`), so the name is the last
 *  identifier before the declarator's `(`, `=`, `;` or `{` at template depth zero:
 *  `TEMPO_COMMAND RobotContainer::Intake() {` names `Intake`. A command is a factory the
 *  generated autos call, so it must declare a function; a sensor is the predicate they
 *  pass on, so it must declare a variable. Any other shape is reported, not imported. */
export function scanCppSource(source: string, file: string): DiscoveredBinding[] {
  const code = sourceMask(source.replace(/\r\n?/g, "\n"), "cpp").code;
  const found: DiscoveredBinding[] = [];
  for (const marker of code.matchAll(/\bTEMPO_(COMMAND|SENSOR)\b/g)) {
    const lineStart = code.lastIndexOf("\n", marker.index) + 1;
    if (code.slice(lineStart, marker.index).trimStart().startsWith("#")) continue;
    let depth = 0;
    let end = marker.index + marker[0].length;
    for (; end < code.length; end++) {
      const c = code[end];
      if (c === "<") depth++;
      else if (c === ">") depth = Math.max(0, depth - 1);
      else if (depth === 0 && "(=;{".includes(c)) break;
    }
    const name = code.slice(marker.index + marker[0].length, end).match(/[A-Za-z_]\w*/g)?.at(-1);
    if (!name) continue;
    const kind: BindingKind = marker[1] === "COMMAND" ? "command" : "sensor";
    const declaresFunction = code[end] === "(" && !/^\(\s*\[/.test(code.slice(end));
    const unusable = kind === "command" && !declaresFunction
      ? "TEMPO_COMMAND marks a factory function the generated autos call; this declares a variable"
      : kind === "sensor" && declaresFunction
        ? "TEMPO_SENSOR marks a predicate variable the generated autos pass on; this declares a function"
        : undefined;
    found.push({ kind, name, where: file, line: code.slice(0, marker.index).split("\n").length, ...(unusable ? { unusable } : {}) });
  }
  return found;
}

/** Java: a field of another class is not a bare name in the autos class. The autos class
 *  follows from the configured autos file, relative to the source root. */
export function markJavaUsability(found: DiscoveredBinding[], autosFile: string): DiscoveredBinding[] {
  const autosClass = autosFile.trim().replace(/\\/g, "/").replace(/^(?:.*\/)?src\/main\/java\//, "")
    .replace(/\.java$/, "").replace(/\//g, ".");
  if (!autosClass) return found;
  return found.map((entry) => entry.where === autosClass ? entry
    : { ...entry, unusable: `it is a member of ${entry.where}, not of the autos class ${autosClass}` });
}

/** One declaration per reference, preferring a usable declaration over an inaccessible one. */
export function uniqueDiscovered(entries: readonly DiscoveredBinding[]): DiscoveredBinding[] {
  const found = new Map<string, DiscoveredBinding>();
  for (const entry of entries) {
    const key = `${entry.kind}:${entry.name}:${Boolean(entry.call)}`;
    const previous = found.get(key);
    if (!previous || (previous.unusable && !entry.unusable)) found.set(key, entry);
  }
  return [...found.values()];
}

export interface ImportReport {
  added: { kind: BindingKind; name: string }[];
  /** already in the registry under this language's code name. */
  matched: { kind: BindingKind; name: string }[];
  /** marked in code but not imported, with the reason. */
  skipped: { kind: BindingKind; name: string; where: string; reason: string }[];
  /** registry entries whose code name for this language no longer appears in code. */
  missing: { kind: BindingKind; label: string; name: string }[];
}

/** folds what the code declares into the registry without removing anything: a new name
 *  becomes an entry labelled with that name; an entry whose label matches and whose code
 *  name for this language is empty takes the name; an entry the code no longer declares
 *  is reported, not deleted, because its label and effect are editor-side work. */
export function mergeDiscovered(
  bindings: WorkspaceBindings,
  discovered: readonly DiscoveredBinding[],
  lang: Lang,
  newId: (kind: BindingKind) => string = (kind) => `${kind}-${crypto.randomUUID()}`,
): { bindings: WorkspaceBindings; report: ImportReport } {
  const report: ImportReport = { added: [], matched: [], skipped: [], missing: [] };
  let commands = [...bindings.commands];
  let sensors = [...bindings.sensors];
  const seen = { command: new Set<string>(), sensor: new Set<string>() };
  for (const entry of uniqueDiscovered(discovered)) {
    const ref = entry.call ? `${entry.name}()` : entry.name;
    if (seen[entry.kind].has(ref)) continue;
    seen[entry.kind].add(ref);
    if (entry.unusable) {
      report.skipped.push({ kind: entry.kind, name: entry.name, where: entry.where, reason: entry.unusable });
      continue;
    }
    const list: (NormalizedNamedCommand | SensorBinding)[] = entry.kind === "command" ? commands : sensors;
    const named = list.find((item) => item.codeRefs[lang] === ref);
    if (named) {
      report.matched.push({ kind: entry.kind, name: entry.name });
      continue;
    }
    const byLabel = list.find((item) => item.label.trim() === entry.name);
    if (byLabel && byLabel.codeRefs[lang]) {
      report.skipped.push({ kind: entry.kind, name: entry.name, where: entry.where,
        reason: `the ${KIND_NOUN[entry.kind]} labelled ${entry.name} already names ${byLabel.codeRefs[lang]} in ${lang}` });
      continue;
    }
    if (byLabel) {
      const filled = { ...byLabel, codeRefs: { ...byLabel.codeRefs, [lang]: ref } };
      if (entry.kind === "command") commands = commands.map((item) => item.id === byLabel.id ? filled as NormalizedNamedCommand : item);
      else sensors = sensors.map((item) => item.id === byLabel.id ? filled as SensorBinding : item);
      report.matched.push({ kind: entry.kind, name: entry.name });
      continue;
    }
    const codeRefs = { java: "", python: "", cpp: "", [lang]: ref };
    if (entry.kind === "command") {
      commands = [...commands, { id: newId("command"), label: entry.name, effect: { kind: "none" }, driveOwnership: "unknown", codeRefs }];
    } else {
      sensors = [...sensors, { id: newId("sensor"), label: entry.name, codeRefs }];
    }
    report.added.push({ kind: entry.kind, name: entry.name });
  }
  for (const [kind, list] of [["command", commands], ["sensor", sensors]] as const) {
    for (const item of list) {
      const name = item.codeRefs[lang];
      if (name && !seen[kind].has(name)) report.missing.push({ kind, label: item.label, name });
    }
  }
  return { bindings: { ...bindings, commands, sensors }, report };
}
