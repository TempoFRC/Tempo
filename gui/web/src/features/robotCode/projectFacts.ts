// What the robot project itself says about Tempo: its build file and the
// WPILib version GradleRIO pins, whether Tempo's vendordep or robotpy-tempo
// is installed, whether the annotation processor is in build.gradle, and
// where robot code configures Tempo. The Code screen's checks and the setup
// guide read these; nothing here writes.
import { create } from "zustand";
import { useEffect } from "react";
import type { Lang } from "../../planner/types";
import { setProjectRobotpy, type WpilibYear } from "../../code/wpilibNames";
import { setProjectWpilib } from "../robot/deriveConstraints";
import { useRobotStore } from "../robot/robotStore";
import { isTauri } from "../../platform/tauriBridge";
import { readCodeFile } from "../sync/sourceFiles";
import { desktopCodeReader, robotProjectRoot, type CodeReader } from "../bindings/codeImport";
import { useSettingsStore } from "../settings/settingsStore";
import { desktopFolderLister, folderSeparator, type FolderLister } from "./robotFolder";
import type { CodeDestinations } from "./destinations";
import { readBackOn, useCodeSyncStore } from "../sync/syncStore";
import { checkFromCall, projectCall, scanConfigure, scannedFiles, type ConfigureFacts } from "./configureScan";

export type GradleFile = "build.gradle" | "build.gradle.kts";

export interface ProjectFacts {
  /** the robot project folder: the one holding build.gradle, or robot.py. */
  root: string;
  lang: Lang;
  gradle: { path: GradleFile; text: string } | null;
  /** the GradleRIO plugin version build.gradle applies. */
  gradleRio: string | null;
  /** `robotpy_version` in pyproject.toml. */
  robotpy: string | null;
  /** the WPILib year the project builds against, from GradleRIO or RobotPy. */
  year: WpilibYear | null;
  /** the Tempo descriptors in vendordeps/ (Java and C++). */
  vendordeps: string[];
  pyproject: string | null;
  /** the configure calls in the project's source; null when it could not be read. */
  configure: ConfigureFacts | null;
  error?: string;
}

/** a build script with its comments blanked, line breaks kept, so a commented-out line never counts. */
export function withoutComments(text: string): string {
  let out = "";
  for (let i = 0; i < text.length; i++) {
    const c = text[i], next = text[i + 1];
    if (c === '"' || c === "'") {
      // a string runs to its closing quote or the end of its line.
      let j = i + 1;
      while (j < text.length && text[j] !== c && text[j] !== "\n") j += text[j] === "\\" && text[j + 1] !== "\n" ? 2 : 1;
      out += text.slice(i, j + 1);
      i = j;
    } else if (c === "/" && next === "/") {
      while (i < text.length && text[i] !== "\n") { out += " "; i++; }
      i--;
    } else if (c === "/" && next === "*") {
      const end = text.indexOf("*/", i + 2);
      const stop = end < 0 ? text.length : end + 2;
      out += text.slice(i, stop).replace(/[^\n]/g, " ");
      i = stop - 1;
    } else out += c;
  }
  return out;
}

const GRADLE_RIO = /\bid\s*\(?\s*["'](?:edu\.wpi\.first|org\.wpilib)\.GradleRIO["']\s*\)?\s*version\s*\(?\s*["']([^"']+)["']/;

/** the GradleRIO version a build script applies. */
export function gradleRioVersion(text: string): string | null {
  return GRADLE_RIO.exec(withoutComments(text))?.[1] ?? null;
}

/** TOML with its comments blanked, strings and line breaks kept, so offsets match the text. */
export function tomlCode(text: string): string {
  let out = "", quote = "";
  for (let i = 0; i < text.length; i++) {
    const c = text[i];
    if (quote) {
      out += c;
      if (c === "\\" && quote === '"' && text[i + 1] !== "\n") out += text[++i] ?? "";
      else if (c === quote || c === "\n") quote = "";
    } else if (c === '"' || c === "'") { quote = c; out += c; }
    else if (c === "#") { while (i < text.length && text[i] !== "\n" && text[i] !== "\r") { out += " "; i++; } i--; }
    else out += c;
  }
  return out;
}

/** `robotpy_version` in pyproject.toml's [tool.robotpy] table. */
export function robotpyVersion(text: string): string | null {
  const table = robotpyTable(text);
  return table ? /^[ \t]*robotpy_version[ \t]*=[ \t]*["']([^"']+)["']/m.exec(tomlCode(text).slice(table.start, table.end))?.[1] ?? null : null;
}

/** the WPILib year a GradleRIO or RobotPy version builds against; null for a year Tempo has no build for. */
export function wpilibYearOf(version: string | null): WpilibYear | null {
  const year = /^(\d{4})\./.exec(version ?? "")?.[1];
  return year === "2026" || year === "2027" ? year : null;
}

/** where pyproject.toml's [tool.robotpy] table starts and ends. */
export function robotpyTable(text: string): { start: number; end: number; header: number } | null {
  const code = tomlCode(text);
  const header = /^[ \t]*\[tool\.robotpy\][ \t]*$/m.exec(code);
  if (!header) return null;
  const start = header.index + header[0].length;
  // the next table header ends this one; a line starting with `[` inside a multi-line array is a value, not a header.
  const next = /^[ \t]*\[\[?[A-Za-z_"'][^\]\n]*\]\]?[ \t]*\r?$/m.exec(code.slice(start));
  return { header: header.index, start, end: next ? start + next.index : text.length };
}

/** the robotpy-tempo requirement pyproject.toml lists, as written. */
export function robotpyTempo(text: string | null): string | null {
  if (!text) return null;
  const table = robotpyTable(text);
  if (!table) return null;
  const requires = tomlArray(text, table, "requires");
  return requires ? /["'](robotpy-tempo\b[^"']*)["']/.exec(tomlCode(text).slice(requires.open, requires.close + 1))?.[1] ?? null : null;
}

/** Where the [tool.robotpy] table assigns `key` an array: the offsets of its brackets. */
export function tomlArray(text: string, table: { start: number; end: number }, key: string): { open: number; close: number } | null {
  const code = tomlCode(text);
  const assignment = new RegExp(`^[ \\t]*${key}[ \\t]*=[ \\t]*\\[`, "m").exec(code.slice(table.start, table.end));
  if (!assignment) return null;
  const open = table.start + assignment.index + assignment[0].length - 1;
  let depth = 0, quote = "";
  for (let i = open; i < code.length; i++) {
    const c = code[i];
    if (quote) { if (c === "\\" && quote === '"') i++; else if (c === quote) quote = ""; }
    else if (c === '"' || c === "'") quote = c;
    else if (c === "[") depth++;
    else if (c === "]" && --depth === 0) return { open, close: i };
  }
  return null;
}

export const TEMPO_DESCRIPTOR = /^Tempo(?:-wpilib2027-[A-Za-z0-9_]+)?\.json$/;


/** Reads what the project says about Tempo, for the project that holds `codebaseDir`. */
export async function readProjectFacts(codebaseDir: string, lang: Lang, destinations: CodeDestinations,
  lister: FolderLister = desktopFolderLister, read: (root: string, path: string) => Promise<string> = readCodeFile,
  sources: CodeReader = { list: desktopCodeReader.list, read }, known?: readonly string[]): Promise<ProjectFacts> {
  const root = robotProjectRoot(codebaseDir);
  const facts: ProjectFacts = { root, lang, gradle: null, gradleRio: null, robotpy: null, year: null, vendordeps: [], pyproject: null, configure: null };
  facts.configure = await scanConfigure(codebaseDir, lang, destinations, sources, known).catch(() => null);
  const entries = new Set(await lister.list(root, 1));
  if (lang === "python") {
    if (entries.has("pyproject.toml")) facts.pyproject = await read(root, "pyproject.toml");
    facts.robotpy = facts.pyproject ? robotpyVersion(facts.pyproject) : null;
    facts.year = wpilibYearOf(facts.robotpy);
    return facts;
  }
  const path = (["build.gradle", "build.gradle.kts"] as const).find((name) => entries.has(name));
  if (path) {
    const text = await read(root, path);
    facts.gradle = { path, text };
    facts.gradleRio = gradleRioVersion(text);
    facts.year = wpilibYearOf(facts.gradleRio);
  }
  if (entries.has("vendordeps/")) {
    const listed = await lister.list(`${root}${folderSeparator(root)}vendordeps`, 1).catch(() => [] as string[]);
    facts.vendordeps = listed.filter((name) => TEMPO_DESCRIPTOR.test(name)).sort();
  }
  return facts;
}

interface FactsState {
  facts: ProjectFacts | null;
  /** the project and language the facts were read for. */
  key: string;
  reading: boolean;
}

export const useProjectFactsStore = create<FactsState>(() => ({ facts: null, key: "", reading: false }));

// generated Python follows the RobotPy release the connected project pins.
useProjectFactsStore.subscribe((state) => setProjectRobotpy(state.facts?.lang === "python" ? state.facts.robotpy : null));
// a stated 12 V speed follows the motor models of the WPILib the connected project pins.
useProjectFactsStore.subscribe((state) => setProjectWpilib(state.facts?.gradleRio ?? state.facts?.robotpy ?? null));
// the alliance field reads the check the project's configure call passes, from the facts of the project open now.
useProjectFactsStore.subscribe((state, previous) => {
  if (state.facts === previous.facts || !state.facts?.configure) return;
  const { codebaseDir, defaultLang } = useSettingsStore.getState();
  const robot = useRobotStore.getState();
  // a scan stores the class it read in the config's home, so the facts' key can trail the settings by that one change.
  if (state.facts.lang !== defaultLang || state.facts.root !== robotProjectRoot(codebaseDir) || !robot.hydrated
    || !readBackOn(useCodeSyncStore.getState(), "config")) return;
  const call = projectCall(state.facts.configure);
  const patch = call && checkFromCall(robot.config, call);
  if (patch) robot.setRobot(patch);
});

let run = 0;
/** every this many refreshes of one project the whole source is read; the ones between read only the files with a call. */
const FULL_SCAN_EVERY = 5;
let sinceFullScan = 0;

/**
 * Reads the current project's facts again; the screens showing them follow.
 * `full` reads every source file for configure calls, as a first read, a
 * window focus and Run checks again do.
 */
export async function refreshProjectFacts(full = false): Promise<void> {
  const { codebaseDir, defaultLang, robotCode } = useSettingsStore.getState();
  const key = JSON.stringify([codebaseDir, defaultLang, robotCode[defaultLang]]);
  if (!isTauri() || !codebaseDir) { useProjectFactsStore.setState({ facts: null, key, reading: false }); return; }
  const current = ++run;
  const before = useProjectFactsStore.getState();
  const found = before.key === key && before.facts?.configure ? scannedFiles(before.facts.configure) : [];
  const quick = !full && found.length > 0 && ++sinceFullScan < FULL_SCAN_EVERY;
  if (!quick) sinceFullScan = 0;
  useProjectFactsStore.setState({ reading: true, ...(before.key !== key ? { facts: null, key } : {}) });
  let facts: ProjectFacts;
  try { facts = await readProjectFacts(codebaseDir, defaultLang, robotCode[defaultLang], undefined, undefined, undefined, quick ? found : undefined); }
  catch (error) {
    facts = { root: robotProjectRoot(codebaseDir), lang: defaultLang, gradle: null, gradleRio: null, robotpy: null, year: null, vendordeps: [],
      pyproject: null, configure: null, error: error instanceof Error ? error.message : String(error) };
  }
  if (current === run) useProjectFactsStore.setState({ facts, key, reading: false });
}

/** Reads a newly chosen project and takes the WPILib year its GradleRIO or RobotPy version names. */
export async function adoptProjectYear(codebaseDir: string): Promise<void> {
  const chosen = useSettingsStore.getState();
  const lang = chosen.defaultLang;
  // a read of its own: the screens' refreshes may supersede a shared one before it lands.
  const facts = await readProjectFacts(codebaseDir, chosen.defaultLang, chosen.robotCode[chosen.defaultLang]);
  const settings = useSettingsStore.getState();
  // the year read is the chosen language's build; a language changed meanwhile reads another file.
  if (facts.year && settings.codebaseDir === codebaseDir && settings.defaultLang === lang && facts.year !== settings.wpilibYear) {
    settings.update({ wpilibYear: facts.year });
  }
  await refreshProjectFacts();
}

/** how often a screen showing the facts reads them again. */
const REFRESH_MS = 2000;

/** The current project's facts, read now and again while a screen shows them; null until read or with no project. */
export function useProjectFacts(): ProjectFacts | null {
  const root = useSettingsStore((state) => state.codebaseDir);
  const lang = useSettingsStore((state) => state.defaultLang);
  const destinations = useSettingsStore((state) => state.robotCode[state.defaultLang]);
  const key = JSON.stringify([root, lang, destinations]);
  const state = useProjectFactsStore();
  useEffect(() => {
    void refreshProjectFacts(true);
    if (!isTauri()) return;
    const interval = setInterval(() => void refreshProjectFacts(), REFRESH_MS);
    const focus = () => void refreshProjectFacts(true);
    window.addEventListener("focus", focus);
    return () => { clearInterval(interval); window.removeEventListener("focus", focus); };
  }, [key]);
  return state.key === key ? state.facts : null;
}
