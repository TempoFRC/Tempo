import { sourceMask } from "../../code/existing";
import { escapeRegExp } from "../../code/codeSyntax";
import type { Lang } from "../../planner/types";
import { invoke } from "../../platform/tauriBridge";
import { readCodeFile } from "../sync/sourceFiles";
import {
  JAVA_MANIFEST_PATH, markJavaUsability, parseJavaManifest, scanCppSource, scanPythonSource,
  type DiscoveredBinding,
} from "./codeDiscovery";

/** the file access the import needs; the desktop bridge in the app, a fake in tests. */
export interface CodeReader {
  list(root: string, extensions: string[]): Promise<string[]>;
  read(root: string, path: string): Promise<string>;
}

export const desktopCodeReader: CodeReader = {
  list: (root, extensions) => invoke<string[]>("list_code_files", { root, extensions }),
  read: readCodeFile,
};

const CPP_EXTENSIONS = ["h", "hh", "hpp", "cc", "cpp", "cxx"];

const isAbsolute = (path: string) => path.startsWith("/") || /^[A-Za-z]:[\\/]/.test(path) || path.startsWith("\\\\");

/** the Gradle project that holds a Java or C++ source folder: the folder before
 *  `src/main/java` or `src/main/cpp`, wherever in the path the code folder points
 *  (`…/src/main/java/frc/robot` too). Any other folder, such as a RobotPy project,
 *  is taken as the project itself. */
export function robotProjectRoot(codebaseDir: string): string {
  const trimmed = codebaseDir.replace(/[\\/]+$/, "");
  const match = /^(.*?)[\\/]+src[\\/]+main[\\/]+(?:java|cpp)(?:[\\/].*)?$/.exec(trimmed);
  return match ? match[1] : trimmed;
}

export interface CodeLocation {
  codebaseDir: string;
  /** the autos file, relative to codebaseDir; empty when none is configured. */
  codebaseFile: string;
  lang: Lang;
}

export interface Discovery {
  found: DiscoveredBinding[];
  /** sources that could not be read (too large, not UTF-8), with the reader's reason. */
  unreadable: { file: string; reason: string }[];
}

/** where the docs explain setting up annotation detection for a robot project. */
export const ANNOTATION_SETUP_URL = "https://docs.tempofrc.com/getting-started/installation/#java-annotation-processor";

/** a Java project with no annotation list: the processor is missing or the project is unbuilt. */
export class MissingAnnotationList extends Error {}

/** what the robot code marks for the editor, in the project's language. Java reads the
 *  annotation processor's list from the build output; Python and C++ are read from source. */
export async function discoverFromCode(location: CodeLocation, reader: CodeReader): Promise<Discovery> {
  const { codebaseDir, codebaseFile, lang } = location;
  if (!codebaseDir.trim()) throw new Error("Choose the robot project on the Robot Code page first.");
  if (!isAbsolute(codebaseDir.trim())) {
    throw new Error(`The robot code folder ${codebaseDir} is not a full path. Choose the robot project on the Robot Code page.`);
  }
  if (lang === "java") {
    const root = robotProjectRoot(codebaseDir);
    let text: string;
    try {
      text = await reader.read(root, JAVA_MANIFEST_PATH);
    } catch (error) {
      const reason = error instanceof Error ? error.message : String(error);
      // the desktop reader names the folder when the folder itself cannot be opened
      // (desktop/src/code_sync.rs); only a missing list file means an unbuilt project.
      if (/codebase directory/i.test(reason) || !/no such file|os error 2|not found/i.test(reason)) {
        throw new Error(`Could not read ${root}/${JAVA_MANIFEST_PATH} (${reason}).`);
      }
      throw new MissingAnnotationList(`Tempo's annotation processor isn't set up in this project, or the project hasn't been built since it was added. `
        + `No annotation list at ${root}/${JAVA_MANIFEST_PATH} (${reason}).`);
    }
    const found = markJavaUsability(parseJavaManifest(text), codebaseFile);
    const unreadable: Discovery["unreadable"] = [];
    let files: string[];
    try { files = await reader.list(root, ["java"]); }
    catch { return { found, unreadable }; }
    const sources = new Map<string, string>();
    for (const entry of found) {
      const ownerPath = entry.where.replace(/\./g, "/");
      const file = files.filter((path) => {
        const classPath = path.replace(/\\/g, "/").replace(/^.*?src\/main\/java\//, "").replace(/\.java$/, "");
        return ownerPath === classPath || ownerPath.startsWith(`${classPath}/`);
      }).sort((a, b) => b.length - a.length)[0];
      if (!file) continue;
      if (!sources.has(file)) {
        try { sources.set(file, sourceMask((await reader.read(root, file)).replace(/\r\n?/g, "\n"), "java").code); }
        catch (error) {
          unreadable.push({ file, reason: error instanceof Error ? error.message : String(error) });
          sources.set(file, "");
        }
      }
      const code = sources.get(file)!;
      if (!code) continue;
      entry.file = file;
      const marker = entry.kind === "command" ? "TempoCommand" : "TempoSensor";
      const name = escapeRegExp(entry.name);
      const matches = [...code.matchAll(new RegExp(`@(?:[\\w$]+\\.)*${marker}\\b[^;{}]*?\\b${name}\\b`, "g"))];
      if (matches.length === 1) entry.line = code.slice(0, matches[0].index).split("\n").length;
    }
    return { found, unreadable };
  }
  // a GradleRIO C++ project keeps headers in src/main/include beside src/main/cpp.
  const scanRoot = lang === "cpp" ? codebaseDir.replace(/([\\/]src[\\/]main)[\\/]cpp[\\/]*$/, "$1") : codebaseDir;
  const files = await reader.list(scanRoot, lang === "python" ? ["py"] : CPP_EXTENSIONS);
  const found: DiscoveredBinding[] = [];
  const unreadable: Discovery["unreadable"] = [];
  for (const file of files) {
    let source: string;
    try {
      source = await reader.read(scanRoot, file);
    } catch (error) {
      unreadable.push({ file, reason: error instanceof Error ? error.message : String(error) });
      continue;
    }
    found.push(...(lang === "python" ? scanPythonSource(source, file) : scanCppSource(source, file)));
  }
  const autosFile = codebaseFile.trim().replace(/\\/g, "/");
  if (lang !== "python" || !autosFile) return { found, unreadable };
  // a module-level name in another module is not a name in the autos module.
  return {
    found: found.map((entry) => entry.unusable || entry.where === autosFile ? entry
      : { ...entry, unusable: `it is declared in ${entry.where}, not in the autos file ${autosFile}` }),
    unreadable,
  };
}
