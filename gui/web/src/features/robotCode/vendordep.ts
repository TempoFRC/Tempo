// Tempo in the robot project's dependencies: the vendordep descriptor a Java
// or C++ project needs in vendordeps/, added from the copy this build carries,
// and the robotpy-tempo requirement in a RobotPy project's pyproject.toml.
import vendordeps from "virtual:tempo-vendordeps";
import { createCodeFile, readCodeFile, writeCodeFile } from "../sync/sourceFiles";
import { withSourceLock } from "../sync/codeSync";
import { logActivity } from "./codeActivity";
import { checkGradlePin, processorDescriptor, unsupportedGradleReason } from "./buildGradle";
import { readGradleProject, refreshProjectFacts, robotpyTable, robotpyTempo, tomlArray, tomlAssigns, tomlCode, type ProjectFacts } from "./projectFacts";

export type LibraryCheck =
  | { state: "installed"; value: string }
  | { state: "unsupported"; reason: string }
  | { state: "missing"; file: string; bundled: boolean; reason?: string }
  /** a Tempo descriptor for another WPILib line than the project's. */
  | { state: "mismatch"; value: string; file: string; bundled: boolean };

/** Whether the project has the Tempo library its WPILib needs. */
export function libraryCheck(facts: ProjectFacts, year: string): LibraryCheck {
  if (facts.lang === "python") {
    const requirement = robotpyTempo(facts.pyproject);
    if (requirement) return { state: "installed", value: requirement };
    return { state: "missing", file: "pyproject.toml", bundled: true,
      reason: !facts.pyproject ? "This project has no pyproject.toml." : !robotpyTable(facts.pyproject) ? "pyproject.toml has no [tool.robotpy] table." : undefined };
  }
  const file = processorDescriptor(facts, year);
  if (!file) return { state: "unsupported", reason: unsupportedGradleReason(facts) };
  const bundled = file in vendordeps.descriptors;
  if (facts.vendordeps.includes(file)) return { state: "installed", value: `vendordeps/${file}` };
  if (facts.vendordeps.length) return { state: "mismatch", value: facts.vendordeps.join(", "), file, bundled };
  return { state: "missing", file, bundled };
}

/** the bundled descriptor names no Maven repository, so its artifacts resolve only from an offline bundle in the WPILib install. */
export function offlineOnly(file: string): boolean {
  try { return !(JSON.parse(vendordeps.descriptors[file] ?? "{}") as { mavenUrls?: unknown[] }).mavenUrls?.length; } catch { return true; }
}

/** why the bundled descriptor can't be added, or null when it can. */
export function bundledReason(file: string): string | null {
  return file in vendordeps.descriptors ? null
    : `This build of Tempo doesn't carry ${file}. Install it with WPILib: Manage Vendor Libraries.`;
}

/** Adds the descriptor this build carries to the project's vendordeps folder. */
export async function addVendordep(facts: ProjectFacts, year: string): Promise<void> {
  const file = checkGradlePin(facts, year);
  const reason = bundledReason(file);
  if (reason) throw new Error(reason);
  await withSourceLock(async () => {
    checkGradlePin(facts, year, await readGradleProject(facts.root));
    await createCodeFile(facts.root, `vendordeps/${file}`, vendordeps.descriptors[file]);
  });
  const descriptor = JSON.parse(vendordeps.descriptors[file]) as { version?: string; mavenUrls?: unknown[] };
  logActivity({ tone: "success", icon: "check", title: `Added vendordeps/${file}`,
    detail: `Tempo ${descriptor.version ?? ""}. ${offlineOnly(file) ? "This copy names no download site: Gradle finds Tempo only in a WPILib install that has Tempo's offline bundle."
      : "Gradle downloads it on the next build."}`, actions: [] });
  await refreshProjectFacts();
}

/** Adds what the project's language installs Tempo with: the vendordep, or robotpy-tempo. */
export async function addTempoLibrary(facts: ProjectFacts | null, year: string): Promise<void> {
  if (!facts) throw new Error("The robot project hasn't been read yet.");
  await (facts.lang === "python" ? addRobotpyTempo(facts) : addVendordep(facts, year));
}

/** the requirement Tempo adds: the robotpy-tempo release this build matches. */
export const ROBOTPY_REQUIREMENT = `robotpy-tempo==${vendordeps.pythonVersion}`;

/**
 * `text` with `item` added at the end of the array whose brackets sit at
 * `open` and `close`, keeping its layout: on the same line for a one-line
 * array, else on a line of its own after the last item and its comment.
 */
function appendToArray(text: string, open: number, close: number, item: string): string {
  const code = tomlCode(text);
  let last = close - 1;
  while (last > open && /\s/.test(code[last])) last--;
  const quoted = `"${item}"`;
  if (last === open) return `${text.slice(0, open + 1)}${quoted}${text.slice(close)}`;
  const comma = code[last] === ",";
  if (!code.slice(open, close).includes("\n")) {
    return `${text.slice(0, last + 1)}${comma ? " " : ", "}${quoted}${text.slice(last + 1)}`;
  }
  const lineStart = text.lastIndexOf("\n", last) + 1;
  const indent = /^[ \t]*/.exec(text.slice(lineStart))![0] || "    ";
  const lineEnd = text.indexOf("\n", last);
  const newline = text[lineEnd - 1] === "\r" ? "\r\n" : "\n";
  const end = lineEnd < 0 || lineEnd > close ? close : lineEnd - (newline.length - 1);
  return `${text.slice(0, last + 1)}${comma ? "" : ","}${text.slice(last + 1, end)}${newline}${indent}${quoted},${text.slice(end)}`;
}

/** `text` with `item` in the [tool.robotpy] table's `key` list, creating the list when it is missing. */
function withListItem(text: string, key: string, item: string, present: RegExp): string {
  const table = robotpyTable(text);
  if (!table) throw new Error("pyproject.toml has no [tool.robotpy] table.");
  const array = tomlArray(text, table, key);
  if (array) {
    if (present.test(tomlCode(text).slice(array.open, array.close + 1))) return text;
    return appendToArray(text, array.open, array.close, item);
  }
  if (tomlAssigns(text, table, key)) throw new Error(`pyproject.toml sets ${key} in [tool.robotpy] to something other than a list. Add "${item}" to it by hand.`);
  const newline = text.includes("\r\n") ? "\r\n" : "\n";
  return `${text.slice(0, table.start)}${newline}${key} = ["${item}"]${text.slice(table.start)}`;
}

/** pyproject.toml with robotpy-tempo in `requires` and commands2 in `components`, which Tempo's autos run as. */
export function withRobotpyTempo(text: string, requirement = ROBOTPY_REQUIREMENT): string {
  const required = withListItem(text, "requires", requirement, /["']robotpy-tempo\b/);
  return withListItem(required, "components", "commands2", /["']commands2["']/);
}

/** Adds robotpy-tempo to the project's pyproject.toml, keeping a backup. */
export async function addRobotpyTempo(facts: ProjectFacts): Promise<void> {
  await withSourceLock(async () => {
    const current = await readCodeFile(facts.root, "pyproject.toml");
    const result = await writeCodeFile(facts.root, "pyproject.toml", current, withRobotpyTempo(current));
    logActivity({ tone: "success", icon: "pencil", title: "Added robotpy-tempo to pyproject.toml",
      detail: `${ROBOTPY_REQUIREMENT}, and commands2 in components. Run robotpy sync to install it.${result.backupPath ? " Backup kept." : ""}`,
      actions: result.backupId ? ["restore-backup"] : [], backup: result.backupId ? { root: facts.root, path: "pyproject.toml", id: result.backupId } : undefined });
  });
  await refreshProjectFacts();
}
