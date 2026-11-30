// Tempo's annotation processor in a Java project's build.gradle: whether it
// is there, the 2 lines Tempo offers to add, and adding or removing them.
// The 2 lines read the artifact version from the vendordep descriptor, so
// a Tempo update needs no edit here. They are found again by their own text,
// wherever they sit, so nothing needs to remember that Tempo added them.
import { create } from "zustand";
import vendordeps from "virtual:tempo-vendordeps";
import { readCodeFile, writeCodeFile } from "../sync/sourceFiles";
import { withSourceLock } from "../sync/codeSync";
import { clearProjectDiscovery } from "../bindings/BindingDiscovery";
import { logActivity } from "./codeActivity";
import { fileDiff, textLines } from "./codeDiff";
import { refreshProjectFacts, withoutComments, type GradleFile, type ProjectFacts } from "./projectFacts";
import type { CodeArea } from "./codeRows";
import type { CodeFile } from "./codeFiles";

/** missing: no processor; tempo: Tempo's 2 lines; present: the processor in a form of the project's own. */
export type ProcessorState = "missing" | "tempo" | "present";

const PROCESSOR = /\bannotationProcessor\s*\(?\s*["']com\.tempo:tempo-java:/;
const LINE_ONE = {
  groovy: /^([ \t]*)def tempoJson = new groovy\.json\.JsonSlurper\(\)\.parseText\(file\("vendordeps\/(Tempo[\w-]*\.json)"\)\.text\)[ \t]*$/,
  kts: /^([ \t]*)val tempoJson = groovy\.json\.JsonSlurper\(\)\.parseText\(file\("vendordeps\/(Tempo[\w-]*\.json)"\)\.readText\(\)\) as Map<\*, \*>[ \t]*$/,
};
const LINE_TWO = {
  groovy: 'annotationProcessor "com.tempo:tempo-java:$tempoJson.version"',
  kts: 'annotationProcessor("com.tempo:tempo-java:${tempoJson["version"]}")',
};

const dialect = (path: GradleFile) => path.endsWith(".kts") ? "kts" : "groovy";

/** The 2 lines Tempo adds, reading the version from `descriptor` in vendordeps/. */
export function processorLines(path: GradleFile, descriptor: string, indent = "    "): [string, string] {
  return dialect(path) === "kts"
    ? [`${indent}val tempoJson = groovy.json.JsonSlurper().parseText(file("vendordeps/${descriptor}").readText()) as Map<*, *>`, `${indent}${LINE_TWO.kts}`]
    : [`${indent}def tempoJson = new groovy.json.JsonSlurper().parseText(file("vendordeps/${descriptor}").text)`, `${indent}${LINE_TWO.groovy}`];
}

/** Where Tempo's 2 lines sit (0-based first line) and the descriptor they read, or null. */
export function tempoLines(text: string, path: GradleFile): { line: number; descriptor: string } | null {
  // both lines must be exactly Tempo's in the file, and code once comments are blanked, so a commented-out
  // copy never counts and removing them never takes part of a comment with them.
  const raw = textLines(text);
  const code = textLines(withoutComments(text));
  const kind = dialect(path);
  const matches = (lines: readonly string[], index: number) => {
    const first = LINE_ONE[kind].exec(lines[index]);
    return first && lines[index + 1] === `${first[1]}${LINE_TWO[kind]}` ? first : null;
  };
  for (let index = 0; index + 1 < raw.length; index++) {
    const first = matches(raw, index);
    if (first && matches(code, index)) return { line: index, descriptor: first[2] };
  }
  return null;
}

export function processorState(text: string, path: GradleFile): ProcessorState {
  if (tempoLines(text, path)) return "tempo";
  return PROCESSOR.test(withoutComments(text)) ? "present" : "missing";
}

/** the top-level `dependencies { … }` block: the offsets of its braces. */
function dependenciesBlock(text: string): { open: number; close: number } | null {
  const code = withoutComments(text);
  let depth = 0;
  for (let i = 0; i < code.length; i++) {
    const c = code[i];
    if (c === '"' || c === "'") {
      let j = i + 1;
      while (j < code.length && code[j] !== c && code[j] !== "\n") j += code[j] === "\\" ? 2 : 1;
      i = j;
    } else if (c === "{") {
      if (depth === 0 && /\bdependencies\s*$/.test(code.slice(Math.max(0, i - 40), i))) {
        let inner = 1;
        for (let k = i + 1; k < code.length; k++) {
          if (code[k] === "{") inner++;
          else if (code[k] === "}" && --inner === 0) return { open: i, close: k };
        }
        return null;
      }
      depth++;
    } else if (c === "}") depth = Math.max(0, depth - 1);
  }
  return null;
}

/**
 * `text` with Tempo's 2 lines inside its top-level dependencies block: right
 * after the WPILib annotation processor when the block has it, else at the
 * block's end. Throws when there is no such block.
 */
export function insertProcessor(text: string, path: GradleFile, descriptor: string): { text: string; line: number } {
  const block = dependenciesBlock(text);
  if (!block) throw new Error(`${path} has no dependencies block to add the annotation processor to.`);
  const newline = text.includes("\r\n") ? "\r\n" : "\n";
  const lines = text.split(/\r?\n/);
  const lineOf = (offset: number) => text.slice(0, offset).split(/\r?\n/).length - 1;
  const first = lineOf(block.open) + 1, last = lineOf(block.close);
  const code = withoutComments(text).split(/\r?\n/);
  const inside = lines.slice(first, last).map((line, index) => ({ line, index: first + index, code: code[first + index] }));
  // the WPILib processor counts as the anchor only where it is code, not in a comment.
  const anchor = inside.find((entry) => /\bannotationProcessor\b.*\bwpilibAnnotations\b/.test(entry.code));
  const body = inside.find((entry) => entry.code.trim());
  const indent = /^[ \t]*/.exec(anchor?.line ?? body?.line ?? "")![0] || "    ";
  const at = anchor ? anchor.index + 1 : last;
  const added = processorLines(path, descriptor, indent);
  // a block closed on the line it opens (`dependencies { }`) is split so the lines go inside it.
  if (first > last) {
    return { text: `${text.slice(0, block.close)}${newline}${added.join(newline)}${newline}${text.slice(block.close)}`, line: last + 1 };
  }
  return { text: [...lines.slice(0, at), ...added, ...lines.slice(at)].join(newline), line: at };
}

/** `text` without Tempo's 2 lines; throws when they are not there as Tempo wrote them. */
export function removeProcessor(text: string, path: GradleFile): string {
  const found = tempoLines(text, path);
  if (!found) throw new Error(`Tempo's 2 lines are no longer in ${path} as Tempo wrote them. Remove them by hand.`);
  const newline = text.includes("\r\n") ? "\r\n" : "\n";
  const lines = text.split(/\r?\n/);
  lines.splice(found.line, 2);
  return lines.join(newline);
}

/**
 * The descriptor the 2 lines read: the Tempo descriptor the project already
 * has, else the one this project's WPILib needs (Tempo.json for 2026, the
 * bundle matching GradleRIO for 2027, the default bundle when none does).
 */
export function processorDescriptor(facts: Pick<ProjectFacts, "vendordeps" | "year" | "gradleRio">, year: string): string {
  if (facts.vendordeps.length === 1) return facts.vendordeps[0];
  return descriptorFor(facts.year ?? year, facts.gradleRio);
}

/** The Tempo vendordep file a project needs for its WPILib, as java/build.gradle names it. */
export function descriptorFor(year: string, gradleRio: string | null): string {
  if (year !== "2027") return "Tempo.json";
  const bundle = vendordeps.bundles.find((entry) => entry.wpilibVersion === gradleRio)
    ?? vendordeps.bundles.find((entry) => entry.id === vendordeps.defaultBundle) ?? vendordeps.bundles[0];
  return bundle.fileName;
}

/** build.gradle offers dismissed with Not now, per project folder, while the app runs. */
export const useGradleOffer = create<{ dismissed: Record<string, boolean> }>(() => ({ dismissed: {} }));
export const dismissProcessorOffer = (root: string) =>
  useGradleOffer.setState({ dismissed: { ...useGradleOffer.getState().dismissed, [root]: true } });

/** The build.gradle row of the Code screen's file list, for a Java project. */
export function gradleFile(facts: ProjectFacts, year: string, dismissed: boolean): CodeFile | null {
  if (facts.lang !== "java" || !facts.gradle) return null;
  const { path, text } = facts.gradle;
  const state = processorState(text, path);
  const descriptor = processorDescriptor(facts, year);
  const vendordep = facts.vendordeps.includes(descriptor);
  const offered = state === "missing" && !dismissed;
  let after = text;
  if (offered) { try { after = insertProcessor(text, path, descriptor).text; } catch { after = text; } }
  const base: CodeFile = {
    id: "gradle", group: "writes", name: path, dir: "", changes: 0, needs: false, whole: false, place: false,
    what: state === "tempo" ? "Annotation processor · added" : state === "present" ? "Annotation processor · in the file" : "Annotation processor · offered",
    chip: state === "missing" ? dismissed ? { text: "Not added", tone: "muted" } : { text: "Offer", tone: "info" } : { text: "Up to date", tone: "success" },
    card: null, before: text, after, language: "java", location: { root: facts.root, path },
  };
  if (state === "tempo") {
    return { ...base, card: { tone: "success", icon: "check", title: "Annotation processor added",
      lines: [{ text: "Next build: Library fills in with what you mark, and Tempo can offer to mark commands you use." }],
      actions: [{ id: "undo-processor", label: "Undo", title: "Removes the 2 lines; a backup is kept" }] } };
  }
  if (!offered) return base;
  return { ...base, card: { tone: "info", icon: "info", title: "Add Tempo's annotation processor?",
    lines: [{ text: "It lets Tempo list what you mark with @TempoCommand and @TempoSensor, and makes the compiler catch a renamed or mistyped command." },
      vendordep ? { text: "Tempo adds the 2 green lines below and keeps a backup." }
        : { key: "First:", text: `the lines read the version from vendordeps/${descriptor}, which this project doesn't have yet. Add Tempo's vendordep first.` }],
    actions: [{ id: "add-processor", label: "Add the 2 lines", primary: true, disabled: !vendordep,
      title: vendordep ? "Adds the 2 lines to the dependencies block and keeps a backup" : `Needs vendordeps/${descriptor}` },
      { id: "dismiss-processor", label: "Not now" }] } };
}

/** build.gradle's code area: the file, with Tempo's 2 lines marked as Tempo's and, while offered, as added. */
export function gradleArea(file: CodeFile): CodeArea | null {
  if (file.after === null) return null;
  const path = file.name as GradleFile;
  const diff = fileDiff(file.before ?? "", file.after);
  const found = tempoLines(file.after, path);
  const owned = found ? [found.line, found.line + 1] : [];
  return { text: textLines(file.after).join("\n"), diff: { added: diff.added, removed: diff.removed, owned,
    bands: found ? [{ before: found.line, title: "Tempo's annotation processor", where: "2 lines, written once" }] : [] } };
}

/** Writes build.gradle under the source lock, if it is still what was read, and logs it. */
async function rewriteGradle(facts: ProjectFacts, change: (text: string, path: GradleFile) => string, title: string, detail: string) {
  if (!facts.gradle) throw new Error("This project has no build.gradle.");
  const { path } = facts.gradle;
  await withSourceLock(async () => {
    const current = await readCodeFile(facts.root, path);
    const next = change(current, path);
    const result = await writeCodeFile(facts.root, path, current, next);
    logActivity({ tone: "success", icon: "pencil", title, detail: result.backupPath ? `${detail} Backup kept.` : detail,
      actions: result.backupId ? ["restore-backup"] : [], backup: result.backupId ? { root: facts.root, path, id: result.backupId } : undefined });
  });
  clearProjectDiscovery();
  await refreshProjectFacts();
}

/** Adds Tempo's 2 lines to build.gradle, keeping a backup. */
export function addProcessor(facts: ProjectFacts, year: string): Promise<void> {
  const descriptor = processorDescriptor(facts, year);
  return rewriteGradle(facts, (text, path) => {
    if (processorState(text, path) !== "missing") throw new Error(`${path} already has the annotation processor.`);
    return insertProcessor(text, path, descriptor).text;
  }, `Added the annotation processor to ${facts.gradle?.path ?? "build.gradle"}`, `2 lines that read vendordeps/${descriptor}.`);
}

/** Removes Tempo's 2 lines from build.gradle, keeping a backup. */
export function undoProcessor(facts: ProjectFacts): Promise<void> {
  return rewriteGradle(facts, removeProcessor, `Removed the annotation processor from ${facts.gradle?.path ?? "build.gradle"}`, "Tempo's 2 lines are gone.");
}
