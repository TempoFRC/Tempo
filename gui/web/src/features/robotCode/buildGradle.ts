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
import { readGradleProject, refreshProjectFacts, withoutComments, wpilibYearOf, type GradleFile, type GradleProject, type ProjectFacts } from "./projectFacts";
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

/**
 * A build script with its comments and strings blanked, line breaks kept, so
 * a brace in either never counts: Groovy and Kotlin strings in one quote run
 * to the closing quote or the end of the line, and in three quotes to the
 * closing three.
 */
function scriptCode(text: string): string {
  const code = withoutComments(text);
  let out = "";
  for (let i = 0; i < code.length; i++) {
    const c = code[i];
    if (c !== '"' && c !== "'") { out += c; continue; }
    const triple = code.startsWith(c.repeat(3), i);
    let end: number;
    if (triple) {
      const close = code.indexOf(c.repeat(3), i + 3);
      end = close < 0 ? code.length : close + 3;
    } else {
      end = i + 1;
      while (end < code.length && code[end] !== c && code[end] !== "\n") end += code[end] === "\\" ? 2 : 1;
      end = Math.min(end + 1, code.length);
    }
    out += code.slice(i, end).replace(/[^\r\n]/g, " ");
    i = end - 1;
  }
  return out;
}

/** the top-level `dependencies { … }` block: the offsets of its braces. */
function dependenciesBlock(text: string): { open: number; close: number } | null {
  const code = scriptCode(text);
  let depth = 0;
  for (let i = 0; i < code.length; i++) {
    const c = code[i];
    if (c === "{") {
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

/** The descriptor for the read GradleRIO pin, or the workspace year when there is no pin. */
export function processorDescriptor(facts: Pick<ProjectFacts, "year" | "gradleRio" | "gradleRioUnresolved" | "error">, year: string): string | null {
  return facts.error || facts.gradleRioUnresolved ? null : descriptorFor(facts.year ?? year, facts.gradleRio);
}

/**
 * Whether a 2027 bundle built for WPILib `built` runs on `gradleRio`: an alpha on itself
 * alone, a `2027.1-1.0-beta` build on that release and later ones for the same image and
 * major version. Tempo's runtime check follows the same rule (wpilibVersionGuard.json).
 */
function bundleRunsOn(built: string, gradleRio: string): boolean {
  if (built === gradleRio) return true;
  const image = /^(2027\.[1-9]\d*-[1-9]\d*)\.(\d+)(?:-(?:alpha|beta|rc))?$/;
  const from = image.exec(built), to = image.exec(gradleRio);
  return !!from && !!to && from[1] === to[1] && Number(to[2]) >= Number(from[2]);
}

/** The Tempo vendordep file for a supported WPILib version. */
export function descriptorFor(year: string, gradleRio: string | null): string | null {
  const target = gradleRio === null ? year : wpilibYearOf(gradleRio);
  if (target === "2026") {
    if (gradleRio === null) return "Tempo.json";
    // Stable WPILib releases keep their API compatible through the season.
    const stable = /^2026\.(0|[1-9]\d*)\.(0|[1-9]\d*)$/;
    const pin = stable.exec(gradleRio), builtFor = stable.exec(vendordeps.wpilib2026Version);
    if (!pin || !builtFor) return null;
    const [minor, patch] = pin.slice(1).map(Number), [minMinor, minPatch] = builtFor.slice(1).map(Number);
    return Number.isSafeInteger(minor) && Number.isSafeInteger(patch) && minor !== 424242
      && (minor > minMinor || minor === minMinor && patch >= minPatch) ? "Tempo.json" : null;
  }
  if (target !== "2027") return null;
  const bundle = gradleRio === null
    ? vendordeps.bundles.find((entry) => entry.id === vendordeps.defaultBundle)
    : vendordeps.bundles.find((entry) => bundleRunsOn(entry.wpilibVersion, gradleRio));
  return bundle?.fileName ?? null;
}

export function unsupportedGradleReason(facts: Pick<ProjectFacts, "gradleRio" | "gradleRioUnresolved" | "error">): string {
  return facts.error ? "Tempo couldn't read the project. Run checks again."
    : facts.gradleRioUnresolved ? "Tempo can't determine this project's GradleRIO version."
      : facts.gradleRio === null ? "This build of Tempo has no vendordep for the selected WPILib year."
        : `This build of Tempo doesn't support GradleRIO ${facts.gradleRio}.`;
}

/** Resolve the descriptor again before a write. A different pin needs another review. */
export function checkGradlePin(facts: ProjectFacts, year: string, now: GradleProject = facts): string {
  const descriptor = processorDescriptor({ ...now, error: facts.error }, year);
  if (!descriptor) throw new Error(unsupportedGradleReason({ ...now, error: facts.error }));
  if (now.gradleRio !== facts.gradleRio || now.gradle?.path !== facts.gradle?.path) {
    throw new Error("GradleRIO changed. Run checks again before writing.");
  }
  return descriptor;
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
  const vendordep = descriptor !== null && facts.vendordeps.includes(descriptor);
  const offered = state === "missing" && !dismissed;
  let after = text;
  if (offered && descriptor) { try { after = insertProcessor(text, path, descriptor).text; } catch { after = text; } }
  const base: CodeFile = {
    id: "gradle", group: "writes", name: path, dir: "", changes: 0, needs: false, whole: false, place: false,
    what: state === "tempo" ? "Annotation processor · added" : state === "present" ? "Annotation processor · in the file" : "Annotation processor · offered",
    chip: state === "missing" ? dismissed ? { text: "Not added", tone: "muted" } : { text: "Offer", tone: "info" } : { text: "Up to date", tone: "success" },
    card: null, before: text, after, language: "java", location: { root: facts.root, path },
  };
  if (!descriptor) return { ...base, what: "Annotation processor unavailable", chip: { text: "Unavailable", tone: "accent" },
    card: { tone: "accent", icon: "warning", title: "Annotation processor unavailable",
      lines: [{ text: unsupportedGradleReason(facts) }],
      actions: state === "tempo" ? [{ id: "undo-processor", label: "Undo", title: "Removes the 2 lines; a backup is kept" }] : [] } };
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
async function rewriteGradle(facts: ProjectFacts, change: (text: string, path: GradleFile, project: GradleProject) => string | Promise<string>, title: string, detail: string, checkTarget?: () => void) {
  if (!facts.gradle) throw new Error("This project has no build.gradle.");
  const { path } = facts.gradle;
  await withSourceLock(async () => {
    checkTarget?.();
    const project = await readGradleProject(facts.root);
    const current = project.gradle;
    if (!current || current.path !== path) throw new Error("The Gradle build file changed. Run checks again before writing.");
    const next = await change(current.text, path, project);
    checkTarget?.();
    const result = await writeCodeFile(facts.root, path, current.text, next);
    logActivity({ tone: "success", icon: "pencil", title, detail: result.backupPath ? `${detail} Backup kept.` : detail,
      actions: result.backupId ? ["restore-backup"] : [], backup: result.backupId ? { root: facts.root, path, id: result.backupId } : undefined });
  });
  clearProjectDiscovery();
  await refreshProjectFacts();
}

/** Adds Tempo's 2 lines to build.gradle, keeping a backup. */
export async function addProcessor(facts: ProjectFacts, year: string, checkTarget?: () => void): Promise<void> {
  const descriptor = checkGradlePin(facts, year);
  return rewriteGradle(facts, async (text, path, project) => {
    checkGradlePin(facts, year, project);
    if (processorState(text, path) !== "missing") throw new Error(`${path} already has the annotation processor.`);
    await readCodeFile(facts.root, `vendordeps/${descriptor}`).catch(() => {
      throw new Error(`Tempo couldn't read vendordeps/${descriptor}. Run checks again before writing.`);
    });
    return insertProcessor(text, path, descriptor).text;
  }, `Added the annotation processor to ${facts.gradle?.path ?? "build.gradle"}`, `2 lines that read vendordeps/${descriptor}.`, checkTarget);
}

/** Removes Tempo's 2 lines from build.gradle, keeping a backup. */
export function undoProcessor(facts: ProjectFacts): Promise<void> {
  return rewriteGradle(facts, removeProcessor, `Removed the annotation processor from ${facts.gradle?.path ?? "build.gradle"}`, "Tempo's 2 lines are gone.");
}
